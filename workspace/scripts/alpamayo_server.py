#!/usr/bin/env python3
"""Standalone HTTP inference server for nvidia/Alpamayo2-Edge-Robotics.

Uses NVIDIA's official `alpamayo2_edge_robotics` package
(https://github.com/NVlabs/alpamayo2-edge-robotics):

    pip install git+https://github.com/NVlabs/alpamayo2-edge-robotics.git
    python scripts/alpamayo_server.py --model nvidia/Alpamayo2-Edge-Robotics --port 8090

Then launch the closed-loop study inside the Docker container (see docker/README.md),
or point an existing container run at this server with:

    export RCPT_ALPAMAYO_URL=http://127.0.0.1:8090
    /opt/conda/envs/receptionist-mujoco/bin/python -m experiments.nav2_vs_alpamayo.run_experiment \
        --stage pilot --approaches alpamayo_pure
"""

from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import inspect
import io
import json
import os
from pathlib import Path
import re
import sys
import threading
import zlib


def _parse_waypoints(raw) -> list[list[float]]:
    import numpy as np
    if hasattr(raw, 'detach'):
        raw = raw.detach().cpu().numpy()
    if isinstance(raw, dict):
        for key in ('waypoints', 'trajectory'):
            if key in raw:
                return _parse_waypoints(raw[key])
    if isinstance(raw, np.ndarray):
        arr = np.asarray(raw, dtype=float)
        if arr.ndim == 3:
            arr = arr[0]
        return [[float(r[0]), float(r[1]), float(r[2]) if arr.shape[1] >= 3 else 0.0] for r in arr]
    if isinstance(raw, (list, tuple)):
        out = []
        for item in raw:
            if isinstance(item, dict):
                out.append([
                    float(item.get('x', item.get('x_m', 0.0))),
                    float(item.get('y', item.get('y_m', 0.0))),
                    float(item.get('yaw', item.get('yaw_rad', 0.0))),
                ])
            elif isinstance(item, (list, tuple)) and len(item) >= 2:
                out.append([float(item[0]), float(item[1]), float(item[2]) if len(item) >= 3 else 0.0])
        return out
    if isinstance(raw, str):
        try:
            return _parse_waypoints(json.loads(raw))
        except json.JSONDecodeError:
            nums = [float(v) for v in re.findall(r'[-+]?\d*\.\d+|[-+]?\d+', raw)]
            if len(nums) >= 6 and len(nums) % 3 == 0:
                return [[nums[i], nums[i + 1], nums[i + 2]] for i in range(0, min(len(nums), 24), 3)]
            if len(nums) >= 4 and len(nums) % 2 == 0:
                return [[nums[i], nums[i + 1], 0.0] for i in range(0, min(len(nums), 16), 2)]
    raise ValueError(f'Unsupported Alpamayo output type: {type(raw).__name__}')


def _resolve_model_dir(model_id: str) -> str:
    path = Path(model_id).expanduser()
    if path.is_dir():
        return str(path.resolve())
    # Default to standard resumable HTTPS downloads; hf_xet parallel range downloads
    # can stall on large shards and do not resume killed transfers.
    os.environ.setdefault('HF_HUB_DISABLE_XET', '1')
    from huggingface_hub import snapshot_download

    xet_mode = 'off' if os.environ.get('HF_HUB_DISABLE_XET') == '1' else 'on'
    print(f'Ensuring Hugging Face model {model_id} is cached (xet={xet_mode})...', flush=True)
    return snapshot_download(repo_id=model_id)


def _has_flash_attn() -> bool:
    try:
        import flash_attn  # noqa: F401
        return True
    except ImportError:
        return False


class AlpamayoEngine:
    def __init__(self, model_id: str, dtype: str, device: str, embodiment: str, attn_impl: str):
        os.environ.setdefault('HF_HUB_DISABLE_XET', '1')
        try:
            from alpamayo2_edge_robotics.policy import WaypointPolicy
            from alpamayo2_edge_robotics.prompt import history_frame_indices, point_goal
        except ImportError as exc:
            raise RuntimeError(
                'The official NVIDIA package `alpamayo2_edge_robotics` is not installed in this environment.\n'
                'Install it with:\n'
                '  pip install git+https://github.com/NVlabs/alpamayo2-edge-robotics.git'
            ) from exc

        import torch

        model_dir = _resolve_model_dir(model_id)
        chosen_attn = attn_impl
        if chosen_attn == 'auto':
            chosen_attn = 'flash_attention_2' if _has_flash_attn() else 'sdpa'

        dtype_map = {'bfloat16': torch.bfloat16, 'float16': torch.float16, 'float32': torch.float32}
        init_sig = inspect.signature(WaypointPolicy.__init__)
        kwargs = {}
        if 'device' in init_sig.parameters and device != 'auto':
            kwargs['device'] = device
        elif 'device_map' in init_sig.parameters and device != 'auto':
            kwargs['device_map'] = device
        if 'dtype' in init_sig.parameters:
            kwargs['dtype'] = dtype_map[dtype]
        elif 'torch_dtype' in init_sig.parameters:
            kwargs['torch_dtype'] = dtype_map[dtype]
        if 'attn_implementation' in init_sig.parameters:
            kwargs['attn_implementation'] = chosen_attn

        print(
            f'Loading Alpamayo2-Edge-Robotics from {model_dir} '
            f'(embodiment={embodiment}, attn={chosen_attn}, kwargs={list(kwargs)})...',
            flush=True,
        )
        self.policy = WaypointPolicy(model_dir, **kwargs)
        self.history_frame_indices = history_frame_indices
        self.point_goal = point_goal
        self.embodiment = embodiment
        self.model_id = model_id
        self._predict_params = set(inspect.signature(self.policy.predict).parameters)
        self._infer_lock = threading.Lock()
        print(f'Alpamayo WaypointPolicy ready: {model_id}', flush=True)

    def _decode_frames(self, payload: dict) -> list:
        import numpy as np

        if payload.get('frames_rgb_z'):
            frames = []
            for item in payload['frames_rgb_z']:
                w, h = int(item['w']), int(item['h'])
                raw = zlib.decompress(base64.b64decode(item['data_z_b64']))
                frames.append(np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3)).copy())
            return frames
        if payload.get('frames_jpeg_b64'):
            from PIL import Image

            return [
                np.asarray(Image.open(io.BytesIO(base64.b64decode(b))).convert('RGB'), dtype=np.uint8)
                for b in payload['frames_jpeg_b64']
            ]
        raise ValueError('payload must include frames_rgb_z or frames_jpeg_b64')

    def predict(self, payload: dict) -> list[list[float]]:
        rgb_frames = self._decode_frames(payload)
        goal_xy = payload.get('goal_body_xy', [1.0, 0.0])
        instruction = (payload.get('instruction') or '').strip()

        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        prompt_mode = os.environ.get('RCPT_ALPAMAYO_PROMPT_MODE', 'static_vln').strip().lower()
        if self.embodiment == 'offroad':
            goal = self.point_goal(gx, gy)
        elif prompt_mode == 'carrot' or not instruction:
            if gx < -0.25:
                step_hint = 'Turn around and walk down the corridor.'
            elif gy > 0.6:
                step_hint = 'Turn left and walk forward.'
            elif gy < -0.6:
                step_hint = 'Turn right and walk forward.'
            else:
                step_hint = 'Walk straight ahead along the corridor.'
            goal = f'{step_hint} {instruction}'.strip()
        else:
            # Official Alpamayo 2 Edge Robotics indoor protocol: one fixed VLN instruction per episode.
            goal = instruction

        raw_indices = payload.get('frame_indices')
        if isinstance(raw_indices, list) and len(raw_indices) == len(rgb_frames) and raw_indices:
            candidate = [int(i) for i in raw_indices]
            if candidate == list(self.history_frame_indices(candidate[-1])):
                indices = candidate
                selected = rgb_frames
            else:
                indices = list(self.history_frame_indices(len(rgb_frames) - 1))
                selected = [rgb_frames[i] for i in indices]
        else:
            indices = list(self.history_frame_indices(len(rgb_frames) - 1))
            selected = [rgb_frames[i] for i in indices]

        call_kwargs = {'goal': goal, 'frames': selected}
        if 'frame_indices' in self._predict_params:
            call_kwargs['frame_indices'] = indices
        if 'embodiment' in self._predict_params:
            call_kwargs['embodiment'] = self.embodiment
        with self._infer_lock:
            out = self.policy.predict(**call_kwargs)
        return _parse_waypoints(out)


def make_handler(engine: AlpamayoEngine):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, obj: dict):
            data = json.dumps(obj).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):  # noqa: N802
            if self.path == '/health':
                self._send(200, {'status': 'ok', 'model': engine.model_id, 'embodiment': engine.embodiment})
            else:
                self._send(404, {'error': 'not found'})

        def do_POST(self):  # noqa: N802
            if self.path != '/predict':
                self._send(404, {'error': 'not found'})
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                payload = json.loads(self.rfile.read(length).decode('utf-8'))
                waypoints = engine.predict(payload)
                self._send(200, {'waypoints': waypoints})
            except Exception as exc:  # noqa: BLE001
                self._send(500, {'error': str(exc)})

        def log_message(self, fmt, *args):
            return

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', default='nvidia/Alpamayo2-Edge-Robotics')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8090)
    parser.add_argument('--dtype', choices=('bfloat16', 'float16', 'float32'), default='bfloat16')
    parser.add_argument('--device', default='auto')
    parser.add_argument('--embodiment', choices=('indoor', 'offroad'), default='indoor')
    parser.add_argument('--attn', choices=('auto', 'sdpa', 'flash_attention_2', 'eager'), default='auto')
    args = parser.parse_args()

    engine = AlpamayoEngine(args.model, args.dtype, args.device, args.embodiment, args.attn)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(engine))
    print(f'Alpamayo HTTP server listening on http://{args.host}:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\nShutting down Alpamayo server.', flush=True)
    finally:
        server.server_close()


if __name__ == '__main__':
    sys.exit(main())
