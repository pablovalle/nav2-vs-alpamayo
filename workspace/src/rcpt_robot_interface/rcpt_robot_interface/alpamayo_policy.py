"""Alpamayo 2 Edge Robotics client, static route carrot guide, and G1 Pure Pursuit follower."""

from __future__ import annotations

import base64
from collections import deque
from dataclasses import dataclass
import io
import json
import math
import re
from typing import Sequence
from urllib import error as urlerror, request as urlrequest
import zlib

import numpy as np


DEFAULT_MODEL_ID = 'nvidia/Alpamayo2-Edge-Robotics'
HISTORY_FRAMES = 8
INDOOR_STEP_DIST_M = 0.25
INDOOR_STEP_YAW_RAD = math.radians(15.0)


def history_frame_indices(current_index: int, max_frames: int = HISTORY_FRAMES) -> list[int]:
    """Return episode frame indices matching NVIDIA alpamayo2_edge_robotics.prompt.history_frame_indices."""
    if current_index < 0:
        raise ValueError('Frame indices start at zero')
    earlier = min(current_index, max(1, int(max_frames)) - 1)
    if not earlier:
        return [int(current_index)]
    spread = np.linspace(0, current_index - 1, earlier, dtype=np.int32)
    return np.unique(spread).tolist() + [int(current_index)]


@dataclass(frozen=True)
class IndexedFrame:
    """Episode frame tagged with its monotonic episode index (0..t) and encoded or raw RGB payload."""

    index: int
    data: dict | np.ndarray


@dataclass(frozen=True)
class Waypoint:
    """Body-frame waypoint predicted by Alpamayo (x forward, y left, yaw rad)."""

    x_m: float
    y_m: float
    yaw_rad: float = 0.0


def is_stop_prediction(
    waypoints: Sequence[Waypoint],
    *,
    max_dist_m: float = 0.10,
    max_yaw_rad: float = 0.12,
) -> bool:
    """Return True when every predicted body-frame waypoint stays in place (Alpamayo STOP signal)."""
    if not waypoints:
        return False
    return all(
        math.hypot(wp.x_m, wp.y_m) < max_dist_m and abs(wp.yaw_rad) < max_yaw_rad
        for wp in waypoints
    )


@dataclass(frozen=True)
class FollowerConfig:
    """Velocity limits and tracking gains matching nav2_g1.yaml."""

    max_vx_mps: float = 0.45
    min_vx_mps: float = 0.20
    max_wz_rps: float = 1.20
    lookahead_m: float = 0.65
    rotate_in_place_rad: float = 0.785
    xy_goal_tolerance_m: float = 0.58
    approach_slow_dist_m: float = 0.70


class StaticRouteGuide:
    """Lightweight global polyline guide that supplies a local body-frame carrot without Nav2."""

    def __init__(self, polyline_map: Sequence[tuple[float, float]], carrot_dist_m: float = 4.0):
        pts = [tuple(map(float, p)) for p in polyline_map]
        if not pts:
            raise ValueError('polyline_map must contain at least one point')
        self.points = np.asarray(pts, dtype=float)
        self.carrot_dist_m = float(carrot_dist_m)
        if len(self.points) > 1:
            diffs = np.diff(self.points, axis=0)
            self.arc = np.r_[0.0, np.cumsum(np.linalg.norm(diffs, axis=1))]
        else:
            self.arc = np.asarray([0.0], dtype=float)

    @property
    def goal_xy(self) -> tuple[float, float]:
        return (float(self.points[-1, 0]), float(self.points[-1, 1]))

    def distance_to_goal(self, pose: tuple[float, float, float]) -> float:
        return math.hypot(self.goal_xy[0] - pose[0], self.goal_xy[1] - pose[1])

    def carrot_in_map(self, pose: tuple[float, float, float]) -> tuple[float, float]:
        if len(self.points) == 1:
            return self.goal_xy
        pos = np.asarray(pose[:2], dtype=float)
        best_s = 0.0
        best_d2 = math.inf
        for i in range(len(self.points) - 1):
            a, b = self.points[i], self.points[i + 1]
            ab = b - a
            len2 = float(ab @ ab)
            t = 0.0 if len2 < 1e-9 else float(np.clip(((pos - a) @ ab) / len2, 0.0, 1.0))
            proj = a + t * ab
            d2 = float(((pos - proj) ** 2).sum())
            if d2 < best_d2:
                best_d2 = d2
                best_s = float(self.arc[i] + t * math.sqrt(len2))
        target_s = min(float(self.arc[-1]), best_s + self.carrot_dist_m)
        x = float(np.interp(target_s, self.arc, self.points[:, 0]))
        y = float(np.interp(target_s, self.arc, self.points[:, 1]))
        return (x, y)

    def carrot_in_body(self, pose: tuple[float, float, float]) -> tuple[float, float]:
        gx, gy = self.carrot_in_map(pose)
        dx, dy = gx - pose[0], gy - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return (c * dx + s * dy, -s * dx + c * dy)


class PurePursuitFollower:
    """Convert body-frame waypoints from Alpamayo into G1-safe (vx, vy, wz) commands."""

    def __init__(self, config: FollowerConfig = FollowerConfig()):
        self.cfg = config

    def compute_twist(
        self,
        waypoints: Sequence[Waypoint],
        distance_to_final_goal_m: float,
    ) -> tuple[float, float, float]:
        if distance_to_final_goal_m <= self.cfg.xy_goal_tolerance_m:
            return (0.0, 0.0, 0.0)
        if not waypoints:
            return (0.0, 0.0, 0.0)

        target = waypoints[-1]
        for wp in waypoints:
            if math.hypot(wp.x_m, wp.y_m) >= self.cfg.lookahead_m:
                target = wp
                break

        dist = math.hypot(target.x_m, target.y_m)
        if dist < 0.05:
            # Respect Alpamayo's commanded yaw when the model asks for an in-place turn.
            yaw = target.yaw_rad
            if abs(yaw) < 0.08:
                yaw = max((wp.yaw_rad for wp in waypoints), key=abs, default=0.0)
            if abs(yaw) >= 0.08:
                wz = math.copysign(min(self.cfg.max_wz_rps, max(0.45, 1.5 * abs(yaw))), yaw)
                return (0.0, 0.0, float(wz))
            return (0.0, 0.0, 0.0)

        heading = math.atan2(target.y_m, target.x_m)
        if (
            dist < 0.20
            and abs(target.yaw_rad) >= self.cfg.rotate_in_place_rad
            and abs(heading) < self.cfg.rotate_in_place_rad
        ):
            heading = target.yaw_rad
        if abs(heading) >= self.cfg.rotate_in_place_rad:
            wz = math.copysign(min(self.cfg.max_wz_rps, max(0.45, 1.5 * abs(heading))), heading)
            return (0.0, 0.0, float(wz))

        curvature = 2.0 * target.y_m / max(dist * dist, 1e-4)
        vx = self.cfg.max_vx_mps
        # Slow down on tight curves and final approach (mirrors RegulatedPurePursuit).
        if abs(curvature) > 1.0 / 0.9:
            vx = min(vx, max(self.cfg.min_vx_mps, self.cfg.max_vx_mps / (abs(curvature) * 0.9)))
        if distance_to_final_goal_m < self.cfg.approach_slow_dist_m:
            scale = max(0.0, distance_to_final_goal_m / self.cfg.approach_slow_dist_m)
            vx = max(self.cfg.min_vx_mps, vx * scale)
        wz = max(-self.cfg.max_wz_rps, min(self.cfg.max_wz_rps, vx * curvature))
        return (float(vx), 0.0, float(wz))


def encode_rgb_zlib_b64(rgb: np.ndarray) -> dict:
    """Encode an HxWx3 uint8 RGB numpy array using stdlib zlib+base64 (no PIL dependency)."""
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    return {
        'w': int(arr.shape[1]),
        'h': int(arr.shape[0]),
        'data_z_b64': base64.b64encode(zlib.compress(arr.tobytes(), level=1)).decode('ascii'),
    }


def parse_waypoints_payload(raw) -> list[Waypoint]:
    """Parse 8 body-frame waypoints from structured JSON or text output."""
    if isinstance(raw, dict):
        if 'waypoints' in raw:
            return parse_waypoints_payload(raw['waypoints'])
        if 'trajectory' in raw:
            return parse_waypoints_payload(raw['trajectory'])
    if isinstance(raw, (list, tuple)):
        out = []
        for item in raw:
            if isinstance(item, dict):
                out.append(
                    Waypoint(
                        float(item.get('x', item.get('x_m', 0.0))),
                        float(item.get('y', item.get('y_m', 0.0))),
                        float(item.get('yaw', item.get('yaw_rad', 0.0))),
                    )
                )
            elif isinstance(item, (list, tuple)) and len(item) >= 2:
                yaw = float(item[2]) if len(item) >= 3 else 0.0
                out.append(Waypoint(float(item[0]), float(item[1]), yaw))
        return out
    if isinstance(raw, np.ndarray):
        arr = np.asarray(raw, dtype=float)
        if arr.ndim == 3:
            arr = arr[0]
        if arr.ndim == 2 and arr.shape[1] >= 2:
            return [
                Waypoint(float(r[0]), float(r[1]), float(r[2]) if arr.shape[1] >= 3 else 0.0)
                for r in arr
            ]
    if isinstance(raw, str):
        # Fallback parser for JSON snippets or numeric tuples in text responses.
        try:
            return parse_waypoints_payload(json.loads(raw))
        except json.JSONDecodeError:
            nums = [float(v) for v in re.findall(r'[-+]?\d*\.\d+|[-+]?\d+', raw)]
            if len(nums) >= 6 and len(nums) % 3 == 0:
                return [Waypoint(nums[i], nums[i + 1], nums[i + 2]) for i in range(0, min(len(nums), 24), 3)]
            if len(nums) >= 4 and len(nums) % 2 == 0:
                return [Waypoint(nums[i], nums[i + 1], 0.0) for i in range(0, min(len(nums), 16), 2)]
    raise ValueError(f'Unable to parse waypoints from Alpamayo response: {type(raw).__name__}')


class AlpamayoClient:
    """Unified inference adapter for nvidia/Alpamayo2-Edge-Robotics (HTTP server or local HF)."""

    def __init__(
        self,
        *,
        model_id: str = DEFAULT_MODEL_ID,
        server_url: str = '',
        device: str = 'auto',
        dtype: str = 'bfloat16',
        history_frames: int = HISTORY_FRAMES,
        step_dist_m: float = INDOOR_STEP_DIST_M,
        step_yaw_rad: float = INDOOR_STEP_YAW_RAD,
        timeout_s: float = 5.0,
    ):
        self.model_id = model_id or DEFAULT_MODEL_ID
        self.server_url = server_url.rstrip('/')
        self.device = device
        self.dtype = dtype
        self.history_frames = max(1, int(history_frames))
        self.step_dist_m = max(0.0, float(step_dist_m))
        self.step_yaw_rad = max(0.0, float(step_yaw_rad))
        self.timeout_s = float(timeout_s)
        self._episode_frames: list[dict | np.ndarray] = []
        self._latest_frame: dict | np.ndarray | None = None
        self._latest_pose: tuple[float, float, float] | None = None
        self._last_step_pose: tuple[float, float, float] | None = None
        self._local_model = None
        self._local_processor = None

    def reset_episode(self, *, keep_latest: bool = True) -> None:
        """Reset episode frame history so Time step 0 starts cleanly at the new navigation task."""
        if keep_latest and self._latest_frame is not None:
            self._episode_frames = [self._latest_frame]
            self._last_step_pose = self._latest_pose
        elif keep_latest and self._episode_frames:
            self._episode_frames = [self._episode_frames[-1]]
            self._last_step_pose = self._latest_pose
        else:
            self._episode_frames = []
            self._last_step_pose = None

    def push_frame(self, rgb: np.ndarray, *, pose: tuple[float, float, float] | None = None) -> bool:
        """Record a camera frame.

        When ``pose`` is supplied, follows NVIDIA Alpamayo2-Edge-Robotics ``indoor`` semantics:
        step 0 is the initial view, and a new episode step frame is appended only once the robot
        has translated by at least ``step_dist_m`` (0.25 m) or rotated by ``step_yaw_rad`` (15 deg).
        The most recent frame is always kept live for the final slot of ``snapshot_frames()``.
        Returns True when a new episode step was appended.
        """
        arr = np.asarray(rgb, dtype=np.uint8)
        encoded: dict | np.ndarray = encode_rgb_zlib_b64(arr) if self.server_url else arr
        self._latest_frame = encoded
        self._latest_pose = pose
        if pose is None or not self._episode_frames or self._last_step_pose is None:
            self._episode_frames.append(encoded)
            if pose is not None:
                self._last_step_pose = pose
            return True
        d_pos = math.hypot(pose[0] - self._last_step_pose[0], pose[1] - self._last_step_pose[1])
        d_yaw = abs(math.remainder(pose[2] - self._last_step_pose[2], math.tau))
        if d_pos >= self.step_dist_m - 1e-9 or d_yaw >= self.step_yaw_rad - 1e-9:
            self._episode_frames.append(encoded)
            self._last_step_pose = pose
            return True
        return False

    def has_frames(self) -> bool:
        return len(self._episode_frames) > 0

    def snapshot_frames(self) -> list[IndexedFrame]:
        """Select up to `history_frames` (8) episode step frames evenly spread from step 0 to latest."""
        if not self._episode_frames:
            return []
        current_idx = len(self._episode_frames) - 1
        indices = history_frame_indices(current_idx, self.history_frames)
        out = [IndexedFrame(index=i, data=self._episode_frames[i]) for i in indices]
        if self._latest_frame is not None and out:
            out[-1] = IndexedFrame(index=out[-1].index, data=self._latest_frame)
        return out

    def health_check(self) -> tuple[bool, str]:
        if self.server_url:
            try:
                with urlrequest.urlopen(f'{self.server_url}/health', timeout=2.0) as resp:
                    if resp.status == 200:
                        return True, f'connected to Alpamayo server at {self.server_url}'
                    return False, f'Alpamayo server returned HTTP {resp.status}'
            except Exception as exc:  # noqa: BLE001
                return False, f'Alpamayo server unreachable at {self.server_url}: {exc}'
        return True, f'local HuggingFace mode ({self.model_id})'

    def predict(
        self,
        goal_body_xy: tuple[float, float],
        instruction: str = '',
        ego_history: Sequence[tuple[float, float, float]] = (),
        *,
        frames: list[IndexedFrame] | list[np.ndarray] | None = None,
    ) -> list[Waypoint]:
        if frames is None:
            frames = self.snapshot_frames()
        if not frames:
            raise RuntimeError('No RGB camera frames received yet on /camera/rgb/image_raw')
        if self.server_url:
            return self._predict_http(frames, goal_body_xy, instruction, ego_history)
        return self._predict_local(frames, goal_body_xy, instruction, ego_history)

    def _predict_http(
        self,
        frames: list[IndexedFrame] | list[np.ndarray],
        goal_body_xy: tuple[float, float],
        instruction: str,
        ego_history: Sequence[tuple[float, float, float]],
    ) -> list[Waypoint]:
        encoded_frames: list[dict] = []
        frame_indices: list[int] | None = []
        for item in frames:
            if isinstance(item, IndexedFrame):
                frame_indices.append(int(item.index))
                encoded_frames.append(item.data if isinstance(item.data, dict) else encode_rgb_zlib_b64(item.data))
            else:
                frame_indices = None
                encoded_frames.append(item if isinstance(item, dict) else encode_rgb_zlib_b64(item))
        payload = {
            'frames_rgb_z': encoded_frames,
            'goal_body_xy': [round(float(goal_body_xy[0]), 3), round(float(goal_body_xy[1]), 3)],
            'instruction': instruction,
            'ego_history': [[round(float(v), 4) for v in pose] for pose in ego_history],
        }
        if frame_indices is not None:
            payload['frame_indices'] = frame_indices
        body = json.dumps(payload).encode('utf-8')
        req = urlrequest.Request(
            f'{self.server_url}/predict',
            data=body,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        try:
            with urlrequest.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode('utf-8'))
        except urlerror.URLError as exc:
            raise RuntimeError(f'Alpamayo HTTP request failed ({self.server_url}/predict): {exc}') from exc
        if 'error' in data:
            raise RuntimeError(f'Alpamayo server error: {data["error"]}')
        return parse_waypoints_payload(data)

    def _ensure_local_model(self):
        if self._local_model is not None:
            return
        try:
            from alpamayo2_edge_robotics.policy import WaypointPolicy
            from alpamayo2_edge_robotics.prompt import history_frame_indices as _nvidia_hfi
        except ImportError as exc:
            raise RuntimeError(
                'Local Alpamayo inference requires `alpamayo2_edge_robotics` '
                '(pip install git+https://github.com/NVlabs/alpamayo2-edge-robotics.git), '
                'or set RCPT_ALPAMAYO_URL to a running scripts/alpamayo_server.py instance.'
            ) from exc

        from pathlib import Path

        model_dir = str(Path(self.model_id).expanduser().resolve()) if Path(self.model_id).expanduser().is_dir() else None
        if model_dir is None:
            from huggingface_hub import snapshot_download

            model_dir = snapshot_download(repo_id=self.model_id)
        self._local_model = WaypointPolicy(model_dir)
        self._local_processor = _nvidia_hfi

    def _predict_local(
        self,
        frames: list[IndexedFrame] | list[np.ndarray],
        goal_body_xy: tuple[float, float],
        instruction: str,
        ego_history: Sequence[tuple[float, float, float]],
    ) -> list[Waypoint]:
        self._ensure_local_model()
        if isinstance(frames[0], IndexedFrame):
            selected = [np.ascontiguousarray(f.data, dtype=np.uint8) for f in frames]
            indices = [int(f.index) for f in frames]
        else:
            rgb_frames = [np.ascontiguousarray(f, dtype=np.uint8) for f in frames]
            indices = list(self._local_processor(len(rgb_frames) - 1))
            selected = [rgb_frames[i] for i in indices]
        gx, gy = float(goal_body_xy[0]), float(goal_body_xy[1])
        goal_text = f'{instruction} Walk forward {gx:.1f} m and left {gy:.1f} m.'.strip()
        out = self._local_model.predict(
            goal=goal_text,
            frames=selected,
            frame_indices=indices,
            embodiment='indoor',
        )
        if hasattr(out, 'detach'):
            out = out.detach().cpu().numpy()
        return parse_waypoints_payload(out)
