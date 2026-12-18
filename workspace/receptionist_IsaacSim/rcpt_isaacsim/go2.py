"""Isaac Sim Go2 assets and the Walk policy from go2-paola."""

from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'assets/go2'
CDN = 'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac'
MODEL = '4.5/Isaac/IsaacLab/Robots/Unitree/Go2'
FILES = {
    'go2.usd': (f'{MODEL}/go2.usd',
                'ba171c972b987d8c8fb7157ccad2ba9c0c1fed105755d2d8af46bef96cc11c6d'),
    'Props/instanceable_meshes.usd': (f'{MODEL}/Props/instanceable_meshes.usd',
                                     '2902646d0f4c13c9ecae3ac9046e32c7d18902eef9679de9829f642a15c93fb5'),
}


def assets(*, download=True):
    for name, (remote, digest) in FILES.items():
        path = ASSETS / name
        if path.is_file() and sha256(path.read_bytes()).hexdigest() == digest:
            continue
        if not download:
            raise FileNotFoundError(f'missing or invalid NVIDIA Go2 asset: {path}')
        print(f'Downloading NVIDIA Go2 asset {name}', flush=True)
        path.parent.mkdir(parents=True, exist_ok=True)
        with urlopen(f'{CDN}/{remote}', timeout=60) as response:
            data = response.read()
        if sha256(data).hexdigest() != digest:
            raise ValueError(f'NVIDIA Go2 asset checksum mismatch for {name}')
        with NamedTemporaryFile(dir=path.parent, delete=False) as temporary:
            temporary.write(data)
        Path(temporary.name).replace(path)
    return ASSETS


CLEAN_USD_VERSION = 'v1'


def prepare_clean_usd(go2_usd):
    """Build a cached non-instanced Go2 USD matching G1's visual authoring.

    NVIDIA's canonical ``go2.usd`` marks all 17 link ``visuals`` prims as USD
    instanceable and ships corrupted faceVarying ``st*`` primvars plus 33
    OmniPBR MDL shaders. Under Isaac Sim 4.5 Hydra/RTX, moving instanced visual
    prototypes stalls ``world.render()`` ~12-18x compared to G1.

    This derives ``go2_clean.usd`` + ``Props/visual_meshes_clean.usd`` from the
    checksum-verified canonical assets without altering any joints, inertias,
    transforms, or collision primitives.
    """
    import os
    import shutil
    import tempfile

    src_go2 = Path(go2_usd).resolve()
    asset_dir = src_go2.parent
    src_meshes = asset_dir / 'Props' / 'instanceable_meshes.usd'
    if not src_go2.is_file() or not src_meshes.is_file():
        return str(src_go2)

    expected_stamp = (
        f'{CLEAN_USD_VERSION}:'
        f'{src_go2.stat().st_size}:{src_meshes.stat().st_size}'
    )

    def _valid_cache(base_dir):
        g = base_dir / 'go2_clean.usd'
        m = base_dir / 'Props' / 'visual_meshes_clean.usd'
        s = base_dir / '.go2_clean.stamp'
        return (
            g.is_file()
            and m.is_file()
            and s.is_file()
            and s.read_text(encoding='utf-8').strip() == expected_stamp
        )

    # 1. Reuse pre-built cache beside canonical go2.usd if present (works read-only).
    if _valid_cache(asset_dir):
        return str(asset_dir / 'go2_clean.usd')

    # 2. Pick a writable cache directory (in-place if writable, else user/tmp cache).
    if os.access(asset_dir, os.W_OK) and os.access(asset_dir / 'Props', os.W_OK):
        cache_dir = asset_dir
    else:
        xdg = os.environ.get('XDG_CACHE_HOME')
        candidate = (Path(xdg) if xdg else Path.home() / '.cache') / 'rcpt_isaacsim' / 'go2_clean'
        try:
            (candidate / 'Props').mkdir(parents=True, exist_ok=True)
            cache_dir = candidate
        except OSError:
            uid = getattr(os, 'getuid', lambda: 0)()
            cache_dir = Path(tempfile.gettempdir()) / f'rcpt_go2_clean_{uid}'
            (cache_dir / 'Props').mkdir(parents=True, exist_ok=True)

    if _valid_cache(cache_dir):
        return str(cache_dir / 'go2_clean.usd')

    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    dst_go2 = cache_dir / 'go2_clean.usd'
    dst_meshes = cache_dir / 'Props' / 'visual_meshes_clean.usd'
    stamp_file = cache_dir / '.go2_clean.stamp'
    (cache_dir / 'Props').mkdir(parents=True, exist_ok=True)

    pid = os.getpid()
    tmp_meshes_in = cache_dir / 'Props' / f'.visual_meshes_in_{pid}.usd'
    tmp_meshes_out = cache_dir / 'Props' / f'.visual_meshes_clean_{pid}.usd'
    tmp_go2_in = cache_dir / f'.go2_in_{pid}.usd'
    tmp_go2_out = cache_dir / f'.go2_clean_{pid}.usd'
    try:
        shutil.copyfile(src_meshes, tmp_meshes_in)
        ms = Usd.Stage.Open(str(tmp_meshes_in))
        for mp in [p.GetPath() for p in ms.TraverseAll() if p.IsA(UsdShade.Material)]:
            prim = ms.GetPrimAtPath(mp)
            mat = UsdShade.Material(prim)
            col = Gf.Vec3f(0.67, 0.69, 0.77)
            for child in list(prim.GetChildren()):
                if child.IsA(UsdShade.Shader):
                    shader = UsdShade.Shader(child)
                    c = (shader.GetInput('diffuse_color_constant').Get()
                         or shader.GetInput('diffuseColor').Get())
                    if c is not None:
                        col = Gf.Vec3f(float(c[0]), float(c[1]), float(c[2]))
                    ms.RemovePrim(child.GetPath())
            for out in mat.GetOutputs():
                out.DisconnectSource()
            surface = UsdShade.Shader.Define(ms, mp.AppendChild('Surface'))
            surface.CreateIdAttr('UsdPreviewSurface')
            surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(col)
            surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.5)
            surface.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
            mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')

        for mp in [p.GetPath() for p in ms.TraverseAll() if p.IsA(UsdGeom.Mesh)]:
            prim = ms.GetPrimAtPath(mp)
            for prop_name in list(prim.GetPropertyNames()):
                if prop_name.startswith('primvars:st'):
                    prim.RemoveProperty(prop_name)

        ms.GetRootLayer().Export(str(tmp_meshes_out))
        del ms
        os.replace(tmp_meshes_out, dst_meshes)

        shutil.copyfile(src_go2, tmp_go2_in)
        gs = Usd.Stage.Open(str(tmp_go2_in))
        for prim in gs.TraverseAll():
            if prim.GetName() in ('visuals', 'collisions'):
                if prim.GetName() == 'visuals':
                    prim.SetInstanceable(False)
                refs = prim.GetMetadata('references')
                if refs:
                    items = list(refs.GetAddedOrExplicitItems())
                    new_items = [
                        Sdf.Reference(
                            r.assetPath.replace('instanceable_meshes.usd', 'visual_meshes_clean.usd'),
                            r.primPath, r.layerOffset, r.customData,
                        )
                        for r in items
                    ]
                    prim.GetReferences().ClearReferences()
                    for r in new_items:
                        prim.GetReferences().AddReference(r)
        gs.GetRootLayer().Export(str(tmp_go2_out))
        del gs
        os.replace(tmp_go2_out, dst_go2)
        stamp_file.write_text(expected_stamp + '\n', encoding='utf-8')
    finally:
        for tmp in (tmp_meshes_in, tmp_meshes_out, tmp_go2_in, tmp_go2_out):
            if tmp.exists():
                tmp.unlink(missing_ok=True)
    return str(dst_go2)


def config():
    return yaml.safe_load((ROOT / 'policy/go2.yaml').read_text(encoding='utf-8'))


def load_walk_policy():
    import torch

    checkpoint = ROOT / 'policy/go2/walk.pt'
    digest = '65367faebe875faddd8513e12fc3211b9185857e59b3e5cabbef454d46976dfc'
    if sha256(checkpoint.read_bytes()).hexdigest() != digest:
        raise ValueError('Go2 Walk checkpoint hash mismatch')
    state = torch.load(checkpoint, weights_only=True, map_location='cpu')['model_state_dict']
    actor = torch.nn.Sequential(
        torch.nn.Linear(49, 512), torch.nn.ELU(),
        torch.nn.Linear(512, 256), torch.nn.ELU(),
        torch.nn.Linear(256, 128), torch.nn.ELU(),
        torch.nn.Linear(128, 16),
    )
    actor.load_state_dict({key.removeprefix('actor.'): value for key, value in state.items()
                           if key.startswith('actor.')}, strict=True)
    return actor.eval()


class Go2Driver:
    def __init__(self, client, limits):
        self.client, self.limits = client, limits
        self._command = (0.0, 0.0, 0.0)
        self._stamp = None
        self._odom_stamp = None
        self._halt = False
        self.block_reason = None

    def on_cmd_vel(self, vx, vy, wz, now):
        limits = self.limits
        self._command = tuple(np.clip((vx, vy, wz),
                                     (limits['min_vx'], -limits['max_vy'], -limits['max_wz']),
                                     (limits['max_vx'], limits['max_vy'], limits['max_wz'])))
        self._stamp = now

    def on_odom(self, yaw, now):
        self._odom_stamp = now

    def set_halt(self, halted):
        self._halt = halted

    def tick(self, now):
        stale = self._stamp is None or now - self._stamp >= self.limits['cmd_timeout_s']
        odom_stale = self._odom_stamp is None or now - self._odom_stamp >= self.limits['cmd_timeout_s']
        self.block_reason = ('localisation lost' if self._halt else 'command stale' if stale
                             else 'odometry stale' if odom_stale else None)
        if self.block_reason:
            self.client.StopMove()
        else:
            self.client.Move(*self._command)

    def shutdown(self):
        self.client.StopMove()
