"""Use a Rocketbox GLB's textures and baked animations in MuJoCo replay."""

from io import BytesIO
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image


COMPONENT_TYPES = {5121: '<u1', 5123: '<u2', 5125: '<u4', 5126: '<f4'}
COMPONENT_COUNTS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}
ORIGINAL_OUTFIT = {'Body', 'Outfit_original', 'Skin_original'}


def _numbers(data, kind=float):
    return ' '.join(f'{float(v):.8g}' if kind is float else str(int(v)) for v in np.ravel(data))


def _rotation(quat):
    # glTF stores quaternion components in x, y, z, w order.
    x, y, z, w = quat.T
    matrix = np.stack((1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w),
                       2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w),
                       2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)), axis=-1)
    return matrix.reshape(-1, 3, 3)


def _sample(keys, values, time, path, interpolation):
    right = np.searchsorted(keys, time, side='right')
    if right == 0:
        return values[0]
    if right == len(keys):
        return values[-1]
    a, b = values[right - 1], values[right]
    if interpolation == 'STEP':
        return a
    weight = (time - keys[right - 1]) / (keys[right] - keys[right - 1])
    if path != 'rotation':
        return (1 - weight) * a + weight * b
    dot = float(a @ b)
    if dot < 0:
        b, dot = -b, -dot
    if dot > 0.9995:
        q = (1 - weight) * a + weight * b
        return q / np.linalg.norm(q)
    angle = np.arccos(np.clip(dot, -1, 1))
    return (np.sin((1 - weight)*angle)*a + np.sin(weight*angle)*b) / np.sin(angle)


class Avatar:
    def __init__(self, content: bytes, *, walk_clip: str, idle_clip: str):
        magic, version, length = struct.unpack_from('<4sII', content)
        if (magic, version, length) != (b'glTF', 2, len(content)):
            raise ValueError('expected a glTF 2 binary asset')
        size, chunk_type = struct.unpack_from('<I4s', content, 12)
        if chunk_type != b'JSON':
            raise ValueError('the GLB asset has no JSON definition')
        self.model = json.loads(content[20:20+size])
        size2, kind = struct.unpack_from('<I4s', content, 20 + size)
        if kind != b'BIN\x00':
            raise ValueError('the GLB asset has no binary buffer')
        self.binary = memoryview(content)[28 + size:28 + size + size2]
        self.nodes = self.model['nodes']
        self.hip = next(i for i, node in enumerate(self.nodes) if node.get('name') == 'mixamorig:Hips')
        self.rest = {
            'translation': np.array([n.get('translation', (0, 0, 0)) for n in self.nodes], dtype=float),
            'rotation': np.array([n.get('rotation', (0, 0, 0, 1)) for n in self.nodes], dtype=float),
            'scale': np.array([n.get('scale', (1, 1, 1)) for n in self.nodes], dtype=float),
        }
        skin, = self.model['skins']
        self.joints = np.array(skin['joints'], dtype=int)
        self.inverse_bind = self._read(skin['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1)
        self.parts = []
        for node in self.nodes:
            if node.get('name') not in ORIGINAL_OUTFIT:
                continue
            for geometry in self.model['meshes'][node['mesh']]['primitives']:
                if geometry.get('mode', 4) != 4 or node.get('skin') != 0:
                    raise ValueError('expected a skinned triangle mesh')
                attr = geometry['attributes']
                xyz = self._read(attr['POSITION'])
                weights = self._read(attr['WEIGHTS_0'])
                sums = np.sum(weights, axis=1, keepdims=True)
                if np.any(sums <= 0):
                    raise ValueError('vertices need positive combined skin weights')
                self.parts.append({
                    'material': geometry['material'],
                    'verts': np.column_stack((xyz, np.ones(len(xyz), dtype=xyz.dtype))),
                    'joints': self._read(attr['JOINTS_0']).astype(np.int32),
                    'weights': weights / sums,
                    'uv': self._read(attr['TEXCOORD_0']),
                    'faces': self._read(geometry['indices']).reshape(-1, 3),
                })
        if not self.parts:
            raise ValueError('no visible character parts found')
        self.clips = {}
        for clip in self.model['animations']:
            if clip['name'] not in (idle_clip, walk_clip):
                continue
            tracks = []
            for target in clip['channels']:
                node, path = target['target']['node'], target['target']['path']
                if path not in self.rest:
                    continue
                src = clip['samplers'][target['sampler']]
                mode = src.get('interpolation', 'LINEAR')
                if mode not in ('LINEAR', 'STEP'):
                    raise ValueError(f'unsupported interpolation {mode}')
                tracks.append((node, path, self._read(src['input']).ravel(), self._read(src['output']), mode))
            self.clips[clip['name']] = tracks

        if any(not self.clips.get(name) for name in (idle_clip, walk_clip)):
            raise ValueError(f'the GLB must contain {idle_clip!r} and {walk_clip!r} animation tracks')
        idle = self._pose(idle_clip, 0)
        height = max(float(p[:, 2].max()) for p in idle)
        self.scale = 1.74 / height
        self.idle = self._bake(idle_clip)
        self.walk = self._bake(walk_clip)

    def _view(self, index):
        view = self.model['bufferViews'][index]
        if view['buffer'] != 0:
            raise ValueError('expected one buffer in the GLB')
        offset = view.get('byteOffset', 0)
        return self.binary[offset:offset + view['byteLength']]

    def _read(self, index):
        spec = self.model['accessors'][index]
        dtype = np.dtype(COMPONENT_TYPES[spec['componentType']])
        view = self._view(spec['bufferView'])
        width = COMPONENT_COUNTS[spec['type']]
        detail = self.model['bufferViews'][spec['bufferView']]
        stride = detail.get('byteStride', width * dtype.itemsize)
        result = np.ndarray((spec['count'], width), dtype=dtype, buffer=view,
                            offset=spec.get('byteOffset', 0), strides=(stride, dtype.itemsize))
        if spec.get('normalized') and dtype.kind=='u':
            return result.astype(np.float32) / np.iinfo(dtype).max
        return result

    def _pose(self, name, seconds):
        local = {path: values.copy() for path, values in self.rest.items()}
        for node, path, times, values, interpolation in self.clips[name]:
            local[path][node] = _sample(times, values, seconds, path, interpolation)
        matrices = np.repeat(np.eye(4)[None, :, :], len(self.nodes), axis=0)
        matrices[:, :3, :3] = _rotation(local['rotation']) * local['scale'][:, None, :]
        matrices[:, :3, 3] = local['translation']
        world = matrices.copy()

        def traverse(index):
            for child in self.nodes[index].get('children', ()):
                world[child] = world[index] @ matrices[child]
                traverse(child)

        for root in self.model['scenes'][self.model.get('scene', 0)]['nodes']:
            traverse(root)
        skin = world[self.joints] @ self.inverse_bind
        pelvis = world[self.hip, :3, 3]
        deformed = [np.einsum('vk,vkij,vj->vi', p['weights'], skin[p['joints']], p['verts'])[:, :3] for p in self.parts]
        floor = min(float(verts[:, 1].min()) for verts in deformed)
        # Move the hips with the recorded mocap body. Convert glTF's Y-up, Z-forward
        # convention to the pedestrian's Z-up, X-forward body frame.
        return [np.column_stack((v[:, 2] - pelvis[2], v[:, 0] - pelvis[0], v[:, 1] - floor)) for v in deformed]

    def _bake(self, name):
        end = max(float(times[-1]) for _, _, times, _, _ in self.clips[name])
        times = np.linspace(0, end, round(end * 30) + 1)
        poses = [self._pose(name, t) for t in times]
        parts = [np.asarray(frames, dtype=np.float32) * self.scale for frames in zip(*poses)]
        return end, parts

    def add_materials(self, asset, name_prefix, texture_root: Path):
        names = []
        for i, part in enumerate(self.parts):
            name = f'{name_prefix}_{i}'
            material = self.model['materials'][part['material']]['pbrMetallicRoughness']
            texture = self.model['textures'][material['baseColorTexture']['index']]
            source = texture['source'] if 'source' in texture else texture['extensions']['EXT_texture_webp']['source']
            image = self.model['images'][source]
            texpath = texture_root / f'{name}.png'
            with Image.open(BytesIO(self._view(image['bufferView']))) as loaded:
                loaded.convert('RGB').save(texpath)
            ET.SubElement(asset, 'texture', name=name, file=str(texpath), type='2d')
            ET.SubElement(asset, 'material', name=name, texture=name,
                          rgba=_numbers(material.get('baseColorFactor', (1, 1, 1, 1))),
                          specular='0.10', shininess='0.17')
            names.append(name)
        return names

    def attach(self, skins, body_name, materials):
        names = []
        for i, (part, material) in enumerate(zip(self.parts, materials)):
            name = f'{body_name}_skin_{i}'
            idle = self.idle[1][i][0]
            skin = ET.SubElement(skins, 'skin', name=name, group='1', material=material,
                                 vertex=_numbers(idle), texcoord=_numbers(part['uv']),
                                 face=_numbers(part['faces'], int))
            ET.SubElement(skin, 'bone', body=body_name, bindpos='0 0 0', bindquat='1 0 0 0',
                          vertid=_numbers(np.arange(len(idle)), int), vertweight=' '.join(['1'] * len(idle)))
            names.append(name)
        return names


class AvatarMotion:
    """Drive one skinned actor from its own recorded mocap root."""

    def __init__(self, avatar, model, body_name, skin_names, fps):
        self.avatar = avatar
        self.mocap_id = int(model.body(body_name).mocapid[0])
        self.buffers = []
        for name in skin_names:
            skin = model.skin(name)
            start, count = int(skin.vertadr[0]), int(skin.vertnum[0])
            self.buffers.append(model.skin_vert[start:start + count])
        self.previous_xy = None
        self.distance = 0.0
        self.blend = 0.0
        self.fps = fps

    @staticmethod
    def _interpolate(frames, phase):
        n = phase * (len(frames) - 1)
        i = min(int(n), len(frames) - 2)
        fraction = n - i
        return (1 - fraction) * frames[i] + fraction * frames[i + 1]

    def apply(self, data, frame):
        xy = tuple(data.mocap_pos[self.mocap_id, :2])
        step_m = 0.0 if self.previous_xy is None else float(np.linalg.norm(np.subtract(xy, self.previous_xy)))
        self.previous_xy = xy
        self.distance += step_m
        moving = min(1.0, step_m * self.fps / 0.42)
        self.blend += min(1.0, 1.0 / (0.20 * self.fps)) * (moving - self.blend)
        idle_duration, idle_parts = self.avatar.idle
        _, walk_parts = self.avatar.walk
        idle_phase = ((frame / self.fps) % idle_duration) / idle_duration
        walk_phase = (self.distance / 0.94) % 1.0
        for output, idle, walk in zip(self.buffers, idle_parts, walk_parts):
            output[:] = (
                (1 - self.blend) * self._interpolate(idle, idle_phase)
                + self.blend * self._interpolate(walk, walk_phase)
            )
