"""Survey-aligned architecture and video-derived details for the G1 main floor."""

from dataclasses import dataclass
import math
from pathlib import Path
from random import Random
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .furniture import SCAN_COLLIDER_RGBA

OVERHEAD_GROUP = 2
CEILING_GEOM = 'mf_ceiling'
Interval = tuple[float, float]
Footprint = tuple[Interval, Interval]


@dataclass(frozen=True)
class SurveyFit:
    yaw: float
    footprints: tuple[Footprint, ...]
    clear_returns: tuple[Footprint, ...]

    def remove_replaced_walls(self, occupied: np.ndarray, resolution: float, origin: tuple[float, ...]):
        """Suppress returns near fitted solids and retain all other occupied cells."""
        rows, cols = np.nonzero(occupied)
        x = (cols + 0.5) * resolution
        y = (occupied.shape[0] - rows - 0.5) * resolution
        ox, oy, map_yaw = origin
        c, s = math.cos(map_yaw), math.sin(map_yaw)
        wx, wy = ox + c * x - s * y, oy + s * x + c * y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        along, across = c * wx + s * wy, -s * wx + c * wy
        replaced = np.zeros(len(rows), dtype=bool)
        for footprints, pad in ((self.footprints, 3 * resolution), (self.clear_returns, 0)):
            for (u0, u1), (v0, v1) in footprints:
                replaced |= ((along >= u0 - pad) & (along <= u1 + pad) &
                             (across >= v0 - pad) & (across <= v1 + pad))
        occupied[rows[replaced], cols[replaced]] = False


def _values(*values):
    return ' '.join(f'{value:.7g}' for value in values)


def _element(parent, tag):
    found = parent.find(tag)
    return found if found is not None else ET.SubElement(parent, tag)


def _materials(root, texture_dir):
    assets = _element(root, 'asset')
    for name in ('corridor_tiles', 'corridor_veneer', 'veneer', 'sofa_fabric', 'plaster', 'stone', 'soil', 'bark'):
        ET.SubElement(assets, 'texture', name=f'mf_tex_{name}', type='2d',
                      file=str(texture_dir / f'{name}.png'))
    ET.SubElement(assets, 'texture', name='mf_controls', type='2d', file=str(texture_dir / 'machine_controls.png'))
    ET.SubElement(assets, 'material', name='mf_controls', texture='mf_controls', emission='0.28',
                  specular='0.16', shininess='0.37')
    for name, emission in (('vending_stock', 0.23), ('service_windows', 0.21),
                           ('restroom_plaques', 0.08), ('entrance_vestibule', 0.42),
                           ('portrait_secretariat', 0.08), ('portrait_cafe', 0.08),
                           ('hose_cabinet', 0.04), ('cylinder_label', 0.04), ('exhibition_board', 0.08),
                           ('exhibition_project', 0.08), ('fire_signs', 0.06)):
        ET.SubElement(assets, 'texture', name=f'mf_tex_{name}', type='2d',
                      file=str(texture_dir / f'{name}.png'))
        ET.SubElement(assets, 'material', name=f'mf_{name}', texture=f'mf_tex_{name}',
                      emission=str(emission), specular='0.08', shininess='0.18')
    materials = {
        'enamel': '0.78 0.075 0.044 1', 'stair_edge': '0.42 0.39 0.36 1',
        'plaster': '0.87 0.87 0.81 1', 'ceiling': '0.68 0.70 0.70 1',
        'seam': '0.40 0.39 0.35 1', 'light': '0.97 0.98 1 1',
        'skylight': '0.76 0.83 0.84 1', 'metal': '0.54 0.60 0.61 1',
        'door': '0.18 0.20 0.21 1', 'frame': '0.26 0.29 0.30 1',
        'display_glass': '0.62 0.73 0.76 0.07', 'glass': '0.48 0.65 0.64 0.21', 'opal': '0.74 0.83 0.81 0.8',
        'office_glow': '0.88 0.72 0.42 1', 'planter': '0.24 0.26 0.25 1',
        'cap': '0.77 0.76 0.68 1', 'tread': '0.58 0.54 0.49 1',
        'earth': '0.15 0.20 0.11 1', 'trunk': '0.33 0.29 0.18 1',
        'leaf_0': '0.13 0.31 0.13 1', 'leaf_1': '0.24 0.42 0.17 1',
        'leaf_2': '0.33 0.49 0.22 1', 'leaf_3': '0.19 0.38 0.19 1',
        'upholstery': '0.88 0.84 0.72 1', 'table': '0.78 0.75 0.62 1',
        'orange': '0.79 0.33 0.17 1', 'red': '0.59 0.16 0.24 1',
        'yellow': '0.85 0.68 0.12 1', 'turquoise': '0.12 0.55 0.58 1',
        'blue': '0.20 0.44 0.64 1', 'window_back': '0.24 0.29 0.28 1',
        'cabinet': '0.10 0.114 0.128 1', 'gasket': '0.052 0.057 0.063 1',
        'steel': '0.57 0.60 0.62 1', 'powder_coat': '0.15 0.16 0.17 1',
        'paper_cup': '0.86 0.81 0.71 1', 'ceiling_grid': '0.63 0.64 0.61 1',
        'cafe_laminate': '0.85 0.79 0.61 1', 'stool_seat': '0.22 0.24 0.23 1',
        'planter_fascia': '0.30 0.30 0.28 1', 'planter_rim': '0.80 0.78 0.72 1',
    }
    materials.update(tiles='1 1 1 1', oak='1 1 1 1', kraft='0.75 0.56 0.36 1', bin='0.15 0.41 0.40 1')
    # For 2D textures with texuniform, repeat counts are per metre.
    finishes = {
        'tiles': ('corridor_tiles', '0.416667 0.416667'), 'oak': ('corridor_veneer', '1.0 0.85'),
        'plaster': ('plaster', '1.1 1.1'), 'ceiling': ('plaster', '1.4 1.4'),
        'upholstery': ('sofa_fabric', '1 1'), 'table': ('veneer', '2.0 1.4'),
        'planter': ('stone', '2 2'), 'tread': ('stone', '2 2'), 'cap': ('stone', '2 2'),
        'earth': ('soil', '2.5 2.5'), 'trunk': ('bark', '3 2'),
        'kraft': ('plaster', '3 3'), 'bin': ('plaster', '4 4'),
    }
    materials.update(upholstery='0.87 0.83 0.77 1', earth='0.9 0.9 0.9 1', trunk='1 1 1 1',
                     ceiling='0.87 0.88 0.87 1', table='0.98 0.94 0.89 1', planter='0.43 0.47 0.45 1')
    # Coated sheet metal, glass and polished stone carry narrower highlights than cloth or soil.
    gloss = {'enamel': (0.42, 0.55), 'glass': (0.78, 0.85), 'opal': (0.38, 0.52), 'metal': (0.76, 0.60),
             'tiles': (0.36, 0.47), 'oak': (0.19, 0.36), 'frame': (0.31, 0.46),
             'cafe_laminate': (0.16, 0.31), 'planter_fascia': (0.22, 0.34),
             'door': (0.22, 0.35), 'table': (0.35, 0.46), 'steel': (0.67, 0.49),
             'cabinet': (0.22, 0.38), 'display_glass': (0.78, 0.85), 'powder_coat': (0.2, 0.33)}
    for name, rgba in materials.items():
        specular, shininess = gloss.get(name, (0.08, 0.18))
        mat = ET.SubElement(assets, 'material', name=f'mf_{name}', rgba=rgba,
                            specular=str(specular), shininess=str(shininess),
                            emission='0.55' if name in ('light', 'skylight') else '0')
        if name in finishes:
            tex, repeat = finishes[name]
            mat.attrib.update(texture=f'mf_tex_{tex}', texuniform='true', texrepeat=repeat)


def _robot_finishes(world, assets):
    pelvis = world.find('body[@name="pelvis"]')
    if pelvis is None:
        return
    for name, specular, gloss in (('shell', '0.48', '0.52'), ('rubber', '0.08', '0.15'),
                                   ('visor', '0.82', '0.84')):
        ET.SubElement(assets, 'material', name=f'mf_robot_{name}', specular=specular, shininess=gloss)
    for geom in pelvis.iter('geom'):
        mesh = geom.get('mesh', '')
        if mesh == 'head_link':
            finish = 'visor'
        elif 'rubber' in mesh or 'ankle_roll' in mesh:
            finish = 'rubber'
        else:
            finish = 'shell'
        geom.set('material', f'mf_robot_{finish}')
    from .rgb_camera import add_g1_head_camera_mount_xml
    add_g1_head_camera_mount_xml(pelvis, group='1')


def _foliage_mesh(assets, name, blades):
    """Build a two-sided canopy of tapering, folded blades in metres."""
    vertices, faces = [], []
    for origin, angle, length, width, lift, droop in blades:
        c, s = math.cos(angle), math.sin(angle)
        start = len(vertices)
        for section in range(7):
            t = section / 6
            span = width * (0.015 + math.sin(math.pi * t)**0.8)
            for side in (-1, 0, 1):
                x = length * t
                y = side * span
                z = lift * t - droop * t * t + (1 - abs(side)) * span * 0.38
                vertices.append((origin[0] + c*x - s*y, origin[1] + s*x + c*y, origin[2] + z))
        for j in range(6):
            for k in range(2):
                i = start + j*3 + k
                faces.extend(((i, i+3, i+1), (i+1, i+3, i+4)))
    ET.SubElement(assets, 'mesh', name=name, inertia='shell',
                  vertex=' '.join(_values(*v) for v in vertices),
                  face=' '.join(str(i) for face in faces for i in face))


def _plant_assets(root):
    assets = root.find('asset')
    rng = Random(1847)
    for variant in range(3):
        blades = [((0, 0, 0), i*2.39996 + rng.uniform(-0.3, 0.3),
                   rng.uniform(0.14, 0.29), rng.uniform(0.023, 0.05),
                   rng.uniform(0.30, 0.60), rng.uniform(0.15, 0.34)) for i in range(11)]
        _foliage_mesh(assets, f'mf_rosette_{variant}', blades)
    frond = []
    for i in range(11):
        t = (i + 1) / 13
        length = 0.20 * math.sin(math.pi * t)**0.65 + 0.05
        for side in (-1, 1):
            frond.append(((t*0.63, 0, 0.55*t - 0.53*t*t), side * (1.18 - t*0.45),
                          length, 0.016, 0.09, 0.21))
    _foliage_mesh(assets, 'mf_pinnae', frond)


def _rounded_box_mesh(assets, name, half_size, radius):
    """A rounded box with explicit UVs on all six sides."""
    half = np.asarray(half_size)
    core = half - radius
    vertices, faces, uv = [], [], []
    for axis in range(3):
        a, b = (axis+1) % 3, (axis+2) % 3
        coords = [(-half[i], -half[i]+radius/2, -core[i], core[i], half[i]-radius/2, half[i])
                  for i in (a, b)]
        for sign in (-1, 1):
            start = len(vertices)
            for j, y in enumerate(coords[1]):
                for i, x in enumerate(coords[0]):
                    point = np.zeros(3)
                    point[axis], point[a], point[b] = sign*half[axis], sign*x, y
                    closest = np.clip(point, -core, core)
                    normal = point - closest
                    vertices.append(closest + radius*normal/np.linalg.norm(normal))
                    uv.append((x, y))
                    if i and j:
                        k = start + 6*j+i
                        faces.extend(((k-7, k-6, k), (k-7, k, k-1)))
    ET.SubElement(assets, 'mesh', name=name, vertex=' '.join(_values(*v) for v in vertices),
                  texcoord=' '.join(_values(*v) for v in uv), face=' '.join(_values(*f) for f in faces))


def _sofa_mesh(assets):
    """Extrude a single upholstered seat and back with rounded profile corners."""
    corners = np.array([(-0.413, 0.15), (0.407, 0.15), (0.400, 0.445),
                        (-0.128, 0.427), (-0.221, 0.816), (-0.416, 0.816)])
    profile = []
    for i, corner in enumerate(corners):
        before = corners[i - 1] - corner
        after = corners[(i + 1) % len(corners)] - corner
        start = corner + before * (0.057 / np.linalg.norm(before))
        end = corner + after * (0.057 / np.linalg.norm(after))
        for t in np.linspace(0, 1, 7):
            profile.append((1 - t)**2 * start + 2 * t * (1 - t) * corner + t**2 * end)

    # The end bevel shrinks towards a point inside both the seat and the back.
    center = np.array([-0.30, 0.32])
    rings = ((-0.886, 0.93), (-0.879, 0.965), (-0.864, 0.992), (-0.850, 1),
             (0.850, 1), (0.864, 0.992), (0.879, 0.965), (0.886, 0.93))
    count = len(profile)
    vertices = [(x, *(center + scale * (point - center))) for x, scale in rings for point in profile]
    uv = [(x, i / count) for x, _ in rings for i in range(count)]
    faces = []
    for ring in range(len(rings) - 1):
        for i in range(count):
            a = ring * count + i
            b = ring * count + (i + 1) % count
            faces.extend(((a, b, b + count), (a, b + count, a + count)))
    for ring, reverse in ((0, True), (len(rings) - 1, False)):
        x = rings[ring][0]
        cap = len(vertices)
        vertices.append((x, *center))
        uv.append((x, 0.5))
        for i in range(count):
            a, b = ring * count + i, ring * count + (i + 1) % count
            faces.append((cap, b, a) if reverse else (cap, a, b))
    ET.SubElement(assets, 'mesh', name='mf_sofa_upholstered',
                  vertex=' '.join(_values(*v) for v in vertices),
                  texcoord=' '.join(_values(*v) for v in uv),
                  face=' '.join(_values(*f) for f in faces))


def _cup_mesh(assets):
    """Revolve the paper wall, top rim and inset interior of a vending cup."""
    profile = ((0.024, 0.0), (0.037, 0.09), (0.038, 0.093), (0.034, 0.093),
               (0.022, 0.005))
    steps = 32
    vertices = [(r * math.cos(i * math.tau / steps), r * math.sin(i * math.tau / steps), z)
                for r, z in profile for i in range(steps)]
    faces = []
    for section in range(len(profile) - 1):
        for i in range(steps):
            a = section * steps + i
            b = section * steps + (i + 1) % steps
            faces.extend(((a, b, b + steps), (a, b + steps, a + steps)))
    inner = (len(profile) - 1) * steps
    faces.extend((inner, inner + i, inner + i + 1) for i in range(1, steps - 1))
    faces.extend((0, i + 1, i) for i in range(1, steps - 1))
    ET.SubElement(assets, 'mesh', name='mf_coffee_cup', vertex=' '.join(_values(*v) for v in vertices),
                  face=' '.join(_values(*f) for f in faces))


class _Layout:
    def __init__(self, world, assets, yaw, scan_group):
        self.assets = assets
        self.world = world
        self.yaw = yaw
        self.scan_group = scan_group
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        self.footprints = []
        self.stairwells = []

    def point(self, u, v, z):
        return self.c * u - self.s * v, self.s * u + self.c * v, z

    def geom(self, name, shape, finish, *, solid=False, overhead=False, **attrs):
        return ET.SubElement(self.world, 'geom', name=f'mf_{name}', type=shape, material=f'mf_{finish}',
                             group=str(self.scan_group if solid else OVERHEAD_GROUP if overhead else 1),
                             contype='1' if solid else '0', conaffinity='1' if solid else '0', **attrs)

    def box(self, name, along, across, height, finish, *, solid=False, overhead=False):
        dims = (along, across, height)
        if any(end <= start for start, end in dims):
            raise ValueError(f'invalid dimensions for main-floor feature {name!r}')
        if solid:
            self.footprints.append((tuple(along), tuple(across)))
        center = self.point(*((a + b) / 2 for a, b in dims))
        half = [(b - a) / 2 for a, b in dims]
        return self.geom(name, 'box', finish, solid=solid, overhead=overhead, pos=_values(*center),
                         size=_values(*half), quat=_values(math.cos(self.yaw / 2), 0, 0, math.sin(self.yaw / 2)))

    def panel(self, name, left, right, height, uv, finish):
        """Map a texture across a vertical architectural surface."""
        u0, top, u1, bottom = uv
        width = math.dist(left, right)
        h = height[1] - height[0]
        verts = [(0, 0, 0), (width, 0, 0), (width, 0, h), (0, 0, h), (width/2, 0.003, h/2)]
        mesh = f'mf_{name}_mesh'
        ET.SubElement(self.assets, 'mesh', name=mesh, vertex=' '.join(_values(*v) for v in verts),
                      texcoord=_values(u0, bottom, u1, bottom, u1, top, u0, top, (u0+u1)/2, (top+bottom)/2),
                      face='0 1 2 0 2 3 1 0 4 2 1 4 3 2 4 0 3 4')
        yaw = self.yaw + math.atan2(right[1] - left[1], right[0] - left[0])
        self.geom(name, 'mesh', finish, mesh=mesh, pos=_values(*self.point(*left, height[0])),
                  quat=_values(math.cos(yaw/2), 0, 0, math.sin(yaw/2)))

    def rod(self, name, a, b, radius, finish):
        self.geom(name, 'capsule', finish, size=_values(radius),
                  fromto=_values(*self.point(*a), *self.point(*b)))

    def prop_mesh(self, name, mesh, u, v, z, finish, *, angle=0):
        yaw = self.yaw + angle
        self.geom(name, 'mesh', finish, mesh=f'mf_{mesh}', pos=_values(*self.point(u, v, z)),
                  quat=_values(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))

    def cylinder(self, name, u, v, height, radius, finish, *, solid=False):
        bottom, top = height
        self.geom(name, 'cylinder', finish, solid=solid, pos=_values(*self.point(u, v, (top + bottom) / 2)),
                  size=_values(radius, (top - bottom) / 2))

    def wall(self, name, points, finish, height):
        for index, ((u0, v0), (u1, v1)) in enumerate(zip(points, points[1:])):
            du, dv = u1 - u0, v1 - v0
            length = math.hypot(du, dv)
            if not length or (du and dv):
                raise ValueError(f'main-floor wall {name!r} must use orthogonal segments')
            # Build out away from the walkable side of the fitted inner face.
            nu, nv = dv / length, -du / length
            thickness = 0.14
            along = (min(u0, u1) + min(0, nu * thickness), max(u0, u1) + max(0, nu * thickness))
            across = (min(v0, v1) + min(0, nv * thickness), max(v0, v1) + max(0, nv * thickness))
            part = f'{name}_{index}'
            self.box(part, along, across, (0, height), finish, solid=True)
            if finish == 'oak':
                # Give the vertical veneer an explicit UV frame; primitive 2D projection
                # otherwise samples one horizontal scan line across the entire wall.
                offset = 0.0008
                self.panel(f'{part}_veneer', (u1 - nu*offset, v1 - nv*offset),
                           (u0 - nu*offset, v0 - nv*offset), (0.01, height),
                           (0, 0, length / 1.19, height / 2.72), finish='oak')
            if finish == 'oak' and du:
                self.box(f'{part}_skirting', (min(u0, u1), max(u0, u1)), (v0 - 0.005, v0 + 0.013),
                         (0.012, 0.084), 'seam')
                for seam, u in enumerate(np.arange(min(u0, u1) + 0.93, max(u0, u1), 1.19)):
                    self.box(f'{part}_joint_{seam}', (u, u + 0.005), (v0, v0 + 0.002),
                             (0.086, height), 'seam')

    def planter(self, name, along, across, rng):
        a, b = along
        near, far = across
        self.box(name, along, across, (0, 0.92), 'planter_fascia', solid=True)
        self.box(f'{name}_soil', (a + 0.075, b - 0.075), (near + 0.08, far - 0.08), (0.923, 0.957), 'earth')
        for side, strip in enumerate(((near - 0.025, near + 0.10), (far - 0.10, far + 0.025))):
            self.box(f'{name}_rim_{side}', (a - 0.025, b + 0.025), strip, (0.92, 0.963), 'planter_rim')
        for side, end in enumerate((a, b)):
            self.box(f'{name}_end_{side}', (end - 0.05, end + 0.05), across, (0.92, 0.963), 'planter_rim')
        self.box(f'{name}_base_trim', along, (near - 0.005, near + 0.001), (0.018, 0.044), 'steel')
        for index, u in enumerate(np.arange(a + 1.18, b - 0.10, 1.18)):
            self.box(f'{name}_fascia_joint_{index}', (u, u + 0.003), (near - 0.002, near),
                     (0.045, 0.92), 'frame')
        for index, u in enumerate(np.arange(a + 0.28, b - 0.2, 0.29)):
            for row, v in enumerate(np.linspace(near + 0.22, far - 0.22, 6)):
                yaw = rng.uniform(0, math.tau) + self.yaw
                self.geom(f'{name}_plant_{index}_{row}', 'mesh', f'leaf_{rng.randrange(4)}',
                          mesh=f'mf_rosette_{(index + row) % 3}',
                          pos=_values(*self.point(u + rng.uniform(-0.10, 0.10), v + rng.uniform(-0.07, 0.07), 0.956)),
                          quat=_values(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))
        for index, u in enumerate(np.arange(a + 1.05, b - 0.65, 2.75)):
            v, z = (near + far) / 2 + rng.uniform(-0.18, 0.25), rng.uniform(1.87, 2.52)
            self.rod(f'{name}_stem_{index}', (u + 0.11, v, 0.96), (u, v, z), 0.027, 'trunk')
            azimuth = rng.uniform(0, math.tau)
            for leaf in range(7):
                angle = azimuth + leaf * math.tau / 7
                du, dv = 0.57 * math.cos(angle), 0.57 * math.sin(angle)
                self.rod(f'{name}_rachis_{index}_{leaf}', (u, v, z),
                         (u + du*0.6, v + dv*0.6, z + 0.14), 0.007, 'leaf_1')
                yaw = angle + self.yaw
                self.geom(f'{name}_frond_{index}_{leaf}', 'mesh', f'leaf_{(leaf + index) % 4}',
                          mesh='mf_pinnae', pos=_values(*self.point(u, v, z)),
                          quat=_values(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))

    def stair_waist(self, name, along, across, bottom, top):
        a, b = along
        near, far = across
        pitch = math.atan2(top-bottom, far-near)
        cy, sy = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        self.geom(name, 'box', 'plaster',
                  pos=_values(*self.point((a+b)/2, (near+far)/2, (bottom+top)/2 - 0.09)),
                  size=_values((b-a)/2 + 0.004, math.hypot(far-near, top-bottom)/2, 0.122),
                  quat=_values(cy*cp, cy*sp, sy*sp, sy*cp))

    def stairs(self, name, along, across, steps, gallery_return=False):
        a, b = along
        near, far = across
        run, rise = (far - near) / steps, 0.165
        self.stair_waist(f'{name}_soffit', along, across, 0, steps*rise)
        for step in range(steps):
            v, z = near + step * run, (step + 1) * rise
            self.box(f'{name}_step_{step}', along, (v, v + run), (max(0, z-rise-0.06), z), 'tread', solid=True)
            self.box(f'{name}_nosing_{step}', along, (v - 0.009, v + 0.020), (z - 0.018, z + 0.001), 'stair_edge')
            for strip, offset in enumerate((0.035, 0.051)):
                self.box(f'{name}_groove_{step}_{strip}', (a+0.035, b-0.035), (v+offset, v+offset+0.006),
                         (z, z+0.0015), 'stair_edge')
        landing_end = min(far + 0.96, 6.58) if gallery_return else far + 0.58
        self.box(f'{name}_landing', along, (far, landing_end), (steps * rise - 0.12, steps * rise), 'tread')
        for side, u in enumerate((a + 0.043, b - 0.043)):
            for rail, offset in enumerate((0.62, 0.94)):
                start = (u, near + 0.06, rise + offset)
                end = (u, far - run + 0.06, steps * rise + offset)
                self.rod(f'{name}_rail_{side}_{rail}', start, end, 0.022, 'steel')
                self.rod(f'{name}_landing_rail_{side}_{rail}', end,
                         (u, far + (0.08 if gallery_return and side == 1 else 0.53), end[2]), 0.022, 'steel')
            self.rod(f'{name}_rail_bend_{side}', (u, near + 0.06, rise + 0.62),
                     (u, near + 0.06, rise + 0.94), 0.022, 'steel')
            for post, step in enumerate((*range(0, steps-1, 3), steps-1)):
                v, z = near + step * run + 0.06, (step + 1) * rise
                self.rod(f'{name}_post_{side}_{post}', (u, v, z), (u, v, z + 0.94), 0.018, 'steel')
                self.cylinder(f'{name}_flange_{side}_{post}', u, v, (z, z+0.009), 0.038, 'steel')

        if gallery_return:
            self.return_flight(name, along, far, landing_end, steps * rise)

    def return_flight(self, name, along, far, landing_end, landing_z):
        a, b = along
        end = 2*b - a
        self.stairwells.append((a, end))
        self.box(f'{name}_turn', (b, end), (far, landing_end), (landing_z-0.12, landing_z), 'tread')
        count = 7
        run, rise = 0.275, (2.91-landing_z)/count
        near = far - count*run
        self.stair_waist(f'{name}_return_soffit', (b, end), (near, far), 2.91, landing_z)
        for i in range(count):
            v, z = far - (i+1)*run, landing_z + (i+1)*rise
            self.box(f'{name}_return_step_{i}', (b, end), (v, v+run), (z-rise-0.055, z), 'tread')
        self.box(f'{name}_upper_landing', (b, end), (min(3.63, near)-0.52, near), (2.71, 2.91), 'plaster')
        self.box(f'{name}_gallery_link', (end, end+0.96), (min(3.63, near)-0.52, 3.63),
                 (2.71, 2.91), 'plaster')
        for side, u in enumerate((b+0.045, end-0.045)):
            for rail, h in enumerate((0.62, 0.94)):
                self.rod(f'{name}_return_rail_{side}_{rail}', (u, far-0.06, landing_z+rise+h),
                         (u, near+run-0.06, 2.91+h), 0.022, 'steel')
            for i in (0, 3, 6):
                v, z = far-i*run-0.06, landing_z+(i+1)*rise
                self.rod(f'{name}_return_post_{side}_{i}', (u, v, z), (u, v, z+0.94), 0.018, 'steel')
        # Protect the open edge facing the atrium; the far side exits onto the gallery.
        v = min(3.63, near)-0.495
        self.rod(f'{name}_upper_guard', (b+0.045, v, 3.85), (end-0.045, v, 3.85), 0.023, 'steel')
        for i, u in enumerate((b+0.045, end-0.045)):
            self.rod(f'{name}_upper_guard_post_{i}', (u, v, 2.91), (u, v, 3.85), 0.018, 'steel')

    def fire_station(self, name, along, across, cabinet):
        u, wall = along, across
        v = wall + 0.123
        self.cylinder(f'{name}_bottle', u, v, (0.28, 0.716), 0.092, 'enamel', solid=True)
        self.geom(f'{name}_shoulder', 'ellipsoid', 'enamel', size='0.092 0.092 0.057',
                  pos=_values(*self.point(u, v, 0.714)))
        self.cylinder(f'{name}_boot', u, v, (0.25, 0.30), 0.094, 'gasket')
        self.cylinder(f'{name}_valve', u, v, (0.755, 0.792), 0.030, 'steel')
        self.rod(f'{name}_lever', (u-0.026, v, 0.79), (u+0.071, v, 0.835), 0.012, 'enamel')
        self.rod(f'{name}_grip', (u-0.022, v, 0.785), (u+0.075, v, 0.791), 0.010, 'enamel')
        hose = [(0, 0.764), (0.090, 0.74), (0.135, 0.664), (0.145, 0.558),
                (0.125, 0.462), (0.074, 0.361)]
        for i, ((x0,z0), (x1,z1)) in enumerate(zip(hose, hose[1:])):
            self.rod(f'{name}_hose_{i}', (u+x0, v, z0), (u+x1, v, z1), 0.010, 'gasket')
        # Three tangent strips wrap the photographed label around the cylinder.
        for i in range(3):
            ends = [(u + 0.096*math.sin(a), v + 0.096*math.cos(a))
                    for a in (0.72 - i*0.48, 0.72 - (i+1)*0.48)]
            self.panel(f'{name}_label_{i}', *ends, (0.314, 0.652), (i/3, 0, (i+1)/3, 1), 'cylinder_label')
        if cabinet:
            self.panel(f'{name}_signs', (u+1.00, wall+0.016), (u-0.21, wall+0.016),
                       (1.98, 2.31), (0, 0, 1, 1), 'fire_signs')
            self.box(f'{name}_cabinet', (u+0.19, u+0.94), (wall, wall+0.22),
                     (0.035, 1.59), 'steel', solid=True)
            self.panel(f'{name}_reel_front', (u+0.936, wall+0.225), (u+0.194, wall+0.225),
                       (0.045, 1.58), (0, 0, 1, 1), 'hose_cabinet')

    def door(self, name, along, across, width):
        a, b = along - width / 2, along + width / 2
        if name.startswith('toilets_'):
            for side, u in enumerate((a - 0.027, b + 0.004)):
                self.box(f'{name}_jamb_{side}', (u, u + 0.026), (across, across + 0.050), (0, 2.17), 'metal')
            self.box(f'{name}_header', (a - 0.027, b + 0.030), (across, across + 0.050), (2.13, 2.17), 'metal')
            self.box(f'{name}_interior', (a, b), (across + 0.005, across + 0.012), (0.016, 2.13), 'door')
            self.box(f'{name}_return', (a + 0.025, a + 0.09), (across + 0.012, across + 0.036),
                     (0.016, 2.13), 'frame')
            sign = (.014, .12, .48, .88) if name.endswith('_west') else (.52, .12, .986, .88)
            self.panel(f'{name}_sign', (a - 0.062, across + 0.008), (a - 0.215, across + 0.008),
                       (1.42, 1.57), sign, 'restroom_plaques')
            return
        self.box(f'{name}_frame', (a - 0.045, b + 0.045), (across, across + 0.041), (0, 2.17), 'frame')
        self.box(f'{name}_leaf', (a, b), (across + 0.041, across + 0.044), (0.025, 2.11), 'door')
        self.box(f'{name}_glass', (a + 0.21, b - 0.22), (across + 0.045, across + 0.051), (1.30, 1.85), 'opal')
        self.box(f'{name}_lockplate', (b - 0.125, b - 0.071), (across + 0.048, across + 0.063),
                 (0.91, 1.07), 'metal')
        self.rod(f'{name}_spindle', (b - 0.096, across + 0.060, 1.02),
                 (b - 0.096, across + 0.094, 1.02), 0.013, 'metal')
        self.rod(f'{name}_handle', (b - 0.19, across + 0.09, 1.02), (b - 0.065, across + 0.09, 1.02), 0.012, 'metal')

    def entrance(self, along, across):
        a, b = across
        center = (a + b) / 2
        self.box('entrance_glass', (along - 0.047, along), across, (0, 2.67), 'glass', solid=True)
        for index, v in enumerate((a, center, b)):
            self.box(f'entrance_post_{index}', (along - 0.082, along + 0.027), (v - 0.031, v + 0.031),
                     (0, 2.68), 'frame')
        for i, v in enumerate((center - 0.16, center + 0.16)):
            self.rod(f'entrance_pull_{i}', (along + 0.093, v, 0.87), (along + 0.093, v, 1.29), 0.013, 'metal')
            for j, z in enumerate((0.91, 1.25)):
                self.rod(f'entrance_mount_{i}_{j}', (along, v, z), (along + 0.093, v, z), 0.011, 'metal')
        for index, z in enumerate((0.07, 2.13, 2.67)):
            self.box(f'entrance_bar_{index}', (along - 0.082, along + 0.025), across, (z - 0.026, z + 0.026), 'frame')
        self.panel('entrance_vestibule', (along - 0.25, a - 0.27), (along - 0.25, b + 0.27),
                   (0.0, 2.82), (0, 0, 1, 1), 'entrance_vestibule')

    def service_window(self, along, across):
        a, b = along
        self.box('service_base', along, (across, across + 0.13), (0, 2.34), 'frame')
        self.box('service_counter', (a - 0.06, b + 0.06), (across - 0.01, across + 0.26), (0.91, 0.985), 'metal')
        self.box('service_backdrop', (a + 0.06, b - 0.06), (across + 0.131, across + 0.137), (1.02, 2.24), 'office_glow')
        self.panel('office_interior', (b - 0.06, across + 0.143), (a + 0.06, across + 0.143),
                    (1.02, 2.24), (0, 0, 1, 1), 'service_windows')
        self.box('service_glazing', (a + 0.06, b - 0.06), (across + 0.147, across + 0.151), (1.02, 2.24), 'glass')
        for index, u in enumerate((a + 0.05, b - 0.05)):
            self.box(f'service_mullion_{index}', (u - 0.018, u + 0.018), (across + 0.143, across + 0.161),
                     (0.991, 2.26), 'metal')

    def vending(self, along, across, machines):
        width = (along[1] - along[0]) / len(machines)
        front, back = across
        a, b = along
        fascia = (front - 0.020, front + 0.075)
        self.box('vending_surround_header', (a - 0.068, b + 0.068), fascia, (2.04, 2.18), 'plaster')
        for index, u in enumerate((a - 0.038, a + 2 * width, b + 0.038)):
            self.box(f'vending_surround_post_{index}', (u - 0.032, u + 0.032), fascia, (0, 2.04), 'plaster')
        for index, kind in enumerate(machines):
            left = along[0] + index * width + 0.018
            right = left + width - 0.036
            name = f'vending_{index}' if kind == 'snacks' else f'coffee_machine_{index}'
            cabinet = (left, right)
            # The recessed front is built into the cabinet, with a base, sides and lintel.
            self.box(f'{name}_body', cabinet, (front + 0.25, back), (0.10, 2.02), 'cabinet')
            self.box(f'{name}_plinth', (left + 0.025, right - 0.025),
                     (front + 0.05, back - 0.015), (0.02, 0.115), 'gasket')
            self.box(f'{name}_header', cabinet, (front, back), (1.94, 2.045), 'cabinet')
            self.box(f'{name}_lower', cabinet, (front + 0.20, back), (0.10, 0.42), 'cabinet')
            for side, u in enumerate((left, right - 0.042)):
                self.box(f'{name}_side_{side}', (u, u + 0.042), (front, back), (0.11, 1.94), 'cabinet')
                self.box(f'{name}_trim_{side}', (u + 0.006, u + 0.012),
                         (front - 0.004, front + 0.003), (0.13, 1.94), 'steel')
            if kind == 'snacks':
                self.snack_display(name, index, left, right, front)
            elif kind == 'coffee':
                self.coffee_dispenser(name, left, right, front)
            else:
                raise ValueError(f'Unknown main-floor vending machine type {kind!r}')

    def snack_display(self, name, index, left, right, front):
        x0, x1 = left + 0.057, right - 0.215
        for side, u in enumerate((x0 + 0.012, x1 - 0.017)):
            self.box(f'{name}_display_led_{side}', (u, u + 0.005),
                     (front + 0.033, front + 0.036), (0.58, 1.89), 'light')
        self.panel(f'{name}_stock', (x0, front + 0.071), (x1, front + 0.071), (0.54, 1.91),
                   ((index + 0.004) / 3, 0, (index + 0.996) / 3, 1), 'vending_stock')
        for side, u in enumerate((x0, x1)):
            self.box(f'{name}_window_seal_{side}', (u - 0.009, u + 0.009),
                     (front + 0.005, front + 0.021), (0.53, 1.93), 'gasket')
        self.box(f'{name}_glass', (x0, x1), (front + 0.012, front + 0.016), (0.54, 1.91), 'display_glass')
        self.box(f'{name}_controls', (right - 0.198, right - 0.042),
                 (front, front + 0.245), (0.42, 1.94), 'cabinet')
        self.panel(f'{name}_screen', (right - 0.183, front - 0.007), (right - 0.055, front - 0.007),
                   (1.38, 1.57), (0.68, 0.08, 0.98, 0.49), 'controls')
        self.box(f'{name}_reader', (right - 0.158, right - 0.079), (front - 0.014, front - 0.001),
                 (1.002, 1.082), 'gasket')
        self.box(f'{name}_reader_indicator', (right - 0.137, right - 0.102), (front - 0.016, front - 0.014),
                 (1.060, 1.067), 'turquoise')
        for row in range(4):
            for col in range(3):
                u = right - 0.177 + 0.039 * col
                z = 1.11 + 0.045 * row
                self.box(f'{name}_key_{row}_{col}', (u, u + 0.027), (front - 0.006, front + 0.002),
                         (z, z + 0.023), 'steel')
        self.box(f'{name}_pickup', (left + 0.098, x1), (front + 0.003, front + 0.2),
                 (0.20, 0.42), 'gasket')
        self.rod(f'{name}_pickup_pull', (left + 0.12, front - 0.002, 0.40),
                 (x1 - 0.024, front - 0.002, 0.40), 0.009, 'steel')

    def coffee_dispenser(self, name, left, right, front):
        center = (left + right) / 2
        opening = (center - 0.202, center + 0.202)
        for side, span in enumerate(((left + 0.04, opening[0]), (opening[1], right - 0.04))):
            self.box(f'{name}_fascia_{side}', span, (front, front + 0.258), (0.12, 1.94), 'steel')
        self.box(f'{name}_selection', opening, (front, front + 0.25), (1.15, 1.94), 'cabinet')
        self.panel(f'{name}_menu', (center - 0.184, front - 0.007), (center + 0.184, front - 0.007),
                   (1.30, 1.85), (0.02, 0.02, 0.63, 0.98), 'controls')
        self.box(f'{name}_base_door', opening, (front, front + 0.25), (0.115, 0.76), 'powder_coat')
        self.box(f'{name}_alcove_back', opening, (front + 0.23, front + 0.251), (0.76, 1.15), 'gasket')
        self.box(f'{name}_alcove_light', (center - 0.15, center + 0.15),
                 (front + 0.055, front + 0.065), (1.14, 1.148), 'light')
        self.box(f'{name}_drip_tray', opening, (front - 0.008, front + 0.232), (0.756, 0.78), 'steel')
        for slot in range(9):
            u = center - 0.157 + slot * 0.039
            self.box(f'{name}_grille_{slot}', (u, u + 0.014), (front + 0.018, front + 0.21),
                     (0.78, 0.781), 'gasket')
        self.cylinder(f'{name}_nozzle', center, front + 0.12, (1.08, 1.16), 0.024, 'steel')
        self.prop_mesh(f'{name}_cup', 'coffee_cup', center, front + 0.12, 0.781, 'paper_cup')
        self.cylinder(f'{name}_coffee', center, front + 0.12, (0.864, 0.866), 0.032, 'trunk')

    def lounge_seating(self, along, sofa_rows, coffee_tables_across):
        near, far = sofa_rows
        if not near < coffee_tables_across < far:
            raise ValueError('Main-floor coffee tables must sit between the sofa rows')
        for index, u in enumerate(along):
            self.sofa(f'sofa_{index}_aisle', u, near, flip=False)
            self.sofa(f'sofa_{index}_wall', u, far, flip=True)
            self.lounge_table(f'lounge_table_{index}', u, coffee_tables_across)

    def lounge_table(self, name, u, v):
        self.prop_mesh(f'{name}_top', 'lounge_table_top', u, v, 0.409, 'table')
        for side, du in enumerate((-0.375, 0.375)):
            x = u + du
            for leg, dv in enumerate((-0.19, 0.19)):
                self.rod(f'{name}_leg_{side}_{leg}', (x, v + 1.1 * dv, 0.016),
                         (x, v + dv, 0.391), 0.014, 'powder_coat')
            self.rod(f'{name}_rail_{side}', (x, v - 0.21, 0.023), (x, v + 0.21, 0.023), 0.014, 'powder_coat')

    def sofa(self, name, u, v, *, flip):
        self.prop_mesh(f'{name}_body', 'sofa_upholstered', u, v, 0, 'upholstery', angle=math.pi if flip else 0)
        for side, du in enumerate((-0.79, 0.79)):
            for leg, dv in enumerate((-0.27, 0.27)):
                self.rod(f'{name}_leg_{side}_{leg}', (u + du, v + dv, 0.016),
                         (u + 0.94 * du, v + 0.92 * dv, 0.19), 0.020, 'powder_coat')

    def cafe_table(self, name, u, v):
        self.prop_mesh(f'{name}_base', 'cafe_base', u, v, 0.022, 'steel')
        self.cylinder(f'{name}_post', u, v, (0.034, 1.054), 0.039, 'steel')
        self.prop_mesh(f'{name}_edge', 'cafe_edge', u, v, 1.056, 'powder_coat')
        self.prop_mesh(f'{name}_top', 'cafe_top', u, v, 1.065, 'cafe_laminate')

    def cafe_stool(self, name, x, y, *, facing):
        c, s = math.cos(facing), math.sin(facing)
        self.prop_mesh(f'{name}_base', 'stool_base', x, y, 0.022, 'steel', angle=facing)
        self.prop_mesh(f'{name}_stem', 'stool_stem', x, y, 0.368, 'steel', angle=facing)
        self.prop_mesh(f'{name}_footrest', 'stool_footrest', x + 0.095 * c, y + 0.095 * s,
                       0.248, 'steel', angle=facing)
        self.prop_mesh(f'{name}_seat', 'stool_seat', x, y, 0.721, 'stool_seat', angle=facing)
        self.prop_mesh(f'{name}_lip', 'stool_lip', x - 0.147 * c, y - 0.147 * s,
                       0.748, 'stool_seat', angle=facing)

    def cafe_seating(self, tables):
        for index, u in enumerate(tables):
            name, v = f'cafe_{index}', 2.27
            self.cafe_table(name, u, v)
            # Diagonal seating preserves a gap between neighbouring sets of stools.
            for stool in range(4):
                angle = (2 * stool + 1) * math.pi / 4
                self.cafe_stool(f'{name}_stool_{stool}', u + 0.54 * math.cos(angle), v + 0.54 * math.sin(angle),
                                facing=angle + math.pi)

    def architecture(self):
        self.box('ceiling', (-7.14, 64), (-3.79, 0.86), (2.72, 2.88), 'ceiling', overhead=True)
        self.box('lobby_ceiling', (-7.14, 0.14), (0.86, 4.72), (2.72, 2.88), 'ceiling', overhead=True)
        self.box('atrium_skylight', (-5.02, 62.08), (0.85, 5.75), (5.18, 5.24), 'skylight', overhead=True)
        self.box('atrium_roof_edge', (-1.95, 62.08), (5.75, 6.61), (5.18, 5.24), 'plaster', overhead=True)
        # Split the gallery slab and balustrade at the stair openings.
        start = -1.95
        for index, (stop, next_start) in enumerate([*sorted(self.stairwells), (62.06, 62.06)]):
            self.box(f'upper_walkway_{index}', (start, stop), (3.63, 5.75),
                     (2.71, 2.91), 'plaster', overhead=True)
            self.rod(f'upper_rail_{index}', (start, 3.635, 3.92), (stop, 3.635, 3.92), 0.029, 'metal')
            count = math.ceil((stop-start)/1.18)
            for panel in range(count):
                left, right = start + panel*(stop-start)/count, start + (panel+1)*(stop-start)/count
                self.box(f'upper_glass_{index}_{panel}', (left+0.018, right-0.018), (3.625, 3.644),
                         (2.91, 3.87), 'glass')
                self.rod(f'upper_post_{index}_{panel}', (left, 3.636, 2.90), (left, 3.636, 3.92), 0.015, 'metal')
            start = next_start
        # This backing closes the rendered atrium. The ground-floor survey defines its collision geometry.
        self.box('atrium_backdrop', (-1.95, 62.08), (6.59, 6.73), (0, 5.19), 'plaster')
        self.box('atrium_upper_infill', (-1.95, 62.08), (5.72, 5.75), (2.91, 5.19), 'plaster')
        self.box('atrium_far_end', (62.07, 62.19), (1.32, 6.60), (0, 5.18), 'plaster')
        self.box('atrium_lobby_end', (-2.06, -1.94), (4.55, 6.60), (2.73, 5.18), 'plaster')
        for index, v in enumerate(np.arange(-3.74, 0.84, 0.59)):
            self.box(f'ceiling_runner_{index}', (-7.1, 63.98), (v, v + 0.009),
                     (2.715, 2.72), 'ceiling_grid', overhead=True)
        for index, u in enumerate(np.arange(-6.52, 63.6, 1.17)):
            self.box(f'ceiling_join_{index}', (u, u + 0.006), (-3.78, 0.85),
                     (2.717, 2.721), 'ceiling_grid', overhead=True)
        for index, u in enumerate(np.arange(-5.9, 63.1, 2.34)):
            self.box(f'light_reveal_{index}', (u - 0.023, u + 0.653), (-0.883, -0.227),
                     (2.690, 2.72), 'ceiling_grid', overhead=True)
            self.box(f'light_{index}', (u, u + 0.63), (-0.86, -0.25),
                     (2.688, 2.722), 'light', overhead=True)
            self.box(f'skylight_frame_{index}', (u, u + 0.064), (0.85, 5.75),
                     (5.155, 5.181), 'metal', overhead=True)
            if u > -1.95:
                self.box(f'upper_window_{index}', (u, u + 1.73), (5.704, 5.719), (3.46, 4.67), 'skylight')
        colors = ('orange', 'plaster', 'red', 'plaster', 'yellow', 'turquoise')
        for index, u in enumerate(np.arange(21.62, 38.52, 0.52)):
            self.box(f'color_panel_{index}', (u, u + 0.49), (4.614, 4.649), (0.19, 2.60), colors[(index // 4) % 6])
        for index, (u, v) in enumerate(((0.20, 2.03), (17.29, 5.49), (21.48, 4.62),
                                        (38.65, 4.53), (47.95, 4.86), (61.58, 3.64))):
            self.box(f'atrium_column_{index}', (u - 0.13, u + 0.13), (v - 0.13, v + 0.13), (0, 5.19), 'plaster')

        for i, (u, artwork) in enumerate(((24.1, 'exhibition_project'), (27.7, 'exhibition_board'))):
            self.panel(f'exhibit_{i}', (u, 4.601), (u+1.13, 4.601), (0.83, 2.10),
                       (0, 0, 1, 1), artwork)

    def camera(self, name, eye, target):
        p, q = np.array(self.point(*eye)), np.array(self.point(*target))
        forward = (q - p) / np.linalg.norm(q - p)
        right = np.cross(forward, (0, 0, 1))
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        ET.SubElement(self.world, 'camera', name=f'mf_{name}', pos=_values(*p), xyaxes=_values(*right, *up), fovy='54')


def add_native_furniture(body, assets, asset, body_name, scan_group):
    """Place a copy of the surveyed University furniture in the case."""
    layout = _Layout(body, assets, 0.0, scan_group)
    builders = {
        'lounge_sofa': (layout.sofa, {'flip': False}),
        'lounge_table': (layout.lounge_table, {}),
        'cafe_table': (layout.cafe_table, {}),
        'cafe_stool': (layout.cafe_stool, {'facing': 0.0}),
    }
    try:
        build, options = builders[asset]
    except KeyError:
        raise ValueError(f'unknown University furniture asset {asset!r}') from None
    build(body_name, 0.0, 0.0, **options)
    for geom in body.findall('geom'):
        collider = dict(geom.attrib, name=geom.get('name') + '_collision',
                        group=str(scan_group), contype='1', conaffinity='1', rgba=SCAN_COLLIDER_RGBA)
        collider.pop('material', None)
        ET.SubElement(body, 'geom', collider)


def add_mainfloor(tree: ET.ElementTree, spec: Path, scan_group: int) -> SurveyFit:
    """Add surveyed walls and static architectural detail to either robot model."""
    config = yaml.safe_load(spec.read_text(encoding='utf-8'))
    root = tree.getroot()
    world = root.find('worldbody')
    assert world is not None
    _materials(root, spec.parent.parent / 'scenes' / 'textures')
    _robot_finishes(world, root.find('asset'))
    _plant_assets(root)
    assets = root.find('asset')
    _sofa_mesh(assets)
    _rounded_box_mesh(assets, 'mf_lounge_table_top', (0.51, 0.271, 0.018), 0.011)
    for name, size, radius in (
        ('cafe_base', (0.225, 0.225, 0.014), 0.012),
        ('cafe_edge', (0.417, 0.385, 0.012), 0.011),
        ('cafe_top', (0.416, 0.384, 0.008), 0.007),
        ('stool_base', (0.151, 0.151, 0.012), 0.01),
        ('stool_stem', (0.027, 0.027, 0.34), 0.003),
        ('stool_footrest', (0.12, 0.079, 0.009), 0.007),
        ('stool_seat', (0.169, 0.161, 0.018), 0.017),
        ('stool_lip', (0.022, 0.159, 0.021), 0.019),
    ):
        _rounded_box_mesh(assets, f'mf_{name}', size, radius)
    _cup_mesh(assets)
    floor = world.find('geom[@name="floor"]')
    floor.set('material', 'mf_tiles')
    floor.attrib.pop('rgba', None)
    light = world.find('light')
    light.attrib.update(directional='true', dir='0.22 -0.64 -0.73', diffuse='0.43 0.46 0.50',
                        ambient='0.15 0.16 0.18', specular='0.15 0.16 0.18', castshadow='false')
    visual = _element(root, 'visual')
    _element(visual, 'headlight').attrib.update(ambient='0.33 0.32 0.30', diffuse='0.12 0.115 0.105',
                                               specular='0.04 0.04 0.04')
    _element(visual, 'quality').attrib.update(shadowsize='2048', offsamples='4')
    _element(visual, 'global').attrib.update(offwidth='1920', offheight='1080')
    ET.SubElement(root.find('asset'), 'texture', type='skybox', builtin='gradient', width='256', height='1536',
                  rgb1='0.50 0.65 0.80', rgb2='0.83 0.85 0.85')
    scene = _Layout(world, root.find('asset'), math.radians(config['yaw_deg']), scan_group)
    for i, along in enumerate((-4, 10, 25, 40, 56)):
        ET.SubElement(world, 'light', name=f'mf_atrium_daylight_{i}', pos=_values(*scene.point(along, 2.7, 4.90)),
                      dir=_values(*scene.point(0.16, -0.62, -0.77)), diffuse='0.52 0.50 0.44',
                      specular='0.50 0.47 0.41', attenuation='0.75 0.025 0.006', cutoff='78',
                      exponent='1.2', castshadow='true')
    ET.SubElement(world, 'light', name='mf_lobby_daylight', pos=_values(*scene.point(-6.9, -0.1, 2.45)),
                  dir=_values(*scene.point(0.75, -0.26, -0.48)), diffuse='0.53 0.58 0.63',
                  specular='0.21 0.24 0.26', attenuation='0.82 0.04 0.018',
                  cutoff='77', exponent='1', castshadow='false')
    for wall in config['walls']:
        scene.wall(**wall, height=config['wall_height_m'])
    rng = Random(25)
    for planter in config['planters']:
        scene.planter(**planter, rng=rng)
    for stairs in config['stairs']:
        scene.stairs(**stairs)
    for door in config['doors']:
        scene.door(**door)
    for station in config.get('fire_stations', ()):
        scene.fire_station(**station)
    for mural in config.get('murals', ()):
        a, b = mural['along']
        v = mural['across'] + 0.016
        scene.panel(mural['name'], (b, v), (a, v), (0.085, 2.70), (0, 0, 1, 1), mural['name'])
    scene.entrance(**config['entrance_door'])
    scene.service_window(**config['service_window'])
    scene.vending(**config['vending'])
    scene.lounge_seating(**config['lounge_seating'])
    scene.cafe_seating(config['cafe_tables'])
    scene.architecture()
    scene.camera('storage_corridor', (55.8, -0.32, 1.56), (45.0, 0.31, 1.38))
    scene.camera('vending_bay', (45.6, 0.27, 1.55), (38.4, 2.11, 1.38))
    scene.camera('lounge', (30.6, 0.08, 1.62), (22.4, 2.9, 1.31))
    scene.camera('lounge_detail', (29.9, 2.98, 1.52), (23.5, 3.06, 0.61))
    scene.camera('vending_detail', (43.6, 0.25, 1.62), (41.75, 2.95, 1.04))
    scene.camera('secretariat', (14.3, 0.14, 1.54), (6.1, -0.6, 1.43))
    scene.camera('entrance', (-0.46, -0.44, 1.55), (-7.1, 0.02, 1.34))
    scene.camera('restrooms', (-2.8, -0.80, 1.57), (-5.65, -3.55, 1.36))
    clear_returns = tuple((tuple(area['along']), tuple(area['across'])) for area in config['clear_returns'])
    return SurveyFit(scene.yaw, tuple(scene.footprints), clear_returns)
