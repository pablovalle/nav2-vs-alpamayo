"""Native MuJoCo furniture and generic case obstacles."""

from copy import deepcopy
import math
import xml.etree.ElementTree as ET

FURNITURE_SIZES = {
    'chair': (0.48, 0.52, 0.93),
    'table': (0.90, 0.65, 0.76),
    'bin': (0.36, 0.34, 0.78),
    'box': (0.46, 0.36, 0.55),
}
OBJECT_BODY_PREFIX = 'case_object_'
# MuJoCo's ray queries skip geoms with exactly zero opacity.
SCAN_COLLIDER_RGBA = '0 0 0 0.001'
HALL_ASSETS = {
    'hall_recycling_bin': 'recycling_bin_red',
    'hall_chair': 'chair',
    'hall_armchair': 'armchair',
    'hall_round_table': 'round_table',
    'hall_queue_post': 'queue_post',
}


def object_id(obj, index):
    return obj.id or f'object-{index + 1:02d}'


def _hall_furniture(body, assets, hall_root, asset, scan_group):
    """Load an environment MJCF archetype and its required materials and meshes."""
    try:
        name = HALL_ASSETS[asset]
    except KeyError:
        raise ValueError(f'unknown Mu Hall furniture asset {asset!r}') from None
    archetype = ET.parse(hall_root / 'assets' / 'objects' / f'{name}.xml').getroot().find('body')
    definitions = {}
    registered = set()
    if assets is not None:
        for filename in ('materials.xml', 'meshes.xml'):
            source = ET.parse(hall_root / 'scene' / filename).getroot().find('asset')
            definitions.update({(element.tag, element.get('name')): element for element in source})
        registered = {(element.tag, element.get('name')) for element in assets}

    def import_asset(kind, identifier):
        if assets is None:
            return
        key = kind, identifier
        if key in registered:
            return
        definition = deepcopy(definitions[key])
        if kind == 'material' and (texture := definition.get('texture')):
            import_asset('texture', texture)
        if file := definition.get('file'):
            directory = hall_root / 'assets'
            if kind == 'texture':
                directory /= 'textures'
            path = directory / file
            if not path.is_file():
                raise FileNotFoundError(path)
            definition.set('file', str(path))
        assets.append(definition)
        registered.add(key)

    for index, original in enumerate(archetype.findall('geom')):
        geom = deepcopy(original)
        geom.set('name', f"{body.get('name')}_{index}")
        for kind in ('mesh', 'material'):
            if identifier := geom.get(kind):
                import_asset(kind, identifier)
        if geom.get('contype') != '0' or geom.get('conaffinity') != '0':
            geom.set('group', str(scan_group))
            geom.set('rgba', SCAN_COLLIDER_RGBA)
        body.append(geom)


def add_objects(worldbody, objects, scan_group, *, architectural_finishes=False, assets=None, hall_root=None):
    for index, obj in enumerate(objects):
        yaw = math.radians(obj.yaw_deg) / 2
        body = ET.SubElement(
            worldbody, 'body', name=OBJECT_BODY_PREFIX + object_id(obj, index),
            pos=f'{obj.x_m} {obj.y_m} 0', quat=f'{math.cos(yaw)} 0 0 {math.sin(yaw)}',
        )
        if obj.asset:
            if architectural_finishes:
                from .mainfloor_scene import add_native_furniture
                add_native_furniture(body, assets, obj.asset, body.get('name'), scan_group)
            elif hall_root is not None:
                _hall_furniture(body, assets, hall_root, obj.asset, scan_group)
            else:
                raise ValueError(f'asset {obj.asset!r} requires its native simulation environment')
            continue
        height = obj.height_m
        physical = {'group': str(scan_group), 'contype': '1', 'conaffinity': '1'}
        if obj.type == 'cylinder':
            ET.SubElement(body, 'geom', type='cylinder', pos=f'0 0 {height / 2}',
                          size=f'{obj.radius_m} {height / 2}', rgba='0.9 0.39 0.12 1', **physical)
            continue

        width, depth, _ = FURNITURE_SIZES[obj.type]
        width, depth = obj.width_m or width, obj.depth_m or depth

        def box(part, x, y, bottom, top, w, d, color, material):
            finish = {'material': material} if architectural_finishes else {'rgba': color}
            ET.SubElement(
                body, 'geom', name=f'{body.get("name")}_{part}', type='box',
                pos=f'{x * width} {y * depth} {(top + bottom) * height / 2}',
                size=f'{w * width / 2} {d * depth / 2} {(top - bottom) * height / 2}',
                **finish, **physical,
            )

        wood, metal = '0.64 0.44 0.25 1', '0.23 0.25 0.28 1'
        if obj.type in ('chair', 'table'):
            is_chair = obj.type == 'chair'
            top = 0.49 if is_chair else 1.0
            underside = top - 0.06
            box('seat' if is_chair else 'top', 0, 0, underside, top, 1, 1, wood, 'mf_table')
            for leg, (x, y) in enumerate(((-0.40, -0.40), (-0.40, 0.40), (0.40, -0.40), (0.40, 0.40))):
                box(f'leg_{leg}', x, y, 0, top, 0.10, 0.09, metal, 'mf_frame')
            if is_chair:
                for post, x in enumerate((-0.40, 0.40)):
                    box(f'back_post_{post}', x, -0.43, top, 1, 0.09, 0.09, metal, 'mf_frame')
                box('back', 0, -0.43, 0.63, 1, 0.96, 0.10, wood, 'mf_table')
        elif obj.type == 'bin':
            box('body', 0, 0, 0, 0.94, 0.94, 0.94, '0.15 0.41 0.40 1', 'mf_bin')
            box('lid', 0, 0, 0.94, 1, 1, 1, metal, 'mf_frame')
        else:
            box('carton', 0, 0, 0, 1, 1, 1, '0.64 0.48 0.31 1', 'mf_kraft')
            tape = '0.78 0.65 0.45 1'
            ET.SubElement(body, 'geom', type='box', pos=f'0 0 {height + 0.0005}',
                          size=f'{width * 0.09} {depth / 2} 0.0005',
                          rgba=tape, group='1', contype='0', conaffinity='0')
