"""Furniture dimensions and MuJoCo geometry shared by both simulators."""

import math
import xml.etree.ElementTree as ET

FURNITURE_SIZES = {
    'chair': (0.48, 0.52, 0.93),
    'table': (0.90, 0.65, 0.76),
    'bin': (0.36, 0.34, 0.78),
    'box': (0.46, 0.36, 0.55),
}
OBJECT_BODY_PREFIX = 'case_object_'


def object_id(obj, index):
    return obj.id or f'object-{index + 1:02d}'


def add_objects(worldbody, objects, scan_group, *, architectural_finishes=False):
    for index, obj in enumerate(objects):
        yaw = math.radians(obj.yaw_deg) / 2
        body = ET.SubElement(
            worldbody, 'body', name=OBJECT_BODY_PREFIX + object_id(obj, index),
            pos=f'{obj.x_m} {obj.y_m} 0', quat=f'{math.cos(yaw)} 0 0 {math.sin(yaw)}',
        )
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
