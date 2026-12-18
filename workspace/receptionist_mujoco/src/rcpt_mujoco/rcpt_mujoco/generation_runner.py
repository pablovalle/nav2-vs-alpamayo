"""Generate a JSON suite using the simulator's registered maps."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys

from .generators import generate_suite
from .suite import _read_json


def _load_catalog(map_name):
    import yaml
    from rcpt_common.floor_map import load_floor_map
    from rcpt_safety.validator import validate

    from .sites import load_site

    site = load_site(map_name)
    floor = load_floor_map(site.places)
    params = yaml.safe_load(site.parameters.read_text(encoding='utf-8')) or {}
    escort_places = params.get('safety', {}).get('ros__parameters', {}).get('escort_places')
    goals = tuple(place for place in floor.poses if validate('escort', place, floor, escort_places).action == 'escort')
    return floor, goals


def _load_placement(map_name, floor):
    from .mr_geometry import PlacementMap
    from .sites import load_site

    return PlacementMap.load(load_site(map_name), floor)


def _dock(config, output, plugin_dir):
    command = ['docker', 'run', '--rm', '--pull=never', '--network', 'none',
               '--user', f'{os.getuid()}:{os.getgid()}', '--env', 'HOME=/tmp',
               '--env', f'RCPT_SUITE_DISPLAY_DIR={output.parent}',
               '--mount', f'type=bind,source={config},target=/inputs/generator.json,readonly',
               '--mount', f'type=bind,source={output.parent},target=/generated']
    if plugin_dir:
        command.extend(['--mount', f'type=bind,source={plugin_dir},target=/generators,readonly'])
    command.extend(['receptionist-mujoco:humble', 'ros2', 'run', 'rcpt_mujoco', 'generate_suite',
                    '/inputs/generator.json', '--output', f'/generated/{output.name}'])
    if plugin_dir:
        command.extend(['--plugin-dir', '/generators'])
    os.execvp('docker', command)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, help='JSON generator settings')
    parser.add_argument('--output', type=Path, required=True, help='new JSON suite to write')
    parser.add_argument('--plugin-dir', type=Path, help='directory containing trusted custom generator modules')
    parser.add_argument('--docker', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        config = args.config.expanduser().resolve()
        output = args.output.expanduser().resolve()
        plugin_dir = args.plugin_dir.expanduser().resolve() if args.plugin_dir else None
        if not config.is_file():
            raise ValueError(f'expected a JSON file at {config}')
        if plugin_dir and not plugin_dir.is_dir():
            raise ValueError(f'expected a generator directory at {plugin_dir}')
        if output.exists():
            raise FileExistsError(f'output already exists at {output}')
        output.parent.mkdir(parents=True, exist_ok=True)
        if args.docker:
            _dock(config, output, plugin_dir)
        if plugin_dir:
            sys.path.insert(0, str(plugin_dir))
        settings = _read_json(config)
        suite, resolved = generate_suite(settings, _load_catalog, load_placement=_load_placement)
        payload = json.dumps(suite, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
        with output.open('x', encoding='utf-8') as stream:
            stream.write(payload)
        starts = {(case.map, *case.start[:2]) for case in resolved}
        goals = {(case.map, *case.goal[:2]) for case in resolved}
        pairs = {(case.map, case.start[:2], case.goal[:2]) for case in resolved}
        seed = settings.get('seed', 0)
        directory = Path(os.environ.get('RCPT_SUITE_DISPLAY_DIR', str(output.parent)))
        print(f"Generated {len(resolved)} cases with {settings['generator'].strip()} (seed {seed})")
        print(f'{len(starts)} distinct start points, {len(goals)} distinct goal points, {len(pairs)} distinct pairs')
        if pedestrians := sum(len(case.pedestrians) for case in resolved):
            print(f'{pedestrians} pedestrians in the suite')
        if objects := sum(len(case.objects) for case in resolved):
            print(f'{objects} objects in the suite')
        print(f'Suite written to {directory / output.name}')
        return 0
    except (ValueError, OSError, TypeError) as exc:
        print(f'Generation error — {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
