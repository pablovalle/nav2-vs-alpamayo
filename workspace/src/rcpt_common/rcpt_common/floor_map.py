"""Floor map: occupancy grid plus named places. Shared by routing, nlu, safety and the Nav2 escort adapter."""
from __future__ import annotations

import math
import unicodedata
from dataclasses import dataclass, field
from pathlib import Path

import yaml


def normalize(name: str) -> str:
    """Casefold, strip accents and surrounding whitespace so 'Secretaría ' == 'secretaria'."""
    name = unicodedata.normalize('NFKD', str(name).strip().casefold())
    return ''.join(c for c in name if not unicodedata.combining(c))


@dataclass
class FloorMap:
    grid: list[str]
    resolution_m: float
    start: str
    places: dict[str, tuple[int, int]]                   # canonical id -> (x, y)
    aliases: dict[str, str] = field(default_factory=dict)  # normalized alias -> canonical id
    poses: dict[str, tuple[float, float, float]] = field(default_factory=dict)  # id -> (x m, y m, yaw rad), map frame
    names: dict[str, dict[str, str]] = field(default_factory=dict)  # id -> spoken name per language ('en', 'es', 'es_art', 'eu')
    candidates: dict[str, dict[str, tuple[float, float, float]]] = field(default_factory=dict)
    ambiguities: dict[str, tuple[str, ...]] = field(default_factory=dict)
    semantic_groups: dict[str, dict] = field(default_factory=dict)
    selection_aliases: dict[str, str] = field(default_factory=dict)

    def resolve_group(self, name: str) -> str | None:
        key = normalize(name)
        return next((gid for gid, spec in self.semantic_groups.items()
                     if key in [normalize(gid), *map(normalize, spec.get('aliases', []))]), None)

    def resolve(self, name: str) -> str | None:
        """Canonical place id for a user-facing name or alias, or None if unknown."""
        key = normalize(name)
        return self.aliases.get(key)

    def is_free(self, x: int, y: int) -> bool:
        return 0 <= y < len(self.grid) and 0 <= x < len(self.grid[y]) and self.grid[y][x] != '#'


def load_floor_map(path: str | Path) -> FloorMap:
    data = yaml.safe_load(Path(path).read_text())
    catalog = None
    if data.get('destinations_file'):
        catalog = yaml.safe_load((Path(path).parent / data['destinations_file']).read_text())
        if catalog.get('units') != 'metres' or catalog.get('yaw_unit') != 'degrees':
            raise ValueError('destination catalog must use metres and yaw in degrees')
    grid = [row for row in data['grid'].splitlines() if row.strip()]
    places: dict[str, tuple[int, int]] = {}
    aliases: dict[str, str] = {}
    poses: dict[str, tuple[float, float, float]] = {}
    names: dict[str, dict[str, str]] = {}
    candidates: dict[str, dict[str, tuple[float, float, float]]] = {}
    selections = {}
    specs = catalog['places'] if catalog is not None else data['places']
    for pid, spec in specs.items():
        pid = str(pid)
        if catalog is not None:
            targets = {}
            for name, pose in spec['goals'].items():
                target = (float(pose['x']), float(pose['y']), math.radians(float(pose.get('yaw', 0))))
                if not all(map(math.isfinite, target)):
                    raise ValueError(f'non-finite destination {pid}/{name}')
                targets[str(name)] = target
            if not targets:
                raise ValueError(f'no goals for {pid}')
            candidates[pid] = targets
            poses[pid] = next(iter(targets.values()))
            ox, oy, yaw = data['grid_origin_m']
            if yaw != 0:
                raise ValueError('catalog routing grid currently requires zero grid yaw')
            resolution = float(data['resolution_m'])
            places[pid] = (math.floor((poses[pid][0]-ox)/resolution),
                           len(grid)-1-math.floor((poses[pid][1]-oy)/resolution))
        else:
            places[pid] = (int(spec['x']), int(spec['y']))
        if 'pose' in spec:  # metric goal for Nav2; yaw in degrees in the file
            pose = spec['pose']
            poses[pid] = (float(pose['x']), float(pose['y']), math.radians(float(pose.get('yaw', 0.0))))
        if 'names' in spec:  # what the robot says; not used for recognition (that is `aliases`)
            names[pid] = {str(k): str(v) for k, v in spec['names'].items()}
        for name in [pid, *spec.get('aliases', [])]:
            aliases[normalize(name)] = pid
        for name in spec.get('selection_aliases', []):
            key = normalize(name)
            if key in selections and selections[key] != pid:
                raise ValueError(f'duplicate selection alias {key!r}')
            selections[key] = pid
    metadata = catalog if catalog is not None else data
    groups = {gid:dict(spec, aliases=list(spec.get('aliases', [])))
              for gid,spec in metadata.get('semantic_groups', {}).items()}
    for alias, members in metadata.get('ambiguities', {}).items():
        gid = next((g for g,s in groups.items() if tuple(s['members'])==tuple(members)), normalize(alias))
        spec = groups.setdefault(gid, {'members':list(members),'aliases':[]})
        if normalize(alias)!=normalize(gid):spec['aliases'].append(alias)
    group_aliases = set()
    for gid, spec in groups.items():
        members = spec.get('members', [])
        if len(members) < 2 or len(set(members)) != len(members) or any(p not in places for p in members):
            raise ValueError(f'invalid semantic group {gid!r}')
        if gid in places or any(normalize(a) in aliases for a in [gid, *spec.get('aliases', [])]):
            raise ValueError(f'semantic group {gid!r} shadows a physical destination')
        keys = {normalize(a) for a in [gid, *spec.get('aliases', [])]}
        if group_aliases & keys:
            raise ValueError(f'duplicate semantic group alias in {gid!r}')
        group_aliases.update(keys)
        radius = float(spec.get('arrival_radius_m', 1.0))
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError(f'invalid arrival radius for {gid!r}')
    ambiguities = {normalize(k): tuple(v) for k,v in metadata.get('ambiguities', {}).items()}
    for gid, spec in groups.items():
        for alias in [gid, *spec.get('aliases', [])]:
            ambiguities[normalize(alias)] = tuple(spec['members'])
    fm = FloorMap(grid, float(data.get('resolution_m', 1.0)), str(data['start']), places, aliases, poses, names,
                  candidates, ambiguities, groups, selections)
    for pid, (x, y) in places.items():
        if not fm.is_free(x, y):
            raise ValueError(f'place {pid!r} at ({x},{y}) is not a free cell')
    if fm.start not in places:
        raise ValueError(f'start {fm.start!r} is not a place')
    return fm


def render_ascii(fm: FloorMap, robot: tuple[int, int] | None = None) -> str:
    """The grid as text: '#' wall, ' ' free, 'T' a place, 'R' the robot (also when it stands on a place)."""
    rows = [[' ' if c != '#' else '#' for c in row] for row in fm.grid]
    for x, y in fm.places.values():
        rows[y][x] = 'T'
    if robot is not None:
        rows[robot[1]][robot[0]] = 'R'
    return '\n'.join(''.join(r) for r in rows)
