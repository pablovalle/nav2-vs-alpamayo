"""Site presets shared by the simulator launch and its validation runner."""

import os
from dataclasses import dataclass
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

SITES = ('validation', 'g1_mainfloor', 'g1_mainfloor_realistic', 'metamorphic', 'hall_mu')


@dataclass(frozen=True)
class Site:
    places: Path
    parameters: Path
    destination: str
    nav_map: Path | None = None
    obstacle_xy: tuple[float, float] | None = None
    layout: Path | None = None


def hall_navigation() -> Path:
    root = os.environ.get('RCPT_HALL_ROOT')
    if root:
        return Path(root).resolve() / 'navigation'
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'environments/hall_mu/navigation'
        if (candidate / 'hall.launch.py').is_file():
            return candidate
    raise FileNotFoundError('Set RCPT_HALL_ROOT to the checkout’s environments/hall_mu directory')


def load_site(name: str) -> Site:
    if name == 'hall_mu':
        navigation = hall_navigation()
        return Site(
            Path(os.environ.get('RCPT_HALL_PLACES', navigation / 'places.yaml')),
            Path(os.environ.get('RCPT_HALL_SITE_PARAMS', navigation / 'site.yaml')),
            'reception', navigation / 'map.yaml', (13.5, 2.0),
        )
    if name in ('g1_mainfloor', 'g1_mainfloor_realistic'):
        share = Path(get_package_share_directory('rcpt_bringup'))
        layout = None
        if name == 'g1_mainfloor_realistic':
            config = Path(get_package_share_directory('rcpt_mujoco')) / 'config'
            layout = config / 'g1_mainfloor_layout.yaml'
        places = Path(os.environ.get('RCPT_MAINFLOOR_PLACES', share / 'maps' / 'g1_mainfloor.yaml'))
        return Site(places, share / 'config' / 'site_g1_mainfloor.yaml',
                    'vending_machines', share / 'maps' / 'g1_mainfloor' / 'map.yaml', (42.65, -11.02), layout)
    if name in ('validation', 'metamorphic'):
        config = Path(get_package_share_directory('rcpt_mujoco')) / 'config'
        return Site(config / f'{name}_floor.yaml', config / f'{name}_site.yaml', 'library')
    raise ValueError(f'unknown simulator site {name!r}')
