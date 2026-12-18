"""Map presets for the surveyed reception in Isaac Sim."""
import os
from dataclasses import dataclass
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

SITES = ('g1_mainfloor', 'g1_mainfloor_realistic', 'hall_mu')


@dataclass(frozen=True)
class Site:
    places: Path
    parameters: Path
    nav_map: Path
    obstacle_xy: tuple[float, float] = (42.65, -11.02)
    destination: str = 'vending_machines'


def load_site(name):
    if name not in SITES:
        raise ValueError(f'Isaac Sim has no scene for {name!r}. Available sites: {", ".join(SITES)}')
    if name == 'hall_mu':
        navigation = Path(__file__).resolve().parents[1] / 'hall_mu/navigation'
        places = os.environ.get('RCPT_HALL_PLACES')
        return Site(
            Path(places) if places else navigation / 'places.yaml',
            Path(os.environ.get('RCPT_HALL_SITE_PARAMS', navigation / 'site.yaml')),
            navigation / 'map.yaml', obstacle_xy=(13.5, 2.0), destination='reception' if places else 'restroom',
        )
    share = Path(get_package_share_directory('rcpt_bringup'))
    places = Path(os.environ.get('RCPT_MAINFLOOR_PLACES', share / 'maps/g1_mainfloor.yaml'))
    return Site(places, share / 'config/site_g1_mainfloor.yaml',
                share / 'maps/g1_mainfloor/map.yaml')
