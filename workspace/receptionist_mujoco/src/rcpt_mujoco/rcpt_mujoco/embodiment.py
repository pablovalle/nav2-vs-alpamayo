"""Resolve robot selection and reject incompatible simulation models."""
from pathlib import Path
import yaml


def resolve_robot(robot, g1_root='', fidelity='legacy'):
    if robot == 'auto':
        resolved = 'g1' if g1_root else 'planar'
    elif robot not in ('planar', 'g1', 'go2'):
        raise ValueError('robot must be auto, planar, g1 or go2')
    else:
        resolved = robot
    if resolved == 'g1' and not g1_root:
        raise ValueError('the articulated G1 requires g1_root (Unitree RL Gym assets with motion.pt)')
    if resolved != 'g1' and g1_root:
        raise ValueError('g1_root may only be used with the G1')
    if fidelity in ('low', 'high') and resolved == 'planar':
        raise ValueError(
            f'Explicit fidelity ({fidelity!r}) requires an articulated robot (g1 with g1_root, or go2); '
            'PlanarWorld kinematic fallback is not permitted'
        )
    return resolved


def verify_g1_assets(g1_root):
    """Verify the articulated Unitree RL Gym G1 XML, YAML config, and motion.pt policy exist."""
    from .g1 import CONFIG, MODEL

    root = Path(g1_root).expanduser().resolve()
    model = root / MODEL
    config_path = root / CONFIG
    if not model.is_file():
        raise ValueError(f'could not find the Unitree RL Gym G1 XML model at {model}')
    if not config_path.is_file():
        raise ValueError(f'could not find the Unitree RL Gym G1 policy config at {config_path}')
    cfg = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    policy_template = cfg.get('policy_path', '')
    policy_path = Path(policy_template.replace('{LEGGED_GYM_ROOT_DIR}', str(root)))
    if not policy_template or not policy_path.is_file():
        raise ValueError(f'could not find the Unitree RL Gym G1 locomotion policy at {policy_path}')
    return root, model, config_path, policy_path


def resolve_models(robot, motion='auto', scan='auto', depth=False):
    if motion == 'auto':
        motion = 'ideal' if robot == 'go2' else 'g1'
    if scan == 'auto':
        scan = 'l1' if robot == 'go2' else 'g1'
    if motion not in ('g1', 'ideal') or scan not in ('g1', 'ideal', 'l1'):
        raise ValueError('invalid motion or scan model')
    if robot == 'go2' and (motion != 'ideal' or scan != 'l1' or depth):
        raise ValueError('Go2 requires its Walk-controlled plant, L1 scan model and no depth camera')
    if robot != 'go2' and scan == 'l1':
        raise ValueError('the L1 model requires the Go2')
    return motion, scan
