"""Resolve robot selection and reject incompatible simulation models."""


def resolve_robot(robot, g1_root=''):
    if robot == 'auto':
        return 'g1' if g1_root else 'planar'
    if robot not in ('planar', 'g1', 'go2'):
        raise ValueError('robot must be auto, planar, g1 or go2')
    if robot == 'g1' and not g1_root:
        raise ValueError('the articulated G1 requires g1_root')
    if robot != 'g1' and g1_root:
        raise ValueError('g1_root may only be used with the G1')
    return robot


def resolve_models(robot, motion='auto', scan='auto', depth=False):
    if motion == 'auto':
        motion = 'ideal' if robot == 'go2' else 'g1'
    if scan == 'auto':
        scan = 'l1' if robot == 'go2' else 'g1'
    if motion not in ('g1', 'ideal') or scan not in ('g1', 'ideal', 'l1'):
        raise ValueError('invalid motion or scan model')
    if robot == 'go2' and (motion != 'ideal' or scan != 'l1' or depth):
        raise ValueError('Go2 requires its L1, ground-truth odometry and no depth camera')
    if robot != 'go2' and scan == 'l1':
        raise ValueError('the L1 model requires the Go2')
    return motion, scan
