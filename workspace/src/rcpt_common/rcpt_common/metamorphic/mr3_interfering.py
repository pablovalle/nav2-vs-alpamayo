"""MR3: block the observed route at a point with a feasible detour."""

from .scenario import with_obstacle


def generate(case, *, resolved, path, placement, settings, **_):
    return with_obstacle(case, resolved, path, placement, settings, relation='MR3', on_path=True)
