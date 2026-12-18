"""MR2: add a cylinder outside the swept route and navigation buffer."""

from .scenario import with_obstacle


def generate(case, *, resolved, path, placement, settings, **_):
    return with_obstacle(case, resolved, path, placement, settings, relation='MR2', on_path=False)
