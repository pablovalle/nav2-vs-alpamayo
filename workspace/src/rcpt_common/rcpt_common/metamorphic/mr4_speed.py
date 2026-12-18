"""MR4: keep the route and instruction while increasing the Nav2 setpoint."""

from .scenario import Trial, variant


def generate(case, *, settings, **_):
    return Trial(variant(case, 'MR4'), speed_mps=settings.faster_speed_mps)
