"""MR1: return to the existing starting point in the same simulation."""

from .scenario import Trial, variant


def generate(case, *, floor, **_):
    episode = variant(case, 'MR1')
    start = floor.resolve(case['start']['place'])
    destination = floor.resolve(case['oracle']['goal']['place'])
    if start is None or destination is None or start == destination:
        raise ValueError('MR1 requires two distinct named places')
    return_case = variant(case, 'MR1-return')
    return_case['start'] = {'place': destination}
    return_case['instruction'] = 'Llévame al punto de salida.'
    return_case['oracle']['goal'] = {'place': start}
    return_case['oracle'].pop('estimated_route_m', None)
    return Trial(episode, return_case=return_case)
