from pathlib import Path

from rcpt_common.floor_map import load_floor_map
from rcpt_routing.astar import astar, describe_path

MAP = Path(__file__).parents[2] / 'rcpt_bringup' / 'maps' / 'example_floor.yaml'


def test_straight_line():
    grid = ['.....']
    assert astar(grid, (0, 0), (4, 0)) == [(i, 0) for i in range(5)]
    assert describe_path(astar(grid, (0, 0), (4, 0)), 2.0) == ['Walk 8 m']


def test_blocked_goal_returns_none():
    assert astar(['.#.'], (0, 0), (2, 0)) is None


def test_turns():
    grid = ['...', '##.', '##.']
    steps = describe_path(astar(grid, (0, 0), (2, 2)), 1.0)
    assert steps == ['Walk 2 m', 'Turn right', 'Walk 2 m']


def test_every_place_reachable_from_start():
    fm = load_floor_map(MAP)
    for pid, cell in fm.places.items():
        assert astar(fm.grid, fm.places[fm.start], cell) is not None, pid


def test_plan_route_example_map():
    from rcpt_routing.planner import plan_route
    fm = load_floor_map(MAP)
    plan = plan_route(fm, 'entrance', 'Biblioteca')
    assert plan.success and plan.directions and plan.distance_m > 0
    assert plan.waypoints[0] == '1,4' and plan.waypoints[-1] == '9,3'
    assert not plan_route(fm, 'entrance', 'narnia').success


def test_plan_route_from_a_cell_and_from_the_destination():
    from rcpt_routing.planner import plan_route
    fm = load_floor_map(MAP)
    plan = plan_route(fm, '9,3', '2.14')   # the robot at the library
    assert plan.success and plan.waypoints[0] == '9,3' and plan.distance_m == 12.0
    here = plan_route(fm, '9,3', 'library')
    assert here.success and here.directions == [] and here.distance_m == 0.0
    assert not plan_route(fm, '0,0', 'library').success   # a wall


def test_fewest_turns_among_shortest_paths():
    grid = ['.' * 6 for _ in range(12)]        # open field: many equally short paths, only some are one jog
    path = astar(grid, (0, 0), (3, 10))
    assert len(path) == 14                     # still the shortest (Manhattan 13 moves)
    assert len(describe_path(path, 1.0)) == 3  # walk, one turn, walk


def test_turn_cost_never_lengthens_a_route():
    # the only way around the wall is a staircase; fewer turns must not win over a shorter path
    grid = ['....',
            '.##.',
            '.##.',
            '....']
    assert len(astar(grid, (0, 0), (3, 3))) == 7
