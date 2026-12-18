from rcpt_robot_interface.mock_walk import walk_state

PATH = [(1, 4), (2, 4), (3, 4), (3, 3)]   # 3 steps of 2 m


def test_starts_at_the_first_cell_with_the_whole_route_left():
    assert walk_state(PATH, 2.0, 1.0, 0.0) == ((1, 4), 6.0)


def test_moves_one_cell_per_completed_step():
    assert walk_state(PATH, 2.0, 1.0, 1.9)[0] == (1, 4)
    assert walk_state(PATH, 2.0, 1.0, 2.0) == ((2, 4), 4.0)
    assert walk_state(PATH, 2.0, 1.0, 5.0) == ((3, 4), 1.0)


def test_stops_at_the_goal():
    assert walk_state(PATH, 2.0, 1.0, 60.0) == ((3, 3), 0.0)
    assert walk_state([(5, 5)], 2.0, 1.0, 3.0) == ((5, 5), 0.0)
