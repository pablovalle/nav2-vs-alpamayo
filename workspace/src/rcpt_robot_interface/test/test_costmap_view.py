import numpy as np

from rcpt_robot_interface.costmap_view import costly_only


def test_keeps_costly_and_lethal_cells_only():
    out = costly_only([-1, 0, 10, 24, 25, 60, 99, 100], min_cost=25)
    assert out.tolist() == [0, 0, 0, 0, 25, 60, 99, 100] and out.dtype == np.int8


def test_unknown_is_hidden_and_threshold_is_a_parameter():
    assert costly_only([-1, 5, 50], 1).tolist() == [0, 5, 50]
    assert costly_only(np.array([-1, 5, 50], dtype=np.int8), 60).tolist() == [0, 0, 0]
