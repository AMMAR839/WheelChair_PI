from types import SimpleNamespace

import numpy as np
import pytest

from ev_autonomy.goal_cells import nearby_goal


ORIGIN = SimpleNamespace(x=-.4, y=-.4)


@pytest.mark.parametrize('cost, observation', [(253, 0), (254, -1), (255, -1), (0, -1)])
def test_snap_to_connected_free_cell(cost, observation):
    costs = np.array([[0, 0, cost, 0, 0]])
    occupancy = np.array([[0, 0, observation, 0, 0]])
    target = nearby_goal(costs, occupancy, ORIGIN, .2, (0, 0), (.12, -.31), .4)
    assert target == pytest.approx((-.1, -.3))


def test_preserve_exact_click_on_connected_free_cell():
    costs = np.array([[0, 126, 0]])
    occupancy = np.zeros_like(costs)
    assert nearby_goal(costs, occupancy, ORIGIN, .2, (0, 0), (-.13, -.32), .4) == (-.13, -.32)


@pytest.mark.parametrize('clicked', [(-.1, -.3), (-.5, -.3), (.7, -.3)])
def test_reject_wall_outside_map_and_unknown_beyond_radius(clicked):
    costs = np.array([[0, 254, 255, 255, 255, 255]])
    occupancy = np.array([[0, 100, -1, -1, -1, -1]])
    assert nearby_goal(costs, occupancy, ORIGIN, .2, (0, 0), clicked, .4) is None


def test_keep_disconnected_diagonal_out_of_search():
    costs = np.array([[0, 254, 255], [254, 0, 255]])
    occupancy = np.array([[0, 100, -1], [100, 0, -1]])
    assert nearby_goal(costs, occupancy, ORIGIN, .2, (0, 0), (.1, -.1), .35) is None
