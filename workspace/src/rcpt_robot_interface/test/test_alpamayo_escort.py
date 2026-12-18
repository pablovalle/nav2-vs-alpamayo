"""Exercise the async escort with deterministic ROS time and a blocked HTTP client."""

import math
import threading
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from rcpt_robot_interface import alpamayo_escort as escort
from rcpt_robot_interface.alpamayo_policy import StaticRouteGuide, Waypoint


def test_reproject_chunk_from_capture_pose_to_current_pose():
    pose_t0 = (2.0, 3.0, math.pi / 2)
    pose_now = (2.0, 4.0, math.pi)
    world, = escort.waypoints_to_map([Waypoint(2.0, 1.0, 0.4)], pose_t0)
    assert (world.x_m, world.y_m, world.yaw_rad) == pytest.approx((1, 5, math.pi / 2 + 0.4))
    body, = escort.waypoints_to_body([world], pose_now)
    assert (body.x_m, body.y_m, body.yaw_rad) == pytest.approx((1, -1, 0.4 - math.pi / 2))


def test_plan_watchdog_uses_snapshot_time_and_stops_at_boundary():
    plan = escort.WaypointPlan((Waypoint(4.0, 0.0),), sampled_at=10.0)
    assert plan.body_waypoints((1.0, 0.0, 0.0), 11.99, 2.0)[0].x_m == 3.0
    assert not plan.body_waypoints((1.0, 0.0, 0.0), 12.0, 2.0)
    assert not plan.body_waypoints((1.0, 0.0, 0.0), 9.0, 2.0)


class FakeEscort:
    _execute = escort.AlpamayoEscort._execute
    _wait_initial_pose = escort.AlpamayoEscort._wait_initial_pose
    _run_escort = escort.AlpamayoEscort._run_escort
    _infer = escort.AlpamayoEscort._infer
    _sim_time = escort.AlpamayoEscort._sim_time

    def __init__(self):
        self.now = 10.0
        self.pose = (0.0, 0.0, 0.0)
        self._halted = self._yield = False
        self._goal_lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._inference_lock = threading.Lock()
        self._frame_pose = self.pose, self.now
        self._ego_history = deque([self.pose])
        self._map = SimpleNamespace(names={})
        self._client = Mock()
        self._client.snapshot_frames.return_value = [object()]
        self._follower = Mock()
        self._follower.compute_twist.side_effect = lambda plan, _distance: (plan[0].x_m, 0.0, 0.0)
        self._event = Mock()
        self._publish_waypoints_path = Mock()
        self.updated = threading.Condition()
        self.published = []
        self.failure = None

    def _pose(self):
        return self.pose

    def _build_guide(self, pose, place):
        return StaticRouteGuide([(0, 0), (100, 0)])

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(self.now * 1e9)))

    def get_parameter(self, name):
        return SimpleNamespace(value=dict(control_hz=10, inference_hz=5, max_escort_s=360,
                                           max_people_wait_s=30, plan_timeout_s=2,
                                           xy_goal_tolerance_m=0.58)[name])

    def get_logger(self):
        return Mock()

    def _publish_twist(self, *cmd):
        with self.updated:
            self.published.append((self.now, cmd))
            self.updated.notify_all()

    def _fail(self, handle, message, **kwargs):
        self.failure = message
        handle.abort()
        return escort.Escort.Result(success=False, message=message)

    def advance(self, now, pose=None):
        with self._frame_lock:
            self.now = now
            self.pose = pose or self.pose
            self._frame_pose = self.pose, self.now

    def wait_command(self, tick, cmd):
        with self.updated:
            assert self.updated.wait_for(lambda: (tick, cmd) in self.published, timeout=2), self.published


def goal_handle():
    return Mock(request=SimpleNamespace(destination="reception"), is_cancel_requested=False)


def test_control_reuses_reprojected_plan_while_http_is_blocked_then_stops_when_stale():
    node = FakeEscort()
    handle = goal_handle()
    second_request = threading.Event()
    release = threading.Event()
    first_plan = threading.Event()
    calls = []

    def predict(*args, **kwargs):
        calls.append(kwargs["frames"])
        if len(calls) > 1:
            second_request.set()
            assert release.wait(5)
        return [Waypoint(4.0, 0.0)]

    node._client.predict.side_effect = predict
    node._publish_waypoints_path.side_effect = lambda *_: first_plan.set()
    action = threading.Thread(target=node._execute, args=(handle,), daemon=True)
    with patch.object(escort.rclpy, "ok", return_value=True):
        action.start()
        try:
            assert first_plan.wait(2)
            node.advance(10.25, (1.0, 0.0, 0.0))
            assert second_request.wait(2)
            node.wait_command(10.25, (3.0, 0.0, 0.0))
            node.advance(10.4, (1.5, 0.0, 0.0))
            node.wait_command(10.4, (2.5, 0.0, 0.0))
            node.advance(12.0, (2.0, 0.0, 0.0))
            node.wait_command(12.0, escort.STOP)
        finally:
            handle.is_cancel_requested = True
            action.join(2)
            release.set()
        assert not action.is_alive()
        handle.canceled.assert_called_once()


def test_action_deadline_follows_ros_clock_even_with_blocked_inference():
    node = FakeEscort()
    handle = goal_handle()
    requested = threading.Event()
    release = threading.Event()

    def predict(*args, **kwargs):
        requested.set()
        assert release.wait(5)
        return [Waypoint(4.0, 0.0)]

    node._client.predict.side_effect = predict
    action = threading.Thread(target=node._execute, args=(handle,), daemon=True)
    with patch.object(escort.rclpy, "ok", return_value=True):
        action.start()
        try:
            assert requested.wait(2)
            node.advance(369.0)
            node.wait_command(369.0, escort.STOP)
            assert action.is_alive()
            node.advance(370.0)
            action.join(2)
            assert not action.is_alive()
            assert node.failure == "escort exceeded 360s simulated timeout"
        finally:
            handle.is_cancel_requested = True
            release.set()
            action.join(2)


def test_irrecoverable_inference_error_reaches_action():
    node = FakeEscort()
    node._client.predict.side_effect = ValueError("invalid waypoints")
    handle = goal_handle()
    with patch.object(escort.rclpy, "ok", return_value=True):
        result = node._execute(handle)
    assert not result.success
    assert result.message == "Alpamayo inference failed: invalid waypoints"
    handle.abort.assert_called_once()


def test_build_astar_polyline_routes_around_wall():
    grid = [
        "#######",
        "#.....#",
        "#.##..#",
        "#.##..#",
        "#.....#",
        "#######",
    ]
    fm = SimpleNamespace(
        grid=grid,
        resolution_m=1.0,
        places={"a": (1, 1), "b": (5, 1), "c": (1, 4), "d": (5, 4)},
        poses={"a": (1.0, 4.0, 0.0), "b": (5.0, 4.0, 0.0), "c": (1.0, 1.0, 0.0), "d": (5.0, 1.0, 0.0)},
    )
    pts = escort.build_astar_polyline(fm, (1.0, 1.0), (1.0, 4.0))
    # Direct line from (1,1) to (1,4) is clear along x=1, whereas (1,4)->(3,1) must route around the wall at (2..3, 2..3)
    assert pts[0] == (1.0, 1.0) and pts[-1] == (1.0, 4.0)
    detour = escort.build_astar_polyline(fm, (1.0, 2.0), (4.0, 2.0))
    assert len(detour) >= 3
    poly_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(detour, detour[1:]))
    assert poly_len > 3.5


def test_build_vln_instruction_static_turns_and_distances():
    # Start facing +Y (90 deg), go +X 12 m (turn right), then +Y 11 m (turn left)
    prompt = escort.build_vln_instruction([(6.0, 2.4), (18.4, 2.4), (18.5, 13.2)], math.pi / 2, "the rear entry")
    assert prompt == (
        "Turn right, walk straight ahead for about 12 meters, "
        "turn left, walk straight ahead for about 11 meters, and stop in front of the rear entry."
    )


def test_build_vln_instruction_sharp_turn_preserves_direction():
    # Start facing +73 deg, first segment heads -65 deg (-138 deg delta -> explicit 180 deg turn to your right)
    prompt = escort.build_vln_instruction(
        [(42.0, -8.88), (42.77, -10.54), (57.53, -14.37)],
        math.radians(73.0),
        "the recessed door on the wooden wall near the end of the planter",
    )
    assert prompt == (
        "Turn around 180 degrees to your right, walk straight ahead for about 2 meters, "
        "turn left, walk straight ahead for about 15 meters, and stop in front of "
        "the recessed door on the wooden wall near the end of the planter."
    )
    # 132 deg left -> explicit 135 degrees left
    diag = escort.build_vln_instruction([(15.2, 6.7), (19.8, 1.6)], math.pi, "the reception desk")
    assert diag == "Turn 135 degrees to your left, walk straight ahead for about 7 meters, and stop in front of the reception desk."
    # Straight behind (180 deg) emits explicit 180 degrees
    back = escort.build_vln_instruction([(0.0, 0.0), (-5.0, 0.0)], 0.0, "the main entrance glass doors")
    assert back == "Turn around 180 degrees, walk straight ahead for about 5 meters, and stop in front of the main entrance glass doors."


def test_visual_stop_description_for_both_environments():
    mf_desc = escort.visual_stop_description({"storage_room": (), "vending_machines": ()}, "storage_room", "the storage room")
    assert "recessed door" in mf_desc
    hm_desc = escort.visual_stop_description({"rear_entry": (), "toilets": ()}, "rear_entry", "the rear entrance")
    assert "rear glass entrance doors" in hm_desc
    assert escort.visual_stop_description({"custom": ()}, "custom", "the custom room") == "the custom room"


def test_escort_terminates_on_sustained_policy_stop():
    node = FakeEscort()
    handle = goal_handle()
    # Emit zero-displacement waypoints once robot has started; escort must finish with policy_stopped
    # after stop_min_elapsed_s + stop_hold_s and >= 3 distinct inference plans.
    plan_count = {"n": 0}
    got_plan = threading.Event()

    def predict(*args, **kwargs):
        plan_count["n"] += 1
        got_plan.set()
        return [Waypoint(0.01, 0.0, 0.01)] * 8

    node._client.predict.side_effect = predict
    node._follower.compute_twist.side_effect = lambda plan, _distance: (0.0, 0.0, 0.0)
    result_box = {}

    def run():
        result_box["res"] = node._execute(handle)

    action = threading.Thread(target=run, daemon=True)
    with patch.object(escort.rclpy, "ok", return_value=True):
        action.start()
        try:
            # Advance simulated clock across multiple inference ticks past min_elapsed (3 s) + hold (3 s)
            for step in range(1, 40):
                t = 10.0 + step * 0.25
                got_plan.clear()
                node.advance(t, (0.0, 0.0, 0.0))
                got_plan.wait(0.1)
                if not action.is_alive():
                    break
            action.join(2)
        finally:
            if action.is_alive():
                handle.is_cancel_requested = True
                action.join(2)
    assert not action.is_alive()
    assert result_box["res"].success is True
    assert result_box["res"].message == "policy_stopped"
    handle.succeed.assert_called_once()
