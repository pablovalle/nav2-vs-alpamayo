"""Unit tests for Alpamayo 2 Edge Robotics client, carrot guide, and G1 waypoint follower."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading

import numpy as np

from rcpt_robot_interface.alpamayo_policy import (
    AlpamayoClient,
    FollowerConfig,
    PurePursuitFollower,
    StaticRouteGuide,
    Waypoint,
    history_frame_indices,
    is_stop_prediction,
    parse_waypoints_payload,
)


def test_static_route_guide_carrot_in_body():
    guide = StaticRouteGuide([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], carrot_dist_m=4.0)
    # Facing +X at (2, 0): carrot should be at (6, 0) -> body (4, 0)
    dx, dy = guide.carrot_in_body((2.0, 0.0, 0.0))
    assert math.isclose(dx, 4.0, abs_tol=1e-4)
    assert math.isclose(dy, 0.0, abs_tol=1e-4)

    # Facing +Y (90 deg) at (10, 2): carrot at (10, 6) -> body (+4, 0)
    dx2, dy2 = guide.carrot_in_body((10.0, 2.0, math.pi / 2))
    assert math.isclose(dx2, 4.0, abs_tol=1e-4)
    assert math.isclose(dy2, 0.0, abs_tol=1e-4)


def test_pure_pursuit_follower_straight_turn_and_stop():
    follower = PurePursuitFollower(FollowerConfig(max_vx_mps=0.45, max_wz_rps=1.2))
    straight = [Waypoint(0.3 * i, 0.0, 0.0) for i in range(1, 9)]
    vx, vy, wz = follower.compute_twist(straight, distance_to_final_goal_m=5.0)
    assert math.isclose(vx, 0.45, abs_tol=1e-4)
    assert vy == 0.0
    assert math.isclose(wz, 0.0, abs_tol=1e-4)

    # Sharp left target -> rotate in place
    sharp_left = [Waypoint(0.0, 1.0, math.pi / 2)]
    vx, vy, wz = follower.compute_twist(sharp_left, distance_to_final_goal_m=3.0)
    assert vx == 0.0 and wz > 0.4

    # Pure in-place turn commanded via yaw_rad (dist < 0.05) -> rotate instead of stalling
    vx, vy, wz = follower.compute_twist([Waypoint(0.0, 0.0, 0.9)], distance_to_final_goal_m=3.0)
    assert vx == 0.0 and vy == 0.0 and wz > 0.4
    vx, vy, wz = follower.compute_twist([Waypoint(0.01, -0.01, -0.9)], distance_to_final_goal_m=3.0)
    assert vx == 0.0 and vy == 0.0 and wz < -0.4
    # Tiny step with large yaw -> rotate in place
    vx, vy, wz = follower.compute_twist([Waypoint(0.08, 0.0, 1.1)], distance_to_final_goal_m=3.0)
    assert vx == 0.0 and wz > 0.4
    # Zero translation and negligible yaw -> stop
    assert follower.compute_twist([Waypoint(0.0, 0.0, 0.01)], distance_to_final_goal_m=3.0) == (0.0, 0.0, 0.0)

    # Within goal tolerance (0.58 m, inside 0.60 m benchmark oracle) -> full stop
    assert follower.compute_twist(straight, distance_to_final_goal_m=0.30) == (0.0, 0.0, 0.0)
    assert follower.compute_twist(straight, distance_to_final_goal_m=0.56) == (0.0, 0.0, 0.0)


def test_is_stop_prediction():
    assert not is_stop_prediction([])
    assert is_stop_prediction([Waypoint(0.0, 0.0, 0.0)] * 8)
    assert is_stop_prediction([Waypoint(0.03, -0.02, 0.04)] * 8)
    # In-place turn is NOT a stop
    assert not is_stop_prediction([Waypoint(0.0, 0.0, 0.5)] * 8)
    # Moving forward is NOT a stop
    assert not is_stop_prediction([Waypoint(0.02, 0.0, 0.0), Waypoint(0.25, 0.0, 0.0)])


def test_history_frame_indices_matches_nvidia():
    assert history_frame_indices(0) == [0]
    assert history_frame_indices(3) == [0, 1, 2, 3]
    assert history_frame_indices(7) == [0, 1, 2, 3, 4, 5, 6, 7]
    assert history_frame_indices(100) == [0, 16, 33, 49, 66, 82, 99, 100]


def test_parse_waypoints_formats():
    wps = parse_waypoints_payload({'waypoints': [[0.4, 0.1, 0.05], [0.8, 0.2, 0.1]]})
    assert len(wps) == 2
    assert math.isclose(wps[1].x_m, 0.8)
    assert math.isclose(wps[1].yaw_rad, 0.1)

    wps_str = parse_waypoints_payload('[[0.5, -0.1, 0.0], [1.0, -0.2, -0.1]]')
    assert len(wps_str) == 2
    assert math.isclose(wps_str[0].y_m, -0.1)


def test_alpamayo_http_client_roundtrip():
    received = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            body = json.dumps({'status': 'ok'}).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):  # noqa: N802
            n = int(self.headers.get('Content-Length', '0'))
            received['payload'] = json.loads(self.rfile.read(n).decode('utf-8'))
            body = json.dumps({'waypoints': [[0.4 * i, 0.0, 0.0] for i in range(1, 9)]}).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt, *args):
            return

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = AlpamayoClient(server_url=f'http://127.0.0.1:{port}', history_frames=8)
        ok, _ = client.health_check()
        assert ok
        frame = np.zeros((24, 32, 3), dtype=np.uint8)
        for _ in range(101):
            client.push_frame(frame)
        wps = client.predict((3.5, -0.2), instruction='Navigate to the toilets.')
        assert len(wps) == 8
        assert len(received['payload']['frames_rgb_z']) == 8
        assert received['payload']['frame_indices'] == [0, 16, 33, 49, 66, 82, 99, 100]
        assert received['payload']['goal_body_xy'] == [3.5, -0.2]

        client.reset_episode(keep_latest=True)
        client.predict((2.0, 0.0), instruction='Navigate to the reception.')
        assert received['payload']['frame_indices'] == [0]
    finally:
        server.shutdown()
        server.server_close()


def test_step_based_indoor_frame_sampling_matches_nvidia_spec():
    client = AlpamayoClient(server_url='', history_frames=8, step_dist_m=0.25, step_yaw_rad=math.radians(15.0))
    # Step 0 recorded on first frame; 20 stationary frames do NOT advance the step index,
    # while still keeping the live camera image fresh in the last slot.
    for i in range(20):
        frame = np.full((8, 8, 3), i, dtype=np.uint8)
        pushed = client.push_frame(frame, pose=(0.0, 0.0, 0.0))
        assert pushed == (i == 0)
    snap = client.snapshot_frames()
    assert [f.index for f in snap] == [0]
    assert int(snap[-1].data[0, 0, 0]) == 19

    # Small translation (< 0.25 m) and small turn (< 15 deg) do not increment step index.
    assert not client.push_frame(np.zeros((8, 8, 3), dtype=np.uint8), pose=(0.20, 0.0, math.radians(10.0)))
    assert [f.index for f in client.snapshot_frames()] == [0]

    # Turn >= 15 deg increments to step 1.
    assert client.push_frame(np.zeros((8, 8, 3), dtype=np.uint8), pose=(0.20, 0.0, math.radians(16.0)))
    assert [f.index for f in client.snapshot_frames()] == [0, 1]

    # Reset episode re-anchors step 0 at latest pose, then walking 15.0 m in 0.05 m camera ticks
    # records exactly 60 steps (0.25 m each) instead of 300 raw camera frames.
    client.reset_episode(keep_latest=True)
    assert [f.index for f in client.snapshot_frames()] == [0]
    for k in range(1, 301):
        client.push_frame(np.full((8, 8, 3), k % 255, dtype=np.uint8), pose=(0.20 + k * 0.05, 0.0, math.radians(16.0)))
    snap = client.snapshot_frames()
    assert [f.index for f in snap] == history_frame_indices(60, 8)
    assert snap[-1].index == 60
