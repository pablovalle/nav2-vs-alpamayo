"""ROS 2 escort server powered by NVIDIA Alpamayo 2 Edge Robotics (drop-in replacement for nav2_escort).

Serves `robot/escort` (rcpt_msgs/action/Escort) with the same contract as `nav2_escort_node`,
replaces Nav2's planner/controller with:
  1. A static global polyline guide (carrot sub-goal 4 m ahead in base_footprint),
  2. Alpamayo 2 Edge Robotics predicting 8 body-frame waypoints from `/camera/rgb/image_raw`,
  3. A G1-calibrated Pure Pursuit follower publishing `/cmd_vel` into `collision_monitor` -> `/cmd_vel_safe`.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
import threading
import time
from urllib.error import HTTPError, URLError

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformListener

from rcpt_common.events import EventPublisher
from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort
from rcpt_routing.astar import astar

from .alpamayo_policy import (
    AlpamayoClient,
    DEFAULT_MODEL_ID,
    FollowerConfig,
    PurePursuitFollower,
    StaticRouteGuide,
    Waypoint,
    is_stop_prediction,
)
from .nav_goal import goal_candidates, goal_for
from .route_log import plan_record, rounded_pose


def _image_msg_to_rgb(msg: Image) -> np.ndarray | None:
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0:
        return None
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == 'rgb8' and raw.size >= h * w * 3:
        return raw[: h * w * 3].reshape((h, w, 3)).copy()
    if enc == 'bgr8' and raw.size >= h * w * 3:
        return raw[: h * w * 3].reshape((h, w, 3))[:, :, ::-1].copy()
    if enc == 'rgba8' and raw.size >= h * w * 4:
        return raw[: h * w * 4].reshape((h, w, 4))[:, :, :3].copy()
    if enc == 'bgra8' and raw.size >= h * w * 4:
        return raw[: h * w * 4].reshape((h, w, 4))[:, :, 2::-1].copy()
    return None


Pose = tuple[float, float, float]
STOP = (0.0, 0.0, 0.0)


def waypoints_to_map(waypoints, pose: Pose) -> tuple[Waypoint, ...]:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return tuple(Waypoint(x + c * wp.x_m - s * wp.y_m,
                          y + s * wp.x_m + c * wp.y_m,
                          math.remainder(yaw + wp.yaw_rad, math.tau)) for wp in waypoints)


def waypoints_to_body(waypoints, pose: Pose) -> tuple[Waypoint, ...]:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return tuple(Waypoint(c * (wp.x_m - x) + s * (wp.y_m - y),
                          -s * (wp.x_m - x) + c * (wp.y_m - y),
                          math.remainder(wp.yaw_rad - yaw, math.tau)) for wp in waypoints)


@dataclass(frozen=True)
class WaypointPlan:
    map_waypoints: tuple[Waypoint, ...]
    sampled_at: float

    def body_waypoints(self, pose: Pose, now: float, timeout: float) -> tuple[Waypoint, ...]:
        if not 0 <= now - self.sampled_at < timeout:
            return ()
        return waypoints_to_body(self.map_waypoints, pose)


class InferenceState:
    def __init__(self):
        self.lock = threading.Lock()
        self.plan: WaypointPlan | None = None
        self.error: Exception | None = None

    def read(self):
        with self.lock:
            return self.plan, self.error


def _retryable_inference_error(exc):
    cause = exc.__cause__ or exc
    if isinstance(cause, HTTPError):
        return cause.code in (408, 429) or 500 <= cause.code < 600
    return isinstance(cause, (TimeoutError, ConnectionError, URLError))


def _grid_affine(floor_map) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Fit exact 2D affine mapping grid (cx, cy, 1) -> metric (x_m, y_m) from map anchors."""
    pids = [p for p in getattr(floor_map, 'places', {}) if p in getattr(floor_map, 'poses', {})]
    if len(pids) < 3:
        return None
    A = np.array([[floor_map.places[p][0], floor_map.places[p][1], 1.0] for p in pids], dtype=float)
    B = np.array([[floor_map.poses[p][0], floor_map.poses[p][1]] for p in pids], dtype=float)
    M, *_ = np.linalg.lstsq(A, B, rcond=None)
    lin = M[:2, :]
    if abs(float(np.linalg.det(lin))) < 1e-9:
        return None
    return M, np.linalg.inv(lin), M[2, :]


def _nearest_free_cell(grid: list[str], cx: int, cy: int, max_radius: int = 8) -> tuple[int, int] | None:
    h = len(grid)
    if h == 0:
        return None
    w = len(grid[0])
    cx = max(0, min(w - 1, cx))
    cy = max(0, min(h - 1, cy))
    if grid[cy][cx] != '#':
        return (cx, cy)
    for r in range(1, max_radius + 1):
        best = None
        best_d2 = math.inf
        for dy in range(-r, r + 1):
            ny = cy + dy
            if not (0 <= ny < h):
                continue
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                nx = cx + dx
                if 0 <= nx < len(grid[ny]) and grid[ny][nx] != '#':
                    d2 = dx * dx + dy * dy
                    if d2 < best_d2:
                        best_d2 = d2
                        best = (nx, ny)
        if best is not None:
            return best
    return None


def _erode_grid(grid: list[str], pad_cells: int) -> list[str]:
    if pad_cells <= 0 or not grid:
        return grid
    arr = np.array([[c == '#' for c in row] for row in grid], dtype=bool)
    h, w = arr.shape
    eroded = arr.copy()
    for dy in range(-pad_cells, pad_cells + 1):
        for dx in range(-pad_cells, pad_cells + 1):
            if dx * dx + dy * dy > pad_cells * pad_cells:
                continue
            y0_s, y1_s = max(0, -dy), min(h, h - dy)
            x0_s, x1_s = max(0, -dx), min(w, w - dx)
            y0_d, y1_d = max(0, dy), min(h, h + dy)
            x0_d, x1_d = max(0, dx), min(w, w + dx)
            eroded[y0_d:y1_d, x0_d:x1_d] |= arr[y0_s:y1_s, x0_s:x1_s]
    return [''.join('#' if v else '.' for v in row) for row in eroded]


def _line_free(grid: list[str], a: tuple[int, int], b: tuple[int, int]) -> bool:
    x0, y0 = a
    x1, y1 = b
    steps = max(abs(x1 - x0), abs(y1 - y0))
    if steps == 0:
        return grid[y0][x0] != '#'
    for i in range(steps + 1):
        t = i / steps
        x = int(round(x0 + t * (x1 - x0)))
        y = int(round(y0 + t * (y1 - y0)))
        if not (0 <= y < len(grid) and 0 <= x < len(grid[y])) or grid[y][x] == '#':
            return False
    return True


def _shortcut_cells(grid: list[str], path: list[tuple[int, int]]) -> list[tuple[int, int]]:
    if len(path) <= 2:
        return path
    out = [path[0]]
    idx = 0
    n = len(path)
    while idx < n - 1:
        nxt = idx + 1
        for j in range(n - 1, idx, -1):
            if _line_free(grid, path[idx], path[j]):
                nxt = j
                break
        out.append(path[nxt])
        idx = nxt
    return out


def build_astar_polyline(
    floor_map,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
) -> list[tuple[float, float]]:
    """Compute an obstacle-aware static route polyline on the SLAM floor grid using A*."""
    fallback = [start_xy, goal_xy]
    grid = getattr(floor_map, 'grid', None)
    if not grid:
        return fallback
    fit = _grid_affine(floor_map)
    if fit is None:
        return fallback
    M, lin_inv, offset = fit
    res = float(getattr(floor_map, 'resolution_m', 1.0))

    def to_cell(xy: tuple[float, float]) -> tuple[int, int]:
        c = (np.asarray(xy, dtype=float) - offset) @ lin_inv
        return (int(round(float(c[0]))), int(round(float(c[1]))))

    s_raw = to_cell(start_xy)
    g_raw = to_cell(goal_xy)
    max_pad = int(round(0.40 / res)) if res <= 0.25 else 0
    for pad in range(max_pad, -1, -1):
        work_grid = _erode_grid(grid, pad)
        s_cell = _nearest_free_cell(work_grid, *s_raw, max_radius=max(6, pad + 3))
        g_cell = _nearest_free_cell(work_grid, *g_raw, max_radius=max(6, pad + 3))
        if s_cell is None or g_cell is None:
            continue
        cell_path = astar(work_grid, s_cell, g_cell)
        if cell_path and len(cell_path) >= 2:
            simplified = _shortcut_cells(work_grid, cell_path)
            pts = [tuple((np.array([cx, cy, 1.0], dtype=float) @ M).tolist()) for cx, cy in simplified]
            pts[0] = start_xy
            pts[-1] = goal_xy
            return pts
    return fallback


# Visually grounded destination landmarks for VLN-CE prompts (derived from scene layouts).
PLACE_VISUAL_CUES: dict[str, dict[str, str]] = {
    'g1_mainfloor': {
        'entrance': 'the lobby stairs just before the main entrance glass doors',
        'toilets': 'the restroom doors in the wooden wall alcove',
        'secretariat': 'the secretariat service window and counter on the wooden wall',
        'lounge': 'the lounge sofas and coffee tables',
        'vending_machines': 'the row of snack and coffee vending machines',
        'storage_room': 'the recessed door on the wooden wall near the end of the planter',
        'start': 'the corridor near the stairs by the vending machines',
    },
    'hall_mu': {
        'reception': 'the reception desk near the glass entrance',
        'bleachers': 'the bottom of the wooden bleachers and stairs',
        'toilets': 'the restroom doorway in the wooden wall',
        'cafe': 'the cafeteria counter and round tables',
        'vending_machines': 'the vending machines against the end wall',
        'lounge': 'the lounge sofas along the aisle',
        'rear_entry': 'the open rear glass entrance doors next to the recycling bins and noticeboard',
        'start': 'the open atrium in front of the stairs',
    },
}


def visual_stop_description(places: dict | set | tuple | list | None, place: str, fallback_label: str) -> str:
    """Return a concrete visual stopping cue for known benchmark environments, else fallback_label."""
    keys = set(places.keys()) if isinstance(places, dict) else set(places or ())
    if 'storage_room' in keys or 'secretariat' in keys:
        env_key = 'g1_mainfloor'
    elif 'rear_entry' in keys or 'bleachers' in keys or 'cafe' in keys:
        env_key = 'hall_mu'
    else:
        env_key = ''
    return PLACE_VISUAL_CUES.get(env_key, {}).get(place, fallback_label)


def build_vln_instruction(
    polyline: list[tuple[float, float]],
    start_yaw: float,
    dest_label: str,
) -> str:
    """Generate a single static VLN-CE-style navigation instruction from the A* SLAM polyline."""
    if len(polyline) < 2:
        return f'Navigate to {dest_label}.'

    # Filter out tiny jitter vertices (< 1.3 m) while keeping start, real turns, and goal.
    pts = [polyline[0]]
    for pt in polyline[1:-1]:
        if math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) >= 1.3:
            pts.append(pt)
    if math.hypot(polyline[-1][0] - pts[-1][0], polyline[-1][1] - pts[-1][1]) >= 0.8 or len(pts) == 1:
        pts.append(polyline[-1])
    else:
        pts[-1] = polyline[-1]

    # Merge nearly collinear consecutive segments (< 25 deg heading change).
    segments: list[tuple[float, float]] = []  # (heading_rad, length_m)
    for a, b in zip(pts, pts[1:]):
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg_len < 0.25:
            continue
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        if segments and abs(math.remainder(ang - segments[-1][0], math.tau)) < math.radians(25.0):
            prev_ang, prev_len = segments[-1]
            # Weighted heading average across merged straight stretch
            vx = prev_len * math.cos(prev_ang) + seg_len * math.cos(ang)
            vy = prev_len * math.sin(prev_ang) + seg_len * math.sin(ang)
            segments[-1] = (math.atan2(vy, vx), prev_len + seg_len)
        else:
            segments.append((ang, seg_len))

    if not segments:
        return f'Navigate to {dest_label}.'

    def turn_phrase(delta_rad: float) -> str | None:
        deg = math.degrees(math.remainder(delta_rad, math.tau))
        if abs(deg) >= 165.0:
            return 'turn around 180 degrees'
        if deg >= 135.0:
            return 'turn around 180 degrees to your left'
        if deg <= -135.0:
            return 'turn around 180 degrees to your right'
        if deg >= 115.0:
            return 'turn 135 degrees to your left'
        if deg <= -115.0:
            return 'turn 135 degrees to your right'
        if deg >= 35.0:
            return 'turn left'
        if deg <= -35.0:
            return 'turn right'
        return None

    clauses: list[str] = []
    cur_yaw = start_yaw
    for ang, seg_len in segments:
        tp = turn_phrase(ang - cur_yaw)
        if tp is not None:
            clauses.append(tp)
        dist_m = max(1, int(round(seg_len)))
        unit = 'meter' if dist_m == 1 else 'meters'
        clauses.append(f'walk straight ahead for about {dist_m} {unit}')
        cur_yaw = ang

    clauses.append(f'stop in front of {dest_label}')
    if len(clauses) == 1:
        text = clauses[0]
    else:
        text = ', '.join(clauses[:-1]) + ', and ' + clauses[-1]
    return text[0].upper() + text[1:] + '.'


class AlpamayoEscort(Node):
    def __init__(self):
        super().__init__('alpamayo_escort')
        self.declare_parameter('map_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('rgb_topic', '/camera/rgb/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('model_id', os.environ.get('RCPT_ALPAMAYO_MODEL', DEFAULT_MODEL_ID))
        self.declare_parameter('server_url', os.environ.get('RCPT_ALPAMAYO_URL', ''))
        self.declare_parameter('device', os.environ.get('RCPT_ALPAMAYO_DEVICE', 'auto'))
        self.declare_parameter('dtype', os.environ.get('RCPT_ALPAMAYO_DTYPE', 'bfloat16'))
        self.declare_parameter('history_frames', 8)
        self.declare_parameter('step_dist_m', 0.25)
        self.declare_parameter('step_yaw_deg', 15.0)
        self.declare_parameter('carrot_dist_m', 4.0)
        self.declare_parameter('control_hz', 10.0)
        self.declare_parameter('inference_hz', 5.0)
        self.declare_parameter('max_vx_mps', 0.45)
        self.declare_parameter('min_vx_mps', 0.20)
        self.declare_parameter('max_wz_rps', 1.20)
        self.declare_parameter('xy_goal_tolerance_m', 0.58)
        self.declare_parameter('stop_hold_s', 3.0)
        self.declare_parameter('stop_min_plans', 3)
        self.declare_parameter('stop_min_elapsed_s', 3.0)
        self.declare_parameter('stop_wp_dist_m', 0.10)
        self.declare_parameter('stop_wp_yaw_rad', 0.12)
        self.declare_parameter('route_log_dir', 'telemetry_out')
        self.declare_parameter('route_step_m', 0.5)
        self.declare_parameter('max_people_wait_s', 30.0)
        self.declare_parameter('max_escort_s', 360.0)
        self.declare_parameter('plan_timeout_s', 2.0)

        self._map = load_floor_map(self.get_parameter('map_file').value)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._halted = False
        self._fit = None
        self._yield = False
        self._log_lock = threading.Lock()
        self._log_file = None
        self._frame_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._inference_lock = threading.Lock()
        self._frame_pose: tuple[Pose, float] | None = None
        self._ego_history: deque[tuple[float, float, float]] = deque(maxlen=8)
        self._tevent = EventPublisher(self, 'alpamayo_escort')

        self._client = AlpamayoClient(
            model_id=str(self.get_parameter('model_id').value),
            server_url=str(self.get_parameter('server_url').value),
            device=str(self.get_parameter('device').value),
            dtype=str(self.get_parameter('dtype').value),
            history_frames=int(self.get_parameter('history_frames').value),
            step_dist_m=float(self.get_parameter('step_dist_m').value),
            step_yaw_rad=math.radians(float(self.get_parameter('step_yaw_deg').value)),
        )
        self._follower = PurePursuitFollower(
            FollowerConfig(
                max_vx_mps=float(self.get_parameter('max_vx_mps').value),
                min_vx_mps=float(self.get_parameter('min_vx_mps').value),
                max_wz_rps=float(self.get_parameter('max_wz_rps').value),
                xy_goal_tolerance_m=float(self.get_parameter('xy_goal_tolerance_m').value),
            )
        )

        self._cmd_pub = self.create_publisher(Twist, str(self.get_parameter('cmd_vel_topic').value), 10)
        self._plan_pub = self.create_publisher(Path, 'plan', 10)

        self.create_subscription(
            Image,
            str(self.get_parameter('rgb_topic').value),
            self._on_rgb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool,
            'localization/halt',
            lambda m: setattr(self, '_halted', bool(m.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(Float32, 'localization/fit', lambda m: setattr(self, '_fit', float(m.data)), 10)
        self.create_subscription(
            Bool,
            'people/yield',
            lambda m: setattr(self, '_yield', bool(m.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
        )

        group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self,
            Escort,
            'robot/escort',
            self._execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        ok, msg = self._client.health_check()
        log_fn = self.get_logger().info if ok else self.get_logger().warn
        log_fn(f'alpamayo escort ready ({len(self._map.poses)} places): {msg}')

    def _on_rgb(self, msg: Image) -> None:
        rgb = _image_msg_to_rgb(msg)
        if rgb is None:
            return
        pose = self._pose()
        if pose is None:
            return
        sampled_at = self._sim_time()
        with self._frame_lock:
            self._client.push_frame(rgb, pose=pose)
            self._ego_history.append(pose)
            self._frame_pose = pose, sampled_at

    def _sim_time(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose(self, frame=None) -> tuple[float, float, float] | None:
        try:
            frame = frame or self.get_parameter('map_frame').value
            t = self._tf.lookup_transform(
                frame, 'base_footprint', rclpy.time.Time()
            ).transform
            q = t.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (float(t.translation.x), float(t.translation.y), float(yaw))
        except Exception:  # noqa: BLE001
            return None

    def _publish_twist(self, vx: float, vy: float, wz: float) -> None:
        if not rclpy.ok():
            return
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        try:
            self._cmd_pub.publish(msg)
        except Exception:  # noqa: BLE001
            pass

    def _publish_waypoints_path(self, pose: tuple[float, float, float], waypoints: tuple[Waypoint, ...], place: str) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('map_frame').value)
        pts_map = []
        for wp in waypoints:
            wx, wy, wyaw = wp.x_m, wp.y_m, wp.yaw_rad
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.orientation.z = math.sin(wyaw / 2.0)
            ps.pose.orientation.w = math.cos(wyaw / 2.0)
            msg.poses.append(ps)
            pts_map.append((wx, wy))
        self._plan_pub.publish(msg)
        self._log(
            plan_record(
                self.get_clock().now().nanoseconds * 1e-9,
                place,
                pose,
                self._fit,
                pts_map,
                float(self.get_parameter('route_step_m').value),
                odom=self._pose('odom'),
            )
        )

    def _log(self, record: dict) -> None:
        d = self.get_parameter('route_log_dir').value
        if not d:
            return
        with self._log_lock:
            try:
                if self._log_file is None:
                    os.makedirs(d, exist_ok=True)
                    path = os.path.join(d, time.strftime('routes_alpamayo_%Y%m%d-%H%M%S.jsonl'))
                    self._log_file = open(path, 'a', buffering=1)
                self._log_file.write(json.dumps(record) + '\n')
            except OSError as exc:
                self.get_logger().warn(f'route log: {exc}', throttle_duration_sec=30.0)

    def _event(self, event: str, place: str, log: bool = True, **extra) -> None:
        rec = {'place': place, 'pose': rounded_pose(self._pose()), 'odom': rounded_pose(self._pose('odom')),
               'fit': self._fit, **extra}
        if log:
            self._log({'t': round(self.get_clock().now().nanoseconds * 1e-9, 3), 'event': event, **rec})
        self._tevent(event, **rec)

    def _build_guide(self, pose: tuple[float, float, float], place: str) -> StaticRouteGuide | None:
        candidates = [g for _, g in goal_candidates(self._map, place) if g is not None]
        if not candidates:
            goal = goal_for(self._map, place)
            if goal is None:
                return None
            candidates = [goal]

        # Pick nearest candidate goal and compute an A* polyline on the static SLAM floor grid.
        best_goal = min(candidates, key=lambda g: math.hypot(g.x - pose[0], g.y - pose[1]))
        try:
            polyline = build_astar_polyline(self._map, (pose[0], pose[1]), (best_goal.x, best_goal.y))
        except Exception:  # noqa: BLE001
            polyline = [(pose[0], pose[1]), (best_goal.x, best_goal.y)]

        return StaticRouteGuide(polyline, carrot_dist_m=float(self.get_parameter('carrot_dist_m').value))

    def _fail(self, goal_handle, message: str, refused: bool = False):
        self._publish_twist(0.0, 0.0, 0.0)
        self.get_logger().warn(f'alpamayo escort to {goal_handle.request.destination} failed: {message}')
        if refused:
            self._event('refused', goal_handle.request.destination, log=False, message=message)
        else:
            self._event('end', goal_handle.request.destination, status='failed', message=message)
        goal_handle.abort()
        return Escort.Result(success=False, message=message)

    def _infer(self, guide, place, instruction, interval, stop, state):
        next_sample = -math.inf
        last_frame = -math.inf
        while not stop.is_set() and rclpy.ok():
            now = self._sim_time()
            if now < next_sample:
                stop.wait(0.005)
                continue
            with self._frame_lock:
                frame_pose = self._frame_pose
                if frame_pose is not None and frame_pose[1] > last_frame:
                    frames = self._client.snapshot_frames()
                    history = tuple(self._ego_history)
                else:
                    frames = ()
            if not frames:
                stop.wait(0.005)
                continue

            pose_t0, sampled_at = frame_pose
            last_frame = sampled_at
            next_sample = now + interval
            carrot = guide.carrot_in_body(pose_t0)
            try:
                # A cancelled action's outstanding HTTP call may still be returning.
                # Serialize those calls without making the control loop wait for them.
                with self._inference_lock:
                    if stop.is_set():
                        return
                    body = self._client.predict(carrot, instruction=instruction,
                                                ego_history=history, frames=frames)
                plan = WaypointPlan(waypoints_to_map(body, pose_t0), sampled_at)
            except Exception as exc:
                if _retryable_inference_error(exc):
                    self.get_logger().warn(f'Alpamayo temporarily unavailable: {exc}',
                                           throttle_duration_sec=5.0)
                    continue
                with state.lock:
                    state.error = exc
                return
            if stop.is_set():
                return
            with state.lock:
                state.plan = plan
            self._publish_waypoints_path(pose_t0, plan.map_waypoints, place)

    def _execute(self, goal_handle):
        if not self._goal_lock.acquire(blocking=False):
            goal_handle.abort()
            return Escort.Result(success=False, message='another escort is active')
        try:
            return self._run_escort(goal_handle)
        finally:
            self._publish_twist(*STOP)
            self._goal_lock.release()

    def _wait_initial_pose(self, goal_handle, timeout_s=10.0):
        # The TF listener runs in another callback group. No movement until TF is ready.
        deadline = time.monotonic() + timeout_s
        pose = self._pose()
        if pose is None:
            self.get_logger().info('Retry22: waiting for initial TF map -> base_footprint')
        while pose is None and rclpy.ok() and not goal_handle.is_cancel_requested:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or self._halted:
                break
            self._publish_twist(*STOP)
            time.sleep(min(0.05, remaining))
            pose = self._pose()
        return pose

    def _run_escort(self, goal_handle):
        place = goal_handle.request.destination
        pose = self._wait_initial_pose(goal_handle)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return Escort.Result(success=False, message='cancelled')
        if pose is None:
            return self._fail(goal_handle, 'robot pose unavailable (TF map -> base_footprint)', refused=True)
        if self._halted:
            return self._fail(goal_handle, 'localisation lost: not escorting', refused=True)
        guide = self._build_guide(pose, place)
        if guide is None:
            return self._fail(goal_handle, f'no pose for {place!r}', refused=True)

        self._event('start', place, goal=[round(guide.goal_xy[0], 3), round(guide.goal_xy[1], 3)])
        self.get_logger().info(f'alpamayo escorting to {place} at ({guide.goal_xy[0]:.2f}, {guide.goal_xy[1]:.2f})')

        def _param(name: str, default: float) -> float:
            try:
                return float(self.get_parameter(name).value)
            except Exception:  # noqa: BLE001
                return float(default)

        control_dt = 1.0 / max(1.0, _param('control_hz', 10.0))
        infer_dt = 1.0 / max(0.5, _param('inference_hz', 5.0))
        max_escort_s = _param('max_escort_s', 360.0)
        max_wait_s = _param('max_people_wait_s', 30.0)
        plan_timeout_s = _param('plan_timeout_s', 2.0)
        tol_m = _param('xy_goal_tolerance_m', 0.58)
        stop_hold_s = _param('stop_hold_s', 3.0)
        stop_min_plans = max(1, int(_param('stop_min_plans', 3)))
        stop_min_elapsed_s = _param('stop_min_elapsed_s', 3.0)
        stop_wp_dist_m = _param('stop_wp_dist_m', 0.10)
        stop_wp_yaw_rad = _param('stop_wp_yaw_rad', 0.12)
        stop_mode = os.environ.get('RCPT_ALPAMAYO_STOP_MODE', 'hybrid').strip().lower()
        base_label = self._map.names.get(place, {}).get('en', place.replace('_', ' '))
        dest_label = visual_stop_description(getattr(self._map, 'poses', None), place, base_label)
        prompt_mode = os.environ.get('RCPT_ALPAMAYO_PROMPT_MODE', 'static_vln').strip().lower()
        if prompt_mode == 'carrot':
            instruction = f'Navigate to {dest_label}.'
        else:
            instruction = build_vln_instruction(
                [(float(p[0]), float(p[1])) for p in guide.points],
                pose[2],
                dest_label,
            )
        self.get_logger().info(f'alpamayo prompt ({prompt_mode}, stop={stop_mode}): {instruction}')

        with self._frame_lock:
            if hasattr(self._client, 'reset_episode'):
                self._client.reset_episode(keep_latest=True)

        started_at = self._sim_time()
        next_tick = started_at
        yield_since = None
        policy_stop_since: float | None = None
        policy_stop_plan_stamps: set[float] = set()
        stop = threading.Event()
        state = InferenceState()
        worker = threading.Thread(target=self._infer, args=(guide, place, instruction, infer_dt, stop, state),
                                  name='alpamayo-inference', daemon=True)
        worker.start()
        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._publish_twist(*STOP)
                    self._event('end', place, status='cancelled', message='visitor cancelled')
                    goal_handle.canceled()
                    return Escort.Result(success=False, message='cancelled')
                if self._halted:
                    return self._fail(goal_handle, 'localisation lost')

                now = self._sim_time()
                if now - started_at >= max_escort_s:
                    return self._fail(goal_handle, f'escort exceeded {max_escort_s:.0f}s simulated timeout')
                plan, error = state.read()
                if error is not None:
                    return self._fail(goal_handle, f'Alpamayo inference failed: {error}')
                if now < next_tick:
                    # Check cancellation even when the ROS clock is paused.
                    stop.wait(0.005)
                    continue
                next_tick += (math.floor((now - next_tick) / control_dt) + 1) * control_dt
                if self._frame_pose is None and now - started_at >= 5.0:
                    return self._fail(goal_handle, 'no RGB frames received on /camera/rgb/image_raw')
                pose = self._pose()
                if pose is None:
                    self._publish_twist(*STOP)
                    continue

                dist_goal = guide.distance_to_goal(pose)
                goal_handle.publish_feedback(Escort.Feedback(distance_remaining_m=float(dist_goal)))
                if stop_mode != 'policy_only' and dist_goal <= tol_m:
                    self._publish_twist(*STOP)
                    self._event('end', place, status='succeeded', message='arrived')
                    goal_handle.succeed()
                    return Escort.Result(success=True, message='arrived')

                if self._yield:
                    policy_stop_since = None
                    policy_stop_plan_stamps.clear()
                    if yield_since is None:
                        yield_since = now
                        self._event('wait', place, reason='people')
                    if now - yield_since < max_wait_s:
                        self._publish_twist(*STOP)
                        continue
                elif yield_since is not None:
                    self._event('resume', place, waited_s=round(now - yield_since, 2))
                    yield_since = None

                body = plan.body_waypoints(pose, now, plan_timeout_s) if plan is not None else ()
                if (
                    plan is not None
                    and body
                    and now - started_at >= stop_min_elapsed_s
                    and is_stop_prediction(body, max_dist_m=stop_wp_dist_m, max_yaw_rad=stop_wp_yaw_rad)
                ):
                    if policy_stop_since is None:
                        policy_stop_since = now
                    policy_stop_plan_stamps.add(plan.sampled_at)
                    if (
                        now - policy_stop_since >= stop_hold_s
                        and len(policy_stop_plan_stamps) >= stop_min_plans
                    ):
                        self._publish_twist(*STOP)
                        self.get_logger().info(
                            f'alpamayo policy stopped for {now - policy_stop_since:.1f}s '
                            f'({len(policy_stop_plan_stamps)} plans) at {dist_goal:.2f}m from {place}; ending escort'
                        )
                        self._event('end', place, status='succeeded', message='policy_stopped')
                        goal_handle.succeed()
                        return Escort.Result(success=True, message='policy_stopped')
                elif body:
                    policy_stop_since = None
                    policy_stop_plan_stamps.clear()

                follower_dist = math.inf if stop_mode == 'policy_only' else dist_goal
                self._publish_twist(*(self._follower.compute_twist(body, follower_dist) if body else STOP))

            return self._fail(goal_handle, 'node shut down')
        finally:
            # There is no join on the control path: a pending HTTP call is bounded
            # by the client timeout and cannot publish movement after this action.
            stop.set()


def main(args=None):
    rclpy.init(args=args)
    node = AlpamayoEscort()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_twist(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()
