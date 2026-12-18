"""Read-only map, zone, and occupancy-grid loaders for University (G1) and Hall MU (Go2)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent


@dataclass(frozen=True)
class Zone:
    name: str
    x_m: float
    y_m: float
    yaw_deg: float
    names: dict[str, str]
    aliases: tuple[str, ...] = ()

    @property
    def xy(self) -> tuple[float, float]:
        return (self.x_m, self.y_m)

    def display_name(self, lang: str = "en") -> str:
        if lang in self.names and self.names[lang]:
            return str(self.names[lang])
        return self.name.replace("_", " ")


@dataclass
class OccupancyGrid:
    """2D free-space grid in map frame (row 0 = top / max y, matching ROS PGM convention)."""

    free: np.ndarray  # bool (rows, cols), True = free
    resolution: float
    origin: tuple[float, float, float]  # (ox, oy, yaw_rad)

    @property
    def shape(self) -> tuple[int, int]:
        return self.free.shape

    def xy(self, rows, cols) -> np.ndarray:
        x = (np.asarray(cols, dtype=float) + 0.5) * self.resolution
        y = (self.free.shape[0] - np.asarray(rows, dtype=float) - 0.5) * self.resolution
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack((ox + c * x - s * y, oy + s * x + c * y), axis=-1)

    def cell(self, xy: tuple[float, float]) -> tuple[int, int]:
        """Return (col, row) for a world (x, y) coordinate."""
        ox, oy, yaw = self.origin
        x, y = xy[0] - ox, xy[1] - oy
        c, s = math.cos(yaw), math.sin(yaw)
        col = math.floor((c * x + s * y) / self.resolution)
        row = self.free.shape[0] - 1 - math.floor((-s * x + c * y) / self.resolution)
        return col, row

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1]

    def is_free_xy(self, xy: tuple[float, float], mask: np.ndarray | None = None) -> bool:
        col, row = self.cell(xy)
        if not self.in_bounds(col, row):
            return False
        grid = self.free if mask is None else mask
        return bool(grid[row, col])

    def rasterize_obb(
        self,
        cx: float,
        cy: float,
        width_m: float,
        depth_m: float,
        yaw_deg: float,
        inflate_m: float = 0.0,
    ) -> np.ndarray:
        """Return a boolean mask of cells intersecting an oriented bounding box (+ optional inflation)."""
        hx = width_m / 2.0 + inflate_m + self.resolution * 0.5
        hy = depth_m / 2.0 + inflate_m + self.resolution * 0.5
        rad = math.radians(yaw_deg)
        c, s = math.cos(rad), math.sin(rad)
        reach = math.hypot(hx, hy) + self.resolution
        c0, r0 = self.cell((cx - reach, cy + reach))
        c1, r1 = self.cell((cx + reach, cy - reach))
        rows, cols = self.free.shape
        r_lo, r_hi = max(0, min(r0, r1) - 1), min(rows, max(r0, r1) + 2)
        c_lo, c_hi = max(0, min(c0, c1) - 1), min(cols, max(c0, c1) + 2)
        mask = np.zeros_like(self.free, dtype=bool)
        if r_lo >= r_hi or c_lo >= c_hi:
            return mask
        rr, cc = np.ogrid[r_lo:r_hi, c_lo:c_hi]
        pts = self.xy(rr, cc)
        dx = pts[..., 0] - cx
        dy = pts[..., 1] - cy
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        mask[r_lo:r_hi, c_lo:c_hi] = (np.abs(lx) <= hx) & (np.abs(ly) <= hy)
        return mask

    def rasterize_disk(self, cx: float, cy: float, radius_m: float) -> np.ndarray:
        reach = radius_m + self.resolution
        c0, r0 = self.cell((cx - reach, cy + reach))
        c1, r1 = self.cell((cx + reach, cy - reach))
        rows, cols = self.free.shape
        r_lo, r_hi = max(0, min(r0, r1) - 1), min(rows, max(r0, r1) + 2)
        c_lo, c_hi = max(0, min(c0, c1) - 1), min(cols, max(c0, c1) + 2)
        mask = np.zeros_like(self.free, dtype=bool)
        if r_lo >= r_hi or c_lo >= c_hi:
            return mask
        rr, cc = np.ogrid[r_lo:r_hi, c_lo:c_hi]
        pts = self.xy(rr, cc)
        dist_sq = (pts[..., 0] - cx) ** 2 + (pts[..., 1] - cy) ** 2
        mask[r_lo:r_hi, c_lo:c_hi] = dist_sq <= (radius_m + self.resolution * math.sqrt(0.5)) ** 2
        return mask


@dataclass(frozen=True)
class EnvironmentSpec:
    key: str  # 'g1_mainfloor' or 'hall_mu'
    suite_map_name: str  # value written to case["map"]
    robot: str  # 'g1' or 'go2'
    robot_radius_m: float
    default_speed_mps: float
    zones: tuple[Zone, ...]
    grid: OccupancyGrid
    bounds_xy: tuple[float, float, float, float]  # (xmin, xmax, ymin, ymax)

    def zone_by_name(self, name: str) -> Zone:
        for z in self.zones:
            if z.name == name:
                return z
        raise KeyError(f"Unknown zone {name!r} in {self.key}")


def _read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    idx = 0

    def next_token() -> bytes:
        nonlocal idx
        n = len(data)
        while idx < n:
            if data[idx : idx + 1] == b"#":
                while idx < n and data[idx : idx + 1] != b"\n":
                    idx += 1
            elif data[idx : idx + 1].isspace():
                idx += 1
            else:
                break
        start = idx
        while idx < n and not data[idx : idx + 1].isspace() and data[idx : idx + 1] != b"#":
            idx += 1
        return data[start:idx]

    magic = next_token()
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    if magic == b"P5":
        idx += 1  # single whitespace byte after maxval
        dtype = np.uint8 if maxval < 256 else ">u2"
        arr = np.frombuffer(data, dtype=dtype, count=width * height, offset=idx)
        return arr.reshape((height, width)).astype(np.float32)
    if magic == b"P2":
        vals = [int(next_token()) for _ in range(width * height)]
        return np.asarray(vals, dtype=np.float32).reshape((height, width))
    raise ValueError(f"Unsupported PGM format {magic!r} in {path}")


def _load_ros_occupancy(map_yaml: Path, target_res: float = 0.10) -> OccupancyGrid:
    params = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    shade = _read_pgm(map_yaml.parent / params["image"]) / 255.0
    prob = shade if params.get("negate", 0) else 1.0 - shade
    resolution = float(params["resolution"])
    origin = tuple(float(v) for v in params["origin"])
    free = prob < float(params["free_thresh"])

    keepout_yaml = map_yaml.with_name("keepout.yaml")
    if keepout_yaml.is_file():
        kp = yaml.safe_load(keepout_yaml.read_text(encoding="utf-8"))
        kshade = _read_pgm(keepout_yaml.parent / kp["image"]) / 255.0
        kprob = kshade if kp.get("negate", 0) else 1.0 - kshade
        if kprob.shape == free.shape:
            free &= kprob < float(kp["occupied_thresh"])

    step = max(1, round(target_res / resolution))
    if step > 1:
        rows, cols = free.shape
        pad_r = (-rows) % step
        pad_c = (-cols) % step
        free = np.pad(free, ((pad_r, 0), (0, pad_c)), constant_values=False)
        free = free.reshape(free.shape[0] // step, step, free.shape[1] // step, step).all(axis=(1, 3))
        resolution *= step
    return OccupancyGrid(free=free, resolution=resolution, origin=origin)


def load_g1_mainfloor(repo_root: Path = REPO_ROOT) -> EnvironmentSpec:
    places_yaml = repo_root / "src/rcpt_bringup/maps/g1_mainfloor.yaml"
    nav_yaml = repo_root / "src/rcpt_bringup/maps/g1_mainfloor/map.yaml"
    data = yaml.safe_load(places_yaml.read_text(encoding="utf-8"))

    zones = []
    for name, entry in data["places"].items():
        if name == "start":
            continue
        pose = entry["pose"]
        zones.append(
            Zone(
                name=name,
                x_m=float(pose["x"]),
                y_m=float(pose["y"]),
                yaw_deg=float(pose.get("yaw_deg", 0.0)),
                names=dict(entry.get("names", {})),
                aliases=tuple(str(a) for a in entry.get("aliases", ())),
            )
        )

    grid = _load_ros_occupancy(nav_yaml, target_res=0.10)
    rows, cols = np.nonzero(grid.free)
    pts = grid.xy(rows, cols)
    bounds = (
        float(pts[:, 0].min()) - 0.5,
        float(pts[:, 0].max()) + 0.5,
        float(pts[:, 1].min()) - 0.5,
        float(pts[:, 1].max()) + 0.5,
    )
    return EnvironmentSpec(
        key="g1_mainfloor",
        suite_map_name="g1_mainfloor_realistic",
        robot="g1",
        robot_radius_m=0.34,
        default_speed_mps=0.45,
        zones=tuple(zones),
        grid=grid,
        bounds_xy=bounds,
    )


def _rasterize_hall_mu_from_mujoco(scene_xml: Path, layout: dict, resolution: float = 0.10) -> OccupancyGrid:
    import mujoco

    env = layout["envelope"]
    xmin, xmax = float(env["xmin"]), float(env["xmax"])
    ymin, ymax = float(env["ymin"]), float(env["ymax"])
    recess = layout.get("reception_recess", {})
    xmax_ext = max(xmax, float(recess.get("back_x", xmax)))

    margin = 0.5
    ox, oy = xmin - margin, ymin - margin
    cols = math.ceil((xmax_ext + margin - ox) / resolution)
    rows = math.ceil((ymax + margin - oy) / resolution)

    # Start free only inside the indoor hall envelope (+ reception recess)
    grid = OccupancyGrid(free=np.zeros((rows, cols), dtype=bool), resolution=resolution, origin=(ox, oy, 0.0))
    rr, cc = np.ogrid[:rows, :cols]
    pts = grid.xy(rr, cc)
    px, py = pts[..., 0], pts[..., 1]
    wall_t = float(env.get("wall_thickness", 0.16))
    inside = (
        (px >= xmin + wall_t / 2)
        & (px <= xmax - wall_t / 2)
        & (py >= ymin + wall_t / 2)
        & (py <= ymax - wall_t / 2)
    )
    if recess:
        ry0, ry1 = float(recess["y"][0]), float(recess["y"][1])
        inside |= (px >= xmax - wall_t / 2) & (px <= xmax_ext - wall_t / 2) & (py >= ry0) & (py <= ry1)
    grid.free[:] = inside

    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    robot_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if robot_body < 0:
        robot_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")

    def is_robot_body(bid: int) -> bool:
        b = bid
        while b > 0:
            if b == robot_body:
                return True
            b = int(model.body_parentid[b])
        return False

    for gid in range(model.ngeom):
        if model.geom_contype[gid] == 0 and model.geom_conaffinity[gid] == 0:
            continue
        if is_robot_body(int(model.geom_bodyid[gid])):
            continue
        gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        if "floor" in gname or "exterior" in gname or "ground" in gname or "ramp" in gname:
            continue

        pos = data.geom_xpos[gid]
        mat = data.geom_xmat[gid].reshape(3, 3)
        gtype = int(model.geom_type[gid])
        sz = model.geom_size[gid]

        if gtype == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        if gtype == mujoco.mjtGeom.mjGEOM_BOX:
            # Exact z-range of oriented box
            z_half = abs(mat[2, 0]) * sz[0] + abs(mat[2, 1]) * sz[1] + abs(mat[2, 2]) * sz[2]
            z_min, z_max = pos[2] - z_half, pos[2] + z_half
            if z_max <= 0.04 or z_min >= 1.35:
                continue
            # Project local box onto world XY (boxes in hall_mu are Z-aligned, but handle general yaw)
            yaw_deg = math.degrees(math.atan2(mat[1, 0], mat[0, 0]))
            # If rotated around X or Y (like a sloped bleacher), fall back to world-aligned XY half-extents
            if abs(mat[2, 2]) > 0.95:
                mask = grid.rasterize_obb(float(pos[0]), float(pos[1]), 2.0 * float(sz[0]), 2.0 * float(sz[1]), yaw_deg)
            else:
                hx = abs(mat[0, 0]) * sz[0] + abs(mat[0, 1]) * sz[1] + abs(mat[0, 2]) * sz[2]
                hy = abs(mat[1, 0]) * sz[0] + abs(mat[1, 1]) * sz[1] + abs(mat[1, 2]) * sz[2]
                mask = grid.rasterize_obb(float(pos[0]), float(pos[1]), 2.0 * float(hx), 2.0 * float(hy), 0.0)
            grid.free &= ~mask
        elif gtype in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE):
            r = float(sz[0])
            h_half = float(sz[1]) + (r if gtype == mujoco.mjtGeom.mjGEOM_CAPSULE else 0.0)
            z_half = abs(mat[2, 2]) * h_half + math.sqrt(max(0.0, 1.0 - mat[2, 2] ** 2)) * r
            z_min, z_max = pos[2] - z_half, pos[2] + z_half
            if z_max <= 0.04 or z_min >= 1.35:
                continue
            mask = grid.rasterize_disk(float(pos[0]), float(pos[1]), r)
            grid.free &= ~mask
        elif gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
            r = float(sz[0])
            if pos[2] + r <= 0.04 or pos[2] - r >= 1.35:
                continue
            mask = grid.rasterize_disk(float(pos[0]), float(pos[1]), r)
            grid.free &= ~mask

    return grid


def _rasterize_hall_mu_from_layout(layout: dict, resolution: float = 0.10) -> OccupancyGrid:
    """Pure-Python fallback rasterizer using environments/hall_mu/config/layout.yaml."""
    env = layout["envelope"]
    xmin, xmax = float(env["xmin"]), float(env["xmax"])
    ymin, ymax = float(env["ymin"]), float(env["ymax"])
    margin = 0.5
    ox, oy = xmin - margin, ymin - margin
    cols = math.ceil((xmax + margin - ox) / resolution)
    rows = math.ceil((ymax + margin - oy) / resolution)
    grid = OccupancyGrid(free=np.zeros((rows, cols), dtype=bool), resolution=resolution, origin=(ox, oy, 0.0))
    rr, cc = np.ogrid[:rows, :cols]
    pts = grid.xy(rr, cc)
    wall_t = float(env.get("wall_thickness", 0.16))
    grid.free[:] = (
        (pts[..., 0] >= xmin + wall_t)
        & (pts[..., 0] <= xmax - wall_t)
        & (pts[..., 1] >= ymin + wall_t)
        & (pts[..., 1] <= ymax - wall_t)
    )

    # Wood pod & bleachers
    wp = layout["wood_pod"]
    grid.free &= ~grid.rasterize_obb(
        (wp["x0"] + wp["x1"]) / 2, (wp["wall_y"] + wp["rear_wall_y"]) / 2,
        wp["x1"] - wp["x0"], wp["rear_wall_y"] - wp["wall_y"], 0.0,
    )
    bx0, bx1, by0, by1 = layout["bleachers"]["bounds"]
    grid.free &= ~grid.rasterize_obb((bx0 + bx1) / 2, (by0 + by1) / 2, bx1 - bx0, by1 - by0, 0.0)

    # Cafe counter
    cafe = layout["cafe"]
    cy0, cy1 = cafe["counter_y"]
    grid.free &= ~grid.rasterize_obb(cafe["counter_x"] + 0.45, (cy0 + cy1) / 2, 0.9, cy1 - cy0, 0.0)

    # Columns
    cw = float(layout["columns"]["width"])
    omit = {tuple(p) for p in layout["columns"].get("omit", [])}
    for cx in layout["columns"]["x"]:
        for cy in layout["columns"]["y"]:
            if (cx, cy) not in omit:
                grid.free &= ~grid.rasterize_obb(cx, cy, cw, cw, 0.0)

    # Sofas, armchairs, tables, vending, bins
    for s in layout["sofas"]:
        grid.free &= ~grid.rasterize_obb(s["xy"][0], s["xy"][1], float(s["width"]), 0.90, float(s["yaw_deg"]))
    for a in layout["armchairs"]:
        grid.free &= ~grid.rasterize_obb(a["xy"][0], a["xy"][1], 0.88, 0.85, float(a["yaw_deg"]))
    for t in layout["tables"]:
        if t["kind"] == "round":
            grid.free &= ~grid.rasterize_disk(t["xy"][0], t["xy"][1], float(t["radius"]) + 0.55)
        else:
            w, d = t["size"]
            grid.free &= ~grid.rasterize_obb(t["xy"][0], t["xy"][1], float(w), float(d) + 0.90, float(t["yaw_deg"]))
    v = layout["vending"]
    for vy, vw, vd in zip(v["y"], v["widths"], v["depths"]):
        grid.free &= ~grid.rasterize_obb(float(v["x"]), float(vy), float(vd), float(vw), 0.0)
    for b in layout["bins"]:
        bx, by = b["xy"]
        if b["axis"] == "x":
            grid.free &= ~grid.rasterize_obb(bx, by, 1.5, 0.45, 0.0)
        else:
            grid.free &= ~grid.rasterize_obb(bx, by, 0.45, 1.5, 0.0)

    return grid


def load_hall_mu(repo_root: Path = REPO_ROOT, places_yaml: Path | None = None,
                 *, grid: OccupancyGrid | None = None) -> EnvironmentSpec:
    places_path = places_yaml or (HERE / "hall_mu_places.yaml")
    layout_path = repo_root / "environments/hall_mu/config/layout.yaml"
    scene_xml = repo_root / "environments/hall_mu/scene/hall_go2.xml"

    pdata = yaml.safe_load(places_path.read_text(encoding="utf-8"))
    layout = yaml.safe_load(layout_path.read_text(encoding="utf-8"))

    zones = []
    for name, entry in pdata["places"].items():
        if name == "start":
            continue
        pose = entry["pose"]
        zones.append(
            Zone(
                name=name,
                x_m=float(pose["x"]),
                y_m=float(pose["y"]),
                yaw_deg=float(pose.get("yaw_deg", 0.0)),
                names=dict(entry.get("names", {})),
                aliases=tuple(str(a) for a in entry.get("aliases", ())),
            )
        )

    if grid is None:
        try:
            grid = _rasterize_hall_mu_from_mujoco(scene_xml, layout, resolution=0.10)
        except Exception:
            grid = _rasterize_hall_mu_from_layout(layout, resolution=0.10)

    env = layout["envelope"]
    bounds = (
        float(env["xmin"]) - 0.5,
        float(env["xmax"]) + 0.5,
        float(env["ymin"]) - 0.5,
        float(env["ymax"]) + 0.5,
    )
    return EnvironmentSpec(
        key="hall_mu",
        suite_map_name="hall_mu",
        robot=str(pdata.get("robot", "go2")),
        robot_radius_m=float(pdata.get("robot_radius_m", 0.36)),
        default_speed_mps=float(pdata.get("default_speed_mps", 0.40)),
        zones=tuple(zones),
        grid=grid,
        bounds_xy=bounds,
    )


def load_environment(key: str, repo_root: Path = REPO_ROOT) -> EnvironmentSpec:
    if key in ("g1_mainfloor", "g1_mainfloor_realistic", "university"):
        return load_g1_mainfloor(repo_root)
    if key in ("hall_mu", "asfabrik"):
        return load_hall_mu(repo_root)
    raise ValueError(f"Unknown environment {key!r}. Use 'g1_mainfloor' or 'hall_mu'.")
