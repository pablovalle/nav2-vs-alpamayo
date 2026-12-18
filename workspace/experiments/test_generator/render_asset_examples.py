"""Render visual asset examples (studio close-up + in-situ 3D view) using NATIVE 3D assets of each environment."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src" / "rcpt_common"))
sys.path.insert(0, str(REPO_ROOT / "src" / "rcpt_bringup"))
sys.path.insert(0, str(REPO_ROOT / "receptionist_mujoco" / "src" / "rcpt_mujoco"))

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.mainfloor_scene import _materials, _rounded_box_mesh, _sofa_mesh
from rcpt_mujoco.scene import write_scene

from .maps import load_environment
from .scenarios import ASSET_CATALOG, SCENARIO_MAP

OUTPUT_ROOT = Path(__file__).resolve().parent / "output" / "asset_examples"
PANEL_W, PANEL_H = 800, 600
HEADER_H = 84
FOOTER_H = 44

HALL_MU_BODY_MAP: dict[str, str] = {
    "hall_recycling_bin": "hm_wood_bins_0_red",
    "hall_chair": "hm_cafe_round_1_chair0",
    "hall_armchair": "hm_high_chair_1",
    "hall_round_table": "hm_cafe_round_1",
    "hall_queue_post": "hm_stored_queue_post_0",
}

ASSET_LABELS_ES: dict[str, str] = {
    "cafe_stool": "Taburete alto (zona maquinas vending)",
    "cafe_table": "Mesa alta (zona maquinas vending)",
    "lounge_table": "Mesa baja de cafe (zona lounge)",
    "lounge_sofa": "Sofa tapizado (zona lounge)",
    "hall_recycling_bin": "Papelera de reciclaje (estacion hall)",
    "hall_chair": "Silla blanca patas roble (comedor/cafeteria)",
    "hall_armchair": "Sillon rojo tapizado (zona lounge)",
    "hall_round_table": "Mesa redonda (comedor/cafeteria)",
    "hall_queue_post": "Poste separador de cola (zona vending)",
}


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    )
    for path in candidates:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _quat_z(yaw_deg: float) -> str:
    half = math.radians(yaw_deg) / 2.0
    return f"{math.cos(half):.6f} 0 0 {math.sin(half):.6f}"


def _add_g1_native_assets_to_root(root: ET.Element) -> None:
    """Register mainfloor native furniture meshes & materials in a studio XML root."""
    tex_dir = REPO_ROOT / "receptionist_mujoco/src/rcpt_mujoco/scenes/textures"
    _materials(root, tex_dir)
    assets = root.find("asset")
    assert assets is not None
    _sofa_mesh(assets)
    _rounded_box_mesh(assets, "mf_lounge_table_top", (0.51, 0.271, 0.018), 0.011)
    for name, size, radius in (
        ("cafe_base", (0.225, 0.225, 0.014), 0.012),
        ("cafe_edge", (0.417, 0.385, 0.012), 0.011),
        ("cafe_top", (0.416, 0.384, 0.008), 0.007),
        ("stool_base", (0.151, 0.151, 0.012), 0.01),
        ("stool_stem", (0.027, 0.027, 0.34), 0.003),
        ("stool_footrest", (0.12, 0.079, 0.009), 0.007),
        ("stool_seat", (0.169, 0.161, 0.018), 0.017),
        ("stool_lip", (0.022, 0.159, 0.021), 0.019),
    ):
        _rounded_box_mesh(assets, f"mf_{name}", size, radius)


def _spawn_g1_native_body(worldbody: ET.Element, asset: str, body_name: str, x: float, y: float, yaw_deg: float) -> None:
    """Spawn exact native g1_mainfloor furniture geometry from mainfloor_scene.py."""
    body = ET.SubElement(worldbody, "body", name=body_name, pos=f"{x:.4f} {y:.4f} 0", quat=_quat_z(yaw_deg))
    vis = {"group": "1", "contype": "0", "conaffinity": "0"}

    def rod(part: str, a: tuple[float, float, float], b: tuple[float, float, float], r: float, mat: str) -> None:
        ft = f"{a[0]:.4f} {a[1]:.4f} {a[2]:.4f} {b[0]:.4f} {b[1]:.4f} {b[2]:.4f}"
        ET.SubElement(body, "geom", name=f"{body_name}_{part}", type="capsule", fromto=ft, size=f"{r:.4f}", material=f"mf_{mat}", **vis)

    def mesh(part: str, mname: str, px: float, py: float, pz: float, mat: str) -> None:
        ET.SubElement(body, "geom", name=f"{body_name}_{part}", type="mesh", mesh=f"mf_{mname}",
                      pos=f"{px:.4f} {py:.4f} {pz:.4f}", material=f"mf_{mat}", **vis)

    if asset == "lounge_sofa":
        mesh("body", "sofa_upholstered", 0.0, 0.0, 0.0, "upholstery")
        for s_i, du in enumerate((-0.79, 0.79)):
            for l_i, dv in enumerate((-0.27, 0.27)):
                rod(f"leg_{s_i}_{l_i}", (du, dv, 0.016), (0.94 * du, 0.92 * dv, 0.19), 0.020, "powder_coat")
    elif asset == "lounge_table":
        mesh("top", "lounge_table_top", 0.0, 0.0, 0.409, "table")
        for s_i, du in enumerate((-0.375, 0.375)):
            for l_i, dv in enumerate((-0.19, 0.19)):
                rod(f"leg_{s_i}_{l_i}", (du, 1.1 * dv, 0.016), (du, dv, 0.391), 0.014, "powder_coat")
            rod(f"rail_{s_i}", (du, -0.21, 0.023), (du, 0.21, 0.023), 0.014, "powder_coat")
    elif asset == "cafe_table":
        mesh("base", "cafe_base", 0.0, 0.0, 0.022, "steel")
        ET.SubElement(body, "geom", name=f"{body_name}_post", type="cylinder",
                      pos="0 0 0.544", size="0.039 0.510", material="mf_steel", **vis)
        mesh("edge", "cafe_edge", 0.0, 0.0, 1.056, "powder_coat")
        mesh("top", "cafe_top", 0.0, 0.0, 1.065, "cafe_laminate")
    elif asset == "cafe_stool":
        mesh("base", "stool_base", 0.0, 0.0, 0.022, "steel")
        mesh("stem", "stool_stem", 0.0, 0.0, 0.368, "steel")
        mesh("footrest", "stool_footrest", -0.095, 0.0, 0.248, "steel")
        mesh("seat", "stool_seat", 0.0, 0.0, 0.721, "stool_seat")
        mesh("lip", "stool_lip", 0.147, 0.0, 0.748, "stool_seat")
    else:
        raise ValueError(f"Unknown g1_mainfloor native asset: {asset}")


def _spawn_hall_native_body(
    worldbody: ET.Element,
    furniture_root: ET.Element,
    asset: str,
    body_name: str,
    x: float,
    y: float,
    yaw_deg: float,
) -> None:
    """Clone exact native hall_mu furniture <body> from environments/hall_mu/scene/furniture.xml."""
    src_name = HALL_MU_BODY_MAP[asset]
    src = furniture_root.find(f".//body[@name='{src_name}']")
    if src is None:
        raise KeyError(f"Could not find native hall_mu body {src_name!r}")
    cloned = copy.deepcopy(src)
    cloned.set("name", body_name)
    cloned.set("pos", f"{x:.4f} {y:.4f} 0")
    cloned.set("quat", _quat_z(yaw_deg))
    cloned.attrib.pop("euler", None)
    for idx, geom in enumerate(cloned.findall(".//geom")):
        geom.set("name", f"{body_name}_g{idx}")
        # Keep collision geoms hidden (group=3) and visual geoms visible (group=1)
        if geom.get("group") == "3":
            geom.set("contype", "0")
            geom.set("conaffinity", "0")
    worldbody.append(cloned)


def _render_free_camera(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    eye: tuple[float, float, float],
    target: tuple[float, float, float],
    width: int = PANEL_W,
    height: int = PANEL_H,
    fovy: float = 50.0,
    show_group4: bool = False,
) -> np.ndarray:
    renderer = mujoco.Renderer(model, height=height, width=width)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = [1, 1, 1, 0, int(show_group4), 1]
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    dx = target[0] - eye[0]
    dy = target[1] - eye[1]
    dz = target[2] - eye[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    cam.lookat[:] = target
    cam.distance = max(dist, 0.2)
    cam.azimuth = math.degrees(math.atan2(eye[1] - target[1], eye[0] - target[0]))
    horiz = math.hypot(eye[0] - target[0], eye[1] - target[1])
    cam.elevation = -math.degrees(math.atan2(eye[2] - target[2], max(horiz, 1e-6)))
    model.vis.global_.fovy = fovy
    renderer.update_scene(data, camera=cam, scene_option=opt)
    img = renderer.render()
    renderer.close()
    return img


def _render_studio_native(env_key: str, unique_assets: list[str], hall_furn_root: ET.Element | None = None) -> np.ndarray:
    """Render clean 3/4 studio close-up of the exact native 3D asset(s) of env_key."""
    root = ET.Element("mujoco", model=f"studio_{env_key}")
    hall_dir = REPO_ROOT / "environments/hall_mu/scene"
    if env_key == "hall_mu":
        ET.SubElement(
            root, "compiler", angle="radian",
            meshdir=str((hall_dir / "../assets").resolve()),
            texturedir=str((hall_dir / "../assets/textures").resolve()),
            autolimits="true",
        )
        ET.SubElement(root, "include", file=str((hall_dir / "materials.xml").resolve()))
        ET.SubElement(root, "include", file=str((hall_dir / "meshes.xml").resolve()))
    ET.SubElement(root, "option", gravity="0 0 -9.81")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth=str(PANEL_W), offheight=str(PANEL_H), fovy="44")
    ET.SubElement(vis, "headlight", ambient="0.34 0.34 0.34", diffuse="0.24 0.24 0.24", specular="0.08 0.08 0.08")
    ET.SubElement(vis, "quality", shadowsize="2048", offsamples="4")

    asset_el = ET.SubElement(root, "asset")
    ET.SubElement(
        asset_el, "texture", name="studio_grid_tex", type="2d", builtin="checker",
        rgb1="0.84 0.86 0.89", rgb2="0.76 0.79 0.83", width="512", height="512",
        mark="edge", markrgb="0.60 0.64 0.70",
    )
    ET.SubElement(asset_el, "material", name="studio_grid_mat", texture="studio_grid_tex", texrepeat="12 12", reflectance="0.0")
    ET.SubElement(
        asset_el, "texture", type="skybox", builtin="gradient",
        rgb1="0.91 0.93 0.96", rgb2="0.79 0.83 0.88", width="128", height="256",
    )

    if env_key == "g1_mainfloor":
        _add_g1_native_assets_to_root(root)

    wb = ET.SubElement(root, "worldbody")
    ET.SubElement(wb, "light", pos="2.8 -2.8 4.2", dir="-0.5 0.5 -0.8", diffuse="0.50 0.50 0.50", specular="0.12 0.12 0.12", castshadow="true")
    ET.SubElement(wb, "light", pos="-2.4 2.4 3.2", dir="0.4 -0.4 -0.8", diffuse="0.24 0.24 0.28", specular="0.05 0.05 0.05", castshadow="false")
    ET.SubElement(wb, "geom", name="studio_floor", type="plane", size="6 6 0.1", material="studio_grid_mat")

    n = len(unique_assets)
    widths = [ASSET_CATALOG[a][0] for a in unique_assets]
    spacing = max(1.15, (sum(widths) / max(n, 1)) + 0.55)
    xs = [((i - (n - 1) / 2.0) * spacing) for i in range(n)]
    max_h = max(ASSET_CATALOG[a][2] for a in unique_assets)
    max_span = max(max(ASSET_CATALOG[a][0], ASSET_CATALOG[a][1]) for a in unique_assets)

    for idx, name in enumerate(unique_assets):
        yaw = 28.0 if name not in ("lounge_sofa", "hall_armchair") else 35.0
        if env_key == "g1_mainfloor":
            _spawn_g1_native_body(wb, name, f"studio_{name}_{idx}", xs[idx], 0.0, yaw)
        else:
            assert hall_furn_root is not None
            _spawn_hall_native_body(wb, hall_furn_root, name, f"studio_{name}_{idx}", xs[idx], 0.0, yaw)

    with tempfile.TemporaryDirectory(prefix=f"studio_{env_key}_") as td:
        xml_path = Path(td) / "studio.xml"
        ET.ElementTree(root).write(xml_path, encoding="unicode")
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        dist = max(1.70, max_span * 1.55 + (0.75 if n > 1 else 0.0))
        eye = (0.35 * dist, -dist, 0.58 * dist + 0.28)
        target = (0.0, 0.0, max_h * 0.45)
        return _render_free_camera(model, data, eye, target, fovy=44.0)


def _line_is_free(grid, p0: tuple[float, float], p1: tuple[float, float], samples: int = 28) -> bool:
    for i in range(1, samples + 1):
        t = i / samples
        x = p0[0] + t * (p1[0] - p0[0])
        y = p0[1] + t * (p1[1] - p0[1])
        if not grid.is_free_xy((x, y)):
            return False
    return True


def _pick_unobstructed_camera(grid, objs: list[dict], preferred_dist: float = 3.2) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    cx = float(np.mean([o["x_m"] for o in objs]))
    cy = float(np.mean([o["y_m"] for o in objs]))
    max_h = max(float(o["height_m"]) for o in objs)
    best = None
    best_score = -1.0
    for dist in (preferred_dist, 2.7, 2.2, 3.8, 1.9):
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            ex = cx + dist * math.cos(rad)
            ey = cy + dist * math.sin(rad)
            if _line_is_free(grid, (cx, cy), (ex, ey), samples=28):
                clear = sum(
                    1
                    for a in range(0, 360, 45)
                    if grid.is_free_xy((ex + 0.35 * math.cos(math.radians(a)), ey + 0.35 * math.sin(math.radians(a))))
                )
                score = clear * 10.0 + dist
                if score > best_score:
                    best_score = score
                    best = ((ex, ey, 1.65), (cx, cy, max(0.35, max_h * 0.48)))
        if best is not None and best_score >= 80.0:
            break
    if best is None:
        best = ((cx - 2.4, cy - 1.5, 1.8), (cx, cy, 0.45))
    return best


def _select_representative_case(cases: list[dict], scenario_id: str, env_key: str) -> dict:
    preferred_routes = {
        "g1_mainfloor": [("entrance", "lounge"), ("lounge", "vending_machines"), ("secretariat", "vending_machines")],
        "hall_mu": [("reception", "cafe"), ("bleachers", "lounge"), ("reception", "toilets")],
    }
    matching = [c for c in cases if c["scenario_id"] == scenario_id]
    for s_zone, g_zone in preferred_routes.get(env_key, ()):
        for c in matching:
            if c.get("start_zone") == s_zone and c.get("goal_zone") == g_zone:
                return c
    return matching[0]


def _load_g1_mainfloor_with_native(raw_objs: list[dict], tmp_dir: Path) -> tuple[mujoco.MjModel, mujoco.MjData]:
    floor = load_floor_map(REPO_ROOT / "src/rcpt_bringup/maps/g1_mainfloor.yaml")
    template = REPO_ROOT / "receptionist_mujoco/src/rcpt_mujoco/scenes/planar_g1.xml"
    nav_map = REPO_ROOT / "src/rcpt_bringup/maps/g1_mainfloor/map.yaml"
    layout = REPO_ROOT / "receptionist_mujoco/src/rcpt_mujoco/config/g1_mainfloor_layout.yaml"
    scene_path, _ = write_scene(floor, template, tmp_dir, nav_map=nav_map, objects=(), layout=layout)
    tree = ET.parse(scene_path)
    wb = tree.find("worldbody")
    for name in ("base", "obstacle"):
        el = wb.find(f"body[@name='{name}']")
        if el is not None:
            wb.remove(el)
    for idx, o in enumerate(raw_objs):
        _spawn_g1_native_body(wb, o["asset"], f"s_native_{idx}", float(o["x_m"]), float(o["y_m"]), float(o["yaw_deg"]))
    tree.write(scene_path, encoding="unicode")
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def _load_hall_mu_with_native(
    raw_objs: list[dict],
    hall_furn_root: ET.Element,
    tmp_dir: Path,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    hall_dir = REPO_ROOT / "environments/hall_mu/scene"
    tree = ET.parse(hall_dir / "hall.xml")
    root = tree.getroot()
    comp = root.find("compiler")
    comp.set("meshdir", str((hall_dir / "../assets").resolve()))
    comp.set("texturedir", str((hall_dir / "../assets/textures").resolve()))
    for inc in root.findall("include"):
        inc.set("file", str((hall_dir / inc.get("file")).resolve()))
    if raw_objs:
        wb = ET.SubElement(root, "worldbody")
        for idx, o in enumerate(raw_objs):
            _spawn_hall_native_body(
                wb, hall_furn_root, o["asset"], f"s_native_{idx}",
                float(o["x_m"]), float(o["y_m"]), float(o["yaw_deg"]),
            )
    out_xml = tmp_dir / "hall_with_native_objects.xml"
    tree.write(out_xml, encoding="unicode")
    model = mujoco.MjModel.from_xml_path(str(out_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def _compose_scenario_card(
    env_key: str,
    robot: str,
    scenario_id: str,
    case: dict,
    studio_img: np.ndarray,
    insitu_img: np.ndarray,
    out_path: Path,
) -> None:
    spec = SCENARIO_MAP[scenario_id]
    objs = case["objects"]
    unique_assets = list(dict.fromkeys(o["asset"] for o in objs))
    asset_parts = []
    for a in unique_assets:
        w, d, h, _ = ASSET_CATALOG[a]
        cnt = sum(1 for o in objs if o["asset"] == a)
        asset_parts.append(f"{cnt}x {a} ({w:.2f}x{d:.2f}x{h:.2f} m) — {ASSET_LABELS_ES.get(a, a)}")
    subtitle = "   +   ".join(asset_parts)

    canvas = Image.new("RGB", (PANEL_W * 2, HEADER_H + PANEL_H + FOOTER_H), (22, 26, 33))
    draw = ImageDraw.Draw(canvas)
    font_title = _load_font(25, bold=True)
    font_sub = _load_font(15, bold=False)
    font_label = _load_font(15, bold=True)

    draw.text((22, 14), f"{env_key} ({robot.upper()})  |  {scenario_id}: {spec.slug}", fill=(245, 248, 252), font=font_title)
    draw.text((22, 50), subtitle, fill=(145, 205, 255), font=font_sub)

    canvas.paste(Image.fromarray(studio_img), (0, HEADER_H))
    canvas.paste(Image.fromarray(insitu_img), (PANEL_W, HEADER_H))
    draw.line([(PANEL_W, HEADER_H), (PANEL_W, HEADER_H + PANEL_H)], fill=(45, 52, 66), width=3)

    for x0, text in (
        (16, f"ASSET NATIVO DE {env_key.upper()} — close-up 3D"),
        (PANEL_W + 16, f"IN-SITU EN {env_key.upper()} — caso {case['id']}"),
    ):
        bbox = draw.textbbox((x0, HEADER_H + 12), text, font=font_label)
        draw.rectangle([bbox[0] - 8, bbox[1] - 5, bbox[2] + 8, bbox[3] + 5], fill=(18, 22, 29))
        draw.text((x0, HEADER_H + 12), text, fill=(240, 244, 248), font=font_label)

    footer_y = HEADER_H + PANEL_H + 12
    draw.text((22, footer_y), spec.description, fill=(195, 204, 218), font=font_sub)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)


def _compose_catalog_sheet(env_key: str, robot: str, asset_names: list[str], hall_furn_root: ET.Element | None, out_path: Path) -> None:
    """Create a clean catalog grid of all native assets used in S1-S7 for this environment."""
    tw, th = 600, 450
    cols = 3 if len(asset_names) > 4 else 2
    rows = math.ceil(len(asset_names) / cols)
    canvas = Image.new("RGB", (tw * cols, HEADER_H + th * rows), (22, 26, 33))
    draw = ImageDraw.Draw(canvas)
    font_title = _load_font(25, bold=True)
    font_sub = _load_font(16, bold=False)
    font_label = _load_font(15, bold=True)

    draw.text((22, 14), f"{env_key} ({robot.upper()}) — Catalogo de assets nativos usados en S1-S7", fill=(245, 248, 252), font=font_title)
    draw.text((22, 49), f"{len(asset_names)} muebles reales del edificio (modelos 3D exactos del simulador)", fill=(145, 205, 255), font=font_sub)

    for idx, name in enumerate(asset_names):
        img = _render_studio_native(env_key, [name], hall_furn_root)
        pil = Image.fromarray(img).resize((tw, th), Image.Resampling.LANCZOS)
        r, c = divmod(idx, cols)
        x0, y0 = c * tw, HEADER_H + r * th
        canvas.paste(pil, (x0, y0))
        w, d, h, _ = ASSET_CATALOG[name]
        label = f"{name} ({w:.2f}x{d:.2f}x{h:.2f} m)"
        sub = ASSET_LABELS_ES.get(name, "")
        for ly, txt, col in ((y0 + 12, label, (245, 248, 252)), (y0 + 36, sub, (150, 210, 255))):
            bbox = draw.textbbox((x0 + 14, ly), txt, font=font_label)
            draw.rectangle([bbox[0] - 6, bbox[1] - 3, bbox[2] + 6, bbox[3] + 3], fill=(18, 22, 29))
            draw.text((x0 + 14, ly), txt, fill=col, font=font_label)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)


def render_environment(env_key: str) -> None:
    env = load_environment(env_key, REPO_ROOT)
    manifest_path = Path(__file__).resolve().parent / "output" / f"source_manifest_{env_key}.json"
    cases = json.loads(manifest_path.read_text(encoding="utf-8"))["cases"]
    out_dir = OUTPUT_ROOT / env_key
    out_dir.mkdir(parents=True, exist_ok=True)
    for old_png in out_dir.glob("*.png"):
        old_png.unlink()

    hall_furn_root = (
        ET.parse(REPO_ROOT / "environments/hall_mu/scene/furniture.xml").getroot()
        if env_key == "hall_mu"
        else None
    )

    # 0. Catalog overview sheet of the exact native assets used in this environment
    env_assets = (
        ["cafe_stool", "cafe_table", "lounge_table", "lounge_sofa"]
        if env_key == "g1_mainfloor"
        else ["hall_recycling_bin", "hall_chair", "hall_armchair", "hall_round_table", "hall_queue_post"]
    )
    catalog_path = out_dir / f"00_catalog_native_assets_{env_key}.png"
    _compose_catalog_sheet(env_key, env.robot, env_assets, hall_furn_root, catalog_path)
    print(f"Saved {catalog_path.relative_to(REPO_ROOT)}", flush=True)

    # 1..7 One visual card per scenario S1-S7 using exact native 3D models
    for sid in ("S1", "S2", "S3", "S4", "S5", "S6", "S7"):
        case = _select_representative_case(cases, sid, env_key)
        objs = case["objects"]
        unique_assets = list(dict.fromkeys(o["asset"] for o in objs))
        studio_img = _render_studio_native(env_key, unique_assets, hall_furn_root)

        with tempfile.TemporaryDirectory(prefix=f"{env_key}_{sid}_") as td:
            if env_key == "g1_mainfloor":
                model, data = _load_g1_mainfloor_with_native(objs, Path(td))
            else:
                assert hall_furn_root is not None
                model, data = _load_hall_mu_with_native(objs, hall_furn_root, Path(td))
            pref_dist = 3.8 if sid in ("S2", "S3", "S5", "S7") else 2.8
            eye, target = _pick_unobstructed_camera(env.grid, objs, preferred_dist=pref_dist)
            insitu_img = _render_free_camera(model, data, eye, target, fovy=54.0, show_group4=(env_key == "hall_mu"))

        slug = SCENARIO_MAP[sid].slug
        out_path = out_dir / f"{sid}_{slug}.png"
        _compose_scenario_card(env_key, env.robot, sid, case, studio_img, insitu_img, out_path)
        print(f"Saved {out_path.relative_to(REPO_ROOT)}", flush=True)


def main() -> None:
    for env_key in ("g1_mainfloor", "hall_mu"):
        render_environment(env_key)


if __name__ == "__main__":
    main()
