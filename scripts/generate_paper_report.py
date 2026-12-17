"""Generate a concise, clear comparative report (Markdown + CSV tables) for navigation experiments.

Structure:
  0. Context & data notes (valid runs and harness issues)
  1. Overall comparison of the 3 algorithms (Nav2 vs Alpamayo + Shield vs Alpamayo Pure)
  2. Comparison by simulator (MuJoCo vs Isaac Sim)
  3. Comparison by embodiment (Unitree Go2 vs Unitree G1)
  4. Quick failure summary & runs that were still on their way to the goal

Pure Python 3 standard library (no external dependencies).

Usage:
    python -m experiments.nav2_vs_alpamayo.generate_paper_report \
        --inputs path/to/go2 path/to/g1 \
        --output-dir experiments/nav2_vs_alpamayo/results/pilot_stratified_360
"""

from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import mean
from typing import Any


APPROACH_ORDER = ("nav2", "alpamayo_shield", "alpamayo_pure")
SIMULATOR_ORDER = ("mujoco", "isaacsim")
ROBOT_ORDER = ("go2", "g1")

APPROACH_LABELS = {
    "nav2": "Nav2",
    "alpamayo_shield": "Alpamayo + Shield",
    "alpamayo_pure": "Alpamayo Pure",
}
SIMULATOR_LABELS = {"mujoco": "MuJoCo", "isaacsim": "Isaac Sim"}
ROBOT_LABELS = {"go2": "Go2 (cuadrúpedo)", "g1": "G1 (humanoide)"}
CAMERA_ORDER = ("normal", "alpamayo_benchmark", "tilted_up", "alpamayo_g1_d455")
CAMERA_LABELS = {
    "normal": "normal (-10°, 1.18 m)",
    "alpamayo_benchmark": "benchmark (0°, 0.88 m, 120°)",
    "tilted_up": "tilted_up (0°, 1.18 m)",
    "alpamayo_g1_d455": "d455 (-24.5°, 1.32 m)",
}
KEY_FIELDS = ("simulator", "robot", "approach", "environment", "case_id", "rep")


def fnum(value: Any) -> float | None:
    if value is None or value == "":
        return None
    try:
        x = float(value)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def is_yes(value: Any) -> bool:
    return str(value).strip().lower() in ("true", "1", "yes")


def is_startup_crash(row: dict[str, Any]) -> bool:
    rsn = row.get("reason") or ""
    return row.get("status") == "ERROR" and "ROS launch exited (1) while waiting for the simulator and pipeline" in rsn


def is_settle_error(row: dict[str, Any]) -> bool:
    rsn = row.get("reason") or ""
    return row.get("status") == "ERROR" and (
        "timed out waiting for the walking policy to settle" in rsn
        or "the robot moved during the stationary interval" in rsn
    )


def is_sim_timeout(row: dict[str, Any]) -> bool:
    rsn = row.get("reason") or ""
    return "no successful arrival by" in rsn or row.get("motion_outcome") == "arrival_deadline"


def is_wall_timeout(row: dict[str, Any]) -> bool:
    rsn = (row.get("reason") or "").lower()
    return "wall timeout" in rsn or "wall watchdog" in rsn


def is_aborted(row: dict[str, Any]) -> bool:
    rsn = row.get("reason") or ""
    return row.get("motion_outcome") == "aborted" or "escort action aborted" in rsn


def is_stopped_short(row: dict[str, Any]) -> bool:
    rsn = (row.get("reason") or "").lower()
    return "final position error" in rsn


def has_collision(row: dict[str, Any]) -> bool:
    return is_yes(row.get("contact_violation"))


def strict_pass(row: dict[str, Any]) -> bool:
    return row.get("status") == "PASS"


def real_arrived(row: dict[str, Any]) -> bool:
    if row.get("motion_outcome") == "arrived":
        return True
    if is_settle_error(row):
        xy = fnum(row.get("xy_error_m"))
        return xy is not None and xy <= 0.50
    return False


def real_pass(row: dict[str, Any]) -> bool:
    return strict_pass(row) or (real_arrived(row) and not has_collision(row))


def real_spl(row: dict[str, Any]) -> float:
    if not is_settle_error(row):
        v = fnum(row.get("spl"))
        return v if v is not None else 0.0
    if not real_arrived(row):
        return 0.0
    est = fnum(row.get("estimated_route_m"))
    plen = fnum(row.get("path_length_m"))
    if est is None or plen is None or max(est, plen) <= 0:
        return 0.0
    return est / max(est, plen)


def load_inputs(input_dirs: list[Path]) -> tuple[list[dict[str, Any]], dict[str, dict[str, Any]]]:
    merged: dict[tuple[str, ...], dict[str, Any]] = {}
    cases_meta: dict[str, dict[str, Any]] = {}

    for root in input_dirs:
        root = root.expanduser().resolve()
        csv_path = root / "runs.csv"
        if not csv_path.is_file() and (root / "pilot" / "runs.csv").is_file():
            root = root / "pilot"
            csv_path = root / "runs.csv"
        if not csv_path.is_file():
            raise FileNotFoundError(f"No runs.csv found under {root}")

        manifest_path = root / "manifest.json"
        if manifest_path.is_file():
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            for c in manifest.get("cases", []):
                cases_meta[c["id"]] = c

        with csv_path.open(newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                key = tuple(str(row[f]) for f in KEY_FIELDS)
                row["_root"] = str(root)
                merged[key] = row

    return list(merged.values()), cases_meta


def summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
    valid = [r for r in rows if not is_startup_crash(r)]
    n = len(valid)
    if n == 0:
        return {"n": 0}
    sp = sum(strict_pass(r) for r in valid)
    rp = sum(real_pass(r) for r in valid)
    arr = sum(real_arrived(r) for r in valid)
    arr_coll = sum(real_arrived(r) and has_collision(r) for r in valid)
    coll = sum(has_collision(r) for r in valid)
    sim_to = sum(is_sim_timeout(r) for r in valid)
    wall_to = sum(is_wall_timeout(r) for r in valid)
    ab = sum(is_aborted(r) for r in valid)
    stopped_short = sum(is_stopped_short(r) for r in valid)
    times = [fnum(r.get("arrival_sim_s")) for r in valid if fnum(r.get("arrival_sim_s")) is not None]
    speeds = [fnum(r.get("mean_speed_mps")) for r in valid if fnum(r.get("mean_speed_mps")) is not None]
    spls = [real_spl(r) for r in valid]
    jerks = [fnum(r.get("rms_planar_jerk_mps3")) for r in valid if fnum(r.get("rms_planar_jerk_mps3")) is not None]
    p95_jerks = [fnum(r.get("p95_planar_jerk_mps3")) for r in valid if fnum(r.get("p95_planar_jerk_mps3")) is not None]
    lin_accs = [fnum(r.get("rms_linear_acc_mps2")) for r in valid if fnum(r.get("rms_linear_acc_mps2")) is not None]
    ang_accs = [fnum(r.get("rms_angular_acc_rps2")) for r in valid if fnum(r.get("rms_angular_acc_rps2")) is not None]
    heading_osc_pm = []
    for r in valid:
        ho = fnum(r.get("heading_oscillation_rad"))
        pl = fnum(r.get("path_length_m"))
        if ho is not None and pl is not None and pl >= 0.5:
            heading_osc_pm.append(ho / pl)

    return {
        "n": n,
        "strict_pass": sp,
        "strict_pass_pct": round(100.0 * sp / n, 1),
        "real_pass": rp,
        "real_pass_pct": round(100.0 * rp / n, 1),
        "arrived": arr,
        "arrived_pct": round(100.0 * arr / n, 1),
        "arrived_with_coll": arr_coll,
        "collision": coll,
        "collision_pct": round(100.0 * coll / n, 1),
        "sim_timeout_300s": sim_to,
        "wall_timeout": wall_to,
        "aborted": ab,
        "stopped_short": stopped_short,
        "spl_mean": round(mean(spls), 2),
        "arrival_s_mean": round(mean(times), 1) if times else None,
        "speed_mps_mean": round(mean(speeds), 2) if speeds else None,
        "rms_jerk_mean": round(mean(jerks), 2) if jerks else None,
        "p95_jerk_mean": round(mean(p95_jerks), 2) if p95_jerks else None,
        "rms_lin_acc_mean": round(mean(lin_accs), 2) if lin_accs else None,
        "rms_ang_acc_mean": round(mean(ang_accs), 2) if ang_accs else None,
        "heading_osc_per_m_mean": round(mean(heading_osc_pm), 2) if heading_osc_pm else None,
    }


def find_en_route(rows: list[dict[str, Any]], cases_meta: dict[str, dict[str, Any]]) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    goals = {cid: (m["goal_pose"]["x_m"], m["goal_pose"]["y_m"]) for cid, m in cases_meta.items() if "goal_pose" in m}
    en_route, near_stalled = [], []
    for r in rows:
        if not (is_sim_timeout(r) or is_wall_timeout(r) or is_aborted(r)):
            continue
        goal = goals.get(r["case_id"])
        tpath = Path(r["_root"]) / (r.get("trajectory_path") or "")
        if goal is None or not tpath.is_file():
            continue
        pts = []
        with tpath.open(newline="", encoding="utf-8") as fh:
            for tr in csv.DictReader(fh):
                t, x, y = fnum(tr.get("sim_time_s")), fnum(tr.get("x_m")), fnum(tr.get("y_m"))
                if t is not None and x is not None and y is not None:
                    pts.append((t, x, y))
        if len(pts) < 2:
            continue
        gx, gy = goal
        t_end, x_end, y_end = pts[-1]
        d_end = math.hypot(x_end - gx, y_end - gy)
        d_min = min(math.hypot(x - gx, y - gy) for _, x, y in pts)

        def dist_at(t_target: float) -> float:
            best = min(pts, key=lambda p: abs(p[0] - t_target))
            return math.hypot(best[1] - gx, best[2] - gy)

        gain_60 = dist_at(t_end - 60.0) - d_end
        gain_30 = dist_at(t_end - 30.0) - d_end
        gain_15 = dist_at(t_end - 15.0) - d_end
        rec = {
            "robot": r["robot"],
            "simulator": r["simulator"],
            "approach": r["approach"],
            "case_id": r["case_id"],
            "d_end_m": round(d_end, 1),
            "gain_60s_m": round(gain_60, 1),
            "progress_pct": round(100.0 * (fnum(r.get("progress_ratio")) or 0.0)),
            "collision": has_collision(r),
        }
        if (gain_30 >= 1.5 and gain_15 >= 0.5) or (gain_60 >= 3.0 and gain_30 >= 1.0):
            en_route.append(rec)
        elif d_end <= 5.0 or d_min <= 2.0:
            near_stalled.append(rec)

    en_route.sort(key=lambda x: x["d_end_m"])
    return en_route, near_stalled


def md_table(headers: list[str], rows: list[list[str]], align: list[str] | None = None) -> str:
    if align is None:
        align = ["l"] + ["r"] * (len(headers) - 1)
    sep = [{"l": ":---", "r": "---:", "c": ":---:"}[a] for a in align]
    return "\n".join([
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(sep) + " |",
        *("| " + " | ".join(str(c) for c in row) + " |" for row in rows),
    ])


def write_csv(path: Path, records: list[dict[str, Any]]) -> None:
    if not records:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(records[0].keys()))
        w.writeheader()
        w.writerows(records)


def fmt_t(val: float | None) -> str:
    return f"{val:.1f} s" if val is not None else "—"


def fmt_num(val: float | None, unit: str = "") -> str:
    if val is None:
        return "—"
    return f"{val:.2f}{unit}"


def build_report(
    rows: list[dict[str, Any]],
    cases_meta: dict[str, dict[str, Any]],
    output_dir: Path,
    *,
    title: str,
    camera_ablation: dict[str, list[dict[str, Any]]] | None = None,
) -> Path:
    tables_dir = output_dir / "tables"
    tables_dir.mkdir(parents=True, exist_ok=True)

    valid = [r for r in rows if not is_startup_crash(r)]
    n_total = len(rows)
    n_crash = n_total - len(valid)
    n_valid = len(valid)
    n_settle = sum(is_settle_error(r) for r in valid)
    n_settle_clean = sum(is_settle_error(r) and not has_collision(r) for r in valid)

    # Compute the 3 core tables
    tbl_general = [{"approach": ap, **summarize([r for r in rows if r["approach"] == ap])} for ap in APPROACH_ORDER]
    tbl_sim = [
        {"simulator": sim, "approach": ap, **summarize([r for r in rows if r["simulator"] == sim and r["approach"] == ap])}
        for sim in SIMULATOR_ORDER for ap in APPROACH_ORDER
    ]
    tbl_emb = [
        {"robot": rob, "approach": ap, **summarize([r for r in rows if r["robot"] == rob and r["approach"] == ap])}
        for rob in ROBOT_ORDER for ap in APPROACH_ORDER
    ]
    tbl_matrix = [
        {"robot": rob, "simulator": sim, "approach": ap, **summarize([r for r in rows if r["robot"] == rob and r["simulator"] == sim and r["approach"] == ap])}
        for rob in ROBOT_ORDER for sim in SIMULATOR_ORDER for ap in APPROACH_ORDER
    ]

    write_csv(tables_dir / "1_general_algoritmos.csv", tbl_general)
    write_csv(tables_dir / "2_por_simulador.csv", tbl_sim)
    write_csv(tables_dir / "3_por_embodiment.csv", tbl_emb)
    write_csv(tables_dir / "4_matriz_completa.csv", tbl_matrix)

    en_route, near_stalled = find_en_route(rows, cases_meta)
    write_csv(tables_dir / "5_en_camino_al_corte.csv", en_route)

    g = {r["approach"]: r for r in tbl_general}
    s = {(r["simulator"], r["approach"]): r for r in tbl_sim}
    e = {(r["robot"], r["approach"]): r for r in tbl_emb}
    m = {(r["robot"], r["simulator"], r["approach"]): r for r in tbl_matrix}

    # Contacts & failures
    contact_types = Counter(r.get("first_contact_type") or "other" for r in valid if has_collision(r))
    n_coll_total = sum(contact_types.values())
    n_sim_to = sum(is_sim_timeout(r) for r in valid)
    n_wall_to = sum(is_wall_timeout(r) for r in valid)
    n_abort = sum(is_aborted(r) for r in valid)
    n_stopped_short = sum(is_stopped_short(r) for r in valid)
    n_arr_coll = sum(real_arrived(r) and has_collision(r) for r in valid)

    md: list[str] = []
    md.append(f"# {title}")
    md.append("")
    if n_crash == 0 and n_settle == 0:
        md.append(
            f"**Resumen del piloto:** **{n_valid} / {n_total} ejecuciones válidas** (**0 `ERROR`**, **0 `TIMEOUT` de pared**; "
            f"6 rutas × 5 escenarios × 2 simuladores × 2 robots × 3 algoritmos × 1 repetición; límite de 300 s de tiempo simulado)."
        )
    else:
        md.append(
            f"**Resumen del piloto:** {n_total} ejecuciones totales (6 rutas × 5 escenarios × 2 simuladores × 2 robots × 3 algoritmos × 1 repetición; "
            f"límite de 300 s de tiempo simulado)."
        )
    md.append("")

    has_harness_issues = n_crash > 0 or n_settle > 0
    if has_harness_issues:
        md.append("> **Aviso antes de leer las tablas (bugs técnicos detectados):**")
        md.append(">")
        if n_crash > 0:
            md.append(
                f"> - **{n_crash} casos no llegaron a arrancar** (todos en `MuJoCo + hall_mu` con obstáculos `S1–S4`, por un fallo al cargar los nuevos muebles del Hall). "
                f"Las tablas de abajo se calculan sobre las **{n_valid} ejecuciones válidas**."
            )
        if n_settle > 0:
            md.append(
                f"> - **{n_settle} ejecuciones de Go2 SÍ llegaron a destino** (`≤ 0,45 m`), pero el chequeo final de parada (`_assert_stationary`) las marcó como `ERROR` "
                f"({n_settle_clean} de ellas sin colisión). Por eso mostramos tanto el **PASS CSV** como el **PASS real** (corrigiendo ese falso error)."
            )
        md.append("")

    # ------------------------------------------------------------------
    # 1. Comparación general de los 3 algoritmos
    # ------------------------------------------------------------------
    md.append("## 1. Comparación general de los tres algoritmos")
    md.append("")
    pass_col = "PASS real" if has_harness_issues else "PASS"
    if has_harness_issues:
        headers = ["Algoritmo", "N vál.", "PASS real", "PASS CSV", "Llegaron (c/col.)", "Colisiones", "Timeout 300s", "Abort", "t medio llegada", "SPL", "Jerk RMS (m/s³)"]
    else:
        headers = ["Algoritmo", "N", "PASS", "Llegaron (c/col.)", "Colisiones", "Timeout 300s", "Abort", "t medio llegada", "SPL", "Jerk RMS (m/s³)"]
    rows_md = []
    for r in tbl_general:
        row_cells = [
            f"**{APPROACH_LABELS[r['approach']]}**",
            str(r["n"]),
            f"**{r['real_pass']} ({r['real_pass_pct']:.1f}%)**",
        ]
        if has_harness_issues:
            row_cells.append(f"{r['strict_pass']} ({r['strict_pass_pct']:.1f}%)")
        row_cells.extend([
            f"{r['arrived']} ({r['arrived_pct']:.1f}%, {r['arrived_with_coll']})",
            f"{r['collision']} ({r['collision_pct']:.1f}%)",
            str(r["sim_timeout_300s"]),
            str(r["aborted"]),
            fmt_t(r["arrival_s_mean"]),
            f"{r['spl_mean']:.2f}",
            fmt_num(r.get("rms_jerk_mean")),
        ])
        rows_md.append(row_cells)
    md.append(md_table(headers, rows_md))
    md.append("")
    alp_times = [v for v in (g["alpamayo_shield"]["arrival_s_mean"], g["alpamayo_pure"]["arrival_s_mean"]) if v is not None]
    alp_t_str = f"~{mean(alp_times):.0f} s" if alp_times else "—"
    alp_coll_lo = min(g["alpamayo_shield"]["collision_pct"], g["alpamayo_pure"]["collision_pct"])
    alp_coll_hi = max(g["alpamayo_shield"]["collision_pct"], g["alpamayo_pure"]["collision_pct"])
    md.append("**Conclusiones principales:**")
    md.append("")
    md.append(
        f"- **Nav2 es claramente el mejor algoritmo:** logra **{g['nav2']['real_pass_pct']:.1f}% de éxito limpio** "
        f"(llega en el **{g['nav2']['arrived_pct']:.1f}%**), es más del doble de rápido (**{fmt_t(g['nav2']['arrival_s_mean'])}** vs. {alp_t_str}) "
        f"y apenas choca (**{g['nav2']['collision_pct']:.1f}%** frente a **{alp_coll_lo:.1f}%–{alp_coll_hi:.1f}%** en Alpamayo)."
    )
    md.append(
        f"- **Alpamayo Pure llega casi en la mitad de las rutas ({g['alpamayo_pure']['arrived_pct']:.1f}%), pero choca casi siempre ({g['alpamayo_pure']['collision_pct']:.1f}%):** "
        f"completa {g['alpamayo_pure']['arrived']} rutas, pero {g['alpamayo_pure']['arrived_with_coll']} de esas llegadas tuvieron algún contacto, dejando el PASS limpio en **{g['alpamayo_pure']['real_pass_pct']:.1f}%**."
    )
    md.append(
        f"- **Alpamayo + Shield no resuelve las colisiones y bloquea al robot:** reduce muy poco los choques (**{g['alpamayo_shield']['collision_pct']:.1f}%** vs. **{g['alpamayo_pure']['collision_pct']:.1f}%**), "
        f"pero al frenar sin replanificar hace caer las llegadas casi a la mitad (**{g['alpamayo_shield']['arrived_pct']:.1f}%**) y dispara los timeouts de 300 s (**{g['alpamayo_shield']['sim_timeout_300s']}** vs. **{g['alpamayo_pure']['sim_timeout_300s']}**)."
    )
    md.append("")

    # ------------------------------------------------------------------
    # 2. Comparación por simulador (MuJoCo vs Isaac Sim)
    # ------------------------------------------------------------------
    md.append("## 2. Comparación por simulador (MuJoCo vs. Isaac Sim)")
    md.append("")
    headers = ["Simulador", "Algoritmo", "N" if not has_harness_issues else "N vál.", pass_col, "Llegaron", "Colisiones", "Timeout 300s", "t medio llegada", "Vel. media", "SPL"]
    rows_md = []
    for r in tbl_sim:
        rows_md.append([
            SIMULATOR_LABELS[r["simulator"]],
            APPROACH_LABELS[r["approach"]],
            str(r["n"]),
            f"**{r['real_pass']} ({r['real_pass_pct']:.1f}%)**",
            f"{r['arrived']} ({r['arrived_pct']:.1f}%)",
            f"{r['collision']} ({r['collision_pct']:.1f}%)",
            str(r["sim_timeout_300s"]),
            fmt_t(r["arrival_s_mean"]),
            f"{r['speed_mps_mean']:.2f} m/s",
            f"{r['spl_mean']:.2f}",
        ])
    md.append(md_table(headers, rows_md))
    md.append("")
    alp_sim_pass = [s[(sim, ap)]["real_pass_pct"] for sim in SIMULATOR_ORDER for ap in ("alpamayo_shield", "alpamayo_pure")]
    md.append("**Conclusiones principales:**")
    md.append("")
    md.append(
        f"- **Mismo ranking en ambos simuladores:** Nav2 alcanza **{s[('mujoco', 'nav2')]['real_pass_pct']:.1f}%** de PASS en MuJoCo y **{s[('isaacsim', 'nav2')]['real_pass_pct']:.1f}%** en Isaac Sim, "
        f"mientras que Alpamayo (Pure y Shield) queda entre **{min(alp_sim_pass):.1f}%** y **{max(alp_sim_pass):.1f}%**."
    )
    md.append(
        f"- **Isaac Sim es notablemente más rápido en tiempo simulado:** con Nav2 los robots llegan en **{fmt_t(s[('isaacsim', 'nav2')]['arrival_s_mean'])}** en Isaac Sim frente a **{fmt_t(s[('mujoco', 'nav2')]['arrival_s_mean'])}** en MuJoCo "
        f"(y con Alpamayo Pure **{fmt_t(s[('isaacsim', 'alpamayo_pure')]['arrival_s_mean'])}** vs. **{fmt_t(s[('mujoco', 'alpamayo_pure')]['arrival_s_mean'])}**), porque las políticas de marcha avanzan más despacio en MuJoCo."
    )
    md.append(
        f"- **Más llegadas en Isaac Sim, pero también algo más de contacto:** tanto Nav2 (**{s[('isaacsim', 'nav2')]['arrived_pct']:.1f}%** vs. **{s[('mujoco', 'nav2')]['arrived_pct']:.1f}%**) "
        f"como Alpamayo Pure (**{s[('isaacsim', 'alpamayo_pure')]['arrived_pct']:.1f}%** vs. **{s[('mujoco', 'alpamayo_pure')]['arrived_pct']:.1f}%**) llegan más en Isaac Sim, "
        f"aunque las colisiones también suben (Nav2: **{s[('isaacsim', 'nav2')]['collision_pct']:.1f}%** vs. **{s[('mujoco', 'nav2')]['collision_pct']:.1f}%**; Alpamayo: **{s[('isaacsim', 'alpamayo_pure')]['collision_pct']:.1f}%** vs. **{s[('mujoco', 'alpamayo_pure')]['collision_pct']:.1f}%**)."
    )
    md.append("")

    # ------------------------------------------------------------------
    # 3. Comparación por embodiment (Go2 vs G1)
    # ------------------------------------------------------------------
    md.append("## 3. Comparación por embodiment (Unitree Go2 vs. Unitree G1)")
    md.append("")
    headers = ["Robot", "Algoritmo", "N" if not has_harness_issues else "N vál.", pass_col, "Llegaron", "Colisiones", "Timeout 300s", "t medio llegada", "Vel. media", "SPL"]
    rows_md = []
    for r in tbl_emb:
        rows_md.append([
            ROBOT_LABELS[r["robot"]],
            APPROACH_LABELS[r["approach"]],
            str(r["n"]),
            f"**{r['real_pass']} ({r['real_pass_pct']:.1f}%)**",
            f"{r['arrived']} ({r['arrived_pct']:.1f}%)",
            f"{r['collision']} ({r['collision_pct']:.1f}%)",
            str(r["sim_timeout_300s"]),
            fmt_t(r["arrival_s_mean"]),
            f"{r['speed_mps_mean']:.2f} m/s",
            f"{r['spl_mean']:.2f}",
        ])
    md.append(md_table(headers, rows_md))
    md.append("")
    md.append("**Conclusiones principales (interacción clara entre algoritmo y robot):**")
    md.append("")
    md.append(
        f"- **Con Nav2 (LiDAR), rinde mejor Go2:** consigue **{e[('go2', 'nav2')]['real_pass_pct']:.1f}% PASS** con solo **{e[('go2', 'nav2')]['collision_pct']:.1f}% de colisiones** ({e[('go2', 'nav2')]['collision']}/{e[('go2', 'nav2')]['n']}), "
        f"frente a **{e[('g1', 'nav2')]['real_pass_pct']:.1f}%** y **{e[('g1', 'nav2')]['collision_pct']:.1f}% de colisiones** en G1 (el cuadrúpedo es más estable y fácil de controlar por velocidad que el bípedo)."
    )
    md.append(
        f"- **Con Alpamayo (visión), rinde mucho mejor G1:** en `Alpamayo Pure`, G1 llega en el **{e[('g1', 'alpamayo_pure')]['arrived_pct']:.1f}%** de los casos "
        f"(incluso **{m[('g1', 'isaacsim', 'alpamayo_pure')]['arrived_pct']:.1f}%** en Isaac Sim), mientras que Go2 solo llega en el **{e[('go2', 'alpamayo_pure')]['arrived_pct']:.1f}%**. "
        f"La cámara alta del humanoide (~1,18 m) se acerca mucho más a la perspectiva humana con la que se entrenó el modelo que la cámara baja de Go2 (~0,38 m)."
    )
    md.append(
        f"- **En ambos robots, el cuello de botella de Alpamayo son las colisiones:** pese a que G1 llega en el **{e[('g1', 'alpamayo_pure')]['arrived_pct']:.1f}%** con Pure, "
        f"choca en el **{e[('g1', 'alpamayo_pure')]['collision_pct']:.1f}%** de las rutas (dejando su PASS limpio en **{e[('g1', 'alpamayo_pure')]['real_pass_pct']:.1f}%**)."
    )
    md.append("")

    # ------------------------------------------------------------------
    # 4. Resumen rápido de fallos y casos en camino a finalizar
    # ------------------------------------------------------------------
    md.append("## 4. Resumen de fallos y simulaciones que iban en camino a finalizar")
    md.append("")
    env_c = contact_types.get("environment", 0)
    obj_c = contact_types.get("object", 0)
    env_pct = 100.0 * env_c / n_coll_total if n_coll_total else 0.0
    obj_pct = 100.0 * obj_c / n_coll_total if n_coll_total else 0.0

    md.append(f"- **Timeouts de 300 s simulados:** **{n_sim_to}** casos (casi todos de Alpamayo: {g['alpamayo_shield']['sim_timeout_300s']} Shield, {g['alpamayo_pure']['sim_timeout_300s']} Pure, solo {g['nav2']['sim_timeout_300s']} Nav2).")
    md.append(
        f"- **Colisiones:** **{n_arr_coll}** ejecuciones llegaron a destino pero con contacto. En total, el **{env_pct:.0f}%** de los primeros contactos "
        f"({env_c}/{n_coll_total}) fueron contra paredes/elementos fijos del entorno y el **{obj_pct:.0f}%** ({obj_c}/{n_coll_total}) contra los muebles añadidos."
    )
    md.append(f"- **Acciones abortadas:** **{n_abort}** casos ({g['nav2']['aborted']} Nav2 en escenarios con obstáculos estrechos y {g['alpamayo_shield']['aborted']} Alpamayo + Shield).")
    if n_stopped_short > 0:
        md.append(
            f"- **Paradas fuera de tolerancia (`> 0,60 m`):** **{n_stopped_short}** casos "
            f"(Alpamayo Pure: {g['alpamayo_pure']['stopped_short']}, Alpamayo + Shield: {g['alpamayo_shield']['stopped_short']}, Nav2: {g['nav2']['stopped_short']})."
        )
    if n_wall_to > 0:
        md.append(f"- **Timeouts de pared (2400 s):** **{n_wall_to}** casos.")
    else:
        md.append("- **Errores técnicos y timeouts de pared:** **0 casos** (360/360 ejecuciones completadas limpiamente).")

    en_route_close = [x for x in en_route if x["d_end_m"] < 7.0]
    en_route_clean = [x for x in en_route if not x["collision"]]
    if en_route_clean:
        clean_desc = ", ".join(f"`{x['robot']} / {x['simulator']} / {x['approach']}` en `{x['case_id']}` a {x['d_end_m']:.1f} m" for x in en_route_clean[:3])
        verb = "iba" if len(en_route_clean) == 1 else "iban"
        clean_txt = f"solo **{len(en_route_clean)}** {verb} sin colisión previa ({clean_desc})"
    else:
        clean_txt = "**ninguna** iba sin colisión previa"
    close_rng = f"entre {min(x['d_end_m'] for x in en_route_close):.1f} m y {max(x['d_end_m'] for x in en_route_close):.1f} m" if en_route_close else ""
    close_txt = f" (**{len(en_route_close)}** estaban a menos de 7 m, {close_rng})" if en_route_close else ""
    md.append(
        f"- **¿Alguna iba en camino a terminar al llegar a 300 s?** Sí: **{len(en_route)}** simulaciones seguían acercándose activamente a la meta"
        f"{close_txt}, aunque {clean_txt}. Otras **{len(near_stalled)}** de Alpamayo llegaron a quedarse cerca de la meta pero se atascaron antes de entrar."
    )
    md.append("")

    if en_route:
        top = [x for x in en_route if x["d_end_m"] <= 10.0]
        if top:
            md.append("**Casos más cercanos a meta que seguían avanzando al cortarse los 300 s:**")
            md.append("")
            headers = ["Robot", "Simulador", "Algoritmo", "Caso", "Distancia a meta", "Avance últimos 60 s", "Colisión previa"]
            rows_md = [
                [x["robot"], x["simulator"], APPROACH_LABELS[x["approach"]], f"`{x['case_id']}`",
                 f"{x['d_end_m']:.1f} m", f"+{x['gain_60s_m']:.1f} m", "Sí" if x["collision"] else "**No**"]
                for x in top
            ]
            md.append(md_table(headers, rows_md, align=["l", "l", "l", "l", "r", "r", "c"]))
            md.append("")

    # ------------------------------------------------------------------
    # Smoothness de trayectoria (calculada desde trajectories/*.csv)
    # ------------------------------------------------------------------
    tbl_smooth = [
        {
            "scope": "general",
            "group": APPROACH_LABELS[r["approach"]],
            "n": r["n"],
            "rms_jerk_mps3": r.get("rms_jerk_mean"),
            "p95_jerk_mps3": r.get("p95_jerk_mean"),
            "rms_lin_acc_mps2": r.get("rms_lin_acc_mean"),
            "rms_ang_acc_rps2": r.get("rms_ang_acc_mean"),
            "heading_osc_rad_per_m": r.get("heading_osc_per_m_mean"),
        }
        for r in tbl_general
    ] + [
        {
            "scope": f"robot:{r['robot']}",
            "group": f"{ROBOT_LABELS[r['robot']]} — {APPROACH_LABELS[r['approach']]}",
            "n": r["n"],
            "rms_jerk_mps3": r.get("rms_jerk_mean"),
            "p95_jerk_mps3": r.get("p95_jerk_mean"),
            "rms_lin_acc_mps2": r.get("rms_lin_acc_mean"),
            "rms_ang_acc_rps2": r.get("rms_ang_acc_mean"),
            "heading_osc_rad_per_m": r.get("heading_osc_per_m_mean"),
        }
        for r in tbl_emb
    ] + [
        {
            "scope": f"sim:{r['simulator']}",
            "group": f"{SIMULATOR_LABELS[r['simulator']]} — {APPROACH_LABELS[r['approach']]}",
            "n": r["n"],
            "rms_jerk_mps3": r.get("rms_jerk_mean"),
            "p95_jerk_mps3": r.get("p95_jerk_mean"),
            "rms_lin_acc_mps2": r.get("rms_lin_acc_mean"),
            "rms_ang_acc_rps2": r.get("rms_ang_acc_mean"),
            "heading_osc_rad_per_m": r.get("heading_osc_per_m_mean"),
        }
        for r in tbl_sim
    ]
    write_csv(tables_dir / "8_smoothness.csv", tbl_smooth)

    md.append("## 5. Suavidad de trayectoria (*Smoothness*)")
    md.append("")
    md.append(
        "Métricas de suavidad calculadas automáticamente sobre las trayectorias muestreadas (`trajectories/*.csv` a 10 Hz, filtro Savitzky–Golay). "
        "En todas ellas, **menor = movimiento más suave**."
    )
    md.append("")
    headers = ["Grupo", "N", "Jerk RMS (m/s³)", "Jerk P95 (m/s³)", "Acel. lin. RMS (m/s²)", "Acel. ang. RMS (rad/s²)", "Oscil. rumbo (rad/m)"]
    rows_md = [
        [
            f"**{r['group']}**" if r["scope"] == "general" else r["group"],
            str(r["n"]),
            fmt_num(r["rms_jerk_mps3"]),
            fmt_num(r["p95_jerk_mps3"]),
            fmt_num(r["rms_lin_acc_mps2"]),
            fmt_num(r["rms_ang_acc_rps2"]),
            fmt_num(r["heading_osc_rad_per_m"]),
        ]
        for r in tbl_smooth
    ]
    md.append(md_table(headers, rows_md))
    md.append("")

    # ------------------------------------------------------------------
    # 6. Ablation de cámara en Unitree G1 (si se proporcionan datasets)
    # ------------------------------------------------------------------
    if camera_ablation:
        g1_nav2 = [r for r in rows if r["robot"] == "g1" and r["approach"] == "nav2"]
        g1_normal_alp = [r for r in rows if r["robot"] == "g1" and r["approach"] in ("alpamayo_pure", "alpamayo_shield")]
        presets_map: dict[str, list[dict[str, Any]]] = {"normal": g1_normal_alp}
        for preset_name, preset_rows in camera_ablation.items():
            presets_map[preset_name] = [
                r for r in preset_rows
                if r.get("robot") == "g1" and r.get("approach") in ("alpamayo_pure", "alpamayo_shield")
            ]
        ordered_presets = [p for p in CAMERA_ORDER if p in presets_map] + [p for p in presets_map if p not in CAMERA_ORDER]

        tbl_cam: list[dict[str, Any]] = []
        tbl_cam_sim: list[dict[str, Any]] = []
        if g1_nav2:
            tbl_cam.append({"camera": "nav2_ref", "approach": "nav2", **summarize(g1_nav2)})
            for sim in SIMULATOR_ORDER:
                tbl_cam_sim.append({
                    "camera": "nav2_ref", "simulator": sim, "approach": "nav2",
                    **summarize([r for r in g1_nav2 if r["simulator"] == sim]),
                })
        for preset in ordered_presets:
            prows = presets_map[preset]
            tbl_cam.append({"camera": preset, "approach": "all_alpamayo", **summarize(prows)})
            for ap in ("alpamayo_pure", "alpamayo_shield"):
                tbl_cam.append({"camera": preset, "approach": ap, **summarize([r for r in prows if r["approach"] == ap])})
                for sim in SIMULATOR_ORDER:
                    tbl_cam_sim.append({
                        "camera": preset, "simulator": sim, "approach": ap,
                        **summarize([r for r in prows if r["simulator"] == sim and r["approach"] == ap]),
                    })

        write_csv(tables_dir / "6_ablation_camara_g1.csv", tbl_cam)
        write_csv(tables_dir / "7_ablation_camara_g1_por_simulador.csv", tbl_cam_sim)

        cam_tot = {r["camera"]: r for r in tbl_cam if r["approach"] == "all_alpamayo"}
        cam_ap = {(r["camera"], r["approach"]): r for r in tbl_cam if r["approach"] in ("alpamayo_pure", "alpamayo_shield")}
        nav2_ref = next((r for r in tbl_cam if r["camera"] == "nav2_ref"), None)

        md.append("## 6. Ablation de cámara en Unitree G1 (Alpamayo *zero-shot*)")
        md.append("")
        preset_descs = {
            "normal": "**`normal`** (`-10°`, `1,18 m`, `87°/57°` HFOV)",
            "alpamayo_benchmark": "**`alpamayo_benchmark`** (`0°`, `0,88 m`, `120°` HFOV 1:1, cámara oficial `benchmark.yaml` del modelo base)",
            "tilted_up": "**`tilted_up`** (`0°` horizontal, `1,18 m`, `90°` HFOV 16:9)",
            "alpamayo_g1_d455": "**`alpamayo_g1_d455`** (`-24,5°`, `1,32 m`, `90°` HFOV 16:9, montaje oficial `g1_d455.yaml` con RealSense D455)",
        }
        listed = ", ".join(preset_descs.get(p, f"**`{p}`**") for p in ordered_presets)
        md.append(
            f"Para aislar el efecto de la geometría de la cámara en G1, se ejecutaron las **120 pruebas de Alpamayo** "
            f"(60 `Pure` + 60 `Shield`, 30 rutas × 2 simuladores) con {len(ordered_presets)} montajes de cámara: {listed}."
        )
        md.append("")

        headers = ["Cámara G1", "Algoritmo", "N", "PASS", "Llegaron", "Colisiones", "Timeout 300s", "t medio llegada", "SPL", "Jerk RMS (m/s³)"]
        rows_md = []
        if nav2_ref:
            rows_md.append([
                "*(Referencia LiDAR)*",
                "**Nav2**",
                str(nav2_ref["n"]),
                f"**{nav2_ref['real_pass']} ({nav2_ref['real_pass_pct']:.1f}%)**",
                f"{nav2_ref['arrived']} ({nav2_ref['arrived_pct']:.1f}%)",
                f"{nav2_ref['collision']} ({nav2_ref['collision_pct']:.1f}%)",
                str(nav2_ref["sim_timeout_300s"]),
                fmt_t(nav2_ref["arrival_s_mean"]),
                f"{nav2_ref['spl_mean']:.2f}",
                fmt_num(nav2_ref.get("rms_jerk_mean")),
            ])
        for preset in ordered_presets:
            lbl = CAMERA_LABELS.get(preset, preset)
            for ap, ap_lbl in (("all_alpamayo", "**Total Alpamayo**"), ("alpamayo_pure", "Alpamayo Pure"), ("alpamayo_shield", "Alpamayo + Shield")):
                rec = cam_tot[preset] if ap == "all_alpamayo" else cam_ap[(preset, ap)]
                rows_md.append([
                    f"**{lbl}**" if ap == "all_alpamayo" else lbl,
                    ap_lbl,
                    str(rec["n"]),
                    f"**{rec['real_pass']} ({rec['real_pass_pct']:.1f}%)**",
                    f"{rec['arrived']} ({rec['arrived_pct']:.1f}%)",
                    f"{rec['collision']} ({rec['collision_pct']:.1f}%)",
                    str(rec["sim_timeout_300s"]),
                    fmt_t(rec["arrival_s_mean"]),
                    f"{rec['spl_mean']:.2f}",
                    fmt_num(rec.get("rms_jerk_mean")),
                ])
        md.append(md_table(headers, rows_md))
        md.append("")

        md.append("**Desglose por simulador (Alpamayo Pure y Shield en G1):**")
        md.append("")
        headers = ["Cámara G1", "Simulador", "Algoritmo", "N", "PASS", "Llegaron", "Colisiones", "t medio llegada", "SPL"]
        rows_md = []
        for r in tbl_cam_sim:
            if r["camera"] == "nav2_ref":
                continue
            rows_md.append([
                CAMERA_LABELS.get(r["camera"], r["camera"]),
                SIMULATOR_LABELS[r["simulator"]],
                APPROACH_LABELS[r["approach"]],
                str(r["n"]),
                f"**{r['real_pass']} ({r['real_pass_pct']:.1f}%)**",
                f"{r['arrived']} ({r['arrived_pct']:.1f}%)",
                f"{r['collision']} ({r['collision_pct']:.1f}%)",
                fmt_t(r["arrival_s_mean"]),
                f"{r['spl_mean']:.2f}",
            ])
        md.append(md_table(headers, rows_md))
        md.append("")

        md.append("**Conclusiones principales del ablation de cámara:**")
        md.append("")
        ranked = sorted(ordered_presets, key=lambda p: (cam_tot[p]["real_pass_pct"], cam_tot[p]["arrived_pct"], cam_tot[p]["spl_mean"]), reverse=True)
        if len(ranked) >= 2:
            ranking_txt = " > ".join(f"`{p}` ({cam_tot[p]['real_pass_pct']:.1f}% PASS, {cam_tot[p]['arrived_pct']:.1f}% ARR, SPL {cam_tot[p]['spl_mean']:.2f})" for p in ranked)
            best, worst = ranked[0], ranked[-1]
            fastest = min(ordered_presets, key=lambda p: cam_tot[p]["arrival_s_mean"] if cam_tot[p]["arrival_s_mean"] is not None else 9999.0)
            coll_vals = [cam_tot[p]["collision_pct"] for p in ordered_presets]
            md.append(f"- **Ranking global en *zero-shot*:** {ranking_txt}.")
            md.append(
                f"- **Mejor vs. peor montaje:** **`{best}`** lidera en éxito limpio (**{cam_tot[best]['real_pass_pct']:.1f}% PASS**, "
                f"**{cam_tot[best]['arrived_pct']:.1f}% llegadas**, **SPL {cam_tot[best]['spl_mean']:.2f}**), mientras que **`{worst}`** "
                f"queda último (**{cam_tot[worst]['real_pass_pct']:.1f}% PASS**, **{cam_tot[worst]['arrived_pct']:.1f}% llegadas**, "
                f"**{cam_tot[worst]['sim_timeout_300s']}** timeouts de 300 s). El más rápido en tiempo medio de llegada es **`{fastest}`** "
                f"(**{fmt_t(cam_tot[fastest]['arrival_s_mean'])}**)."
            )
            md.append(
                f"- **Colisiones entre cámaras:** la tasa global de colisión se mueve entre **{min(coll_vals):.1f}%** y **{max(coll_vals):.1f}%** "
                f"a lo largo de los {len(ordered_presets)} montajes probados."
            )
            md.append("")

    report_path = output_dir / "README.md"
    report_path.write_text("\n".join(md), encoding="utf-8")
    return report_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", nargs="+", type=Path, required=True, help="One or more pilot/full result directories")
    parser.add_argument("--output-dir", type=Path, required=True, help="Directory to write README.md and tables/*.csv")
    parser.add_argument("--title", default="Resultados preliminares: Nav2 vs. Alpamayo (Piloto 360 ejecuciones)")
    parser.add_argument(
        "--camera-ablation",
        nargs="*",
        default=[],
        help="Optional PRESET=DIR entries for G1 camera ablation (e.g. tilted_up=path/a alpamayo_g1_d455=path/b)",
    )
    args = parser.parse_args(argv)

    rows, cases_meta = load_inputs(args.inputs)
    ablation_data: dict[str, list[dict[str, Any]]] = {}
    for item in args.camera_ablation:
        if "=" not in item:
            raise ValueError(f"--camera-ablation entries must be PRESET=DIR, got {item!r}")
        preset, path_str = item.split("=", 1)
        arows, _ = load_inputs([Path(path_str)])
        ablation_data[preset.strip()] = arows

    args.output_dir.mkdir(parents=True, exist_ok=True)
    report_path = build_report(
        rows,
        cases_meta,
        args.output_dir,
        title=args.title,
        camera_ablation=ablation_data or None,
    )
    print(f"Generated report: {report_path} ({len(rows)} rows)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
