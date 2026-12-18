"""Contract tests for the consolidated Low/High Simulation Fidelity interface and assets."""
import hashlib
import json
from pathlib import Path
import sys
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]


def test_centralized_fidelity_yaml_and_estimator_configurations():
    import numpy as np
    from rcpt_bringup.point_lio_localization import configuration as pl_configuration
    from rcpt_bringup.rko_localization import configuration as rko_configuration
    from rcpt_common.fidelity import Fidelity, default_config_path

    path = default_config_path()
    assert path.name == 'fidelity.yaml'
    for robot, expected_backend in (('g1', 'rko_slam'), ('go2', 'point_lio_amcl')):
        low = Fidelity(path, 'low', robot=robot)
        high = Fidelity(path, 'high', robot=robot)
        assert low.backend is None and low.mode == 'ground_truth'
        assert high.backend == expected_backend and high.mode == 'sensor_based'

    # G1 High uses RKO-LIO 0.4.2; Go2 RKO-LIO is retired from active Fidelity
    rko, rko_adapter, rko_meta = rko_configuration('g1', config_path=path)
    assert rko['deskew'] is False
    assert rko['voxel_size'] == 0.5
    assert rko['min_range'] == 0.5
    assert rko_adapter['lio_odom']['ros__parameters']['odom_frame'] == 'odom'
    assert rko_meta['rko_version'] == 'ROS 0.4.2'
    with pytest.raises(ValueError):
        rko_configuration('go2', config_path=path)

    # Go2 High uses Point-LIO + AMCL
    pl_params, pl_adapter, pl_meta, body_topic = pl_configuration('go2', config_path=path)
    assert pl_params['publish_tf'] is False
    assert pl_params['odom_child_frame_id'] == 'base_link'
    assert pl_params['publish']['scan_publish_en'] is True
    assert pl_params['publish']['scan_bodyframe_pub_en'] is True
    assert pl_params['mapping']['imu_time_inte'] == pytest.approx(0.01)
    assert pl_params['preprocess']['lidar_type'] == 5
    assert body_topic == '/cloud_registered_body'
    rot = np.array(pl_params['mapping']['extrinsic_R'], dtype=float).reshape(3, 3)
    np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-9)
    assert float(np.linalg.det(rot)) == pytest.approx(1.0, abs=1e-9)
    assert pl_adapter['lio_odom']['ros__parameters']['lio_topic'] == '/aft_mapped_to_init'
    assert pl_adapter['lio_odom']['ros__parameters']['base_link_frame'] == 'base_link'
    assert 'no synthetic timestamps' in pl_meta['scan_model']
    with pytest.raises(ValueError):
        pl_configuration('g1', config_path=path)


def test_woodbury_update_matches_direct_kalman_inversion():
    """Verify the 12x12 Woodbury identity used in Point-LIO esekfom.hpp matches direct m x m inversion."""
    import numpy as np

    rng = np.random.default_rng(2026)
    n, k_obs, m = 30, 12, 600
    a = rng.standard_normal((n, n))
    P = (a @ a.T) / n + 0.1 * np.eye(n)
    H_sub = rng.standard_normal((m, k_obs))
    H_full = np.zeros((m, n))
    H_full[:, :k_obs] = H_sub
    z = rng.standard_normal(m)
    m_noise = 0.01

    # Direct m x m Kalman update (upstream Point-LIO)
    S = H_full @ P @ H_full.T + m_noise * np.eye(m)
    dx_direct = P @ H_full.T @ np.linalg.solve(S, z)
    P_direct = P - P @ H_full.T @ np.linalg.solve(S, H_full @ P)

    # 12x12 Matrix Inversion Lemma (Woodbury) used in patched esekfom.hpp when m > n:
    #   (m_noise * I_m + H P12 H^T)^{-1} H = H (m_noise * I_12 + H^T H P12)^{-1}
    P_left = P[:, :k_obs]
    P_12 = P[:k_obs, :k_obs]
    HtH = H_sub.T @ H_sub
    M = m_noise * np.eye(k_obs) + HtH @ P_12
    rhs = H_sub.T @ z
    dx_woodbury = P_left @ np.linalg.solve(M, rhs)
    P_woodbury = P - P_left @ np.linalg.solve(M, HtH @ P[:k_obs, :])

    np.testing.assert_allclose(dx_woodbury, dx_direct, rtol=1e-9, atol=1e-11)
    np.testing.assert_allclose(P_woodbury, P_direct, rtol=1e-9, atol=1e-11)


def test_point_lio_reproducible_patch_and_build_script_hygiene():
    patch_file = REPO / 'eval/fidelity/point_lio/point_lio_ros2_a8e2d0d.patch'
    build_script = REPO / 'eval/fidelity/point_lio/build_point_lio.sh'
    assert patch_file.is_file() and build_script.is_file()
    patch_txt = patch_file.read_text(encoding='utf-8')
    script_txt = build_script.read_text(encoding='utf-8')
    assert 'a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7' in script_txt
    for forbidden in ('/home/paolaroggero', '/home/isibek07'):
        assert forbidden not in patch_txt
        assert forbidden not in script_txt
    assert 'esekfom.hpp' in patch_txt and 'laserMapping.cpp' in patch_txt and 'preprocess.cpp' in patch_txt


def test_metamorphic_and_common_runner_propagate_fidelity_for_both_robots(tmp_path):
    from rcpt_common.metamorphic.adapters import RosSimulator

    sys.path.insert(0, str(REPO / 'receptionist_mujoco/src/rcpt_mujoco'))
    sys.path.insert(0, str(REPO / 'receptionist_IsaacSim'))
    for sim, robot, g1_root in (
        ('mujoco', 'go2', None),
        ('mujoco', 'g1', str(tmp_path)),
        ('isaac', 'go2', None),
        ('isaac', 'g1', None),
    ):
        cfg_file = tmp_path / f'{sim}_{robot}.json'
        base = {'robot': robot, 'controller': 'nav2'}
        cfg_file.write_text(json.dumps(base))
        for level in ('low', 'high'):
            adapter = RosSimulator(sim, cfg_file, g1_root=g1_root, domain_id=70, fidelity=level, sensor_seed=1)
            assert adapter.config.fidelity == level
            assert adapter.config.sensor_seed == 1
            assert adapter.config.robot == robot


def test_g1_explicit_fidelity_never_falls_back_to_planar(tmp_path):
    sys.path.insert(0, str(REPO / 'receptionist_mujoco/src/rcpt_mujoco'))
    from rcpt_mujoco.embodiment import resolve_robot, verify_g1_assets

    assert resolve_robot('auto', '', fidelity='legacy') == 'planar'
    assert resolve_robot('g1', '/some/g1', fidelity='high') == 'g1'
    assert resolve_robot('go2', '', fidelity='low') == 'go2'
    with pytest.raises(ValueError, match='PlanarWorld'):
        resolve_robot('auto', '', fidelity='low')
    with pytest.raises(ValueError, match='PlanarWorld'):
        resolve_robot('planar', '', fidelity='high')
    with pytest.raises(ValueError, match='g1_root'):
        resolve_robot('g1', '', fidelity='high')

    # Missing model, config, or motion.pt must raise an explicit error
    with pytest.raises(ValueError, match='XML model'):
        verify_g1_assets(tmp_path)
    model = tmp_path / 'resources/robots/g1_description/g1_12dof.xml'
    model.parent.mkdir(parents=True)
    model.write_text('<mujoco/>')
    with pytest.raises(ValueError, match='policy config'):
        verify_g1_assets(tmp_path)
    cfg = tmp_path / 'deploy/deploy_mujoco/configs/g1.yaml'
    cfg.parent.mkdir(parents=True)
    cfg.write_text(yaml.safe_dump({'policy_path': '{LEGGED_GYM_ROOT_DIR}/pre_train/g1/motion.pt'}))
    with pytest.raises(ValueError, match='locomotion policy'):
        verify_g1_assets(tmp_path)
    weights = tmp_path / 'pre_train/g1/motion.pt'
    weights.parent.mkdir(parents=True)
    weights.write_bytes(b'stub')
    root, m_out, c_out, p_out = verify_g1_assets(tmp_path)
    assert root == tmp_path.resolve() and m_out == model and c_out == cfg and p_out == weights


def test_fixed_localization_maps_and_pose_graph_checksums_and_portability():
    # G1 University pose graph
    uni = REPO / 'src/rcpt_bringup/maps/university_localization'
    meta = json.loads((uni / 'g1.graph.json').read_text())
    assert meta['robot'] == 'g1'
    assert meta['site'] == 'g1_mainfloor_realistic'
    assert meta['truth_replayed'] is False
    assert meta['amcl_replayed'] is False
    assert '/home/' not in meta['source_run'] and '/data/' not in meta['source_run']
    for ext, digest in meta['resources_sha256'].items():
        assert hashlib.sha256((uni / ('g1' + ext)).read_bytes()).hexdigest() == digest

    # Go2 Hall MU AMCL height-band map
    hall = REPO / 'src/rcpt_bringup/maps/hall_mu_localization'
    go2_meta = json.loads((hall / 'go2.json').read_text())
    assert go2_meta['robot'] == 'go2'
    assert go2_meta['height_band_m'] == [0.05, 1.8]
    assert hashlib.sha256((hall / 'go2.pgm').read_bytes()).hexdigest() == go2_meta['image_sha256']
    nav_pgm = REPO / 'environments/hall_mu/navigation/map.pgm'
    assert hashlib.sha256(nav_pgm.read_bytes()).hexdigest() == go2_meta['navigation_map_sha256']
    assert not (hall / 'g1.yaml').exists()


def test_case_observer_metrics_keys_match_suite_runner_fields():
    import ast
    for runner_rel, suite_rel in (
        ('receptionist_mujoco/src/rcpt_mujoco/rcpt_mujoco/case_runner.py',
         'receptionist_mujoco/src/rcpt_mujoco/rcpt_mujoco/suite_runner.py'),
        ('receptionist_IsaacSim/rcpt_isaacsim/case_runner.py',
         'receptionist_IsaacSim/rcpt_isaacsim/suite_runner.py'),
    ):
        runner_src = (REPO / runner_rel).read_text(encoding='utf-8')
        suite_src = (REPO / suite_rel).read_text(encoding='utf-8')
        assert 'request_sim_s' not in runner_src
        assert 'observation_end_sim_s' not in runner_src
        suite_ast = ast.parse(suite_src)
        fields = None
        for node in suite_ast.body:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name) and target.id == 'FIELDS':
                        fields = set(ast.literal_eval(node.value))
        assert fields is not None
        runner_ast = ast.parse(runner_src)
        obs_cls = next(n for n in runner_ast.body if isinstance(n, ast.ClassDef) and n.name == 'CaseObserver')
        metrics_fn = next(n for n in obs_cls.body if isinstance(n, ast.FunctionDef) and n.name == 'metrics')
        keys = set()
        for node in ast.walk(metrics_fn):
            if isinstance(node, ast.Dict):
                for k in node.keys:
                    if isinstance(k, ast.Constant) and isinstance(k.value, str):
                        keys.add(k.value)
            elif isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Constant) and isinstance(node.slice.value, str):
                keys.add(node.slice.value)
            elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == 'update':
                for kw in node.keywords:
                    if kw.arg:
                        keys.add(kw.arg)
        extra = keys - fields
        assert not extra, f'{runner_rel} emits keys absent from {suite_rel} FIELDS: {extra}'

