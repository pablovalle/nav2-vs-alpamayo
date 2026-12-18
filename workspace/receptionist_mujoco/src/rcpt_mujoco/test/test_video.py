import json
import math
from types import SimpleNamespace

import mujoco
import numpy as np

from rcpt_mujoco.scene import SCANNABLE_GROUP
from rcpt_mujoco.video import TraceRecorder, _RearCamera, read_trace_fps


def test_trace_records_30_distinct_frames_per_simulation_second(tmp_path):
    scene = tmp_path / 'floor.xml'
    scene.write_text('<mujoco/>')
    trace = tmp_path / 'trace'
    assert read_trace_fps(trace) == 20
    data = SimpleNamespace(qpos=np.zeros(1), mocap_pos=np.empty((0, 3)), mocap_quat=np.empty((0, 4)))
    world = SimpleNamespace(dt=.01, steps=0, data=data)
    recorder = TraceRecorder(trace, scene, world, fps=30)
    try:
        for step in range(1, 301):
            world.steps = step
            data.qpos[0] = step
            recorder.capture(world)
    finally:
        recorder.close()

    frames = (trace / 'state.jsonl').read_text().splitlines()
    ticks = [json.loads(frame)[0][0] for frame in frames]
    assert read_trace_fps(trace) == 30
    assert ticks == [round(frame * 100 / 30) for frame in range(91)]


def test_rear_camera_holds_its_view_when_the_robot_turns_in_place():
    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <worldbody>
            <body pos="0 0 0.8">
              <freejoint/>
              <geom type="box" size="0.15 0.15 0.5" mass="1"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    operator = _RearCamera(model, camera, SCANNABLE_GROUP)
    mujoco.mj_forward(model, data)
    operator.update(model, data)
    initial = (camera.azimuth, camera.elevation, camera.distance, *camera.lookat)

    for yaw in np.linspace(0, math.pi, 40):
        data.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        mujoco.mj_forward(model, data)
        operator.update(model, data)
        np.testing.assert_allclose((camera.azimuth, camera.elevation, camera.distance, *camera.lookat), initial)
