"""Export an Isaac Sim replay of the recorded Hall MU mapping pass 02."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = REPO / 'data/go2/mapping02'
FPS = 60


def main():
    sys.path.insert(0, str(REPO / 'acquisition/go2'))
    from verify import bag_files, messages, stamp

    with (SOURCE / 'geometry/trajectory.csv').open(newline='') as source:
        rows = list(csv.DictReader(source))
    headers = np.array([int(row['header_ns']) for row in rows], dtype=np.int64)
    if len(headers) < 2 or np.any(np.diff(headers) <= 0):
        raise ValueError('Invalid odometry timestamps')
    columns = ('x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw')
    poses = np.array([[float(row[key]) for key in columns] for row in rows])
    survey = json.loads((SOURCE.parent / 'survey.json').read_text())
    frame = np.array(survey['transform_hall_from_odom02'])
    positions = poses[:, :3] @ frame[:3, :3].T + frame[:3, 3]
    orientations = Rotation.from_matrix(frame[:3, :3]) * Rotation.from_quat(poses[:, 3:])

    files, _ = bag_files(SOURCE)
    receipt_delays, joint_samples, joint_stamps = [], [], []
    for _, topic, receipt, typ, data, store in messages(files, topics=['/lowstate', '/utlidar/robot_odom']):
        msg = store.deserialize_cdr(data, typ)
        if topic == '/lowstate':
            joint_stamps.append(receipt)
            # Unitree Go2 motor order is FR, FL, RR, RL; hip, thigh, calf.
            joint_samples.append([motor.q for motor in msg.motor_state[:12]])
        else:
            receipt_delays.append(receipt - stamp(msg))

    odom_seconds = (headers - headers[0]) * 1e-9
    delay = round(np.median(receipt_delays))
    joint_seconds = (np.array(joint_stamps, dtype=np.int64) - (headers[0] + delay)) * 1e-9
    joints = np.asarray(joint_samples)
    if (len(receipt_delays) != len(headers) or np.any(np.diff(joint_seconds) <= 0)
            or not np.isfinite(joints).all()
            or joint_seconds[0] > .02 or odom_seconds[-1] - joint_seconds[-1] > .02):
        raise ValueError('Joint samples do not cover the recorded route')

    sample_times = np.r_[np.arange(0., odom_seconds[-1], 1. / FPS), odom_seconds[-1]]
    sample_positions = np.column_stack([np.interp(sample_times, odom_seconds, axis) for axis in positions.T])
    sample_joints = np.column_stack([np.interp(sample_times, joint_seconds, axis) for axis in joints.T])
    np.savez_compressed(HERE / 'mapping_02.npz', time_s=sample_times,
                        xyz_m=sample_positions.astype(np.float32),
                        xyzw=Slerp(odom_seconds, orientations)(sample_times).as_quat().astype(np.float32),
                        joint_rad=sample_joints.astype(np.float32))
    print(f'{len(rows)} odometry poses, {len(joints)} joint samples, {sample_times[-1]:.3f} s, '
          f'odometry time offset {delay / 1e6:.2f} ms')


if __name__ == '__main__':
    main()
