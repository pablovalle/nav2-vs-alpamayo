"""ROS publication of shared simulation LiDAR and IMU measurements, without navigation TF."""
import json
import numpy as np

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import String

from rcpt_common.sensor_errors import ImuErrors
from rcpt_common.simulation_sensors import Lidar, Mid360Lidar, gravity_level_projection, quaternion_matrix


class Sensors:
    def __init__(self, node, raycast, profile):
        if profile is None:
            raise ValueError('Sensors requires an explicit Low or High Fidelity profile')
        self.raycast = raycast
        self.paused = False
        self.scan_period = float(profile.sampling['scan_period_s'])
        self.imu_period = float(profile.sampling['imu_period_s'])
        self.next_cloud = self.scan_period
        self.next_imu = self.imu_period

        from std_srvs.srv import SetBool

        def pause(request, response):
            self.paused = request.data
            response.success = True
            response.message = 'Controlled simulated LiDAR interruption'
            return response

        self.pause_service = node.create_service(SetBool, '/simulation/drop_lidar', pause)

        self.imu_config = dict(profile.imu)
        self.backend = profile.backend
        self.external_lio = profile.mode == 'sensor_based'
        self.ideal_projection = profile.mode == 'ground_truth'
        self.owns_navigation_scans = self.external_lio
        self.owns_base_attitude = self.external_lio or self.ideal_projection

        self.attitude_tf = None
        if self.ideal_projection:
            from tf2_ros import TransformBroadcaster
            self.attitude_tf = TransformBroadcaster(node)

        imu_scale = 0.0 if profile.level == 'low' else 1.0
        self.imu_errors = ImuErrors(self.imu_config['errors'], profile.seed, imu_scale)

        model_cls = Mid360Lidar if profile.robot == 'g1' else Lidar
        self.model = model_cls(
            seed=profile.seed,
            range_std_m=profile.lidar['noise_std_m'],
            **{k: v for k, v in profile.lidar.items() if k != 'noise_std_m'},
        )

        self.cloud = node.create_publisher(PointCloud2, '/sensors/lidar/points', qos_profile_sensor_data)
        self.imu = node.create_publisher(Imu, '/sensors/imu', qos_profile_sensor_data)
        self.stats = node.create_publisher(String, '/simulation/sensor_stats', 10)
        self.localization_scan = (
            None if self.external_lio
            else node.create_publisher(LaserScan, '/localization/scan', qos_profile_sensor_data)
        )
        self.previous_velocity = None
        self.previous_time = None
        self.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate('xyz')
        ]

    def sample(self, qpos, stamp):
        if stamp + 1e-8 < self.next_cloud:
            return
        self.next_cloud += (int(max(0., stamp - self.next_cloud) / self.scan_period) + 1) * self.scan_period
        if self.paused:
            return
        ranges, raw = self.model.sample(qpos, self.raycast)
        localization = self.model.localization_ranges
        if self.ideal_projection:
            ranges, localization, _ = gravity_level_projection(
                self.model, raw, quaternion_matrix(qpos[3:7]), qpos[2]
            )
        packet = (ranges, raw, localization)
        stats = dict(self.model.last_errors, ideal_truth_projection=self.ideal_projection)
        # Evaluation-only channel: never subscribed by the localization frontend.
        rotation = quaternion_matrix(qpos[3:7])
        stats.update(
            evaluation_true_roll_rad=float(np.arctan2(rotation[2, 1], rotation[2, 2])),
            evaluation_true_pitch_rad=float(np.arcsin(np.clip(-rotation[2, 0], -1., 1.))),
        )
        scheduled = self.model.push(stamp, (packet, stats))
        stats['scheduled_delay_s'] = scheduled - stamp

    def inertial(self, qpos, qvel, stamp):
        """Base-centre IMU at configured rate (default 100 Hz).

        Angular qvel is body-frame in both adapters; linear qvel is world-frame.
        Orientation is deliberately marked unavailable (-1 covariance).
        """
        if self.attitude_tf is not None:
            from geometry_msgs.msg import TransformStamped
            from .lio_odom_math import matrix_to_quat

            _, _, level = gravity_level_projection(
                self.model, np.empty((0, 3)), quaternion_matrix(qpos[3:7]), qpos[2]
            )
            tf = TransformStamped()
            tf.header.stamp = Time(nanoseconds=round(stamp * 1e9)).to_msg()
            tf.header.frame_id = 'base_footprint'
            tf.child_frame_id = 'base_link'
            tf.transform.translation.z = float(qpos[2])
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = map(float, matrix_to_quat(level))
            self.attitude_tf.sendTransform(tf)

        if stamp + 1e-8 >= self.next_imu:
            self.next_imu += (int(max(0., stamp - self.next_imu) / self.imu_period) + 1) * self.imu_period
            velocity = np.asarray(qvel[:3]).copy()
            rotation = quaternion_matrix(qpos[3:7])
            if self.previous_velocity is not None and stamp > self.previous_time:
                acceleration = (velocity - self.previous_velocity) / (stamp - self.previous_time)
                specific = rotation.T @ (acceleration + [0., 0., 9.81])
                gyro, accel = self.imu_errors.measure(qvel[3:6], specific)
                self.imu_errors.delivery.push(stamp, (gyro, accel))
            self.previous_velocity, self.previous_time = velocity, stamp

        for measured, (gyro, accel) in self.imu_errors.delivery.due(stamp):
            msg = Imu()
            msg.header.stamp = Time(nanoseconds=round(measured * 1e9)).to_msg()
            msg.header.frame_id = 'base_link'
            msg.orientation_covariance[0] = -1.
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro)
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, accel)
            gyro_var = (self.imu_config['errors']['gyro_std_rad_s'] * self.imu_errors.scale) ** 2
            accel_var = (self.imu_config['errors']['accel_std_mps2'] * self.imu_errors.scale) ** 2
            for i in (0, 4, 8):
                msg.angular_velocity_covariance[i] = gyro_var
                msg.linear_acceleration_covariance[i] = accel_var
            self.imu.publish(msg)

    def due(self, now):
        for measured, ((ranges, raw, localization), stats) in self.model.due(now):
            stamp = Time(nanoseconds=round(measured * 1e9)).to_msg()
            cloud = PointCloud2(
                height=1,
                width=len(raw),
                fields=self.fields,
                point_step=12,
                row_step=12 * len(raw),
                is_dense=True,
                data=raw.tobytes(),
            )
            cloud.header.stamp, cloud.header.frame_id = stamp, self.model.frame
            self.cloud.publish(cloud)
            self.stats.publish(String(data=json.dumps(dict(
                stamp_s=measured,
                delivered_s=now,
                actual_delay_s=now - measured,
                **stats,
            ))))
            if self.external_lio:
                continue  # Only the RKO-LIO/cloud_to_scan frontend publishes navigation scans in High Fidelity.
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = 'base_footprint'
            scan.angle_min = -np.pi
            scan.angle_increment = 2 * np.pi / self.model.beams
            scan.angle_max = scan.angle_min + (self.model.beams - 1) * scan.angle_increment
            scan.scan_time = self.scan_period
            scan.range_min = self.model.range_min
            scan.range_max = self.model.range_max
            scan.ranges = localization.tolist()
            self.localization_scan.publish(scan)
            yield stamp, ranges
