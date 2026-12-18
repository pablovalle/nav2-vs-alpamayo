The Go2 MJCF and meshes derive from `unitreerobotics/unitree_mujoco`,
commit `1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d`, under BSD-3-Clause.
The original license is retained in `LICENSE.unitree_mujoco`.

The candidate MJCF SHA-256 before adaptation was
`6b3eee3da26cbeb722754ea5676bafdf013e072c360722a243a0722808279ed0`.
Mesh paths are relative to this directory. The exercise camera and estimated
LiDAR site were removed. Geometry, inertial parameters and actuator limits
are retained. Visual meshes use the scene's visual group so hiding the ceiling
in overhead replays does not hide the robot.

The factory L1 mount comes from the official Unitree Go2 URDF, `radar_joint`:
https://github.com/unitreerobotics/unitree_ros/blob/master/robots/go2_description/urdf/go2_description.urdf
Its translation in the base frame is (0.28945, 0, -0.046825) m and its roll,
pitch and yaw are (0, 2.8782, 0) rad. Unitree specifies a 360 by 90 degree
upper-hemisphere field of view, 0.05 m minimum range, 30 m nominal maximum
range and 21600 effective points per second:
https://www.unitree.com/LiDAR/
https://oss-global-cdn.unitree.com/static/f5ca3e9038d44ca29f711f90005a2185.pdf

The navigation rectangle is a simulation safety envelope. Initial lateral
and turning measurements required y = [-0.21, 0.21] m after outward rounding
and clearance. At 0.4 m/s forward, including curves at +/-0.3 and +/-0.5 rad/s,
collision AABBs projected into the yaw-only `base_footprint` frame covered
x = [-0.384173, 0.344195] m and y = [-0.188060, 0.191828] m. Outward rounding
to a centimetre plus a further centimetre of clearance gives the updated
x = [-0.40, 0.36] m; the larger initial lateral envelope is retained.
The minimum body up-axis z component was 0.997965. These samples used six
seconds per command after two seconds of settling, sampled at 100 Hz.
This is not a claim of a measured
physical robot footprint or a bound over every possible joint configuration.
