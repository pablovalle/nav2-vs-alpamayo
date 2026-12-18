"""Ray-only optical aperture for closed robot collision proxies.

The stock meshes close over the declared emitter. A bounded 12 cm aperture
is an explicit modelling approximation, not a physical calibration. Only a
near first hit on a named emitter housing permits restarting that ray beyond
the aperture. All other robot surfaces occlude; their returns are filtered.
Collision geometry, mass and dynamics are never modified.
"""
import re

APERTURE_M = .12
HOUSING_PARTS = {'g1': {'head_link', 'shape_2843'}, 'go2': {'base_0', 'base_1', 'lidar_housing', 'head_lower'}}
# NVIDIA's canonical Go2 USD calls the same r=.047 m spherical LiDAR proxy
# Head_lower/collisions/mesh_0. Its bounds contain the declared emitter;
# never whitelist generic base/mesh_0 or the legs by their mesh basename.
# In receptionist_IsaacSim/scene/reception.usdc (SHA-256 5d0ce7d5...), the
# 12-DoF G1 upper body is flattened under /World/G1/pelvis/shape_2837..2863;
# shape_2843 (bounds [-0.073,-0.078,+0.320]..[+0.076,+0.078,+0.534] m in
# pelvis frame) is the sole head mesh enclosing the MID-360 emitter (0,0,0.504).
# Torso (shape_2839), neck (shape_2841), arms (shape_2845..2863) and legs
# remain opaque.


def emitter_housing(robot, name):
    parts = set(re.split(r'[/.:]+', str(name).lower()))
    return bool(parts & HOUSING_PARTS[robot])


def aperture_hit(robot, name, distance):
    return 0 <= distance < APERTURE_M and emitter_housing(robot, name)
