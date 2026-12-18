"""Opt-in evaluation-only trace of state and the setpoint delivered to physics."""
import json,time
from std_msgs.msg import String

class SimTrace:
    def __init__(self,node):
        enabled=bool(node.declare_parameter('fidelity_trace',False).value)
        self.pub=node.create_publisher(String,'/simulation/control_trace',100) if enabled else None
    def sample(self,world,applied,driver):
        if self.pub is None:return
        data=getattr(world,'data',None)
        qpos=data.qpos if data is not None else world.qpos
        qvel=data.qvel if data is not None else world.qvel
        t=float(data.time if data is not None else world.time)
        self.pub.publish(String(data=json.dumps(dict(sim_time_s=t,receipt_monotonic_ns=time.monotonic_ns(),
            adapter_step=int(world.steps),adapter_dt_s=float(world.dt),
            requested_after_driver=list(getattr(driver,'_cmd',getattr(driver,'_command',(0.,0.,0.)))),effective_walk_setpoint=list(applied),
            sensor_occlusion=getattr(world,'sensor_occlusion',None),
            native_physics_steps=(int(getattr(world,'_physics_steps',0)) if hasattr(world,'_physics_steps') else int(getattr(getattr(world,'controller',None),'steps',0)) if hasattr(world,'controller') else int(world.steps*getattr(world,'substeps',1))),
            native_physics_dt_s=float(world.model.opt.timestep if data is not None else getattr(world,'substep',world.dt)),
            walk_policy_interval_s=float(world.config['policy_dt'] if hasattr(world,'config') else world._substep*world._decimation if hasattr(world,'_substep') else world.substep*world.decimation),
            block_reason=driver.block_reason,nonfloor_contact_steps=int(world.contact_steps),qpos=qpos.tolist(),qvel=qvel.tolist(),
            role='evaluation only; not a navigation measurement'))))
