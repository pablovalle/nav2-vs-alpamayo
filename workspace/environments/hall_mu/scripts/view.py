"""Current Go2 poses and MuJoCo visibility groups."""
import math
import mujoco
import numpy as np
import yaml
from geometry import ROOT

def configure(model,data,xyyaw=None):
    cfg=yaml.safe_load((ROOT/'config/go2.yaml').read_text());layout=yaml.safe_load((ROOT/'config/layout.yaml').read_text())
    x,y,yaw=layout['robot']['spawn'] if xyyaw is None else xyyaw
    mujoco.mj_resetData(model,data);data.qpos[:7]=[x,y,.32,math.cos(yaw/2),0,0,math.sin(yaw/2)]
    for name,value in zip(cfg['joint_names'],cfg['default_angles']):data.qpos[int(model.joint(name).qposadr[0])]=value
    mujoco.mj_forward(model,data)


def options(cutaway=False):
    option=mujoco.MjvOption();option.geomgroup[:]=[0,1,1,0,0 if cutaway else 1,0 if cutaway else 1]
    return option
