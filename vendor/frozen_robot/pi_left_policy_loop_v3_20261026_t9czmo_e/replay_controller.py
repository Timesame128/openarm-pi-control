"""Replay recorded feedback through the revised encoder guard; never opens CAN."""
import argparse
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

from execution_core import BUDGET,KP,KD,DEG,PhysicalBridge,VectorGuard,smooth


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--recording',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from offline_adapter import Geometry
    g=Geometry(a.root,a.plan/'geometry')
    plan=json.loads((a.plan/'selected_initialization.json').read_text());knots=np.asarray(plan['staged_raw_motor_targets'])
    start,goal=knots[:2]
    lower=np.maximum(np.r_[g.model.lower,g.gripper.closed],np.minimum(start,goal)-np.r_[np.repeat(1.05*DEG,7),.01])
    upper=np.minimum(np.r_[g.model.upper,g.gripper.open],np.maximum(start,goal)+np.r_[np.repeat(1.05*DEG,7),.01])
    guard=VectorGuard(start,lower,upper)
    m=mujoco.MjModel.from_xml_path(str(a.root/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'));d=mujoco.MjData(m)
    ids=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n) for n in g.joint_names[:7]]
    qa=[m.jnt_qposadr[i] for i in ids];da=[m.jnt_dofadr[i] for i in ids]
    fingers=[m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_finger_joint{i}')] for i in (1,2)]
    def gravity(q):
        d.qpos[:]=0;d.qpos[qa]=q[:7];d.qpos[fingers]=q[7];d.qvel[:]=0;mujoco.mj_forward(m,d)
        return np.r_[d.qfrc_bias[da],0.]
    bridge=None;last_wire=start.copy();last_ff=np.zeros(8);last_desired=start.copy();peak_trim=np.zeros(8);g0=gravity(start);count=0;last_limited=np.zeros(8,bool)
    for line in a.recording.read_text().splitlines():
        row=json.loads(line);age=row['age_s'];q=np.asarray(row['feedback']['qpos_rad']);v=np.asarray(row['feedback']['qvel_rad_s']);desired=np.asarray(row['desired'])
        ramp=np.clip(age/2,0,1);alpha=smooth((age-2)/2);bias=alpha*(1-smooth((age-4)/4));gg=gravity(q)
        ff=np.clip(.65*gg,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))*alpha;ff[7]=0
        wire=desired-bias*np.clip(.65*g0,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))/KP
        if age>=8:
            if bridge is None:
                bridge=PhysicalBridge(q,last_wire,gg,last_ff,age,trim_axes=np.abs(goal-start)>25/65535/2)
                wire=last_wire.copy();ff=last_ff.copy()
            else:wire,ff=bridge.update(desired,gg,age,q,np.abs(desired-last_desired)>1e-10,actuator_limited=last_limited)
            peak_trim=np.maximum(peak_trim,np.abs(bridge.trim))
        encoded=guard.encode_vector(wire,q,v,KP*ramp,KD*ramp,ff,age)
        last_wire=np.array([e['wire_q'] for e in encoded]);last_ff=ff.copy();last_desired=desired;count+=1
        last_limited=np.array([e['limited'] for e in encoded])
    result=dict(passed=True,recorded_cycles=count,max_nominal_nm=guard.peak_nominal.tolist(),peak_trim_deg=np.rad2deg(peak_trim).tolist(),
                hardware_control=False,actions_executed=0,scope='recorded-feedback encoding replay; not a prediction or hardware acceptance')
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()
