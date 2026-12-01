"""CPU model calculation only; no CAN, ROS or motor SDK imports."""
import argparse,json
from pathlib import Path
import mujoco,numpy as np
def calculate(q):
    if len(q)!=8 or not np.isfinite(q).all():raise ValueError('Need eight finite raw angles')
    m=mujoco.MjModel.from_xml_path(str(Path(__file__).parent/'src/openarm_left_peer_recovery/model/peer_inertial.xml'))
    d=mujoco.MjData(m);qadr=[];dadr=[]
    for i in range(7):
        j=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_joint{i+1}')
        qadr.append(m.jnt_qposadr[j]);dadr.append(m.jnt_dofadr[j]);d.qpos[qadr[-1]]=q[i]
    for i in (1,2):
        j=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_finger_joint{i}')
        d.qpos[m.jnt_qposadr[j]]=q[7]
    d.qvel[:]=0;mujoco.mj_forward(m,d);g=d.qfrc_bias[dadr].copy()
    ff=np.clip(.65*g,-3,3);kp=np.array([230,230,190,190,30,30,30.])
    numeric=[]
    for a in qadr:
        original=d.qpos[a];values=[]
        for delta in (1e-6,-1e-6):
            d.qpos[a]=original+delta;mujoco.mj_forward(m,d)
            values.append(float(-np.sum(m.body_mass[:,None]*d.xipos*m.opt.gravity[None,:])))
        numeric.append((values[0]-values[1])/2e-6);d.qpos[a]=original
    if np.max(abs(g-numeric))>1e-5:raise ValueError('Gravity sign/energy gradient mismatch')
    return dict(gravity_nm=g.tolist(),feedforward_nm=ff.tolist(),scale=.65,
        initial_command_bias_rad=(-ff/kp).tolist(),max_gradient_error_nm=float(np.max(abs(g-numeric))),
        mujoco_version=mujoco.__version__,physical_calibration_verified=False,hardware_control=False)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--q',required=True);a=p.parse_args()
    print(json.dumps(calculate(json.loads(a.q))))
