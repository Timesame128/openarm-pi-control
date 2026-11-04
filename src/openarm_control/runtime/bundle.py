"""Load the reviewed robot bundle; no verification suite runs on import."""
import json
from pathlib import Path
import numpy as np
from openarm_control.servo.encode_only import frozen_components
from openarm_control.sensing.observations import sha256
from openarm_control.motion.geometry import geometry_bundle
from openarm_control.motion.runtime_model_guard import RuntimeModelGuard
from openarm_control.runtime.runtime_scope import RuntimeScope, proposed_scope, canonical


class QuasistaticResponse:
    """Synthetic control fixture, NOT an identified plant or startup proof.

    The initial pose is prescribed for8seconds to exercise the gain/ff ramp.
    Afterwards an implicit, damped STATIC equilibrium responds to the decoded
    packets with the real gravity model. Inertia/friction/free-fall are absent.
    Therefore physical startup, tracking and stopping remain UNQUALIFIED.
    """
    def __init__(self,modules,dynamics,scope,now):
        self.modules=modules;self.dynamics=dynamics;self.q=scope.start.copy();self.v=np.zeros(8)
        self.start_ns=now;self.last_ns=now;self.torque=dynamics.gravity(self.q);self.held_pose_cycles=0
    def feedback(self):
        return dict(qpos_rad=self.q.tolist(),qvel_rad_s=self.v.tolist(),qtorque_nm=self.torque.tolist(),
            provenance='synthetic_prescribed_start_then_damped_quasistatic_nonzero_gravity_not_physical',
            synthetic=True,physical_startup_support_assumed_in_fixture=True)
    def accept(self,packets,now):
        dt=(now-self.last_ns)/1e9;self.last_ns=now
        if not 0<dt<=.1:raise ValueError('Synthetic response clock violated')
        if now-self.start_ns<8_000_000_000:
            self.held_pose_cycles+=1;return self.q.copy()
        core=self.modules['execution_core'];fields=[]
        for i,p in enumerate(packets):
            b=bytes.fromhex(p['payload_hex']);lim=core.oa.Motor.get_limit_param(core.TYPES[i])
            fields.append([((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax,
                ((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax,
                (((b[3]&15)<<8)|b[4])*500/4095,((b[5]<<4)|(b[6]>>4))*5/4095,
                (((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax])
        position,velocity,kp,kd,ff=np.asarray(fields).T;old=self.q.copy();new=old.copy()
        for _ in range(12):
            gravity=self.dynamics.gravity(new);denominator=kp+kd/dt
            new=np.divide(kp*position+kd*(velocity+old/dt)+ff-gravity,denominator,out=old.copy(),where=denominator>1e-9)
        self.q=new;self.v=(new-old)/dt;self.torque=self.dynamics.gravity(new)
        return self.q.copy()

def load_scoped_bundle(manifest,p1_review):
    p1_review=Path(p1_review);previous=json.loads((p1_review/'summary.json').read_text())
    if not previous['checks_completed']:raise ValueError('P1 model review incomplete')
    for path,digest in previous['inputs_sha256'].items():
        if sha256(path)!=digest:raise ValueError('P1 input/asset drift: '+path)
    modules=frozen_components(manifest);scene=Path(previous['recording']).parents[2]/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
    g,dynamics,registration,_=geometry_bundle(modules,scene)
    seed=Path(previous['recording'])/'owner/readonly_events.jsonl'
    value=proposed_scope(modules,previous['initial_raw'],seed_sha256=sha256(seed),scene_sha256=canonical(previous['inputs_sha256']))
    scope=RuntimeScope(value,modules);g.model.check_q(scope.start[:7])
    guard=RuntimeModelGuard(modules,g,dynamics,scope,previous['historical_support_residual']['maximum_abs_torque_residual_nm'])
    return dict(modules=modules,g=g,dynamics=dynamics,registration=registration,scope=scope,guard=guard,previous=previous)
