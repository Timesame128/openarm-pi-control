"""Pure numeric eight-motor executor guard using the real SDK packet encoder.

Constructing this class never opens a CAN interface. Every vector is validated
before any caller may transmit it. Budgets are conservative commissioning values.
"""
from dataclasses import dataclass
import math
import time

import numpy as np
import openarm_can as oa

DEG=math.pi/180
KP=np.array([230.,230.,190.,190.,30.,30.,30.,30.])
KD=np.array([2.7,2.7,2.2,2.2,1.5,1.5,1.5,.1])
BUDGET=np.array([3.,3.,3.,2.,.6,.6,.6,.20])
FEEDBACK_STOP=np.array([3.,3.,3.,2.1,.7,.7,.7,.35])
TYPES=[oa.MotorType.DM8009]*2+[oa.MotorType.DM4340]*2+[oa.MotorType.DM4310]*4
LEGACY_PROFILE='commissioning_2nm'
J4_PROFILE='supervised_j4_3nm_v1'
J4_35_PROFILE='supervised_j4_3p5nm_v1'
J4_35_J2_PROFILE='supervised_j4_3p5nm_j2_1p5nm_v1'
TASK_PROFILE='supported_bottle_j1_5p5_j4_4p5_v1'

def actuator_profile(name):
    budget=BUDGET.copy();feedback_stop=FEEDBACK_STOP.copy()
    if name==TASK_PROFILE:
        from task_profile import BUDGET as TASK_BUDGET,FEEDBACK_STOP as TASK_STOP
        return TASK_BUDGET.copy(),TASK_STOP.copy()
    if name==J4_PROFILE:
        budget[3]=3.;feedback_stop[3]=3.1
    elif name in (J4_35_PROFILE,J4_35_J2_PROFILE):
        budget[3]=3.5;feedback_stop[3]=3.6
    elif name!=LEGACY_PROFILE:raise ValueError('Unknown reviewed actuator profile')
    if name==J4_35_J2_PROFILE:budget[1]=1.5;feedback_stop[1]=1.7
    return budget,feedback_stop


def array8(x):
    a=np.asarray(x,float)
    if a.shape!=(8,) or not np.isfinite(a).all():raise ValueError('Need eight finite values')
    return a


def smooth(x):
    x=float(np.clip(x,0,1));return x*x*(3-2*x)


def state_query_packets():
    packets=[]
    for i,t in enumerate(TYPES):
        p=oa.CanPacketEncoder.create_refresh_command(oa.Motor(t,i+1,i+17))
        packets.append((int(p.send_can_id),bytes(p.data)))
    return set(packets)


def evaluate_roundtrip(start,goal,outward_samples,final):
    start,goal,final=map(array8,(start,goal,final))
    samples=np.asarray(outward_samples,float)
    if samples.ndim!=2 or samples.shape[1]!=8 or len(samples)<5 or not np.isfinite(samples).all():
        return dict(passed=False,reason='insufficient_outward_hold_samples')
    median=np.median(samples,axis=0);delta=goal-start;actual=median-start
    active=np.abs(delta[:7])>25/65535/2
    tolerance=.002
    reached=bool(np.all(np.abs(median[:7]-goal[:7])<=tolerance) and abs(median[7]-goal[7])<=.01)
    direction=bool(np.all(np.sign(actual[:7][active])==np.sign(delta[:7][active])))
    minimum=np.maximum(25/65535,np.abs(delta[:7])-tolerance)
    amplitude=bool(np.all(np.abs(actual[:7][active])>=minimum[active]-1e-10))
    stable=bool(np.max(np.ptp(samples[:,:7],axis=0))<=.1*DEG+1e-10)
    returned=bool(np.max(np.abs(final[:7]-start[:7]))<=tolerance and abs(final[7]-start[7])<=.01)
    return dict(passed=reached and direction and amplitude and stable and returned,
        outward_reached=reached,outward_direction_correct=direction,outward_amplitude_verified=amplitude,
        outward_stable=stable,returned_to_start=returned,actual_outward_delta_deg=np.rad2deg(actual[:7]).tolist(),
        outward_error_deg=np.rad2deg(median[:7]-goal[:7]).tolist(),return_error_deg=np.rad2deg(final[:7]-start[:7]).tolist())


def decode(motor,param,feedback_q,feedback_v):
    packet=oa.CanPacketEncoder.create_mit_control_command(motor,param)
    b=list(packet.data);lim=oa.Motor.get_limit_param(motor.get_motor_type())
    if len(b)!=8:raise ValueError('Wrong SDK packet length')
    code=(b[0]<<8)|b[1]
    q=code*(2*lim.pMax)/65535-lim.pMax
    v=((b[2]<<4)|(b[3]>>4))*(2*lim.vMax)/4095-lim.vMax
    kp=(((b[3]&15)<<8)|b[4])*500/4095
    kd=((b[5]<<4)|(b[6]>>4))*5/4095
    ff=(((b[6]&15)<<8)|b[7])*(2*lim.tMax)/4095-lim.tMax
    nominal=kp*(q-feedback_q)+kd*(v-feedback_v)+ff
    return dict(code=code,q=q,v=v,kp=kp,kd=kd,ff=ff,nominal=nominal,packet=packet)


class VectorGuard:
    def __init__(self,anchor,lower,upper,speed=.25*DEG,profile=LEGACY_PROFILE,*,gripper_execution=None):
        from gripper_execution import execution_profile
        self.gripper_execution=execution_profile({'gripper_execution':gripper_execution})
        self.anchor=array8(anchor).copy();self.lower=array8(lower);self.upper=array8(upper)
        self.profile=profile;self.budget,self.feedback_stop=actuator_profile(profile)
        if np.any(self.lower>=self.upper):raise ValueError('Invalid limits')
        self.motors=[oa.Motor(t,i+1,i+17) for i,t in enumerate(TYPES)]
        self.speed=np.r_[np.repeat(speed,7),.002 if self.gripper_execution is None else self.gripper_execution['speed_rad_s']]
        self.history=[];self.previous_age=None;self.peak_nominal=np.zeros(8);self.limited=0
        self.maximum_q_plus_vt=None;self.minimum_q_minus_vt=None
        self.progress_q=self.anchor.copy();self.progress_age=np.zeros(8);self.progress_direction=np.zeros(8)

    def encode_vector(self,target,feedback_q,feedback_v,kp,kd,ff,age):
        target,feedback_q,feedback_v,kp,kd,ff=map(array8,(target,feedback_q,feedback_v,kp,kd,ff))
        if (not math.isfinite(age) or age<0 or (self.previous_age is not None and
             (age<=self.previous_age or age-self.previous_age>.1))):raise ValueError('Control cycle timing violated')
        if np.any(kp<0) or np.any(kp>KP+1e-9) or np.any(kd<0) or np.any(kd>KD+1e-9):raise ValueError('Unreviewed gains')
        if np.any(target<self.lower) or np.any(target>self.upper):raise ValueError('Target outside reviewed per-stage envelope')
        candidate=[]
        for i,motor in enumerate(self.motors):
            lim=oa.Motor.get_limit_param(TYPES[i]);quantum=2*lim.pMax/65535
            if abs(feedback_q[i])>lim.pMax or abs(feedback_v[i])>lim.vMax:raise ValueError('Feedback outside protocol range')
            if abs(ff[i])>min(2.95,self.budget[i]):raise ValueError('Feedforward exceeds motor commissioning budget')
            wanted=decode(motor,oa.MITParam(kp[i],kd[i],target[i],0.,ff[i]),feedback_q[i],feedback_v[i])
            low,high=self.lower[i],self.upper[i]
            base=wanted['kd']*(wanted['v']-feedback_v[i])+wanted['ff']
            if wanted['kp']>0:
                low=max(low,feedback_q[i]+(-self.budget[i]-base)/wanted['kp'])
                high=min(high,feedback_q[i]+(self.budget[i]-base)/wanted['kp'])
            elif abs(base)>self.budget[i]:raise ValueError('Damping/feedforward cannot fit budget')
            if self.maximum_q_plus_vt is not None:
                low=max(low,self.maximum_q_plus_vt[i]-self.speed[i]*age-2*quantum)
                high=min(high,self.minimum_q_minus_vt[i]+self.speed[i]*age+2*quantum)
            lo=max(0,int(math.ceil((low+lim.pMax)/quantum-1e-8)))
            hi=min(65535,int(math.floor((high+lim.pMax)/quantum+1e-8)))
            if lo>hi:raise ValueError(f'No safe encoded intersection on motor {i+1}')
            code=int(np.clip(wanted['code'],lo,hi));wire=float(np.clip((code+.25)*quantum-lim.pMax,self.lower[i],self.upper[i]))
            actual=decode(motor,oa.MITParam(kp[i],kd[i],wire,0.,ff[i]),feedback_q[i],feedback_v[i])
            if not lo<=actual['code']<=hi or abs(actual['nominal'])>self.budget[i]+1e-9:
                raise ValueError('Actual SDK encoding violates budget')
            actual['effort_limited']=bool(abs(wanted['nominal'])>self.budget[i])
            actual['limited']=bool(actual['code']!=wanted['code'] or actual['effort_limited'])
            if actual['limited']:self.limited+=1
            actual['wire_q']=wire;actual['param']=oa.MITParam(kp[i],kd[i],wire,0.,ff[i]);candidate.append(actual)
        # Update history only after all eight axes passed. No partial vector commit.
        encoded=np.array([c['q'] for c in candidate]);self.history.append((age,encoded.copy()))
        plus=encoded+self.speed*age;minus=encoded-self.speed*age
        self.maximum_q_plus_vt=plus if self.maximum_q_plus_vt is None else np.maximum(self.maximum_q_plus_vt,plus)
        self.minimum_q_minus_vt=minus if self.minimum_q_minus_vt is None else np.minimum(self.minimum_q_minus_vt,minus)
        self.peak_nominal=np.maximum(self.peak_nominal,np.abs([c['nominal'] for c in candidate]));self.previous_age=age
        return candidate

    def check_progress(self,encoded,actual,desired,age,requested_axes,motion_direction=None,*,qualified_gripper_hold=False):
        """Stop high-effort commands without two encoder counts of progress.

        J4 retains the previously commissioned 1.35 Nm threshold; the other
        requested axes use 75% of their unchanged command budgets.
        """
        if type(qualified_gripper_hold) is not bool or (qualified_gripper_hold and self.gripper_execution is None):
            raise ValueError('Qualified gripper holding requires endpoint mode')
        actual,desired=map(array8,(actual,desired));quantum=25/65535
        planned=np.zeros(8) if motion_direction is None else np.sign(array8(motion_direction))
        for i in range(7 if self.gripper_execution is None else 8):
            # Only motor8 may use the reviewed arrival exception. Never skip
            # arm checks or reset any progress history during that exception.
            if i==7 and qualified_gripper_hold:continue
            error=desired[i]-actual[i]
            # During travel, a joint can lead the reference while still making
            # measured progress in the planned direction. Error sign then
            # requests the opposite direction and falsely declares a stall.
            # At rest retain the original correction direction and thresholds.
            direction=float(planned[i] if planned[i] else np.sign(error))
            threshold=self.gripper_execution['high_effort_nm'] if i==7 else 1.35 if i==3 else 2.25 if i==0 and self.profile==TASK_PROFILE else .75*self.budget[i]
            high=bool((i==7 or requested_axes[i]) and abs(error)>=2*quantum and
                      (encoded[i]['effort_limited'] or abs(encoded[i]['nominal'])>=threshold))
            if not high:
                self.progress_direction[i]=0;self.progress_q[i]=actual[i];self.progress_age[i]=age
            else:
                if self.progress_direction[i]!=direction or direction*(actual[i]-self.progress_q[i])>=2*quantum-1e-12:
                    self.progress_direction[i]=direction;self.progress_q[i]=actual[i];self.progress_age[i]=age
                if age-self.progress_age[i]>2.:raise ValueError(f'High effort without directed progress on motor {i+1}')

    def feedback_ok(self,state,desired,expected_enabled=True):
        q,v,tau=map(array8,(state['qpos_rad'],state['qvel_rad_s'],state['qtorque_nm']))
        if state['motor_status_codes']!=[1 if expected_enabled else 0]*8:raise ValueError('Motor status disagrees with executor state')
        if np.any(np.abs(tau)>self.feedback_stop):raise ValueError('Feedback torque stop')
        if np.any(q<self.lower-.003) or np.any(q>self.upper+.003):raise ValueError('Feedback outside stage envelope')
        tolerance=np.r_[np.repeat(.75*DEG,7),.03]
        if np.any(np.abs(q-array8(desired))>tolerance):raise ValueError('Tracking error stop')
        return True


class PhysicalBridge:
    """All-arm form of peer physical-reference and Dynamic Gravity V2 mapping."""
    def __init__(self,actual,wire,gravity,ff,age,trim_axes=None):
        self.actual=array8(actual).copy();self.wire=array8(wire).copy();self.g0=array8(gravity).copy()
        self.ff0=array8(ff).copy();self.applied_ff=self.ff0.copy();self.correction=np.zeros(8);self.last_age=age
        self.trim=np.zeros(8);self.last_desired=self.actual.copy();self.stable_since=np.repeat(age,8)
        self.quiet_anchor=np.full(8,np.nan);self.quiet_since=np.repeat(age,8);self.last_trim_update=np.repeat(age,8)
        self.trim_axes=np.zeros(8,dtype=bool) if trim_axes is None else np.asarray(trim_axes,dtype=bool)
        self.trim_cap=np.repeat(.3*DEG,8);self.trim_cap[[3,5]]=.4*DEG
        self.trim_step_rad=np.repeat(.01*DEG,8)
        self.trim_deadband_rad=np.repeat(.06*DEG,8)
        self.trim_admission_rad=.5*DEG
        if self.trim_axes.shape!=(8,) or self.trim_axes[7]:raise ValueError('Trim only explicitly moving arm axes')

    def update(self,desired,gravity,age,feedback_actual=None,moving_axes=None,actuator_limited=None):
        desired,gravity=map(array8,(desired,gravity));dt=age-self.last_age
        if not 0<dt<=.1:raise ValueError('Bridge cycle timeout')
        target_ff=self.ff0+np.clip(.65*(gravity-self.g0),-.25,.25)
        target_ff=np.clip(target_ff,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95));target_ff[7]=0
        self.applied_ff+=np.clip(target_ff-self.applied_ff,-.5*dt,.5*dt)
        correction=np.clip((gravity-self.g0-(self.applied_ff-self.ff0))/KP,-.1*DEG,.1*DEG);correction[7]=0
        self.correction+=np.clip(correction-self.correction,-.2*DEG*dt,.2*DEG*dt)
        if feedback_actual is not None:
            actual=array8(feedback_actual)
            moving=np.abs(desired-self.last_desired)>1e-10 if moving_axes is None else np.asarray(moving_axes,bool)
            limited=np.zeros(8,bool) if actuator_limited is None else np.asarray(actuator_limited,bool)
            if moving.shape!=(8,) or limited.shape!=(8,):raise ValueError('Need eight motion/limiter flags')
            for i in range(7):
                if not self.trim_axes[i]:continue
                if moving[i] or abs(desired[i]-self.last_desired[i])>.005*DEG:self.stable_since[i]=age
                stable_for=age-self.stable_since[i]
                if stable_for<1:self.trim[i]+=float(np.clip(-self.trim[i],-.5*DEG*dt,.5*DEG*dt))
                if not np.isfinite(self.quiet_anchor[i]) or abs(actual[i]-self.quiet_anchor[i])>=.03*DEG:
                    self.quiet_anchor[i]=actual[i];self.quiet_since[i]=age
                error=desired[i]-actual[i]
                # Quiet time is reset by actual motion, never by a trim update.
                # The former code unintentionally turned the 0.2s cadence into
                # 0.75s. Feed encoder clipping back to prevent integral windup.
                admission=self.trim_admission_rad
                if (stable_for>=1 and age-self.quiet_since[i]>=.75 and age-self.last_trim_update[i]>=.2
                    and not limited[i] and self.trim_deadband_rad[i]<abs(error)<=admission):
                    step=math.copysign(min(self.trim_step_rad[i],abs(error)-self.trim_deadband_rad[i]),error)
                    self.trim[i]=float(np.clip(self.trim[i]+step,-self.trim_cap[i],self.trim_cap[i]))
                    self.last_trim_update[i]=age
            self.last_desired=desired.copy()
        wire=self.wire+(desired-self.actual)+self.correction+self.trim;wire[7]=desired[7]
        self.last_age=age
        return wire,self.applied_ff.copy()
