"""Motor-8 compliant travel and budget-aware SDK gain selection; no CAN I/O.

Select gain before the unchanged VectorGuard examines the real packet. This
keeps the position reference instead of replacing it by feedback plus a small
error. Lower travel stiffness reduces the force lost after unobserved motion
between50ms samples. The0.2Nm decoded estimate is not a hardware torque limit.
"""
import math
import openarm_can as oa
from execution_core import decode

PARAMETERS = dict(travel_kp=15.,settle_kp=30.,kp_increase_per_s=10.,
                  kd=.1,feedforward_nm=0.,command_budget_nm=.2,
                  tail_gain_start_fraction=.9,
                  mode='compliant_travel_early_settle_v2')


def tail_settling(virtual,duration):
    if not all(math.isfinite(x) for x in (virtual,duration)) or duration<=0 or not 0<=virtual<=duration:
        raise ValueError('Invalid fixed-reference tail progress')
    return virtual>=PARAMETERS['tail_gain_start_fraction']*duration


class CompliantGain:
    def __init__(self):
        self.previous_age=0.;self.previous_kp=0.;self.last={}
        self.motor=oa.Motor(oa.MotorType.DM4310,8,24)

    def choose(self,reference,actual,velocity,age,settling=False):
        if not all(math.isfinite(x) for x in (reference,actual,velocity,age)):
            raise ValueError('Nonfinite compliant controller input')
        dt=age-self.previous_age
        if not 0<dt<=.1:raise ValueError('Original100ms gain cycle stop')
        if not 0<=reference<=.7854 or not 0<=actual<=.7854 or abs(velocity)>.5:
            raise ValueError('Original gripper state/reference envelope')
        target=PARAMETERS['settle_kp'] if settling else PARAMETERS['travel_kp']
        cap=min(target,self.previous_kp+PARAMETERS['kp_increase_per_s']*dt)
        packet=decode(self.motor,oa.MITParam(cap,.1,reference,0.,0.),actual,velocity)
        error=packet['q']-actual
        base=packet['kd']*(packet['v']-velocity)+packet['ff']
        budget=PARAMETERS['command_budget_nm']
        allowed=cap if abs(error)<1e-12 else (budget-math.copysign(1.,error)*base)/abs(error)
        if allowed<0:raise ValueError('Damping cannot fit original budget')
        desired=min(cap,allowed)
        step=500/4095
        code=max(0,int(math.floor(desired/step+1e-10)))
        # Stay inside the requested cap and the exact SDK quantization bin.
        # The independent VectorGuard will decode/check the packet again.
        for _ in range(3):
            requested=min(desired,(code+.25)*step)
            encoded=decode(self.motor,oa.MITParam(requested,.1,reference,0.,0.),actual,velocity)
            if encoded['kp']<=cap+1e-9 and abs(encoded['nominal'])<=budget+1e-10:break
            code-=1
            if code<0:raise ValueError('No nonnegative gain fits original budget')
        else:raise ValueError('Cannot verify bounded SDK gain')
        self.last=dict(mode=PARAMETERS['mode'],settling=bool(settling),target_kp=target,
                       requested_kp=requested,encoded_kp=encoded['kp'],
                       gain_budget_limited=bool(allowed<cap-1e-10),
                       pre_guard_nominal_nm=encoded['nominal'],decoded_reference_rad=encoded['q'])
        self.previous_age=age;self.previous_kp=encoded['kp']
        return requested
