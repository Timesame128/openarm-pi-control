"""Independent one-axis dry-friction plant fixtures; SDK encoding, no CAN.

The inertia/friction sweep is hypothetical. It checks controller convergence
and an immovable obstruction, and does not identify the physical robot.
"""
import json,math
import numpy as np
from execution_core import VectorGuard,KP,KD,DEG,J4_PROFILE
from deployment_bridge import DeploymentBridge,progress_axes

def simulate(static,kinetic,inertia,blocked=False):
    q=np.zeros(8);v=np.zeros(8);desired=q.copy();axes=np.zeros(8,bool);axes[3]=True
    gravity=np.zeros(8);gravity[3]=.88
    bridge=DeploymentBridge(q,q,gravity,.65*gravity,7.95,trim_axes=axes)
    guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
    limited=np.zeros(8,bool);quantum=25/65535;duration=22.5;goal=3*DEG
    samples=[];stop=None
    for index in range(1050):
        t=index*.05;u=min(t/duration,1.);blend=10*u**3-15*u**4+6*u**5
        desired[3]=goal*blend;actual=q.copy();actual[3]=round(q[3]/quantum)*quantum
        gravity[3]=.88+2.2*q[3]
        moving=t<duration and index>0
        wire,ff=bridge.update(desired,gravity,8.+t,actual,axes if moving else np.zeros(8,bool),limited)
        encoded=guard.encode_vector(wire,actual,v,KP,KD,ff,8.+t)
        try:guard.check_progress(encoded,actual,desired,8.+t,progress_axes(axes,moving,desired,actual))
        except ValueError as exc:stop=dict(time_s=t,reason=str(exc));break
        limited=np.array([item['limited'] for item in encoded]);cmd=encoded[3]
        for _ in range(50):
            if blocked:continue
            load=.88+2.2*q[3]
            drive=cmd['kp']*(cmd['q']-q[3])+cmd['kd']*(cmd['v']-v[3])+cmd['ff']-load
            if abs(v[3])<1e-5 and abs(drive)<=static:v[3]=0.
            else:
                friction=kinetic*math.copysign(1.,v[3] if abs(v[3])>1e-5 else drive)
                next_v=v[3]+(drive-friction)/inertia*.001
                if v[3]*next_v<0 and abs(drive)<=static:next_v=0.
                v[3]=next_v;q[3]+=v[3]*.001
        if t>duration+10:samples.append(float(actual[3]))
    error=abs(float(q[3])-goal)
    return dict(static_nm=static,kinetic_nm=kinetic,inertia_kg_m2=inertia,blocked=blocked,
        stopped=stop,endpoint_error_rad=error,maximum_nominal_nm=float(guard.peak_nominal[3]),
        stable_span_rad=float(np.ptp(samples)) if samples else None,
        passed=bool(stop is None and error<=.002 and samples and np.ptp(samples)<=.1*DEG))

def main():
    fixtures=[simulate(static,kinetic,inertia) for static,kinetic in [(.75,.5),(.9,.65),(1.05,.8)] for inertia in [.02,.05,.1]]
    obstruction=simulate(.9,.65,.05,True)
    blocked_pass=bool(obstruction['stopped'] and 'High effort' in obstruction['stopped']['reason'])
    report=dict(passed=all(d['passed'] for d in fixtures) and blocked_pass,hardware_control=False,
        can_socket_opened=False,physical_friction_identified=False,fixtures=fixtures,immovable_obstruction=obstruction)
    print(json.dumps(report));return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
