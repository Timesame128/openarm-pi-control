"""Original motor8 endpoint qualification, shared without probe CAN code."""
import math
import numpy as np
QUANTUM=25/65535


def phase_result(before,goal,actual,recent,velocity):
    if not all(math.isfinite(v) for v in (before,goal,actual,velocity)):raise ValueError('Invalid endpoint sensor')
    delta=goal-before;measured=actual-before
    active=abs(delta)>=1.5*QUANTUM
    direction=(not active) or measured*delta>0
    amplitude=(not active) or abs(measured)>=max(2*QUANTUM,abs(delta)-.01)-1e-10
    recent=np.asarray(recent,float)
    stable=len(recent)>=10 and np.isfinite(recent).all() and np.ptp(recent)<=.002+1e-10 and abs(velocity)<=.05
    return dict(passed=bool(direction and amplitude and abs(actual-goal)<=.01 and stable),
        direction_correct=bool(direction),amplitude_verified=bool(amplitude),stable=bool(stable),
        endpoint_error_rad=actual-goal,actual_delta_rad=measured)
