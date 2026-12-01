"""Single-J2 original directed-progress rule with a fixed0.75Nm threshold.

The output budget may change independently; the stall threshold does not scale
up with it. No gripper qualified-hold exception is available in this class.
"""
import math
from j2_contract import PARAMETERS as P,Q


class J2Progress:
    def __init__(self,initial):
        self.q=initial;self.age=0.;self.direction=0.
    def check(self,item,actual,desired,age,planned_direction):
        if not all(math.isfinite(x) for x in (actual,desired,age,planned_direction)):
            raise ValueError('Invalid J2 progress input')
        error=desired-actual
        direction=planned_direction if planned_direction else (1. if error>0 else -1. if error<0 else 0.)
        high=abs(error)>=2*Q and (item['effort_limited'] or abs(item['nominal'])>=P['high_effort_nm'])
        if not high:self.q=actual;self.age=age;self.direction=0.
        else:
            if self.direction!=direction or direction*(actual-self.q)>=2*Q-1e-12:
                self.direction=direction;self.q=actual;self.age=age
            if age-self.age>P['no_progress_s']:raise ValueError('High effort without directed progress on motor 2')
