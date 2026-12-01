"""Explicit bounded endpoint holding, never fabricated encoder progress.

This is a pure motor8 decision. The eight-axis caller must apply it to motor8
only and continue all arm progress checks. Tracking, torque, geometry, feedback,
watchdog and time checks still run. No progress history is reset here.
"""
import math
from gripper_arrival import phase_result,QUANTUM

PARAMETERS=dict(mode='qualified_endpoint_hold_v1',maximum_window_s=8.,
                maximum_reference_goal_gap_rad=2*QUANTUM)


class QualifiedHold:
    def __init__(self,before,goal):
        if not all(math.isfinite(v) for v in (before,goal)):
            raise ValueError('Invalid endpoint hold identity')
        self.before=before;self.goal=goal;self.first=None;self.previous_age=None
        self.metrics=dict(qualified_hold_ticks=0,first_qualified_age_s=None,
                          maximum_window_s=PARAMETERS['maximum_window_s'],
                          progress_history_reset=False)

    def allow(self,age,reference,actual,velocity,recent,settling):
        if not all(math.isfinite(v) for v in (age,reference,actual,velocity)) or age<0:
            raise ValueError('Invalid endpoint hold feedback')
        if self.previous_age is not None and age<=self.previous_age:
            raise ValueError('Endpoint hold time must increase')
        self.previous_age=age
        if self.first is not None and age-self.first>PARAMETERS['maximum_window_s']:
            raise ValueError('Qualified endpoint hold exceeded original8s window')
        qualified=bool(settling and abs(reference-self.goal)<=PARAMETERS['maximum_reference_goal_gap_rad']
                       and phase_result(self.before,self.goal,actual,recent,velocity)['passed'])
        if not qualified:return False
        if self.first is None:
            self.first=age;self.metrics['first_qualified_age_s']=age
        self.metrics['qualified_hold_ticks']+=1
        self.metrics['last_qualified_age_s']=age
        self.metrics['last_qualification']=phase_result(self.before,self.goal,actual,recent,velocity)
        return True
