"""Memory-only integration of real Mission.tick; no CAN constructor/socket."""
import argparse,json,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from supported_executor import SupportedMission
from contact_control import BottleContact
from joint2_control import Joint2Driver

p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);a=p.parse_args()
source=a.source;root=source.parent;plan=json.loads((source/'qualification/plan.json').read_text())
m=SupportedMission(SimpleNamespace(root=root,output=source/'memory_fixture_only',authorization_data={'expires_at_unix':10**12}),plan)
goal=np.array(plan['staged_targets'][-1]);goal[7]=m.g.gripper.motor_for_aperture(.090)
m.desired=goal.copy();m.last_wire=goal.copy();m.last_nominal_nm=np.zeros(8);m.last_ff=np.zeros(8)
m.began=0.;m.next_tick=10.;m.phase='supported_contact';m.generation=1;m.g.task_finger_contact_authorized=True
m.contact_arm_reference=goal[:7].copy();m.contact_at=9.95;m.preshape=True
m.joint2_driver=Joint2Driver(goal,plan['joint2_origin_raw'])
# This fixture begins mid-mission; all continuously updated clock histories
# must be seeded at the preceding simulated tick, not left at real startup0.
m.joint2_driver.bridge.last_age=9.95
m.stats['control_vectors']=1;m.gripper_driver.gain.previous_age=9.95;m.gripper_driver.gain.previous_kp=14.9
wall=[10.];packets=[];records=[];state={}
class Feedback:
    def latest(self):return dict(state)
    def before_control(self):pass
    def control_sent(self):pass
class Arm:
    def get_arm(self):return self
    def mit_control_one(self,index,param):packets.append(index)
    def get_bus_status(self):return {}
m.feedback=Feedback();m.reader=(Arm(),None);m.pipe=12345
m.recorder=SimpleNamespace(submit=records.append,publish_feedback=lambda x:None)
evidence=dict(target_id='red_capped_empty_bottle',session=m.session,generation=1,arms_held=True,
    target_between_fingers_verified=True,local_scene_clear_verified=True,diameter_m=.065,
    source='operator_confirmed',observed_at_ns=int(10.*1e9))
m.contact_driver=BottleContact(m.g.gripper,goal[7],evidence,int(10.*1e9),m.session,1,operator_alignment_valid_s=90.)
contact=m.g.gripper.motor_for_aperture(.065);qualified_since=None
with patch('time.monotonic',lambda:wall[0]),patch('time.time_ns',lambda:int(wall[0]*1e9)),patch('time.time',lambda:wall[0]),patch('mission_executor.os.write',lambda *x:1),patch('mission_executor.wait_for_tick',lambda *x:None):
    for i in range(1600):
        wall[0]=10.+i*.05
        q=goal.copy();q[7]=max(contact,float(m.desired[7]))
        torque=np.zeros(8);torque[7]=min(0.,float(m.last_nominal_nm[7])) if q[7]<=contact+1e-9 else 0.
        state=dict(timestamp_ns=int(wall[0]*1e9),qpos_rad=q.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=torque.tolist(),motor_status_codes=[1]*8)
        m.tick(m.desired)
        np.testing.assert_array_equal(records[-1]['desired'][:7],goal[:7])
        if m.contact_record['low_output_hold_qualified']:
            if qualified_since is None:qualified_since=wall[0]
            if wall[0]-qualified_since>=5.:break
        else:qualified_since=None
    else:raise AssertionError('Contact fixture did not complete')
result=dict(passed=True,hardware_control=False,fixture='ideal rigid65mm contact through actual Mission.tick and real SDK encoder',
    control_vectors=len(records),fake_packets=len(packets),seven_arm_references_unchanged=True,
    qualified_hold_s=wall[0]-qualified_since,final_decision=m.contact_record,maximum_nominal_nm=m.guard.peak_nominal.tolist(),
    actual_contact_friction_and_payload_validated=False)
(source/'qualification/contact_owner_memory_qualification.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
