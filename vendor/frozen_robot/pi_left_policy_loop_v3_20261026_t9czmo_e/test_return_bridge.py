"""Return routing/identity tests using computed trajectories; no CAN or inference."""
import copy,json,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from deployment_contract import canonical_hash,verify_return_bridge
from deployment_geometry import reviewed_path,trajectory_record
from mission_executor import Mission
from live_observation import policy_response_check

class ReturnBridgeTests(unittest.TestCase):
    def setUp(self):
        self.anchor=np.zeros(8);self.anchor[3]=np.deg2rad(35.)
        self.start=self.anchor.copy();self.start[3]=np.deg2rad(34.79)
        self.goal=self.anchor.copy();self.goal[3]=np.deg2rad(32.28)
        self.plan=dict(plan_sha256='fixture_plan',source_code_sha256={'fixture':'hash'})
        path,_=reviewed_path([self.start,self.goal],40.)
        self.record=dict(scope='post_policy_direct_return',session='fixture',plan_sha256='fixture_plan',
            source_code_sha256=self.plan['source_code_sha256'],proposal_sha256='fixture_proposal',
            start_raw=self.start.tolist(),goal_raw=self.goal.tolist(),trajectory=trajectory_record(path),
            qualification={'passed':True,'continuous':{'passed':True},'dynamics':{'passed':True}})
        self.sign(self.record)
    def sign(self,value):
        value.pop('return_bridge_sha256',None);value['return_bridge_sha256']=canonical_hash(value)
    def verify(self,value):
        return verify_return_bridge(value,self.plan,'fixture','fixture_proposal',self.start,self.goal)
    def test_bridge_accepts_direct_route_and_rejects_changed_identity_even_if_rehashed(self):
        self.assertTrue(self.verify(self.record))
        for key,value in [('session','other'),('plan_sha256','other'),('proposal_sha256','other'),('source_code_sha256',{})]:
            changed=copy.deepcopy(self.record);changed[key]=value;self.sign(changed)
            with self.assertRaises(ValueError):self.verify(changed)
        changed=copy.deepcopy(self.record);changed['goal_raw'][3]+=.01
        with self.assertRaises(ValueError):self.verify(changed)
    def test_bridge_rejects_unqualified_or_nonmonotone_or_faster_routes(self):
        changed=copy.deepcopy(self.record);changed['qualification']['continuous']['passed']=False;self.sign(changed)
        with self.assertRaises(ValueError):self.verify(changed)
        changed=copy.deepcopy(self.record);changed['trajectory']['positions'][1][3]=self.start[3]+.01;self.sign(changed)
        with self.assertRaises(ValueError):self.verify(changed)
        changed=copy.deepcopy(self.record);changed['trajectory']['analytic_peak_velocity_rad_s'][3]=np.deg2rad(.251);self.sign(changed)
        with self.assertRaises(ValueError):self.verify(changed)
    def test_owner_skips_tiny_anchor_reversal_only_with_matching_qualified_bridge(self):
        for valid in (True,False):
            with tempfile.TemporaryDirectory() as directory:
                p=Path(directory);(p/'outbox').mkdir()
                record=copy.deepcopy(self.record)
                if not valid:record['session']='other';self.sign(record)
                (p/'outbox/return_bridge_98.json').write_text(json.dumps(record))
                fake=Mission.__new__(Mission);fake.a=SimpleNamespace(output=p);fake.plan=self.plan;fake.session='fixture'
                fake.active_policy_proposal_sha256='fixture_proposal';fake.stats={'policy_step':{'sequence':98}}
                home=np.zeros(8);fake.return_target=home;fake.desired=self.start.copy()
                fake.route=[home,self.goal.copy(),self.anchor.copy(),self.start.copy()];calls=[]
                def follow(start,goal):
                    calls.append(goal.copy());fake.desired=goal.copy();fake.state={'qpos_rad':goal.tolist()}
                fake.follow=follow;fake.settle=lambda *_,**__:None
                fake.return_home()
                np.testing.assert_array_equal(calls[0],self.goal if valid else self.anchor)
                self.assertEqual(bool(fake.stats.get('return_bridge_used')),valid)
                self.assertTrue(fake.stats['return_completed'])
    def test_supervised_single_response_is_not_the_legacy_latency_benchmark(self):
        stats=dict(observations=50,policy_responses=[{'shape':[10,7],'finite':True}])
        self.assertTrue(policy_response_check(stats,True));self.assertFalse(policy_response_check(stats,False))
        stats['policy_responses'][0]['finite']=False;self.assertFalse(policy_response_check(stats,True))

if __name__=='__main__':unittest.main()
