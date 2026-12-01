import copy,unittest
from stationary_can_check import SCOPE,validate_stationary_plan,validate_authorization
from execution_core import actuator_profile

class StationaryCANTests(unittest.TestCase):
    def plan(self):
        budget,stop=actuator_profile('supervised_j4_3p5nm_v1');q=[0]*8
        return dict(diagnostic_scope=SCOPE,maximum_policy_steps=0,actuator_profile='supervised_j4_3p5nm_v1',
            command_budget_nm=budget.tolist(),feedback_stop_nm=stop.tolist(),home_raw=q,staged_targets=[q,q],
            initial_return_route=[q],return_home_raw=q,diagnostic_duration_s=120,plan_sha256='reviewed')
    def test_rejects_new_reference_pose_or_policy_actions(self):
        p=self.plan();validate_stationary_plan(p)
        changed=copy.deepcopy(p);changed['staged_targets'][-1]=[0,0,0,.01,0,0,0,0]
        with self.assertRaisesRegex(ValueError,'change'):validate_stationary_plan(changed)
        p['maximum_policy_steps']=1
        with self.assertRaisesRegex(ValueError,'no policy'):validate_stationary_plan(p)
    def test_prior_full_mission_authorization_does_not_authorize_stationary_check(self):
        p=self.plan();auth=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,plan_sha256='reviewed',expires_at_unix=200)
        with self.assertRaisesRegex(ValueError,'Fresh'):validate_authorization(auth,p,100)
        auth['diagnostic_scope']=SCOPE;validate_authorization(auth,p,100)
        auth['expires_at_unix']=99
        with self.assertRaisesRegex(ValueError,'Fresh'):validate_authorization(auth,p,100)

if __name__=='__main__':unittest.main()
