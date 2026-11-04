import copy,unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from endpoint_tube import reduced_bounds,verify_next,certificate
from deployment_contract import canonical_hash


class EndpointTubeTests(unittest.TestCase):
    def test_self_distance_uses_two_point_bounds_static_distance_uses_one(self):
        base=dict(self_distance_m=.012,pedestal_distance_m=.018,table_height_m=.1,right_reserved_distance_m=.05)
        result=reduced_bounds(base,.002)
        self.assertAlmostEqual(result['self_distance_m'],.008)
        self.assertAlmostEqual(result['pedestal_distance_m'],.016)
        self.assertAlmostEqual(result['table_height_m'],.098)
        with self.assertRaises(ValueError):reduced_bounds(base,-.001)

    def test_large_arm_deviation_cannot_use_the_shortcut(self):
        tube=dict(anchor_raw=[0.]*8,radii_m=[1.]*8,closed_rad=0.,open_rad=1.,tube_sha256='fixture',
            baseline_lower_bounds_m=dict(self_distance_m=.012,pedestal_distance_m=.02,table_height_m=.1,right_reserved_distance_m=.1),
            required_clearances_m=dict(self_distance_m=.005,pedestal_distance_m=.005,table_height_m=.05,right_reserved_distance_m=.01))
        small=np.zeros((3,8));small[:,0]=[0.,.001,.002]
        with patch('endpoint_tube.validate',return_value=tube):
            proof=certificate(None,{'positions':small},tube,None,None);self.assertTrue(proof['passed'])
            large=small.copy();large[-1,0]=.004
            self.assertIsNone(certificate(None,{'positions':large},tube,None,None))

    def test_new_cycle_tube_must_match_session_proposal_and_reference_even_if_rehashed(self):
        plan=dict(plan_sha256='plan',source_code_sha256={'control':'hash'});goal=np.zeros(8)
        record=dict(scope='post_policy_endpoint_tube',session='session',plan_sha256='plan',source_code_sha256=plan['source_code_sha256'],
            proposal_sha256='proposal',anchor_raw=goal.tolist(),endpoint_tube={'anchor_raw':goal.tolist()})
        def sign(value):value.pop('record_sha256',None);value['record_sha256']=canonical_hash(value)
        sign(record)
        with patch('endpoint_tube.validate',return_value=record['endpoint_tube']):
            self.assertEqual(verify_next(None,record,plan,'session','proposal',goal,None,None),record['endpoint_tube'])
            for field,value in [('session','old'),('proposal_sha256','old'),('anchor_raw',[.001]*8)]:
                changed=copy.deepcopy(record);changed[field]=value;sign(changed)
                with self.assertRaises(ValueError):verify_next(None,changed,plan,'session','proposal',goal,None,None)
