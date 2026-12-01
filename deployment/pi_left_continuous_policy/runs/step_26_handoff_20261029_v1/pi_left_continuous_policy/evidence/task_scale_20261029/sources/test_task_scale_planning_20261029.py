"""Only new offline scope/geometry behavior; never constructs a CAN device."""
import copy
import unittest
import numpy as np

from runtime_scope import DEG
from task_scale_planner_20261029 import OfflineTaskScope, config_for
from task_scene_refresh_20261029 import refreshed_vertices


class TaskPlanningTests(unittest.TestCase):
    def original(self):
        return dict(start_raw=[0.] * 8, scope_sha256='a' * 64,
                    reference_speed_choice_deg_s=.25, reference_speed_rad_s=[.25 * DEG] * 7,
                    reference_acceleration_rad_s2=[DEG] * 7, reference_envelope_rad=[.5 * DEG] * 7,
                    wire_speed_rad_s=[DEG, .25 * DEG, DEG, DEG, DEG, DEG, DEG, .025],
                    following_governor=dict(axes=[True, False, True, True, True, True, True],
                                            pause_rad=.1 * DEG, resume_rad=.05 * DEG))

    def test_scope_records_actual_candidate_without_modifying_source(self):
        original = self.original(); saved = copy.deepcopy(original)
        s = OfflineTaskScope(original, speed_deg_s=.5, envelope_deg=2.)
        self.assertEqual(original, saved)
        self.assertEqual(s.value['reference_envelope_rad'][0], 2 * DEG)
        self.assertEqual(s.value['reference_speed_choice_deg_s'], .5)
        self.assertFalse(s.value['native_loadable'])
        self.assertFalse(hasattr(s, 'require_native_binding'))

    def test_j2_bounds_use_original_anchor(self):
        s = OfflineTaskScope(self.original(), speed_deg_s=.25, envelope_deg=2.)
        s.anchor_j2(.001)
        self.assertAlmostEqual(s.lower[1], .001 - .25 * DEG)
        self.assertAlmostEqual(s.upper[1], .001 + .25 * DEG)
        self.assertEqual(config_for(s).cumulative_rad[1], .25 * DEG)

    def test_no_speed_beyond_existing_wire_limit(self):
        v = self.original(); v['wire_speed_rad_s'][0] = .5 * DEG
        with self.assertRaises(ValueError):OfflineTaskScope(v, speed_deg_s=1., envelope_deg=2.)

    def test_geometry_keeps_original_and_raises_top_only(self):
        p = np.array([[x, y, z] for x in [.2, 1.5] for y in [-1.5, 1.5] for z in [-.724, -.515]])
        b = np.array([[x, y, z] for x in [.20, .30] for y in [.1, .2] for z in [-.559, -.339]])
        oldp, oldb = p.copy(), b.copy(); newp, newb = refreshed_vertices(p, b)
        np.testing.assert_array_equal(p, oldp); np.testing.assert_array_equal(b, oldb)
        self.assertAlmostEqual(newp[:, 2].max(), -.475)
        self.assertAlmostEqual(newp[:, 2].min(), p[:, 2].min())
        self.assertLess(newp[:, 0].min(), p[:, 0].min())
        self.assertLess(newb[:, 0].min(), b[:, 0].min())
        self.assertGreater(newb[:, 0].max(), b[:, 0].max())

    def test_unknown_mesh_is_rejected(self):
        with self.assertRaises(ValueError):refreshed_vertices(np.zeros((7, 3)), np.zeros((8, 3)))

    def test_proposed_episode_time_budget_has_return_margin(self):
        # Original startup deadline, proposed policy, worst J2 brake, the
        # maximum 2deg quintic return, and original maximum settle.
        total = 12. + 15. + 1. + 1.875 * 2. / .25 + 10.
        self.assertEqual(total, 53.)
        self.assertLess(total, 60.)


if __name__ == '__main__':unittest.main(verbosity=2)
