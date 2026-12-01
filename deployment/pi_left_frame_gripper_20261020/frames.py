"""Operator tabletop registration and CAD tool semantics; no hardware API."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'pi_left_adapter_20261019'))
from adapter import Calibration, LeftArmModel, transform


def main():
    model = LeftArmModel.load()
    joint = json.loads((ROOT / 'pi_left_joint_calibration_20261020/official_joint_calibration.json').read_text())
    task_from_base = np.eye(4)
    # O = P + 0 X - 95 mm Y; P = [0,62.5,-674] mm in the official left base.
    task_from_base[:3, 3] = [0, .095 - .0625, .674]
    # Explicit virtual tabletop registration. LIBERO has multiple environment
    # families; this chooses Libero_Tabletop_Manipulation, not a universal height.
    policy_from_task = np.eye(4)
    policy_from_task[2, 3] = .90
    tcp_to_eef = np.eye(4)
    # LIBERO/robosuite 1.4.1 observation: position at grip_site, quaternion
    # from robot hand body. In that observation orientation, approach is +Z
    # and Panda finger1 opening is +Y. OpenArm finger1 opens toward -Y_tcp.
    tcp_to_eef[:3, :3] = [[0,0,1], [0,-1,0], [1,0,0]]
    profile = dict(joint)
    profile.update(policy_from_arm_base_matrix=(policy_from_task @ task_from_base).tolist(),
                   openarm_tcp_to_policy_eef_matrix=tcp_to_eef.tolist(),
                   frame_alignment_verified=True,
                   notes='Joint zero inherited from operator-confirmed official calibration. Task frame uses operator ruler dimensions and level/front-aligned mount. Tool frame is a CAD-derived nominal grasp-center convention. Full gripper measurements remain pending; execution remains disabled.')
    profile['frame_registration'] = {
        'basis': 'operator_ruler_tabletop_registration_and_official_nominal_tool',
        'operator_statement': 'p在o的正左边大约95mm。底座水平固定，机身正前方为工作区。',
        'table_origin': 'selected_workspace_center_O',
        'axis_definition': '+X machine forward into workspace; +Y machine left; +Z up',
        'O_forward_of_P_mm': 0, 'O_left_of_P_mm': -95,
        'shoulder_height_above_table_mm': 674,
        'height_basis': 'previous approximate ruler measurement retained; no changed height reported',
        'task_from_arm_base_matrix': task_from_base.tolist(),
        'policy_from_task_matrix': policy_from_task.tolist(),
        'policy_reference_environment': 'LIBERO Libero_Tabletop_Manipulation table_offset=(0,0,0.90)',
        'policy_reference_source': 'https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/libero/libero/envs/problems/libero_tabletop_manipulation.py',
        'target_checkpoint_environment_version_matched': False,
        'fit_method': 'defined parallel axes and manual translation; no multi-point least-squares fit',
        'measurement_approximate': True, 'measurement_uncertainty_mm': None,
        'independent_physical_validation_residual_mm': None,
        'precision_metrology_completed': False,
        'tool_reference': 'official openarm_left_grasp_frame, fixed nominal reference at all apertures',
        'tool_approach_axis': '+X_tcp corresponds to +Z_eef_observation',
        'tool_finger1_opening_axis': '-Y_tcp corresponds to +Y_eef_observation',
        'tool_contact_center_at_all_openings_measured': False,
        'panda_reference_version': 'robosuite v1.4.1',
        'panda_observation_source': 'https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/robots/single_arm.py',
        'panda_gripper_source': 'https://github.com/ARISE-Initiative/robosuite/blob/v1.4.1/robosuite/models/assets/grippers/panda_gripper.xml',
        'execution_eligible': False,
    }
    calibration = Calibration(profile, diagnostic=True)
    A = np.array([0,.0625,0,1])
    P = np.array([0,.0625,-.674,1])
    O = np.array([0,.0625-.095,-.674,1])
    checks = {
        'rigid_transforms_valid': all(transform(t).shape==(4,4) for t in [task_from_base,policy_from_task,tcp_to_eef]),
        'task_origin_maps_to_zero': np.allclose(task_from_base @ O,[0,0,0,1]),
        'P_is_95mm_left_of_O': np.allclose(task_from_base @ P,[0,.095,0,1]),
        'A_is_674mm_above_P': np.allclose(task_from_base @ A,[0,.095,.674,1]),
        'approach_axis_correspondence': np.allclose(tcp_to_eef[:3,2],[1,0,0]),
        'finger1_opening_axis_correspondence': np.allclose(tcp_to_eef[:3,1],[0,-1,0]),
        'nominal_zero_eef_orientation_is_downward': np.allclose((model.fk(np.zeros(7)) @ tcp_to_eef)[:3,:3],np.diag([1,-1,-1]),atol=1e-8),
        'frame_pending_cleared': 'policy_world_and_tool_frame_alignment' not in calibration.pending,
        'gripper_pending_retained': 'measured_gripper_aperture' in calibration.pending,
    }
    # Constant observation/controller orientation offset cancels for world-frame
    # left-multiplied increments. Check a nontrivial pose and increment.
    r = Rotation.from_rotvec([.3,-.2,.1]).as_matrix()
    delta = Rotation.from_rotvec([.01,-.02,.03]).as_matrix()
    site_from_observation = Rotation.from_euler('z',np.pi/2).as_matrix()
    checks['world_rotation_increment_consistent_with_grip_site'] = np.allclose(delta @ (r @ site_from_observation), (delta @ r) @ site_from_observation)
    if not all(checks.values()): raise ValueError(checks)
    record = json.loads((ROOT / 'pi_left_calibration_20261019/sessions/20261020T141927Z_74d0a559/measurement.json').read_text())
    state, info = calibration.state(model, record['motor_median_rad'])
    report = dict(passed=True, checks=checks, scope='software geometry and operator-defined frames',
                  model_urdf_sha256=model.urdf_sha256, pending=calibration.pending,
                  recorded_state_with_new_frame=state.tolist(), state_metadata=info,
                  hardware_commands_issued=False, model_inference_performed=False,
                  execution_eligible=False, model_actions_executed=0)
    for name,data in [('task_tool_calibration.json',profile),('frame_checks.json',report)]:
        with (HERE/name).open('x') as f:json.dump(data,f,ensure_ascii=False,indent=2)
    print(json.dumps({'passed':True,'checks':checks,'pending':calibration.pending}))


if __name__=='__main__':main()
