"""Check the effective adapter against saved real feedback; no hardware API."""
import hashlib
import json
from pathlib import Path
import numpy as np

from registered_calibration import RegisteredCalibration
from adapter import LeftArmModel

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent


def read(p):return json.loads(p.read_text())


def main():
    model=LeftArmModel.load()
    cal=RegisteredCalibration()
    record_path=ROOT/'pi_left_calibration_20261019/sessions/20261020T150902Z_92380fa3/measurement.json'
    record=read(record_path)
    state,info=cal.state(model,record['motor_median_rad'])
    data=read(HERE/'task_tool_gripper_calibration.json')
    source=ROOT/'pi_left_calibration_20261019/src/openarm_gripper_measurement/src/gripper_node.cpp'
    original_hash=read(HERE/'provenance/source_hash.json')['sha256']
    checks=dict(
        software_frame_checks_passed=read(HERE/'frame_checks.json')['passed'],
        bounded_mapping_checks_passed=read(HERE/'mapping_checks.json')['passed'],
        finite_eight_dimensional_state=state.shape==(8,) and bool(np.isfinite(state).all()),
        final_measured_open_maps_to_full_panda_proxy=bool(np.allclose(state[6:],[.04,-.04])),
        joint_zero_and_direction_retained=data['arm_zero_and_direction_verified'] is True,
        arm_motor_roundtrip_consistent=bool(np.allclose(cal.raw_q(cal.arm_q(record['motor_median_rad'])),record['motor_median_rad'][:7])),
        frame_pending_resolved='policy_world_and_tool_frame_alignment' not in cal.pending,
        task_origin_not_confused_with_virtual_world=bool(np.isclose(data['policy_from_arm_base_matrix'][2][3],1.574)),
        real_tcp_about_102mm_above_table=bool(np.isclose(state[2]-.9,.1021124620419717,atol=1e-8)),
        precision_uncertainty_retained='gripper_metric_precision_unverified' in cal.pending,
        target_environment_version_still_requires_check='checkpoint_environment_registration_version_check' in cal.pending,
        official_model_matches_final_measurement=model.urdf_sha256==record['urdf_sha256'],
        original_commissioned_node_unchanged=hashlib.sha256(source.read_text().encode()).hexdigest()==original_hash,
        learned_policy_execution_disabled=info['execution_eligible'] is False,
    )
    try:RegisteredCalibration(diagnostic=False)
    except ValueError:checks['precision_deployment_strict_gate_still_rejects']=True
    else:checks['precision_deployment_strict_gate_still_rejects']=False
    if not all(checks.values()):raise ValueError(checks)
    report=dict(passed=True,checks=checks,recorded_measurement=str(record_path),state=state.tolist(),
                state_metadata=info,pending=cal.pending,hardware_commands_issued=False,
                model_inference_performed=False,model_actions_executed=0,execution_eligible=False)
    files=['task_tool_gripper_calibration.json','gripper_fullstroke.json','registered_calibration.py',
           'gripper_mapping.py','shadow_registered.py','run_registered_shadow.sh']
    manifest=dict(schema='openarm_left_registered_profile_manifest_v1',
                  effective_calibration=str(HERE/'task_tool_gripper_calibration.json'),
                  effective_readonly_entry=str(HERE/'run_registered_shadow.sh'),
                  files={name:hashlib.sha256((HERE/name).read_bytes()).hexdigest() for name in files},
                  joint_mapping_ready=True,task_tool_registration_ready=True,
                  full_usable_gripper_execution_mapping_ready=True,physical_width_precision_verified=False,
                  execution_eligible=False,autodl_started=False)
    for name,obj in [('activation_check.json',report),('ACTIVE_PROFILE.json',manifest)]:
        with (HERE/name).open('x') as f:json.dump(obj,f,indent=2)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
