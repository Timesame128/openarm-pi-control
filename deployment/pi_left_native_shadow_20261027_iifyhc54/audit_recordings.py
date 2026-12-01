"""CPU analysis of existing recordings only; imports no hardware APIs."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--recording',type=Path,required=True)
    p.add_argument('--geometry',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    sys.path[:0]=[str(args.root/'pi_left_adapter_20261019'),
                  str(args.root/'pi_left_libero_contract_20261020')]
    from adapter import LeftArmModel,libero_delta_target
    from registered_calibration import RegisteredCalibration
    from rolling_shadow import Chunk,RollingShadow
    model=LeftArmModel(args.geometry.read_text());cal=RegisteredCalibration()
    summary=json.loads((args.recording/'summary.json').read_text())
    rows=[];chunks=[];timing=[];examples=[]
    for receipt in summary['policy_responses']:
        if 'sequence' not in receipt:continue
        seq=receipt['sequence'];actions=np.load(args.recording/f'actions_{seq}.npy',allow_pickle=False)
        c=Chunk.from_response('recorded-bottle',receipt,actions.tolist())
        with np.load(args.recording/f'request_{seq}.npz',allow_pickle=False) as z:
            raw=z['raw_motor_rad'];state=z['model_state']
        seed=cal.arm_q(raw)
        eef=cal.policy_from_base@model.fk(seed)@cal.tcp_to_eef
        # Independent local feasibility at the recorded pose. This is NOT a
        # simulated rollout: rejected targets do not become the next real state.
        for i,action in enumerate(actions):
            desired=libero_delta_target(eef,action,attenuation=1.)
            base_target=np.linalg.inv(cal.policy_from_base)@desired@np.linalg.inv(cal.tcp_to_eef)
            solved=model.ik(base_target,seed,step_bound_rad=np.deg2rad(.25)*.05)
            rows.append(dict(sequence=seq,row=i,
                native_translation_norm_m=float(np.linalg.norm(desired[:3,3]-eef[:3,3])),
                native_rotation_norm_rad=float(np.linalg.norm(np.clip(action[3:6],-1,1)*.5)),
                bounded_ik_reached=solved['reachable_within_bounds'],
                bounded_ik_position_error_m=solved['position_error_m'],
                bounded_ik_rotation_error_rad=solved['rotation_error_rad']))
        b=RollingShadow('recorded-bottle',diagnostic_max_age_ns=600_000_000)
        b.offer(c,c.received_ns)
        trace=[b.tick(c.received_ns+i*50_000_000) for i in range(11)]
        timing.append(dict(sequence=seq,source_age_at_receipt_ms=(c.received_ns-c.observation_ns)/1e6,
                           native_rows_available_under_diagnostic_600ms=sum(r['kind']=='action_shadow' for r in trace),
                           row4_source_age_ms=(c.received_ns-c.observation_ns+200_000_000)/1e6,
                           receipt=receipt))
        chunks.append(dict(sequence=seq,raw_motor_rad=raw.tolist(),model_state=state.tolist(),actions=actions.tolist()))
        examples.extend(trace[:1])
    if not rows:raise ValueError('No archived policy chunks')
    out=dict(schema='native_policy_recording_audit_v1',hardware_control=False,actions_executed=0,
        live_images_captured=0,new_inference_requests=0,recording=str(args.recording),
        source_geometry=str(args.geometry),chunks=len(chunks),native_rows=len(rows),
        native_action_scale=1.,period_s=.05,horizon=10,
        existing_joint_speed_deg_s=.25,existing_joint_step_deg=.0125,
        local_bounded_ik_rows_reached=sum(r['bounded_ik_reached'] for r in rows),
        local_ik_scope='each native row tested independently at its archived real pose; no trajectory/collision/load acceptance',
        translation_norm_range_m=[min(r['native_translation_norm_m'] for r in rows),max(r['native_translation_norm_m'] for r in rows)],
        rotation_norm_range_rad=[min(r['native_rotation_norm_rad'] for r in rows),max(r['native_rotation_norm_rad'] for r in rows)],
        source_age_range_ms=[min(r['source_age_at_receipt_ms'] for r in timing),max(r['source_age_at_receipt_ms'] for r in timing)],
        age_limit_scope='600ms reused only as a diagnostic reference; not authorized for native hardware actions',
        timing=timing,rows=rows,chunks_numeric=chunks,shadow_examples=examples,
        whole_native_loop_hardware_validated=False,bottle_grasp_validated=False)
    with args.output.open('x') as f:json.dump(out,f,indent=2)
    print(json.dumps({k:v for k,v in out.items() if k not in ('timing','rows','chunks_numeric','shadow_examples')}))


if __name__=='__main__':main()
