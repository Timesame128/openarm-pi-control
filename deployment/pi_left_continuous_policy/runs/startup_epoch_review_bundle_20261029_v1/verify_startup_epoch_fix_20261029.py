"""Persist timing-fixture A/B and new offline binding; no hardware/model I/O."""
import os
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
import argparse,json
from pathlib import Path
from observations import sha256
from test_startup_feedback_epoch import EpochCases


def verify(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    EpochCases.setUpClass()
    try:
        comparisons={}
        for variant in ('executed_decoder','repaired_disabled_epoch'):
            case=EpochCases();case.setUp()
            try:
                old_stamps=case.begin_with_recorded_old_frames();epoch=case.d.state_barrier_ns
                if variant=='executed_decoder':
                    decoder=case.original(case.d.backend.reader,clock_ns=lambda:case.now,monotonic=lambda:case.mono)
                    try:decoder.latest();raise AssertionError('Original failure was not reproduced')
                    except ValueError as exc:
                        assert 'Local feedback expired' in str(exc)
                        row=dict(expired_as_recorded=True,error=str(exc))
                else:
                    state=case.d.snapshot('e')
                    assert min(state['axis_timestamp_ns'])>=epoch and state['motor_status_codes']==[0]*8
                    assert case.d.feedback.disabled_epoch_ns is None
                    row=dict(passed=True,new_axis_stamps_ns=state['axis_timestamp_ns'],
                        wait_ms=(case.now-epoch)/1e6,discarded_old_samples=case.d.feedback.metrics['discarded_pre_epoch_samples'],
                        all_eight_fresh_and_disabled=True,filter_closed_after_acceptance=True)
                assert case.d.actual_frames==case.d.enable_calls==case.d.disable_calls==0
                assert case.d.backend.control==[] and not case.d.backend.enabled
                comparisons[variant]=dict(row,epoch_ns=epoch,old_kernel_stamps_ns=old_stamps,
                    kernel_timestamps_rewritten=False,fake_transport_only=True)
            finally:case.doCleanups()
        from active_runtime import prepare_active_runtime,load_preparation
        previous=root/'runs/continuous_fix_hardware_preparation_20261029_v1/preparation.json'
        try:load_preparation(previous);raise AssertionError('Old binding must reject changed source')
        except ValueError as exc:assert 'Prepared program changed: native_can.py' in str(exc)
        prep=prepare_active_runtime(root/'baseline_manifest.json',root/'runs/p1_review_20261028_v4',
            root/'runs/continuous_fix_post_attempt_readonly_20261029_v1/summary.json',out/'offline_preparation')
        load_preparation(out/'offline_preparation/preparation.json')
        assert not prep['hardware_authorized'] and not EpochCases.attempts
        report=dict(passed=True,scope='CPU timing fixture plus historical disabled pose binding only',
            derived_from_saved_axis_ages_not_raw_frame_capture=True,comparisons=comparisons,
            original_active_feedback_limit_ms=100,original_receive_frame_bound=64,
            original_handshake_deadline_ms=250,old_program_binding_rejected=True,
            offline_preparation_sha256=prep['preparation_sha256'],hardware_authorized=False,
            pose_is_historical_not_current=True,physical_following_verified=False,
            can_opened=False,camera_opened=False,new_inference_requests=0,enable_frames=0,mit_frames=0,
            hardware_io_attempts=EpochCases.attempts,
            executed_summary_sha256=sha256(root/'runs/continuous_fix_hardware_20261029_v1/summary.json'),
            frozen_native_feedback_sha256=sha256(EpochCases.modules['source']/'native_feedback.py'),
            source_sha256={n:sha256(root/n) for n in ['native_can.py','runtime_owner.py','native_watchdog.py',
                'test_startup_feedback_epoch.py','verify_startup_epoch_fix_20261029.py']})
    finally:EpochCases.tearDownClass()
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();verify(a.output)
