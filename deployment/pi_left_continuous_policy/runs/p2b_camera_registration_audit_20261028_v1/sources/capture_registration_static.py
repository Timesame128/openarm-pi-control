"""One bounded RGB-D plus query-only CAN acquisition; no motor commands.

Reuse existing read-only owner in a separate process. Pair saved frames with
nearest original kernel receive stamps offline; this does not assert hardware
exposure synchronization. Static angle spread bounds the pose association.
"""
import argparse
import json
from pathlib import Path
import time
import uuid
import numpy as np
from capture_rgbd_environment import capture
from observations import sha256
from readonly_publisher import ReadonlyOwnerProcess


def run(output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    owner=ReadonlyOwnerProcess(Path(__file__).parent/'baseline_manifest.json',output/'owner','registration_static_'+uuid.uuid4().hex)
    result=dict(analysis_completed=False,hardware_control=False,motor_control_frames=0,right_arm_read=False,
        inference_requests=0,hardware_exposure_synchronization=False,error=None)
    try:
        owner.start();rgbd=capture(output/'rgbd')
        if owner.fault():raise RuntimeError(owner.fault())
        if not rgbd['passed']:raise RuntimeError('Bounded RGBD capture failed')
    except Exception as exc:result['error']=repr(exc)
    finally:
        try:state=owner.close()
        except Exception as exc:state=None;result['owner_close_error']=repr(exc)
    if state is not None and state['passed'] and result['error'] is None:
        events=[json.loads(s) for s in (output/'owner/readonly_events.jsonl').read_text().splitlines()]
        snapshots=[r['data']['feedback'] for r in events if r['kind']=='native_readonly_feedback']
        pairs=[]
        for frame in rgbd['samples']:
            # Both are host realtime sources when SDK advertises global_time.
            if frame['depth_timestamp_domain']!='timestamp_domain.global_time':raise ValueError('Camera not in global_time')
            stamp=round(frame['depth_timestamp_ms']*1e6)
            nearest=min(snapshots,key=lambda s:abs(s['timestamp_ns']-stamp))
            pairs.append(dict(frame=frame['file'],frame_sha256=frame['sha256'],camera_original_timestamp_ns=stamp,
                host_receipt_ns=frame['received_host_ns'],feedback=nearest,
                nearest_timestamp_gap_ms=abs(stamp-nearest['timestamp_ns'])/1e6))
        spread=np.asarray(state['joint_ranges_rad']);max_gap=max(p['nearest_timestamp_gap_ms'] for p in pairs)
        bounded=bool(max_gap<=100 and np.max(spread)<=2*25/65535 and state['control_frames_transmitted']==0)
        result.update(analysis_completed=True,passed=bounded,static_pose_time_association_bounded=bounded,
            frame_pairs=pairs,joint_ranges_rad=spread.tolist(),maximum_pair_gap_ms=max_gap,
            distinct_snapshots=state['distinct_snapshots'],motor_control_frames=state['control_frames_transmitted'],
            owner_summary_sha256=sha256(output/'owner/summary.json'),capture_summary_sha256=sha256(output/'rgbd/summary.json'),
            no_new_motor_qualification=True,original_timestamps_preserved=True)
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();r=run(a.output);raise SystemExit(0 if r.get('passed') else 1)
