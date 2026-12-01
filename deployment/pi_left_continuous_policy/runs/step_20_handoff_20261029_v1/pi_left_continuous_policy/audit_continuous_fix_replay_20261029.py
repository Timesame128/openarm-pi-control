"""Independently decode counterfactual bytes against original feedback; no I/O."""
import argparse,json
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io,frozen_components
from observations import sha256


def audit(replay,output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    summary=json.loads((Path(replay)/'summary.json').read_text())
    trace=Path(replay)/'encoded_vectors.jsonl'
    # The replay trace name is explicit; never substitute a synthetic feedback
    # trajectory for the same command's measured historical state.
    actual=root/'runs/p2b_direct_policy_hardware_20261029_v1/runtime_events.jsonl'
    originals={r['data']['command_id']:r['data'] for r in map(json.loads,actual.read_text().splitlines()) if r['kind']=='dispatch_prepared'}
    with forbid_hardware_io() as attempts:
        m=frozen_components(root/'baseline_manifest.json');positions=[];ages=[];peaks=np.zeros(8);errors=[];ticks=0
        caps=np.rad2deg([.3*np.pi/180]*8);caps[3]=.6;caps[5]=.7
        for r in map(json.loads,trace.read_text().splitlines()):
            e=r['encoded'];sample=r['sample'];original=originals[r['original_command_id']]
            f=original['feedback'];wire=[]
            assert sample['sampled_ns']==original['sample']['sampled_ns']==e['timestamp_ns']
            assert 0<=sample['sampled_ns']-f['timestamp_ns']<=100_000_000
            if sample['source_kind']=='action_shadow':
                assert sample['sampled_ns']+100_000_000-sample['observation_ns']<=600_000_000
                ticks+=1
            trim=np.asarray(e['body_trim_rad']);assert np.all(abs(np.rad2deg(trim))<=caps+1e-10)
            assert trim[1]==trim[7]==0.
            for i,p in enumerate(e['packets']):
                lim=m['execution_core'].oa.Motor.get_limit_param(m['execution_core'].TYPES[i]);b=bytes.fromhex(p['payload_hex'])
                assert len(b)==8 and p['can_id']==i+1
                q=((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax
                v=((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax
                kp=(((b[3]&15)<<8)|b[4])*500/4095;kd=((b[5]<<4)|(b[6]>>4))*5/4095
                ff=(((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax
                nominal=kp*(q-f['qpos_rad'][i])+kd*(v-f['qvel_rad_s'][i])+ff
                assert abs(nominal)<=m['plan']['command_budget_nm'][i]+1e-9
                errors.append(abs(nominal-p['nominal_nm']));peaks[i]=max(peaks[i],abs(nominal));wire.append(q)
            positions.append(wire);ages.append(e['age_s'])
        positions=np.asarray(positions);ages=np.asarray(ages);excess=0.;speed=np.deg2rad([1,.25,1,1,1,1,1,0]);speed[7]=.025
        for i in range(1,len(ages)):
            excess=max(excess,float(np.max(abs(positions[i]-positions[:i])-speed*(ages[i]-ages[:i,None])-2*25/65535)))
        assert max(errors)<1e-10 and excess<1e-9
        assert ticks==summary['effective_policy_ticks'] and summary['passed']
        result=dict(passed=True,scope='saved feedback counterfactual encoding only',vectors=len(ages),decoded_packets=8*len(ages),
            effective_policy_ticks=ticks,maximum_nominal_decode_error_nm=max(errors),maximum_all_pairs_slew_excess_rad=excess,
            peak_decoded_nominal_nm=peaks.tolist(),original_budgets_unchanged=True,original_combined_trim_caps_unchanged=True,
            full_future_100ms_inside_original_600ms=True,recorded_times_preserved=True,hardware_io_attempts=attempts,
            real_motion_verified=False,control_frames_transmitted=0,source_sha256=sha256(__file__),
            replay_summary_sha256=sha256(Path(replay)/'summary.json'),trace_sha256=sha256(trace),original_journal_sha256=sha256(actual))
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--replay',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();audit(a.replay,a.output)
