"""Read-only P1c audit: original observations/rows -> actual audited SDK bytes.

Runs after the owner has closed. No device constructors or inference calls.
The hash chains detect inconsistent saved files; they are not signatures.
"""
import argparse,json,traceback
from collections import Counter
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io,frozen_components
from execution_journal import verify_journal
from observations import read_published,sha256
from policy_limits import POLICY_MAX_AGE_NS
from runtime_scope import RuntimeScope,canonical
from task_configuration import load_runtime_scope


def read_events(path):return [json.loads(s) for s in path.read_text().splitlines()]


def audit(preparation,run,output,*,allow_incomplete_return=False,document_tracking_shortfall=False):
    run=Path(run);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,auditor_opens_CAN=False,auditor_performs_inference=False,error=None)
    try:
        with forbid_hardware_io() as attempts:
            p=json.loads(Path(preparation).read_text());claim=p.pop('preparation_sha256');assert canonical(p)==claim
            for name,h in p['source_sha256'].items():
                assert sha256(Path(__file__).parent/name)==h,name
                assert sha256(Path(preparation).parent/'sources'/name)==h,name
            for path,h in p['external_source_sha256'].items():assert sha256(path)==h,path
            assert sha256(p['pose_state'])==p['pose_sha256']
            plan=dict(p['plan']);assert canonical({k:v for k,v in plan.items() if k!='plan_sha256'})==plan['plan_sha256']
            modules=frozen_components(p['manifest']);scope=load_runtime_scope(p['scope'],modules)
            report=json.loads((run/'summary.json').read_text());o=report['owner'];pipe=report['pipeline'];native=report['hardware_control']
            incomplete=allow_incomplete_return and report['error']=="ValueError('Scoped return lacks stable measured arrival')"
            shortfall=document_tracking_shortfall and report.get('software_and_return_passed') and o['return_completed'] and not o['fault'] and not report['error'] and not report['passed']
            assert o['disabled_confirmed'] and (incomplete or shortfall or (report['passed'] and o['return_completed'] and not o['fault'] and not report['error']))
            assert not report['input_error'] and not pipe['fault'] and not pipe['close_errors']
            assert report['preparation_sha256']==claim and report['plan_sha256']==plan['plan_sha256']
            supported=p['contract']['intent_mode'] in ('supported_bottle','pick_bottle')
            assert report['right_arm_read'] is False and report['right_arm_commanded'] is False and report['scene_contact_authorized'] is supported
            if supported:assert report['grasp_flow']['completed'] and report['grasp_flow']['gripper_reopened']
            assert pipe['ordinary_CAN_readers_opened_by_pipeline']==0 and pipe['source_is_synthetic'] is not native
            journals={key:verify_journal(run/path) for key,path in [('owner','runtime_events.jsonl'),('pipeline','pipeline/pipeline_events.jsonl')]}
            ev=read_events(run/'runtime_events.jsonl');pe=read_events(run/'pipeline/pipeline_events.jsonl')
            states={}
            for e in ev:
                s=e['data'].get('feedback')
                if s is not None:states[s['timestamp_ns']]=s
            obs={};source_ages=[]
            for f in sorted((run/'pipeline/observations').glob('observation_*.json')):
                meta=json.loads(f.read_text());ob=read_published(f);obs[ob.sequence]=ob
                assert ob.session==o['session'] and ob.generation==1
                assert ob.source_mode==('owner_frame_snapshot' if native else 'synthetic_protocol_fixture')
                stamp=meta['source_timestamps_ns'][2];s=states[stamp]
                assert s['session']==o['session'] and s['generation']==1 and s['motor_status_codes']==[1]*8
                with np.load(ob.input_path,allow_pickle=False) as z:
                    np.testing.assert_array_equal(z['raw_motor_rad'],s['qpos_rad'])
                    assert all(z[k].dtype==np.uint8 for k in ('main_rgb','wrist_rgb'))
                assert ob.observation_ns==min(meta['source_timestamps_ns']) and ob.created_ns>=max(meta['source_timestamps_ns'])
            req={e['data']['request']['sequence']:e['data'] for e in pe if e['kind']=='active_request'}
            receipts={};rtts=[]
            for e in pe:
                if e['kind'] not in ('active_response','active_response_after_suspend'):continue
                d=e['data'];r=d['receipt'];seq=r['sequence'];assert seq not in receipts;receipts[seq]=d
                ob=obs[seq];q=req[seq]['request'];assert all(r[k]==v for k,v in ob.identity().items())
                assert req[seq]['payload_sha256']==ob.payload_sha256
                assert r['model_metadata']['checkpoint']=='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999' and r['model_metadata']['num_steps']==10
                assert sorted([ob.observation_ns,ob.created_ns,q['queued_ns'],r['worker_read_ns'],r['before_send_ns'],r['received_ns']])==[ob.observation_ns,ob.created_ns,q['queued_ns'],r['worker_read_ns'],r['before_send_ns'],r['received_ns']]
                actions=run/'pipeline'/f'actions_{seq}.npy';assert sha256(actions)==d['actions_sha256']
                a=np.load(actions,allow_pickle=False);assert a.shape==(10,7) and np.isfinite(a).all();np.testing.assert_array_equal(a,d['original_actions'])
                source_ages.append((r['received_ns']-ob.observation_ns)/1e6);rtts.append((r['received_ns']-r['before_send_ns'])/1e6)
            ticks=[e['data']['event'] for e in pe if e['kind']=='active_buffer_tick'];consumed=[]
            assert all(b['tick_ns']-a['tick_ns']>=50_000_000 for a,b in zip(ticks,ticks[1:]))
            for t in ticks:
                if t['kind']!='action_shadow':continue
                seq=t['sequence'];row=t['row'];ob=obs[seq];consumed.append((seq,row))
                assert t['generation']==1 and t['session']==ob.session and t['payload_sha256']==ob.payload_sha256
                assert t['observation_ns']==ob.observation_ns and 0<=t['tick_ns']-ob.observation_ns<=POLICY_MAX_AGE_NS
                np.testing.assert_array_equal(t['original_action'],receipts[seq]['original_actions'][row])
            assert len(consumed)==len(set(consumed)) and any(r>0 for _,r in consumed)
            terminal=pipe['terminal'];assert consumed==[tuple(r) for r in terminal['consumed_rows']]
            dispositions=Counter(consumed)
            for seq,rows in terminal['discarded_rows']:dispositions.update((seq,r) for r in rows)
            for key,rowskey in [('active_sequence','unused_active_rows'),('pending_sequence','unused_pending_rows')]:
                dispositions.update((terminal[key],r) for r in terminal[rowskey])
            for item in terminal['pending_handoff']:dispositions.update((item['sequence'],r) for r in item['unused_rows'])
            for e in pe:
                if e['kind']=='active_response_after_suspend':dispositions.update((e['data']['receipt']['sequence'],r) for r in range(10))
                if e['kind']=='active_response_discarded_at_suspend':dispositions.update((e['data']['identity']['sequence'],r) for r in range(10))
                if e['kind']=='active_admission' and not e['data']['admission']['accepted_to_buffer']:dispositions.update((e['data']['admission']['sequence'],r) for r in range(10))
            assert dispositions==Counter((seq,r) for seq in receipts for r in range(10)),dict(dispositions)
            prepared=[e for e in ev if e['kind']=='dispatch_prepared'];outcomes={e['data']['command_id']:e for e in ev if e['kind']=='dispatch_result'}
            positions=[];ages=[];starts=[];bursts=[];durations=[];modelcpu=[];decoded_error=0.;peaks=np.zeros(8);source_rows=[];policy_feedback=[];policy_reference=[]
            lower={k:10. for k in ('self_distance_m','pedestal_distance_m','table_height_m','right_reserved_distance_m')}
            scene_role=scope.value.get('scene_distance_role','motion_gate')
            diagnostic_keys=['pedestal_distance_m','table_height_m'] if scene_role=='diagnostic_only' else []
            enforced_keys=[k for k in lower if k not in diagnostic_keys]
            diagnostic_vectors=0
            for e in prepared:
                d=e['data'];out=outcomes[d['command_id']];z=out['data'];s=d['feedback'];sample=d['sample'];en=d['encoded'];qs=[]
                assert z['passed'] and out['parents']==[e['event_id']] and d['hardware_control']==native
                assert z['frames_submitted_to_socket' if native else 'fake_frames_accepted']==8
                if 'actual_burst_started_ns' in z:bursts.append(z['actual_burst_started_ns'])
                durations.append((z['finished_monotonic_ns']-d['control_monotonic_started_ns'])/1e6);assert durations[-1]<=100.
                if en is not None:
                    assert s['session']==o['session']==sample['session'] and sample['scope_sha256']==scope.sha256
                    assert sample['sampled_ns']==en['timestamp_ns'] and sample['sampled_ns']<=e['event_time_ns']<=sample['valid_until_ns']
                    assert 0<=e['event_time_ns']-s['timestamp_ns']<=100_000_000
                    ref=np.asarray(en['sampled_reference_raw']);assert abs(ref[7]-scope.start[7])<=p['contract']['maximum_gripper_excursion_rad']+1e-10
                    assert np.all(ref[:7]>=scope.lower-1e-10) and np.all(ref[:7]<=scope.upper+1e-10)
                    assert en['model_review']['geometry_box_certificates']==4
                    modelcpu.append(en['model_review']['cpu_ms']);starts.append(d['control_monotonic_started_ns'])
                    model=en['model_review']
                    assert model.get('scene_distance_role','motion_gate')==scene_role
                    assert model.get('enforced_clearance_keys',list(lower))==enforced_keys
                    assert model.get('diagnostic_clearance_keys',[])==diagnostic_keys
                    violations={}
                    for k,base in dict(self_distance_m=.002,pedestal_distance_m=.002,table_height_m=.034,right_reserved_distance_m=.020).items():
                        lim=base+scope.value['extra_model_clearance_m']
                        value=model['lower_bounds_m'][k];assert np.isfinite(value)
                        if k in enforced_keys:assert value>=lim
                        elif value<lim:violations[k]=dict(lower_bound_m=value,threshold_m=lim,shortfall_m=lim-value)
                        lower[k]=min(lower[k],value)
                    assert model.get('diagnostic_threshold_violations_m',{})==violations
                    diagnostic_vectors+=bool(violations)
                    t=sample.get('buffer_event',{})
                    if d['phase']=='RUNNING' and sample['source_kind']=='action_shadow':
                        policy_feedback.append(s['qpos_rad']);policy_reference.append(en['sampled_reference_raw'])
                    if t.get('kind')=='action_shadow':
                        source_rows.append((t['sequence'],t['row']));np.testing.assert_array_equal(t['original_action'],receipts[t['sequence']]['original_actions'][t['row']])
                        assert t['observation_ns']==obs[t['sequence']].observation_ns and sample['observation_generation']==1
                    ages.append(en['age_s'])
                else:ages.append(0.)
                for i,packet in enumerate(d['packets']):
                    assert packet['motor_id']==packet['can_id']==i+1;b=bytes.fromhex(packet['payload_hex']);assert len(b)==8
                    lim=modules['execution_core'].oa.Motor.get_limit_param(modules['execution_core'].TYPES[i])
                    q=((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax;v=((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax
                    kp=(((b[3]&15)<<8)|b[4])*500/4095;kd=((b[5]<<4)|(b[6]>>4))*5/4095
                    ff=(((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax
                    nominal=kp*(q-s['qpos_rad'][i])+kd*(v-s['qvel_rad_s'][i])+ff
                    assert abs(nominal)<=plan['command_budget_nm'][i]+1e-9
                    peaks[i]=max(peaks[i],abs(nominal));decoded_error=max(decoded_error,abs(nominal-packet['nominal_nm']));qs.append(q)
                    if en is None:assert kp==kd==0.
                positions.append(qs)
            assert source_rows==consumed
            positions=np.asarray(positions);ages=np.asarray(ages);excess=0.
            for i in range(1,len(ages)):
                excess=max(excess,float(np.max(np.abs(positions[i]-positions[:i])-scope.wire_speed*(ages[i]-ages[:i,None])-2*25/65535)))
            gaps=np.diff(starts)/1e6;assert gaps.min()>=50. and gaps.max()<=100. and excess<1e-9 and decoded_error<1e-10
            actual_gaps=np.diff(bursts)/1e6
            if len(actual_gaps):assert actual_gaps.min()>0 and actual_gaps.max()<=100.
            same_direction_axes=[]
            if len(policy_feedback)>1:
                actual=np.asarray(policy_feedback)-np.asarray(policy_feedback)[0];reference=np.asarray(policy_reference)-np.asarray(policy_reference)[0]
                for axis in (0,2,3,4,5,6):
                    if np.any((actual[:,axis]*reference[:,axis]>0)&(np.minimum(abs(actual[:,axis]),abs(reference[:,axis]))>=2*25/65535-1e-10)):
                        same_direction_axes.append(axis+1)
            if native:
                audit=report['native_audit'];assert not audit['unexpected'] and not audit['errors']
                assert audit['counts']['mit']==report['actual_can_frames']==8*len(prepared)
                assert audit['counts']['enable']==8 and audit['counts']['disable']==24
                assert report['native_bus_before_close']['healthy'] and report['measurable_arm_motion']
                if shortfall:assert np.max(report['maximum_tracking_error_rad'][:7])>np.deg2rad(.25)
                elif not supported:assert np.max(report['maximum_tracking_error_rad'][:7])<=np.deg2rad(.25)
                if not incomplete and not shortfall:assert same_direction_axes,'No measured motion in the direction of a changed policy reference'
            result.update(passed=True,hardware_control=native,physical_qualification_pending_operator=native and not incomplete and not shortfall,
                complete_hardware_qualification=bool(native and not incomplete and not shortfall),return_qualified=bool(o['return_completed']),
                tracking_requirement_passed=not bool(shortfall),tracking_shortfall_documented=bool(shortfall),
                measured_policy_reference_same_direction_axes=same_direction_axes,
                incomplete_return_preserved=incomplete,active_policy_subchain_audited=True,
                journals=journals,observations=len(obs),requests=len(req),responses=len(receipts),rows_accounted=len(dispositions),
                consumed_rows=len(consumed),complete_chunks_not_only_row_zero=True,original_generation=1,
                original_source_state_matched_to_owner=True,independent_decoded_packets=8*len(prepared),
                decoded_nominal_error_nm=decoded_error,maximum_all_pairs_wire_slew_excess_rad=excess,
                peak_decoded_nominal_nm=peaks.tolist(),minimum_future_brake_bounds_m=lower,
                scene_distance_role=scene_role,diagnostic_clearance_keys=diagnostic_keys,
                diagnostic_threshold_violation_vectors=diagnostic_vectors,
                control_gap_ms=dict(minimum=float(gaps.min()),maximum=float(gaps.max())),
                actual_burst_gap_ms=dict(minimum=float(actual_gaps.min()),maximum=float(actual_gaps.max())) if len(actual_gaps) else None,
                cycle_ms=dict(p99=float(np.percentile(durations,99)),maximum=max(durations)),model_review_max_ms=max(modelcpu),
                inference_RTT_ms=dict(mean=float(np.mean(rtts)),maximum=max(rtts)),source_to_response_ms=dict(mean=float(np.mean(source_ages)),maximum=max(source_ages)),
                preparation_sha256=claim,run_summary_sha256=sha256(run/'summary.json'),auditor_sha256=sha256(__file__),hardware_io_attempts=attempts,
                audited_input_sha256={str(f):sha256(f) for f in [Path(preparation),run/'runtime_events.jsonl',run/'pipeline/pipeline_events.jsonl']})
    except Exception as exc:result.update(error=repr(exc),traceback=traceback.format_exc())
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--preparation',required=True);parser.add_argument('--run',required=True);parser.add_argument('--output',required=True)
    parser.add_argument('--allow-incomplete-return',action='store_true')
    parser.add_argument('--document-tracking-shortfall',action='store_true',help='Audit existing data only; keep physical qualification FALSE')
    args=parser.parse_args();result=audit(args.preparation,args.run,args.output,allow_incomplete_return=args.allow_incomplete_return,document_tracking_shortfall=args.document_tracking_shortfall);print(json.dumps(result));raise SystemExit(0 if result['passed'] else 1)
