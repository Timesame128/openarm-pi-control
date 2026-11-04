"""Profile only saved/synthetic CPU planning; never creates fresh sensor stamps."""
import argparse,cProfile,io,json,pstats,signal,sys,time
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--runtime',type=Path,required=True);p.add_argument('--plan-run',type=Path,required=True)
    p.add_argument('--recording-run',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(exist_ok=False)
    sys.path.insert(0,str(a.runtime))
    from proposal_gate import ProposalConsumer
    consumer=ProposalConsumer(a.root,a.plan_run)
    from offline_adapter import plan_chunk
    with np.load(a.plan_run/'initialization_trajectory.npz',allow_pickle=False) as z:synthetic=z['positions'][-1].copy()
    recording=next(f for f in sorted(a.recording_run.glob('request_*.npz')) if (a.recording_run/(f.stem.replace('request_','actions_')+'.npy')).exists())
    with np.load(recording,allow_pickle=False) as z:raw=z['raw_motor_rad'].copy()
    actions=np.load(a.recording_run/(recording.stem.replace('request_','actions_')+'.npy'),allow_pickle=False)
    reports=[]
    for name,state,chunk in [('synthetic_zero_at_candidate',synthetic,np.zeros((10,7))),('saved_checkpoint_chunk',raw,actions)]:
        profile=cProfile.Profile();start=time.perf_counter()
        signal.signal(signal.SIGALRM,lambda *_: (_ for _ in ()).throw(TimeoutError('25-second CPU profiling cap')))
        result=None;error=None;signal.alarm(25)
        try:
            profile.enable();result=plan_chunk(consumer.geometry,state,chunk,consumer.limits)
        except TimeoutError as exc:error=str(exc)
        finally:profile.disable();signal.alarm(0)
        elapsed=(time.perf_counter()-start)*1000
        buf=io.StringIO();pstats.Stats(profile,stream=buf).sort_stats('cumtime').print_stats(15)
        (a.output/(name+'.profile.txt')).write_text(buf.getvalue())
        row=dict(case=name,planning_ms=elapsed,error=error,offline_checks_passed=None if result is None else result['offline_checks_passed'],rejection_reason=None if result is None else result['rejection_reason'],hardware_control=False,actions_executed=0,execution_eligible=False,original_timestamps_refreshed=False)
        reports.append(row);print(json.dumps(row));print(buf.getvalue())
    (a.output/'summary.json').write_text(json.dumps(reports,indent=2))
if __name__=='__main__':main()

