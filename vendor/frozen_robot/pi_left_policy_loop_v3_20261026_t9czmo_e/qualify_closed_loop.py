"""Recorded-action CPU replay for rolling bounds and all direct exit paths.

Archived predictions are numerical fixtures, never live proposals or actuation.
"""
import argparse,json,sys,time
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--recorded-proposal',type=Path,required=True)
    p.add_argument('--actions',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from deployment_geometry import geometry,Dynamics
    from deployment_consumer import build_return_bridge
    from deployment_contract import DeploymentContract,verify_return_bridge
    from mission_executor import verify_plan
    from policy_step import plan_policy_step
    from closed_loop_contract import envelope_ok
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    a.output.mkdir(exist_ok=False);g=geometry(a.root,plan['source_plan_run']);dynamics=Dynamics(a.root,g)
    contract=DeploymentContract(**plan['contract']);anchor=np.asarray(plan['staged_targets'][-1]);current=anchor.copy()
    recorded=json.loads(a.recorded_proposal.read_text());actions=np.load(a.actions,allow_pickle=False)
    assert actions.shape==(10,7) and np.isfinite(actions).all()
    # First independently requalify the previously measured real endpoint.
    context=dict(session='recorded_cpu_fixture',plan_sha256=plan['plan_sha256'],source_code_sha256=plan['source_code_sha256'],
        return_predecessor_raw=plan['staged_targets'][-2])
    captured=dict(recorded,proposal_sha256='recorded_fixture_only')
    bridge=build_return_bridge(g,dynamics,context,captured)
    verify_return_bridge(bridge,plan,context['session'],captured['proposal_sha256'],captured['step']['goal_raw'],context['return_predecessor_raw'])
    # Smaller copies give three distinct numerical cycles without requiring
    # arbitrary archived actions to remain reachable at the half-degree edge.
    fixture_actions=actions.copy();fixture_actions[:,:6]*=.20
    cycles=[]
    for cycle in range(3):
        began=time.monotonic()
        step=plan_policy_step(g,dynamics,current,current,fixture_actions,contract,anchor_raw=anchor)
        if not step['passed']:raise ValueError('Bounded numeric fixture rejected: '+json.dumps(step))
        goal=np.asarray(step['goal_raw']);assert envelope_ok(plan,goal,contract)
        proposal=dict(step=step,proposal_sha256=f'cpu_cycle_{cycle}')
        result=build_return_bridge(g,dynamics,context,proposal)
        verify_return_bridge(result,plan,context['session'],proposal['proposal_sha256'],goal,context['return_predecessor_raw'])
        cycles.append(dict(cycle=cycle+1,scale=step['arm_action_scale'],start_raw=current.tolist(),goal_raw=goal.tolist(),
            cumulative_arm_deg=float(np.rad2deg(np.max(np.abs(goal[:7]-anchor[:7])))),
            prefix=step['qualification'],direct_return=result['qualification'],cpu_ms=(time.monotonic()-began)*1000))
        current=goal
    summary=dict(passed=True,hardware_control=False,can_socket_opened=False,checkpoint_actions_executed=0,
        model_inference_requests=0,source_recorded_proposal=str(a.recorded_proposal),source_actions=str(a.actions),
        plan_sha256=plan['plan_sha256'],recorded_direct_return=bridge['qualification'],cycles=cycles,
        scope='CPU geometry/load replay with 20-percent copies of archived numeric deltas; not live feedback or task success')
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)

if __name__=='__main__':main()
