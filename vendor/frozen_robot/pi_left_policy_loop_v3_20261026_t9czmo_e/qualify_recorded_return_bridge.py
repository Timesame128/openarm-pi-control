"""CPU-only qualification of the captured successful step's direct return link."""
import argparse,hashlib,json,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--prior-plan',type=Path,required=True);p.add_argument('--proposal',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from deployment_geometry import geometry,Dynamics
    from deployment_consumer import build_return_bridge
    from deployment_contract import canonical_hash,verify_return_bridge
    from mission_executor import Mission,verify_plan
    prior=json.loads(a.prior_plan.read_text());verify_plan(prior,a.prior_plan.parent.parent)
    original=json.loads(a.proposal.read_text());copy=dict(original);digest=copy.pop('proposal_sha256')
    assert canonical_hash(copy)==digest and original['plan_sha256']==prior['plan_sha256']
    a.output.mkdir(exist_ok=False);(a.output/'outbox').mkdir()
    # Derived CPU fixture only. It is never a fresh hardware proposal and never
    # reuses the old observation as current data or calls a remote model.
    fixture=dict(prior);fixture.pop('plan_sha256');fixture['source_code_sha256']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(__file__).parent.glob('*.py'))}
    fixture['plan_sha256']=canonical_hash(fixture)
    (a.output/'offline_fixture_plan.json').write_text(json.dumps(fixture,indent=2))
    session='recorded_return_software_only';predecessor=prior['staged_targets'][-2]
    context=dict(session=session,plan_sha256=fixture['plan_sha256'],source_code_sha256=fixture['source_code_sha256'],return_predecessor_raw=predecessor)
    proposal=dict(original);proposal['proposal_sha256']='captured_proposal_'+digest
    g=geometry(a.root,prior['source_plan_run']);dynamics=Dynamics(a.root,g)
    began=time.monotonic();bridge=build_return_bridge(g,dynamics,context,proposal);elapsed=time.monotonic()-began
    start=np.asarray(original['step']['goal_raw']);goal=np.asarray(predecessor)
    assert verify_return_bridge(bridge,fixture,session,proposal['proposal_sha256'],start,goal)
    (a.output/'outbox'/('return_bridge_'+str(original['sequence'])+'.json')).write_text(json.dumps(bridge))
    fake=Mission.__new__(Mission);fake.a=SimpleNamespace(output=a.output);fake.plan=fixture;fake.session=session
    fake.active_policy_proposal_sha256=proposal['proposal_sha256'];fake.stats={'policy_step':{'sequence':original['sequence']}}
    fake.desired=start.copy();fake.return_target=np.asarray(prior['return_home_raw'])
    fake.route=[np.asarray(q) for q in prior['initial_return_route']]+[np.asarray(q) for q in prior['staged_targets'][1:]]+[start.copy()]
    calls=[]
    def follow(start,goal):
        calls.append(goal.copy());fake.desired=goal.copy();fake.state={'qpos_rad':goal.tolist()}
    fake.follow=follow;fake.settle=lambda *_,**__:None;fake.return_home()
    assert fake.stats.get('return_bridge_used') and fake.stats['return_completed']
    np.testing.assert_allclose(calls[0],goal,rtol=0,atol=1e-12)
    summary=dict(passed=True,hardware_control=False,can_socket_opened=False,model_inference_requests=0,
        checkpoint_actions_executed=0,source_recorded_proposal=str(a.proposal),fixture_plan_sha256=fixture['plan_sha256'],
        source_code_sha256=fixture['source_code_sha256'],bridge_planning_ms=elapsed*1000,
        first_return_j4_deg=[float(np.rad2deg(start[3])),float(np.rad2deg(calls[0][3]))],
        old_unnecessary_anchor_j4_deg=float(np.rad2deg(prior['staged_targets'][-1][3])),
        bridge_duration_s=bridge['trajectory']['duration_s'],minimum_clearances=bridge['qualification']['continuous']['continuous_lower_bounds_m'],
        peak_model_torque_nm=bridge['qualification']['dynamics']['peak_model_torque_nm'],
        owner_route_selection_passed=True,scope='Recorded step geometry and owner routing on CPU; no second physical checkpoint or integrated hardware requalification')
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)

if __name__=='__main__':main()
