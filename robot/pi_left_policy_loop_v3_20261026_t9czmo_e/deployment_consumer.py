"""Fresh first-action proposals for the separate, exclusive CAN owner."""
from pathlib import Path
import json,time
import numpy as np
from deployment_contract import DeploymentContract,canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from policy_step import plan_policy_step

def build_return_bridge(g,dynamics,context,proposal):
    from gripper_execution import execution_profile
    profile=execution_profile(context)
    start=proposal['step']['goal_raw'];goal=context['return_predecessor_raw']
    path,limits=reviewed_path([start,goal],40. if profile is None else profile['maximum_motion_s'],gripper_execution=profile)
    qualification=qualify_path(g,dynamics,path,start,limits,gripper_execution=profile,gripper_control=context.get('gripper_control'),joint2_control=context.get('joint2_control'))
    if not qualification['passed']:raise ValueError('Direct return bridge geometry or load rejected')
    result=dict(scope='post_policy_direct_return',session=context['session'],plan_sha256=context['plan_sha256'],
        source_code_sha256=context['source_code_sha256'],proposal_sha256=proposal['proposal_sha256'],
        start_raw=start,goal_raw=goal,trajectory=trajectory_record(path,gripper_execution=profile),qualification=qualification)
    result['return_bridge_sha256']=canonical_hash(result)
    return result

class DeploymentConsumer:
    def __init__(self,root,plan_run,context_path,feedback_path,outbox):
        self.context_path=Path(context_path);self.feedback_path=Path(feedback_path);self.outbox=Path(outbox)
        self.outbox.mkdir(exist_ok=True)
        context=json.loads(self.context_path.read_text());self.contract=DeploymentContract(**context['contract'])
        self.g=geometry(root,plan_run);self.dynamics=Dynamics(root,self.g)
        from gripper_execution import execution_profile,bind_mapping
        profile=execution_profile(context)
        if profile is not None:bind_mapping(profile,self.g.gripper)
        if context.get('endpoint_tube') is not None:
            from endpoint_tube import validate
            validate(self.g,context['endpoint_tube'],profile,reviewed_path([context['policy_anchor_raw']]*2,gripper_execution=profile)[1])

    def consume(self,run,receipt):
        sequence=receipt['sequence'];run=Path(run);before=time.time_ns()
        context=json.loads(self.context_path.read_text());feedback=json.loads(self.feedback_path.read_text())
        out=dict(sequence=sequence,execution_eligible=False,hardware_control=False,actions_executed=0)
        if not context.get('initialization_qualified') or time.time()>=context['expires_at_unix']:
            return out|dict(rejection_reason='initialization_not_qualified_or_session_expired')
        with np.load(run/f'request_{sequence}.npz',allow_pickle=False) as data:raw=data['raw_motor_rad'].copy()
        proposal={name:receipt[name] for name in ('sequence','session','generation','observation_ns','received_ns','model_metadata')}
        proposal.update(observation_raw=raw.tolist(),plan_sha256=context['plan_sha256'],source_code_sha256=context['source_code_sha256'])
        admitted=self.contract.admit(proposal,feedback,time.time_ns(),-1,context['session'])
        if not admitted['passed']:return out|dict(rejection_reason=admitted['reasons'],admission=admitted)
        actions=np.load(run/f'actions_{sequence}.npy',allow_pickle=False)
        step=plan_policy_step(self.g,self.dynamics,raw,feedback['reference_raw'],actions,self.contract,
            anchor_raw=context.get('policy_anchor_raw'),gripper_execution=context.get('gripper_execution'),gripper_control=context.get('gripper_control'),
            joint2_control=context.get('joint2_control'),joint2_reference_anchor_raw=context.get('joint2_reference_anchor_raw'),endpoint_tube=context.get('endpoint_tube'))
        if not step['passed']:return out|dict(rejection_reason=step['rejection_reason'],rejected_scales=step['rejected_scales'])
        proposal.update(step=step,created_ns=time.time_ns())
        latest=json.loads(self.feedback_path.read_text())
        final=self.contract.admit(proposal,latest,time.time_ns(),-1,context['session'])
        if not final['passed']:return out|dict(rejection_reason=final['reasons'],admission=final,planning_ms=(time.time_ns()-before)/1e6)
        proposal['proposal_sha256']=canonical_hash(proposal)
        destination=self.outbox/f'proposal_{sequence}.json';temporary=destination.with_suffix('.tmp')
        with temporary.open('x') as f:json.dump(proposal,f,allow_nan=False)
        temporary.rename(destination)
        result=out|dict(execution_eligible=True,proposal_path=str(destination),planning_ms=(time.time_ns()-before)/1e6,
            observation_age_s=final['timing']['observation_age_s'],arm_action_scale=step['arm_action_scale'],
            selected_policy_rows=[0],maximum_arm_step_deg=float(np.rad2deg(np.max(np.abs(np.asarray(step['goal_raw'])[:7]-np.asarray(step['start_raw'])[:7])))),
            requires_can_owner_recheck=True)
        # Publish the policy proposal first. This separate, slower return
        # qualification must never delay its original-timestamp admission.
        if context.get('return_predecessor_raw') is not None:
            bridge_began=time.monotonic()
            try:
                bridge=build_return_bridge(self.g,self.dynamics,context,proposal)
                path=self.outbox/f'return_bridge_{sequence}.json';tmp=path.with_suffix('.tmp')
                with tmp.open('x') as f:json.dump(bridge,f,allow_nan=False)
                tmp.rename(path);result['return_bridge']=dict(passed=True,path=str(path))
            except Exception as exc:result['return_bridge']=dict(passed=False,error=repr(exc))
            result['return_bridge_planning_ms']=(time.monotonic()-bridge_began)*1000
        if context.get('endpoint_tube') is not None:
            from endpoint_tube import next_record
            from gripper_execution import execution_profile
            try:
                profile=execution_profile(context);limits=reviewed_path([step['goal_raw']]*2,gripper_execution=profile)[1]
                record=next_record(self.g,context,proposal,profile,limits)
                path=self.outbox/f'endpoint_tube_{sequence}.json';tmp=path.with_suffix('.tmp')
                with tmp.open('x') as f:json.dump(record,f,allow_nan=False)
                tmp.rename(path);result['next_endpoint_tube']=dict(passed=True,path=str(path))
            except Exception as exc:result['next_endpoint_tube']=dict(passed=False,error=repr(exc))
        return result

