"""Same saved RGB input, two explicitly defined task frames; no robot I/O."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from openpi_client import websocket_client_policy


def main():
    p=argparse.ArgumentParser();p.add_argument('--input',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();out=Path(a.output);out.mkdir(exist_ok=False)
    with np.load(a.input,allow_pickle=False) as z:
        main=z['main_rgb'].copy();wrist=z['wrist_rgb'].copy();old=z['model_state'].copy();raw=z['raw_motor_rad'].copy()
    # Active support origin from the PRE-view-change wood surface estimate.
    # Its165mm height and the canonical LIBERO table0.90m define Z. This is a
    # translation of robot STATE in a task frame, never a sign/scale of actions.
    workspace=np.array([.2835342875808081,.11180007236026267,-.674+.165])
    old_translation=np.array([0.,.0325,1.574]);new_translation=np.array([0.,0.,.9])-workspace
    candidate=old.copy();candidate[:3]+=new_translation-old_translation
    client=websocket_client_policy.WebsocketClientPolicy(host='127.0.0.1',port=8001)
    metadata=client.get_server_metadata()
    assert metadata['checkpoint']=='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'
    results=[]
    prompt='Approach the upright empty water bottle with the red cap and red body label.'
    for trial,name in enumerate(['existing_metal_table','active_wood_surface','existing_metal_table','active_wood_surface'],1):
        state=old.copy() if name=='existing_metal_table' else candidate.copy()
        response=client.infer({'observation/image':main,'observation/wrist_image':wrist,'observation/state':state,'prompt':prompt})
        actions=np.asarray(response['actions'])[:,:7]
        with (out/f'actions_{trial}_{name}.npy').open('xb') as f:np.save(f,actions,allow_pickle=False)
        results.append(dict(trial=trial,frame=name,state=state.tolist(),shape=list(actions.shape),
            first_delta_mm=(np.clip(actions[0,:3],-1,1)*50).tolist(),
            mean_delta_mm=(np.clip(actions[:,:3],-1,1)*50).mean(axis=0).tolist()))
    result=dict(scope='offline saved-image task-frame check',checkpoint=metadata['checkpoint'],
        prompt=prompt,workspace_origin_base_m=workspace.tolist(),old_translation=old_translation.tolist(),
        candidate_translation=new_translation.tolist(),raw_motor_rad=raw.tolist(),
        original_input_sha256=hashlib.sha256(Path(a.input).read_bytes()).hexdigest(),
        only_state_position_changed=True,new_model_requests=4,robot_queries=0,control_frames=0,
        current_runtime_frame_changed=False,results=results)
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':main()
