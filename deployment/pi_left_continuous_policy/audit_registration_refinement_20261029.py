"""Read-only audit of rejected candidates and exact cached surface distances."""
import os
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
import argparse,json
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256


def brute_distance(point,triangles):
    """All triangles, plane barycentrics plus three finite segments; no KD tree."""
    a,b,c=triangles.transpose(1,0,2);ab=b-a;ac=c-a
    n=np.cross(ab,ac);nn=np.einsum('ij,ij->i',n,n)
    signed=np.einsum('ij,ij->i',point-a,n)
    foot=point-signed[:,None]/nn[:,None]*n;af=foot-a
    aa=np.einsum('ij,ij->i',ab,ab);bb=np.einsum('ij,ij->i',ab,ac);cc=np.einsum('ij,ij->i',ac,ac)
    x=np.einsum('ij,ij->i',af,ab);y=np.einsum('ij,ij->i',af,ac);det=aa*cc-bb*bb
    u=(x*cc-y*bb)/det;v=(y*aa-x*bb)/det
    inside=(u>=0)&(v>=0)&(u+v<=1)
    d=np.where(inside,signed*signed/nn,np.inf)
    for start,end in ((a,b),(b,c),(c,a)):
        edge=end-start;factor=np.clip(np.einsum('ij,ij->i',point-start,edge)/np.einsum('ij,ij->i',edge,edge),0,1)
        closest=start+factor[:,None]*edge
        d=np.minimum(d,np.sum((point-closest)**2,axis=1))
    return float(np.sqrt(np.min(d)))


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    dataset=root/'runs/p2b_registration_refinement_data_20261028_v2_metric'
    read=lambda p:json.loads(p.read_text());tm=read(dataset/'training_manifest.json');vm=read(dataset/'validation_manifest.json')
    assert sha256(dataset/'training.npz')==tm['training_sha256']
    assert sha256(dataset/'validation.npz')==vm['validation_sha256']
    assert sha256(dataset/'visual_mesh.npz')==tm['mesh_sha256']
    train=dict(np.load(dataset/'training.npz'));validation=dict(np.load(dataset/'validation.npz'))
    assert not any('wrist' in k or 'table' in k or 'D_' in k for k in train)
    assert train['image_abc_normalized'].shape==(3,2)
    assert 'wrist_all_frames' in vm['excluded_from_optimization'] and 'D' in vm['excluded_from_optimization']
    mesh=np.load(dataset/'visual_mesh.npz');triangles=mesh['triangles_base_m']
    origin=next(a['visual_origin_matrix'] for a in tm['assets'] if a['link']=='openarm_left_ee_base_link')
    np.testing.assert_allclose(np.array(origin)[:3,3],[.0205,0,0],atol=1e-15)
    for asset in tm['assets']:assert sha256(asset['file'])==asset['sha256']
    results=[];brute_checks=0;maxdiff=0
    with forbid_hardware_io() as attempts:
        for fit_name,val_name in (
            ('p2b_registration_refined_fit_20261028_v2_metric','p2b_registration_refined_validation_20261028_v2_json'),
            ('p2b_registration_refined_fit_20261028_v3_hard_anchors','p2b_registration_refined_validation_20261028_v3_hard')):
            fit=root/'runs'/fit_name;val=root/'runs'/val_name
            c=read(fit/'training_candidate.json');r=read(val/'summary.json')
            assert r['candidate_sha256']==sha256(fit/'training_candidate.json')
            assert c['training_manifest_sha256']==sha256(dataset/'training_manifest.json')==r['training_manifest_sha256']
            assert r['validation_manifest_sha256']==sha256(dataset/'validation_manifest.json')
            assert c['declaration_sha256']==sha256(fit/'declaration.json')
            for name,h in c['source_sha256'].items():assert sha256(fit/'sources'/name)==h
            assert c['parameter_limit_reached'] and not c['validated'] and not c['execution_eligible']
            assert not r['registration_validated'] and not r['execution_eligible']
            assert r['criteria']['surface_p95_m']==.010 and r['criteria']['image_error_px']==1.
            assert r['physical_uncertainty_bound_m'] is None and r['candidate_not_changed_by_validation']
            for kind in ('nominal','refined'):
                rr=next(q for q in r['results'] if q['kind']==kind)
                T=np.array(rr['base_from_depth_camera']);np.testing.assert_allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-12)
                assert np.linalg.det(T[:3,:3])>.999999999
                for row in rr['regions']:
                    name=row['region'];frame=row['frame'];p=np.load(val/f'{kind}_{name}_{frame}_residuals.npz')
                    np.testing.assert_array_equal(p['points_camera_m'],validation[f'{name}_{frame}'])
                    np.testing.assert_allclose(p['points_base_m'],p['points_camera_m']@T[:3,:3].T+T[:3,3],atol=1e-14)
                    e=np.linalg.norm(p['points_base_m']-p['closest_surface_base_m'],axis=1)
                    np.testing.assert_allclose(e,p['error_m'],atol=1e-14)
                    assert abs(float(np.percentile(e,95))-row['p95_m'])<1e-14
                    assert row['full_ROI_retained']
                    if frame==3 and name=='wrist':
                        for idx in np.linspace(0,len(e)-1,4).astype(int):
                            diff=abs(brute_distance(p['points_base_m'][idx],triangles)-e[idx])
                            assert diff<1e-10;maxdiff=max(maxdiff,diff);brute_checks+=1
            refined=next(x for x in r['results'] if x['kind']=='refined')
            assert not refined['observed_geometry_checks_passed']
            results.append(dict(candidate=fit_name,validation=val_name,candidate_sha256=sha256(fit/'training_candidate.json'),
                validation_sha256=sha256(val/'summary.json'),wrist_p95_mm=[a['p95_m']*1000 for a in refined['regions'] if a['region']=='wrist'],
                heldout_D_image_px=refined['image_corner_errors_px'][3],parameter_limit_reached=True,adopted=False))
        result=dict(passed=True,scope='rejected_registration_candidate_numerical_audit',candidates=results,
            triangles=len(triangles),brute_force_all_triangle_checks=brute_checks,maximum_distance_difference_m=maxdiff,
            training_and_validation_hashes_verified=True,full_ROIs_retained=True,source_snapshots_verified=True,
            original_visual_assets_unchanged=True,visual_origin_x_m=.0205,
            training_manifest_sha256=sha256(dataset/'training_manifest.json'),validation_manifest_sha256=sha256(dataset/'validation_manifest.json'),
            registration_validated=False,execution_eligible=False,physical_uncertainty_bound_m=None,
            hardware_io_attempts=attempts,can_opened=False,camera_opened=False,inference_requests=0,source_sha256=sha256(__file__))
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);run(p.parse_args().output)
