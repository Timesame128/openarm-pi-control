"""Conservative global TCP reach ball for the verified official seven-axis chain.

No CAN. This is a necessary reach condition, not collision/load qualification.
"""
import numpy as np


def global_tcp_ball(model):
    specs=model.specs
    if len(specs)!=8:
        raise ValueError('Unexpected official kinematic chain')
    expected=np.array([[0,1,0],[-1,0,0],[0,0,-1],[0,-1,0],
                       [0,0,-1],[0,-1,0],[1,0,0]],float)
    for i,(fixed,axis) in enumerate(specs[:7]):
        if not np.allclose(fixed[:3,:3],np.eye(3),atol=1e-10,rtol=0):
            raise ValueError('Proof needs original joint-frame rotations')
        if axis is None or not np.allclose(axis,expected[i],atol=1e-10,rtol=0):
            raise ValueError('Proof does not match joint axes')
    if specs[7][1] is not None or not np.allclose(specs[6][0][:3,3],0.,atol=1e-10):
        raise ValueError('Unexpected wrist translation')
    translations=[s[0][:3,3] for s in specs]
    # R1*t2=t2, R3*t4=t4 and R5*t6=t6 for every joint angle.
    for axis,translation in ((expected[0],translations[1]),
                             (expected[2],translations[3]),
                             (expected[4],translations[5])):
        if np.linalg.norm(np.cross(axis,translation))>1e-10:
            raise ValueError('Fixed axial translation grouping changed')
    center=translations[0]+translations[1]
    lengths=[float(np.linalg.norm(translations[2]+translations[3])),
             float(np.linalg.norm(translations[4]+translations[5])),
             float(np.linalg.norm(translations[7]))]
    return dict(center_base_m=center.tolist(),radius_m=sum(lengths),
                grouped_translation_lengths_m=lengths,
                proof='TCP-center is a sum of three rotated fixed-length vectors; triangle inequality',
                all_joint_angles_covered=True,joint_limits_not_needed=True,
                necessary_condition_only=True)


def check_target(ball,target):
    target=np.asarray(target,float)
    if target.shape!=(3,) or not np.isfinite(target).all():
        raise ValueError('Need finite target position')
    distance=float(np.linalg.norm(target-np.asarray(ball['center_base_m'])))
    return dict(target_base_m=target.tolist(),distance_from_ball_center_m=distance,
                outer_reach_margin_m=ball['radius_m']-distance,
                outside_global_tcp_ball=distance>ball['radius_m']+1e-9,
                hardware_control=False)
