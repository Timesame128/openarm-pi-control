"""Directed measured displacement, not merely encoder range or packet count."""
import numpy as np


def directed_motion(feedback,reference,source_kinds):
    if len(feedback)!=len(reference) or len(feedback)!=len(source_kinds):raise ValueError('Unpaired motion evidence')
    if not len(feedback):return dict(passed=False,policy_samples=0,same_direction_axes=[])
    q=np.asarray(feedback,float);ref=np.asarray(reference,float)
    if q.shape!=(len(source_kinds),8) or ref.shape!=q.shape or not np.isfinite([q,ref]).all():raise ValueError('Malformed motion evidence')
    keep=np.array([kind=='action_shadow' for kind in source_kinds]);q=q[keep];ref=ref[keep]
    axes=[]
    if len(q)>1:
        delta=q-q[0];requested=ref-ref[0]
        for i in (0,2,3,4,5,6):
            if np.any((delta[:,i]*requested[:,i]>0)&(np.minimum(abs(delta[:,i]),abs(requested[:,i]))>=2*25/65535-1e-10)):
                axes.append(i+1)
    return dict(passed=bool(axes),policy_samples=len(q),same_direction_axes=axes)
