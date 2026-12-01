"""LIBERO quaternion-chart compatibility for a nominal downward Panda hand."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def downward_libero_axisangle(matrix):
    """Return LIBERO's unwrapped axis-angle on the positive-X hand hemisphere.

    Scope: the tool points within 60 degrees of world -Z. This is an explicit
    cross-embodiment chart choice continuous with nominal hand quaternion
    [1,0,0,0]. A 181-degree roll remains positive, matching LIBERO's helper;
    scipy.as_rotvec() would shorten it to a negative 179-degree rotation.
    """
    r=np.asarray(matrix,dtype=float)
    if (r.shape!=(3,3) or not np.isfinite(r).all() or
            not np.allclose(r.T@r,np.eye(3),atol=1e-7) or
            not np.isclose(np.linalg.det(r),1,atol=1e-7)):
        raise ValueError('Expected a proper rotation matrix')
    if r[2,2]>-.5+1e-10:
        raise ValueError('Outside the documented downward-tool observation chart')
    quat=Rotation.from_matrix(r).as_quat()
    if quat[0]<0:quat=-quat
    if quat[0]<.5:raise ValueError('Quaternion outside positive-X downward hand chart')
    w=float(np.clip(quat[3],-1,1))
    den=math.sqrt(max(0.,1-w*w))
    if math.isclose(den,0):return np.zeros(3)
    return quat[:3]*(2*math.acos(w)/den)
