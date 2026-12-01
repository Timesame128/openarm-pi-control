"""Read stored native depth/XYZ discrepancies; no SDK/device constructor."""
import json
from pathlib import Path
import numpy as np
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/runs/p2b_rgbd_capture_20261028_v1')
meta=json.loads((root/'summary.json').read_text())
for item in meta['samples']:
    with np.load(root/item['file'],allow_pickle=False) as z:
        raw=z['depth_z16'];xyz=z['points_xyz_depth_m'];expected=raw*meta['depth_scale_m_per_unit']
        delta=np.abs(xyz[:,:,2]-expected);bad=delta>5e-7
        zeroed=(raw>0)&(xyz[:,:,2]==0)
        print(json.dumps(dict(file=item['file'],bad_pixels=int(bad.sum()),zeroed=int(zeroed.sum()),
            bad_not_zeroed=int(np.sum(bad&~zeroed)),max_error_m=float(delta.max()),
            zeroed_within_2m=int(np.sum(zeroed&(expected<2))),
            nonzero_xyz_max_error_m=float(delta[xyz[:,:,2]>0].max()))))
