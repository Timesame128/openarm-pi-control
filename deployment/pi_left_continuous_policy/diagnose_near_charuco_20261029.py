"""Saved-image layout diagnosis; no camera/CAN or metric fitting."""
import json
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io

root=Path(__file__).resolve().parent
with forbid_hardware_io() as attempts:
    a=np.load(root/'runs/p2b_reference_near_capture_20261029_v1/rgbd_3.npz')
    gray=cv2.cvtColor(a['color_rgb'],cv2.COLOR_RGB2GRAY)
    ar=cv2.aruco;d=ar.getPredefinedDictionary(ar.DICT_4X4_1000)
    p=ar.DetectorParameters();p.cornerRefinementMethod=ar.CORNER_REFINE_NONE
    mc,mi,_=ar.ArucoDetector(d,p).detectMarkers(gray)
    print(json.dumps(dict(markers=[dict(id=int(i),center=c.reshape(-1,2).mean(0).tolist()) for c,i in zip(mc,mi.flatten())])))
    for legacy in (False,True):
        for ratio in (.5,.6,.7,.8):
            b=ar.CharucoBoard((5,7),.167/7,.167/7*ratio,d);b.setLegacyPattern(legacy)
            detector=ar.CharucoDetector(b)
            for supplied in (False,True):
                cc,ci,_,_=detector.detectBoard(gray,markerCorners=mc,markerIds=mi) if supplied else detector.detectBoard(gray)
                print(json.dumps(dict(legacy=legacy,ratio=ratio,supplied=supplied,count=0 if ci is None else len(ci),
                    board_marker_ids=b.getIds().flatten().tolist())))
    print(json.dumps(dict(hardware_io_attempts=attempts)))
