"""Identify a user's newly placed reference from saved frames, never a pose permit.

Dictionary search labels the print only. No metric length or robot-frame pose is
assumed until the user's 24 mm measurement is associated with a specific edge.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def inspect(output,capture_path=None,roi=(397,275,510,355)):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    capture=Path(capture_path) if capture_path else root/'runs/p2b_reference_marker_capture_20261029_v1';meta=json.loads((capture/'summary.json').read_text())
    with forbid_hardware_io() as attempts:
        aruco=getattr(cv2,'aruco',None)
        if aruco is None:raise RuntimeError('Installed OpenCV has no ArUco module; no library upgrade performed')
        families=['DICT_4X4_1000','DICT_5X5_1000','DICT_6X6_1000','DICT_7X7_1000',
                  'DICT_ARUCO_ORIGINAL','DICT_APRILTAG_16h5','DICT_APRILTAG_25h9','DICT_APRILTAG_36h10','DICT_APRILTAG_36h11']
        records=[]
        for item in meta['samples']:
            path=capture/item['file'];assert sha256(path)==item['sha256']
            raw=np.load(path);rgb=raw['color_rgb'];gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            for family in families:
                if not hasattr(aruco,family):continue
                dictionary=aruco.getPredefinedDictionary(getattr(aruco,family));params=aruco.DetectorParameters()
                params.cornerRefinementMethod=aruco.CORNER_REFINE_SUBPIX
                detector=aruco.ArucoDetector(dictionary,params)
                for scale in (1,3):
                    image=gray if scale==1 else cv2.resize(gray,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
                    corners,ids,rejected=detector.detectMarkers(image)
                    detected=[]
                    if ids is not None:
                        for marker,identity in zip(corners,np.asarray(ids).reshape(-1)):
                            p=np.asarray(marker).reshape(4,2)/scale;center=p.mean(0)
                            if not (roi[0]<center[0]<roi[2] and roi[1]<center[1]<roi[3]):continue
                            detected.append(dict(id=int(identity),corners_color_px=p.tolist(),center_color_px=center.tolist(),
                                side_lengths_px=np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1).tolist()))
                    records.append(dict(frame=item['file'],family=family,detection_scale=scale,count=len(detected),markers=detected))
        best=max(records,key=lambda r:r['count']);image=np.load(capture/best['frame'])['color_rgb'].copy()
        allpoints=[]
        for marker in best['markers']:
            p=np.array(marker['corners_color_px']);allpoints.extend(p.tolist())
            cv2.polylines(image,[np.rint(p).astype(np.int32)],True,(0,255,0),1)
            center=np.rint(p.mean(0)).astype(int);cv2.putText(image,str(marker['id']),tuple(center),cv2.FONT_HERSHEY_SIMPLEX,.3,(255,0,0),1)
        # A small single marker and the overall board have very different metric
        # lengths. Show both references without changing the user's 24mm value.
        cv2.rectangle(image,(roi[0],roi[1]),(roi[2],roi[3]),(255,160,0),1)
        crop=cv2.resize(image[roi[1]:roi[3],roi[0]:roi[2]],None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST)
        write_rgb_png(out/'reference_marker_identification.png',image);write_rgb_png(out/'reference_marker_zoom.png',crop)
        result=dict(analysis_completed=True,opencv_version=cv2.__version__,best_detection=best,
            all_family_counts=[{k:v for k,v in r.items() if k!='markers'} for r in records],
            detected_marker_outer_bbox_color_px=[np.min(allpoints,axis=0).tolist(),np.max(allpoints,axis=0).tolist()] if allpoints else None,
            operator_length_mm=24.0,operator_length_feature_unconfirmed=True,
            marker_board_to_robot_base_known=False,camera_to_robot_registration_validated=False,
            capture_summary_sha256=sha256(capture/'summary.json'),roi_color_px=list(roi),source_sha256=sha256(__file__),
            hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,hardware_io_attempts=attempts)
    with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k!='all_family_counts'}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--capture');p.add_argument('--roi',nargs=4,type=int)
    a=p.parse_args();inspect(a.output,a.capture,tuple(a.roi) if a.roi else (397,275,510,355))
