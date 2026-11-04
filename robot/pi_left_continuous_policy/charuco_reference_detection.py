"""Image-only detection of the measured5x7 board. No depth/robot input."""
import cv2
import numpy as np


def stable_corners(gray,corners):
    p=np.asarray(corners,np.float32).reshape(-1,1,2);solutions=[]
    for dx,dy in ((0,0),(.3,0),(-.3,0),(0,.3),(0,-.3)):
        initial=p+np.array([dx,dy],np.float32)
        refined=cv2.cornerSubPix(gray,initial.copy(),(3,3),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,50,.001))
        solutions.append(np.asarray(refined).reshape(-1,2))
    solutions=np.array(solutions);median=np.median(solutions,axis=0)
    spread=np.max(np.linalg.norm(solutions-median[None],axis=2),axis=0)
    return median,spread<=.25,spread


def detect_measured_board(gray,square_length_m):
    found,corners=cv2.findChessboardCornersSB(gray,(4,6),flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY)
    if found:
        refined,good,spread=stable_corners(gray,corners)
        if good.sum()>=18:
            grid=np.mgrid[1:5,1:7].T.reshape(-1,2)
            return refined[good],grid[good],dict(method='full_frame_SB',passed=True,points=int(good.sum()),
                initialization_repeatability_max_px=float(spread[good].max()),manual_pixel_seed=False)
    aruco=getattr(cv2,'aruco',None)
    if aruco is None:return None,None,dict(passed=False,reason='ArUco module unavailable')
    candidates=[];attempts=[]
    for family in ('DICT_4X4_1000','DICT_5X5_1000','DICT_6X6_1000','DICT_7X7_1000','DICT_ARUCO_ORIGINAL'):
        if not hasattr(aruco,family):continue
        dictionary=aruco.getPredefinedDictionary(getattr(aruco,family));params=aruco.DetectorParameters()
        # The squares adjacent to markers bias marker subpixel refinement.
        # Refine the interpolated CHESS corners, not the marker border corners.
        params.cornerRefinementMethod=aruco.CORNER_REFINE_NONE
        detector=aruco.ArucoDetector(dictionary,params);markers,ids,_=detector.detectMarkers(gray)
        count=0 if ids is None else len(ids);attempts.append(dict(family=family,detected_marker_count=count))
        if count<4:continue
        # A portrait 5x7 print may be a rotated board generated as 7x5.
        # IDs determine the generated layout; image orientation alone does not.
        for size,ratio in ((size,ratio) for size in ((5,7),(7,5)) for ratio in (.5,.6,.7,.8)):
            try:
                board=aruco.CharucoBoard(size,square_length_m,square_length_m*ratio,dictionary)
                charuco=aruco.CharucoDetector(board)
                cc,ci,_,_=charuco.detectBoard(gray,markerCorners=markers,markerIds=ids)
                if ci is None or len(ci)<12:continue
                refined,good,spread=stable_corners(gray,cc)
                if good.sum()<12:continue
                objects=np.asarray(board.getChessboardCorners())[np.asarray(ci).reshape(-1)]
                grid=objects[:,:2]/square_length_m
                if size==(7,5):
                    # Rotate/translate into the same measured 5x7 portrait grid.
                    grid=np.c_[5-grid[:,1],grid[:,0]]
                H,inliers=cv2.findHomography(grid[good],refined[good],cv2.RANSAC,.6)
                if H is None:continue
                keep=np.flatnonzero(good)[np.asarray(inliers).reshape(-1)>0]
                if len(keep)<12:continue
                projected=cv2.perspectiveTransform(grid[keep].astype(np.float32).reshape(-1,1,2),H).reshape(-1,2)
                errors=np.linalg.norm(projected-refined[keep],axis=1)
                candidates.append((len(keep),float(np.percentile(errors,95)),refined[keep],grid[keep],
                    dict(method='CharucoDetector',family=family,generated_board_squares=list(size),
                         returned_grid_squares=[5,7],marker_count=count,marker_ids=np.asarray(ids).reshape(-1).tolist(),
                         detector_initial_marker_to_square_ratio=ratio,ratio_not_used_for_metric_chess_corner_positions=True,
                         charuco_corner_ids=np.asarray(ci).reshape(-1)[keep].tolist(),points=len(keep),
                         initialization_repeatability_max_px=float(spread[keep].max()),manual_pixel_seed=False)))
            except cv2.error as exc:attempts.append(dict(family=family,size=list(size),ratio=ratio,error=str(exc)[:200]))
    if not candidates:return None,None,dict(passed=False,reason='Insufficient stable full-frame board corners',attempts=attempts)
    best=sorted(candidates,key=lambda c:(-c[0],c[1]))[0];info=best[4]
    info.update(passed=True,homography_p95_px=best[1],attempts=attempts)
    return best[2],best[3],info
