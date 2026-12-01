"""Gradient-refined lattice for this recorded low-resolution board view.

This is explicit calibration annotation, not automatic target recognition. The
outer quad seeds integer grid vertices; real image gradients must support each
corner. No robot pose or depth data enter the image fit.
"""
import cv2
import numpy as np


OUTER_SEED_COLOR_PX=np.array([[418.,288.],[469.,289.],[490.,343.],[434.,342.]])


def refine_seeded_grid(gray,outer_seed=OUTER_SEED_COLOR_PX):
    grid=np.c_[np.mgrid[0:6,0:8].T.reshape(-1,2)].astype(float)
    H=cv2.getPerspectiveTransform(np.float32([[0,0],[5,0],[5,7],[0,7]]),np.float32(outer_seed))
    prediction=cv2.perspectiveTransform(grid.astype(np.float32).reshape(-1,1,2),H).reshape(-1,2)
    scale=4;image=cv2.resize(gray,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
    response=cv2.cornerMinEigenVal(gray,blockSize=3,ksize=3)
    outer=((grid[:,0]==0)|(grid[:,0]==5))&((grid[:,1]==0)|(grid[:,1]==7))
    seed_prediction=prediction.copy()
    for iteration in range(3):
        initial=((prediction+.5)*scale-.5).astype(np.float32).reshape(-1,1,2)
        solutions=[]
        for dx,dy in ((0,0),(.35,0),(-.35,0),(0,.35),(0,-.35)):
            perturbed=initial+np.array([dx,dy],np.float32)*scale
            refined=cv2.cornerSubPix(image,perturbed.copy(),(6,6),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,60,.001))
            solutions.append((np.asarray(refined).reshape(-1,2)+.5)/scale-.5)
        solutions=np.array(solutions);native=np.median(solutions,axis=0)
        repeatability=np.max(np.linalg.norm(solutions-native[None],axis=2),axis=0)
        pixel=np.rint(native).astype(int);x=np.clip(pixel[:,0],0,gray.shape[1]-1);y=np.clip(pixel[:,1],0,gray.shape[0]-1)
        support=response[y,x]
        good=(np.linalg.norm(native-prediction,axis=1)<=2.)&(np.linalg.norm(native-seed_prediction,axis=1)<=4.)&(support>=.001)&(repeatability<=.25)
        fit=good&~outer
        if np.sum(fit)<20:return None,None,dict(method='gradient_lattice',supported=int(good.sum()),fit_points=int(fit.sum()),passed=False,
            repeatability_limit_px=.25,maximum_initialization_repeatability_px=float(repeatability.max()))
        fitted,inliers=cv2.findHomography(grid[fit],native[fit],cv2.RANSAC,.75)
        if fitted is None:return None,None,dict(method='gradient_lattice',passed=False,reason='No homography')
        prediction=cv2.perspectiveTransform(grid.astype(np.float32).reshape(-1,1,2),fitted).reshape(-1,2)
    projected=cv2.perspectiveTransform(grid.astype(np.float32).reshape(-1,1,2),fitted).reshape(-1,2)
    error=np.linalg.norm(projected-native,axis=1);retained=fit.copy();retained[fit]=np.asarray(inliers).reshape(-1)>0
    outer_errors=error[good&outer]
    coverage=(len(np.unique(grid[retained,0]))>=4 and len(np.unique(grid[retained,1]))>=6)
    passed=bool(retained.sum()>=20 and coverage and len(outer_errors)>=3 and np.max(outer_errors)<=1.5)
    diagnostics=dict(method='gradient_lattice',passed=passed,supported=int(good.sum()),fit_points=int(retained.sum()),iterations=3,
        manual_outer_seed_color_px=np.asarray(outer_seed).tolist(),real_gradient_support=True,
        homography_inlier_p95_px=float(np.percentile(error[retained],95)),outer_corners_not_in_homography_fit=True,
        heldout_outer_pixel_errors=outer_errors.tolist(),all_grid_indices=grid.tolist(),all_refined_color_px=native.tolist(),
        all_corner_strength=support.tolist(),all_initialization_repeatability_px=repeatability.tolist(),repeatability_limit_px=.25,
        retained_indices=np.flatnonzero(retained).tolist(),
        caveat='Same-image gradient refinement seeded by manual grid annotation; no ArUco ID/orientation claim')
    return (native[retained] if passed else None),(grid[retained] if passed else None),diagnostics
