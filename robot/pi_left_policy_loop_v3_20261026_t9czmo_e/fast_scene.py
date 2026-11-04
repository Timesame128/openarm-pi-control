"""Conservative AABB pruning of exact MuJoCo distances; same scene/margins."""
import mujoco
import numpy as np
from scene import SceneGeometry


def box_distance(lower_a,upper_a,lower_b,upper_b):
    separation=np.maximum(0.,np.maximum(lower_a-upper_b,lower_b-upper_a))
    # Subtract a numerical cushion: this must remain a lower bound.
    return np.maximum(0.,np.linalg.norm(separation,axis=-1)-1e-12)


class FastSceneGeometry(SceneGeometry):
    def __init__(self,original):
        self.__dict__.update(original.__dict__)
        self.static_boxes=None
        self.indices={geom:i for i,(geom,_) in enumerate(self.geoms)}
        self.pair_a=np.array([self.indices[a] for a,_,_,_ in self.pairs])
        self.pair_b=np.array([self.indices[b] for _,b,_,_ in self.pairs])
        self.last_exact_distance_calls=0

    def collision(self,q,gripper,limits):
        self.set_q(q,gripper)
        world=[self._vertices(geom) for geom,_ in self.geoms]
        lower=np.array([v.min(axis=0) for v in world]);upper=np.array([v.max(axis=0) for v in world])
        bounds=box_distance(lower[self.pair_a],upper[self.pair_a],lower[self.pair_b],upper[self.pair_b])
        minimum=.2;nearest=None;near=[];calls=0
        for bound,(a,b,an,bn) in zip(bounds,self.pairs):
            if bound>max(minimum,limits.self_clearance_m):continue
            gap=float(mujoco.mj_geomDistance(self.m,self.d,a,b,.2,None));calls+=1
            if gap<minimum:minimum,nearest=gap,[an,bn]
            if gap<limits.self_clearance_m:near.append(dict(links=[an,bn],distance_m=gap))
        min_height=float('inf');lowest=None
        for vertices,(_,link) in zip(world,self.geoms):
            task=vertices@self.task_from_base[:3,:3].T+self.task_from_base[:3,3]
            h=float(np.min(task[:,2]))
            if h<min_height:min_height,lowest=h,link
        report=dict(passed=not near and min_height>=limits.table_clearance_m,
            self_minimum_distance_m=minimum,nearest_self_pair=nearest,self_margin_violations=near,
            table_minimum_height_m=min_height,table_lowest_link=lowest,table_margin_passed=min_height>=limits.table_clearance_m)
        if self.static_boxes is None:
            boxes=[self._vertices(i) for i in self.pedestals]
            self.static_boxes=(np.array([v.min(axis=0) for v in boxes]),np.array([v.max(axis=0) for v in boxes]))
        p_lower,p_upper=self.static_boxes
        bounds=box_distance(lower[:,None,:],upper[:,None,:],p_lower[None,:,:],p_upper[None,:,:])
        minimum=.2;nearest=None;violations=[];right_gap=float('inf')
        for index,(geom,link) in enumerate(self.geoms):
            if link=='openarm_left_base_link':continue
            for bound,pedestal in zip(bounds[index],self.pedestals):
                if bound>max(minimum,limits.self_clearance_m):continue
                gap=float(mujoco.mj_geomDistance(self.m,self.d,geom,pedestal,.2,None));calls+=1
                if gap<minimum:minimum,nearest=gap,link
                if gap<limits.self_clearance_m:violations.append(dict(link=link,distance_m=gap))
            right_gap=min(right_gap,float(lower[index,1])-self.right_boundary_left_y)
        report.update(pedestal_minimum_distance_m=minimum,pedestal_nearest_link=nearest,pedestal_violations=violations,
            right_reserved_halfspace_clearance_m=right_gap,right_reserved_margin_m=self.right_margin_m,
            right_arm_feedback_read=False,right_arm_disabled_assumed=False)
        report['passed']=bool(report['passed'] and not violations and right_gap>=self.right_margin_m)
        report['table_required_clearance_m']=limits.table_clearance_m+self.registration_z_padding_m
        report['passed']=bool(report['passed'] and min_height>=report['table_required_clearance_m'])
        self.last_exact_distance_calls=calls
        return report

