"""Render saved CAD reference and candidate; neither images nor state from cameras."""
import argparse
import json
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--input',required=True,type=Path);a=p.parse_args()
    sys.path.insert(0,str(a.root/'pi_left_pose_check_20261019'))
    from render_pose import link_poses,stl_triangles
    from adapter import JOINTS,TCP,origin
    info=json.loads(a.input.read_text());urdf=ET.fromstring(Path(info['geometry']).read_text())
    body=ET.fromstring(Path(info['assembly']).read_text()).find("link[@name='openarm_body_link0']")
    task=np.array(info['task_from_base']);left_from_body=np.linalg.inv(np.array(info['body_from_left']))
    fig=plt.figure(figsize=(13.8,7),facecolor='white')
    for index,(key,title) in enumerate([('start_model_q','Reviewed starting reference'),('goal_model_q','Planned bent-elbow candidate')],1):
        values=dict(zip(JOINTS,info[key]));values.update({f'openarm_left_finger_joint{i}':info['gripper_rad'] for i in (1,2)})
        poses,_=link_poses(urdf,values);ax=fig.add_subplot(1,2,index,projection='3d')
        for link,base_pose,color in [(l,poses[l.get('name')],'#3976a7') for l in urdf.findall('link') if l.get('name') in poses]+[(body,left_from_body,'#838c94')]:
            for collision in link.findall('collision'):
                mesh=collision.find('geometry/mesh');path=Path(mesh.get('filename'))
                if not path.is_absolute():raise ValueError('Exported absolute mesh paths required')
                points=stl_triangles(path)*np.array([float(v) for v in mesh.get('scale','1 1 1').split()])
                t=task@base_pose@origin(collision.find('origin'))
                points=points@t[:3,:3].T+t[:3,3]
                ax.add_collection3d(Poly3DCollection(points,facecolors=color,alpha=.82,linewidths=0))
        tcp=task@poses[TCP];ax.scatter(*tcp[:3,3],color='#c62828',s=55,marker='x',depthshade=False)
        # Boundary is an exclusion volume, deliberately no invented right-arm pose.
        y=float(info['right_boundary_left_y']+task[1,3])
        ax.add_collection3d(Poly3DCollection([[[-.2,y,0],[.55,y,0],[.55,y,.85],[-.2,y,.85]]],facecolors='#ef4444',alpha=.12))
        ax.add_collection3d(Poly3DCollection([[[-.2,-.15,0],[.55,-.15,0],[.55,.5,0],[-.2,.5,0]]],facecolors='#e2e8f0',alpha=.4))
        ax.set(xlim=(-.2,.55),ylim=(-.15,.5),zlim=(0,.85),xlabel='Task X (m)',ylabel='Task Y (m)',zlabel='Table Z (m)',title=title)
        ax.set_box_aspect((.75,.65,.85));ax.view_init(elev=19,azim=43);ax.tick_params(labelsize=8)
    fig.suptitle('Official left-arm + standard pedestal CAD review',fontsize=16,y=.97)
    fig.text(.045,.045,'Blue: left arm / grey: standard pedestal / red plane: reserved right-side boundary\n'
        'Candidate passed rigid-model planning checks; full transition has NOT passed physical acceptance.\n'
        '24 mm registration padding is used in collision checks (not drawn). Loose cables and protruding objects remain unmodeled.',fontsize=10)
    fig.subplots_adjust(left=.01,right=.99,top=.88,bottom=.20,wspace=.05)
    destination=a.input.parent/'bent_pose_review.png'
    if destination.exists():raise FileExistsError(destination)
    fig.savefig(destination,dpi=135);plt.close(fig);print(str(destination))


if __name__=='__main__':main()
