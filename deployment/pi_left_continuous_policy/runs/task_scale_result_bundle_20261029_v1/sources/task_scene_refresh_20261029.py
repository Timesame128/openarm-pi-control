"""CPU-only geometry refresh from recorded operator facts, not a calibration.

The height is known; horizontal distances were approximate and inconsistent.
The exploratory obstacle union therefore cannot release physical task motion.
No old scene JSON, original MJCF or qualified runtime source is overwritten.
"""
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


FACTS = dict(latest_platform_height_m=.165, old_platform_height_m=.125,
             latest_approximate_platform_front_m=.20, old_platform_front_m=.215,
             latest_approximate_bottle_forward_m=.15, old_bottle_forward_m=.25,
             old_vertical_inflation_m=.034, exploratory_horizontal_padding_m=.05,
             horizontal_registration_validated=False, physical_scene_validated=False,
             source='Existing operator replies; no new XYZ measurement or recognition result')


def refreshed_vertices(platform, bottle):
    platform = np.asarray(platform, float).copy(); bottle = np.asarray(bottle, float).copy()
    if platform.shape != (8, 3) or bottle.ndim != 2 or bottle.shape[1] != 3:
        raise ValueError('Unexpected original scene mesh')
    top = platform[:, 2].max()
    platform[platform[:, 2] == top, 2] += FACTS['latest_platform_height_m'] - FACTS['old_platform_height_m']
    front = platform[:, 0].min()
    platform[platform[:, 0] == front, 0] -= .015 + FACTS['exploratory_horizontal_padding_m']
    # Union of the previous nominal bottle and the later approximate forward
    # estimate. Additional 50mm padding is an exploratory assumption, NOT an
    # independently established bound on the current physical obstacle.
    center = (bottle[:, 0].min() + bottle[:, 0].max()) / 2
    bottle[:, 0] += np.where(bottle[:, 0] < center, -.10 - .05, .05)
    center_y = (bottle[:, 1].min() + bottle[:, 1].max()) / 2
    bottle[:, 1] += np.where(bottle[:, 1] < center_y, -.05, .05)
    bottle[:, 2] += .04
    return platform, bottle


def apply_offline_refresh(g):
    old = g.m
    names = [(mujoco.mj_id2name(old, mujoco.mjtObj.mjOBJ_GEOM, i), link) for i, link in g.geoms]
    static = [mujoco.mj_id2name(old, mujoco.mjtObj.mjOBJ_GEOM, i) for i in g.pedestals]
    doc = ET.fromstring(g.mjcf)
    meshes = {x.attrib['name']: x for x in doc.find('asset').findall('mesh')}
    platform = meshes['task_raised_platform_mesh']; bottle = meshes['task_bottle_prism_mesh']
    a, b = refreshed_vertices(np.fromstring(platform.attrib['vertex'], sep=' ').reshape(-1, 3),
                              np.fromstring(bottle.attrib['vertex'], sep=' ').reshape(-1, 3))
    platform.set('vertex', ' '.join(map(str, a.ravel())))
    bottle.set('vertex', ' '.join(map(str, b.ravel())))
    g.mjcf = ET.tostring(doc, encoding='unicode')
    g.m = mujoco.MjModel.from_xml_string(g.mjcf); g.d = mujoco.MjData(g.m)
    gid = lambda n: mujoco.mj_name2id(g.m, mujoco.mjtObj.mjOBJ_GEOM, n)
    g.geoms = [(gid(name), link) for name, link in names]
    g.pedestals = [gid(name) for name in static]
    g.qadr = [g.m.jnt_qposadr[mujoco.mj_name2id(g.m, mujoco.mjtObj.mjOBJ_JOINT, n)]
              for n in g.joint_names[:7] + ['openarm_left_finger_joint1', 'openarm_left_finger_joint2']]
    g.site = mujoco.mj_name2id(g.m, mujoco.mjtObj.mjOBJ_SITE, 'reviewed_tcp')
    g.pairs = [(a, b, an, bn) for i, (a, an) in enumerate(g.geoms) for b, bn in g.geoms[i+1:]
               if frozenset((an, bn)) not in g.excluded]
    g.indices = {geom: i for i, (geom, _) in enumerate(g.geoms)}
    g.pair_a = np.array([g.indices[a] for a, _, _, _ in g.pairs])
    g.pair_b = np.array([g.indices[b] for _, b, _, _ in g.pairs])
    g.static_boxes = None; g.task_bottle_geom = gid('task_bottle')
    g.task_scene_config = dict(FACTS); g.task_finger_contact_authorized = False
    return g
