"""Render saved feedback with official geometry. No robot connection or commands."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
import time
import uuid
from xml.etree import ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from mpl_toolkits.mplot3d import proj3d
import numpy as np
from scipy.spatial.transform import Rotation

REPO = Path(__file__).resolve().parents[3]
FIELD_ROOT = Path(os.environ.get('OPENARM_ROBOT_ROOT', Path.home() / 'openarm_reproduce_20261017')).expanduser()
ADAPTER = REPO / 'config/export-runtime/pi_left_adapter_20261019'
sys.path.insert(0, str(ADAPTER))
from adapter import BASE, TCP, JOINTS, LeftArmModel, origin


def stl_triangles(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f'Incomplete STL: {path}')
    count = struct.unpack_from('<I', data, 80)[0]
    if count < 1 or len(data) != 84 + 50 * count:
        raise ValueError(f'Expected binary STL: {path}')
    records = np.frombuffer(data, offset=84, count=count,
                            dtype=[('normal', '<f4', 3), ('vertices', '<f4', (3, 3)),
                                   ('attribute', '<u2')])
    vertices = records['vertices'].astype(float)
    if not np.isfinite(vertices).all():
        raise ValueError(f'Nonfinite STL: {path}')
    return vertices


def link_poses(root, values):
    poses = {BASE: np.eye(4)}
    centers = {}
    pending = list(root.findall('joint'))
    while pending:
        progress = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            if child == BASE:
                pending.remove(joint)
                progress = True
                continue
            if parent not in poses:
                continue
            pose = poses[parent] @ origin(joint.find('origin'))
            name = joint.get('name')
            if joint.get('type') == 'revolute':
                centers[name] = pose[:3, 3].copy()
                axis = np.array([float(x) for x in joint.find('axis').get('xyz').split()])
                move = np.eye(4)
                move[:3, :3] = Rotation.from_rotvec(axis * values.get(name, 0.)).as_matrix()
                pose = pose @ move
            elif joint.get('type') != 'fixed':
                raise ValueError('Unsupported joint type')
            poses[child] = pose
            pending.remove(joint)
            progress = True
        if not progress:
            raise ValueError('Unresolved geometry tree')
    return poses, centers


def draw_meshes(ax, root, poses, package):
    sources = []
    for link in root.findall('link'):
        name = link.get('name')
        if name not in poses:
            continue
        is_finger = name in ('openarm_left_ee_link1', 'openarm_left_ee_link2')
        for collision in link.findall('collision'):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                raise ValueError('Expected official collision mesh')
            uri = mesh.get('filename')
            prefix = 'package://openarm_description/'
            if not uri.startswith(prefix):
                raise ValueError('Unexpected mesh package')
            path = (package / uri[len(prefix):]).resolve()
            path.relative_to(package.resolve())
            triangles = stl_triangles(path)
            scale = np.array([float(v) for v in mesh.get('scale', '1 1 1').split()])
            pose = poses[name] @ origin(collision.find('origin'))
            vertices = (triangles * scale) @ pose[:3, :3].T + pose[:3, 3]
            normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
            light = np.array([.4, -.5, .8]); light /= np.linalg.norm(light)
            shade = .45 + .5 * np.abs(normals @ light)
            color = np.array([.42, .48, .56]) if is_finger else np.array([.25, .42, .57])
            colors = np.column_stack([shade[:, None] * color, np.full(len(vertices), .25 if is_finger else 1.)])
            ax.add_collection3d(Poly3DCollection(vertices, facecolors=colors, linewidths=0))
            sources.append({'link': name, 'path': str(path),
                            'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                            'finger_angle_is_nominal_zero': is_finger})
    return sources


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--measurement', required=True, type=Path)
    parser.add_argument('--description', type=Path,
                        default=Path('/home/timesame/ros2_ws/src/openarm_description'))
    args = parser.parse_args()
    record = json.loads(args.measurement.read_text())
    if (record.get('schema') != 'openarm_left_physical_measurement_v1'
            or record.get('arm_side') != 'left' or record.get('source_audit_passed') is not True
            or record.get('hardware_control') is not False or record.get('actions_executed') != 0
            or record.get('feedback_stable') is not True):
        raise ValueError('Need stable audited left-arm read-only feedback')
    import xacro
    source = ADAPTER / 'left_arm_tcp.urdf.xacro'
    document = xacro.process_file(str(source))
    xml = document.toxml()
    if hashlib.sha256(xml.encode()).hexdigest() != record['urdf_sha256']:
        # Older measurements hashed Xacro's generated filename comment as well as the geometry.
        original = Path.home() / 'openarm_reproduce_20261017' / ADAPTER.name / source.name
        for node in document.childNodes:
            if node.nodeType == node.COMMENT_NODE and 'autogenerated by xacro from ' in node.data:
                node.data = node.data.replace(str(source), str(original), 1)
                break
        xml = document.toxml()
    model = LeftArmModel(xml)
    if model.urdf_sha256 != record['urdf_sha256']:
        raise ValueError('Measurement and current official geometry differ')
    q = model.check_q(np.asarray(record['motor_median_rad'], float)[:7])
    root = ET.fromstring(xml)
    zero, zcenters = link_poses(root, dict(zip(JOINTS, np.zeros(7))))
    current, centers = link_poses(root, dict(zip(JOINTS, q)))
    if (not np.allclose(current[TCP], model.fk(q), atol=1e-10)
            or not np.allclose(current[TCP], record['provisional_base_tcp_matrix'], atol=1e-10)):
        raise ValueError('Rendered geometry disagrees with audited FK snapshot')
    out = FIELD_ROOT / '数据与回放/姿态核查/runs' / (
        time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    out.mkdir(parents=True, exist_ok=False)
    (out / 'measurement.json').write_text(json.dumps(record, indent=2) + '\n')
    fig = plt.figure(figsize=(15, 8.2), facecolor='white')
    sources = None
    for index, (poses, joints, title) in enumerate([
            (zero, zcenters, 'URDF q = 0\nGeometric reference only'),
            (current, centers, 'Saved encoder pose\nProvisional q = motor angle')], 1):
        ax = fig.add_subplot(1, 3, index, projection='3d')
        sources = draw_meshes(ax, root, poses, args.description)
        a, b = joints[JOINTS[0]], poses[TCP][:3, 3]
        ax.scatter(*a, c='#d97706', s=40, depthshade=False)
        ax.scatter(*b, c='#dc2626', s=45, marker='x', depthshade=False)
        ax.set(xlim=(-.18, .18), ylim=(-.07, .29), zlim=(-.65, .08),
               xlabel='Base X (m)', ylabel='Base Y (m)', zlabel='Base Z (m)', title=title)
        ax.set_box_aspect((.36, .36, .73)); ax.view_init(elev=12, azim=32)
        ax.set_xticks([-.1, 0, .1]); ax.set_yticks([0, .1, .2])
        for point, label, location, color in [
                (a, 'A: J1 axis center', (.02, .88), '#92400e'),
                (b, 'B: nominal TCP', (.50, .12), '#b91c1c')]:
            px, py, _ = proj3d.proj_transform(*point, ax.get_proj())
            ax.annotate(label, xy=(px, py), xytext=location, textcoords='axes fraction',
                        color=color, fontsize=10,
                        arrowprops={'arrowstyle': '->', 'color': color, 'lw': 1.4},
                        bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .85})
        ax.tick_params(labelsize=8); ax.grid(alpha=.15)
    ax = fig.add_subplot(1, 3, 3)
    chain = np.array([centers[j] for j in JOINTS] + [current[TCP][:3, 3]])
    a, b = chain[0], chain[-1]
    # Schematic table location is deliberately not an installation measurement.
    table_z = -.65
    ax.plot(chain[:, 1] * 1000, chain[:, 2] * 1000, 'o-', color='#2563eb', lw=3, ms=5)
    ax.scatter(a[1] * 1000, a[2] * 1000, c='#d97706', s=55, zorder=5)
    ax.scatter(b[1] * 1000, b[2] * 1000, c='#dc2626', marker='x', s=65, zorder=5)
    ax.annotate('A: J1 shaft center', xy=a[[1, 2]] * 1000, xytext=(-35, 35),
                textcoords='offset points', color='#92400e', fontsize=11)
    ax.annotate('B: nominal TCP', xy=b[[1, 2]] * 1000, xytext=(-65, 12),
                textcoords='offset points', color='#b91c1c', fontsize=11)
    for x, height, label, color in [(-35, a[2], 'hA', '#d97706'),
                                    (225, b[2], 'hB', '#dc2626')]:
        ax.annotate('', xy=(x, height * 1000), xytext=(x, table_z * 1000),
                    arrowprops={'arrowstyle': '<->', 'color': color, 'lw': 1.8})
        ax.text(x + 7, (height + table_z) * 500, label, color=color, fontsize=12)
        ax.plot([x, a[1] * 1000 if label == 'hA' else b[1] * 1000],
                [height * 1000] * 2, '--', color=color, lw=1)
    ax.axhline(table_z * 1000, c='#6b7280', ls='--')
    ax.text(100, table_z * 1000 - 30, 'Table position is schematic', ha='center', fontsize=8)
    drop = float(a[2] - b[2])
    ax.set(xlim=(-70, 270), ylim=(-710, 85), xlabel='Base Y (mm)', ylabel='Base Z (mm)',
           title='Two vertical heights to measure\nKeep the arm in the same pose')
    ax.set_aspect('equal'); ax.grid(alpha=.15)
    fig.suptitle('Left arm pose review - joint zero and installed frame UNVERIFIED', fontsize=16, y=.96)
    fig.text(.04, .045, 'Official simplified collision meshes. Finger outlines use nominal zero angles; opening is not rendered from the motor.\n'
             'B is the CAD tool reference; a physical fingertip midpoint is an approximate comparison.\n'
             f'Provisional model A-to-B vertical drop: {drop * 1000:.1f} mm. This is calculated, not physically measured.', fontsize=10)
    fig.subplots_adjust(left=.015, right=.985, top=.85, bottom=.16, wspace=.2)
    fig.savefig(out / 'pose_comparison.png', dpi=150)
    plt.close(fig)
    report = {'schema': 'openarm_left_pose_review_v1', 'measurement_source': str(args.measurement),
              'hardware_control': False, 'actions_executed': 0, 'execution_eligible': False,
              'urdf_sha256': model.urdf_sha256, 'rendered_fk_matches_snapshot': True,
              'joint_angles_deg': np.rad2deg(q).tolist(),
              'A_j1_center_base_m': a.tolist(), 'B_nominal_tcp_base_m': b.tolist(),
              'provisional_A_to_B_vertical_drop_mm': drop * 1000,
              'zero_base_tcp_matrix': zero[TCP].tolist(),
              'current_base_tcp_matrix': current[TCP].tolist(),
              'mesh_sources': sources,
              'pending': ['physical_pose_comparison', 'joint_zero_and_direction',
                          'installation_height_and_orientation', 'physical_tool_reference',
                          'policy_world_alignment'],
              'table_height_known': False, 'motor_to_joint_identity_is_verified': False,
              'note': 'Two heights are a coarse geometry check, not a full rigid-frame or zero calibration.'}
    (out / 'pose_review.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'output': str(out), 'rendered_fk_matches_snapshot': True,
                      'provisional_drop_mm': drop * 1000, 'actions_executed': 0}))


if __name__ == '__main__':
    main()
