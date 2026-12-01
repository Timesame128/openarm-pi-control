"""Expand reviewed official geometry with system ROS/xacro; no hardware launch."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    xml = xacro.process_file(str(a.root/'pi_left_adapter_20261019/left_arm_tcp.urdf.xacro')).toxml()
    tree = ET.fromstring(xml)
    if tree.findall('ros2_control') or any('right' in j.get('name', '') for j in tree.findall('joint')):
        raise ValueError('Geometry must contain no hardware component and no right arm')
    share = Path(get_package_share_directory('openarm_description'))
    for mesh in tree.findall('.//mesh'):
        value = mesh.get('filename')
        prefix = 'package://openarm_description/'
        if not value.startswith(prefix):
            raise ValueError('Unexpected mesh package')
        mesh.set('filename', str(share/value[len(prefix):]))
        if not Path(mesh.get('filename')).is_file():
            raise ValueError('Missing official mesh')
    out = ET.tostring(tree, encoding='unicode')
    (a.output/'geometry.urdf').write_text(out, encoding='utf-8')
    srdf = Path(get_package_share_directory('openarm_bimanual_moveit_config'))/'config/openarm_v2.0/openarm_bimanual.srdf'
    pairs = [dict(e.attrib) for e in ET.parse(srdf).getroot().findall('disable_collisions')
             if e.get('link1', '').startswith('openarm_left_') and e.get('link2', '').startswith('openarm_left_')]
    meshes = {m.get('filename'): hashlib.sha256(Path(m.get('filename')).read_bytes()).hexdigest()
              for m in tree.findall('.//collision/geometry/mesh')}
    profile = a.root/'pi_left_libero_contract_20261020'
    manifest = json.loads((profile/'ACTIVE_PROFILE.json').read_text(encoding='utf-8'))
    for name, expected in manifest['files'].items():
        if hashlib.sha256((profile/name).read_bytes()).hexdigest() != expected:
            raise ValueError('Active profile hash mismatch: '+name)
    record = dict(schema='openarm_offline_geometry_provenance_v1', hardware_control=False,
                  source_xacro=str(a.root/'pi_left_adapter_20261019/left_arm_tcp.urdf.xacro'),
                  expanded_urdf_sha256=hashlib.sha256(out.encode()).hexdigest(),
                  official_srdf=str(srdf), disabled_self_collision_pairs=pairs,
                  collision_mesh_sha256=meshes, active_profile_hashes_verified=len(manifest['files']),
                  active_profile_sha256=hashlib.sha256((profile/'ACTIVE_PROFILE.json').read_bytes()).hexdigest(),
                  python_dependency_sha256={str(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in
                      [a.root/'pi_left_adapter_20261019/adapter.py']+[profile/n for n in manifest['files'] if n.endswith('.py')]})
    (a.output/'geometry_provenance.json').write_text(json.dumps(record, indent=2), encoding='utf-8')
    print(json.dumps(dict(passed=True, output=str(a.output), mesh_files=len(meshes), hardware_control=False)))


if __name__ == '__main__':
    main()
