"""Export the installed official standard assembly; never launch hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    share=Path(get_package_share_directory('openarm_description'))
    cfg=share/'assets/robot/openarm_v2.0/config'
    source=f'''<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="reviewed_standard_bimanual">
    <xacro:include filename="{share}/assets/robot/openarm_v2.0/urdf/utils/openarm_v20_robot.xacro"/>
    <xacro:property name="config_root" value="{cfg}"/>
    <xacro:property name="preset" value="${{xacro.load_yaml(config_root + '/robot_presets/default_bimanual.yaml')}}"/>
    <xacro:openarm_v20_robot config_root="${{config_root}}" robot_preset="${{preset}}" collapse_internal_empty_links="true" emit_grasp_frame="true"/>
    </robot>'''
    d=xacro.parse(source);xacro.process_doc(d);r=ET.fromstring(d.toxml())
    if r.findall('ros2_control'):raise ValueError('Geometry only')
    hashes={}
    for m in r.findall('.//mesh'):
        old=m.get('filename');prefix='package://openarm_description/'
        if not old.startswith(prefix):raise ValueError('Unexpected package')
        path=share/old[len(prefix):];m.set('filename',str(path))
        hashes[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
    xml=ET.tostring(r,encoding='unicode');(a.output/'assembly.urdf').write_text(xml,encoding='utf-8')
    srdf=Path(get_package_share_directory('openarm_bimanual_moveit_config'))/'config/openarm_v2.0/openarm_bimanual.srdf'
    pairs=[dict(e.attrib) for e in ET.parse(srdf).getroot().findall('disable_collisions')]
    meta=dict(source_preset=str(cfg/'robot_presets/default_bimanual.yaml'),
              assembly_sha256=hashlib.sha256(xml.encode()).hexdigest(),asset_sha256=hashes,
              disabled_collision_pairs=pairs,hardware_control=False,right_arm_read=False,
              operator_statement='standard dual-arm pedestal; right arm enabled but stays entirely on machine right side')
    (a.output/'assembly_provenance.json').write_text(json.dumps(meta,indent=2),encoding='utf-8')
    print(json.dumps(dict(passed=True,output=str(a.output),asset_files=len(hashes))))


if __name__=='__main__':main()
