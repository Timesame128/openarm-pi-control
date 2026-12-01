"""Read original visual Collada metadata only; no scene/device construction."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path('/home/timesame/openarm_reproduce_20261017')
assembly=root/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/assembly/assembly.urdf'
r=ET.fromstring(assembly.read_text());n={'c':'http://www.collada.org/2005/11/COLLADASchema'};result=[]
for name in ['openarm_left_link6','openarm_left_ee_base_link']:
    mesh=r.find("link[@name='"+name+"']/visual/geometry/mesh");path=Path(mesh.get('filename'));tree=ET.parse(path)
    floats=tree.findall('.//c:mesh/c:source/c:float_array',n)
    nodes=tree.findall('.//c:visual_scene/c:node',n)
    result.append(dict(link=name,file=str(path),scale=mesh.get('scale'),asset=ET.tostring(tree.find('c:asset',n),encoding='unicode'),
        arrays=[dict(id=f.get('id'),count=f.get('count'),first_values=(f.text or '').split()[:9]) for f in floats[:3]],
        scene_nodes=[ET.tostring(x,encoding='unicode')[:1300] for x in nodes[:2]],
        geometry_count=len(tree.findall('.//c:geometry',n))))
print(json.dumps(result))
