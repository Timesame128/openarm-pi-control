"""Explicit nested-node COLLADA triangles for the original fixed body asset.

COLLADA writes column-vector matrices in row-major text order. Parent and child
are composed by postmultiplication; unsupported transforms/topology fail closed.
Units are applied by the calling URDF, matching its original mesh scale.
"""
import xml.etree.ElementTree as ET
import numpy as np
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def nested_dae_triangles(path):
    tree=ET.parse(path);geometries={g.get('id'):g for g in tree.findall('.//c:geometry',NS)};parts=[]
    def visit(node,parent):
        local=np.eye(4)
        for elem in node:
            kind=elem.tag.split('}')[-1]
            if kind=='matrix':
                T=np.fromstring(elem.text,sep=' ').reshape(4,4)
                if not np.allclose(T[3],[0,0,0,1],atol=1e-12):raise ValueError('Non-affine COLLADA matrix')
                local=local@T
            elif kind in ('translate','rotate','scale','skew','lookat','instance_node'):
                raise ValueError('Unsupported fixed asset node element: '+kind)
        world=parent@local
        for instance in node.findall('c:instance_geometry',NS):
            mesh=geometries[instance.get('url').lstrip('#')].find('c:mesh',NS)
            v=mesh.find('c:vertices/c:input[@semantic="POSITION"]',NS).get('source').lstrip('#')
            source=mesh.find("c:source[@id='"+v+"']",NS);accessor=source.find('c:technique_common/c:accessor',NS)
            if accessor is not None and int(accessor.get('stride','1'))!=3:raise ValueError('Expected XYZ source stride')
            points=np.fromstring(source.find('c:float_array',NS).text,sep=' ').reshape(-1,3)
            if mesh.findall('c:polylist',NS) or mesh.findall('c:polygons',NS):raise ValueError('Non-triangle body asset')
            for primitive in mesh.findall('c:triangles',NS):
                inputs=primitive.findall('c:input',NS);stride=max(int(i.get('offset')) for i in inputs)+1
                offset=int(next(i for i in inputs if i.get('semantic')=='VERTEX').get('offset'))
                ids=np.fromstring(primitive.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,stride)[:,offset].reshape(-1,3)
                if len(ids)!=int(primitive.get('count')):raise ValueError('Triangle count mismatch')
                parts.append((points[ids],world.copy()))
        for child in node.findall('c:node',NS):visit(child,world)
    for scene in tree.findall('.//c:visual_scene',NS):
        for node in scene.findall('c:node',NS):visit(node,np.eye(4))
    if not parts:raise ValueError('No nested triangle geometry')
    return parts
