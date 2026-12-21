"""Import v6 covers, retaining the production wrists and all frame definitions."""
from pathlib import Path
import numpy as np
import argparse, hashlib, json, shutil
import xml.etree.ElementTree as ET
from model_geometry import transform, set_origin

ROOT=Path(__file__).resolve().parents[1]
FILE='config/shell_visuals_v6.json'
def ingest(pkg):
    urdf=pkg/'urdf/alfav3_mobile_1124_compat.urdf'
    source=ET.parse(urdf)
    check=json.loads((pkg/'shell_collisions_v6.json').read_text())
    assert hashlib.sha256(urdf.read_bytes()).hexdigest()==check['output_urdf_sha256']
    parts={}
    for link in source.findall('link'):
        src=link.get('name')
        for collider in link.findall('collision'):
            mesh=collider.find('geometry/mesh')
            if mesh is None or '/shells/' not in mesh.get('filename'):continue
            if src in ('left_link7', 'right_link7'):
                continue
            path=pkg/'meshes/shells'/f'{src}.stl'
            dest=ROOT/'mesh/shells_v6'/path.name
            dest.parent.mkdir(exist_ok=True)
            assert path.stat().st_size==84+50*check['per_link'][src]['triangles']
            shutil.copyfile(path,dest)
            target=src
            pose=transform(collider.find('origin'))
            if src=='updown_link':
                joint=source.find("joint[@name='arm_carriage_to_updown_link']")
                assert joint.get('type')=='fixed' and joint.find('parent').get('link')=='arm_carriage'
                target='arm_carriage'
                pose=transform(joint.find('origin'))@pose
            parts[target]=dict(mesh=str(dest.relative_to(ROOT)),sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),T=pose.tolist())
    assert len(parts)==15
    (ROOT/FILE).write_text(json.dumps(dict(source_urdf=check['output_urdf_sha256'],parts=parts),indent=2)+'\n')

def apply(model,root):
    record=json.loads((root/FILE).read_text())
    if {'left_link7', 'right_link7'} & record['parts'].keys():
        raise ValueError('The approved wrist geometry must not include v6 covers')
    for n,part in record['parts'].items():
        node=model.find(f"link[@name='{n}']")
        shell=ET.Element('visual',name=n+'_shell')
        set_origin(shell,np.asarray(part['T']))
        ET.SubElement(ET.SubElement(shell,'geometry'),'mesh',filename='package://robot_description/'+part['mesh'])
        ET.SubElement(ET.SubElement(shell,'material',name=n+'_cover_color'),'color',rgba='0.79 0.83 0.86 1')
        node.insert(list(node).index(node.find('visual'))+1,shell)
    return record

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('package',type=Path)
    ingest(p.parse_args().package)
