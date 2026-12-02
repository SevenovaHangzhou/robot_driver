"""Import visual geometry only; joint frames, collision and inertial tags belong to the motion model."""
from pathlib import Path
from shutil import copyfile
from hashlib import sha256
import argparse
import json
import xml.etree.ElementTree as ET

from model_geometry import set_origin, transform

CONFIG = 'config/visual_352.json'
ROOT = Path(__file__).resolve().parents[1]
SIDES = ('left', 'right')
BODY = ['base_link', 'arm_carriage'] + [f'{s}_link{i}' for s in SIDES for i in range(1, 8)]
CUPS = [s+'_tool_link' for s in SIDES]


def import_package(package, root):
    """Record the 3.5.2 visuals in their existing motion link frames."""
    source = package / 'urdf/alfav3_mobile_1124_compat.urdf'
    model = ET.parse(source)
    registry = {'source_package': 'robot_v3.5.2', 'source_urdf_sha256': sha256(source.read_bytes()).hexdigest(), 'parts': {}}
    for link in BODY + CUPS:
        source_link = 'updown_link' if link == 'arm_carriage' else link
        visual, = model.findall(f"link[@name='{source_link}']/visual")
        mesh = visual.find('geometry/mesh')
        source_path = mesh.attrib['filename'].removeprefix('package://alfav3_mobile_1124_compat/')
        original = package / source_path
        assert original.is_relative_to(package) and original.is_file()
        path = ('mesh/tools/dual_10cup/' if link in CUPS else 'mesh/visual_352/') + original.name
        (root/path).parent.mkdir(exist_ok=True, parents=True)
        copyfile(original, root/path)
        origin = visual.find('origin')
        origin = {} if origin is None else dict(origin.attrib)
        if source_link != link:
            fixed, = [j for j in model.findall('joint')
                if j.find('parent').get('link') == link and j.find('child').get('link') == source_link]
            if fixed.get('type') != 'fixed':
                raise ValueError('The carriage visual must be rigidly attached')
            mount = ET.Element('visual')
            set_origin(mount, transform(fixed.find('origin')) @ transform(visual.find('origin')))
            origin = dict(mount.find('origin').attrib)
        mat = visual.find('material')
        registry['parts'][link] = dict(source_link=source_link, source_path=source_path, mesh=path,
            sha256=sha256(original.read_bytes()).hexdigest(), origin=origin, scale=mesh.get('scale','1 1 1'),
            material=mat.get('name'), rgba=mat.find('color').attrib['rgba'])
    (root/CONFIG).write_text(json.dumps(registry, ensure_ascii=False, indent=2)+'\n')


def apply(model, root):
    records = json.loads((root/CONFIG).read_text())['parts']
    for name, spec in records.items():
        visual, = model.findall(f"link[@name='{name}']/visual")
        visual.clear()
        if spec['origin']:
            ET.SubElement(visual,'origin',spec['origin'])
        mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh',filename='package://robot_description/'+spec['mesh'])
        if spec['scale'] != '1 1 1':
            mesh.set('scale',spec['scale'])
        ET.SubElement(ET.SubElement(visual,'material',name=spec['material']),'color',rgba=spec['rgba'])
    return records


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('package',type=Path)
    import_package(p.parse_args().package.resolve(), ROOT)
