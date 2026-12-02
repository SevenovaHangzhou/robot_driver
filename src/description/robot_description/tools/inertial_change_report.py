"""Produce link-by-link comparable physical properties. Tensor axes are target link axes, about COM."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from model_geometry import transform
from inertial_353 import tensor

ROOT = Path(__file__).resolve().parents[1]
ENTRY = 'urdf/robot_alfav3_mobile.urdf'
BASE = '4e399fe5d5767c366718f74bf6287038a9674cfb'


def read(model, name):
    el = model.find(f"link[@name='{name}']/inertial")
    if el is None:
        return None
    com = transform(el.find('origin'))
    rot = com[:3, :3]
    central = rot @ tensor(el) @ rot.T
    return dict(mass_kg=float(el.find('mass').get('value')), com_link_mm=(1000*com[:3,3]).tolist(),
                I_com_link_kg_m2=[float(central[i,j]) for i,j in [(0,0),(1,1),(2,2),(0,1),(0,2),(1,2)]])


def report():
    old = ET.fromstring(subprocess.check_output(['git','-C',str(ROOT),'show',f'{BASE}:{ENTRY}']))
    new = ET.parse(ROOT/ENTRY)
    spec = json.loads((ROOT/'config/alfav3_mobile_manifest.json').read_text())['composition']['rigid_body_inertias']
    src = ET.parse(ROOT/spec['source'])
    rows = []
    for l in sorted(new.findall('link'),key=lambda e:e.get('name')):
        n = l.get('name')
        s = 'updown_link' if n=='arm_carriage' else n
        before, after = read(old,n),read(new,n)
        source = src.find(f"link[@name='{s}']/inertial")
        if n in spec['intentionally_merged']:
            status = '计入同侧 link7'
        elif n in spec['source_missing']:
            status = '源缺值，沿用原值' if after else '源缺值，未定义'
        elif source is None:
            status = '参考帧，无独立惯量'
        elif all(np.allclose(after[k],before[k],atol=1e-9,rtol=1e-9) for k in after):
            status = '3.5.3 核对一致'
        else:
            status = '采用 3.5.3'
        rows.append(dict(link=n,source_link=s if source is not None else None, status=status, before=before,after=after))
    return dict(old_revision=BASE, source_urdf_sha256=spec['sha256'],
                source_kg=spec['source_recorded_mass_kg'],source_count=spec['source_inertial_count'],
                before_kg=sum(r['before']['mass_kg'] for r in rows if r['before']),
                after_kg=sum(r['after']['mass_kg'] for r in rows if r['after']),
                inherited_kg=sum(r['after']['mass_kg'] for r in rows if r['link'] in spec['retained_from_motion']),
                tensor_order=['Ixx','Iyy','Izz','Ixy','Ixz','Iyz'],comparison_frame='about COM, in target link axes',
                links=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.write_text(json.dumps(report(),ensure_ascii=False,indent=2)+'\n')
