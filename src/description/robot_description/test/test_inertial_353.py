"""Compare physical tensors, not just XML entries, against the mechanical handoff."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from model_geometry import frames, transform
from inertial_353 import SOURCE, tensor


def test_source_mass_com_and_central_tensor_in_footprint():
    src = ET.parse(ROOT/SOURCE).getroot()
    new = ET.parse(ROOT/'urdf/robot_alfav3_mobile.urdf').getroot()
    audit = json.loads((ROOT/'config/inertial_353/verification.json').read_text())
    reviewed = audit['changes']
    for name, change in reviewed.items():
        node = src.find(f"link[@name='{name}']/inertial/inertia")
        assert {k:float(v) for k,v in node.attrib.items()} == change['after_kg_m2']
    assert len(reviewed) == 13
    home = yaml.safe_load((ROOT/'config/poses/home.yaml').read_text())['positions']
    for q in ({}, home, {**home, 'updown':-.6,'left_joint4':-1.1,'right_joint3':-.65,'H1_joint':.4,'H2_joint':-.15}):
        # The model lift zero is 20 mm below the 3.5.3 source (ELECTRI-269).
        a,b = frames(src,{**q,'updown':q.get('updown',0.)-.02}),frames(new,q)
        count = 0
        for link in src.findall('link'):
            old = link.find('inertial')
            if old is None:
                continue
            name = link.get('name')
            dst = 'arm_carriage' if name == 'updown_link' else name
            current = new.find(f"link[@name='{dst}']/inertial")
            assert float(current.find('mass').get('value')) == float(old.find('mass').get('value'))
            first = np.linalg.solve(a['base_footprint'],a[name]) @ transform(old.find('origin'))
            second = np.linalg.solve(b['base_footprint'],b[dst]) @ transform(current.find('origin'))
            np.testing.assert_allclose(first[:3,3],second[:3,3],atol=3e-6,rtol=0)
            r,s = first[:3,:3],second[:3,:3]
            np.testing.assert_allclose(r@tensor(old)@r.T, s@tensor(current)@s.T, atol=2e-6,rtol=0)
            count += 1
        assert count == 28


def test_all_tensors_physical_and_variants_identical():
    paths = ['urdf/robot_alfav3_mobile.urdf','urdf/variants/robot_visual.urdf','urdf/variants/robot_collision.urdf']
    reference = None
    for path in paths:
        model = ET.parse(ROOT/path)
        entries = {}
        for link in model.findall('link'):
            node = link.find('inertial')
            if node is None:
                continue
            mass = float(node.find('mass').get('value'))
            assert np.isfinite(mass) and mass > 0
            moments = np.linalg.eigvalsh(tensor(node))
            assert moments[0] > 0 and moments[2] <= moments[0]+moments[1]+1e-12, link.get('name')
            entries[link.get('name')] = {x.tag:dict(x.attrib) for x in node}
        if reference is not None:
            assert entries == reference
        reference = entries
