"""Apply just the supplied 3.5.3 rigid-body parameters to the motion model."""
from copy import deepcopy
import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np

from model_geometry import frames, transform, set_origin

SOURCE = 'config/inertial_353/source.urdf'
SOURCE_SHA = '8963662b31939001095b82ad1653bf4796dba4a1fc2f57846d5fc57e8ba9227d'


def tensor(inertial):
    a = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
    return np.array([[a['ixx'], a['ixy'], a['ixz']],
                     [a['ixy'], a['iyy'], a['iyz']],
                     [a['ixz'], a['iyz'], a['izz']]])


def apply(model, root):
    content = (root / SOURCE).read_bytes()
    audit = json.loads((root/'config/inertial_353/verification.json').read_text(encoding='utf-8-sig'))
    if hashlib.sha256(content).hexdigest() != SOURCE_SHA or audit['output_urdf_sha256'] != SOURCE_SHA:
        raise ValueError('Unexpected 3.5.3 inertial source')
    source = ET.fromstring(content)
    old_fk, src_fk = frames(model), frames(source)
    applied = []
    links = {l.get('name'): l for l in model.findall('link')}
    for link in source.findall('link'):
        name = link.get('name')
        element = link.find('inertial')
        if element is None:
            continue
        target = 'arm_carriage' if name == 'updown_link' else name
        if target in applied:
            raise ValueError(f'Two source inertias map to {target}')
        new = deepcopy(element)
        # Both URDFs describe the same physical link. Express the source COM
        # frame in the target link, keeping its centroidal tensor in that frame.
        # No parallel-axis shift is required for a tensor about the same COM.
        if name == 'updown_link':
            change = np.linalg.solve(src_fk['arm_carriage'], src_fk[name])
        elif name == 'suspension_link':
            a = np.linalg.solve(old_fk['base_link'], old_fk[target])
            b = np.linalg.solve(src_fk['base_link'], src_fk[name])
            change = np.linalg.solve(a, b)
        else:
            # Named axes here differ only by the source exporter rounding.
            if not np.allclose(old_fk[target], src_fk[name], atol=3e-6, rtol=0):
                raise ValueError(f'Unexpected axis change at {name}')
            change = None
        if change is not None:
            set_origin(new, change @ transform(element.find('origin')))
        dst = links[target]
        previous = dst.find('inertial')
        if previous is not None:
            dst.remove(previous)
        dst.insert(0, new)
        applied.append(target)
    if len(applied) != audit['inertial_definitions']:
        raise ValueError('Incomplete 3.5.3 inertia import')
    # The tool mass is already included in link7. Do not count it twice.
    for name, owner in audit['fixed_tool_inertias_already_merged_into'].items():
        assert owner in applied and source.find(f"link[@name='{name}']/inertial") is None
        previous = links[name].find('inertial')
        if previous is not None:
            links[name].remove(previous)
    missing = audit['meshed_links_missing_inertia_inherited']
    return dict(source=SOURCE, sha256=SOURCE_SHA, source_inertial_count=len(applied),
                source_recorded_mass_kg=audit['recorded_mass_kg'],
                mapped={'updown_link':'arm_carriage'}, source_missing=missing,
                retained_from_motion=[n for n in missing if links[n].find('inertial') is not None],
                intentionally_merged=audit['fixed_tool_inertias_already_merged_into'])
