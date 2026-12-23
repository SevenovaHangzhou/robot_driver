"""Rebuild the default model from the approved preview without additional wheel rotation."""
from pathlib import Path
from copy import deepcopy
import json,hashlib
import xml.etree.ElementTree as ET
import numpy as np
from model_geometry import frames, rotation, set_origin, transform
from inertial_353 import apply as apply_inertial_353
from visual_352 import apply as apply_visual_352
from shell_v6 import apply as apply_shells
import yaml
ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'preview/chassis_head_20261124'
TOOL0_Z_M = 0.2087  # link7 to tool0, metres

# Camera pose relative to the intersection of the two J1 axes. XYZ axes
# follow base_link; the intersection translates with the carriage.
CHEST_XYZ_M = np.array([.126073813473, .059999764642, -.163683808459])
CHEST_QUAT_XYZW = np.array([0., .573576436, 0., .819152044])

# ELECTRI-309: measured directly in base_link, not in the moving carriage.
REAR_CAMERA_XYZ_M = [-0.201360, -0.060000, 0.702888]
REAR_CAMERA_QUAT_XYZW = [-0.139173101, 0., 0.990268069, 0.]

# ELECTRI-269 (field check 2026-12-09): at the electrical upper limit updown = +0.017 m the
# carriage still clears the upper mechanical stop by about 20 mm, so the lift zero is 20 mm
# lower than the approved preview. Everything mounted on arm_carriage moves with it.
UPDOWN_ORIGIN_Z_M = 1.6429011602730945  # preview 1.6629011602730945


def j1_reference(fk):
    left, right = (fk[name + '_link1'] for name in ('left', 'right'))
    lines = np.column_stack((left[:3, 2], -right[:3, 2]))
    distances, _, rank, _ = np.linalg.lstsq(lines, right[:3, 3] - left[:3, 3], rcond=None)
    points = [frame[:3, 3] + distance * frame[:3, 2]
              for frame, distance in zip((left, right), distances)]
    if rank != 2 or max(distances) >= 0 or np.linalg.norm(points[0] - points[1]) > 1e-8:
        raise ValueError('Cannot locate the intersection of the negative J1 axes')
    result = fk['base_link'].copy()
    result[:3, 3] = np.mean(points, axis=0)
    return result


def set_chest_camera(model):
    from scipy.spatial.transform import Rotation
    fk = frames(model)
    target = np.eye(4)
    target[:3, 3] = CHEST_XYZ_M
    target[:3, :3] = Rotation.from_quat(CHEST_QUAT_XYZW).as_matrix()
    joint = model.find("joint[@name='chest_camera_left_fixed']")
    parent = joint.find('parent').get('link')
    set_origin(joint, np.linalg.solve(fk[parent], j1_reference(fk) @ target))


def add_rear_camera(model):
    from scipy.spatial.transform import Rotation
    ET.SubElement(model, 'link', name='rear_camera')
    joint = ET.SubElement(model, 'joint', name='rear_camera_fixed', type='fixed')
    ET.SubElement(joint, 'parent', link='base_link')
    ET.SubElement(joint, 'child', link='rear_camera')
    rpy = Rotation.from_quat(REAR_CAMERA_QUAT_XYZW).as_euler('xyz')
    ET.SubElement(joint, 'origin', xyz=' '.join(f'{x:.6f}' for x in REAR_CAMERA_XYZ_M),
                  rpy=' '.join(f'{angle:.16g}' for angle in rpy))


def install_wrist_sensor(model, side):
    """Reproduce the link7 → sensor → tool/TCP chain approved in #43."""
    name = f'{side}_ft_sensor_link'
    link = model.find(f"link[@name='{name}']")
    for kind in ('visual', 'collision'):
        body = ET.SubElement(link, kind)
        ET.SubElement(ET.SubElement(body, 'geometry'), 'mesh',
                      filename=f'package://robot_description/mesh/tools/dual_10cup/{name}.stl')
        if kind == 'visual':
            material = ET.SubElement(body, 'material', name=name+'_color')
            ET.SubElement(material, 'color', rgba='0.86 0.50 0.16 1')
    mount = model.find(f"joint[@name='{side}_ft_sensor_fixed']")
    depth = {'left': '0.0914999999999811', 'right': '0.0914999999999769'}[side]
    mount.find('origin').attrib.update(xyz='0 0 '+depth, rpy='0 0 0')
    mount.find('parent').set('link', side+'_link7')
    mount.insert(0, ET.Comment(' F/T sensor is installed between link7 and the tool. '))
    tool = model.find(f"joint[@name='{side}_tool_fixed']")
    # Publish the sensor mount before the tool joint, as in the canonical URDF.
    model.remove(tool)
    model.insert(list(model).index(mount)+1, tool)
    tcp = model.find(f"joint[@name='{side}_tool0_fixed']")
    for joint, offset in ((tool, '0.0072'), (tcp, '0.1172')):
        joint.find('parent').set('link', name)
        joint.find('origin').set('xyz', '0 0 '+offset)


def build(root=ROOT):
    source=root/'preview/chassis_head_20261124'
    model=ET.parse(source/'urdf/preview_corrected.urdf').getroot()
    for i in range(1, 5):
        joint = model.find(f"joint[@name='wheel{i}_joint']")
        link = model.find(f"link[@name='wheel{i}']")
        # Re-express the hub frame. Front and rear mounts face opposite ways.
        old_T_hub = np.eye(4)
        old_T_hub[:3, :3] = rotation((0, -np.pi / 2, 0))
        set_origin(joint, transform(joint.find('origin')) @ old_T_hub)
        for item in link:
            if item.tag in ('visual', 'collision', 'inertial'):
                set_origin(item, old_T_hub.T @ transform(item.find('origin')))
    for side in ('left', 'right'):
        path = f'mesh/tools/dual_10cup/{side}_tool_link.stl'
        install_wrist_sensor(model, side)
        link = model.find(f"link[@name='{side}_tool_link']")
        for kind in ('visual', 'collision'):
            link.find(f'{kind}/geometry/mesh').set('filename', 'package://robot_description/' + path)
    visuals = apply_visual_352(model, root)
    shells = apply_shells(model, root)
    inertials = apply_inertial_353(model, root)
    # 12-01 calibration: H2_T_mid360 = H2_T_left_eye @ inverse(mid360_T_left_eye).
    lidar = model.find("joint[@name='mid360_joint']/origin")
    lidar.set('xyz', '0.062014214333454554 0.066689150155830129 -0.010834970764795275')
    lidar.set('rpy', '-1.5605701801944774 -0.015680667179376107 -0.36617725872285517')
    model.find("joint[@name='updown']/origin").set(
        'xyz', f'0.10221702907332161 -4.6924356516980034e-06 {UPDOWN_ORIGIN_Z_M!r}')
    set_chest_camera(model)
    add_rear_camera(model)
    # #42 supersedes the mounting pose in the historical preview.
    model.find("joint[@name='lidar_rear_fixed']/origin").attrib.update(
        xyz='-0.139435011628 0.003287392831 1.523735638638',
        rpy='-3.138044451580366 -0.011508718540943 3.122742992948500')
    # The command-interface renderer reads the same limits file as the model builder.
    head_limits = yaml.safe_load((root/'config/joint_limits_alfav3_mobile.yaml').read_text())['joints']
    for name in ('H1_joint', 'H2_joint'):
        limit = model.find(f"joint[@name='{name}']/limit")
        for attr in ('lower', 'upper'):
            limit.set(attr, str(head_limits[name][f'{attr}_position_rad']))
    for variant in ['canonical','visual','collision']:
        m=deepcopy(model)
        for link in m.findall('link'):
            if variant!='canonical':
                for child in link.findall('collision' if variant=='visual' else 'visual'):link.remove(child)
        path=root/('urdf/robot_alfav3_mobile.urdf' if variant=='canonical' else f'urdf/variants/robot_{variant}.urdf')
        ET.indent(m,space='  ');ET.ElementTree(m).write(path,encoding='utf-8',xml_declaration=True)
    approved_boxes = root/'config/carriage_assembly/approved_fixed_body_boxes.yaml'
    (root/'config/curobo/fixed_body_boxes.yaml').write_bytes(approved_boxes.read_bytes())
    boxes = yaml.safe_load(approved_boxes.read_text())['cuboids']
    box_ids = '/'.join(box['name'].removeprefix('base_box_') for box in boxes)
    (root/'config/curobo/collision_spheres.yaml').write_bytes(
        (source/'config/curobo/collision_spheres.preview.yaml').read_bytes()
    )
    rev='visual352-inertia353-20261130'
    for name,field in [('config/model_variants.yaml','revision'),('config/motion_scope.yaml','model_revision'),('config/poses/home.yaml','model_revision'),('config/poses/stow.yaml','model_revision')]:
        p=root/name;d=yaml.safe_load(p.read_text());d[field]=rev;p.write_text(yaml.safe_dump(d,sort_keys=False,allow_unicode=True))
    p=root/'config/alfav3_mobile_manifest.json';d=json.loads(p.read_text());d.update(revision=rev,link_count=len(model.findall('link')),movable_joint_count=sum(j.get('type')!='fixed' for j in model.findall('joint')),fixed_box_count=len(boxes))
    ss=yaml.safe_load((root/'config/curobo/collision_spheres.yaml').read_text())['collision_spheres'];d['sphere_count']=sum(len(x) for x in ss.values())
    d['default_model_source']={'urdf':'preview/chassis_head_20261124/urdf/preview_corrected.urdf','preview_commit':'2a7141b52db75b7c5f8cca43d534cf3d94f29352','wheel_orientation':'zero-pose wheel geometry from approved preview; wheel hub local Z aligned to axle','limitations':'head sphere fit candidate; chest camera has no sphere representation; some source inertia uses old provisional fallback; not full planning/dynamics validation'}
    d['collision_scope']=f'232 unchanged arm/carriage spheres + 7 candidate head spheres; {len(boxes)} approved base_link boxes; chest camera has mesh but no spheres; not a conservative coverage or dynamics certificate'
    d['composition']['head_and_sensors']='approved v3.4.2 mapped TF/meshes from preview; original arm kinematics retained'
    d['composition']['rear_camera'] = dict(parent='base_link', xyz_m=REAR_CAMERA_XYZ_M,
                                          quaternion_xyzw=REAR_CAMERA_QUAT_XYZW, physical_mesh=None)
    d['composition']['base_collision']=f'base_link boxes {box_ids}'
    d['head_collision_fit']={k:v for k,v in d['head_collision_fit'].items() if k=='arm_carriage'}
    d['candidate_head_collision_fit']={'source':'preview/chassis_head_20261124/config/curobo/collision_spheres.preview.yaml','method':'vertex clusters plus 1mm; candidate, not full collision validation'}
    for i in range(1,5):
        d['joint_overrides'][f'steer{i}_joint']='Approved preview mount and orientation, without additional +90deg correction'
    d['joint_overrides']['updown'] = (
        f'Origin z {UPDOWN_ORIGIN_Z_M} m, 20 mm below the approved preview (ELECTRI-269 field check: '
        'carriage clears the upper stop by ~20 mm at +0.017 m); travel unchanged')
    d['composition']['tool_link_geometry_inertia_and_ft_sensors'] = (
        'robot_v3.5.2 dual-circuit ten-cup visual and collision meshes; '
        'tool inertia included in link7 per robot_v3.5.3; link7 -> FT sensor -> tool and TCP (#43)')
    for side in ('left', 'right'):
        mesh = f'mesh/tools/dual_10cup/{side}_ft_sensor_link.stl'
        d['mesh_sources'][mesh] = dict(commit='8be3b8d5254af0ec64a82a453c11bb722ac9d491',
                                       path=mesh, sha256=hashlib.sha256((root/mesh).read_bytes()).hexdigest())
        d['joint_reparents'][side+'_ft_sensor_fixed'] = side+'_link7'
        for suffix in ('_tool_fixed', '_tool0_fixed'):
            d['joint_reparents'][side+suffix] = side+'_ft_sensor_link'
        tcp = d['composition']['tcp'][side]
        tcp['xyz_m'] = [0, 0, TOOL0_Z_M]
        tcp['j6_axis_distance_m'] = TOOL0_Z_M
    d['composition']['rigid_body_inertias'] = inertials
    d['composition']['body_visuals'] = 'robot_v3.5.2 base, carriage and 14 arm STL; original body collision elements retained'
    d['composition']['arm_joint1_to_7_and_geometry'] = 'github_description joint and collision geometry; visual meshes from robot_v3.5.2'
    d['composition']['external_shells'] = '15 v6 visual covers; both link7 visuals and collision restored from the current production model'
    for part in shells['parts'].values():
        d['mesh_sources'][part['mesh']] = dict(package='v6_20261208', path='meshes/shells/'+Path(part['mesh']).name, sha256=part['sha256'])
    for part in visuals.values():
        d['mesh_sources'][part['mesh']] = dict(package='robot_v3.5.2', path=part['source_path'], sha256=part['sha256'])
    for a in d['artifacts'].values():a['sha256']=hashlib.sha256((root/a['path']).read_bytes()).hexdigest()
    p.write_text(json.dumps(d,indent=2,ensure_ascii=False)+'\n')
    paths=sorted({m.get('filename').removeprefix('package://robot_description/') for m in model.findall('.//mesh')})
    p=root/'config/mesh_assets.json';p.write_text(json.dumps({'entry':'urdf/robot_alfav3_mobile.urdf','files':paths,'sha256':{x:hashlib.sha256((root/x).read_bytes()).hexdigest() for x in paths}},indent=2)+'\n')

if __name__=='__main__':build()
