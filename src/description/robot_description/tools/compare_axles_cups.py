"""Local Viser inspection of the previous Gitea model and the current description."""
import argparse
from functools import lru_cache
from io import BytesIO
from hashlib import sha256
import os
import tempfile
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
import viser
import yaml

from model_geometry import frames, transform

ROOT = Path(__file__).resolve().parents[1]
ENTRY = 'urdf/robot_alfav3_mobile.urdf'
OLD = 'd531c50da1700e6c7a6651dc01ecda793b584ecc'
COLORS = [(112, 187, 174), (238, 179, 110)]


def read(version, path):
    if version:
        return (ROOT / path).read_bytes()
    return subprocess.check_output(['git', '-C', str(ROOT), 'show', f'{OLD}:{path}'])


@lru_cache(None)
def triangles(version, uri, overview=False):
    data = read(version, uri.removeprefix('package://robot_description/'))
    # The repository keeps the original STL. Only the whole-vehicle view gets a
    # smaller render mesh; cache by content so the two copies can share assets.
    cache = None
    if overview:
        cache_dir = Path(os.environ.get('XDG_CACHE_HOME', Path.home()/'.cache')) / 'alfa-urdf-overview-v1'
        cache_dir.mkdir(parents=True, exist_ok=True)
        cache = cache_dir / (sha256(data).hexdigest()+'.npz')
        if cache.is_file():
            with np.load(cache, allow_pickle=False) as part:
                return part['vertices'], part['faces']
    mesh = trimesh.load_mesh(BytesIO(data), file_type='stl', process=False)
    mesh.merge_vertices()
    if overview and len(mesh.faces) > 10500:
        import fast_simplification
        vertices, faces = fast_simplification.simplify(
            np.asarray(mesh.vertices), np.asarray(mesh.faces, dtype=np.int32), target_count=10500)
    else:
        vertices, faces = mesh.vertices, mesh.faces
    vertices, faces = np.asarray(vertices, np.float32), np.asarray(faces, np.uint32)
    if cache is not None:
        with tempfile.NamedTemporaryFile(dir=cache.parent, delete=False) as tmp:
            np.savez(tmp, vertices=vertices, faces=faces)
        Path(tmp.name).replace(cache)
    return vertices, faces


def pose(m):
    return dict(position=m[:3, 3], wxyz=np.roll(Rotation.from_matrix(m[:3, :3]).as_quat(), 1))


def tf_layout(model, fk):
    """Parent-first URDF frames with their true parent-local transforms."""
    parents = {j.find('child').get('link'): j.find('parent').get('link') for j in model.findall('joint')}
    names = {l.get('name') for l in model.findall('link')}
    if set(fk) != names:
        raise ValueError('Incomplete TF inventory')
    paths = {}
    for name, absolute in fk.items():
        parent = parents.get(name)
        paths[name] = f'{paths[parent]}/{name}' if parent else name
        local = np.linalg.solve(fk[parent], absolute) if parent else np.linalg.solve(fk['base_footprint'], absolute)
        yield name, parent, paths[name], local


def start(port):
    models = [ET.fromstring(read(i, ENTRY)) for i in range(2)]
    server = viser.ViserServer(host='127.0.0.1', port=port, label='ALFA · 整车对比')
    server.scene.set_up_direction('+z')

    home_q = yaml.safe_load((ROOT/'config/poses/home.yaml').read_text())['positions']

    @server.on_client_connect
    def connect(client):
        scene, gui = client.scene, client.gui
        gui.configure_theme(control_layout='collapsible', control_width='small', show_share_button=False)
        selection = gui.add_dropdown('视图', ('整车', '右吸盘', '左吸盘', '四轮'))
        posture = gui.add_dropdown('整车姿态', ('Home', '全部关节零位'))
        layer = gui.add_dropdown('网格', ('外观', 'URDF 碰撞'))
        spin = gui.add_slider('行走轮转角（°）', min=-180, max=180, step=1, initial_value=0)
        steer = gui.add_slider('转舵角（°）', min=-90, max=90, step=1, initial_value=0)
        frame_names = sorted({l.get('name') for model in models for l in model.findall('link')})
        with gui.add_folder('整车 TF 坐标系') as tf_controls:
            show_tf = gui.add_checkbox('显示全部 TF 坐标轴', initial_value=True)
            show_edges = gui.add_checkbox('父子连线', initial_value=True)
            tf_labels = gui.add_dropdown('TF 名称', ('选中项', '全部名称', '不显示名称'))
            selected_tf = gui.add_dropdown('查看坐标系', tuple(frame_names), initial_value='right_tool0')
            tf_length = gui.add_slider('轴长（mm）', min=40, max=230, step=10, initial_value=110)
            shell = gui.add_slider('车身不透明度（%）', min=0, max=100, step=10, initial_value=40)
            tf_info = gui.add_markdown('')
        home = gui.add_button('复位视角')
        note = gui.add_markdown('')
        objects = []
        wheel_handles = []

        whole_bounds = None
        tf_sets = []
        whole_meshes = []

        def refresh_tf(_=None):
            if selection.value != '整车':
                return
            detail = []
            with client.atomic():
                for version, (root, edges, handles) in enumerate(tf_sets):
                    root.visible = show_tf.value
                    edges.visible = show_edges.value
                    for name, (axes, label, parent, local) in handles.items():
                        chosen = name == selected_tf.value
                        length = tf_length.value * .001 * (1.4 if chosen else 1.)
                        axes.axes_length = length
                        axes.axes_radius = length * .038
                        axes.origin_radius = length * .066
                        label.visible = tf_labels.value=='全部名称' or (tf_labels.value=='选中项' and chosen)
                        if chosen:
                            xyz = ', '.join(f'{x:.1f}' for x in local[:3,3]*1000)
                            relation = f'{parent} → {name}' if parent else f'{name}（根）'
                            detail.append(f'{"更新前" if version==0 else "更新后"}：`{relation}` · [{xyz}] mm')
                tf_info.content = ('**各车 TF 数：** ' + ' / '.join(str(len(x[2])) for x in tf_sets)
                                   + '　｜　X 红 · Y 绿 · Z 蓝。下列平移相对各自父帧。\n\n'
                                   + '\n\n'.join(detail))
                for mesh in whole_meshes:
                    mesh.visible = shell.value != 0
                    mesh.opacity = shell.value * .01 if shell.value < 100 else None

        def add_tf(key, model, fk, basis):
            handles, lines = {}, []
            root = scene.add_frame(key+'/TF', show_axes=False)
            objects.append(root)
            for name, parent, path, local in tf_layout(model, fk):
                node = key+'/TF/'+path
                axes = scene.add_frame(node, **pose(local), axes_length=.11, axes_radius=.004)
                label = scene.add_label(node+'/name', name, depth_test=False, visible=False,
                                        anchor='bottom-left', font_screen_scale=.77)
                objects.extend((axes,label))
                handles[name] = axes,label,parent,local
                if parent:
                    lines.append([(basis @ fk[parent])[:3,3], (basis @ fk[name])[:3,3]])
            edges = scene.add_line_segments(key+'/TF/links', points=np.array(lines, dtype=np.float32),
                                            colors=(92,109,128), thickness=1.1, thickness_units='screen')
            objects.append(edges)
            tf_sets.append((root,edges,handles))

        def reset_camera():
            wheels = selection.value == '四轮'
            client.camera.up_direction = (0, 0, 1)
            if selection.value=='整车' and whole_bounds is not None:
                low, high = whole_bounds
                center = (low+high)*.5
                ext = (high-low)*.5
                direction = np.array([1., 0, .16])
                direction /= np.linalg.norm(direction)
                up = np.array([-direction[2],0,direction[0]])
                aspect = max(.2, client.camera.aspect)
                fov = np.deg2rad(38)
                distance = abs(direction)@ext + 1.10*max(abs(up)@ext, ext[1]/aspect)/np.tan(fov/2)
                client.camera.look_at = center
                client.camera.position = center+direction*distance
                client.camera.fov = fov
                return
            client.camera.position = (1.4, 0, 2.5) if wheels else (.045, -1.02, .32)
            client.camera.look_at = (0, 0, .08) if wheels else (0, .035, .01)
            client.camera.fov = np.deg2rad(42)

        def draw_wheels(_=None):
            q = {f'wheel{i}_joint':np.deg2rad(spin.value) for i in range(1,5)}
            q.update({f'steer{i}_joint':np.deg2rad(steer.value) for i in range(1,5)})
            transforms = [frames(m, q) for m in models]
            with client.atomic():
                for version, link, mesh, local, axis_handle, axle_handle, signed in wheel_handles:
                    t = transforms[version][link]
                    p = pose(t @ local)
                    mesh.wxyz, mesh.position = p['wxyz'], p['position']
                    p = pose(t)
                    axis_handle.wxyz, axis_handle.position = p['wxyz'], p['position']
                    direction = t[:3,:3] @ signed
                    pos = t[:3,3]
                    axle_handle.points = np.array([[pos, pos + .18*direction]],dtype=np.float32)

        def draw(reset=True):
            nonlocal whole_bounds
            whole = selection.value == '整车'
            whole_zero = whole and posture.value == '全部关节零位'
            spacing = 4.0 if whole_zero else 2.35
            extrema = []
            wheels = selection.value == '四轮'
            side = 'left' if selection.value=='左吸盘' else 'right'
            kind = 'collision' if layer.value == 'URDF 碰撞' else 'visual'
            depths = []
            with client.atomic():
                while objects:
                    objects.pop().remove()
                wheel_handles.clear()
                tf_sets.clear()
                whole_meshes.clear()
                tf_controls.visible = whole
                spin.visible = steer.visible = wheels
                posture.visible = whole
                for v,m in enumerate(models):
                    key = f'/pair{v}'
                    offset = ((0,(v-.5)*spacing,0) if whole else
                              (0,(v-.5)*1.22,0) if wheels else ((v-.5)*.45,0,0))
                    objects.append(scene.add_frame(key,position=offset,show_axes=False))
                    f = frames(m, home_q if whole and not whole_zero else {})
                    if whole:
                        basis = np.linalg.inv(f['base_footprint'])
                        add_tf(key, m, f, basis)
                        names = [l.get('name') for l in m.findall('link') if l.find(kind) is not None]
                    elif wheels:
                        basis = np.eye(4)
                        names = [f'wheel{i}' for i in range(1,5)]
                    else:
                        # Both copies use the same link7 datum and tool-axis orientation.
                        tcp = np.linalg.inv(f[side+'_link7']) @ f[side+'_tool0']
                        depths.append(tcp[2,3]*1000)
                        mount = np.eye(4)
                        mount[:3,:3] = [[0,-1,0],[0,0,-1],[1,0,0]]
                        ref = tcp.copy()
                        ref[2,3] = .2342
                        basis = mount @ np.linalg.inv(f[side+'_link7'] @ ref)
                        names = [side+'_tool_link']
                        objects.append(scene.add_frame(key+'/tcp',**pose(basis @ f[side+'_tool0']),
                            axes_length=.065,axes_radius=.0018,origin_radius=.0035))
                    label = '更新前 · Gitea' if v==0 else '更新后 · 候选'
                    label_height = 2.34 if whole else (.32 if wheels else .145)
                    objects.append(scene.add_label(key+'/title',label,position=(0,0,label_height),
                                                   anchor='center-center',font_screen_scale=1.25))
                    for n in names:
                        geom = m.find(f"link[@name='{n}']/{kind}")
                        spec = geom.find('geometry/mesh')
                        verts, faces = triangles(v,spec.get('filename'),overview=whole)
                        local = transform(geom.find('origin'))
                        mount = basis@f[n]@local
                        scale = tuple(map(float,spec.get('scale','1 1 1').split()))
                        color = COLORS[v]
                        if whole:
                            material = m.find(f"link[@name='{n}']/visual/material/color")
                            if kind == 'visual' and material is not None:
                                color = tuple(round(float(x)*255) for x in material.get('rgba').split()[:3])
                            xyz = (verts * scale) @ mount[:3,:3].T + mount[:3,3] + offset
                            extrema.extend((xyz.min(axis=0), xyz.max(axis=0)))
                        h = scene.add_mesh_simple(key+'/'+n,verts,faces,**pose(mount),
                             scale=scale, color=color,side='double')
                        objects.append(h)
                        if whole:
                            whole_meshes.append(h)
                        if wheels:
                            axis = scene.add_frame(key+'/'+n+'_frame',axes_length=.125,axes_radius=.003)
                            axle = scene.add_line_segments(key+'/'+n+'_axle',points=np.zeros((1,2,3),np.float32),
                                                          colors=(255,220,55),thickness=.005)
                            signed = np.fromstring(m.find(f"joint[@name='{n}_joint']/axis").get('xyz'),sep=' ')
                            objects.extend([axis,axle]);wheel_handles.append((v,n,h,local,axis,axle,signed))
                if whole:
                    refresh_tf()
                    extrema.extend((np.array([0.,0.,0.]), np.array([0.,0.,label_height+.08])))
                    whole_bounds = np.min(extrema,axis=0), np.max(extrema,axis=0)
                    note.content = ('左：原 Gitea 整车。右：更新后整车。两车按同一姿态和比例显示。'
                                    '外观使用各自 URDF 材质。' if kind=='visual' else
                                    '两车均显示 URDF 碰撞网格。车身和手臂的外观更新未写入碰撞几何。')
                elif wheels:
                    draw_wheels()
                    note.content = '红：车轮局部 X。黄线从轮心伸向行走关节的正转轴。零舵角时，更新前朝车前，更新后朝车左。'
                else:
                    note.content = (f'按同一腕部对齐。八杯 → 双路十杯；彩色坐标原点是 tool0。'
                                    f'本侧 link7 → TCP：**{depths[0]:.1f} → {depths[1]:.1f} mm**。')
                if reset:
                    reset_camera()
        selection.on_update(lambda _:draw())
        posture.on_update(lambda _:draw())
        layer.on_update(lambda _:draw(False))
        spin.on_update(draw_wheels)
        steer.on_update(draw_wheels)
        for control in (show_tf, show_edges, tf_labels, selected_tf, tf_length, shell):
            control.on_update(refresh_tf)
        home.on_click(lambda _:reset_camera())
        draw()
    while True:
        time.sleep(1)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8395)
    start(parser.parse_args().port)
