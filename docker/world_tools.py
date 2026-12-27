"""Prepare the authors' MEDIUM world for a headless run and read the object shapes."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

import tasks

BOX = """<model name='{name}'><static>1</static><pose>{x} {y} 1 0 0 0</pose><link name='link'>
<collision name='c'><geometry><box><size>{sx} {sy} 2</size></box></geometry>{surface}</collision>
<visual name='v'><geometry><box><size>{sx} {sy} 2</size></box></geometry></visual></link></model>"""
GHOST = '<surface><contact><collide_without_contact>1</collide_without_contact></contact></surface>'


def write_world(source, target, rtf, doorway):
    """Copy the world: real-time factor limit, no missing sign models, optional doorway with curtain."""
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    step = float(world.find('physics/max_step_size').text)
    world.find('physics/real_time_update_rate').text = str(rtf / step)
    dropped = 0
    for parent in (world, world.find('state')):
        for model in list(parent.findall('model')):
            if model.get('name').startswith('text_model'):
                parent.remove(model)
                dropped += 1
    if doorway:
        for i, (x, y, length) in enumerate(tasks.DOORWAY):
            world.append(ET.fromstring(BOX.format(name=f'door_wall_{i}', x=x, y=y, sx=0.2, sy=length, surface='')))
        world.append(ET.fromstring(BOX.format(name='curtain', x=-2.0, y=0.0, sx=0.04, sy=1.2, surface=GHOST)))
    tree.write(target)
    return dropped


def vertices(obj):
    """Return the Nx3 vertices of an object in world coordinates."""
    if 'box' in obj:
        x0, x1, y0, y1, height = obj['box']
        zs = (0.0, height) if height else (0.0,)
        if height:
            return np.array([(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in zs])
        # flat region: a grid, so that a partly visible region still projects well
        return np.array([(x, y, 0.0) for x in np.linspace(x0, x1, 25) for y in np.linspace(y0, y1, 25)])
    path = os.path.join(os.environ.get('MODELS_DIR', '/opt/gazebo_models'), obj['mesh'])
    with open(path, encoding='utf-8', errors='ignore') as handle:
        pts = np.array([[float(v) for v in line.split()[1:4]] for line in handle if line.startswith('v ')])
    pts *= obj['scale']
    x, y, z, yaw = obj['pose']
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([c * pts[:, 0] - s * pts[:, 1] + x, s * pts[:, 0] + c * pts[:, 1] + y, pts[:, 2] + z])


def rectangle(obj):
    """Return (xmin, xmax, ymin, ymax) of an object in the world."""
    pts = vertices(obj)
    return pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max()
