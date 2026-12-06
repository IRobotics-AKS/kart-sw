"""Load the Purdue surveyed edges as a demo route and compose its world with a kart."""
import copy
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from control.algorithms.pure_pursuit import PathSample

TRACK = Path(__file__).resolve().parents[2] / 'worlds' / 'track_world.xml'
if not TRACK.is_file():
    TRACK = Path(sys.prefix) / 'share/sim/worlds/track_world.xml'


def surveyed_route(path=TRACK, speed_mps=3.0):
    root = ET.parse(path).getroot()
    edges = []
    for prefix in ('line0_', 'line1_'):
        geoms = [g for g in root.findall('worldbody/geom') if g.get('name', '').startswith(prefix)]
        geoms.sort(key=lambda g: int(g.get('name').split('_')[1]))
        if len(geoms) < 3:
            raise ValueError(f'{path}: missing surveyed edge {prefix}')
        edges.append(np.array([[float(v) for v in g.get('pos').split()[:2]] for g in geoms]))
    outer, inner = edges
    # Project each outer sample onto the inner polyline. Unlike pairing array
    # indices or lap fractions this respects the edges' different lengths.
    ends = np.roll(inner, -1, axis=0)
    segments = ends - inner
    lengths2 = np.sum(segments * segments, axis=1)
    if np.any(lengths2 < 1e-12):
        raise ValueError('Surveyed inner edge contains duplicate points')
    centers = []
    for point in outer:
        fractions = np.clip(np.sum((point - inner) * segments, axis=1) / lengths2, 0, 1)
        projected = inner + fractions[:, None] * segments
        closest = projected[np.argmin(np.sum((projected - point) ** 2, axis=1))]
        centers.append((point + closest) / 2)
    centers = np.array(centers)
    start = root.find("custom/numeric[@name='start_pose']")
    if start is None:
        raise ValueError('Track needs a start_pose numeric (x, y, yaw radians)')
    x, y, yaw = map(float, start.get('data').split())
    index = int(np.argmin(np.sum((centers - [x, y]) ** 2, axis=1)))
    centers = np.roll(centers, -index, axis=0)
    if np.dot(centers[1] - centers[0], [math.cos(yaw), math.sin(yaw)]) < 0:
        centers = np.concatenate((centers[:1], centers[:0:-1]))
    return [PathSample(float(p[0]), float(p[1]), speed_mps) for p in centers], (x, y, yaw)


def add_track(kart_root, track_path):
    """Use the track environment, replacing its absent line_robot with the kart.

    Track Euler angles are degrees; the kart compiler uses radians. Copy and
    convert before merging so neither source asset is modified.
    """
    root = ET.parse(track_path).getroot()
    compiler = root.find('compiler')
    if compiler is None or compiler.get('angle', 'degree') == 'degree':
        for element in root.iter():
            if 'euler' in element.attrib:
                element.set('euler', ' '.join(str(math.radians(float(v))) for v in element.get('euler').split()))
    for tag in ('visual', 'statistic', 'custom'):
        existing = kart_root.find(tag)
        if existing is not None:
            kart_root.remove(existing)
        source = root.find(tag)
        if source is not None:
            kart_root.append(copy.deepcopy(source))
    for tag in ('asset', 'default'):
        target = kart_root.find(tag)
        target.extend(copy.deepcopy(list(root.find(tag))))
    world = kart_root.find('worldbody')
    for child in list(world):
        if child.tag != 'body':
            world.remove(child)
    world.extend(copy.deepcopy(list(root.find('worldbody'))))
    floor = world.find("geom[@name='floor']")
    floor.set('contype', '1')
    floor.set('conaffinity', '1')
