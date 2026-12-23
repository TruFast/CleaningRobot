"""Offline geometry reference for the project's static SDF box worlds."""

from functools import lru_cache
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage

PACKAGE = Path(__file__).resolve().parents[1] / 'cleaning_robot_ws/src/cleaning_robot_py'
CELL = 0.025
RADIUS = 0.23
REACH = 0.29


def compose(parent, element):
    px, py, pz, angle = parent
    x, y, z, roll, pitch, yaw = map(float, element.findtext('pose', '0 0 0 0 0 0').split())
    if roll or pitch:
        raise ValueError('Only horizontal furniture is supported')
    c, s = math.cos(angle), math.sin(angle)
    return px + c*x - s*y, py + s*x + c*y, pz + z, angle + yaw


def geometry(world):
    scene = ET.parse(PACKAGE / 'worlds' / f'{world}.sdf')
    floor = None
    boxes = []
    for inc in scene.findall('world/include'):
        name = inc.findtext('uri').removeprefix('model://')
        model = ET.parse(PACKAGE / 'models' / name / 'model.sdf')
        origin = compose((0, 0, 0, 0), inc)
        for link in model.findall('model/link'):
            for collision in link.findall('collision'):
                size = collision.findtext('geometry/box/size')
                if not size:
                    raise ValueError('Expected box collision')
                w, h, height = map(float, size.split())
                x, y, z, yaw = compose(compose(origin, link), collision)
                if name == 'cleaning_room' and link.get('name') == 'floor':
                    floor = (w, h)
                elif z - height / 2 < 0.30 and z + height / 2 > 0.05:
                    # Include legs, doors and facades but not the tabletop.
                    boxes.append((x, y, yaw, w/2, h/2))
    if floor is None:
        raise ValueError('Floor missing')
    return floor, boxes


@lru_cache(maxsize=3)
def raster(world):
    (w, h), boxes = geometry(world)
    columns, rows = round(w/CELL), round(h/CELL)
    x, y = np.meshgrid((np.arange(columns)+0.5)*CELL-w/2,
                       (np.arange(rows)+0.5)*CELL-h/2)
    distance = np.full(x.shape, np.inf)
    for cx, cy, angle, a, b in boxes:
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = x-cx, y-cy
        u = np.maximum(0, np.abs(c*dx+s*dy)-a)
        v = np.maximum(0, np.abs(-s*dx+c*dy)-b)
        np.minimum(distance, np.hypot(u, v), out=distance)
    labels, _ = ndimage.label(distance >= RADIUS)
    return x, y, distance > 0, labels


def accessible(world, start):
    x, y, free, labels = raster(world)
    index = np.argmin((x-start[0])**2 + (y-start[1])**2)
    component = labels.flat[index]
    if not component:
        raise ValueError(f'Blocked start in {world}: {start}')
    reach = ndimage.distance_transform_edt(labels != component, sampling=CELL)
    return free & (reach <= REACH)


def evaluate(world, start, visits):
    x, y, free, _ = raster(world)
    mask = accessible(world, start)
    # Each measured 5 cm brush cell covers four reference pixels.
    counts = np.zeros(x.shape, dtype=np.int32)
    rows, cols = counts.shape
    for i, j, count in visits:
        col, row = cols//2 + 2*i, rows//2 + 2*j
        if 0 <= row < rows and 0 <= col < cols:
            counts[row:row+2, col:col+2] = count
    cleaned = mask & (counts > 0)
    repeated = mask & (counts > 1)
    def area(cells):
        return round(float(cells.sum()) * CELL**2, 4)
    metrics = dict(free_m2=area(free), reference_m2=area(mask),
                   covered_m2=area(cleaned), missed_m2=area(mask & ~cleaned),
                   coverage_pct=round(float(cleaned.sum()/mask.sum()) * 100, 2),
                   repeated_m2=area(repeated),
                   repeat_pct=round(100*int(repeated.sum())/max(int(cleaned.sum()), 1), 2),
                   outside_reference_m2=area((counts > 0) & ~mask))
    image = np.select([~free, ~mask, repeated, cleaned], [0, 1, 4, 3], default=2)
    return metrics, image[::-1]
