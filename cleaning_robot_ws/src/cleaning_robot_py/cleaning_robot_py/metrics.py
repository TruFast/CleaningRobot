"""Estimate accessible floor from reachable grid nodes, independently of visits."""

from collections import deque
import csv
from datetime import datetime
import os
from pathlib import Path

from cleaning_robot_py.planner import CLEARANCE, STEP

RESOLUTION = 0.05
SCALE = round(STEP / RESOLUTION)
RADIUS = round(CLEARANCE / RESOLUTION)
# Cell indices denote lower-left corners. Include a fine cell if its centre
# lies in at least one obstacle-free disc around a reachable planning node.
DISC = [(x, y) for x in range(-RADIUS, RADIUS) for y in range(-RADIUS, RADIUS)
        if (x + .5)**2 + (y + .5)**2 <= RADIUS**2]


def reachable(nodes, start):
    if not nodes or start is None:
        return set()
    root = start if start in nodes else min(
        nodes, key=lambda p: (p[0] - start[0])**2 + (p[1] - start[1])**2)
    result = {root}
    queue = deque([root])
    while queue:
        x, y = queue.popleft()
        for nxt in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if nxt in nodes and nxt not in result:
                result.add(nxt)
                queue.append(nxt)
    return result


class Floor:
    def __init__(self):
        self.nodes = set()
        self.cells = set()

    def update(self, nodes, start):
        nodes = reachable(nodes, start)
        if nodes != self.nodes:
            # Merge adjacent discs into horizontal spans before filling the grid.
            spans = {}
            for x, y in nodes:
                for dy in range(-RADIUS, RADIUS):
                    a, b = EXTENTS[dy]
                    spans.setdefault(SCALE*y + dy, []).append((SCALE*x + a, SCALE*x + b))
            cells = set()
            for y, intervals in spans.items():
                right = -float('inf')
                for a, b in sorted(intervals):
                    cells.update((x, y) for x in range(max(a, right), b))
                    right = max(right, b)
            self.nodes, self.cells = nodes, cells

    def summary(self, visits):
        clean = self.cells.intersection(visits)
        repeated = sum(visits[c] > 1 for c in clean)
        area = RESOLUTION**2
        return dict(
            accessible_m2=round(len(self.cells)*area, 4),
            cleaned_m2=round(len(clean)*area, 4),
            coverage_pct=round(100*len(clean)/len(self.cells), 2) if self.cells else None,
            repeated_m2=round(repeated*area, 4),
            extra_pass_cells=sum(visits[c]-1 for c in clean),
        )


EXTENTS = {dy: (min(x for x, y in DISC if y == dy),
                max(x for x, y in DISC if y == dy) + 1)
           for dy in range(-RADIUS, RADIUS)}


def save_result(row, visits=None):
    # Optional raw footprint for independent, offline validation against SDF.
    if visits is not None and os.environ.get('CLEANING_VISITS'):
        with open(os.environ['CLEANING_VISITS'], 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['x', 'y', 'passes'])
            writer.writerows((x, y, n) for (x, y), n in sorted(visits.items()))
    directory = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'cleaning_robot'
    directory.mkdir(parents=True, exist_ok=True)
    file = directory / 'runs.csv'
    with file.open('a', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=['date', *row])
        if stream.tell() == 0:
            writer.writeheader()
        writer.writerow(dict(date=datetime.now().astimezone().isoformat(), **row))
    return file
