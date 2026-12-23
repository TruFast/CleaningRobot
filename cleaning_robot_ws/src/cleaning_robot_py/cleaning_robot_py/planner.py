"""Online strip coverage in a static room. Coordinates refer to the wheel axle."""

from collections import deque
from math import cos, floor, sin

STEP = 0.15  # 18 cm brush, 3 cm nominal overlap
# Bumper corner sweeps 34.2 cm around the axle. Allow tracking and scan error.
CLEARANCE = 0.40


class LidarGrid:
    def __init__(self):
        self.free = set()
        self.blocked = set()
        self.visited = set()
        self.surfaces = {}

    def observe(self, x, y, angle, distance, hit):
        """Trace one ray from the lidar, limiting mapping to nearby surfaces."""
        dx, dy = cos(angle), sin(angle)
        for i in range(1, int(min(distance, 2.0) / (STEP / 2)) + 1):
            self.free.add((round((x + dx * i * STEP / 2) / STEP),
                           round((y + dy * i * STEP / 2) / STEP)))
        if not hit or distance > 2.0:
            return

        ex, ey = x + distance * dx, y + distance * dy
        # Retain short-range returns when the near face occludes a corner.
        self.surfaces[round(ex / 0.02), round(ey / 0.02)] = (ex, ey)
        for a in range(floor((ex - CLEARANCE) / STEP), floor((ex + CLEARANCE) / STEP) + 1):
            for b in range(floor((ey - CLEARANCE) / STEP), floor((ey + CLEARANCE) / STEP) + 1):
                if (a * STEP - ex)**2 + (b * STEP - ey)**2 <= CLEARANCE**2:
                    self.blocked.add((a, b))

# Counterclockwise. Direction indices also identify the four sides of a cell.
EAST, NORTH, WEST, SOUTH = range(4)
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


def neighbor(cell, direction):
    dx, dy = DIRECTIONS[direction % 4]
    return cell[0] + dx, cell[1] + dy


class Planner(LidarGrid):
    """Trace oriented cell edges with the wall on the right, then sweep."""

    def __init__(self):
        super().__init__()
        self.phase = 'Поиск границы'
        self.region = set()
        self.outlined = set()
        self.edges = {}
        self.heading = None
        self.seek_goal = None
        self.goal = None
        self.loops = 0
        self.finished = False

    def _begin(self, side):
        self.heading = (side + 1) % 4
        self.edges.clear()
        self.phase = 'Обход препятствия' if self.region else 'Обход границы'

    def _close(self, first):
        # A newly discovered obstruction can change the initial part of a lap.
        # Only the closed suffix of the walk defines the contour.
        contour = list(self.edges)[first:]
        self.heading = None
        self.outlined.update(neighbor(c, side) for c, side in contour)
        # Vertical edges give signed crossings of a horizontal scan line.
        # Right edges contribute +x, left edges -x to the signed area.
        area = sum(x + 1 if side == EAST else -x
                   for (x, y), side in contour if side in (WEST, EAST))
        if not self.region and area > 0:
            left = {}
            for (x, y), side in sorted(contour, key=lambda e: e[0][0] + (e[1] == EAST)):
                if side == WEST:
                    left[y] = x
                elif side == EAST:
                    self.region.update((i, y) for i in range(left[y], x + 1))
        else:
            self.loops += 1
            if not self.region:
                # The first object on the southbound approach was an island.
                self.seek_goal = min((c for c, _ in contour), key=lambda c: c[1])
        self.phase = 'Змейка' if self.region else 'Поиск границы'

    def _trace(self, cell):
        for _ in range(5):
            right = (self.heading - 1) % 4
            side = neighbor(cell, right)
            if side not in self.blocked:
                if side not in self.free:
                    return []
                self.heading = right
                return [side]
            edge = cell, right
            if edge in self.edges:
                self._close(self.edges[edge])
                return None
            self.edges[edge] = len(self.edges)
            ahead = neighbor(cell, self.heading)
            if ahead in self.blocked:
                self.heading = (self.heading + 1) % 4
            elif ahead in self.free:
                return [ahead]
            else:
                del self.edges[edge]
                return []
        return []

    def _paths(self, start, allowed):
        parent = {start: None}
        queue = deque([start])
        while queue:
            cell = queue.popleft()
            for direction in range(4):
                nxt = neighbor(cell, direction)
                if nxt in allowed and nxt not in parent and nxt not in self.blocked:
                    parent[nxt] = cell
                    queue.append(nxt)
        return parent

    def _first(self, parent, target):
        while parent[parent[target]] is not None:
            target = parent[target]
        return [target] if target in self.free else []

    def _already_outlined(self, cell):
        # A later scan can expand the inflated wall by one cell. A complete
        # lap is only possible for obstacles separated from that wall.
        if cell in self.outlined:
            return True
        component = self._component(cell)
        if component.isdisjoint(self.outlined):
            return False
        self.outlined.update(component)
        return True

    def _component(self, seed):
        component = {seed}
        queue = deque([seed])
        while queue:
            x, y = queue.popleft()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nxt = (x + dx, y + dy)
                    if nxt in self.blocked and nxt not in component:
                        component.add(nxt)
                        queue.append(nxt)
        return component

    def furniture_points(self):
        """Return lidar hits belonging to the current inflated island only."""
        start, side = next(iter(self.edges))
        component = self._component(neighbor(start, side))
        return [(x, y) for x, y in self.surfaces.values()
                if (round(x / STEP), round(y / STEP)) in component]

    def _strip_goal(self, start, parent, pending):
        # Finish the current segment, skipping cells cleaned on the lap.
        # Do not cross the obstacle just to finish a disconnected row.
        x, y = start
        sign = 1 if y % 2 == 0 else -1
        ahead = (x + sign, y)
        while ahead in parent:
            if ahead in pending:
                return ahead
            ahead = (ahead[0] + sign, y)

        # Pick the next strip on this side of the obstacle. If its endpoint
        # is offset, start at the outermost cell of the connected segment.
        above = (x, y + 1)
        if above in pending:
            while (above[0] + sign, y + 1) in pending:
                above = (above[0] + sign, y + 1)
            return above
        # The BFS insertion order yields a shortest transfer to a gap.
        return next(cell for cell in parent if cell in pending)

    def cancel_step(self):
        """Reacquire the wall if a new scan invalidates a commanded step."""
        self.heading = None
        self.edges.clear()

    def route(self, start):
        """Return at most one step. Call again after reaching it or cancelling."""
        if self.finished:
            return []
        while True:
            if self.heading is not None:
                step = self._trace(start)
                if step is not None:
                    return step
                continue

            if not self.region:
                if self.seek_goal and start != self.seek_goal:
                    parent = self._paths(start, self.free)
                    if self.seek_goal in parent:
                        return self._first(parent, self.seek_goal)
                self.seek_goal = None
                south = neighbor(start, SOUTH)
                if south not in self.blocked:
                    return [south] if south in self.free else []
                self._begin(SOUTH)
                continue

            # Preserve the interrupted target while following an island.
            for direction in range(4):
                nxt = neighbor(start, direction)
                if nxt in self.region and nxt in self.blocked and not self._already_outlined(nxt):
                    self._begin(direction)
                    break
            if self.heading is not None:
                continue

            parent = self._paths(start, self.region)
            pending = parent.keys() - self.visited - {start}
            if not pending:
                self.finished = True
                self.phase = 'Уборка завершена'
                return []
            if self.goal not in pending:
                if self.goal is None:
                    self.goal = min(pending, key=lambda c: (c[1], c[0] if c[1] % 2 == 0 else -c[0]))
                else:
                    self.goal = self._strip_goal(start, parent, pending)
            return self._first(parent, self.goal)


def wall_target(cell, target, axle, points, corner=False):
    """Offset a contour waypoint toward a continuous wall on the right."""
    fx, fy = target[0] - cell[0], target[1] - cell[1]
    rx, ry = fy, -fx
    tx, ty = target[0] * STEP, target[1] * STEP
    # Keep tracking the side wall right up to a corner. Only the last
    # waypoint extends forward to the physical turning radius of the bumper.
    samples = [float('inf')] * 5
    front = float('inf')
    for px, py in points:
        along = (px - tx) * fx + (py - ty) * fy
        side = (px - tx) * rx + (py - ty) * ry
        if along > 0 and -0.27 <= side <= 0.26:
            front = min(front, along)
        if 0.0 < side < 0.65 and -0.2 <= along < 0.3:
            i = min(4, int((along + 0.2) * 10))
            samples[i] = min(samples[i], side)
    distance = min(samples)
    if distance > 0.60 or max(samples) - distance > 0.04:
        return tx, ty
    # Limit the approach angle so the bumper stays clear during alignment.
    current = (axle[0] - tx) * rx + (axle[1] - ty) * ry
    offset = max(0.0, min(distance - 0.29, current + 0.055))
    extension = front - 0.36 if corner and 0.36 < front < 0.58 else 0.0
    return tx + rx * offset + fx * extension, ty + ry * offset + fy * extension


def furniture_target(target, points):
    """Project the grid contour onto an offset curve around a lidar surface."""
    x, y = target[0] * STEP, target[1] * STEP
    if not points:
        return x, y
    px, py = min(points, key=lambda p: (p[0] - x)**2 + (p[1] - y)**2)
    # Two legs can share a single inflated contour. Project onto the
    # connecting segment across impassable gaps, not alternately onto
    # opposite legs. Leave gaps wider than the robot's turning envelope.
    ax, ay = px, py
    best = (x - ax)**2 + (y - ay)**2
    for bx, by in points:
        vx, vy = bx - ax, by - ay
        length_sq = vx * vx + vy * vy
        if not 0 < length_sq <= (2 * CLEARANCE)**2:
            continue
        t = ((x - ax) * vx + (y - ay) * vy) / length_sq
        if 0 < t < 1:
            cx, cy = ax + t * vx, ay + t * vy
            dist_sq = (x - cx)**2 + (y - cy)**2
            if dist_sq < best:
                best, px, py = dist_sq, cx, cy
    dx, dy = x - px, y - py
    distance = best**0.5
    if not 0.29 < distance < 0.76:
        return x, y
    return px + 0.29 * dx / distance, py + 0.29 * dy / distance
