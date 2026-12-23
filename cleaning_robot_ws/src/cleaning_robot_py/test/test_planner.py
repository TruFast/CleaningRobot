import math

import pytest

from cleaning_robot_py.planner import CLEARANCE, Planner, STEP, furniture_target, wall_target


@pytest.mark.parametrize('start,post', [((-5, 0), (0, 0)), ((4, -3), (-2, 2))])
def test_online_room(start, post):
    # Synthetic lidar in a 3 x 2.4 m room with a circular obstacle.
    planner = Planner()
    cell = start
    px, py = post[0] * STEP, post[1] * STEP
    for _ in range(500):
        x, y = cell[0] * STEP, cell[1] * STEP
        assert math.hypot(x - px, y - py) >= CLEARANCE + 0.12 - 0.002
        planner.visited.add(cell)
        for i in range(180):
            angle = math.radians(i * 2 + 0.5)
            dx, dy = math.cos(angle), math.sin(angle)
            d = min((math.copysign(1.5, dx) - x) / dx,
                    (math.copysign(1.2, dy) - y) / dy)
            along = (px - x) * dx + (py - y) * dy
            cross = (px - x) * dy - (py - y) * dx
            if along > 0 and abs(cross) < 0.12:
                d = min(d, along - math.sqrt(0.12**2 - cross**2))
            planner.observe(x, y, angle, d, True)
        path = planner.route(cell)
        if not path:
            break
        cell = path[0]
    else:
        pytest.fail('Route did not terminate')
    expected = {(a, b) for a in range(-7, 8) for b in range(-5, 6)
                if math.hypot(a * STEP - px, b * STEP - py) > CLEARANCE + 0.12}
    assert expected <= planner.visited
    assert planner.finished


def walk(start, obstacles):
    planner = Planner()
    planner.free = {(x, y) for x in range(-9, 10) for y in range(-6, 7)}
    box = {(x, y) for x in range(-10, 11) for y in range(-7, 8)}
    planner.blocked = (box - planner.free) | obstacles
    cell = start
    history = []
    for _ in range(650):
        planner.visited.add(cell)
        step = planner.route(cell)
        history.append((planner.phase, cell))
        if not step:
            break
        assert step[0] in planner.free - obstacles
        assert math.dist(cell, step[0]) == 1
        cell = step[0]
    else:
        pytest.fail('Route did not terminate')
    assert planner.visited == planner.free - obstacles
    assert planner.finished
    return planner, history


ISLAND = {(x, y) for x in range(-2, 3) for y in range(-2, 3)}


def test_perimeter_then_full_lap_and_resume():
    planner, history = walk((-6, 1), ISLAND)
    assert planner.region == planner.free
    assert planner.loops == 1
    sweep = next(i for i, (phase, _) in enumerate(history) if phase == 'Змейка')
    perimeter = {(x, y) for x, y in planner.free if abs(x) == 9 or abs(y) == 6}
    assert {c for phase, c in history[:sweep] if phase == 'Обход границы'} == perimeter
    lap = [i for i, (phase, _) in enumerate(history) if phase == 'Обход препятствия']
    assert lap[0] > sweep
    assert history[lap[-1] + 1] == ('Змейка', history[lap[0]][1])
    ring = {(x, y) for x, y in planner.free if max(abs(x), abs(y)) == 3}
    assert {history[i][1] for i in lap} == ring
    assert history[lap[-1] + 2][1] == (1, -3)


def test_island_before_wall():
    planner, _ = walk((0, 5), ISLAND)
    assert planner.loops == 1
    assert planner.region == planner.free


def test_wall_attached_furniture():
    partition = {(0, y) for y in range(-6, 4)}
    planner, _ = walk((6, 4), partition)
    assert planner.loops == 0
    assert planner.region == planner.free - partition


def test_two_islands():
    planner, _ = walk((3, 4), ISLAND | {(6, 0)})
    assert planner.loops == 2


def test_new_wall_sample_does_not_restart_perimeter():
    planner = Planner()
    planner.region = planner.free = {(x, y) for x in range(5) for y in range(5)}
    planner.outlined = {(2, -1)}
    planner.blocked = {(2, -1), (2, 0)}
    planner.visited = {(2, 1)}
    planner.phase = 'Змейка'
    assert planner.route((2, 1))
    assert planner.phase == 'Змейка'
    assert planner.heading is None


def test_wait_for_scan_and_cancel():
    planner = Planner()
    planner.visited.add((0, 0))
    assert not planner.route((0, 0))
    planner.blocked.add((0, -1))
    planner.free.add((1, 0))
    assert planner.route((0, 0)) == [(1, 0)]
    planner.blocked.add((1, 0))
    planner.cancel_step()
    planner.free.add((0, 1))
    assert planner.route((0, 0)) == [(0, 1)]
    assert not planner.region


@pytest.mark.parametrize('direction', [(1, 0), (0, 1), (-1, 0), (0, -1)])
def test_wall_clearance(direction):
    fx, fy = direction
    rx, ry = fy, -fx
    points = [(fx * i / 100 + rx * 0.51, fy * i / 100 + ry * 0.51)
              for i in range(-10, 90)]
    first = wall_target((0, 0), direction, (0, 0), points)
    assert first[0] * rx + first[1] * ry == pytest.approx(0.055)
    x, y = wall_target((0, 0), direction, (0.22 * rx, 0.22 * ry), points)
    assert 0.51 - x * rx - y * ry - 0.23 == pytest.approx(0.06)


def test_corner_and_incomplete_wall():
    wall = [(i / 100, -0.5) for i in range(-10, 90)]
    for points in ([], wall[:25], wall + [(0.35, -0.2)]):
        assert wall_target((0, 0), (1, 0), (0, 0), points) == (STEP, 0)


def test_wait_is_not_completion():
    planner = Planner()
    assert not planner.route((0, 0))
    assert not planner.finished
    planner.region = {(0, 0), (1, 0)}
    planner.visited = {(0, 0)}
    assert not planner.route((0, 0))
    assert not planner.finished
    planner.free.add((1, 0))
    assert planner.route((0, 0)) == [(1, 0)]
    planner.visited.add((1, 0))
    assert not planner.route((1, 0))
    assert planner.finished
    assert planner.phase == 'Уборка завершена'


def test_inside_corner_tracks_both_walls():
    wall = [(i / 100, -0.5) for i in range(-10, 65)]
    wall.extend((0.65, i / 100) for i in range(-50, 50))
    x, y = wall_target((0, 0), (1, 0), (0, -0.21), wall, corner=True)
    assert 0.65 - x == pytest.approx(0.36)
    assert y + 0.5 == pytest.approx(0.29)


def test_lap_ignores_nearby_wall():
    planner = Planner()
    planner.edges[((0, -7), 1)] = 0
    planner.blocked = {(0, y) for y in range(-6, -2)} | {(0, -10)}
    planner.surfaces = {(0, -23): (0, -0.46), (0, -75): (0, -1.50)}
    hits = planner.furniture_points()
    assert hits == [(0, -0.46)]
    assert furniture_target((0, -7), hits) == pytest.approx((0, -0.75))


def test_furniture_corner_follows_radius():
    point = (0.35, 0.3)
    target = furniture_target((5, 4), [point])
    assert math.dist(target, point) == pytest.approx(0.29)


def test_next_strip_stays_on_same_side_of_cabinet():
    planner = Planner()
    planner.region = planner.free = {(x, y) for x in range(-4, 5) for y in range(-1, 3)}
    planner.blocked = planner.outlined = {(0, 0), (0, 1)}
    planner.visited = {cell for cell in planner.free
                       if cell[1] < 0 or (cell[1] == 0 and cell[0] < 0)}
    planner.goal = (-1, 0)
    assert planner.route((-1, 0)) == [(-1, 1)]
    planner.visited.add((-1, 1))
    assert planner.route((-1, 1)) == [(-2, 1)]


def test_no_zigzag_between_table_legs():
    # The pair on one side of the table has overlapping inflated footprints.
    points = [(2.07, 0.69), (2.07, 1.31)]
    for row in (5, 6, 7, 8):
        x, y = furniture_target((17, row), points)
        assert x == pytest.approx(2.36)
        assert y == pytest.approx(row * STEP)
