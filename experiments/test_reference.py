"""Checks on SDF evaluation, independent of any Gazebo run."""

import numpy as np
import pytest

from reference import accessible, evaluate, geometry, raster
from run import STARTS, WORLDS


@pytest.mark.parametrize('world', WORLDS)
def test_start_positions_reach_same_floor(world):
    areas = [accessible(world, pose) for pose in STARTS.values()]
    assert all(np.array_equal(areas[0], a) for a in areas[1:])
    assert not np.any(areas[0] & ~raster(world)[2])


def test_table_is_not_a_solid_block():
    x, y, free, _ = raster('empty_test')
    assert free.flat[np.argmin((x-1.5)**2 + (y-1)**2)]
    assert not free.flat[np.argmin((x-2.04)**2 + (y-1.34)**2)]
    assert not free.flat[np.argmin((x-1.0)**2 + (y+1.5)**2)]


def test_rotated_legs():
    _, boxes = geometry('room3')
    centers = {(round(x, 2), round(y, 2)) for x, y, _, a, b in boxes if a == b == 0.03}
    assert len(centers) == 8
    assert (1.79, -0.16) in centers


def test_visits_intersect_reference_without_double_counting():
    m, image = evaluate('empty_test', STARTS['A'], [(0, 0, 2), (1, 0, 1), (20, -30, 2)])
    assert m['covered_m2'] == 0.005
    assert m['repeated_m2'] == m['outside_reference_m2'] == 0.0025
    assert m['repeat_pct'] == 50
    assert np.count_nonzero(image == 4) == 4
