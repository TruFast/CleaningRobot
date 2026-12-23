import csv

from nav_msgs.msg import Odometry

from cleaning_robot_py.coverage_node import BrushTracker
from cleaning_robot_py.metrics import DISC, Floor, SCALE, save_result


def test_accessible_cells_exclude_islands_and_overlap():
    floor = Floor()
    floor.update({(0, 0), (1, 0), (10, 0)}, (0, 0))
    assert floor.cells == set(DISC) | {(x + SCALE, y) for x, y in DISC}
    floor.update({(0, 0)}, (0, 0))
    assert floor.cells == set(DISC)


def test_statistics_clip_to_accessible_area():
    floor = Floor()
    floor.cells = {(0, i) for i in range(4)}
    result = floor.summary({(0, 0): 3, (0, 1): 1, (77, 77): 2})
    assert result['coverage_pct'] == 50
    assert result['extra_pass_cells'] == 2
    assert result['repeated_m2'] == 0.0025
    assert result['cleaned_m2'] == 0.005


def test_stationary_and_return_passes():
    tracker = BrushTracker()
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.0
    for _ in range(10):
        tracker.odom_callback(msg)
    assert tracker.distance == 0
    assert set(tracker.visit_counts.values()) == {1}
    for x in (0.25, 0.50, 0.25, 0.0):
        msg.pose.pose.position.x = x
        tracker.odom_callback(msg)
    assert tracker.distance > 0.99
    assert tracker.visit_counts[(0, 0)] == 2


def test_reports_append_without_replacing_previous_runs(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    save_result({'status': 'interrupted'})
    path = save_result({'status': 'completed'})
    with path.open() as stream:
        assert [row['status'] for row in csv.DictReader(stream)] == ['interrupted', 'completed']
