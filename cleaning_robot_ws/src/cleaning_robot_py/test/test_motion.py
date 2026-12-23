"""Control-loop regression tests without running a ROS graph."""

from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Twist

from cleaning_robot_py.cleaning_controller import CleaningController, SPEED, Steering
from cleaning_robot_py.planner import Planner


def test_constant_speed_between_cells_then_stop():
    planner = Planner()
    planner.region = planner.free = {(i, 0) for i in range(5)}
    controller = SimpleNamespace(
        cell=None, target=None, touch=None, steering=Steering(), planner=planner, get_logger=Mock(), poses=[])
    commands = []
    for i in range(43):
        # The axle advances 14 mm per 50 ms tick.
        controller.poses = [(0, 0.08 + i * 0.014, 0, 0)]
        cmd = Twist()
        CleaningController.drive(controller, cmd)
        commands.append(cmd.linear.x)
    assert commands == [SPEED] * 42 + [0.0]
    assert planner.finished


def test_turn_keeps_direction_and_slows_before_alignment():
    steering = Steering()
    rates = []
    for error in [3.13, -3.13, 2.95, 1.8, 1.2, 0.4, 0.25, 0.17, 0.1]:
        cmd = Twist()
        steering.apply(cmd, error)
        assert cmd.linear.x == 0
        assert cmd.angular.z > 0
        rates.append(cmd.angular.z)
    assert rates[-1] < max(rates)
    cmd = Twist()
    steering.apply(cmd, 0.05)
    assert cmd.linear.x == SPEED


def test_bumper_releases_before_lap():
    controller = SimpleNamespace(
        touch='locate', points=[(0.5, 0)], obstacle=(0.15, 0),
        last_pose=1.0, touch_deadline=7.0, halted=False,
        cmd=Mock(), planned_contacts=0, unplanned_contacts=0, poses=[(1, 0.26, 0, 0)], get_logger=Mock())
    cmd = Twist()
    CleaningController.approach(controller, cmd, 0, 0, 0)
    assert controller.touch == 'approach' and 0 < cmd.linear.x < SPEED
    hit = SimpleNamespace(contacts=[object()])
    CleaningController.contact(controller, hit)
    assert controller.touch == 'reverse'
    CleaningController.approach(controller, cmd, 0.18, 0, 0)
    assert cmd.linear.x < 0
    controller.poses.append((1.6, 0.20, 0, 0))
    CleaningController.contact(controller, hit)
    CleaningController.approach(controller, Twist(), 0.12, 0, 0)
    assert controller.touch is None and not controller.halted


def test_missing_bumper_stops_approach():
    controller = SimpleNamespace(
        touch='approach', touch_deadline=1.5, last_pose=1.6,
        halted=False, get_logger=Mock())
    cmd = Twist()
    CleaningController.approach(controller, cmd, 0.18, 0, 0)
    assert controller.halted
    assert cmd.linear.x == 0


def test_unexpected_bumper_stops_immediately():
    controller = SimpleNamespace(
        cmd=Mock(), planned_contacts=0, unplanned_contacts=0, halted=False, touch=None, target=None, get_logger=Mock())
    CleaningController.contact(controller, SimpleNamespace(contacts=[object()]))
    assert controller.halted
    controller.cmd.publish.assert_called_once_with(Twist())


def test_small_side_error_near_waypoint_does_not_trigger_spin():
    steering = Steering()
    cmd = Twist()
    steering.track(cmd, (0, 0), (0.15, 0), 0.145, 0.01, 0.0)
    assert cmd.linear.x == SPEED
    assert -0.5 < cmd.angular.z < 0


def test_scan_can_refine_a_border_cell_before_contact():
    controller = SimpleNamespace(
        touch='locate', points=[(0.0, -0.465)], obstacle=(0, -0.90),
        last_pose=1.0, touch_deadline=7.0, halted=False, get_logger=Mock())
    cmd = Twist()
    CleaningController.approach(controller, cmd, 0, -1.05, 0)
    assert controller.touch == 'align'
    assert cmd.linear.x == 0
    assert cmd.angular.z > 0


def test_second_leg_contact_reverses_and_resumes_grid_lap():
    planner = Planner()
    planner.region = {(17, 11), (17, 10)}
    planner.heading = 3
    planner.goal = (14, 1)
    controller = SimpleNamespace(
        cmd=Mock(), planned_contacts=0, unplanned_contacts=0, halted=False, touch=None, planner=planner, lap_retries=0,
        poses=[(1, 2.22, 1.14, 0)], last_pose=1.0, target=(17, 10), get_logger=Mock())
    hit = SimpleNamespace(contacts=[object()])
    CleaningController.contact(controller, hit)
    assert not controller.halted
    assert controller.waypoint == (2.55, 1.5)
    assert controller.touch == 'reverse'
    CleaningController.contact(controller, hit)
    assert controller.lap_retries == 1
    controller.poses.append((2.2, 2.10, 1.14, 0))
    CleaningController.approach(controller, Twist(), 2.02, 1.14, 0)
    assert controller.touch is None
    assert planner.goal == (14, 1)
    controller.lap_retries = 2
    CleaningController.contact(controller, hit)
    assert controller.halted


def test_path_records_motion_in_world_frame():
    from nav_msgs.msg import Odometry, Path
    node = SimpleNamespace(poses=[], path=Path(), started=None, brush=Mock())
    for x in (0.0, 0.01, 0.05, 0.1):
        msg = Odometry()
        msg.pose.pose.position.x = x
        CleaningController.pose(node, msg)
    assert [p.pose.position.x for p in node.path.poses] == [0.0, 0.05, 0.1]
    assert all(p.header.frame_id == 'world' for p in node.path.poses)


def test_side_brush_footprints():
    from cleaning_robot_py.coverage_node import CoverageNode
    node = SimpleNamespace(brush_radius=0.025, brush_width=0.18,
                           sample_step=0.01, brush_offset_x=0.04)
    samples = CoverageNode.create_brush_samples(node)
    assert round(min(y for x, y in samples), 3) == -0.29
    assert round(max(y for x, y in samples), 3) == 0.29
    assert (0.105, 0.17) in samples and (0.105, -0.17) in samples
