"""Follow coverage strips using Gazebo localization and lidar observations."""

from collections import deque
import math
import signal

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from cleaning_robot_py.coverage_node import BrushTracker
from cleaning_robot_py.metrics import Floor, RESOLUTION, save_result
from cleaning_robot_py.planner import Planner, STEP, furniture_target, neighbor, wall_target

SPEED = 0.28


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


class Steering:
    """Separate turn entry and exit angles and damp corrections near a goal."""

    def __init__(self):
        self.turning = False
        self.rate = 0.0

    def track(self, cmd, start, end, x, y, yaw):
        # Follow the line through the waypoint. Looking ahead by 13 cm
        # keeps a millimetre of lateral error from causing a sharp turn.
        vx, vy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(vx, vy)
        along = ((end[0] - x) * vx + (end[1] - y) * vy) / length
        lateral = ((end[1] - y) * vx - (end[0] - x) * vy) / length
        direction = math.atan2(vy, vx) + math.atan2(lateral, max(0.13, along))
        self.apply(cmd, math.remainder(direction - yaw, math.tau))

    def apply(self, cmd, error):
        if self.turning and abs(error) < 0.065:
            self.turning = False
        elif abs(error) > 0.48:
            self.turning = True
        if self.turning:
            # Keep the chosen direction across the +/- pi wrap.
            if abs(error) > 3.0 and self.rate:
                error = math.copysign(abs(error), self.rate)
            desired = max(-1.2, min(1.2, 3.2 * error))
            self.rate += max(-0.25, min(0.25, desired - self.rate))
        else:
            cmd.linear.x = SPEED
            self.rate = max(-1.2, min(1.2, 5.0 * error))
        cmd.angular.z = self.rate


class CleaningController(Node):
    def __init__(self):
        super().__init__('cleaning_controller', parameter_overrides=[
            Parameter('use_sim_time', value=True),
        ])
        self.brush = BrushTracker()
        self.floor = Floor()
        self.started = None
        self.planned_contacts = 0
        self.unplanned_contacts = 0
        self.tile_points = {}
        self.points = []
        self.steering = Steering()
        self.touch = None
        self.lap_retries = 0
        self.path = Path()
        self.path.header.frame_id = 'world'
        self.path_pub = self.create_publisher(Path, '/cleaning_path', 1)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.planner = Planner()
        self.area_pub = self.create_publisher(OccupancyGrid, '/cleaning_area', 1)
        self.map_view = self.create_publisher(MarkerArray, '/cleaning_map_view', 1)
        self.create_timer(1.0, self.publish_area)
        self.poses = deque(maxlen=100)
        self.last_pose = self.last_scan = -math.inf
        self.cell = None
        self.target = None
        self.halted = False
        self.create_subscription(Odometry, '/ground_truth', self.pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(
            Contacts, '/bumper', self.contact, qos_profile_sensor_data)
        self.create_timer(0.05, self.control)

    def publish_area(self):
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)
        # Show partial observations even before the first lap is complete.
        region = self.planner.region or self.planner.free
        if not region:
            return
        xs, ys = zip(*region)
        x0, y0 = min(xs) - 1, min(ys) - 1
        width, height = max(xs) - x0 + 2, max(ys) - y0 + 2
        grid = OccupancyGrid()
        grid.header.frame_id = 'world'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = STEP
        grid.info.width, grid.info.height = width, height
        grid.info.origin.position.x = (x0 - 0.5) * STEP
        grid.info.origin.position.y = (y0 - 0.5) * STEP
        grid.info.origin.orientation.w = 1.0
        data = [-1] * (width * height)
        for x, y in region & self.planner.free:
            data[(y - y0) * width + x - x0] = 0
        for x, y in self.planner.blocked:
            if x0 <= x < x0 + width and y0 <= y < y0 + height:
                data[(y - y0) * width + x - x0] = 100
        grid.data = data
        self.area_pub.publish(grid)
        if self.map_view.get_subscription_count() or self.planner.finished:
            self.floor.update((region & self.planner.free) - self.planner.blocked, self.cell)
        if self.map_view.get_subscription_count():
            self.publish_tiles(grid.header)

    def publish_tiles(self, header):
        view = MarkerArray()
        # One layer for the floor, with colours derived from actual brush visits.
        for i, rgb in enumerate(((0.93, 0.94, 0.95), (0.25, 0.79, 0.55),
                                 (1.0, 0.65, 0.20), (0.38, 0.45, 0.52))):
            tiles = Marker()
            tiles.header = header
            tiles.ns = 'area'
            tiles.id = i
            tiles.type = Marker.CUBE_LIST
            tiles.pose.orientation.w = 1.0
            tiles.scale.x = tiles.scale.y = RESOLUTION
            tiles.scale.z = 0.005
            tiles.color.r, tiles.color.g, tiles.color.b = rgb
            tiles.color.a = 1.0
            view.markers.append(tiles)
        for cell in self.floor.cells:
            if cell not in self.tile_points:
                self.tile_points[cell] = Point(x=(cell[0]+0.5)*RESOLUTION,
                                               y=(cell[1]+0.5)*RESOLUTION)
            index = min(2, self.brush.visit_counts.get(cell, 0))
            view.markers[index].points.append(self.tile_points[cell])
        for x, y in self.planner.surfaces.values():
            view.markers[3].points.append(Point(x=x, y=y))
        self.map_view.publish(view)

    def report(self):
        if self.started is None:
            return
        if not self.planner.finished:
            nodes = (self.planner.region & self.planner.free) - self.planner.blocked
            self.floor.update(nodes, self.cell)
        row = self.floor.summary(self.brush.visit_counts)
        row.update(status='completed' if self.planner.finished else 'interrupted',
                   duration_s=round(self.last_pose - self.started, 2),
                   distance_m=round(self.brush.distance, 2),
                   planned_contacts=self.planned_contacts,
                   unexpected_contacts=self.unplanned_contacts)
        percent = 'нет оценки' if row['coverage_pct'] is None else f"{row['coverage_pct']}%"
        self.get_logger().info(
            f"Покрытие {percent}, обработано {row['cleaned_m2']} "
            f"из {row['accessible_m2']} м², повторно {row['repeated_m2']} м², "
            f"время {row['duration_s']} с, путь {row['distance_m']} м, "
            f"касания {self.planned_contacts}, внеплановые {self.unplanned_contacts}")
        try:
            file = save_result(row, self.brush.visit_counts)
            self.get_logger().info(f'Отчёт сохранён в {file}')
        except OSError as exc:
            self.get_logger().error(f'Не удалось сохранить отчёт: {exc}')

    def pose(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.poses.append((stamp(msg), p.position.x, p.position.y, yaw))
        self.last_pose = stamp(msg)
        if self.started is None:
            self.started = self.last_pose
        self.brush.odom_callback(msg)
        if self.path.poses:
            prev = self.path.poses[-1].pose.position
            if math.hypot(p.position.x - prev.x, p.position.y - prev.y) < 0.04:
                return
        waypoint = PoseStamped()
        waypoint.header.frame_id = 'world'
        waypoint.header.stamp = msg.header.stamp
        waypoint.pose.position.x = p.position.x
        waypoint.pose.position.y = p.position.y
        waypoint.pose.position.z = 0.04
        waypoint.pose.orientation = p.orientation
        self.path.poses.append(waypoint)

    def scan(self, msg):
        if not self.poses:
            return
        t = stamp(msg)
        ts, x, y, yaw = min(self.poses, key=lambda pose: abs(pose[0] - t))
        if abs(ts - t) > 0.1:
            return
        valid = 0
        points = []
        for i, d in enumerate(msg.ranges):
            if d == math.inf or msg.range_min <= d <= msg.range_max:
                valid += 1
                angle = yaw + msg.angle_min + i * msg.angle_increment
                if d < min(1.5, msg.range_max):
                    points.append((x + d * math.cos(angle), y + d * math.sin(angle)))
                self.planner.observe(x, y, angle, min(d, msg.range_max), d < msg.range_max)
        if valid and valid >= len(msg.ranges) * 0.9:
            self.last_scan = t
            self.points = points

    def contact(self, msg):
        if not msg.contacts or self.halted or self.touch == 'reverse':
            return
        self.cmd.publish(Twist())
        if self.touch == 'approach':
            self.planned_contacts += 1
        else:
            self.unplanned_contacts += 1
        if self.touch == 'approach':
            self.reverse_distance = 0.055
            self.get_logger().info('Касание бампера. Отъезд и обход мебели.')
        elif (self.touch is None and self.target is not None
              and self.planner.region and self.planner.heading is not None
              and self.lap_retries < 2):
            # Leave the close offset curve and follow the original inflated
            # grid for the rest of this lap. Keep the interrupted strip goal.
            self.lap_retries += 1
            self.reverse_distance = 0.11
            self.waypoint = self.target[0] * STEP, self.target[1] * STEP
            self.get_logger().warning('Повторное касание. Отъезд и обход по сетке.')
        else:
            self.halted = True
            self.get_logger().error('Неожиданный контакт. Движение остановлено.')
            return
        self.touch = 'reverse'
        self.hit = self.poses[-1][1:3]
        self.touch_deadline = self.last_pose + 2.0

    def approach(self, cmd, x, y, yaw):
        # Only the Gazebo bumper confirms a new obstacle. Do not push an
        # object indefinitely if the contact bridge stops reporting.
        if self.last_pose > self.touch_deadline:
            self.halted = True
            self.get_logger().error('Манёвр контакта не завершён. Остановка.')
            return
        if self.touch == 'reverse':
            if math.dist(self.hit, self.poses[-1][1:3]) < self.reverse_distance:
                cmd.linear.x = -0.10
            else:
                self.touch = None
                self.steering = Steering()
            return
        if self.touch == 'locate':
            if not self.points:
                return
            self.surface = min(self.points, key=lambda p: math.dist(p, self.obstacle))
            if math.dist(self.surface, self.obstacle) > 0.55:
                return
            self.touch = 'align'
            self.get_logger().info('Подъезд к мебели до касания бампера.')
        dx, dy = self.surface[0] - x, self.surface[1] - y
        error = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
        if self.touch == 'align':
            if abs(error) > 0.045:
                cmd.angular.z = max(-1.0, min(1.0, 3.2 * error))
                return
            self.touch = 'approach'
            travel = max(0.0, math.hypot(dx, dy) - 0.3175)
            self.touch_deadline = self.last_pose + travel / 0.09 + 0.55
        cmd.linear.x = 0.09

    def control(self):
        cmd = Twist()
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.halted and now > 0 and now - min(self.last_pose, self.last_scan) < 0.5:
            self.drive(cmd)
        self.cmd.publish(cmd)

    def drive(self, cmd):
        _, x, y, yaw = self.poses[-1]
        # The axle is 8 cm behind the model origin.
        x -= 0.08 * math.cos(yaw)
        y -= 0.08 * math.sin(yaw)
        if self.cell is None:
            self.cell = (round(x / STEP), round(y / STEP))
            self.planner.visited.add(self.cell)

        if self.touch:
            self.approach(cmd, x, y, yaw)
            self.segment_start = x, y
            return
        if self.target in self.planner.blocked:
            self.planner.cancel_step()
            self.target = None

        # Advance in the same control tick, without a zero command between cells.
        while True:
            if self.target is None:
                phase = self.planner.phase
                path = self.planner.route(self.cell)
                if phase != self.planner.phase:
                    self.get_logger().info(
                        f'{self.planner.phase}. Узлов внутри контура: {len(self.planner.region)}, '
                        f'обойдено препятствий: {self.planner.loops}')
                if not path:
                    return
                self.target = path[0]
                self.segment_start = x, y
                self.waypoint = self.target[0] * STEP, self.target[1] * STEP
                heading = self.planner.heading
                if heading is not None and self.planner.region:
                    if phase == 'Змейка':
                        self.lap_retries = 0
                    if not self.lap_retries:
                        self.waypoint = furniture_target(self.target, self.planner.furniture_points())
                    if phase == 'Змейка':
                        _, side = next(iter(self.planner.edges))
                        obstacle = neighbor(self.cell, side)
                        self.obstacle = obstacle[0] * STEP, obstacle[1] * STEP
                        self.touch_deadline = self.last_pose + 6.0
                        self.touch = 'locate'
                        return
                elif heading is not None:
                    corner = neighbor(self.target, heading) in self.planner.blocked
                    self.waypoint = wall_target(
                        self.cell, self.target, (x, y), self.points, corner)

            dx, dy = self.waypoint[0] - x, self.waypoint[1] - y
            distance = math.hypot(dx, dy)
            if distance > 0.024:
                sx, sy = self.segment_start
                remaining = dx * (self.waypoint[0] - sx) + dy * (self.waypoint[1] - sy)
                if remaining > 0:
                    break
                if distance > 0.045:
                    self.segment_start = x, y
                    break
            self.cell = self.target
            center = self.cell[0] * STEP, self.cell[1] * STEP
            if math.dist(center, self.waypoint) <= 0.03:
                self.planner.visited.add(self.cell)
            self.target = None
            self.get_logger().info(
                f'Узел {self.cell}, посещено {len(self.planner.visited)}',
                throttle_duration_sec=3)

        self.steering.track(cmd, self.segment_start, self.waypoint, x, y, yaw)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CleaningController()
    def request_stop(signum, frame):
        node.halted = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not node.planner.finished and not node.halted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if rclpy.ok() and node.planner.finished:
            node.publish_area()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Launch may relay the terminal interrupt again during ROS teardown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            node.cmd.publish(Twist())
            node.report()
        node.destroy_node()
        rclpy.try_shutdown()
