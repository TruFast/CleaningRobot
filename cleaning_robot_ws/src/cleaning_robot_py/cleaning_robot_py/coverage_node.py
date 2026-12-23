import math
import time

import rclpy

from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid


class BrushTracker:

    def __init__(self):
        self.distance = 0.0
        self.last_seen = {}

        # Размер ячейки учёта
        self.resolution = 0.05

        # Геометрия щётки
        self.brush_offset_x = 0.04
        self.brush_width = 0.18
        self.brush_radius = 0.025

        # Расстояние между точками расчёта щётки
        self.sample_step = 0.01

        # Счётчик посещений каждой ячейки
        self.visit_counts = {}

        # Ячейки, которые находятся под щёткой
        # в текущий момент
        self.previous_brush_cells = set()

        # Предыдущее положение робота
        self.previous_pose = None

        # Время последнего вывода статистики
        self.last_log_time = time.monotonic()

        # Подготавливаем точки рабочей поверхности щётки
        self.brush_samples = self.create_brush_samples()

    # ==========================================
    # СОЗДАНИЕ ТОЧЕК ЩЁТКИ
    # ==========================================

    def create_brush_samples(self):

        samples = []

        nx = math.ceil(
            2 * self.brush_radius / self.sample_step
        )

        ny = math.ceil(
            self.brush_width / self.sample_step
        )

        for i in range(nx + 1):

            x = (
                -self.brush_radius +
                2 * self.brush_radius * i / nx
            )

            for j in range(ny + 1):

                y = (
                    -self.brush_width / 2 +
                    self.brush_width * j / ny
                )

                samples.append((
                    self.brush_offset_x + x,
                    y
                ))

        # Swept discs of the rotating side brushes in base_link coordinates.
        # 2 cm sampling is finer than the 5 cm coverage grid.
        for center_y in (-0.17, 0.17):
            for i in range(-6, 7):
                for j in range(-6, 7):
                    if i * i + j * j <= 36:
                        samples.append((0.105 + 0.02 * i, center_y + 0.02 * j))
        return samples

    # ==========================================
    # ПРЕОБРАЗОВАНИЕ КООРДИНАТ
    # ==========================================

    def world_to_cell(self, x, y):

        return (
            math.floor(x / self.resolution),
            math.floor(y / self.resolution)
        )

    # ==========================================
    # ПОЛУЧЕНИЕ ЯЧЕЕК ПОД ЩЁТКОЙ
    # ==========================================

    def get_brush_cells(self, x, y, yaw):

        cells = set()

        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        for local_x, local_y in self.brush_samples:

            world_x = (
                x +
                cos_yaw * local_x -
                sin_yaw * local_y
            )

            world_y = (
                y +
                sin_yaw * local_x +
                cos_yaw * local_y
            )

            cells.add(
                self.world_to_cell(world_x, world_y)
            )

        return cells

    # ==========================================
    # ОБНОВЛЕНИЕ ОБРАБОТАННОЙ ПЛОЩАДИ
    # ==========================================

    def update_brush(self, x, y, yaw):

        current_cells = self.get_brush_cells(
            x, y, yaw
        )

        # Новые ячейки, в которые вошла щётка
        entered_cells = (
            current_cells - self.previous_brush_cells
        )

        for cell in entered_cells:

            # A side disc and the roller may both touch a cell on one pass.
            if self.distance - self.last_seen.get(cell, -math.inf) >= 0.30:
                self.visit_counts[cell] = self.visit_counts.get(cell, 0) + 1
        for cell in current_cells:
            self.last_seen[cell] = self.distance

        self.previous_brush_cells = current_cells

    # ==========================================
    # ИНТЕРПОЛЯЦИЯ ДВИЖЕНИЯ
    # ==========================================

    def process_movement(self, old_pose, new_pose):

        old_x, old_y, old_yaw = old_pose
        new_x, new_y, new_yaw = new_pose

        distance = math.hypot(
            new_x - old_x,
            new_y - old_y
        )

        angle_difference = math.atan2(
            math.sin(new_yaw - old_yaw),
            math.cos(new_yaw - old_yaw)
        )

        # Промежуточные положения позволяют
        # не пропускать ячейки на скорости
        steps = max(
            1,
            math.ceil(distance / (self.resolution / 2)),
            math.ceil(abs(angle_difference) / math.radians(3))
        )

        for i in range(1, steps + 1):

            t = i / steps

            x = old_x + (new_x - old_x) * t
            y = old_y + (new_y - old_y) * t

            yaw = old_yaw + angle_difference * t

            self.distance += distance / steps
            self.update_brush(x, y, yaw)

    # ==========================================
    # ОДОМЕТРИЯ
    # ==========================================

    def odom_callback(self, msg):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cos_yaw = 1.0 - 2.0 * (
            q.y ** 2 + q.z ** 2
        )

        yaw = math.atan2(
            sin_yaw,
            cos_yaw
        )

        current_pose = (x, y, yaw)

        # Первое положение робота
        if self.previous_pose is None:

            self.update_brush(x, y, yaw)
            self.previous_pose = current_pose

            return

        old_x, old_y, old_yaw = self.previous_pose

        # Если робот внезапно переместился,
        # не соединяем две точки искусственной полосой
        if math.hypot(x - old_x, y - old_y) > 0.5:

            self.previous_brush_cells = set()
            self.update_brush(x, y, yaw)

            self.previous_pose = current_pose

            return

        self.process_movement(
            self.previous_pose,
            current_pose
        )

        self.previous_pose = current_pose


class CoverageNode(Node, BrushTracker):
    def __init__(self):
        Node.__init__(self, 'coverage_node')
        BrushTracker.__init__(self)
        # Подписка на одометрию
        self.odom_sub = self.create_subscription(
            Odometry,
            '/ground_truth',
            self.odom_callback,
            10
        )

        # Публикация обработанной площади
        self.coverage_pub = self.create_publisher(
            OccupancyGrid,
            '/coverage_map',
            10
        )

        # Публикуем карту раз в секунду
        self.timer = self.create_timer(
            1.0,
            self.publish_coverage
        )

        self.get_logger().info('Coverage node started')


    def publish_coverage(self):

        if not self.visit_counts:
            return

        min_x = min(cell[0] for cell in self.visit_counts)
        max_x = max(cell[0] for cell in self.visit_counts)

        min_y = min(cell[1] for cell in self.visit_counts)
        max_y = max(cell[1] for cell in self.visit_counts)

        width = max_x - min_x + 1
        height = max_y - min_y + 1

        msg = OccupancyGrid()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'

        msg.info.resolution = self.resolution
        msg.info.width = width
        msg.info.height = height

        msg.info.origin.position.x = min_x * self.resolution
        msg.info.origin.position.y = min_y * self.resolution
        msg.info.origin.orientation.w = 1.0

        # 0 — не обработано в пределах отображаемой сетки
        data = [0] * (width * height)

        unique_cells = len(self.visit_counts)

        repeated_cells = sum(
            1 for count in self.visit_counts.values()
            if count > 1
        )

        for (gx, gy), count in self.visit_counts.items():

            cell_x = gx - min_x
            cell_y = gy - min_y

            index = cell_y * width + cell_x

            if count == 1:
                data[index] = 50
            else:
                data[index] = 100

        msg.data = data

        self.coverage_pub.publish(msg)

        # Статистика площади
        cleaned_area = (
            unique_cells * self.resolution ** 2
        )

        repeated_area = (
            repeated_cells * self.resolution ** 2
        )

        now = time.monotonic()

        if now - self.last_log_time >= 5.0:

            self.get_logger().info(
                f'Cleaned area: {cleaned_area:.2f} m² | '
                f'Repeated area: {repeated_area:.2f} m²'
            )

            self.last_log_time = now


def main(args=None):

    rclpy.init(args=args)

    node = CoverageNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()