import math
from collections import deque

import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy
)

from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan


class MappingNode(Node):

    def __init__(self):
        super().__init__('mapping_node')

        # Размер ячейки карты
        self.resolution = 0.05

        # Карта препятствий: координаты ячейки -> log-odds
        self.grid = {}

        self.free_update = -0.4
        self.occupied_update = 0.85

        self.min_log_odds = -4.0
        self.max_log_odds = 4.0

        # История одометрии для синхронизации со сканами
        self.odom_history = deque(maxlen=400)

        # Последнее положение одометрии
        self.odom_received = False

        # Скорректированное положение робота
        self.corrected_pose = None

        # Предыдущий скан и положение одометрии
        self.previous_scan_points = None
        self.previous_odom_pose = None

        # Параметры сопоставления сканов
        self.scan_stride = 3
        self.matching_range = 5.0
        self.max_correspondence_distance = 0.35
        self.max_translation_correction = 0.12
        self.max_angle_correction = math.radians(8)
        self.min_matches = 15
        self.icp_iterations = 5

        self.scan_counter = 0

        # Подписки
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Публикация карты
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_pub = self.create_publisher(
            OccupancyGrid,
            '/map',
            map_qos
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_map
        )

        self.get_logger().info('Mapping node started')

    # ==========================================
    # ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ
    # ==========================================

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def world_to_cell(self, x, y):

        return (
            math.floor(x / self.resolution),
            math.floor(y / self.resolution)
        )

    # ==========================================
    # ОДОМЕТРИЯ
    # ==========================================

    def odom_callback(self, msg):

        stamp = (
            msg.header.stamp.sec +
            msg.header.stamp.nanosec * 1e-9
        )

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)

        yaw = math.atan2(sin_yaw, cos_yaw)

        # Сброс истории при перезапуске симуляционного времени
        if self.odom_history and stamp < self.odom_history[-1][0]:
            self.odom_history.clear()

        self.odom_history.append((stamp, x, y, yaw))

        self.odom_received = True

    # ==========================================
    # ПОЛОЖЕНИЕ РОБОТА НА МОМЕНТ СКАНА
    # ==========================================

    def get_pose_at(self, timestamp):

        history = self.odom_history

        if not history:
            return None

        for i in range(len(history) - 1):

            t0, x0, y0, yaw0 = history[i]
            t1, x1, y1, yaw1 = history[i + 1]

            if t0 <= timestamp <= t1:

                if t1 == t0:
                    return x0, y0, yaw0

                ratio = (timestamp - t0) / (t1 - t0)

                x = x0 + (x1 - x0) * ratio
                y = y0 + (y1 - y0) * ratio

                angle_difference = self.normalize_angle(
                    yaw1 - yaw0
                )

                yaw = yaw0 + angle_difference * ratio

                return x, y, self.normalize_angle(yaw)

        # Если время совпадает с последним измерением
        t, x, y, yaw = history[-1]

        if abs(timestamp - t) < 1e-6:
            return x, y, yaw

        return None

    # ==========================================
    # ПРЕОБРАЗОВАНИЕ СКАНА В ТОЧКИ
    # ==========================================

    def get_scan_points(self, msg):

        points = []

        for i in range(0, len(msg.ranges), self.scan_stride):

            distance = msg.ranges[i]

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min:
                continue

            if distance > self.matching_range:
                continue

            angle = (
                msg.angle_min +
                i * msg.angle_increment
            )

            points.append((
                distance * math.cos(angle),
                distance * math.sin(angle)
            ))

        return points

    # ==========================================
    # ПОВОРОТ И ПЕРЕНОС ТОЧКИ
    # ==========================================

    def transform_point(self, point, pose):

        px, py = point
        x, y, yaw = pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        return (
            x + c * px - s * py,
            y + s * px + c * py
        )

    # ==========================================
    # СОПОСТАВЛЕНИЕ ДВУХ СКАНОВ
    # ==========================================

    def match_scans(self, current_points, previous_points, initial_pose):

        if len(current_points) < self.min_matches:
            return None, 0.0, 0

        if len(previous_points) < self.min_matches:
            return None, 0.0, 0

        # Предыдущий скан переводим в общую систему координат
        reference_points = [
            self.transform_point(p, self.corrected_pose)
            for p in previous_points
        ]

        x, y, yaw = initial_pose

        max_distance_sq = (
            self.max_correspondence_distance ** 2
        )

        for _ in range(self.icp_iterations):

            pairs = []

            # Ищем ближайшие соответствующие точки
            for sx, sy in current_points:

                px, py = self.transform_point(
                    (sx, sy),
                    (x, y, yaw)
                )

                best_distance = max_distance_sq
                best_point = None

                for tx, ty in reference_points:

                    distance_sq = (
                        (px - tx) ** 2 +
                        (py - ty) ** 2
                    )

                    if distance_sq < best_distance:
                        best_distance = distance_sq
                        best_point = (tx, ty)

                if best_point is not None:
                    pairs.append((
                        sx, sy,
                        best_point[0],
                        best_point[1]
                    ))

            if len(pairs) < self.min_matches:
                return None, 0.0, len(pairs)

            # Центры соответствующих точек
            count = len(pairs)

            source_x = sum(p[0] for p in pairs) / count
            source_y = sum(p[1] for p in pairs) / count

            target_x = sum(p[2] for p in pairs) / count
            target_y = sum(p[3] for p in pairs) / count

            # Вычисление оптимального угла поворота
            a = 0.0
            b = 0.0

            for sx, sy, tx, ty in pairs:

                sx -= source_x
                sy -= source_y

                tx -= target_x
                ty -= target_y

                a += sx * tx + sy * ty
                b += sx * ty - sy * tx

            new_yaw = math.atan2(b, a)

            c = math.cos(new_yaw)
            s = math.sin(new_yaw)

            # Оптимальное положение робота
            new_x = target_x - (
                c * source_x - s * source_y
            )

            new_y = target_y - (
                s * source_x + c * source_y
            )

            x, y, yaw = new_x, new_y, new_yaw

        # Проверяем итоговую ошибку сопоставления
        total_error = 0.0
        matched_count = 0

        for sx, sy in current_points:

            px, py = self.transform_point(
                (sx, sy),
                (x, y, yaw)
            )

            nearest_distance = float('inf')

            for tx, ty in reference_points:

                distance = math.hypot(
                    px - tx,
                    py - ty
                )

                nearest_distance = min(
                    nearest_distance,
                    distance
                )

            if nearest_distance <= self.max_correspondence_distance:
                total_error += nearest_distance ** 2
                matched_count += 1

        if matched_count < self.min_matches:
            return None, 0.0, matched_count

        rms = math.sqrt(total_error / matched_count)

        return (x, y, yaw), rms, matched_count

    # ==========================================
    # ПРОГНОЗ ПОЛОЖЕНИЯ ПО ОДОМЕТРИИ
    # ==========================================

    def predict_pose(self, odom_pose):

        ox, oy, oyaw = odom_pose

        px, py, pyaw = self.previous_odom_pose
        cx, cy, cyaw = self.corrected_pose

        # Перемещение в системе координат предыдущей одометрии
        dx = ox - px
        dy = oy - py

        c = math.cos(pyaw)
        s = math.sin(pyaw)

        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy

        # Перенос в скорректированную систему координат
        x = cx + math.cos(cyaw) * local_x - math.sin(cyaw) * local_y
        y = cy + math.sin(cyaw) * local_x + math.cos(cyaw) * local_y

        yaw = self.normalize_angle(
            cyaw + self.normalize_angle(oyaw - pyaw)
        )

        return x, y, yaw

    # ==========================================
    # ОБНОВЛЕНИЕ КАРТЫ
    # ==========================================

    def update_cell(self, cell, value):

        current = self.grid.get(cell, 0.0)

        current += value

        self.grid[cell] = max(
            self.min_log_odds,
            min(self.max_log_odds, current)
        )

    def update_map(self, msg, pose):

        robot_x, robot_y, robot_yaw = pose

        free_cells = set()
        occupied_cells = set()

        for i, measured_distance in enumerate(msg.ranges):

            if math.isnan(measured_distance):
                continue

            if measured_distance < msg.range_min:
                continue

            is_obstacle = (
                math.isfinite(measured_distance) and
                measured_distance < msg.range_max - 0.001
            )

            if math.isfinite(measured_distance):
                distance = min(measured_distance, msg.range_max)
            else:
                distance = msg.range_max

            local_angle = (
                msg.angle_min +
                i * msg.angle_increment
            )

            global_angle = robot_yaw + local_angle

            end_x = robot_x + distance * math.cos(global_angle)
            end_y = robot_y + distance * math.sin(global_angle)

            steps = max(
                1,
                math.ceil(distance / (self.resolution * 0.5))
            )

            for step in range(steps):

                t = step / steps

                world_x = robot_x + t * (end_x - robot_x)
                world_y = robot_y + t * (end_y - robot_y)

                free_cells.add(
                    self.world_to_cell(world_x, world_y)
                )

            if is_obstacle:

                occupied_cells.add(
                    self.world_to_cell(end_x, end_y)
                )

        # Препятствие имеет приоритет над свободным пространством
        free_cells -= occupied_cells

        for cell in free_cells:
            self.update_cell(cell, self.free_update)

        for cell in occupied_cells:
            self.update_cell(cell, self.occupied_update)

    # ==========================================
    # ЛИДАР
    # ==========================================

    def scan_callback(self, msg):

        if not self.odom_received:
            return

        scan_timestamp = (
            msg.header.stamp.sec +
            msg.header.stamp.nanosec * 1e-9
        )

        odom_pose = self.get_pose_at(scan_timestamp)

        if odom_pose is None:
            return

        current_points = self.get_scan_points(msg)

        # Первый скан задаёт начало карты
        if self.corrected_pose is None:

            self.corrected_pose = odom_pose

            self.previous_odom_pose = odom_pose
            self.previous_scan_points = current_points

            self.update_map(msg, self.corrected_pose)
            return

        # Сначала рассчитываем положение по одометрии
        predicted_pose = self.predict_pose(odom_pose)

        # Затем пытаемся скорректировать его по лидару
        matched_pose, rms, matches = self.match_scans(
            current_points,
            self.previous_scan_points,
            predicted_pose
        )

        pose = predicted_pose
        status = 'odometry'

        if matched_pose is not None:

            correction_distance = math.hypot(
                matched_pose[0] - predicted_pose[0],
                matched_pose[1] - predicted_pose[1]
            )

            correction_angle = abs(
                self.normalize_angle(
                    matched_pose[2] - predicted_pose[2]
                )
            )

            # Не принимаем слишком большие коррекции
            if (
                rms < 0.15 and
                correction_distance <= self.max_translation_correction and
                correction_angle <= self.max_angle_correction
            ):

                pose = matched_pose
                status = 'scan matching'

        # Сохраняем новое положение и текущий скан
        self.corrected_pose = pose
        self.previous_odom_pose = odom_pose
        self.previous_scan_points = current_points

        # Строим карту по скорректированному положению
        self.update_map(msg, pose)

        self.scan_counter += 1

        # Диагностика раз в 2 секунды
        if self.scan_counter % 20 == 0:

            self.get_logger().info(
                f'Position correction: {status} | '
                f'matches: {matches} | '
                f'ICP error: {rms:.3f} m'
            )

    # ==========================================
    # ПУБЛИКАЦИЯ КАРТЫ
    # ==========================================

    def publish_map(self):

        if not self.grid:
            return

        min_x = min(cell[0] for cell in self.grid)
        max_x = max(cell[0] for cell in self.grid)

        min_y = min(cell[1] for cell in self.grid)
        max_y = max(cell[1] for cell in self.grid)

        width = max_x - min_x + 1
        height = max_y - min_y + 1

        msg = OccupancyGrid()

        now = self.get_clock().now().to_msg()

        msg.header.stamp = now
        msg.header.frame_id = 'odom'

        msg.info.map_load_time = now
        msg.info.resolution = self.resolution
        msg.info.width = width
        msg.info.height = height

        msg.info.origin.position.x = min_x * self.resolution
        msg.info.origin.position.y = min_y * self.resolution
        msg.info.origin.orientation.w = 1.0

        data = [-1] * (width * height)

        for (gx, gy), log_odds in self.grid.items():

            cell_x = gx - min_x
            cell_y = gy - min_y

            index = cell_y * width + cell_x

            probability = 1.0 / (
                1.0 + math.exp(-log_odds)
            )

            data[index] = int(probability * 100)

        msg.data = data

        self.map_pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = MappingNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()