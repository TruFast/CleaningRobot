import rclpy
import math
import time

from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan


class CleaningController(Node):

    def __init__(self):
        super().__init__('cleaning_controller')

        # Публикация команд движения
        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        # Подписки
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.contact_sub = self.create_subscription(
            Contacts,
            '/world/empty_test/model/cleaning_robot/link/bumper_link/sensor/bumper_sensor/contact',
            self.contact_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        # Положение робота
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Бампер
        self.is_contact = False
        self.last_contact_time = 0.0
        self.contact_timeout = 0.5

        # Лидар: только передний сектор
        self.scan_received = False
        self.last_scan_time = 0.0
        self.scan_timeout = 1.0
        self.front_distance = float('inf')
        self.obstacle_distance = 0.35

        # Состояние робота
        self.state = 'FORWARD'

        # Скорости
        self.forward_speed = 0.4
        self.backward_speed = -0.1
        self.turn_speed = 0.5

        # Параметры манёвров
        self.back_distance = 0.05
        self.turn_angle = math.radians(15)
        self.turn_direction = 1

        self.probe_distance = 0.3
        self.correction_angle = math.radians(5)

        # Начальные координаты манёвра
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0

        self.get_logger().info('Cleaning controller started')

        self.timer = self.create_timer(0.1, self.control_loop)

    # ==========================================
    # ОДОМЕТРИЯ
    # ==========================================

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)

        self.yaw = math.atan2(sin_yaw, cos_yaw)

    # ==========================================
    # БАМПЕР
    # ==========================================

    def contact_callback(self, msg):

        if msg.contacts:
            self.is_contact = True
            self.last_contact_time = time.monotonic()

    # ==========================================
    # ЛИДАР
    # ==========================================

    def scan_callback(self, msg):

        front_ranges = []

        for i, distance in enumerate(msg.ranges):

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance >= msg.range_max:
                continue

            angle = math.degrees(
                msg.angle_min + i * msg.angle_increment
            )

            # Передний сектор: -30 ... +30 градусов
            if -30 <= angle <= 30:
                front_ranges.append(distance)

        self.front_distance = min(
            front_ranges,
            default=float('inf')
        )

        self.scan_received = True
        self.last_scan_time = time.monotonic()

    # ==========================================
    # ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ
    # ==========================================

    def get_distance(self, x1, y1, x2, y2):

        return math.hypot(x2 - x1, y2 - y1)

    def normalize_angle(self, angle):

        return math.atan2(math.sin(angle), math.cos(angle))

    def obstacle_detected(self):

        return self.front_distance < self.obstacle_distance

    # ==========================================
    # ОСНОВНОЙ ЦИКЛ УПРАВЛЕНИЯ
    # ==========================================

    def control_loop(self):

        msg = Twist()

        # Ожидание данных лидара
        if not self.scan_received:
            self.cmd_pub.publish(msg)
            return

        # Проверка актуальности данных
        if time.monotonic() - self.last_scan_time > self.scan_timeout:
            self.cmd_pub.publish(msg)
            return

        # Проверка освобождения бампера
        if self.is_contact:
            if time.monotonic() - self.last_contact_time > self.contact_timeout:
                self.is_contact = False

        # ======================================
        # 1. ДВИЖЕНИЕ ВПЕРЁД
        # ======================================

        if self.state == 'FORWARD':

            if self.is_contact or self.obstacle_detected():

                self.state = 'BACKWARD'

                self.start_x = self.x
                self.start_y = self.y

                self.get_logger().info(
                    'Obstacle detected by lidar or bumper'
                )

            else:
                msg.linear.x = self.forward_speed

        # ======================================
        # 2. ОТЪЕЗД НАЗАД
        # ======================================

        elif self.state == 'BACKWARD':

            distance = self.get_distance(
                self.start_x, self.start_y,
                self.x, self.y
            )

            if distance >= self.back_distance:

                self.state = 'TURN'
                self.start_yaw = self.yaw

                self.get_logger().info(
                    'Starting 20 degree left turn'
                )

            else:
                msg.linear.x = self.backward_speed

        # ======================================
        # 3. ПОВОРОТ ВЛЕВО НА 20 ГРАДУСОВ
        # ======================================

        elif self.state == 'TURN':

            turned_angle = abs(
                self.normalize_angle(self.yaw - self.start_yaw)
            )

            if turned_angle >= self.turn_angle:

                self.state = 'PROBE_FORWARD'

                self.start_x = self.x
                self.start_y = self.y

                self.get_logger().info(
                    'Left turn completed'
                )

            else:
                msg.angular.z = (
                    self.turn_direction * self.turn_speed
                )

        # ======================================
        # 4. ПРОВЕРОЧНЫЙ ПРОЕЗД
        # ======================================

        elif self.state == 'PROBE_FORWARD':

            if self.is_contact or self.obstacle_detected():

                self.state = 'BACKWARD'

                self.start_x = self.x
                self.start_y = self.y

                self.get_logger().info(
                    'Obstacle detected during probe movement'
                )

            else:

                distance = self.get_distance(
                    self.start_x, self.start_y,
                    self.x, self.y
                )

                if distance >= self.probe_distance:

                    self.state = 'TURN_RIGHT'
                    self.start_yaw = self.yaw

                    self.get_logger().info(
                        'Probe completed. Starting right correction'
                    )

                else:
                    msg.linear.x = self.forward_speed

        # ======================================
        # 5. КОРРЕКЦИЯ ВПРАВО НА 5 ГРАДУСОВ
        # ======================================

        elif self.state == 'TURN_RIGHT':

            turned_angle = abs(
                self.normalize_angle(self.yaw - self.start_yaw)
            )

            if turned_angle >= self.correction_angle:

                self.state = 'FORWARD'

                self.get_logger().info(
                    'Right correction completed'
                )

            else:
                msg.linear.x = self.forward_speed * 0.5
                msg.angular.z = -self.turn_speed

        self.cmd_pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = CleaningController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()