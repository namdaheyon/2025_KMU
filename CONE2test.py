import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String
from rclpy.qos import QoSProfile, ReliabilityPolicy
from collections import deque
import time

class AvoidCone(Node):
    def __init__(self):
        super().__init__('avoid_cone_node')

        # LiDAR QoS 설정
        qos_profile = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, qos_profile
        )

        # 모터 직접 퍼블리시
        self.motor_pub = self.create_publisher(Float32MultiArray, '/lava_cone_cmd', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)

        self.last_cone_seen_time = time.time()
        self.current_mode = 'cone'
        self.lane_mode_published = False
        self.cone_history = deque(maxlen=3)
        self.timer = self.create_timer(0.1, self.check_cone_timeout)

    def lidar_callback(self, msg):
        ranges = list(msg.ranges)
        right_ranges = [r if (r != float('inf') and r > 0.16) else 999.0 for r in ranges[170:250]]
        left_ranges  = [r if (r != float('inf') and r > 0.16) else 999.0 for r in ranges[250:330]]
        right_min = min(right_ranges)
        left_min = min(left_ranges)

        angle, speed, cone_detected = self.avoid_cone_logic(right_min, left_min)

        if cone_detected:
            self.last_cone_seen_time = time.time()
            if self.current_mode != 'cone':
                self.publish_mode('cone')

        # 바로 모터 퍼블리시
        self.publish_motor_command(angle, speed)

    def avoid_cone_logic(self, right_min, left_min):
        cone_detected = False
        angle = 0.0
        speed = 8.0

        if right_min < 0.7 or left_min < 0.7:
            cone_detected = True

        if cone_detected:
            if right_min < left_min:
                if right_min < 0.4:
                    angle = -80
                elif right_min < 0.6:
                    angle = -70
                self.get_logger().info(f"오른쪽 cone 감지: {right_min:.2f}m → angle {angle}")
            elif left_min < right_min:
                if left_min < 0.4:
                    angle = 80
                elif left_min < 0.6:
                    angle = 70
                self.get_logger().info(f"왼쪽 cone 감지: {left_min:.2f}m → angle {angle}")
            else:
                angle = 0.0

            if min(right_min, left_min) < 0.6:
                speed = 8.0

        return angle, speed, cone_detected

    def check_cone_timeout(self):
        now = time.time()
        if now - self.last_cone_seen_time > 1.0 and self.current_mode != 'lane':
            self.get_logger().info("1초 이상 cone 미검출 -> lane mode")
            self.publish_mode('lane')

    def publish_mode(self, mode_str):
        msg = String()
        msg.data = mode_str
        self.mode_pub.publish(msg)
        self.current_mode = mode_str
        if self.lane_mode_published:
            return
        if mode_str == 'lane':
            self.lane_mode_published = True

    def publish_motor_command(self, angle, speed):
        msg = Float32MultiArray()
        msg.data = [float(angle), float(speed)]
        self.motor_pub.publish(msg)
        self.get_logger().info(f'[MOTOR] angle={angle:.2f}, speed={speed:.1f}')

def main(args=None):
    rclpy.init(args=args)
    node = AvoidCone()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()