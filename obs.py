#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy
import time


class Obs(Node):
    def __init__(self):
        super().__init__('obs_node' + str(int(time.time()*1000)))

        self.get_logger().info(f" OBS 시작했다옹 ")
        # QoS 설정
        lidar_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.lidar_sub = self.create_subscription(LaserScan, '/scan', self.lidar_callback, lidar_qos)

        # 퍼블리셔
        self.angle_pub = self.create_publisher(Float32, '/obs_angle', 10)
        self.avoid_pub = self.create_publisher(Bool, '/obs_avoid', 10)
        self.pre_avoid_pub = self.create_publisher(Bool, '/pre_avoid', 10)
        self.timer = self.create_timer(0.1, self.control)

        # 상태 변수
        self.right_min = 999.0
        self.left_min = 999.0

        self.last_angle = 0.0
        self.back_done = False
        self.back_start_time = None  # 회피 시작/복귀 시간 기록

        self.avoiding = False  # 회피 플래그
        self.returning = False  # 복귀 중 상태 플래그 추가

    def lidar_callback(self, msg):
        ranges = list(msg.ranges)

        right_ranges = [r if (r != float('inf') and r > 0.16) else 999.0 for r in ranges[225:250]]
        left_ranges = [r if (r != float('inf') and r > 0.16) else 999.0 for r in ranges[250:275]]
        self.right_min = min(right_ranges)
        self.left_min = min(left_ranges)

    def control(self):
        pre_avoid = self.right_min < 1.2 or self.left_min < 1.2
        pre_msg = Bool()
        pre_msg.data = pre_avoid
        self.pre_avoid_pub.publish(pre_msg)

        lidar_avoid = self.right_min < 0.7 or self.left_min < 0.7

        if lidar_avoid:
            self.avoiding = True
            self.returning = False  # 회피 시작 시 복귀 상태 해제

            if self.right_min < self.left_min:
                self.last_angle = -30
                self.get_logger().info(
                    f"[라이다] 오른쪽({self.right_min:.2f}m) 더 가까움 → 왼쪽 회피"
                )
            elif self.left_min < self.right_min:
                self.last_angle = 30
                self.get_logger().info(
                    f"[라이다] 왼쪽({self.left_min:.2f}m)  더 가까움 → 오른쪽 회피"
                )
            else:
                self.last_angle = 0.0
                self.get_logger().info("[라이다] 거리 동일 → 직진")

            self.back_start_time = time.time()
            self.back_done = False
            # 좌우 거리차 로그 삭제 완료

        avoid_msg = Bool()
        avoid_msg.data = self.avoiding
        self.avoid_pub.publish(avoid_msg)

        angle = self.avoid()
        self.publish_motor_command(angle)

    def avoid(self):
        if self.avoiding and self.last_angle != 0:
            if not self.returning:
                elapsed = time.time() - self.back_start_time
                if elapsed >= 0.4: 
                    self.returning = True
                    self.back_start_time = time.time()  # 복귀 각도 유지 시간 기록
                    self.get_logger().info(f"[복귀] 반대 방향 조향 적용 시작")
                    return -self.last_angle * 1.8
                else:
                    return self.last_angle

            else:  # returning == True, 복귀 각도 유지 중
                elapsed = time.time() - self.back_start_time
                if elapsed >= 0.8:
                    # 복귀 완료 처리
                    self.back_done = True
                    self.last_angle = 0.0
                    self.avoiding = False
                    self.returning = False
                    self.back_start_time = None
                    self.get_logger().info("[복귀] 회피 로직 종료")
                    return 0.0
                else:
                    return -self.last_angle * 1.8

        return 0.0

    def publish_motor_command(self, angle):
        angle_msg = Float32()
        angle_msg.data = float(angle)
        self.angle_pub.publish(angle_msg)


def main(args=None):
    rclpy.init(args=args)
    obs_node = Obs()
    rclpy.spin(obs_node)
    obs_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
