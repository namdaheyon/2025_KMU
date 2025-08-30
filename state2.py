    #!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Int32, Bool
from sensor_msgs.msg import LaserScan, Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from collections import deque
import cv2, math, time

class KMUStateNode(Node):
    def __init__(self):
        super().__init__('kmu_state_node')

        self.STATE_TRAFFIC_LIGHT = 1
        self.STATE_LANE_FOLLOW = 2
        self.STATE_OBS = 3
        self.STATE_STOP = 4
        self.STATE_START = 5
        self.STATE_CONE_FOLLOW = 6
        self.STATE_OBS = 7

        self.current_state = self.STATE_LANE_FOLLOW
        #self.current_state = self.STATE_TRAFFIC_LIGHT
        self.traffic_handled = False
        self.high_speed_mode = False

            # sub pub
        self.lane_sub   = self.create_subscription(Float32, '/cv_lane', self.lane_callback, 10)
        self.lidar_sub  = self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.camera_sub = self.create_subscription(Image, '/camera/image_raw', self.camera_callback, 10)
        self.traffic_light_sub = self.create_subscription(String, '/traffic_light', self.traffic_light_callback, 10)
        self.mode_sub = self.create_subscription(String, '/mode', self.mode_callback, 10)
        self.lava_steer_sub = self.create_subscription(Float32MultiArray, '/lava_cone_cmd', self.lava_array_callback, 10)
        self.motor_pub = self.create_publisher(Float32MultiArray, 'xycar_motor', 10)
        self.state_pub = self.create_publisher(Int32, '/state', 10)
        self.bridge = CvBridge()
        self.angle_sub = self.create_subscription(Float32, '/obs_angle', self.obs_angle_callback, 10)
        self.avoid_sub = self.create_subscription(Bool, '/obs_avoid', self.obs_avoid_callback, 10)
        self.pre_avoid_sub = self.create_subscription(Bool, '/pre_avoid', self.pre_avoid_callback, 10)



            # vars
        self.lane_steer = 0.0
        self.lidar_data = None
        self.camera_image = None
        self.traffic_light_state = 'stop'
        self.mode = None
        self.OBS_steer = 0.0
        self.lava_steer = 0.0
        self.front_obstacle_distance = None
        self.lane_availability = {'left': True, 'right': True}

        #obs
        self.obs_steer = 0.0
        self.obs_speed = 0.0
        self.obs_avoiding = False
        self.pre_avoid = False


            # high speed
        self.window = deque(maxlen=15)
        #self.var_enter_deg = 5.0
        #self.var_exit_deg  = 7.0
        #self.min_hold_sec  = 2.0
        self.last_switch_time = self.get_clock().now()
        self.curve_hold_sec = 1.5
        self.curve_lock_until = 0.0

            # timers
        self.state_change_time = time.time()
        self.state_min_duration = 1.0
        self.timer = self.create_timer(0.1, self.state_manager)
        self.control_timer = self.create_timer(0.1, self.control_loop)

    def publish_state(self):
        self.state_pub.publish(Int32(data=self.current_state))

    def lane_callback(self, msg: Float32):
        v = float(msg.data)
        if math.isnan(v) or math.isinf(v):
            return
        self.lane_steer = v
        self.window.append(v)

    def lava_array_callback(self, msg: Float32MultiArray):
        if not msg.data:
            return
        self.lava_steer = float(msg.data[0])

    def lidar_callback(self, msg: LaserScan):
        self.lidar_data = msg
        self.front_obstacle_distance = self.check_front_obstacle(msg)

    def mode_callback(self, msg: String):
        self.mode = msg.data

    def camera_callback(self, msg: Image):
        self.camera_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def traffic_light_callback(self, msg: String):
        self.traffic_light_state = msg.data

    def obs_avoid_callback(self, msg: Bool):
        self.obs_avoiding = msg.data

    def obs_angle_callback(self, msg: Float32):
        self.obs_steer = float(msg.data)
    
    def pre_avoid_callback(self, msg: Bool):
        self.pre_avoid = msg.data


    def control_loop(self):
        if self.current_state == self.STATE_LANE_FOLLOW:
            steer = self.lane_steer

            if self.pre_avoid:   #obs 1.0m -> 10m/s 
                speed = 10.0
                self.get_logger().info(f'[PRE_AVOID] 장애물 1.0m 이내 감지 → speed=10')

            if len(self.window) >= 5:
                var = max(self.window) - min(self.window)
                mean_abs = sum(abs(x) for x in self.window) / len(self.window)
            else:
                var = 0.0
                mean_abs = 0.0

            now_sec = time.time()
            curve_locked = now_sec < self.curve_lock_until

            # 곡선이면 속도 6 유지 그리고 1.5초 락 연장
            if mean_abs > 30.0 or var > 20.0 or curve_locked:
                speed = 6.0
                if not curve_locked:
                    self.curve_lock_until = now_sec + self.curve_hold_sec
                self.get_logger().info(f'[CURVE] mean={mean_abs:.2f} var={var:.2f} lock_until={self.curve_lock_until:.1f} → speed=6')

            # 직선 고속 조건이더라도 곡선 락 중이면 진입 금지
            elif mean_abs < 13.0 and var < 15.0:
                speed = 15.0
                self.get_logger().info(f'[HIGH_SPEED] mean={mean_abs:.2f} var={var:.2f} → speed=15')

            else:
                speed = 7.0
                self.get_logger().info(f'[NORMAL] mean={mean_abs:.2f} var={var:.2f} → speed=8')
    
        elif self.current_state == self.STATE_CONE_FOLLOW:
            steer = self.lava_steer
            speed = 7.0
        elif self.current_state == self.STATE_STOP:
            steer = 0.0
            speed = 0.0
        elif self.current_state == self.STATE_TRAFFIC_LIGHT:
            steer = 0.0
            speed = 0.0
        elif self.current_state == self.STATE_START:
            steer = 0
            speed = 5.0
        elif self.current_state == self.STATE_OBS:
            steer = self.obs_steer
            speed = 7.0
        else:
            steer = self.lane_steer
            speed = 6.0
        

        motor_msg = Float32MultiArray()
        motor_msg.data = [float(steer), float(speed)]
        self.motor_pub.publish(motor_msg)
        self.get_logger().info(f'[MOTOR_CMD] state={self.current_state} speed={speed:.1f} steer={steer:.2f}')

    def state_manager(self):    
        now = time.time()
        if now - self.state_change_time < self.state_min_duration:
            return

        if self.current_state == self.STATE_TRAFFIC_LIGHT:
            if self.traffic_light_state == 'green':
                self.traffic_handled = True
                self.change_state(self.STATE_START)
            elif self.traffic_light_state == 'stop':
                self.change_state(self.STATE_TRAFFIC_LIGHT)

        elif self.current_state == self.STATE_START:
            if self.mode == 'lane':
                self.change_state(self.STATE_LANE_FOLLOW)
            else:
                self.change_state(self.STATE_CONE_FOLLOW)
                self.traffic_handled = False
            
        elif self.current_state == self.STATE_CONE_FOLLOW:
            if self.mode == 'lane':
                self.change_state(self.STATE_LANE_FOLLOW)
    

        elif self.current_state == self.STATE_LANE_FOLLOW:
            # 장애물 회피 확인
            if self.obs_avoiding:
                self.change_state(self.STATE_OBS)
                self.get_logger().info(f'[STATE_MANAGER] 장애물 회피 시작, state={self.current_state}')
            
        elif self.current_state == self.STATE_OBS:
            if not self.obs_avoiding:
                self.change_state(self.STATE_LANE_FOLLOW)
                self.get_logger().info(f'[STATE_MANAGER] 장애물 회피 종료 차선 복귀, state={self.current_state}')
        if self.mode is not None:
            self.get_logger().info(f'[STATE] mode={self.mode}')

    def change_state(self, new_state):
        if new_state != self.current_state:
            self.get_logger().info(f'State changed {self.current_state} -> {new_state}')
            self.current_state = new_state
            self.state_change_time = time.time()
            self.publish_state()

def main(args=None):
    rclpy.init(args=args)
    node = KMUStateNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
        main()