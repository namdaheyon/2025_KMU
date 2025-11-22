"""#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

class LaneAndTrafficNode(Node):
    def __init__(self):
        super().__init__('lane_and_traffic')
        # pubs
        self.lane_pub = self.create_publisher(Float32, '/cv_lane', 5)
        self.sig_pub = self.create_publisher(String, '/traffic_light', 10)
        print("start")
        # lane state
        self.steer = 0.0
        self.result_img = None
        self.real_img = None
        self.warp_img = None
        self.vis_img = None
        self.w = 640
        self.h = 480
        self.Minv = None
        self.pre_leftx = None
        self.pre_rightx = None
        self.current_leftX = None
        self.current_rightX = None
        self.mode = 0
        self.r_count = 0
        self.l_count = 0
        self.unchanged_leftx = False
        self.unchanged_rightx = False

        # traffic light state
        self.green_detected = False

        # camera
        self.video_path = 0  # 공유 카메라 하나만 사용
        self.cap = cv2.VideoCapture(self.video_path)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        # main timer
        self.timer = self.create_timer(0.01, self.loop)  # 약 100Hz

    # ========== traffic light ==========
    def process_traffic_light(self, image):
        roi = image[0:120, 160:480]
        if self.detect_green(roi):
            self.green_detected = True

        msg = String()
        msg.data = 'green' if self.green_detected else 'stop'
        self.sig_pub.publish(msg)
        self.get_logger().info(f'traffic {msg.data}')     # ← 추가

    def detect_green(self, roi):
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lower_green = (50, 90, 90)
        upper_green = (82, 255, 255)
        mask = cv2.inRange(hsv, lower_green, upper_green)
        green_ratio = cv2.countNonZero(mask) / (roi.shape[0] * roi.shape[1])
        return green_ratio > 0.01

    # ========== lane detection ==========
    def publish_steer(self):
        assert isinstance(self.steer, float), 'lane steer type error(must float)'
        msg = Float32()
        msg.data = self.steer
        self.lane_pub.publish(msg)
        #self.get_logger().info(f'스티어:{msg.data}')

    def histogram(self):
        histogram = np.sum(self.warp_img[int(self.h/3):, :], axis=0)
        X_offset = 80
        right_offset = self.w//2 + X_offset
        warp_img_colored = cv2.cvtColor(self.warp_img, cv2.COLOR_GRAY2BGR)
        combined_img = np.hstack((warp_img_colored, self.real_img))

        start_leftX = np.argmax(histogram[:self.w//2 - X_offset]) if np.any(histogram[:self.w//2 - X_offset]) > 0 else -1
        start_rightX = np.argmax(histogram[right_offset:]) + right_offset if np.any(histogram[right_offset:] > 0) else 641
        self.find_lane(int(start_leftX), int(start_rightX))

    def find_lane(self, start_leftX, start_rightX):
        left_conditions = np.array([self.pre_leftx and (abs(self.pre_leftx - start_leftX) >= 60) and (self.pre_leftx >= 0)])
        left_values = np.array([self.pre_leftx])
        self.current_leftX = np.where(left_conditions, left_values, start_leftX)[0]

        right_conditions = np.array([self.pre_rightx and ((abs(self.pre_rightx - start_rightX) >= 60)) and (self.pre_rightx <= 640)])
        right_values = np.array([self.pre_rightx])
        self.current_rightX = np.where(right_conditions, right_values, start_rightX)[0]

        self.l_count = self.l_count + 1 if (self.pre_leftx==self.current_leftX and self.current_leftX != -1) else 0
        self.r_count = self.r_count + 1 if (self.pre_rightx==self.current_rightX and self.current_rightX != 641) else 0

        if self.l_count > 15:
            self.unchanged_leftx = True
            self.l_count = 0
            self.current_leftX = start_leftX
        else:
            self.unchanged_leftx = False

        if self.r_count > 15:
            self.unchanged_rightx = True
            self.r_count = 0
            self.current_rightX = start_rightX
        else:
            self.unchanged_rightx = False

        self.pre_leftx = self.current_leftX
        self.pre_rightx = self.current_rightX

        self.steer = self.sliding_window(self.current_leftX, self.current_rightX)
        self.publish_steer()

    def sliding_window(self, current_leftX:int, current_rightX:int) -> float:
        left_firstX = current_leftX
        right_firstX = current_rightX

        num_windows = 14
        window_h = np.int16(self.warp_img.shape[0] / num_windows)
        nonzero = self.warp_img.nonzero()
        nonzeroy = np.array(nonzero[0])
        nonzerox = np.array(nonzero[1])

        min_num_pixel = 5
        window_margin = 90
        center_points = []

        for window in range(num_windows):
            window_y_low = self.warp_img.shape[0] - (window + 1) * window_h
            window_y_high = self.warp_img.shape[0] - window * window_h
            window_leftx_min = current_leftX - window_margin
            window_leftx_max = current_leftX + window_margin
            window_rightx_min = current_rightX - window_margin
            window_rightx_max = current_rightX + window_margin

            if window in {4,6,7,9}:
                current_centerX = int((current_rightX + current_leftX) / 2)
                current_centerY = int((window_y_high + window_y_low) / 2)

                center_pts = np.float32([[current_centerX, current_centerY]]).reshape(-1,1,2)
                real_center = cv2.perspectiveTransform(center_pts, self.Minv).reshape(-1,2).astype(int)
                cv2.circle(self.warp_img, (current_centerX, current_centerY), 2, (255,255,255), -1)

                center_points.append((tuple(real_center[0])))
                cv2.circle(self.real_img, tuple(real_center[0]), 3, (255,0,0), -1)

            cv2.rectangle(self.warp_img, (int(window_leftx_min), int(window_y_low)),(int(window_leftx_max), int(window_y_high)), (255,255,0),2)
            cv2.rectangle(self.warp_img, (int(window_rightx_min), int(window_y_low)),(int(window_rightx_max), int(window_y_high)), (255,255,0),2)

            left_window_inds = ((nonzeroy > window_y_low) & (nonzeroy < window_y_high) & (nonzerox > window_leftx_min) & (nonzerox < window_leftx_max)).nonzero()[0]
            right_window_inds = ((nonzeroy > window_y_low) & (nonzeroy < window_y_high) & (nonzerox > window_rightx_min) & (nonzerox < window_rightx_max)).nonzero()[0]

            if len(right_window_inds) > min_num_pixel:
                current_rightX = int(np.percentile(nonzerox[right_window_inds], 3))
            if len(left_window_inds) > min_num_pixel:
                current_leftX = int(np.percentile(nonzerox[left_window_inds], 97))

        self.vis_img = self.warp_img.copy()

        cv2.line(self.vis_img, (int(self.w//2 - 80),0), (int(self.w//2 - 80),self.h), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)
        cv2.line(self.vis_img, (int(80+self.w//2),0), (int(self.w//2 + 80),self.h), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)
        cv2.line(self.vis_img, (0,self.h//2), (self.w, self.h//2), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)

        result_count = self.calculate_encoder_count(center_points, current_leftX, left_firstX, current_rightX, right_firstX)
        return result_count

    def calculate_encoder_count(self, center_points:list, left_last_X:int, left_first_X:int, right_last_X:int, right_first_X:int):
        conditions = {
            (right_last_X < 320 and abs(right_last_X-right_first_X)>200): 1,
            (320 < left_last_X and abs(left_first_X - left_last_X)>200): 2
        }
        self.mode = conditions.get(True, 0)

        a = 2
        b = 18

        center_points = np.array(center_points)
        mean_center = np.mean(center_points[:,0])
        steer = (mean_center - self.w//2)/a

        first_center = center_points[3][0]
        last_center = center_points[0][0]
        diff = first_center - last_center

        if abs(diff) > 2:
            steer = steer + diff/b

        steer = np.clip(steer, -51.0, 51.0)
        rounded_steer = round(steer, 1)

        real_mode_map = {1: 50.0, 2: -50.0}
        rounded_steer = real_mode_map.get(self.mode, -round(steer, 1))

        self.mode = 0
        return -rounded_steer

    # ========== main loop ==========
    def loop(self):
        if not self.cap.isOpened():
            self.get_logger().error('camera open fail')
            rclpy.shutdown()
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning('no frame')
            return

        # traffic first 혹은 순서 무관
        self.process_traffic_light(frame)

        # lane
        self.real_img = frame
        self.h, self.w, _ = self.real_img.shape
        img = cv2.cvtColor(self.real_img, cv2.COLOR_BGR2GRAY)
        img = cv2.GaussianBlur(img, (5,5), 0)
        img = cv2.Canny(img, 100, 255)

        h = img.shape[0]
        w = img.shape[1]
        src = np.float32([[60,320],
                          [w-60,320],
                          [0,h-120],
                          [w,h-120]])
        dst = np.float32([[0,0],
                          [w,0],
                          [0,h],
                          [w,h]])
        M = cv2.getPerspectiveTransform(src, dst)
        self.Minv = cv2.getPerspectiveTransform(dst, src)
        self.warp_img = cv2.warpPerspective(img, M, (w,h))

        self.histogram()

        # 디버그 창 필요하면 주석 해제
        warp_img_colored = cv2.cvtColor(self.warp_img, cv2.COLOR_GRAY2BGR)
        combined_img = np.hstack((warp_img_colored, self.real_img))
        #cv2.imshow('result', combined_img)
        if cv2.waitKey(1) == ord('q'):
           rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = LaneAndTrafficNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap.isOpened():
            node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
"""
# 깃허브 테스트



#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class LaneAndTrafficNode(Node):
    def __init__(self):
        super().__init__('lane_and_traffic')
        # pubs
        self.lane_pub = self.create_publisher(Float32, '/cv_lane', 5)
        self.sig_pub = self.create_publisher(String, '/traffic_light', 10)
        self.yellow_pub = self.create_publisher(String, '/yellow_side', 10)  # 노란색 좌/우 퍼블리셔

        print("start")

        # lane state
        self.steer = 0.0
        self.result_img = None
        self.real_img = None
        self.warp_img = None
        self.warp_bgr = None
        self.vis_img = None
        self.w = 640
        self.h = 480
        self.Minv = None
        self.pre_leftx = None
        self.pre_rightx = None
        self.current_leftX = None
        self.current_rightX = None
        self.mode = 0
        self.r_count = 0
        self.l_count = 0
        self.unchanged_leftx = False
        self.unchanged_rightx = False

        # traffic light state
        self.green_detected = False

        # camera
        self.video_path = 0  # 공유 카메라 하나만 사용
        self.cap = cv2.VideoCapture(self.video_path)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        # main timer
        self.timer = self.create_timer(0.01, self.loop)  # 약 100Hz

    # ========== traffic light ==========
    def process_traffic_light(self, image):
        roi = image[0:150, 140:500]
        if self.detect_green(roi):
            self.green_detected = True

        msg = String()
        msg.data = 'green' if self.green_detected else 'stop'
        self.sig_pub.publish(msg)
        self.get_logger().info(f'traffic {msg.data}')

    def detect_green(self, roi):
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lower_green = (45, 90, 90)
        upper_green = (90, 255, 255)
        mask = cv2.inRange(hsv, lower_green, upper_green)
        green_ratio = cv2.countNonZero(mask) / (roi.shape[0] * roi.shape[1])
        return green_ratio > 0.01

    # ========== yellow lane detection ==========
    def process_yellow_side(self):
        if self.warp_bgr is None:
            return

        hsv = cv2.cvtColor(self.warp_bgr, cv2.COLOR_BGR2HSV)
        lower_yellow = np.array([20, 60, 60])
        upper_yellow = np.array([35, 255, 255])
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        h, w = mask.shape
        left_mask = mask[:, :w//2]
        right_mask = mask[:, w//2:]

        left_count = cv2.countNonZero(left_mask)
        right_count = cv2.countNonZero(right_mask)

        msg = String()
        if left_count > right_count:
            msg.data = "y_left"
        elif right_count > left_count:
            msg.data = "y_right"
        else:
            msg.data = "center"

        self.yellow_pub.publish(msg)
        self.get_logger().info(f"[노란색 검출] L:{left_count} R:{right_count} → {msg.data}")

    # ========== lane detection ==========
    def publish_steer(self):
        assert isinstance(self.steer, float), 'lane steer type error(must float)'
        msg = Float32()
        msg.data = self.steer
        self.lane_pub.publish(msg)

    def histogram(self):
        histogram = np.sum(self.warp_img[int(self.h/3):, :], axis=0)
        X_offset = 80
        right_offset = self.w//2 + X_offset
        warp_img_colored = cv2.cvtColor(self.warp_img, cv2.COLOR_GRAY2BGR)
        combined_img = np.hstack((warp_img_colored, self.real_img))

        start_leftX = np.argmax(histogram[:self.w//2 - X_offset]) if np.any(histogram[:self.w//2 - X_offset]) > 0 else -1
        start_rightX = np.argmax(histogram[right_offset:]) + right_offset if np.any(histogram[right_offset:]) > 0 else 641
        self.find_lane(int(start_leftX), int(start_rightX))

    def find_lane(self, start_leftX, start_rightX):
        left_conditions = np.array([self.pre_leftx and (abs(self.pre_leftx - start_leftX) >= 60) and (self.pre_leftx >= 0)])
        left_values = np.array([self.pre_leftx])
        self.current_leftX = np.where(left_conditions, left_values, start_leftX)[0]

        right_conditions = np.array([self.pre_rightx and ((abs(self.pre_rightx - start_rightX) >= 60)) and (self.pre_rightx <= 640)])
        right_values = np.array([self.pre_rightx])
        self.current_rightX = np.where(right_conditions, right_values, start_rightX)[0]

        self.l_count = self.l_count + 1 if (self.pre_leftx==self.current_leftX and self.current_leftX != -1) else 0
        self.r_count = self.r_count + 1 if (self.pre_rightx==self.current_rightX and self.current_rightX != 641) else 0

        if self.l_count > 15:
            self.unchanged_leftx = True
            self.l_count = 0
            self.current_leftX = start_leftX
        else:
            self.unchanged_leftx = False

        if self.r_count > 15:
            self.unchanged_rightx = True
            self.r_count = 0
            self.current_rightX = start_rightX
        else:
            self.unchanged_rightx = False
        cv2.rectangle(self.real_img, (140, 0), (500, 150), (0, 255, 0), 2)

        self.pre_leftx = self.current_leftX
        self.pre_rightx = self.current_rightX

        self.steer = self.sliding_window(self.current_leftX, self.current_rightX)
        self.publish_steer()

    def sliding_window(self, current_leftX:int, current_rightX:int) -> float:
        left_firstX = current_leftX
        right_firstX = current_rightX

        num_windows = 14
        window_h = np.int16(self.warp_img.shape[0] / num_windows)
        nonzero = self.warp_img.nonzero()
        nonzeroy = np.array(nonzero[0])
        nonzerox = np.array(nonzero[1])

        min_num_pixel = 5
        window_margin = 90
        center_points = []

        for window in range(num_windows):
            window_y_low = self.warp_img.shape[0] - (window + 1) * window_h
            window_y_high = self.warp_img.shape[0] - window * window_h
            window_leftx_min = current_leftX - window_margin
            window_leftx_max = current_leftX + window_margin
            window_rightx_min = current_rightX - window_margin
            window_rightx_max = current_rightX + window_margin

            if window in {4,6,7,9}:
                current_centerX = int((current_rightX + current_leftX) / 2)
                current_centerY = int((window_y_high + window_y_low) / 2)

                center_pts = np.float32([[current_centerX, current_centerY]]).reshape(-1,1,2)
                real_center = cv2.perspectiveTransform(center_pts, self.Minv).reshape(-1,2).astype(int)
                cv2.circle(self.warp_img, (current_centerX, current_centerY), 2, (255,255,255), -1)

                center_points.append((tuple(real_center[0])))
                cv2.circle(self.real_img, tuple(real_center[0]), 3, (255,0,0), -1)

            cv2.rectangle(self.warp_img, (int(window_leftx_min), int(window_y_low)),(int(window_leftx_max), int(window_y_high)), (255,255,0),2)
            cv2.rectangle(self.warp_img, (int(window_rightx_min), int(window_y_low)),(int(window_rightx_max), int(window_y_high)), (255,255,0),2)

            left_window_inds = ((nonzeroy > window_y_low) & (nonzeroy < window_y_high) & (nonzerox > window_leftx_min) & (nonzerox < window_leftx_max)).nonzero()[0]
            right_window_inds = ((nonzeroy > window_y_low) & (nonzeroy < window_y_high) & (nonzerox > window_rightx_min) & (nonzerox < window_rightx_max)).nonzero()[0]

            if len(right_window_inds) > min_num_pixel:
                current_rightX = int(np.percentile(nonzerox[right_window_inds], 3))
            if len(left_window_inds) > min_num_pixel:
                current_leftX = int(np.percentile(nonzerox[left_window_inds], 97))

        self.vis_img = self.warp_img.copy()

        cv2.line(self.vis_img, (int(self.w//2 - 80),0), (int(self.w//2 - 80),self.h), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)
        cv2.line(self.vis_img, (int(80+self.w//2),0), (int(self.w//2 + 80),self.h), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)
        cv2.line(self.vis_img, (0,self.h//2), (self.w, self.h//2), color=(255,255,255), thickness=1, lineType=cv2.LINE_AA)

        result_count = self.calculate_encoder_count(center_points, current_leftX, left_firstX, current_rightX, right_firstX)
        return result_count

    def calculate_encoder_count(self, center_points:list, left_last_X:int, left_first_X:int, right_last_X:int, right_first_X:int):
        conditions = {
            (right_last_X < 320 and abs(right_last_X-right_first_X)>200): 1,
            (320 < left_last_X and abs(left_first_X - left_last_X)>200): 2
        }
        self.mode = conditions.get(True, 0)

        a = 2
        b = 14

        center_points = np.array(center_points)
        mean_center = np.mean(center_points[:,0])
        steer = (mean_center - self.w//2)/a

        first_center = center_points[3][0]
        last_center = center_points[0][0]
        diff = first_center - last_center

        if abs(diff) > 2:
            steer = steer + diff/b

        steer = np.clip(steer, -51.0, 51.0)
        rounded_steer = round(steer, 1)

        real_mode_map = {1: 50.0, 2: -50.0}
        rounded_steer = real_mode_map.get(self.mode, -round(steer, 1))
        cv2.rectangle(self.real_img, (140, 0), (500, 150), (0, 255, 0), 2)


        self.mode = 0
        return -rounded_steer

    # ========== main loop ==========
    def loop(self):
        if not self.cap.isOpened():
            self.get_logger().error('camera open fail')
            rclpy.shutdown()
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning('no frame')
            return

        # traffic first
        self.process_traffic_light(frame)

        # lane
        self.real_img = frame
        self.h, self.w, _ = self.real_img.shape
        cv2.rectangle(self.real_img, (140, 0), (500, 150), (0, 255, 0), 2) #traffic roi
        # 버드아이뷰 ROI
        img = cv2.cvtColor(self.real_img, cv2.COLOR_BGR2GRAY)
        img = cv2.GaussianBlur(img, (5,5), 0)
        img = cv2.Canny(img, 90, 255)

        h = img.shape[0]
        w = img.shape[1]
        src = np.float32([[60,320],
                          [w-60,320],
                          [0,h-120],
                          [w,h-120]])
        dst = np.float32([[0,0],
                          [w,0],
                          [0,h],
                          [w,h]])
        M = cv2.getPerspectiveTransform(src, dst)
        self.Minv = cv2.getPerspectiveTransform(dst, src)
        self.warp_img = cv2.warpPerspective(img, M, (w,h))
        self.warp_bgr = cv2.warpPerspective(self.real_img, M, (w,h))  # BGR 버전 추가

        self.histogram()
        self.process_yellow_side()  # 노란색 검출 실행

        # 디버그 창 필요하면 주석 해제
        warp_img_colored = cv2.cvtColor(self.warp_img, cv2.COLOR_GRAY2BGR)
        combined_img = np.hstack((warp_img_colored, self.real_img))
        cv2.imshow('result', combined_img)
        if cv2.waitKey(1) == ord('q'):
           rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = LaneAndTrafficNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap.isOpened():
            node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
