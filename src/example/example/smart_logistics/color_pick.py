#!/usr/bin/env python3
# Color tracking pick-and-place — coordinated with line follower
# Flow: line follow → detect red (cy > APPROACH_Y_MIN) → body-align approach → pick → lift → resume LF → LF stops → place
import cv2
import queue
import threading
import numpy as np
import time
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sdk.pid import PID
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState
import sdk.yaml_handle as yaml_handle


# ── servo config（舵机配置）────────────────
SERVO_PITCH   = 1   # pitch servo（俯仰舵机）
SERVO_YAW     = 2   # yaw servo（偏航舵机）
SERVO_ARM     = 3   # arm lift servo（抬臂舵机）
SERVO_GRIPPER = 4   # gripper servo（夹爪舵机）

PITCH_INIT = 1200   # pitch initial position（俯仰初始位置）
YAW_INIT   = 1500   # yaw initial position（偏航初始位置）
ARM_DOWN   = 1200   # arm lowered（机械臂下降）
ARM_UP     = 1800   # arm raised（机械臂抬起）
GRIP_CLOSE = 1700   # gripper closed（夹爪闭合）
GRIP_OPEN  = 2200   # gripper opened（夹爪张开）

# ── tracking config（追踪配置）─────────────
IMG_SIZE     = (320, 240)
IMG_CENTER_X = IMG_SIZE[0] // 2              # image center X（图像中心 X）
APPROACH_Y_MIN  = 70                         # cy > this → start approach（cy 大于此值开始靠近）
PICK_Y_THRESHOLD = 160                       # cy > this → trigger pick（cy 大于此值触发夹取）
ROI_W = int(IMG_SIZE[0] * 0.9)               # ROI width（感兴趣区域宽度）
ROI_H = int(IMG_SIZE[1] * 0.8)               # ROI height（感兴趣区域高度）


class ColorTrackPick(Node):
    def __init__(self):
        super().__init__('color_track_pick')

        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {})
        self.target_color = None

        self.bridge = CvBridge()

        # publishers
        self.pwm_pub = self.create_publisher(SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)
        self.cmd_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.img_pub = self.create_publisher(Image, '~/image_result', 1)
        self.picked_pub = self.create_publisher(Bool, '~/picked', 1)
        self.state_pub = self.create_publisher(String, '~/state_topic', 1)

        # subscriber
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 1)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 1)

        # service clients
        self.lf_running_cli = self.create_client(SetBool, '/line_follow/set_running')
        self.controller_client = self.create_client(Trigger, '/ros_robot_controller/init_finish')

        # own services
        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        self.create_service(SetBool, '~/place', self.place_callback)
        self.create_service(SetString, '~/set_target_color', self.set_target_color_callback)
        self.create_service(Trigger, '~/start_track', self.start_track_callback)

        # state
        self.running = False
        self.state = 'IDLE'
        self.state_timer = 0.0
        self.arm_pos = ARM_DOWN
        self.grip_pos = GRIP_OPEN
        self.has_picked = False
        self.cmd_zero_count = 0
        self.no_lf = False
l
        # body-motion PID (for APPROACHING)
        self.pid_angular = PID(P=0.012, I=0.0, D=0.0)
        self.pid_angular.SetPoint = IMG_CENTER_X

        # init servos after controller is ready
        self._init_timer = self.create_timer(0.5, self._init_servos)

        # image queue + thread
        self.img_queue = queue.Queue(maxsize=2)
        self.thread = threading.Thread(target=self.main_loop, daemon=True)
        self.thread.start()

        self.get_logger().info('\033[1;32mColor track pick ready\033[0m')

    # ── service client ──────────────────────
    def _lf_set_running(self, enable):
        if not self.lf_running_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('\033[1;31mLF unavailable\033[0m')
            return
        req = SetBool.Request()
        req.data = enable
        self.lf_running_cli.call_async(req)

    # ── own services ────────────────────────
    def init_finish_callback(self, req, resp):
        resp.success = True
        return resp

    def set_running_callback(self, req, resp):
        self.running = req.data
        if req.data:
            self.state = 'TRACKING'
            self.has_picked = False
            self.cmd_zero_count = 0
            resp.message = 'started'
        else:
            self.state = 'IDLE'
            self._stop_body()
            resp.message = 'stopped'
        resp.success = True
        self._publish_state()
        self.get_logger().info(f'\033[1;36m{resp.message}\033[0m')
        return resp

    def place_callback(self, req, resp):
        if req.data and self.has_picked:
            self.state = 'PLACING'
            self.state_timer = time.time()
            resp.success = True
            resp.message = 'placing'
            self._publish_state()
            self.get_logger().info('\033[1;33mPlace triggered\033[0m')
        else:
            resp.success = False
            resp.message = 'not holding'
        return resp

    def set_target_color_callback(self, req, resp):
        color_name = req.data.strip().lower()
        color = self.lab_data.get(color_name)
        if color is None:
            resp.success = False
            resp.message = f'unknown color: {color_name}'
            return resp
        self.target_color = color
        self.running = True
        self.state = 'TRACKING'
        self.has_picked = False
        self.cmd_zero_count = 0
        self.no_lf = True
        self._publish_state()
        resp.success = True
        resp.message = f'set to {color_name}'
        self.get_logger().info(f'\033[1;36mTarget color: {color_name}\033[0m')
        return resp

    def start_track_callback(self, req, resp):
        if self.state in ('DETECTING', 'IDLE'):
            self.running = True
            self.state = 'TRACKING'
            self.has_picked = False
            self.cmd_zero_count = 0
            self.no_lf = True
            self._publish_state()
            resp.success = True
            resp.message = 'tracking'
            self.get_logger().info('\033[1;36mStart tracking\033[0m')
        else:
            resp.success = False
            resp.message = f'busy: {self.state}'
        return resp

    # ── subscriptions ───────────────────────
    def image_callback(self, msg):
        if self.img_queue.full():
            try:
                self.img_queue.get_nowait()
            except queue.Empty:
                pass
        self.img_queue.put_nowait(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def cmd_callback(self, msg):
        if self.state == 'TRACKING' and self.has_picked:
            if msg.linear.x == 0.0 and msg. angular.z == 0.0:
                self.cmd_zero_count += 1
                if self.cmd_zero_count >= 15:
                    self.state = 'PLACING'
                    self.state_timer = time.time()
                    self.cmd_zero_count = 0
                    self._publish_state()
                    self.get_logger().info('\033[1;33mLF stopped — place\033[0m')
            else:
                self.cmd_zero_count = 0

    def _init_servos(self):
        if not self.controller_client.wait_for_service(timeout_sec=0.0):
            return
        if self.pwm_pub.get_subscription_count() == 0:
            return

        self._set_servos([SERVO_PITCH, PITCH_INIT],
                         [SERVO_YAW, YAW_INIT],
                         [SERVO_ARM, ARM_DOWN],
                         [SERVO_GRIPPER, GRIP_OPEN],
                        duration=0.5)
        self._init_timer.cancel()
        self.get_logger().info('\033[1;36mInit servos\033[0m')

    # ── helpers ─────────────────────────────
    def _stop_body(self):
        self.cmd_pub.publish(Twist())

    def _set_servos(self, *servos, duration=0.05):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for s in servos:
            st = PWMServoState()
            st.id = [int(s[0])]
            st.position = [int(s[1])]
            msg.state.append(st)
        self.pwm_pub.publish(msg)

    def _sync_arm_grip(self, duration=0.05):
        self._set_servos([SERVO_ARM, self.arm_pos],
                         [SERVO_GRIPPER, self.grip_pos],
                         duration=duration)

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.picked_pub.publish(Bool(data=self.has_picked))

    # ── main loop ───────────────────────────
    def main_loop(self):
        while rclpy.ok():
            try:
                img = self.img_queue.get(timeout=0.05)
            except queue.Empty:
                time.sleep(0.01)
                continue

            if not self.running:
                continue

            result = self.process(img)
            # cv2.imshow('Color Track Pick', result)
            cv2.waitKey(1)
            self.img_pub.publish(self.bridge.cv2_to_imgmsg(result, 'bgr8'))

    # ── image processing ────────────────────
    def process(self, img):
        h, w = img.shape[:2]
        resized = cv2.resize(img, IMG_SIZE, interpolation=cv2.INTER_NEAREST)
        blurred = cv2.GaussianBlur(resized, (3, 3), 3)
        lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)

        if self.target_color is None:
            self._state_machine(False, 0, 0, 0)
            return self._draw_overlays(img, w, h)

        mask = cv2.inRange(lab,
                           (self.target_color['min'][0], self.target_color['min'][1], self.target_color['min'][2]),
                           (self.target_color['max'][0], self.target_color['max'][1], self.target_color['max'][2]))
        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        # ROI mask: keep only central 0.9w x 0.8h
        roi_mask = np.zeros(IMG_SIZE[::-1], dtype=np.uint8)
        rx = (IMG_SIZE[0] - ROI_W) // 2
        ry = (IMG_SIZE[1] - ROI_H) // 2
        cv2.rectangle(roi_mask, (rx, ry), (rx + ROI_W, ry + ROI_H), 255, -1)
        dilated = cv2.bitwise_and(dilated, dilated, mask=roi_mask)
        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]

        found = False
        cx, cy, radius = 0, 0, 0

        if contours:
            # filter out small noise, then pick closest to image center X
            valid = [(cv2.contourArea(c), c) for c in contours if cv2.contourArea(c) > 20]
            if valid:
                best = min(valid, key=lambda a_c: abs(IMG_CENTER_X - int(cv2.minEnclosingCircle(a_c[1])[0][0])))
                (cx, cy), radius = cv2.minEnclosingCircle(best[1])
                cx, cy, radius = int(cx), int(cy), int(radius)
                found = True

                cx_orig = int(cx * w / IMG_SIZE[0])
                cy_orig = int(cy * h / IMG_SIZE[1])
                r_orig = int(radius * w / IMG_SIZE[0])

                cv2.circle(img, (cx_orig, cy_orig), r_orig, (0, 255, 0), 2)
                cv2.circle(img, (cx_orig, cy_orig), 3, (0, 0, 255), -1)
                cv2.putText(img, f'X:{cx_orig} Y:{cy_orig} R:{r_orig}', (cx_orig + r_orig + 5, cy_orig),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        self._state_machine(found, cx, cy, radius)

        return self._draw_overlays(img, w, h)

    def _draw_overlays(self, img, w, h):
        """Draw ROI rectangle and pick-threshold crosshair on the image."""
        rx_orig = int((IMG_SIZE[0] - ROI_W) // 2 * w / IMG_SIZE[0])
        ry_orig = int((IMG_SIZE[1] - ROI_H) // 2 * h / IMG_SIZE[1])
        rw_orig = int(ROI_W * w / IMG_SIZE[0])
        rh_orig = int(ROI_H * h / IMG_SIZE[1])
        cv2.rectangle(img, (rx_orig, ry_orig), (rx_orig + rw_orig, ry_orig + rh_orig), (255, 255, 0), 1)

        if self.state != 'IDLE':
            ref_x = int(IMG_CENTER_X * w / IMG_SIZE[0])
            ref_y = int(PICK_Y_THRESHOLD * h / IMG_SIZE[1])
            cv2.line(img, (ref_x, 0), (ref_x, h), (0, 255, 255), 2)
            cv2.line(img, (0, ref_y), (w, ref_y), (0, 255, 255), 2)
        return img

    # ── state machine ───────────────────────
    def _state_machine(self, found, cx, cy, radius):
        now = time.time()

        if self.state == 'TRACKING':
            if found and not self.has_picked and cy > APPROACH_Y_MIN:
                self._lf_set_running(False)
                self.state = 'APPROACHING'
                self.state_timer = now
                self._publish_state()
                self.get_logger().info('\033[1;35mRed detected\033[0m')

        elif self.state == 'APPROACHING':
            if not found:
                self._stop_body()
                if not self.no_lf:
                    self._lf_set_running(True)
                self.state = 'TRACKING'
                self._publish_state()
                self.get_logger().info('\033[1;31mRed lost\033[0m')
                return

            twist = Twist()
            error_x = IMG_CENTER_X - cx

            if abs(error_x) > 12:
                self.pid_angular.update(cx)
                twist.angular.z = float(np.clip(self.pid_angular.output, -1.0, 1.0))

            twist.linear.x = 0.22

            if cy > PICK_Y_THRESHOLD and abs(error_x) < 35:
                self._stop_body()
                self.state = 'PICKING'
                self.state_timer = now
                self._publish_state()
                self.get_logger().info('\033[1;35mPicking\033[0m')
            else:
                self.cmd_pub.publish(twist)

        elif self.state == 'PICKING':
            elapsed = now - self.state_timer
            if elapsed < 0.5:
                self.grip_pos = GRIP_CLOSE
            elif elapsed < 1.2:
                self.arm_pos = ARM_UP
            elif elapsed < 2.0:
                pass  # hold, let arm physically settle
            elif elapsed < 3.0:
                twist = Twist()
                twist.linear.x = -0.18
                self.cmd_pub.publish(twist)
            else:
                self.state = 'TRACKING'
                self.has_picked = True
                self.cmd_zero_count = 0
                if not self.no_lf:
                    self._lf_set_running(True)
                self._publish_state()
                self.get_logger().info('\033[1;32mPick done\033[0m')
            self._sync_arm_grip()

        elif self.state == 'PLACING':
            elapsed = now - self.state_timer
            if elapsed < 0.6:
                self.arm_pos = ARM_DOWN
            elif elapsed < 1.2:
                self.grip_pos = GRIP_OPEN
            elif elapsed < 2.2:
                twist = Twist()
                twist.linear.x = -0.18
                self.cmd_pub.publish(twist)
            else:
                self._stop_body()
                self.state = 'IDLE'
                self.has_picked = False
                self._lf_set_running(False)
                self._publish_state()
                self.get_logger().info('\033[1;32mPlace done\033[0m')
            if elapsed < 1.2:
                self._sync_arm_grip()

        elif self.state == 'HOLDING':
            self._sync_arm_grip()


def main():
    rclpy.init()
    node = ColorTrackPick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
