#!/usr/bin/env python3
"""Pick a configured color block, then place it down or near a detected person."""

import queue
import threading
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from interfaces.srv import SetString
from rclpy.node import Node
from ros_robot_controller_msgs.msg import BuzzerState, PWMServoState, SetPWMServoState
from sdk.pid import PID
import sdk.yaml_handle as yaml_handle
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


SERVO_PITCH = 1
SERVO_YAW = 2
SERVO_ARM = 3
SERVO_GRIPPER = 4

PITCH_COLOR = 1200
PITCH_HEAD = 1800
YAW_INIT = 1500
YAW_SCAN_START = 650
YAW_SCAN_END = 2250
ARM_DOWN = 1200
ARM_PICK_UP = 1700
GRIP_CLOSE = 1700
GRIP_OPEN = 2200
GRIP_EXIT = 1500
LCD_IMAGE_TOPIC = '/color_track_pick/image_result/compressed'
LCD_JPEG_QUALITY = 70

PROCESS_SIZE = (320, 120)
COLOR_CENTER_X = PROCESS_SIZE[0] // 2
# Pick at y=155 on the normal 640x480 camera image. Color detection runs on
# PROCESS_SIZE, so derive its matching internal coordinate from the ratio.
COLOR_PICK_Y_RATIO = 300.0 / 480.0
COLOR_PICK_Y = round(PROCESS_SIZE[1] * COLOR_PICK_Y_RATIO)
COLOR_MIN_Y = 70
COLOR_ALIGN_X_TOLERANCE = 28
COLOR_ROI_W = int(PROCESS_SIZE[0] * 0.9)
COLOR_ROI_H = int(PROCESS_SIZE[1] * 0.8)
COLOR_MIN_CONTOUR_AREA = 80  # Measured in the 320x240 processing image.

YAW_SCAN_STEP = 20
YAW_SCAN_PERIOD = 0.05
YAW_SCAN_START_DURATION = 1.0
BASE_ALIGN_ANGULAR_Z = 0.60
BASE_ALIGN_SECONDS_PER_PULSE = 0.0025
HEAD_SCAN_ANGULAR_Z = 0.45
COLOR_MAX_LINEAR_X = 0.18
HEAD_MAX_LINEAR_X = 0.08
HEAD_ALIGN_X_TOLERANCE = 10
HEAD_ALIGN_Y_TOLERANCE = 16
HEAD_TARGET_Y_RATIO = 0.45
FACE_DETECTION_WIDTH = 320
HEAD_CAMERA_RAISE_SECONDS = 0.45
PLACE_SPEED = 0.10
PLACE_DISTANCE_METERS = 0.05
PLACE_DRIVE_SECONDS = PLACE_DISTANCE_METERS / PLACE_SPEED
HEAD_START_DELAY_SECONDS = 1.0
HEAD_RELEASE_WAIT_SECONDS = 1.0
COMMAND_PUBLISH_PERIOD = 0.05  # 20 Hz keeps the chassis controller watchdog fed.
COLOR_FOUND_STABLE_FRAMES = 3
COLOR_LOST_STABLE_FRAMES = 3
COLOR_REACQUIRE_WAIT_SECONDS = 2.0
COLOR_INITIAL_CHECK_SECONDS = 0.5
COLOR_MAX_APPROACH_SECONDS = 5.0


class ColorTrackPick(Node):
    """A service-driven color pick and face-guided placement state machine."""

    def __init__(self):
        super().__init__('color_track_pick')
        raw_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)
        self.lab_data = raw_data.get('lab', {}).get('Mono', {})
        self.target_color = None
        self.target_color_name = ''

        self.bridge = CvBridge()
        self.state_lock = threading.RLock()
        self.running = False
        self.state = 'IDLE'
        self.state_started_at = time.monotonic()
        self.has_picked = False
        self.command_linear_x = 0.0
        self.command_angular_z = 0.0
        self.motion_control_enabled = False
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.color_approach_started_at = None
        self.pan_yaw = YAW_INIT
        self.base_align_duration = 0.0

        self.pwm_pub = self.create_publisher(
            SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)
        self.buzzer_pub = self.create_publisher(
            BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.cmd_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.img_pub = self.create_publisher(Image, '~/image_result', 1)
        self.lcd_pub = self.create_publisher(CompressedImage, LCD_IMAGE_TOPIC, 1)
        self.picked_pub = self.create_publisher(Bool, '~/picked', 1)
        self.state_pub = self.create_publisher(String, '~/state_topic', 1)

        self.image_sub = self.create_subscription(
            Image, '/image_raw', self.image_callback, 1)

        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)
        self.create_service(Trigger, '~/enter', self.enter_callback)
        self.create_service(Trigger, '~/exit', self.exit_callback)
        self.create_service(SetBool, '~/set_running', self.set_running_callback)
        # Existing interfaces retained for the transport examples.
        self.create_service(SetBool, '~/place', self.place_callback)
        self.create_service(SetString, '~/set_target_color', self.set_target_color_callback)
        self.create_service(Trigger, '~/start_track', self.start_track_callback)
        # Explicit, independent pick and placement interfaces.
        self.create_service(SetString, '~/start_pick', self.start_pick_callback)
        self.create_service(Trigger, '~/place_down', self.place_down_callback)
        self.create_service(Trigger, '~/place_on_hand', self.place_on_hand_callback)
        self.create_service(Trigger, '~/stop', self.stop_callback)

        self.pid_color_angular = PID(P=0.012, I=0.0, D=0.0)
        self.pid_color_angular.SetPoint = COLOR_CENTER_X
        self.pid_color_forward = PID(P=0.003, I=0.0001, D=0.0)
        self.pid_color_forward.SetPoint = COLOR_PICK_Y
        self.pid_head_angular = PID(P=0.010, I=0.0, D=0.0)
        self.pid_head_forward = PID(P=0.0025, I=0.0, D=0.0)
        self.face_detection = mp.solutions.face_detection.FaceDetection(
            model_selection=0, min_detection_confidence=0.5)

        self.declare_parameter('display', False)
        self.declare_parameter('debug', False)
        self.declare_parameter('display_fps', 30.0)
        self.declare_parameter('result_fps', 30.0)
        self.display = bool(self.get_parameter('display').value)
        self.debug = bool(self.get_parameter('debug').value)
        display_fps = max(1.0, float(self.get_parameter('display_fps').value))
        result_fps = max(1.0, float(self.get_parameter('result_fps').value))
        self.display_period = 1.0 / display_fps
        self.result_period = 1.0 / result_fps
        self.next_display_at = 0.0
        self.next_result_at = 0.0
        self.image_queue = queue.Queue(maxsize=1)
        self.command_timer = self.create_timer(
            COMMAND_PUBLISH_PERIOD, self.command_timer_callback)
        self.pan_scan_timer = self.create_timer(
            YAW_SCAN_PERIOD, self.pan_scan_timer_callback)
        threading.Thread(target=self.main_loop, daemon=True).start()

        if self.debug:
            self._set_initial_pose()
        self.get_logger().info('Color track pick with face-guided placement ready')

    # Service callbacks -------------------------------------------------
    def init_finish_callback(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    def enter_callback(self, request, response):
        with self.state_lock:
            self.motion_control_enabled = True
            self.running = False
            self.has_picked = False
            self._stop_body()
            self._set_initial_pose()
            self._enter_state_locked('IDLE')
        response.success = True
        response.message = 'enter'
        return response

    def exit_callback(self, request, response):
        with self.state_lock:
            self.running = False
            self.has_picked = False
            self._stop_body()
            self.set_exit_pose()
            self._enter_state_locked('IDLE')
            self.motion_control_enabled = False
        response.success = True
        response.message = 'exit'
        return response

    def set_running_callback(self, request, response):
        if request.data:
            with self.state_lock:
                if self.target_color is None:
                    response.success = False
                    response.message = 'set_target_color or start_pick before starting'
                    return response
                self._start_color_scan_locked()
            response.message = 'color scanning'
        else:
            self._stop_and_reset('set_running false')
            response.message = 'stopped'
        response.success = True
        return response

    def set_target_color_callback(self, request, response):
        color_name = request.data.strip().lower()
        color = self.lab_data.get(color_name)
        if color is None:
            response.success = False
            response.message = f'unknown color: {color_name}'
            return response
        with self.state_lock:
            self.target_color = color
            self.target_color_name = color_name
        response.success = True
        response.message = f'target color set to {color_name}'
        return response

    def start_pick_callback(self, request, response):
        response = self.set_target_color_callback(request, response)
        if not response.success or not self.debug:
            return response
        # Debug launch owns the camera/controller, so a terminal service call
        # can run the complete pick flow without a separate enter/set_running.
        with self.state_lock:
            self._set_initial_pose()
            self._start_color_scan_locked()
        response.message = f'debug pick started for {self.target_color_name}'
        return response

    def start_track_callback(self, request, response):
        with self.state_lock:
            if self.target_color is None:
                response.success = False
                response.message = 'target color is not set'
                return response
            self._start_color_scan_locked()
        response.success = True
        response.message = f'scanning counterclockwise for {self.target_color_name}'
        return response

    def place_callback(self, request, response):
        if not request.data:
            self._stop_and_reset('place false')
            response.success = True
            response.message = 'stopped'
            return response
        return self.place_down_callback(Trigger.Request(), response)

    def place_down_callback(self, request, response):
        with self.state_lock:
            if not self.has_picked or self.state != 'HOLDING':
                response.success = False
                response.message = 'no color block is being held'
                return response
            self._enter_state_locked('DROP_DOWN')
        response.success = True
        response.message = 'placing down'
        return response

    def place_on_hand_callback(self, request, response):
        with self.state_lock:
            if not self.has_picked or self.state != 'HOLDING':
                response.success = False
                response.message = 'no color block is being held'
                return response
            # Raise the camera for face detection; the chassis owns scan/alignment.
            self._stop_body()
            self._set_servos([SERVO_PITCH, PITCH_HEAD], duration=0.4)
            self._enter_state_locked('HEAD_CAMERA_RAISE')
        response.success = True
        response.message = 'scanning counterclockwise for a centered face'
        return response

    def stop_callback(self, request, response):
        self._stop_and_reset('stop service')
        response.success = True
        response.message = 'stopped and reset'
        return response

    # ROS input/output helpers -----------------------------------------
    def image_callback(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        except Exception as exc:
            self.get_logger().warn(f'Cannot convert camera image: {exc}')
            return
        if self.image_queue.full():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self.image_queue.put_nowait(image)
        except queue.Full:
            pass

    def main_loop(self):
        while rclpy.ok():
            try:
                image = self.image_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            result = self.process(image)
            now = time.monotonic()
            # Encoding/copying a raw ROS image and imshow can stall on an
            # embedded CPU. Limit both independently from vision/control.
            if (now >= self.next_result_at and
                    self.img_pub.get_subscription_count() > 0):
                self.img_pub.publish(self.bridge.cv2_to_imgmsg(result, 'bgr8'))
                self.next_result_at = now + self.result_period
            with self.state_lock:
                lcd_active = self.motion_control_enabled
            if lcd_active and self.lcd_pub.get_subscription_count() > 0:
                self.publish_lcd_image(result)
            if self.display and now >= self.next_display_at:
                cv2.imshow('Color Track Pick', result)
                cv2.waitKey(1)
                self.next_display_at = now + self.display_period

    def _set_servos(self, *servos, duration=0.1):
        message = SetPWMServoState()
        message.duration = float(duration)
        for servo_id, position in servos:
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            state.offset = [0]
            message.state.append(state)
        self.pwm_pub.publish(message)

    def _buzzer_warn(self):
        message = BuzzerState()
        message.freq = 1900
        message.on_time = 0.2
        message.off_time = 0.01
        message.repeat = 1
        self.buzzer_pub.publish(message)

    def _publish_velocity(self, linear_x=0.0, angular_z=0.0):
        """Store the requested motion; a fixed-rate timer publishes it."""
        with self.state_lock:
            self.command_linear_x = float(linear_x)
            self.command_angular_z = float(angular_z)

    def command_timer_callback(self):
        """Keep scan and PID commands continuous even when camera frames are late."""
        message = Twist()
        with self.state_lock:
            if not self.motion_control_enabled:
                return
            message.linear.x = self.command_linear_x
            message.angular.z = self.command_angular_z
        self.cmd_pub.publish(message)

    def pan_scan_timer_callback(self):
        """Sweep the camera pan servo while the chassis remains stationary."""
        with self.state_lock:
            if self.state == 'COLOR_SCAN_TO_START':
                if time.monotonic() - self.state_started_at >= YAW_SCAN_START_DURATION:
                    self._enter_state_locked('COLOR_SCANNING')
                return
            if self.state == 'COLOR_BASE_ALIGN':
                if time.monotonic() - self.state_started_at >= self.base_align_duration:
                    self._stop_body()
                    self._prepare_color_align_locked()
                return
            if self.state != 'COLOR_SCANNING':
                return
            if self.pan_yaw >= YAW_SCAN_END:
                self._set_servos([SERVO_YAW, YAW_INIT], duration=0.4)
                self.pan_yaw = YAW_INIT
                self.running = False
                self._stop_body()
                self._enter_state_locked('IDLE')
                self.motion_control_enabled = False
                self.get_logger().info('Color scan completed without a target')
                return
            self.pan_yaw = min(YAW_SCAN_END, self.pan_yaw + YAW_SCAN_STEP)
            self._set_servos([SERVO_YAW, self.pan_yaw], duration=YAW_SCAN_PERIOD)

    def _stop_body(self):
        self._publish_velocity()
        self.command_timer_callback()

    def _set_initial_pose(self):
        self.pan_yaw = YAW_INIT
        self._set_servos(
            [SERVO_PITCH, PITCH_COLOR], [SERVO_YAW, YAW_INIT],
            [SERVO_ARM, ARM_DOWN], [SERVO_GRIPPER, GRIP_OPEN], duration=0.5)

    def set_exit_pose(self):
        self.pan_yaw = YAW_INIT
        self._set_servos(
            [SERVO_PITCH, YAW_INIT], [SERVO_YAW, YAW_INIT],
            [SERVO_ARM, ARM_DOWN], [SERVO_GRIPPER, GRIP_EXIT], duration=0.3)

    def publish_lcd_image(self, image):
        params = [int(cv2.IMWRITE_JPEG_QUALITY), LCD_JPEG_QUALITY]
        ok, jpeg = cv2.imencode('.jpg', image, params)
        if not ok:
            return
        message = CompressedImage()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'color_track_pick'
        message.format = 'jpeg'
        message.data = jpeg.tobytes()
        self.lcd_pub.publish(message)

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.picked_pub.publish(Bool(data=self.has_picked))

    def _enter_state_locked(self, state):
        self.state = state
        self.state_started_at = time.monotonic()
        self._publish_state()
        self.get_logger().info(f'color_track_pick state: {state}')

    def _start_color_scan_locked(self):
        self.motion_control_enabled = True
        self.running = True
        self.has_picked = False
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.color_approach_started_at = None
        self._set_servos([SERVO_PITCH, PITCH_COLOR], [SERVO_ARM, ARM_DOWN],
                         [SERVO_GRIPPER, GRIP_OPEN], duration=0.4)
        self._stop_body()
        self._enter_state_locked('COLOR_INITIAL_CHECK')

    def _begin_pan_scan_locked(self):
        """Start one camera-only sweep from the left scan limit."""
        self._stop_body()
        self.color_found_frames = 0
        self.color_lost_frames = 0
        self.pan_yaw = YAW_SCAN_START
        self._set_servos([SERVO_YAW, YAW_SCAN_START],
                         duration=YAW_SCAN_START_DURATION)
        self._enter_state_locked('COLOR_SCAN_TO_START')

    def _stop_and_reset(self, reason):
        with self.state_lock:
            self.running = False
            self.has_picked = False
            self._stop_body()
            self._set_initial_pose()
            self._enter_state_locked('IDLE')
            self.motion_control_enabled = False
        self.get_logger().info(f'color_track_pick reset: {reason}')

    # Vision ------------------------------------------------------------
    def process(self, image):
        with self.state_lock:
            state = self.state
            target_color = self.target_color
        color = self._detect_color(image, target_color) if state in (
            'COLOR_INITIAL_CHECK', 'COLOR_SCANNING', 'COLOR_ALIGN',
            'COLOR_WAIT_REACQUIRE') else None
        head = self._detect_head(image) if state in (
            'HEAD_SCANNING', 'HEAD_ALIGN') else None
        self._advance_state(color, head, image.shape[1], image.shape[0])
        return self._draw_overlay(image, color, head)

    def _detect_color(self, image, target_color):
        if target_color is None:
            return None
        resized = cv2.resize(image, PROCESS_SIZE, interpolation=cv2.INTER_NEAREST)
        lab = cv2.cvtColor(cv2.GaussianBlur(resized, (3, 3), 3), cv2.COLOR_BGR2LAB)
        lower = tuple(target_color['min'])
        upper = tuple(target_color['max'])
        mask = cv2.inRange(lab, lower, upper)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.dilate(cv2.erode(mask, kernel), kernel)
        roi = np.zeros(PROCESS_SIZE[::-1], dtype=np.uint8)
        left = (PROCESS_SIZE[0] - COLOR_ROI_W) // 2
        top = (PROCESS_SIZE[1] - COLOR_ROI_H) // 2
        cv2.rectangle(roi, (left, top), (left + COLOR_ROI_W, top + COLOR_ROI_H), 255, -1)
        contours = cv2.findContours(
            cv2.bitwise_and(mask, roi), cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)[-2]
        valid = [
            contour for contour in contours
            if cv2.contourArea(contour) >= COLOR_MIN_CONTOUR_AREA
        ]
        if not valid:
            return None
        contour = min(
            valid,
            key=lambda item: abs(COLOR_CENTER_X - cv2.minEnclosingCircle(item)[0][0]))
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        return int(cx), int(cy), int(radius)

    def _detect_head(self, image):
        """Return the largest detected face as center x/y and its bounding box."""
        height, width = image.shape[:2]
        scale = min(1.0, FACE_DETECTION_WIDTH / float(width))
        detect_image = image if scale == 1.0 else cv2.resize(
            image, (FACE_DETECTION_WIDTH, max(1, int(height * scale))))
        detect_height, detect_width = detect_image.shape[:2]
        rgb = cv2.cvtColor(detect_image, cv2.COLOR_BGR2RGB)
        result = self.face_detection.process(rgb)
        if not result.detections:
            return None
        faces = []
        for detection in result.detections:
            box = detection.location_data.relative_bounding_box
            x = int(max(0.0, box.xmin) * detect_width)
            y = int(max(0.0, box.ymin) * detect_height)
            right = int(min(1.0, box.xmin + box.width) * detect_width)
            bottom = int(min(1.0, box.ymin + box.height) * detect_height)
            box_width, box_height = right - x, bottom - y
            if box_width > 0 and box_height > 0:
                inv_scale = 1.0 / scale
                faces.append((int((x + box_width // 2) * inv_scale),
                              int((y + box_height // 2) * inv_scale),
                              int(x * inv_scale), int(y * inv_scale),
                              int(box_width * inv_scale), int(box_height * inv_scale)))
        return max(faces, key=lambda face: face[4] * face[5], default=None)

    # State machine -----------------------------------------------------
    def _advance_state(self, color, head, width, height):
        with self.state_lock:
            now = time.monotonic()
            elapsed = now - self.state_started_at

            if self.state == 'HEAD_CAMERA_RAISE':
                self._stop_body()
                if elapsed >= HEAD_CAMERA_RAISE_SECONDS:
                    self._enter_state_locked('HEAD_SCANNING')
                return

            if self.state == 'COLOR_INITIAL_CHECK':
                if color is None:
                    self.color_found_frames = 0
                else:
                    self.color_found_frames += 1
                    if self.color_found_frames >= COLOR_FOUND_STABLE_FRAMES:
                        self._start_base_align_locked()
                        return
                if elapsed >= COLOR_INITIAL_CHECK_SECONDS:
                    self._begin_pan_scan_locked()
                else:
                    self._stop_body()
                return

            if self.state == 'COLOR_SCANNING':
                if color is None:
                    self.color_found_frames = 0
                else:
                    self.color_found_frames += 1
                    if self.color_found_frames >= COLOR_FOUND_STABLE_FRAMES:
                        self._start_base_align_locked()
                    else:
                        self._stop_body()
                return

            if self.state == 'COLOR_BASE_ALIGN':
                if elapsed >= self.base_align_duration:
                    self._stop_body()
                    self._prepare_color_align_locked()
                return

            if self.state == 'COLOR_ALIGN':
                if color is None:
                    self.color_lost_frames += 1
                    if self.color_lost_frames >= COLOR_LOST_STABLE_FRAMES:
                        self._stop_body()
                        self._enter_state_locked('COLOR_WAIT_REACQUIRE')
                    return
                self.color_lost_frames = 0
                if (self.color_approach_started_at is not None and
                        now - self.color_approach_started_at >= COLOR_MAX_APPROACH_SECONDS):
                    self._stop_body()
                    self.running = False
                    self.motion_control_enabled = False
                    self._enter_state_locked('COLOR_APPROACH_TIMEOUT')
                    self.get_logger().warn(
                        'Color approach timed out before reaching the pick line')
                    return
                cx, cy, _ = color
                error_x = COLOR_CENTER_X - cx
                self.pid_color_angular.update(cx)
                self.pid_color_forward.update(cy)
                angular_z = float(np.clip(self.pid_color_angular.output, -0.55, 0.55))
                linear_x = float(np.clip(self.pid_color_forward.output, 0.04, COLOR_MAX_LINEAR_X))
                # Align horizontally first. Driving forward while rotating makes
                # the color block leave the camera view on a short wheelbase.
                if abs(error_x) > COLOR_ALIGN_X_TOLERANCE:
                    self._publish_velocity(angular_z=angular_z)
                elif cy >= COLOR_PICK_Y:
                    self._stop_body()
                    self._set_servos([SERVO_GRIPPER, GRIP_CLOSE], duration=0.35)
                    self._enter_state_locked('PICKING_CLOSE')
                else:
                    self._publish_velocity(linear_x=linear_x)
                return

            if self.state == 'COLOR_WAIT_REACQUIRE':
                # The target briefly disappearing is normal during approach.
                # Hold position for two seconds before resuming the scan.
                if color is not None:
                    self.color_lost_frames = 0
                    self.pid_color_angular.clear()
                    self.pid_color_forward.clear()
                    self.pid_color_angular.SetPoint = COLOR_CENTER_X
                    self.pid_color_forward.SetPoint = COLOR_PICK_Y
                    self._enter_state_locked('COLOR_ALIGN')
                elif elapsed >= COLOR_REACQUIRE_WAIT_SECONDS:
                    self._begin_pan_scan_locked()
                else:
                    self._stop_body()
                return

            if self.state == 'PICKING_CLOSE':
                if elapsed >= 0.45:
                    self._set_servos([SERVO_ARM, ARM_PICK_UP], duration=0.5)
                    self._enter_state_locked('PICKING_RAISE')
                return

            if self.state == 'PICKING_RAISE' and elapsed >= 0.65:
                self.has_picked = True
                self._enter_state_locked('HOLDING')
                return

            if self.state == 'DROP_DOWN':
                if elapsed < 0.1:
                    self._set_servos([SERVO_ARM, ARM_DOWN], duration=0.5)
                elif elapsed < 0.8:
                    pass
                elif elapsed < 0.9:
                    self._set_servos([SERVO_GRIPPER, GRIP_OPEN], duration=0.25)
                elif elapsed >= 1.3:
                    self._finish_placement_locked()
                return

            if self.state == 'HEAD_SCANNING':
                if head is None:
                    self._publish_velocity(angular_z=HEAD_SCAN_ANGULAR_Z)
                else:
                    self._stop_body()
                    self.pid_head_angular.clear()
                    self.pid_head_forward.clear()
                    self._enter_state_locked('HEAD_ALIGN')
                return

            if self.state == 'HEAD_ALIGN':
                if head is None:
                    self._stop_body()
                    self._enter_state_locked('HEAD_SCANNING')
                    return
                head_x, head_y, _, _, _, _ = head
                target_x = width // 2
                target_y = int(height * HEAD_TARGET_Y_RATIO)
                error_x = target_x - head_x
                error_y = target_y - head_y
                self.pid_head_angular.SetPoint = target_x
                self.pid_head_forward.SetPoint = target_y
                self.pid_head_angular.update(head_x)
                self.pid_head_forward.update(head_y)
                angular_z = float(np.clip(self.pid_head_angular.output, -0.50, 0.50))
                # With the camera raised, image Y motion is opposite to the
                # required chassis approach direction.
                linear_x = float(np.clip(-self.pid_head_forward.output,
                                         -HEAD_MAX_LINEAR_X, HEAD_MAX_LINEAR_X))
                if (abs(error_x) <= HEAD_ALIGN_X_TOLERANCE and
                        abs(error_y) <= HEAD_ALIGN_Y_TOLERANCE):
                    self._stop_body()
                    self._buzzer_warn()
                    self._enter_state_locked('HEAD_PLACING_START_DELAY')
                else:
                    self._publish_velocity(linear_x, angular_z)
                return

            if (self.state == 'HEAD_PLACING_START_DELAY' and
                    elapsed >= HEAD_START_DELAY_SECONDS):
                self._publish_velocity(PLACE_SPEED)
                self._enter_state_locked('HEAD_PLACING_FORWARD')
                return

            if self.state == 'HEAD_PLACING_FORWARD' and elapsed >= PLACE_DRIVE_SECONDS:
                self._stop_body()
                self._enter_state_locked('HEAD_PLACING_WAIT_RELEASE')
                return

            if (self.state == 'HEAD_PLACING_WAIT_RELEASE' and
                    elapsed >= HEAD_RELEASE_WAIT_SECONDS):
                self._set_servos([SERVO_GRIPPER, GRIP_OPEN], duration=0.25)
                self._enter_state_locked('HEAD_PLACING_RELEASE')
                return

            if self.state == 'HEAD_PLACING_RELEASE' and elapsed >= 0.35:
                self._publish_velocity(-PLACE_SPEED)
                self._enter_state_locked('HEAD_PLACING_BACKWARD')
                return

            if self.state == 'HEAD_PLACING_BACKWARD' and elapsed >= PLACE_DRIVE_SECONDS:
                self._stop_body()
                self._finish_placement_locked()

    def _finish_placement_locked(self):
        self._stop_body()
        self.has_picked = False
        self.running = False
        self._set_initial_pose()
        self._enter_state_locked('IDLE')
        self.motion_control_enabled = False

    def _prepare_color_align_locked(self):
        self.pid_color_angular.clear()
        self.pid_color_forward.clear()
        self.color_approach_started_at = time.monotonic()
        # sdk.PID.clear() resets SetPoint to zero.
        self.pid_color_angular.SetPoint = COLOR_CENTER_X
        self.pid_color_forward.SetPoint = COLOR_PICK_Y
        self._enter_state_locked('COLOR_ALIGN')

    def _start_base_align_locked(self):
        """Let the chassis catch up with the current pan direction."""
        self._stop_body()
        self.color_lost_frames = 0
        pan_offset = self.pan_yaw - YAW_INIT
        self.base_align_duration = max(
            0.0, abs(pan_offset) * BASE_ALIGN_SECONDS_PER_PULSE)
        if self.base_align_duration <= 0.05:
            self._prepare_color_align_locked()
            return
        base_direction = 1.0 if pan_offset > 0 else -1.0
        self._set_servos([SERVO_YAW, YAW_INIT], duration=self.base_align_duration)
        self.pan_yaw = YAW_INIT
        self._publish_velocity(angular_z=base_direction * BASE_ALIGN_ANGULAR_Z)
        self._enter_state_locked('COLOR_BASE_ALIGN')

    def _draw_overlay(self, image, color, head):
        with self.state_lock:
            state = self.state
        height, width = image.shape[:2]
        if state in ('COLOR_INITIAL_CHECK', 'COLOR_SCAN_TO_START', 'COLOR_SCANNING',
                     'COLOR_BASE_ALIGN', 'COLOR_ALIGN',
                     'COLOR_WAIT_REACQUIRE'):
            pick_x = int(COLOR_CENTER_X * width / PROCESS_SIZE[0])
            pick_y = int(height * COLOR_PICK_Y_RATIO)
            cv2.drawMarker(image, (pick_x, pick_y), (0, 255, 255),
                           markerType=cv2.MARKER_CROSS, markerSize=24,
                           thickness=2)
            cv2.circle(image, (pick_x, pick_y), 14, (0, 255, 255), 1)
            cv2.putText(image, 'PICK', (pick_x + 18, pick_y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        if color is not None:
            cx, cy, radius = color
            x = int(cx * width / PROCESS_SIZE[0])
            y = int(cy * height / PROCESS_SIZE[1])
            r = int(radius * width / PROCESS_SIZE[0])
            cv2.circle(image, (x, y), r, (0, 255, 0), 2)
            cv2.circle(image, (x, y), 3, (0, 0, 255), -1)
        if head is not None:
            x, y, box_x, box_y, box_width, box_height = head
            cv2.rectangle(image, (box_x, box_y),
                          (box_x + box_width, box_y + box_height), (255, 0, 255), 2)
            cv2.circle(image, (x, y), 8, (255, 0, 255), -1)
            cv2.circle(image, (width // 2, int(height * HEAD_TARGET_Y_RATIO)),
                       8, (0, 255, 255), 2)
        return image


def main():
    rclpy.init()
    node = ColorTrackPick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.face_detection.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
