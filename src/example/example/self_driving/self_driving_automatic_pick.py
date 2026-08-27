#!/usr/bin/env python3
# encoding: utf-8
# @data:2022/11/18
# @author:aiden
# Tracking and picking(追踪拾取)
import os
import ast
import cv2
import time
import math
import queue
import rclpy
import threading
import numpy as np
from sdk import common
from sdk.pid import PID
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from interfaces.msg import Pose2D
from geometry_msgs.msg import Twist
from interfaces.srv import SetPose2D, SetString
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParametersAtomically
from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState

class AutomaticPickNode(Node):
    config_path = '/home/ubuntu/ros2_ws/src/example/config/self_driving_automatic_pick_roi.yaml'

    lab_data = common.get_yaml_data("/home/ubuntu/software/lab_tool/lab_config.yaml")
    
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
        self.name = name
        # Color recognition(颜色识别)
        self.image_proc_size = (320, 240)

        self.running = True
        self.detect_count = 0
        self.start_pick = False
        self.start_place = False
        self.target_color = ""
        self.linear_base_speed = 0.007
        self.angular_base_speed = 0.03

        self.yaw_pid = PID(P=0.012, I=0, D=0.000)  #0.012
        # self.linear_pid = PID(P=0, I=0, D=0)
        self.linear_pid = PID(P=0.002, I=0, D=0)
        # self.angular_pid = PID(P=0, I=0, D=0)
        self.angular_pid = PID(P=0.006, I=0, D=0)

        self.linear_speed = 0
        self.angular_speed = 0
        self.yaw_angle = 90

        self.pick_stop_x = 320
        self.pick_stop_y = 388
        self.place_stop_x = 320
        self.place_stop_y = 388
        self.stop = True

        self.d_y = 10
        self.d_x = 10

        self.pick = False
        self.place = False

        self.broadcast_status = ''
        self.status = "approach"
        self.count_stop = 0
        self.count_turn = 0

        self.declare_parameter('status', 'start')
        if not self.has_parameter('image_topic'):
            self.declare_parameter('image_topic', '/image_raw')
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)
        
        self.start = self.get_parameter('start').value
        self.broadcast = self.get_parameter('broadcast').value
        self.enable_display = self.get_parameter('enable_display').value
        self.place_position = self.get_parameter('place_position').value
        self.place_without_color = self.get_parameter('place_without_color').value
        self.debug = self.get_parameter('debug').value

        self.machine_type = os.environ.get('MACHINE_TYPE', 'Mecanum')
        

        self.servo_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.mecanum_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.image_pub = self.create_publisher(Image, '~/image_result', 1)
        
        image_topic = self.get_parameter('image_topic').value
        self.create_subscription(Image, image_topic, self.image_callback, 1)
        
        self.add_on_set_parameters_callback(self.parameter_callback)
        self.parameter_client = self.create_client(SetParametersAtomically, name + '/set_parameters_atomically')

        self.create_service(Trigger, '~/pick', self.start_pick_callback)
        self.create_service(Trigger, '~/place', self.start_place_callback)
        self.create_service(Trigger, '~/debug_pick', self.start_debug_pick_callback)
        self.create_service(SetString, '~/set_color', self.set_color_callback)

        self.transport_client = self.create_client(SetPose2D, '/navigation_transport/place')

        self.mecanum_pub.publish(Twist())

        time.sleep(2)
        self.action_init()

        if self.debug:
            time.sleep(2)
            self.action_debug()
            time.sleep(5)

            self.action_init()
            time.sleep(2)
            msg = Trigger.Request()
            self.start_pick_callback(msg, Trigger.Response())

        threading.Thread(target=self.action_thread, daemon=True).start()
        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'status' and param.type_ == Parameter.Type.STRING:
                self.get_logger().info('status parameter change to %s' % param.value)
        return SetParametersResult(successful=True)

    def set_parameter(self, client, name, value):
        # Parameter.Type.INTEGER、Parameter.Type.DOUBLE、Parameter.Type.STRING、Parameter.Type.BOOLEAN、Parameter.Type.BYTE_ARRA
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(name, Parameter.Type.STRING, value).to_parameter_msg()]
        client.call_async(req)

    def set_integer_array_parameter(self, name, value):
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(name, Parameter.Type.INTEGER_ARRAY, value).to_parameter_msg()]
        self.parameter_client.call_async(req)

    def publish_pwm_servo(self, positions, duration=0.5):
        """发布 PWM 舵机指令。positions: dict {id: position}"""
        msg = SetPWMServoState()
        for servo_id, position in positions.items():
            state = PWMServoState()
            state.id = [int(servo_id)]
            state.position = [int(position)]
            state.offset = [0]
            msg.state.append(state)
        msg.duration = duration
        self.servo_pub.publish(msg)

    def action_init(self):
        """初始位置"""
        self.publish_pwm_servo({1: 1685, 2: 1500, 5: 2280, 6: 1185})  #6 800. 1 1788. 6: 1100  5: 2500

    def action_debug(self):
        """调试位置"""
        self.publish_pwm_servo({5: 1730, 6: 1185})

    def action_pick(self):
        """抓取动作：夹紧 → 抬起"""
        self.publish_pwm_servo({5: 1660, 6: 1185})
        time.sleep(0.5)
        self.publish_pwm_servo({5: 1660, 6: 1950})
        time.sleep(0.5)

    def action_place(self):
        """放置动作：降低 → 松开 """
        self.publish_pwm_servo({5: 1660, 6: 1185})
        time.sleep(1.0)
        self.publish_pwm_servo({5: 2500, 6: 1185})
        time.sleep(0.5)
        # self.publish_pwm_servo({5: 2500, 6: 2020}) #抬起
        # time.sleep(0.5)



    def start_pick_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start pick")
        self.set_parameter(self.parameter_client, 'status', 'start_pick')
        
        self.linear_speed = 0
        self.angular_speed = 0
        self.yaw_angle = 90

        param = self.get_parameter('pick_stop_pixel_coordinate').value
        self.get_logger().info('\033[1;32mget pick stop pixel coordinate: %s\033[0m' % str(param))
        self.pick_stop_x = param[0]
        self.pick_stop_y = param[1]
        self.stop = True

        self.d_y = 10
        self.d_x = 10

        self.pick = False
        self.place = False

        self.status = "approach"
        if not self.target_color:
            self.target_color = 'red'
        self.broadcast_status = 'find_target'
        self.count_stop = 0
        self.count_turn = 0

        self.linear_pid.clear()
        self.angular_pid.clear()
        self.start_pick = True

        response.success = True
        response.message = "start_pick"
        return response 


    def start_debug_pick_callback(self, request, response):
        """调试校准服务：校准完成后继续执行pick"""
        self.get_logger().info('\033[1;32m%s\033[0m' % "start debug_pick")

        self.mecanum_pub.publish(Twist())
        self.start_pick = False
        self.start_place = False

        self.action_debug()
        time.sleep(2)

        self.debug = True
        self.detect_count = 0
        if not self.target_color:
            self.target_color = 'red'
        self.start_pick = True

        response.success = True
        response.message = "debug_pick started"
        return response

    def set_color_callback(self, request, response):
        color = request.data.strip().lower()
        if color in self.lab_data:
            self.target_color = color
            self.get_logger().info('\033[1;32mset target color: %s\033[0m' % self.target_color)
            response.success = True
            response.message = "target color set to %s" % self.target_color
        else:
            valid_colors = ', '.join(self.lab_data.keys())
            self.get_logger().warn('invalid color: %s, valid: %s' % (request.data, valid_colors))
            response.success = False
            response.message = "invalid color, available: %s" % valid_colors
        return response

    def start_place_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start place")
        self.set_parameter(self.parameter_client, 'status', 'start_place')

        self.linear_speed = 0
        self.angular_speed = 0
        self.d_y = 30
        self.d_x = 30
        
        param = self.get_parameter('place_stop_pixel_coordinate').value
        self.get_logger().info('\033[1;32mget place stop pixel coordinate: %s\033[0m' % str(param))
        self.place_stop_x = param[0]
        self.place_stop_y = param[1]
        self.stop = True
        self.pick = False
        self.place = False
        self.target_color = 'blue'
        self.broadcast_status = 'mission_completed'

        self.linear_pid.clear()
        self.angular_pid.clear()
        self.start_place = True

        response.success = True
        response.message = "start_place"
        return response 

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()


    def color_detect(self, img):
        img_h, img_w = img.shape[:2]
        frame_resize = cv2.resize(img, self.image_proc_size, interpolation=cv2.INTER_NEAREST)
        frame_gb = cv2.GaussianBlur(frame_resize, (3, 3), 3)
        frame_lab = cv2.cvtColor(frame_gb, cv2.COLOR_BGR2LAB)  # Convert image to LAB space(将图像转换到LAB空间)
        # self.get_logger().info(str(self.lab_data[self.target_color]['min']))
        # self.get_logger().info(str(self.lab_data[self.target_color]['max']))
        frame_mask = cv2.inRange(frame_lab, tuple(self.lab_data[self.target_color]['min']),
                                 tuple(self.lab_data[self.target_color]['max']))  # Perform bitwise operation on the original image and the mask(对原图像和掩模进行位运算)

        eroded = cv2.erode(frame_mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))  # Erode(腐蚀)
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))  # Dilate(膨胀)

        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]  # Find contours(找出轮廓)
        # cv2.imshow('image', dilated)
        center_x, center_y, angle = -1, -1, -1
        if len(contours) != 0:
            areaMaxContour, area_max = common.get_area_max_contour(contours, 10)  # Find the largest contour(找出最大轮廓)
            if areaMaxContour is not None:
                #print(111111111111, area_max)
                if 10 < area_max:  # The maximum area has been found(有找到最大面积)
                    rect = cv2.minAreaRect(areaMaxContour)  # The minimum bounding rectangle(最小外接矩形)
                    angle = rect[2]
                    box = np.intp(cv2.boxPoints(rect))  # The four corner points of the minimum bounding rectangle(最小外接矩形的四个顶点)
                    for j in range(4):
                        box[j, 0] = int(common.val_map(box[j, 0], 0, self.image_proc_size[0], 0, img_w))
                        box[j, 1] = int(common.val_map(box[j, 1], 0, self.image_proc_size[1], 0, img_h))

                    cv2.drawContours(img, [box], -1, (0, 255, 255), 2)  # Draw the rectangle composed of the four points(画出四个点组成的矩形)
                    # Obtain the diagonal points of the rectangle(获取矩形的对角点)
                    ptime_start_x, ptime_start_y = box[0, 0], box[0, 1]
                    pt3_x, pt3_y = box[2, 0], box[2, 1]
                    radius = abs(ptime_start_x - pt3_x)
                    center_x, center_y = int((ptime_start_x + pt3_x) / 2), int((ptime_start_y + pt3_y) / 2)  # Center point(中心点)
                    cv2.circle(img, (center_x, center_y), 5, (0, 255, 255), -1)  # Draw the center point(画出中心点)

        return center_x, center_y, angle


    def action_thread(self):
        while True:
            if self.pick:
                self.start_pick = False
                self.mecanum_pub.publish(Twist())

                self.action_pick()

                if self.broadcast and self.broadcast_status == 'crawl_succeeded':
                    self.broadcast_status = 'mission_completed'

                self.pick = False
                self.set_parameter(self.parameter_client, 'status', 'pick_finish')
                self.get_logger().info('pick finish')
                if self.broadcast:
                    self.transport_client.wait_for_service()
                    pose = SetPose2D.Request()
                    pose.data.x = self.place_position[0]
                    pose.data.y = self.place_position[1]
                    pose.data.roll = self.place_position[2]
                    pose.data.pitch = self.place_position[3]
                    pose.data.yaw = self.place_position[4]
                    res = self.send_request(self.transport_client, pose) 
                    if res.success:
                        self.get_logger().info('set place position success')
                    else:
                        self.get_logger().info('set place position failed')
            elif self.place:
                self.start_place = False
                self.mecanum_pub.publish(Twist())
                time.sleep(1)

                self.action_place()

                self.set_parameter(self.parameter_client, 'status', 'place_finish')
                self.get_logger().info('place finish')
                if self.broadcast and self.broadcast_status == 'mission_completed':
                    self.broadcast_status = ''
                self.place = False
            else:
                time.sleep(0.01)

    def pick_handle(self, image):
        twist = Twist()
        if not self.pick or self.debug:
            object_center_x, object_center_y, object_angle = self.color_detect(image)  # Obtain the center and angle of the object color(获取物体颜色的中心和角度)
            self.get_logger().info(f'object_angle:{object_angle}')
            if self.debug:
                self.detect_count += 1
                if self.detect_count > 10:
                    self.detect_count = 0
                    self.pick_stop_y = object_center_y
                    self.pick_stop_x = object_center_x
                    data = common.get_yaml_data(self.config_path)
                    data['/**']['ros__parameters']['pick_stop_pixel_coordinate'] = [self.pick_stop_x, self.pick_stop_y]
                    common.save_yaml_data(data, self.config_path)
                    self.get_logger().info('\033[1;32mcalibration done, saved pick_stop: [%d, %d]\033[0m' % (self.pick_stop_x, self.pick_stop_y))
                    self.set_integer_array_parameter('pick_stop_pixel_coordinate', [self.pick_stop_x, self.pick_stop_y])
                    self.debug = False
                    self.start_pick = False
                    self.action_init()
                    time.sleep(2)
                    self.start_pick_callback(Trigger.Request(), Trigger.Response())
                self.get_logger().info('x_y: ' + str([object_center_x, object_center_y]))  # Print the pixel of the current object's center(打印当前物体中心的像素)
            elif object_center_x > 0:
                if self.broadcast and self.broadcast_status == 'find_target':
                    self.broadcast_status = 'crawl_succeeded'
                ########Motor PID processing(电机pid处理)#########
                # Use the x and y coordinates of the image's center point as the set value, and the current x and y coordinates as the input(以图像的中心点的x，y坐标作为设定的值，以当前x，y坐标作为输入)#
                self.linear_pid.SetPoint = self.pick_stop_y
                if abs(object_center_y - self.pick_stop_y) <= self.d_y:
                    object_center_y = self.pick_stop_y
                if self.status != "align":
                    self.linear_pid.update(object_center_y)  # Update PID(更新pid)
                    tmp = self.linear_base_speed + self.linear_pid.output

                    self.linear_speed = tmp
                    if tmp > 0.3:
                        self.linear_speed = 0.3
                    if tmp < -0.3:
                        self.linear_speed = -0.3
                    if abs(tmp) <= 0.0075:
                        self.linear_speed = 0

                self.angular_pid.SetPoint = self.pick_stop_x
                if abs(object_center_x - self.pick_stop_x) <= self.d_x:
                    object_center_x = self.pick_stop_x
                if self.status != "align":
                    self.angular_pid.update(object_center_x)  # Update PID(更新pid)
                    tmp = self.angular_base_speed + self.angular_pid.output

                    self.angular_speed = tmp
                    if tmp > 1.2:
                        self.angular_speed = 1.2
                    if tmp < -1.2:
                        self.angular_speed = -1.2
                    # if abs(tmp) <= 0.038:
                    if abs(tmp) <= 0.1:
                        self.angular_speed = 0
                if abs(self.linear_speed) == 0 and abs(self.angular_speed) == 0:
                    if 'Mecanum' in self.machine_type:
                        self.count_turn += 1
                        if self.count_turn > 5:
                            self.count_turn = 5
                            self.status = "align"
                            if self.count_stop < 10:  # 连续10次都没在移动(Not moving for 10 consecutive times)
                                if object_angle < 40: # 不取45，因为如果在45时值的不稳定会导致反复移动(Do not use 45, because instability at 45 can cause repeated movements)
                                    object_angle += 90
                                self.yaw_pid.SetPoint = 90
                                if abs(object_angle - 90) <= 1:
                                    object_angle = 90
                                self.yaw_pid.update(object_angle)  # 更新pid(Update pid)
                                self.yaw_angle = self.yaw_pid.output
                                if object_angle != 90:
                                    if abs(self.yaw_angle) <=0.038:
                                        self.count_stop += 1
                                    else:
                                        self.count_stop = 0
                                    twist.linear.y = float(-2 * 0.3 * math.sin(self.yaw_angle / 2))
                                    twist.angular.z = float(self.yaw_angle)
                                else:
                                    self.count_stop += 1
                            elif self.count_stop <= 20:
                                self.d_x = 5
                                self.d_y = 5
                                self.count_stop += 1
                                self.status = "adjust"
                            else:
                                self.count_stop = 0
                                self.pick = True
                    else:
                        self.count_stop += 1
                        if self.count_stop > 15:
                            self.count_stop = 0
                            self.pick = True
                else:
                    if self.count_stop >= 10:
                        self.count_stop = 10
                    self.count_turn = 0
                    if self.status != 'align':
                        twist.linear.x = float(self.linear_speed)
                        twist.angular.z = float(self.angular_speed)

        self.mecanum_pub.publish(twist)

        return image


    def place_handle(self, image):
        twist = Twist()
        if not self.place or self.debug:
            object_center_x, object_center_y, object_angle = self.color_detect(image)  # Obtain the center and angle of the object color(获取物体颜色的中心和角度)
            if self.debug:
                self.get_logger().info('x_y: %s'%str(object_center_x, object_center_y))  # Print the pixel distance of the current object to the center(打印当前物体离中心的像素距离)
            elif object_center_x > 0:
                ########Motor PID processing(电机pid处理)#########
                # Use the x and y coordinates of the image's center point as the set value, and the current x and y coordinates as the input(图像的中心点的x，y坐标作为设定的值，以当前x，y坐标作为输入)#
                self.linear_pid.SetPoint = self.place_stop_y
                if abs(object_center_y - self.place_stop_y) <= self.d_y:
                    object_center_y = self.place_stop_y
                self.linear_pid.update(object_center_y)  # Update PID(更新pid)
                tmp = self.linear_base_speed + self.linear_pid.output

                self.linear_speed = tmp
                if tmp > 0.3:
                    self.linear_speed = 0.3
                if tmp < -0.3:
                    self.linear_speed = -0.3
                if abs(tmp) <= 0.01:
                    self.linear_speed = 0

                self.angular_pid.SetPoint = self.place_stop_x
                if abs(object_center_x - self.place_stop_x) <= self.d_x:
                    object_center_x = self.place_stop_x

                self.angular_pid.update(object_center_x)  # Update PID(更新pid)
                tmp = self.angular_base_speed + self.angular_pid.output

                self.angular_speed = tmp
                if tmp > 1.2:
                    self.angular_speed = 1.2
                if tmp < -1.2:
                    self.angular_speed = -1.2
                if abs(tmp) <= 0.038:
                    self.angular_speed = 0

                if abs(self.linear_speed) == 0 and abs(self.angular_speed) == 0:
                    self.place = True
                else:
                    twist.linear.x = float(self.linear_speed)
                    twist.angular.z = float(self.angular_speed)

        self.mecanum_pub.publish(twist)

        return image


    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            # If the queue is full, remove the oldest image(如果队列已满，丢弃最旧的图像)
            self.image_queue.get()
            # Put the image into the queue(将图像放入队列)
        self.image_queue.put(rgb_image)

    def main(self):
        while self.running:
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                if not self.running:
                    break
                else:
                    continue
            if self.start_pick:
                self.stop = True
                result_image = self.pick_handle(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            elif self.start_place:
                self.stop = True
                if self.place_without_color:
                    self.place = True
                    result_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                else:
                    result_image = self.place_handle(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            else:
                if self.stop:
                    self.stop = False
                    self.mecanum_pub.publish(Twist())
                result_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            
            cv2.line(result_image, (self.pick_stop_x, 0), (self.pick_stop_x, 480), (0, 255, 255), 2)
            cv2.line(result_image, (0, self.pick_stop_y), (640, self.pick_stop_y), (0, 255, 255), 2)
            if self.enable_display:
                cv2.imshow(self.name, result_image)
                cv2.waitKey(1)
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
        
        self.action_init()
        self.mecanum_pub.publish(Twist())
        rclpy.shutdown()

def main():
    node = AutomaticPickNode('self_driving_automatic_pick')
    rclpy.spin(node)
    node.destroy_node()
 
if __name__ == "__main__":
    main()
