#!/usr/bin/env python3
# encoding: utf-8
# @data:2022/11/23
# @author:aiden
# 颜色跟踪(color tracking)
import time
import rclpy
import signal
import threading
import sdk.pid as pid
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from interfaces.msg import ColorsInfo, ColorDetect
from rclpy.callback_groups import ReentrantCallbackGroup
from interfaces.srv import SetColorDetectParam, SetString
from ros_robot_controller_msgs.msg import PWMServoState, SetPWMServoState


ENTER_POSE = [1300,1500,1200,2450]  # enter servo pose(进入时的舵机姿态)
EXIT_POSE = [1500,1500,1200,1500]   # exit servo pose(退出时的舵机姿态) 

class ColorTrackNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
        self.center = None
        self.running = True
        self.start = False
        self.name = name

        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.z_dis = 1500
        self.y_dis = 1500

        self.pid_z = pid.PID(0.02, 0.0002, 0.00000)
        self.pid_y = pid.PID(0.02, 0.0002, 0.00001)

        signal.signal(signal.SIGINT, self.shutdown)
        self.client = self.create_client(Trigger, '/ros_robot_controller/init_finish')
        self.client.wait_for_service()

        self.pwm_pub = self.create_publisher(SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)
        self.mecanum_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)

        self.create_subscription(ColorsInfo, '/color_detect/color_info', self.get_color_callback, 1)

        timer_cb_group = ReentrantCallbackGroup()
        self.create_service(Trigger, '~/start', self.start_srv_callback)
        self.create_service(Trigger, '~/stop', self.stop_srv_callback, callback_group=timer_cb_group)
        self.create_service(SetString, '~/set_color', self.set_color_srv_callback, callback_group=timer_cb_group)
        self.set_color_client = self.create_client(SetColorDetectParam, '/color_detect/set_param', callback_group=timer_cb_group)
        self.set_color_client.wait_for_service()

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def pwm_controller(self, servo_data):
        """servo_data: list of [servo_id, position], e.g. [[3, 1500], [5, 1800]]"""
        pwm_list = []
        msg = SetPWMServoState()
        msg.duration = 0.2
        for sid, pos in servo_data:
            s = PWMServoState()
            s.id = [int(sid)]
            s.position = [int(pos)]
            s.offset = [0]
            pwm_list.append(s)
        msg.state = pwm_list
        self.pwm_pub.publish(msg)

    def init_process(self):
        self.timer.cancel()
        self.init_action()
        if self.get_parameter('start').value:
            self.start_srv_callback(Trigger.Request(), Trigger.Response())
            request = SetString.Request()
            request.data = 'red'
            self.set_color_srv_callback(request, SetString.Response())

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.running = False

    def init_action(self):
        self.mecanum_pub.publish(Twist())
        time.sleep(0.5)

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def set_color_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_color")
        msg = SetColorDetectParam.Request()
        msg_red = ColorDetect()
        msg_red.color_name = request.data
        msg_red.detect_type = 'circle'
        msg.data = [msg_red]
        res = self.send_request(self.set_color_client, msg)
        if res.success:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'start_track_%s' % msg_red.color_name)
        else:
            self.get_logger().info('\033[1;32m%s\033[0m' % 'track_fail')
        response.success = True
        response.message = "set_color"
        return response

    def start_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start color track")
        self.pwm_controller([[i + 1, ENTER_POSE[i]] for i in range(4)])
        self.start = True
        response.success = True
        response.message = "start"
        return response

    def stop_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "stop color track")
        self.start = False
        self.pwm_controller([[i + 1, EXIT_POSE[i]] for i in range(4)])
        response.success = True
        response.message = "stop"
        return response

    def get_color_callback(self, msg):
        if msg.data != []:
            if msg.data[0].radius > 10:
                self.center = msg.data[0]
            else:
                self.center = None
        else:
            self.center = None

    def main(self):
        while self.running:
            if self.center is not None and self.start:
                t1 = time.time()
                # Horizontal: color x → servo 2 (yaw)
                x = self.center.x
                if abs(x - self.center.width / 2) < 20:
                    x = self.center.width / 2
                self.pid_y.SetPoint = self.center.width / 2
                self.pid_y.update(x)
                self.y_dis += self.pid_y.output
                if self.y_dis < 800:
                    self.y_dis = 800
                if self.y_dis > 1900:
                    self.y_dis = 1900

                # Vertical: hand y → servo 1 (pitch)
                y = self.center.y
                if abs(y - self.center.height / 2) < 20:
                    y = self.center.height / 2
                self.pid_z.SetPoint = self.center.height / 2
                self.pid_z.update(y)
                self.z_dis += self.pid_z.output
                if self.z_dis > 2000:
                    self.z_dis = 2000
                if self.z_dis < 1300:
                    self.z_dis = 1300

                if self.mode == 'chassis':
                    twist = Twist()
                    twist.angular.z = max(-0.35, min(0.35, self.pid_y.output))
                    self.mecanum_pub.publish(twist)
                else:
                    self.pwm_controller([[1, self.z_dis], [2, self.y_dis]])
                t2 = time.time()
                t = t2 - t1
                if t < 0.02:
                    time.sleep(0.02 - t)
            else:
                time.sleep(0.01)

        self.pwm_controller([[i + 1, EXIT_POSE[i]] for i in range(4)])
        time.sleep(1.0)
        self.init_action()
        rclpy.shutdown()

def main():
    node = ColorTrackNode('color_track')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
