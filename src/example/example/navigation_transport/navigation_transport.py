#!/usr/bin/env python3
import math
import time
from enum import Enum

import numpy as np
import rclpy
import sdk.common as common
from geometry_msgs.msg import PoseStamped
from interfaces.srv import SetPose2D, SetString
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray


class JobType(Enum):
    PICK = 'pick'
    PLACE = 'place'


class NavigationTransport(Node):
    def __init__(self):
        super().__init__('navigation_transport')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('nav_goal', '/nav_goal')
        self.declare_parameter('target_color', 'red')
        self.declare_parameter('pick_timeout', 45.0)
        self.declare_parameter('place_timeout', 15.0)
        self.declare_parameter('pick_node_name', 'automatic_pick')
        self.declare_parameter('default_nav_goal_job', 'auto')

        self.map_frame = self.get_parameter('map_frame').value
        self.nav_goal = self.get_parameter('nav_goal').value
        self.target_color = self.get_parameter('target_color').value
        self.pick_timeout = float(self.get_parameter('pick_timeout').value)
        self.place_timeout = float(self.get_parameter('place_timeout').value)
        self.pick_node_name = str(self.get_parameter('pick_node_name').value).strip().strip('/')
        self.pick_node_prefix = f'/{self.pick_node_name}'
        self.default_nav_goal_job = str(self.get_parameter('default_nav_goal_job').value).strip().lower()

        self.navigator = BasicNavigator()
        timer_cb_group = ReentrantCallbackGroup()

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.nav_pub = self.create_publisher(PoseStamped, self.nav_goal, 1)
        self.mark_pub = self.create_publisher(MarkerArray, 'path_point', 1)
        self.reach_pub = self.create_publisher(Bool, '~/reach_goal', 1)

        self.create_subscription(PoseStamped, self.nav_goal, self.goal_callback, 1, callback_group=timer_cb_group)
        self.create_subscription(Bool, f'{self.pick_node_prefix}/picked', self.picked_callback, 1)
        self.create_subscription(String, f'{self.pick_node_prefix}/state_topic', self.state_callback, 1)

        self.create_service(SetPose2D, '~/pick', self.pick_callback, callback_group=timer_cb_group)
        self.create_service(SetPose2D, '~/place', self.place_callback, callback_group=timer_cb_group)
        self.create_service(Trigger, '~/init_finish', self.init_finish_callback)

        self.ctp_init_cli = self.create_client(
            Trigger, f'{self.pick_node_prefix}/init_finish', callback_group=timer_cb_group)
        self.ctp_run_cli = self.create_client(
            SetBool, f'{self.pick_node_prefix}/set_running', callback_group=timer_cb_group)
        self.ctp_color_cli = self.create_client(
            SetString, f'{self.pick_node_prefix}/set_target_color', callback_group=timer_cb_group)
        self.ctp_place_cli = self.create_client(
            SetBool, f'{self.pick_node_prefix}/place', callback_group=timer_cb_group)

        self.current_job = None
        self.ctp_picked = False
        self.ctp_state = 'IDLE'

        self.get_logger().info('waiting for Nav2...')
        self.navigator.waitUntilNav2Active()
        self.get_logger().info('\033[1;32mNavigation transport ready\033[0m')

    def init_finish_callback(self, request, response):
        response.success = True
        return response

    def picked_callback(self, msg):
        self.ctp_picked = msg.data

    def state_callback(self, msg):
        self.ctp_state = msg.data

    def pick_callback(self, request, response):
        if self.current_job is not None:
            response.success = False
            response.message = f'busy: {self.current_job.value}'
            return response
        self.get_logger().info('navigation pick requested')
        self.current_job = JobType.PICK
        self._publish_pose(request.data, clear_markers=True)
        response.success = True
        response.message = 'navigation pick'
        return response

    def place_callback(self, request, response):
        if self.current_job is not None:
            response.success = False
            response.message = f'busy: {self.current_job.value}'
            return response
        self.get_logger().info('navigation place requested')
        self.current_job = JobType.PLACE
        self._publish_pose(request.data, clear_markers=False)
        response.success = True
        response.message = 'navigation place'
        return response

    def goal_callback(self, msg):
        job = self.current_job
        if job is None:
            job = self._default_job()
            if job is None:
                self.get_logger().warn('nav goal ignored: no pick/place job selected')
                return
            self.current_job = job
            self.get_logger().info(f'nav goal uses default job: {job.value}')

        self.get_logger().info(f'start navigation: {job.value}')
        self.navigator.goToPose(msg)
        result = self._wait_navigation_result()

        reached = Bool()
        reached.data = result == TaskResult.SUCCEEDED
        self.reach_pub.publish(reached)

        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('Goal succeeded')
            if job == JobType.PICK:
                self._run_pick_sequence()
            else:
                self._run_place_sequence()
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('Goal was canceled')
        elif result == TaskResult.FAILED:
            self.get_logger().warn('Goal failed')
        else:
            self.get_logger().warn('Goal returned invalid status')

        if self.current_job == job:
            self.current_job = None

    def _default_job(self):
        if self.default_nav_goal_job in ('pick', 'pickup'):
            return JobType.PLACE if self.ctp_picked else JobType.PICK
        if self.default_nav_goal_job in ('place', 'put', 'drop'):
            return JobType.PLACE
        if self.default_nav_goal_job in ('auto', 'transport', 'alternate'):
            return JobType.PLACE if self.ctp_picked else JobType.PICK
        if self.default_nav_goal_job in ('', 'none', 'off', 'false', 'disabled'):
            return None
        self.get_logger().warn(
            f'unknown default_nav_goal_job: {self.default_nav_goal_job}, use none')
        return None

    def _publish_pose(self, data, clear_markers=False):
        if clear_markers:
            marker_array = MarkerArray()
            marker = Marker()
            marker.header.frame_id = self.map_frame
            marker.action = Marker.DELETEALL
            marker_array.markers.append(marker)
            self.mark_pub.publish(marker_array)

        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.navigator.get_clock().now().to_msg()
        pose.pose.position.x = data.x
        pose.pose.position.y = data.y
        pose.pose.orientation = common.rpy2qua(
            math.radians(data.roll),
            math.radians(data.pitch),
            math.radians(data.yaw),
        )

        self._publish_marker(pose)
        self.nav_pub.publish(pose)

    def _publish_marker(self, pose):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.MESH_RESOURCE
        marker.mesh_resource = 'package://example/resource/flag.dae'
        marker.action = Marker.ADD
        marker.scale.x = 0.08
        marker.scale.y = 0.08
        marker.scale.z = 0.2
        color = list(np.random.choice(range(256), size=3))
        marker.color.a = 1.0
        marker.color.r = color[0] / 255.0
        marker.color.g = color[1] / 255.0
        marker.color.b = color[2] / 255.0
        marker.pose.position.x = pose.pose.position.x
        marker.pose.position.y = pose.pose.position.y
        marker.pose.orientation = pose.pose.orientation
        marker_array.markers.append(marker)
        self.mark_pub.publish(marker_array)

    def _wait_navigation_result(self):
        i = 0
        while rclpy.ok() and not self.navigator.isTaskComplete():
            i += 1
            feedback = self.navigator.getFeedback()
            if feedback and i % 5 == 0:
                remaining = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                self.get_logger().info(f'Estimated time of arrival: {remaining:.0f} seconds')
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                    self.get_logger().warn('navigation timeout, canceling task')
                    self.navigator.cancelTask()
            time.sleep(0.1)
        return self.navigator.getResult()

    def _run_pick_sequence(self):
        if self._call_service(self.ctp_init_cli, Trigger.Request(), f'{self.pick_node_name} init') is None:
            return

        if not self._set_running(True):
            return

        if not self._set_target_color(self.target_color):
            self._set_running(False)
            return

        self.ctp_picked = False
        deadline = time.time() + self.pick_timeout
        while rclpy.ok() and time.time() < deadline:
            if self.ctp_picked:
                self.get_logger().info('\033[1;32mPick complete\033[0m')
                return
            time.sleep(0.1)

        self.get_logger().warn('pick timeout')
        self._set_running(False)

    def _run_place_sequence(self):
        if not self.ctp_picked:
            self.get_logger().warn(f'place skipped: {self.pick_node_name} is not holding an object')
            return

        if not self._place():
            return

        deadline = time.time() + self.place_timeout
        while rclpy.ok() and time.time() < deadline:
            if self.ctp_state == 'IDLE' and not self.ctp_picked:
                self._set_running(False)
                self.get_logger().info('\033[1;32mPlace complete\033[0m')
                return
            time.sleep(0.1)

        self.get_logger().warn('place timeout')

    def _wait_service(self, client, name, timeout_sec=2.0):
        if client.wait_for_service(timeout_sec=timeout_sec):
            return True
        self.get_logger().warn(f'{name} service unavailable')
        return False

    def _call_service(self, client, request, name, timeout_sec=3.0):
        if not self._wait_service(client, name):
            return None
        future = client.call_async(request)
        deadline = time.time() + timeout_sec
        while rclpy.ok() and not future.done() and time.time() < deadline:
            time.sleep(0.05)
        if not future.done():
            self.get_logger().warn(f'{name} service call timeout')
            return None
        result = future.result()
        if result is None:
            self.get_logger().warn(f'{name} service call failed')
        return result

    def _set_running(self, enable):
        req = SetBool.Request()
        req.data = enable
        res = self._call_service(self.ctp_run_cli, req, f'{self.pick_node_name} set_running')
        return bool(res and res.success)

    def _set_target_color(self, color_name):
        req = SetString.Request()
        req.data = color_name
        res = self._call_service(self.ctp_color_cli, req, f'{self.pick_node_name} set_target_color')
        if not res or not res.success:
            self.get_logger().warn(f'set target color failed: {color_name}')
            return False
        self.get_logger().info(f'target color: {color_name}')
        return True

    def _place(self):
        req = SetBool.Request()
        req.data = True
        res = self._call_service(self.ctp_place_cli, req, f'{self.pick_node_name} place')
        if not res or not res.success:
            self.get_logger().warn('place request rejected')
            return False
        self.get_logger().info('place triggered')
        return True


def main():
    rclpy.init()
    node = NavigationTransport()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
