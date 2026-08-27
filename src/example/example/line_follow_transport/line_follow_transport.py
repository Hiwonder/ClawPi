#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString


class LineFollowTransport(Node):
    def __init__(self):
        super().__init__('line_follow_transport')

        # service clients → init_finish
        self.lf_init_cli = self.create_client(Trigger, '/line_follow/init_finish')
        self.ctp_init_cli = self.create_client(Trigger, '/color_track_pick/init_finish')

        # service clients → set_running
        self.lf_run_cli = self.create_client(SetBool, '/line_follow/set_running')
        self.ctp_run_cli = self.create_client(SetBool, '/color_track_pick/set_running')
        self.lf_cmd_cli = self.create_client(SetString, '/line_follow/cmd')
        self.ctp_color_cli = self.create_client(SetString, '/color_track_pick/set_target_color')
        self.ctp_place_cli = self.create_client(SetBool, '/color_track_pick/place')

        # subscriptions
        self.ctp_picked = False
        self.was_picked = False
        self.ctp_state = 'IDLE'
        self.crossroads_stop_received = False
        self.create_subscription(Bool, '/color_track_pick/picked', self.picked_cb, 1)
        self.create_subscription(String, '/color_track_pick/state_topic', self.state_cb, 1)
        self.create_subscription(Bool, '/line_follow/crossroads_stop', self.crossroads_stop_cb, 1)

        # state machine
        self.state = 'IDLE'
        self.lf_ready = False
        self.ctp_ready = False
        self.started = False
        self._start_lf_timer = None

        # default color
        self.target_color = 'red'
        self.route = ''

        self.create_service(SetString, '~/set_route', self.set_route_callback)
        self.create_service(Trigger, '~/start', self.start_callback)
        self.create_timer(0.5, self._tick)

        self.get_logger().info('\033[1;32mLine follow transport ready\033[0m')

    def picked_cb(self, msg):
        self.ctp_picked = msg.data
        if msg.data:
            self.was_picked = True

    def state_cb(self, msg):
        self.ctp_state = msg.data

    def crossroads_stop_cb(self, msg):
        if msg.data:
            self.crossroads_stop_received = True

    # ── services ─────────────────────────────
    def start_callback(self, req, resp):
        if self.state == 'IDLE':
            if self._start_lf_timer is not None:
                self._start_lf_timer.cancel()
                self._start_lf_timer = None
            self.state = 'STARTING'
            self.lf_ready = False
            self.ctp_ready = False
            self.started = False
            self.was_picked = False
            self.crossroads_stop_received = False
            resp.success = True
            resp.message = 'sequence starting'
            self.get_logger().info('\033[1;36mStart — sequence beginning\033[0m')
        else:
            resp.success = False
            resp.message = f'busy: {self.state}'
        return resp

    def set_route_callback(self, req, resp):
        route = req.data.strip().upper()
        if not route:
            self.route = ''
            resp.success = True
            resp.message = 'route cleared, will stop at next crossroads'
            self.get_logger().info('\033[1;36mRoute cleared\033[0m')
            return resp

        invalid = [ch for ch in route if ch not in ('C', 'R', 'L', 'U', 'S')]
        if invalid:
            resp.success = False
            resp.message = 'invalid route chars, use C/R/L/U/S'
            return resp

        self.route = route
        resp.success = True
        resp.message = f'route: {self.route}'
        self.get_logger().info(f'\033[1;36mRoute set: {self.route}\033[0m')
        return resp

    # ── helpers ──────────────────────────────
    def _set_running(self, cli, name, enable):
        if not cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn(f'\033[1;31m{name} unavailable\033[0m')
            return
        req = SetBool.Request()
        req.data = enable
        cli.call_async(req)
        self.get_logger().info(f'{name} running={enable}')

    def _send_line_cmd(self):
        if not self.lf_cmd_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('\033[1;31mLF cmd unavailable\033[0m')
            return False
        req = SetString.Request()
        req.data = self.route if self.route else 'stop_next_road'
        self.lf_cmd_cli.call_async(req)
        self.get_logger().info(f'\033[1;36mSent line cmd: {req.data}\033[0m')
        return True

    def _set_target_color(self, color_name):
        if not self.ctp_color_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('\033[1;31mCTP set_target_color unavailable\033[0m')
            return
        req = SetString.Request()
        req.data = color_name
        self.ctp_color_cli.call_async(req)
        self.get_logger().info(f'\033[1;36mSet target color: {color_name}\033[0m')

    def _place(self):
        if not self.ctp_place_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('\033[1;31mCTP place unavailable\033[0m')
            return False
        req = SetBool.Request()
        req.data = True
        self.ctp_place_cli.call_async(req)
        self.get_logger().info('\033[1;36mSent place command\033[0m')
        return True

    # ── state tick ───────────────────────────
    def _tick(self):
        if self.state == 'STARTING':
            if not self.lf_ready:
                if self.lf_init_cli.wait_for_service(timeout_sec=0.1):
                    self.lf_init_cli.call_async(Trigger.Request())
                    self.lf_ready = True
                    self.get_logger().info('line_follow init OK')

            if not self.ctp_ready:
                if self.ctp_init_cli.wait_for_service(timeout_sec=0.1):
                    self.ctp_init_cli.call_async(Trigger.Request())
                    self.ctp_ready = True
                    self.get_logger().info('color_track_pick init OK')

            if self.lf_ready and self.ctp_ready and not self.started:
                self.started = True
                self._set_target_color(self.target_color)
                self._set_running(self.ctp_run_cli, 'color_track_pick', True)
                if self._start_lf_timer is not None:
                    self._start_lf_timer.cancel()
                self._start_lf_timer = self.create_timer(2.0, self._start_lf)

        elif self.state == 'WAITING_PICK':
            if self.was_picked:
                self.get_logger().info('\033[1;35mPick done — sending line command\033[0m')
                if self._send_line_cmd():
                    self.crossroads_stop_received = False
                    self.state = 'WAITING_CROSSROADS'

        elif self.state == 'WAITING_CROSSROADS':
            if self.crossroads_stop_received:
                self.get_logger().info('\033[1;33mCrossroads stop — placing\033[0m')
                self._set_running(self.lf_run_cli, 'line_follow', False)
                if self._place():
                    self.state = 'PLACING'

        elif self.state == 'PLACING':
            if self.ctp_state == 'IDLE' and not self.ctp_picked:
                self.get_logger().info('\033[1;32mPlace complete\033[0m')
                self._set_running(self.ctp_run_cli, 'color_track_pick', False)
                self.state = 'IDLE'
                self.get_logger().info('\033[1;32mSequence done — ready\033[0m')

    def _start_lf(self):
        self._start_lf_timer.cancel()
        self._set_running(self.lf_run_cli, 'line_follow', True)
        self.state = 'WAITING_PICK'
        self.get_logger().info('\033[1;32mBoth started — waiting for pick\033[0m')


def main():
    rclpy.init()
    node = LineFollowTransport()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
