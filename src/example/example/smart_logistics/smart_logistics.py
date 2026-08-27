#!/usr/bin/env python3
# Smart logistics: navigate between locations via line_follow.
# Task format: '<loc>' with optional 'U' for U-turn before/after.
#   'C' / 'U,C' / 'C,U'
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from interfaces.srv import SetString

U_TURN_WAIT_TICKS = 12

# ── route map: (from, to) → crossroads actions ──
ROUTES = {
    ('start', 'A'): 'CLC',
    ('start', 'B'): 'CC',
    ('start', 'C'): 'CRC',
    ('start', 'drop1'): 'CL',
    ('start', 'drop2'): 'CR',
    # reverse routes — user fills in after physical test
    ('A', 'start'): 'CR',
    ('A', 'B'): 'CL',
    ('A', 'C'): 'CCC',
    ('A', 'drop1'): 'L',
    ('A', 'drop2'): 'CCR',

    ('B', 'start'): 'CR',
    ('B', 'A'): 'RR',
    ('B', 'C'): 'LC',
    ('B', 'drop1'): 'RL',
    ('B', 'drop2'): 'LR',

    ('C', 'start'): 'CL',
    ('C', 'A'): 'CCC',
    ('C', 'B'): 'CR',
    ('C', 'drop1'): 'CCL',
    ('C', 'drop2'): 'L',

    ('drop1', 'start'): 'RR',
    ('drop1', 'A'): 'L',
    ('drop1', 'B'): 'RL',
    ('drop1', 'C'): 'RCC',

    ('drop2', 'start'): 'LL',
    ('drop2', 'A'): 'LCC',
    ('drop2', 'B'): 'LR',
    ('drop2', 'C'): 'R',
}


class SmartLogistics(Node):
    def __init__(self):
        super().__init__('smart_logistics')

        # service clients → line_follow
        self.lf_cmd_cli = self.create_client(SetString, '/line_follow/cmd')
        self.lf_run_cli = self.create_client(SetBool, '/line_follow/set_running')
        self.lf_uturn_cli = self.create_client(Trigger, '/line_follow/u_turn')

        # service clients → color_track_pick
        self.ctp_color_cli = self.create_client(SetString, '/color_track_pick/set_target_color')
        self.ctp_track_cli = self.create_client(Trigger, '/color_track_pick/start_track')
        self.ctp_place_cli = self.create_client(SetBool, '/color_track_pick/place')
        self.ctp_run_cli = self.create_client(SetBool, '/color_track_pick/set_running')

        # subscriptions
        self.crossroads_stop = False
        self.create_subscription(Bool, '/line_follow/crossroads_stop', self._on_crossroads_stop, 1)
        self.create_subscription(Bool, '/color_track_pick/picked', self._on_picked, 1)

        # state
        self.state = 'IDLE'
        self.current_location = 'start'
        self.task = {}
        self._retry = 0
        self._pick_pending = False
        self._place_pending = False
        self.holding_object = False
        self.last_action = ''
        self.last_error = ''

        self.create_service(SetString, '~/execute', self.execute_callback)
        self.create_service(SetString, '~/pick', self.pick_callback)
        self.create_service(Trigger, '~/place', self.place_callback)
        self.create_service(Trigger, '~/get_location', self.get_location_callback)
        self.create_service(Trigger, '~/get_status', self.get_status_callback)
        self.create_timer(0.5, self._tick)

        # warm-start CTP after DDS discovery
        self._warm_start_timer = self.create_timer(1.5, self._warm_start_ctp)

        self.get_logger().info('\033[1;32mSmart logistics ready\033[0m')

    # ── subscriptions ────────────────────────
    def _on_crossroads_stop(self, msg):
        if msg.data:
            self.crossroads_stop = True

    def _on_picked(self, msg):
        self.holding_object = msg.data
        if msg.data:
            if self._pick_pending:
                self._pick_pending = False
                self.last_action = 'pick_done'
                self.get_logger().info('\033[1;35mPick complete\033[0m')
        elif self._place_pending:
            self._place_pending = False
            self.last_action = 'place_done'
            self.get_logger().info('\033[1;35mPlace complete\033[0m')

    # ── services ─────────────────────────────
    def execute_callback(self, req, resp):
        """Go to location with optional U-turn before/after. Format: 'A', 'U,A', 'A,U'."""
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp

        parts = [p.strip() for p in req.data.split(',')]
        locs = [p for p in parts if p in ('A', 'B', 'C', 'drop1', 'drop2', 'start')]
        if len(locs) != 1:
            resp.success = False
            resp.message = 'format: <loc> with optional U'
            return resp

        loc = locs[0]
        if loc != self.current_location and (self.current_location, loc) not in ROUTES:
            resp.success = False
            resp.message = f'no route: {self.current_location} -> {loc}'
            self.last_error = resp.message
            return resp

        self.task = {
            'from': self.current_location, 'to': loc,
            'u_before': parts[0] == 'U',
            'u_after': parts[-1] == 'U' and len(parts) > 1,
        }
        self.crossroads_stop = False
        self._retry = 0
        self.last_action = f'move:{self.current_location}->{loc}'
        self.last_error = ''

        if self.task['u_before']:
            self.state = 'PRE_U_TURN'
        else:
            self.state = 'MOVING'

        resp.success = True
        resp.message = f'{self.current_location} → {loc}'
        self.get_logger().info(f'\033[1;36mTask: {resp.message}\033[0m')
        return resp

    def pick_callback(self, req, resp):
        """Non-blocking pick: sends set_target_color to CTP (already running from warm-start)."""
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp

        color_name = req.data.strip().lower()
        if not self.ctp_color_cli.wait_for_service(timeout_sec=2.0):
            resp.success = False
            resp.message = 'CTP unavailable'
            self.last_error = resp.message
            return resp
        future = self.ctp_color_cli.call_async(SetString.Request(data=color_name))
        future.add_done_callback(self._pick_response_callback)
        self._pick_pending = True
        self.last_action = f'pick:{color_name}'
        self.last_error = ''
        resp.success = True
        resp.message = f'picking {color_name}'
        self.get_logger().info(f'\033[1;36mPick: {color_name}\033[0m')
        return resp

    def place_callback(self, req, resp):
        """Non-blocking place: sends place to CTP."""
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'busy: {self.state}'
            return resp
        if self._pick_pending or self._place_pending:
            resp.success = False
            resp.message = 'busy: manipulation task pending'
            return resp
        if not self.holding_object:
            resp.success = False
            resp.message = 'not holding object'
            return resp

        if not self.ctp_place_cli.wait_for_service(timeout_sec=2.0):
            resp.success = False
            resp.message = 'CTP unavailable'
            self.last_error = resp.message
            return resp
        future = self.ctp_place_cli.call_async(SetBool.Request(data=True))
        future.add_done_callback(self._place_response_callback)
        self._place_pending = True
        self.last_action = 'place'
        self.last_error = ''
        resp.success = True
        resp.message = 'placing'
        self.get_logger().info('\033[1;36mPlace\033[0m')
        return resp

    def get_location_callback(self, req, resp):
        resp.success = True
        resp.message = self.current_location
        self.get_logger().info(f'\033[1;36mLocation: {self.current_location}\033[0m')
        return resp

    def get_status_callback(self, req, resp):
        status = {
            'state': self.state,
            'current_location': self.current_location,
            'moving': self.state in ('PRE_U_TURN', 'MOVING', 'POST_U_TURN'),
            'pick_pending': self._pick_pending,
            'place_pending': self._place_pending,
            'holding_object': self.holding_object,
            'last_action': self.last_action,
            'last_error': self.last_error,
        }
        resp.success = True
        resp.message = json.dumps(status, ensure_ascii=False)
        return resp

    def _pick_response_callback(self, future):
        try:
            result = future.result()
        except Exception as e:
            self._pick_pending = False
            self.last_error = f'pick service error: {e}'
            self.get_logger().error(self.last_error)
            return

        if not result.success:
            self._pick_pending = False
            self.last_error = result.message
            self.get_logger().error(f'Pick rejected: {result.message}')

    def _place_response_callback(self, future):
        try:
            result = future.result()
        except Exception as e:
            self._place_pending = False
            self.last_error = f'place service error: {e}'
            self.get_logger().error(self.last_error)
            return

        if not result.success:
            self._place_pending = False
            self.last_error = result.message
            self.get_logger().error(f'Place rejected: {result.message}')

    # ── helpers ──────────────────────────────
    def _send_route(self, from_loc, to_loc):
        route = ROUTES.get((from_loc, to_loc), '')
        if from_loc == to_loc:
            return True
        if not route:
            self.get_logger().warn(f'\033[1;31mNo route: {from_loc}->{to_loc}\033[0m')
            return False
        if not self.lf_cmd_cli.wait_for_service(timeout_sec=1.0):
            return False
        req = SetString.Request()
        req.data = route
        self.lf_cmd_cli.call_async(req)
        self.get_logger().info(f'Route {from_loc}->{to_loc}: "{route}"')
        return True

    def _set_lf_running(self, enable):
        if not self.lf_run_cli.wait_for_service(timeout_sec=1.0):
            return False
        req = SetBool.Request()
        req.data = enable
        self.lf_run_cli.call_async(req)
        return True

    def _warm_start_ctp(self):
        """One-shot: send set_running(True) to CTP so it's ready before color is chosen."""
        self._warm_start_timer.cancel()
        if not self.ctp_run_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('\033[1;31mCTP warm-start failed\033[0m')
            return
        # set_running directly, not start_track — CTP enters TRACKING but target_color=None
        req = SetBool.Request()
        req.data = True
        self.ctp_run_cli.call_async(req)
        self.get_logger().info('\033[1;36mCTP warm-started\033[0m')

    def _u_turn(self):
        if not self.lf_uturn_cli.wait_for_service(timeout_sec=1.0):
            return
        self.lf_uturn_cli.call_async(Trigger.Request())

    # ── state machine ────────────────────────
    def _tick(self):
        if self.state == 'PRE_U_TURN':
            if self._retry == 0:
                self._u_turn()
            self._retry += 1
            if self._retry > U_TURN_WAIT_TICKS:
                self.state = 'MOVING'
                self._retry = 0

        elif self.state == 'MOVING':
            if self._retry == 0:
                if self.task['from'] == self.task['to']:
                    self.current_location = self.task['to']
                    self.state = 'POST_U_TURN' if self.task.get('u_after') else 'IDLE'
                    return
                if not self._send_route(self.task['from'], self.task['to']):
                    self.state = 'IDLE'
                    return
                if not self._set_lf_running(True):
                    self.state = 'IDLE'
                    return
            self._retry += 1
            if self.crossroads_stop:
                self.crossroads_stop = False
                self._set_lf_running(False)
                self.current_location = self.task['to']
                self.last_action = f'arrived:{self.current_location}'
                self.get_logger().info(f'\033[1;33mArrived at {self.task["to"]}\033[0m')
                self._retry = 0
                if self.task.get('u_after'):
                    self.state = 'POST_U_TURN'
                else:
                    self.get_logger().info('\033[1;32mDone\033[0m')
                    self.state = 'IDLE'

        elif self.state == 'POST_U_TURN':
            if self._retry == 0:
                self._u_turn()
            self._retry += 1
            if self._retry > U_TURN_WAIT_TICKS:
                self.get_logger().info('\033[1;32mDone\033[0m')
                self.state = 'IDLE'
                self._retry = 0



def main():
    rclpy.init()
    node = SmartLogistics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
