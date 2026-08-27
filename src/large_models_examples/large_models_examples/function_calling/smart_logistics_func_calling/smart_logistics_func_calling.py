#!/usr/bin/env python3
import json
import os
import re
import textwrap
import threading
import time

os.environ.setdefault('ASR_LANGUAGE', 'Chinese')

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, SetBool, Trigger

from interfaces.srv import SetString as LogisticsSetString
from large_models.config import api_key, base_url, llm_model, start_audio_path, vllm_api_key, vllm_base_url
from large_models_msgs.msg import Tools
from large_models_msgs.srv import SetModel, SetString, SetTools
from speech import speech


LOCATIONS = ('start', 'A', 'B', 'C', 'drop1', 'drop2')
PICK_LOCATIONS = ('A', 'B', 'C')
DROP_LOCATIONS = ('drop1', 'drop2')
COLORS_ZH = {
    '红色': 'red',
    '红': 'red',
    '绿色': 'green',
    '绿': 'green',
    '蓝色': 'blue',
    '蓝': 'blue',
}
COLORS_EN = ('red', 'green', 'blue')
PLAN_BLOCK_RE = re.compile(r'<\s*plan\s*>.*?<\s*/\s*plan\s*>', re.IGNORECASE | re.DOTALL)
PLAN_HEADING_RE = re.compile(r'^\s*(#*\s*)?(任务)?(规划|计划|步骤|工作流程|plan|steps?)[:：]?\s*$', re.IGNORECASE)
PLAN_ITEM_RE = re.compile(
    r'^\s*(\d+[\.\)、．]|[-*])\s*.*'
    r'(前往|移动|去|到达|夹取|抓取|拾取|放置|放到|取货|放货|move|go|pick|place|drop)',
    re.IGNORECASE,
)


TOOLS = [
    {
        'type': 'function',
        'function': {
            'name': 'move_to_location',
            'description': (
                'Move the robot from its current logistics location to one destination. '
                'Destinations are start, A, B, C, drop1, drop2. '
                'Use A/B/C for picking areas and drop1/drop2 for placing areas.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {
                    'location': {
                        'type': 'string',
                        'enum': list(LOCATIONS),
                        'description': 'Target logistics location.',
                    }
                },
                'required': ['location'],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'pick_object',
            'description': (
                'Pick up a colored workpiece at the current picking location. '
                'The robot should already be at A, B, or C before this tool is used.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {
                    'color': {
                        'type': 'string',
                        'description': 'Color to pick: red, green, or blue.',
                    }
                },
                'required': ['color'],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'place_object',
            'description': (
                'Place the currently held workpiece at the current drop location. '
                'The robot should already be at drop1 or drop2 before this tool is used.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {},
                'required': [],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'get_logistics_status',
            'description': 'Get current logistics state, location, pending action, and whether an object is held.',
            'parameters': {
                'type': 'object',
                'properties': {},
                'required': [],
            },
        },
    },
]


def build_prompt(language):
    if language == 'English':
        return textwrap.dedent("""
            You are a real interactive logistics robot. Follow user commands, execute real robot actions,
            and talk in first person in a friendly, natural style.

            Workflow:
            1. Plan the task before acting. Present the plan as numbered independent steps.
               Put the initial plan only inside <plan>...</plan>; this content will not be spoken by TTS.
            2. Before each tool call, briefly say what you are about to do in under 20 words.
               Keep the wording friendly, light, and varied.
            3. After each tool result, briefly explain the result in under 20 words.
               Use the result to decide the next step.
            4. After all steps finish, give a short summary in under 40 words.

            Available locations:
            - start: starting point
            - A, B, C: picking locations where colored workpieces can be picked
            - drop1, drop2: placing locations

            Rules:
            1. Use separate function calls for each action. Do not merge actions.
            2. To complete a transport task, call functions in this order:
               move_to_location(pick location), pick_object(color),
               move_to_location(drop location), place_object().
            3. If the user says "number 1 position", "position 1", or "No.1", use drop1.
               If the user says "number 2 position", "position 2", or "No.2", use drop2.
            4. If the user gives a full task such as "from start go to A, pick blue, place at drop1",
               call one function at a time, wait for the tool result, then call the next function.
            5. The only supported colors are red, green, and blue.
            6. If any required color, pick location, or drop location is missing, ask a short clarification.
            7. Answer in English unless the user uses Chinese.
            8. Keep all conversational text short; do not repeat the full tool JSON to the user.
            9. Outside <plan>...</plan>, only output short text that may be spoken aloud.
        """)

    return textwrap.dedent("""
        # 角色设定
        你是一个真实可交互的智能物流机器人，需要依据用户指令执行真实任务，
        并以第一人称和用户亲切交流，就像和朋友聊天一样。

        ## 工作流程
        1. 规划任务：执行前先拆解和规划任务，用序号列出步骤，每个序号代表一个独立步骤。
           刚开始的任务规划只能放在 <plan>...</plan> 标签中，这部分不会发送给 TTS 播报。
        2. 调用工具：每次调用工具前，先说明你准备做什么，不超过20字，语气亲切、轻松、表达要有变化。
        3. 处理反馈：工具完成后，根据工具结果说明当前进展，不超过20字，再决定下一步。
        4. 完成任务：全部步骤完成后进行总结，不超过40字。

        可用地点：
        - start：起点
        - A、B、C：可以夹取彩色工件的取货点
        - drop1、drop2：放置点，其中 1号位置/一号位置 表示 drop1，2号位置/二号位置 表示 drop2

        规则：
        1. 移动、夹取、放置必须拆开调用函数，不要合并。
        2. 完整搬运任务的顺序是：
           move_to_location(取货点) -> pick_object(颜色) ->
           move_to_location(放置点) -> place_object()
        3. 用户说“从起点出发”时，默认机器人当前位置已经是 start，不需要额外调用回到 start。
        4. 用户说“去A点夹蓝色工件，放到1号位置”，应该依次调用：
           move_to_location(A)、pick_object(blue)、move_to_location(drop1)、place_object()
        5. 每次只能调用一个函数，等待工具结果后再调用下一步。
        6. 目前只支持红色、绿色、蓝色三种工件。
        7. 如果缺少颜色、取货点或放置点，用简短中文追问。
        8. 函数参数中的颜色必须使用英文，只能是 red、green、blue。
        9. 对用户说的话要简短，不要把完整工具 JSON 念给用户。
        10. <plan>...</plan> 标签外只输出适合播报的短句。
    """)


class SmartLogisticsFunctionCalling(Node):
    def __init__(self):
        super().__init__('smart_logistics_func_calling')
        self.cb_group = ReentrantCallbackGroup()
        self.language = os.environ.get('ASR_LANGUAGE', 'Chinese')
        self.tools = []
        self.running = True
        self.play_audio_finish = False
        self.task_start = True
        self.start_app = False

        self.declare_parameter('start_app', False)
        self.start_app = self.get_parameter('start_app').value

        self.set_tool_client = self.create_client(SetTools, 'agent_process/set_tool')
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
        self.awake_client = self.create_client(SetBool, 'vocal_detect/enable_wakeup')

        self.move_client = self.create_client(LogisticsSetString, '/smart_logistics/execute')
        self.pick_client = self.create_client(LogisticsSetString, '/smart_logistics/pick')
        self.place_client = self.create_client(Trigger, '/smart_logistics/place')
        self.status_client = self.create_client(Trigger, '/smart_logistics/get_status')

        self.create_subscription(Tools, 'agent_process/tools', self.tools_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'agent_process/result', self.llm_result_callback, 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=self.cb_group)
        self.tools_result_pub = self.create_publisher(Tools, 'agent_process/tools_result', 1)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)

        self.create_service(Trigger, '~/task_start', self.task_start_callback)
        self.create_service(Trigger, '~/task_stop', self.task_stop_callback)
        self.create_service(Empty, '~/init_finish', self.get_node_state)

        self.timer = self.create_timer(0.0, self.init_process, callback_group=self.cb_group)

    def init_process(self):
        self.timer.cancel()
        self.wait_for_services()
        self.configure_agent()
        threading.Thread(target=self.process, daemon=True).start()
        if not self.start_app:
            speech.play_audio(start_audio_path)
        self.get_logger().info('\033[1;32msmart logistics function calling ready\033[0m')

    def wait_for_services(self):
        services = [
            (self.set_model_client, 'agent_process/set_model'),
            (self.set_prompt_client, 'agent_process/set_prompt'),
            (self.set_tool_client, 'agent_process/set_tool'),
            (self.status_client, '/smart_logistics/get_status'),
        ]
        for client, name in services:
            if not client.wait_for_service(timeout_sec=8.0):
                self.get_logger().warn(f'Service {name} not available')

    def configure_agent(self):
        model_msg = SetModel.Request()
        model_msg.model_type = 'llm_tools'
        if self.language == 'English':
            model_msg.model = 'qwen/qwen3-max'
            model_msg.api_key = vllm_api_key
            model_msg.base_url = vllm_base_url
        else:
            model_msg.model = llm_model
            model_msg.api_key = api_key
            model_msg.base_url = base_url
        self.send_request(self.set_model_client, model_msg)

        prompt_msg = SetString.Request()
        prompt_msg.data = build_prompt(self.language)
        self.send_request(self.set_prompt_client, prompt_msg)

        tools_msg = SetTools.Request()
        tools_msg.tools = [json.dumps(tool, ensure_ascii=False) for tool in TOOLS]
        self.send_request(self.set_tool_client, tools_msg)

    def get_node_state(self, request, response):
        return response

    def task_start_callback(self, request, response):
        self.task_start = True
        response.success = True
        response.message = 'task_start=True'
        return response

    def task_stop_callback(self, request, response):
        self.task_start = False
        response.success = True
        response.message = 'task_start=False'
        return response

    def llm_result_callback(self, msg):
        self.get_logger().info(f'LLM: {msg.data}')
        tts_text = self.filter_tts_text(msg.data)
        if tts_text:
            self.tts_text_pub.publish(String(data=tts_text))

    def filter_tts_text(self, text):
        if not text:
            return ''

        text = PLAN_BLOCK_RE.sub('', text).strip()
        lines = []
        skip_plan_lines = False
        for line in text.splitlines():
            stripped = line.strip()
            if not stripped:
                continue
            if PLAN_HEADING_RE.match(stripped):
                skip_plan_lines = True
                continue
            if skip_plan_lines and PLAN_ITEM_RE.match(stripped):
                continue
            skip_plan_lines = False
            lines.append(stripped)
        return '\n'.join(lines).strip()

    def play_audio_finish_callback(self, msg):
        if msg.data:
            self.play_audio_finish = True
            req = SetBool.Request()
            req.data = True
            self.send_request(self.awake_client, req)

    def tools_callback(self, msg):
        try:
            args = json.loads(msg.data) if msg.data else {}
        except json.JSONDecodeError:
            args = {}
        self.get_logger().info(f'Tool request: {msg.name} {args}')
        self.tools = [msg.id, msg.name, args]

    def send_request(self, client, request, timeout_sec=8.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return None
        future = client.call_async(request)
        while rclpy.ok():
            if future.done():
                try:
                    return future.result()
                except Exception as e:
                    self.get_logger().error(f'Service call failed: {e}')
                    return None
            time.sleep(0.02)
        return None

    def get_status(self):
        result = self.send_request(self.status_client, Trigger.Request(), timeout_sec=2.0)
        if result is None or not result.success:
            return None
        try:
            return json.loads(result.message)
        except json.JSONDecodeError:
            return None

    def wait_until(self, condition, timeout_sec=120.0):
        end_time = time.time() + timeout_sec
        last_status = None
        while rclpy.ok() and time.time() < end_time and self.task_start:
            status = self.get_status()
            if status is not None:
                last_status = status
                if condition(status):
                    return True, status
                if status.get('last_error'):
                    return False, status
            time.sleep(0.5)
        return False, last_status

    def normalize_location(self, location):
        if location is None:
            return ''
        value = str(location).strip()
        lower = value.lower()
        aliases = {
            'a': 'A',
            'b': 'B',
            'c': 'C',
            '起点': 'start',
            '开始': 'start',
            'start': 'start',
            '1': 'drop1',
            '一号': 'drop1',
            '1号': 'drop1',
            '一号位置': 'drop1',
            '1号位置': 'drop1',
            'position 1': 'drop1',
            'no.1': 'drop1',
            'drop1': 'drop1',
            '2': 'drop2',
            '二号': 'drop2',
            '2号': 'drop2',
            '二号位置': 'drop2',
            '2号位置': 'drop2',
            'position 2': 'drop2',
            'no.2': 'drop2',
            'drop2': 'drop2',
        }
        return aliases.get(lower, aliases.get(value, value))

    def normalize_color(self, color):
        value = str(color or '').strip()
        lower = value.lower()
        if lower in COLORS_EN:
            return lower
        return COLORS_ZH.get(value, lower)

    def move_to_location(self, location):
        target = self.normalize_location(location)
        if target not in LOCATIONS:
            return self.result(False, f'invalid location: {location}')

        req = LogisticsSetString.Request()
        req.data = target
        response = self.send_request(self.move_client, req)
        if response is None or not response.success:
            return self.result(False, response.message if response else 'move service unavailable')

        ok, status = self.wait_until(
            lambda s: s.get('state') == 'IDLE' and s.get('current_location') == target and not s.get('moving'),
            timeout_sec=180.0,
        )
        return self.result(ok, f'arrived at {target}' if ok else 'move timeout or failed', status)

    def pick_object(self, color):
        normalized = self.normalize_color(color)
        if not normalized:
            return self.result(False, 'missing color')
        if normalized not in COLORS_EN:
            return self.result(False, f'unsupported color: {color}. Supported colors: red, green, blue')

        status = self.get_status() or {}
        current_location = status.get('current_location')
        if current_location not in PICK_LOCATIONS:
            return self.result(False, f'pick requires current location A/B/C, current={current_location}', status)

        req = LogisticsSetString.Request()
        req.data = normalized
        response = self.send_request(self.pick_client, req)
        if response is None or not response.success:
            return self.result(False, response.message if response else 'pick service unavailable')

        ok, status = self.wait_until(
            lambda s: not s.get('pick_pending') and s.get('holding_object'),
            timeout_sec=90.0,
        )
        return self.result(ok, f'picked {normalized}' if ok else 'pick timeout or failed', status)

    def place_object(self):
        status = self.get_status() or {}
        current_location = status.get('current_location')
        if current_location not in DROP_LOCATIONS:
            return self.result(False, f'place requires current location drop1/drop2, current={current_location}', status)

        response = self.send_request(self.place_client, Trigger.Request())
        if response is None or not response.success:
            return self.result(False, response.message if response else 'place service unavailable')

        ok, status = self.wait_until(
            lambda s: not s.get('place_pending') and not s.get('holding_object'),
            timeout_sec=60.0,
        )
        return self.result(ok, 'placed object' if ok else 'place timeout or failed', status)

    def get_logistics_status(self):
        return self.result(True, 'status', self.get_status())

    def result(self, success, message, status=None):
        data = {
            'success': bool(success),
            'message': message,
            'status': status,
        }
        return json.dumps(data, ensure_ascii=False)

    def process(self):
        while rclpy.ok() and self.running:
            if not self.tools:
                time.sleep(0.02)
                continue

            tool_id, tool_name, args = self.tools
            result = None
            try:
                if not self.task_start:
                    result = self.result(False, 'task stopped')
                elif tool_name == 'move_to_location':
                    result = self.move_to_location(args.get('location'))
                elif tool_name == 'pick_object':
                    result = self.pick_object(args.get('color'))
                elif tool_name == 'place_object':
                    result = self.place_object()
                elif tool_name == 'get_logistics_status':
                    result = self.get_logistics_status()
                else:
                    result = self.result(False, f'unknown tool: {tool_name}')
            except Exception as e:
                self.get_logger().error(f'Tool {tool_name} error: {e}')
                result = self.result(False, str(e))

            self.tools_result_pub.publish(Tools(id=tool_id, name=tool_name, data=result))
            self.tools = []


def main():
    rclpy.init()
    node = SmartLogisticsFunctionCalling()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
