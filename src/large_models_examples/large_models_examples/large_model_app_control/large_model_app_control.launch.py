import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription, LaunchService
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction


def launch_setup(context):
    # launch args
    interruption = LaunchConfiguration('interruption', default='false')
    interruption_arg = DeclareLaunchArgument('interruption', default_value=interruption)

    debug = LaunchConfiguration('debug', default='true')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)

    task_start = LaunchConfiguration('task_start', default='false')

    large_models_path = get_package_share_directory('large_models')

    # Infrastructure is started here only for standalone debug launches.
    vocal_detect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/vocal_detect.launch.py')),
        launch_arguments={
            'mode': '1',
            'enable_wakeup': 'false',
        }.items(),
        condition=IfCondition(debug),
    )

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/agent_process.launch.py')),
        launch_arguments={'camera_topic': '/image_raw'}.items(),
        condition=IfCondition(debug),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/tts_node.launch.py')),
        condition=IfCondition(debug),
    )

    # app nodes — all start with task_start=False, controlled by lm_app (Controller mode)
    app_cfg = {'task_start': task_start, 'start_app': True}
    apps = [
        ('llm_chat',           'llm_chat'),          # chat
        ('llm_control_move',   'llm_control_move',   {'interruption': interruption}),  # move control
        ('llm_visual_patrol', 'llm_visual_patrol'),                                  # line following
        ('vllm_track',         'vllm_color_track'),                                  # VLLM color tracking
        ('vllm_with_camera',   'vllm_with_camera'),                                    # camera VLLM
        ('llm_weather',        'llm_weather'),                                         # weather
    ]
    app_nodes = []
    for node_name, executable, *extra in apps:
        params = dict(app_cfg)
        if extra:
            params.update(extra[0])
        app_nodes.append(Node(
            package='large_models_examples', executable=executable, name=node_name,
            output='screen', parameters=[params],
        ))

    # app controller
    controller_node = Node(
        package='large_models_examples', executable='lm_app', name='lm_app', output='screen')

    # debug: chassis + camera + lidar (default on)
    debug_launches = []
    if debug.perform(context).lower() == 'true':
        controller_path = get_package_share_directory('controller')
        peripherals_path = get_package_share_directory('peripherals')
        debug_launches = [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(controller_path, 'launch/controller.launch.py'))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(peripherals_path, 'launch/depth_camera.launch.py'))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(peripherals_path, 'launch/lidar.launch.py'))),
        ]

    return [
        interruption_arg,
        debug_arg,
        vocal_detect_launch,
        agent_process_launch,
        tts_node_launch,
        *debug_launches,
        *app_nodes,
        controller_node,
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
