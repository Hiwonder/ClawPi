import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    os.environ.setdefault('need_compile', 'False')

    mode = LaunchConfiguration('mode')
    camera_topic = LaunchConfiguration('camera_topic')
    launch_logistics = LaunchConfiguration('launch_logistics')
    start_app = LaunchConfiguration('start_app')
    language = LaunchConfiguration('language')

    mode_arg = DeclareLaunchArgument('mode', default_value='1')
    camera_topic_arg = DeclareLaunchArgument('camera_topic', default_value='/image_raw')
    launch_logistics_arg = DeclareLaunchArgument('launch_logistics', default_value='true')
    start_app_arg = DeclareLaunchArgument('start_app', default_value='false')
    language_arg = DeclareLaunchArgument('language', default_value='Chinese')

    vocal_detect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/vocal_detect.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/agent_process.launch.py')),
        launch_arguments={'camera_topic': camera_topic}.items(),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/tts_node.launch.py')),
    )

    smart_logistics_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('example'), 'launch/smart_logistics.launch.py')),
        condition=IfCondition(launch_logistics),
    )

    function_calling_node = Node(
        package='large_models_examples',
        executable='smart_logistics_func_calling',
        output='screen',
        parameters=[{'start_app': start_app}],
    )

    return [
        mode_arg,
        camera_topic_arg,
        launch_logistics_arg,
        start_app_arg,
        language_arg,
        SetEnvironmentVariable('ASR_LANGUAGE', language),
        smart_logistics_launch,
        tts_node_launch,
        vocal_detect_launch,
        agent_process_launch,
        function_calling_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
