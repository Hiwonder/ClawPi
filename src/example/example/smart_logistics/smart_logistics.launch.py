import os
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction,DeclareLaunchArgument
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch.actions import ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def launch_setup(context):
    os.environ.setdefault('need_compile', 'False')
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_pkg = get_package_share_directory('peripherals')
        example_pkg = get_package_share_directory('example')
    else:
        peripherals_pkg = '/home/ubuntu/ros2_ws/src/peripherals'
        example_pkg = '/home/ubuntu/ros2_ws/src/example'

    # USB camera
    usb_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_pkg, 'launch/usb_cam.launch.py')),
    )
    controller_pkg = get_package_share_directory('controller')
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_pkg, 'launch/controller.launch.py')),
    )

    line_follow_node = Node(
        package='example',
        executable='line_follow',
        output='screen',
    )

    web_video_server_launch = ExecuteProcess(
        cmd=['ros2', 'run', 'web_video_server', 'web_video_server'],
        output='screen'
    )


    color_pick_node = Node(
        package='example',
        executable='color_pick',
        output='screen',
    )

    smart_logistics_node = Node(
        package='example',
        executable='smart_logistics',
        output='screen',
    )


    use_tts = LaunchConfiguration('use_tts')
    use_tts_arg = DeclareLaunchArgument('use_tts', default_value='false')

    use_large_models_tts = LaunchConfiguration('use_large_models_tts')
    use_large_models_tts_arg = DeclareLaunchArgument('use_large_models_tts', default_value='false')

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/tts_node.launch.py')
        ),
        condition=IfCondition(use_large_models_tts)
    )

    claw_tts = Node(
        package='example',
        executable='claw_tts',
        name='claw_tts',
        output='screen',
        parameters=[
            {
                'use_large_models_tts': use_large_models_tts, 
            },
        ],
        condition=IfCondition(use_tts)
    )

    return [
        use_tts_arg,
        use_large_models_tts_arg,
        claw_tts,
        tts_node_launch,

        usb_cam_launch,
        controller_launch,
        web_video_server_launch,

        color_pick_node,
        line_follow_node,
        smart_logistics_node,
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
