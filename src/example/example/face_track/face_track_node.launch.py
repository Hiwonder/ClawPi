import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    image_topic = LaunchConfiguration('image_topic')
    enable_display = LaunchConfiguration('enable_display')
    debug = LaunchConfiguration('debug')

    image_topic_arg = DeclareLaunchArgument('image_topic', default_value='/image_raw')
    enable_display_arg = DeclareLaunchArgument(
        'enable_display', default_value='true')
    debug_arg = DeclareLaunchArgument('debug', default_value='true')

    depth_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/depth_camera.launch.py')),
        condition=IfCondition(debug),
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(debug),
    )

    face_track_node = Node(
        package='example',
        executable='face_track',
        output='screen',
        parameters=[{
            'image_topic': image_topic,
            'enable_display': enable_display,
            'debug': debug,
        }],
    )

    return [
        image_topic_arg,
        enable_display_arg,
        debug_arg,
        controller_launch,
        depth_camera_launch,
        face_track_node,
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
