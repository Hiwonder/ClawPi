import os
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction,ExecuteProcess,TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def launch_setup(context):
    os.environ.setdefault('need_compile', 'False')
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_pkg = get_package_share_directory('peripherals')
    else:
        peripherals_pkg = '/home/ubuntu/ros2_ws/src/peripherals'

    # USB camera
    usb_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_pkg, 'launch/usb_cam.launch.py')),
    )

    # main controller (ros_robot_controller + servo_controller + mecanum)
    controller_pkg = get_package_share_directory('controller')
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_pkg, 'launch/controller.launch.py')),
    )

    # line follower (default off, started by orchestrator)
    line_follower_node = Node(
        package='example',
        executable='line_follow',
        output='screen',
    )

    # color track pick (default off, started by orchestrator)
    color_track_pick_node = Node(
        package='example',
        executable='color_track_pick',
        output='screen',
        parameters=[{'display': False}],
    )

    # orchestrator
    line_follow_transport_node = Node(
        package='example',
        executable='line_follow_transport',
        output='screen',
    )


    #  web_video_server 
    web_video_server_launch = ExecuteProcess(
        cmd=['ros2', 'run', 'web_video_server', 'web_video_server'],
        output='screen'
    )
  
    return [
        usb_cam_launch,
        controller_launch,
        web_video_server_launch,
        line_follower_node,
        color_track_pick_node,
        line_follow_transport_node,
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
