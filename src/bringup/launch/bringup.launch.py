import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False').strip().lower() == 'true'
    if compiled:
        controller_package_path = get_package_share_directory('controller')
        app_package_path = get_package_share_directory('app')
        example_package_path = get_package_share_directory('example')
        large_models_package_path = get_package_share_directory('large_models')
        large_models_examples_package_path = get_package_share_directory('large_models_examples')
        lcd_display_package_path = get_package_share_directory('lcd_display_pkg')
        peripherals_package_path = get_package_share_directory('peripherals')
        arm_hand_control_launch_path = os.path.join(
            example_package_path, 'launch/arm_hand_control.launch.py')
        body_control_launch_path = os.path.join(
            example_package_path, 'launch/body_control.launch.py')
        face_track_launch_path = os.path.join(
            example_package_path, 'launch/face_track_node.launch.py')
        color_track_pick_launch_path = os.path.join(
            example_package_path, 'launch/color_track_pick.launch.py')
        llm_agent_progress_launch_path = os.path.join(
            large_models_examples_package_path,
            'large_models_examples/function_calling/llm_agent_progress.launch.py')
    else:
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        app_package_path = '/home/ubuntu/ros2_ws/src/app'
        example_package_path = '/home/ubuntu/ros2_ws/src/example'
        large_models_package_path = '/home/ubuntu/ros2_ws/src/large_models/large_models'
        large_models_examples_package_path = '/home/ubuntu/ros2_ws/src/large_models_examples'
        lcd_display_package_path = '/home/ubuntu/ros2_ws/src/lcd_display_pkg'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        arm_hand_control_launch_path = os.path.join(
            example_package_path, 'example/arm_control/arm_hand_control.launch.py')
        body_control_launch_path = os.path.join(
            example_package_path, 'example/body_control/body_control.launch.py')
        face_track_launch_path = os.path.join(
            example_package_path, 'example/face_track/face_track_node.launch.py')
        color_track_pick_launch_path = os.path.join(
            example_package_path, 'example/color_track_pick/color_track_pick.launch.py')
        llm_agent_progress_launch_path = os.path.join(
            large_models_examples_package_path,
            'large_models_examples/function_calling/llm_agent_progress.launch.py')

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
    )
    
    depth_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/depth_camera.launch.py')),
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/lidar.launch.py')),
    )

    rosbridge_websocket_launch = ExecuteProcess(
            cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
            output='screen'
    )

    web_video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
    )

    gameplay_command_server_node = Node(
        package='lcd_display_pkg',
        executable='gameplay_command_server',
        output='screen',
    )

    start_app_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/start_app.launch.py')),
    )

    init_pose_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(controller_package_path, 'launch/init_pose.launch.py')),
        launch_arguments={
            'namespace': '',  
            'use_namespace': 'false',
            'action_name': 'init',
        }.items(),
    )

    joystick_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(peripherals_package_path, 'launch/joystick_control.launch.py')),
    )

    arm_hand_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(arm_hand_control_launch_path),
        launch_arguments={
            'debug': 'false',
            'enable_display': 'false',
        }.items(),
    )

    body_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(body_control_launch_path),
        launch_arguments={
            'debug': 'false',
            'enable_display': 'false',
        }.items(),
    )

    face_track_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(face_track_launch_path),
        launch_arguments={
            'debug': 'false',
            'enable_display': 'false',
        }.items(),
    )

    color_track_pick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(color_track_pick_launch_path),
        launch_arguments={
            'debug': 'false',
            'enable_display': 'false',
        }.items(),
    )

    image_to_lcd_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lcd_display_package_path, 'launch/image_to_lcd.launch.py')),
        launch_arguments={
            'start': 'true',
            'image_topic': '/image_result/compressed',
            'image_type': 'compressed',
            'send_fps': '60.0',
            'jpeg_quality': '60',
            'fit_mode': 'cover',
            'stale_timeout': '5.0',
            'return_to_functions_on_exit': 'true',
        }.items(),
    )


    emotion_to_lcd_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lcd_display_package_path, 'launch/emotion_to_lcd.launch.py')),
    )

    llm_agent_progress_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(llm_agent_progress_launch_path),
        launch_arguments={
            'debug': 'false',
            'enable_display': 'false',
        }.items(),
    )

    vocal_detect_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_package_path, 'launch/vocal_detect.launch.py')),
        launch_arguments={
            'mode': '1',
            'enable_wakeup': 'false',
        }.items(), 
    )

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_package_path, 'launch/agent_process.launch.py')),
        launch_arguments={'camera_topic': '/image_raw'}.items(),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_package_path, 'launch/tts_node.launch.py')),
    )

    startup_check_node = Node(
        package='bringup',
        executable='startup_check',
        output='screen',
    )

    lm_app_launch = TimerAction(
        period=30.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    large_models_examples_package_path,
                    'large_models_examples', 'large_model_app_control',
                    'large_model_app_control.launch.py')),
            launch_arguments={'debug': 'false'}.items(),
        )],
    )

    return [
            startup_check_node,
            controller_launch,
            depth_camera_launch,
            lidar_launch,
            rosbridge_websocket_launch,
            web_video_server_node,
            gameplay_command_server_node,
            start_app_launch,
            joystick_control_launch,
            init_pose_launch,
            # lm_app_launch,
            arm_hand_control_launch,
            body_control_launch,
            face_track_launch,
            color_track_pick_launch,
            vocal_detect_launch,
            agent_process_launch,
            tts_node_launch,
            llm_agent_progress_launch,
            image_to_lcd_launch,
            emotion_to_lcd_launch,
            ]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    # 创建一个LaunchDescription对象(create a LaunchDescription object)
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
