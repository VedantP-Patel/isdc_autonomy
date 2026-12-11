from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='isdc_autonomy',
            executable='mock_drone',
            output='screen'
        ),
        Node(
            package='isdc_autonomy',
            executable='mission_controller',
            output='screen',
            parameters=[{
                'kp': 1.2,
                'max_speed': 1.5,
                'takeoff_alt': 2.0
            }]
        )
    ])
