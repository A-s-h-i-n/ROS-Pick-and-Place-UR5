from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='vision_sorting_system',
            executable='camera_detector',
            name='camera_detector',
            output='screen'
        ),
        Node(
            package='vision_sorting_system',
            executable='arm_controller',
            name='arm_controller',
            output='screen'
        ),
        Node(
            package='vision_sorting_system',
            executable='coordinator',
            name='coordinator',
            output='screen'
        ),
        Node(
            package='vision_sorting_system',
            executable='classifier_node',
            name='object_classifier',
            output='screen'
        ),
    ])
