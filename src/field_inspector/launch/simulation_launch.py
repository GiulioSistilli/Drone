from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='field_inspector',
            executable='mujoco_sim_node',
            name='mujoco_sim_node',
            output='screen'
        ),
        Node(
            package='field_inspector',
            executable='auto_inspector_node',
            name='auto_inspector_node',
            output='screen'
        )
    ])
