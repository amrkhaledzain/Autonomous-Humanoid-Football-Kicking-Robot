"""RViz-only preview, with a slider for the existing movable joint."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('final_humanoid'))
    description = (share / 'urdf' / 'final_humanoid.urdf').read_text()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz' / 'humanoid.rviz')], output='screen'),
    ])
