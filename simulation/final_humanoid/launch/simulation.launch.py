"""Start the humanoid, Gazebo, robot_state_publisher and RViz together."""
import os
from pathlib import Path
import shlex
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'final_humanoid'
JOINT = 'ankle2_R_joint'


def setup(context):
    share = Path(get_package_share_directory(PACKAGE))
    backend = LaunchConfiguration('gazebo_backend').perform(context)
    if backend == 'auto':
        backend = 'classic' if os.environ.get('ROS_DISTRO') == 'humble' else 'gz'
    if backend not in ('classic', 'gz'):
        raise RuntimeError('gazebo_backend must be auto, classic or gz')

    # Both RViz and Gazebo get the same robot description. Absolute file URIs
    # avoid simulator-specific resolution of package:// mesh paths.
    robot = ET.parse(share / 'urdf' / 'final_humanoid.urdf').getroot()
    for mesh in robot.iter('mesh'):
        relative = mesh.get('filename').removeprefix('package://' + PACKAGE + '/')
        mesh.set('filename', (share / relative).resolve().as_uri())
    gazebo = ET.SubElement(robot, 'gazebo')
    if backend == 'classic':
        plugin = ET.SubElement(gazebo, 'plugin', name='joint_state_publisher',
                               filename='libgazebo_ros_joint_state_publisher.so')
        ros = ET.SubElement(plugin, 'ros')
        ET.SubElement(ros, 'remapping').text = '~/out:=/joint_states'
        ET.SubElement(plugin, 'update_rate').text = '50'
    else:
        plugin = ET.SubElement(gazebo, 'plugin', name='gz::sim::systems::JointStatePublisher',
                               filename='gz-sim-joint-state-publisher-system')
        ET.SubElement(plugin, 'topic').text = '/humanoid/joint_states'
    ET.SubElement(plugin, 'joint_name').text = JOINT
    description = ET.tostring(robot, encoding='unicode')

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[{'robot_description': ParameterValue(description, value_type=str),
                                            'use_sim_time': True}])
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', str(share / 'rviz' / 'humanoid.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))
    z = LaunchConfiguration('spawn_z')
    if backend == 'classic':
        gazebo_share = Path(get_package_share_directory('gazebo_ros'))
        start = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
                                         launch_arguments={'gui': LaunchConfiguration('gui')}.items())
        spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                     arguments=['-topic', '/robot_description', '-entity', 'final_humanoid', '-z', z])
        return [rsp, start, spawn, rviz]

    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    world = shlex.quote(str(share / 'worlds' / 'humanoid.sdf'))
    start = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
                                     launch_arguments={'gz_args': ('-r -v 3 ' if gui else '-s -r -v 3 ') + world}.items())
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'humanoid_world', '-topic', '/robot_description', '-name', 'final_humanoid', '-z', z])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': str(share / 'config' / 'bridge.yaml')}])
    resource = str(share.parent) + (os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH'] if os.environ.get('GZ_SIM_RESOURCE_PATH') else '')
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource), rsp, start, bridge, spawn, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gazebo_backend', default_value='auto', description='auto, classic (Humble) or gz (Jazzy/Harmonic)'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Show RViz2'),
        DeclareLaunchArgument('spawn_z', default_value='0.31', description='Base spawn height in metres'),
        OpaqueFunction(function=setup),
    ])
