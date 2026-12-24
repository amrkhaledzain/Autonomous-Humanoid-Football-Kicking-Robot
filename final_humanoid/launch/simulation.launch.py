"""Gazebo (Harmonic), RViz, IK and FK. The base is held fixed in the air."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'final_humanoid'


def build_description(share, height):
    robot = ET.parse(share / 'urdf' / 'final_humanoid.urdf').getroot()
    for mesh in robot.iter('mesh'):
        relative = mesh.get('filename').removeprefix('package://' + PACKAGE + '/')
        mesh.set('filename', (share / relative).resolve().as_uri())

    # replace base_footprint with a fixed joint to the world, so the legs can move freely
    for element in list(robot):
        if element.get('name') in ('base_footprint', 'base_footprint_joint'):
            robot.remove(element)
    ET.SubElement(robot, 'link', name='world')
    fix = ET.SubElement(robot, 'joint', name='world_joint', type='fixed')
    ET.SubElement(fix, 'origin', xyz=f'0 0 {height}', rpy='0 0 0')
    ET.SubElement(fix, 'parent', link='world')
    ET.SubElement(fix, 'child', link='base_link')

    gazebo = ET.SubElement(robot, 'gazebo')
    states = ET.SubElement(gazebo, 'plugin', name='gz::sim::systems::JointStatePublisher',
                           filename='gz-sim-joint-state-publisher-system')
    ET.SubElement(states, 'topic').text = '/humanoid/joint_states'
    for joint in robot.findall('joint'):
        if joint.get('type') == 'fixed':
            continue
        name = joint.get('name')
        plugin = ET.SubElement(gazebo, 'plugin', name='gz::sim::systems::JointPositionController',
                               filename='gz-sim-joint-position-controller-system')
        ET.SubElement(plugin, 'joint_name').text = name
        ET.SubElement(plugin, 'topic').text = f'/sim/{name}'
        ET.SubElement(plugin, 'use_velocity_commands').text = 'true'
        ET.SubElement(plugin, 'cmd_max').text = '4.0'      # rad/s, about 230 deg/s; match your real servos
    return ET.tostring(robot, encoding='unicode')


def setup(context):
    share = Path(get_package_share_directory(PACKAGE))
    description = build_description(share, LaunchConfiguration('height').perform(context))
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    world = share / 'worlds' / 'humanoid.sdf'
    gz_launch = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
    resource = str(share.parent)
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resource += os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH']
    sim_time = {'use_sim_time': True}
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={'gz_args': ('-r ' if gui else '-s -r ') + str(world)}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)},
                         sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'humanoid_world', '-topic', '/robot_description',
                        '-name', PACKAGE]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': str(share / 'config' / 'bridge.yaml')}]),
        Node(package='simple_ik', executable='ik_node', output='screen',
             parameters=[{'publish_joint_states': False}]),
        Node(package='simple_ik', executable='fk_node', output='screen'),
        Node(package='simple_ik', executable='walk_node', output='screen',
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration('walk'))),
        Node(package=PACKAGE, executable='servo_to_sim.py', output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz' / 'humanoid.rviz')], parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('walk', default_value='true', description='cmd_vel walking'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('height', default_value='0.35', description='base height, m'),
        OpaqueFunction(function=setup),
    ])
