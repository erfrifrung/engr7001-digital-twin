#!/usr/bin/env python3
"""ENGR7001 v6 real-arm MoveIt launch replacing the 10 Hz joint_state_publisher with
the >= 100 Hz joint_state_relay and enabling report_type:=dev for 100 Hz F/T streaming."""
from __future__ import annotations

import os
from pathlib import Path
import yaml

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from uf_ros_lib.moveit_configs_builder import MoveItConfigsBuilder
from uf_ros_lib.uf_robot_utils import generate_ros2_control_params_temp_file

HERE = Path(__file__).resolve().parent


def launch_setup(context, *args, **kwargs):
    robot_ip = LaunchConfiguration('robot_ip')
    report_type = LaunchConfiguration('report_type')
    add_gripper = LaunchConfiguration('add_gripper')
    model1300 = LaunchConfiguration('model1300')
    show_rviz = LaunchConfiguration('show_rviz')
    target_hz = LaunchConfiguration('joint_state_hz').perform(context)

    dof = '6'
    robot_type = 'xarm'
    prefix = ''
    hw_ns = 'xarm'
    xarm_type = 'xarm6'
    add_grip_bool = add_gripper.perform(context) in ('True', 'true')

    ros2_control_params = generate_ros2_control_params_temp_file(
        os.path.join(get_package_share_directory('xarm_controller'), 'config', f'{xarm_type}_controllers.yaml'),
        prefix=prefix,
        add_gripper=add_grip_bool,
        add_bio_gripper=False,
        ros_namespace='',
        robot_type=robot_type,
    )

    moveit_config = MoveItConfigsBuilder(
        context=context,
        controllers_name='controllers',
        robot_ip=robot_ip,
        report_type=report_type,
        baud_checkset=True,
        default_gripper_baud=2000000,
        dof=dof,
        robot_type=robot_type,
        prefix=prefix,
        hw_ns=hw_ns,
        limited=True,
        effort_control=False,
        velocity_control=False,
        model1300=model1300,
        robot_sn='',
        attach_to='world',
        attach_xyz='"0 0 0"',
        attach_rpy='"0 0 0"',
        mesh_suffix='stl',
        kinematics_suffix='',
        ros2_control_plugin='uf_robot_hardware/UFRobotSystemHardware',
        ros2_control_params=ros2_control_params,
        add_gripper=add_gripper,
        add_vacuum_gripper=False,
        add_bio_gripper=False,
        add_realsense_d435i=False,
        add_d435i_links=True,
        add_other_geometry=False,
    ).to_moveit_configs()

    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('xarm_description'), 'launch', '_robot_description.launch.py'])
        ),
        launch_arguments={
            'robot_description': yaml.dump(moveit_config.robot_description),
        }.items(),
    )

    robot_moveit_common_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('xarm_moveit_config'), 'launch', '_robot_moveit_common2.launch.py'])
        ),
        launch_arguments={
            'prefix': prefix,
            'attach_to': 'world',
            'attach_xyz': '"0 0 0"',
            'attach_rpy': '"0 0 0"',
            'no_gui_ctrl': 'false',
            'show_rviz': show_rviz,
            'use_sim_time': 'false',
            'moveit_config_dump': yaml.dump(moveit_config.to_dict()),
        }.items(),
    )

    # High-rate relay replaces ROS 2's 10 Hz joint_state_publisher
    high_rate_relay = Node(
        package='rclpy',  # dummy ignored when executable is full path via cmd
        executable=str(HERE / 'joint_state_relay.py'),
        name='xarm_joint_state_relay',
        output='screen',
        arguments=['--mode', 'relay', '--target-hz', str(target_hz), '--no-retire-slow-jsp'],
    ) if False else None  # Use ExecuteProcess below for portable script invocation without package install

    from launch.actions import ExecuteProcess
    high_rate_relay = ExecuteProcess(
        cmd=['python3', str(HERE / 'joint_state_relay.py'),
             '--mode', 'relay', '--target-hz', str(target_hz), '--no-retire-slow-jsp'],
        output='screen',
    )

    ros2_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('xarm_controller'), 'launch', '_ros2_control.launch.py'])
        ),
        launch_arguments={
            'robot_description': yaml.dump(moveit_config.robot_description),
            'ros2_control_params': ros2_control_params,
        }.items(),
    )

    control_node = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[f'{prefix}{xarm_type}_traj_controller', '--controller-manager', '/controller_manager'],
    )

    return [
        robot_description_launch,
        robot_moveit_common_launch,
        high_rate_relay,
        ros2_control_launch,
        control_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.214'),
        DeclareLaunchArgument('report_type', default_value='dev',
                              description='dev enables ~100 Hz F/T + 145 Hz joint states'),
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('model1300', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='false'),
        DeclareLaunchArgument('joint_state_hz', default_value='100.0'),
        OpaqueFunction(function=launch_setup),
    ])
