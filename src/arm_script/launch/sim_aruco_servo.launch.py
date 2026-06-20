"""
ArUco 遥操作仿真 Launch 文件
- 使用 mock_components 模拟下位机（无需串口/CAN连接）
- RViz2 可视化
- MoveIt Servo 实时控制
- ArUco 节点通过 /aruco_teleop/delta_twist_cmds 发送遥操作指令

用法: ros2 launch arm_script sim_aruco_servo.launch.py
注意: ArUco 相机节点需要单独在另一个终端启动:
      ros2 run aruco_teleop aruco_teleop_node
"""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_path
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(file_path):
    try:
        with open(file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():

    arm_moveit_config_path = get_package_share_path('arm_moveit_config')

    # =========================================================
    # 1. Robot Description - 使用 FAKE 硬件 URDF
    # =========================================================
    robot_description_xml = Command([
        'xacro ',
        os.path.join(arm_moveit_config_path, 'config', 'arm_description_fake.urdf.xacro'),
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_xml, value_type=str)
    }

    # 2. SRDF
    with open(os.path.join(arm_moveit_config_path, 'config', 'arm_description.srdf'), 'r') as f:
        semantic_content = f.read()
    robot_description_semantic = {'robot_description_semantic': semantic_content}

    # 3. Kinematics
    kinematics_yaml_path = os.path.join(arm_moveit_config_path, 'config', 'kinematics.yaml')
    with open(kinematics_yaml_path, 'r') as f:
        kinematics_content = yaml.safe_load(f)
    kinematics_yaml = {'robot_description_kinematics': kinematics_content}

    # 4. MoveIt Controllers
    moveit_controllers_path = os.path.join(arm_moveit_config_path, 'config', 'moveit_controllers.yaml')
    with open(moveit_controllers_path, 'r') as f:
        moveit_controllers = yaml.safe_load(f)

    # 5. ROS2 Controllers
    ros2_controllers_path = os.path.join(arm_moveit_config_path, 'config', 'ros2_controllers.yaml')

    # 6. OMPL Planning
    ompl_planning_path = os.path.join(arm_moveit_config_path, 'config', 'ompl_planning.yaml')
    with open(ompl_planning_path, 'r') as f:
        ompl_planning_yaml = yaml.safe_load(f)

    ompl_planning_content = {
        'planning_pipelines': ['ompl'],
        'ompl': ompl_planning_yaml
    }

    # =========================================================
    # Nodes
    # =========================================================

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description, {'use_sim_time': False}]
    )

    # Controller Manager (使用 mock 硬件，无需串口)
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            robot_description,
            ros2_controllers_path,
            {'use_sim_time': False}
        ],
        output='both',
    )

    # Joint State Broadcaster Spawner
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '100'],
    )

    # Arm Controller Spawner
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '100'],
    )

    # Move Group Node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            moveit_controllers,
            ompl_planning_content,
            {'publish_robot_description_semantic': True},
            {'use_sim_time': False},
        ],
    )

    # RViz Node
    rviz_config = os.path.join(arm_moveit_config_path, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[robot_description, robot_description_semantic, kinematics_yaml, {'use_sim_time': False}],
    )

    # =========================================================
    # MoveIt Servo - ArUco Teleop Bridge
    # =========================================================
    moveit_config_for_servo = MoveItConfigsBuilder("arm", package_name="arm_moveit_config") \
        .robot_description(file_path="config/arm_description_fake.urdf.xacro") \
        .to_moveit_configs()

    servo_yaml_path = os.path.join(arm_moveit_config_path, "config", "servo_config.yaml")
    servo_yaml_content = load_yaml(servo_yaml_path)
    if servo_yaml_content and 'moveit_servo' in servo_yaml_content and 'ros__parameters' in servo_yaml_content['moveit_servo']:
        servo_params = servo_yaml_content['moveit_servo']['ros__parameters']
    else:
        servo_params = {"move_group_name": "arm"}

    # Force correct parameters
    servo_params['move_group_name'] = 'arm'
    servo_params['planning_frame'] = 'base_link'
    servo_params['ee_frame_name'] = 'planning_tip_link'
    servo_params['robot_link_command_frame'] = 'base_link'
    servo_params['moveit_servo.move_group_name'] = 'arm'
    servo_params['moveit_servo.planning_frame'] = 'base_link'
    servo_params['moveit_servo.ee_frame_name'] = 'planning_tip_link'
    servo_params['moveit_servo.robot_link_command_frame'] = 'base_link'
    # Servo 使用自己的内部话题, bridge 中继转发
    servo_params['cartesian_command_in_topic'] = '~/delta_twist_cmds'
    servo_params['moveit_servo.cartesian_command_in_topic'] = '~/delta_twist_cmds'
    servo_params['joint_command_in_topic'] = '~/delta_joint_cmds'
    servo_params['moveit_servo.joint_command_in_topic'] = '~/delta_joint_cmds'
    servo_params['command_out_topic'] = '/arm_controller/joint_trajectory'
    servo_params['moveit_servo.command_out_topic'] = '/arm_controller/joint_trajectory'
    # 速度模式 — ArUco 发送的是实际速度值 (m/s, rad/s)，不是 [-1,1] 无量纲值
    servo_params['command_in_type'] = 'speed_units'
    servo_params['moveit_servo.command_in_type'] = 'speed_units'

    # ArUco Teleop Bridge (内嵌 MoveIt Servo)
    aruco_servo_bridge = Node(
        package='arm_script',
        executable='aruco_servo_bridge',
        name='aruco_servo_bridge',
        parameters=[
            moveit_config_for_servo.to_dict(),
            servo_params,
        ],
        output="screen",
    )

    # =========================================================
    # 启动顺序编排
    # =========================================================
    nodes_to_start = [
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        move_group_node,
        rviz_node,
    ]

    # 1. joint_state_broadcaster 完成后 → spawn arm_controller
    spawn_arm_controller_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner]
        )
    )

    # 2. arm_controller 完成后 → 启动 aruco_servo_bridge
    spawn_servo_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[aruco_servo_bridge]
        )
    )

    nodes_to_start.append(spawn_arm_controller_event)
    nodes_to_start.append(spawn_servo_event)

    return LaunchDescription(nodes_to_start)
