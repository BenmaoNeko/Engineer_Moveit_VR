"""
VR Servo Launch — Pico 4 VR 手柄控制机械臂

启动顺序:
  1. robot_state_publisher + ros2_control_node + move_group + rviz
  2. joint_state_broadcaster → arm_controller
  3. arm_controller ready → vr_servo_node

注意: pico4_pose_ros2.py 需要单独启动 (它是独立的 UDP 接收进程):
  python3 pico4/pico4_pose_ros2.py
"""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_path, get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(file_path):
    try:
        with open(file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def _mirror_moveit_servo_namespace(params):
    """Mirror nested yaml Servo params to the dotted keys Servo actually reads."""
    scale = params.get('scale')
    if isinstance(scale, dict):
        for key in ('linear', 'rotational', 'joint'):
            if key in scale:
                params[f'moveit_servo.scale.{key}'] = scale[key]

    for key in (
        'command_in_type',
        'low_latency_mode',
        'publish_period',
        'publish_joint_positions',
        'publish_joint_velocities',
        'publish_joint_accelerations',
        'smoothing_filter_plugin_name',
        'butterworth_filter_coeff',
        'override_velocity_scaling_factor',
        'check_collisions',
        'collision_check_rate',
        'self_collision_proximity_threshold',
        'scene_collision_proximity_threshold',
        'lower_singularity_threshold',
        'hard_stop_singularity_threshold',
        'leaving_singularity_threshold_multiplier',
        'incoming_command_timeout',
    ):
        if key in params:
            params[f'moveit_servo.{key}'] = params[key]


def generate_launch_description():
    # Set environment variable
    env_var = SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1')

    # Paths
    arm_moveit_config_path = get_package_share_path('arm_moveit_config')

    # 1. Robot Description (URDF)
    robot_description_xml = Command([
        'xacro ',
        os.path.join(arm_moveit_config_path, 'config', 'arm_description.urdf.xacro'),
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

    # =============================================
    # Nodes
    # =============================================

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description, {'use_sim_time': False}]
    )

    # Controller Manager (ros2_control_node)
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
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '100'],
    )

    # Arm Controller Spawner
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '100'],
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

    # Rviz Node
    rviz_config = os.path.join(arm_moveit_config_path, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[robot_description, robot_description_semantic, kinematics_yaml,
                    {'use_sim_time': False}],
    )

    # =============================================
    # Servo Params
    # =============================================
    moveit_config_for_servo = MoveItConfigsBuilder("arm", package_name="arm_moveit_config")\
        .robot_description(file_path="config/arm_description.urdf.xacro")\
        .to_moveit_configs()

    servo_yaml_path = os.path.join(
        arm_moveit_config_path, "config", "servo_config.yaml")

    servo_yaml_content = load_yaml(servo_yaml_path)
    if servo_yaml_content and 'moveit_servo' in servo_yaml_content \
            and 'ros__parameters' in servo_yaml_content['moveit_servo']:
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

    # Override topics to use absolute names
    servo_params['cartesian_command_in_topic'] = '/delta_twist_cmds'
    servo_params['moveit_servo.cartesian_command_in_topic'] = '/delta_twist_cmds'
    servo_params['joint_command_in_topic'] = '/delta_joint_cmds'
    servo_params['moveit_servo.joint_command_in_topic'] = '/delta_joint_cmds'
    servo_params['command_out_topic'] = '/arm_controller/joint_trajectory'
    servo_params['moveit_servo.command_out_topic'] = '/arm_controller/joint_trajectory'
    _mirror_moveit_servo_namespace(servo_params)

    # =============================================
    # VR Speed Params
    # =============================================
    vr_speed_params_path = os.path.join(
        get_package_share_directory('arm_script'), 'config', 'vr_speed_params.yaml')
    vr_speed_params = load_yaml(vr_speed_params_path)
    if vr_speed_params and 'vr_servo_node' in vr_speed_params \
            and 'ros__parameters' in vr_speed_params['vr_servo_node']:
        vr_speed_params_dict = vr_speed_params['vr_servo_node']['ros__parameters']
    else:
        vr_speed_params_dict = {}

    # =============================================
    # VR Servo Node
    # =============================================
    vr_servo_node = Node(
        package='arm_script',
        executable='vr_servo_node',
        name='vr_servo_node',
        parameters=[
            moveit_config_for_servo.to_dict(),
            servo_params,
            vr_speed_params_dict,
        ],
        output="screen",
    )

    # =============================================
    # Sequencing
    # =============================================
    nodes_to_start = [
        env_var,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        move_group_node,
        rviz_node,
    ]

    # 1. After joint_state_broadcaster → spawn arm_controller
    spawn_arm_controller_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner]
        )
    )

    # 2. After arm_controller → start vr_servo_node
    spawn_vr_servo_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[vr_servo_node]
        )
    )

    nodes_to_start.append(spawn_arm_controller_event)
    nodes_to_start.append(spawn_vr_servo_event)

    return LaunchDescription(nodes_to_start)
