"""
Full CAN VR Servo Launch — Pico 4 VR controls the real 7-DOF arm.

Start pico4_pose_ros2.py separately before holding the VR trigger.
"""

import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory, get_package_share_path
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(file_path):
    try:
        with open(file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def _mirror_moveit_servo_namespace(params):
    """Mirror nested yaml Servo params to the dotted keys Servo actually reads."""
    scale = params.get("scale")
    if isinstance(scale, dict):
        for key in ("linear", "rotational", "joint"):
            if key in scale:
                params[f"moveit_servo.scale.{key}"] = scale[key]

    for key in (
        "command_in_type",
        "low_latency_mode",
        "publish_period",
        "publish_joint_positions",
        "publish_joint_velocities",
        "publish_joint_accelerations",
        "use_command_state_for_joint_servo",
        "smoothing_filter_plugin_name",
        "butterworth_filter_coeff",
        "override_velocity_scaling_factor",
        "check_collisions",
        "collision_check_rate",
        "self_collision_proximity_threshold",
        "scene_collision_proximity_threshold",
        "lower_singularity_threshold",
        "hard_stop_singularity_threshold",
        "leaving_singularity_threshold_multiplier",
        "incoming_command_timeout",
    ):
        if key in params:
            params[f"moveit_servo.{key}"] = params[key]


def generate_launch_description():
    env_var = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    declare_direct_trajectory = DeclareLaunchArgument(
        "direct_trajectory_output",
        default_value="false",
        description="true: vr_servo_node publishes smoothed JointTrajectory directly; "
                    "false: keep MoveIt Servo JointJog->Trajectory path.",
    )
    direct_trajectory_output = LaunchConfiguration("direct_trajectory_output")
    arm_moveit_config_path = get_package_share_path("arm_moveit_config")

    robot_description_xml = Command([
        "xacro ",
        os.path.join(arm_moveit_config_path, "config", "arm_description_full_can.urdf.xacro"),
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_xml, value_type=str)
    }

    with open(os.path.join(arm_moveit_config_path, "config", "arm_description.srdf"), "r") as f:
        semantic_content = f.read()
    robot_description_semantic = {"robot_description_semantic": semantic_content}

    with open(os.path.join(arm_moveit_config_path, "config", "kinematics.yaml"), "r") as f:
        kinematics_content = yaml.safe_load(f)
    kinematics_yaml = {"robot_description_kinematics": kinematics_content}

    with open(os.path.join(arm_moveit_config_path, "config", "moveit_controllers.yaml"), "r") as f:
        moveit_controllers = yaml.safe_load(f)

    ros2_controllers_path = os.path.join(arm_moveit_config_path, "config", "ros2_controllers.yaml")

    with open(os.path.join(arm_moveit_config_path, "config", "ompl_planning.yaml"), "r") as f:
        ompl_planning_yaml = yaml.safe_load(f)
    ompl_planning_content = {
        "planning_pipelines": ["ompl"],
        "ompl": ompl_planning_yaml,
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"use_sim_time": False}],
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            ros2_controllers_path,
            {"use_sim_time": False},
        ],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "100",
        ],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "100",
        ],
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            moveit_controllers,
            ompl_planning_content,
            {"publish_robot_description_semantic": True},
            {"use_sim_time": False},
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(arm_moveit_config_path, "config", "moveit.rviz")],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {"use_sim_time": False},
        ],
    )

    moveit_config_for_servo = (
        MoveItConfigsBuilder("arm_description", package_name="arm_moveit_config")
        .robot_description(file_path="config/arm_description_full_can.urdf.xacro")
        .to_moveit_configs()
    )

    servo_yaml_path = os.path.join(arm_moveit_config_path, "config", "servo_config.yaml")
    servo_yaml_content = load_yaml(servo_yaml_path)
    if servo_yaml_content and "moveit_servo" in servo_yaml_content and "ros__parameters" in servo_yaml_content["moveit_servo"]:
        servo_params = servo_yaml_content["moveit_servo"]["ros__parameters"]
    else:
        servo_params = {"move_group_name": "arm"}

    servo_params["move_group_name"] = "arm"
    servo_params["planning_frame"] = "base_link"
    servo_params["ee_frame_name"] = "planning_tip_link"
    servo_params["robot_link_command_frame"] = "base_link"
    servo_params["moveit_servo.move_group_name"] = "arm"
    servo_params["moveit_servo.planning_frame"] = "base_link"
    servo_params["moveit_servo.ee_frame_name"] = "planning_tip_link"
    servo_params["moveit_servo.robot_link_command_frame"] = "base_link"
    servo_params["cartesian_command_in_topic"] = "/delta_twist_cmds"
    servo_params["moveit_servo.cartesian_command_in_topic"] = "/delta_twist_cmds"
    servo_params["joint_command_in_topic"] = "/delta_joint_cmds"
    servo_params["moveit_servo.joint_command_in_topic"] = "/delta_joint_cmds"
    servo_params["command_out_topic"] = "/arm_controller/joint_trajectory"
    servo_params["moveit_servo.command_out_topic"] = "/arm_controller/joint_trajectory"
    servo_params["publish_joint_velocities"] = False
    servo_params["moveit_servo.publish_joint_velocities"] = False
    servo_params["use_command_state_for_joint_servo"] = True
    servo_params["moveit_servo.use_command_state_for_joint_servo"] = True
    _mirror_moveit_servo_namespace(servo_params)

    vr_speed_params_path = os.path.join(
        get_package_share_directory("arm_script"), "config", "vr_speed_params.yaml")
    vr_speed_params = load_yaml(vr_speed_params_path)
    if vr_speed_params and "vr_servo_node" in vr_speed_params and "ros__parameters" in vr_speed_params["vr_servo_node"]:
        vr_speed_params_dict = vr_speed_params["vr_servo_node"]["ros__parameters"]
    else:
        vr_speed_params_dict = {}
    vr_speed_params_dict["vr_redundancy.use_joint_servo_output"] = True
    vr_speed_params_dict["vr_redundancy.direct_trajectory_output"] = direct_trajectory_output

    vr_servo_node = Node(
        package="arm_script",
        executable="vr_servo_node",
        name="vr_servo_node",
        parameters=[
            moveit_config_for_servo.to_dict(),
            servo_params,
            vr_speed_params_dict,
        ],
        output="screen",
    )

    spawn_arm_controller_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    spawn_vr_servo_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[vr_servo_node],
        )
    )

    return LaunchDescription([
        env_var,
        declare_direct_trajectory,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        move_group_node,
        rviz_node,
        spawn_arm_controller_event,
        spawn_vr_servo_event,
    ])
