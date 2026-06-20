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


def generate_launch_description():
    declared_arguments = []
    for name, default_value, description in [
        ("can_iface", "can1", "SocketCAN interface for the real J1 motor"),
        ("real_joint", "Joint1", "Name of the real joint controlled over CAN"),
        ("motor_can_id", "1", "DM motor CAN ID"),
        ("master_id", "2", "DM feedback/master CAN ID"),
        ("mit_kp", "30.0", "MIT position gain"),
        ("mit_kd", "1.0", "MIT damping gain"),
        ("mit_t_ff", "0.0", "MIT feed-forward torque"),
        ("p_max", "3.141593", "MIT position limit"),
        ("v_max", "30.0", "MIT velocity limit"),
        ("t_max", "10.0", "MIT torque limit"),
    ]:
        declared_arguments.append(
            DeclareLaunchArgument(name, default_value=default_value, description=description)
        )

    env_var = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    arm_moveit_config_path = get_package_share_path("arm_moveit_config")

    xacro_mappings = {
        "can_iface": LaunchConfiguration("can_iface"),
        "real_joint": LaunchConfiguration("real_joint"),
        "motor_can_id": LaunchConfiguration("motor_can_id"),
        "master_id": LaunchConfiguration("master_id"),
        "mit_kp": LaunchConfiguration("mit_kp"),
        "mit_kd": LaunchConfiguration("mit_kd"),
        "mit_t_ff": LaunchConfiguration("mit_t_ff"),
        "p_max": LaunchConfiguration("p_max"),
        "v_max": LaunchConfiguration("v_max"),
        "t_max": LaunchConfiguration("t_max"),
    }

    robot_description_xml = Command(
        [
            "xacro ",
            os.path.join(arm_moveit_config_path, "config", "arm_description.urdf.xacro"),
            " can_iface:=",
            LaunchConfiguration("can_iface"),
            " real_joint:=",
            LaunchConfiguration("real_joint"),
            " motor_can_id:=",
            LaunchConfiguration("motor_can_id"),
            " master_id:=",
            LaunchConfiguration("master_id"),
            " mit_kp:=",
            LaunchConfiguration("mit_kp"),
            " mit_kd:=",
            LaunchConfiguration("mit_kd"),
            " mit_t_ff:=",
            LaunchConfiguration("mit_t_ff"),
            " p_max:=",
            LaunchConfiguration("p_max"),
            " v_max:=",
            LaunchConfiguration("v_max"),
            " t_max:=",
            LaunchConfiguration("t_max"),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_xml, value_type=str)
    }

    with open(os.path.join(arm_moveit_config_path, "config", "arm_description.srdf"), "r") as f:
        semantic_content = f.read()
    robot_description_semantic = {"robot_description_semantic": semantic_content}

    kinematics_yaml_path = os.path.join(arm_moveit_config_path, "config", "kinematics.yaml")
    with open(kinematics_yaml_path, "r") as f:
        kinematics_content = yaml.safe_load(f)
    kinematics_yaml = {"robot_description_kinematics": kinematics_content}

    moveit_controllers_path = os.path.join(arm_moveit_config_path, "config", "moveit_controllers.yaml")
    with open(moveit_controllers_path, "r") as f:
        moveit_controllers = yaml.safe_load(f)

    ros2_controllers_path = os.path.join(arm_moveit_config_path, "config", "ros2_controllers.yaml")

    ompl_planning_path = os.path.join(arm_moveit_config_path, "config", "ompl_planning.yaml")
    with open(ompl_planning_path, "r") as f:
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
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "100",
        ],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "100",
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

    rviz_config = os.path.join(arm_moveit_config_path, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[robot_description, robot_description_semantic, kinematics_yaml, {"use_sim_time": False}],
    )

    moveit_config_for_servo = (
        MoveItConfigsBuilder("arm_description", package_name="arm_moveit_config")
        .robot_description(file_path="config/arm_description.urdf.xacro", mappings=xacro_mappings)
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

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[
            {
                "deadzone": 0.1,
                "autorepeat_rate": 50.0,
            }
        ],
    )

    speed_params_path = os.path.join(get_package_share_directory("arm_script"), "config", "speed_params.yaml")
    speed_params = load_yaml(speed_params_path)
    if speed_params and "joy_servo_node_v2" in speed_params and "ros__parameters" in speed_params["joy_servo_node_v2"]:
        speed_params_dict = speed_params["joy_servo_node_v2"]["ros__parameters"]
    else:
        speed_params_dict = {}

    joy_servo_node = Node(
        package="arm_script",
        executable="joy_servo_node_v2",
        name="joy_servo_node_v2",
        parameters=[
            moveit_config_for_servo.to_dict(),
            servo_params,
            speed_params_dict,
        ],
        output="screen",
    )

    nodes_to_start = [
        env_var,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        move_group_node,
        rviz_node,
    ]

    spawn_arm_controller_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )
    spawn_servo_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[joy_node, joy_servo_node],
        )
    )

    nodes_to_start.append(spawn_arm_controller_event)
    nodes_to_start.append(spawn_servo_event)

    return LaunchDescription(declared_arguments + nodes_to_start)
