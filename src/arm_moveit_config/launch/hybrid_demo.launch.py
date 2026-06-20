from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def _build_moveit_config():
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

    return (
        MoveItConfigsBuilder("arm_description", package_name="arm_moveit_config")
        .robot_description(
            file_path="config/arm_description.urdf.xacro",
            mappings=xacro_mappings,
        )
        .to_moveit_configs()
    )


def generate_launch_description():
    moveit_config = _build_moveit_config()
    ld = LaunchDescription()

    for name, default_value, description in [
        ("db", "false", "By default, we do not start a database (it can be large)"),
        ("use_rviz", "true", ""),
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
        ld.add_action(DeclareLaunchArgument(name, default_value=default_value, description=description))

    virtual_joints_launch = moveit_config.package_path / "launch/static_virtual_joint_tfs.launch.py"
    if virtual_joints_launch.exists():
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(virtual_joints_launch)),
            )
        )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_config.package_path / "launch/rsp.launch.py")),
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_config.package_path / "launch/move_group.launch.py")),
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_config.package_path / "launch/moveit_rviz.launch.py")),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_config.package_path / "launch/warehouse_db.launch.py")),
            condition=IfCondition(LaunchConfiguration("db")),
        )
    )

    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),
            ],
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_config.package_path / "launch/spawn_controllers.launch.py")),
        )
    )

    return ld
