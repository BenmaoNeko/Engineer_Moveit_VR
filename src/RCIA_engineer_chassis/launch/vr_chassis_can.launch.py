from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = PathJoinSubstitution([
        FindPackageShare("rcia_engineer_chassis"),
        "config",
        "vr_chassis_can.yaml",
    ])

    dry_run_arg = DeclareLaunchArgument(
        "dry_run",
        default_value="true",
        description="When true, compute commands but do not transmit CAN frames.",
    )

    can_interface_arg = DeclareLaunchArgument(
        "can_interface",
        default_value="can0",
        description="SocketCAN interface connected to the chassis CAN bus.",
    )

    node = Node(
        package="rcia_engineer_chassis",
        executable="vr_chassis_can_node",
        name="vr_chassis_can_node",
        output="screen",
        parameters=[
            config_file,
            {
                "dry_run": LaunchConfiguration("dry_run"),
                "can_interface": LaunchConfiguration("can_interface"),
            },
        ],
    )

    return LaunchDescription([dry_run_arg, can_interface_arg, node])
