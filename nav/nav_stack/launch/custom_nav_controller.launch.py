from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controller = Node(
        package="nav_stack",
        executable="custom_nav_controller",
        name="custom_nav_controller",
        output="screen",
        parameters=[
            PathJoinSubstitution([
                FindPackageShare("nav_stack"), "config", "controller.yaml"
            ])
        ],
    )

    return LaunchDescription([controller])
