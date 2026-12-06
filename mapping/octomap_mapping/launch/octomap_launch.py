from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():

    config_file = PathJoinSubstitution([
        FindPackageShare('octomap_mapping'),
        'config',
        'octomap.yaml'
    ])

    octomap_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[config_file],
        remappings=[
            ('cloud_in', '/octomap/points')
        ]
    )

    return LaunchDescription([
        octomap_node
    ])
