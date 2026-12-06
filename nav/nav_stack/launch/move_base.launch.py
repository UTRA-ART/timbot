from launch import LaunchDescription

#used to define launch arguments that can be passed from the launch file or the console
from launch.actions import DeclareLaunchArgument

#gives value of the launch argument in any part of launch description
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression

#node class to launch ROS2 nodes
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#returns the share directory of the given package 
from ament_index_python.packages import get_package_share_directory
import os
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    #creates launch argument named use_sim_time
    #default value is true, meaning nodes will use simulation time from Gazebo
    use_sim_time_arg = DeclareLaunchArgument(
        'sim',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    use_sim_time = LaunchConfiguration('sim')

    # Optional config_file argument — allows the main launch orchestrator
    # to specify which nav2 params file to use (default: nav2_params.yaml)
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='nav2_params.yaml',
        description='Name of the nav2 config file in nav_stack/config/'
    )

    # log_level argument — controls verbosity (debug, info, warn, error)
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level: debug, info, warn, error'
    )
    log_level = LaunchConfiguration('log_level')

    use_map_arg = DeclareLaunchArgument(
        'use_map',
        default_value='true',
        description='false: nothing publishes /map (localization odometry or ground_truth)'
    )
    controller_odom_topic_arg = DeclareLaunchArgument(
        'controller_odom_topic',
        default_value='/odometry/global',
        description='Odometry topic for the custom navigation controller'
    )

    # Get package directory
    pkg_dir = get_package_share_directory('nav_stack')
    config_dir = os.path.join(pkg_dir, 'config')

    # Nav2 parameter file; without a /map, turn off the global costmap's static layer
    nav2_params_configured = RewrittenYaml(
        source_file=PathJoinSubstitution([FindPackageShare('nav_stack'), 'config', LaunchConfiguration('config_file')]),
        root_key='',
        param_rewrites={
            'global_costmap.global_costmap.ros__parameters.static_layer.enabled': LaunchConfiguration('use_map'),
        },
        convert_types=True)
    custom_controller_params = PathJoinSubstitution([
        FindPackageShare('nav_stack'), 'config', 'controller.yaml'
    ])

    #allow type conversion
    # nav2_params_configured = ParameterFile(
    #     RewrittenYaml(
    #         source_file=nav2_params,
    #         root_key='',
    #         param_rewrites={'use_sim_time': use_sim_time},
    #         convert_types=True),
    #     allow_substs=True
    # )

    # In Nav2, costmaps are integrated into planner_server and controller_server
    # There is no standalone 'costmap_server' executable
    
    # Behavior Tree XML file for navigation logic
    bt_xml = os.path.join(config_dir, 'navigate_to_pose_w_replanning_and_recovery_local_clear_only.xml')

    # Planner Server (global planner + global costmap)
    # Computes global paths from robot pose to goal pose
    # The global_costmap parameters are loaded from nav2_params.yaml
    planner_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_configured, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # Controller Server (local planner + local costmap)
    # Computes velocity commands (cmd_vel) to follow global path
    # The local_costmap parameters are loaded from nav2_params.yaml
    controller_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_params_configured, {'use_sim_time': use_sim_time}],
        # remappings=[('/cmd_vel', '/nav_vel')],
        remappings=[('/cmd_vel', '/cmd_vel_unused')],
        arguments=['--ros-args', '--log-level', log_level],
    )

    custom_controller_node = Node(
        package="nav_stack",
        executable="custom_nav_controller",
        name="custom_nav_controller",
        output="screen",
        parameters=[
            custom_controller_params,
            {
                'use_sim_time': use_sim_time,
                'odom_topic': LaunchConfiguration('controller_odom_topic'),
            },
        ],
    )

    
    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_params_configured, {'use_sim_time': use_sim_time}],
        remappings=[('/cmd_vel', '/cmd_vel_unused')],
        arguments=['--ros-args', '--log-level', log_level]
    )


    # Behavior Tree Navigator (replaces move_base)
    #runs behaviour tree xml file to coordinate navigation
    #navigation logic
    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            nav2_params_configured,
            {
                'use_sim_time': use_sim_time,
                'default_bt_xml_filename': bt_xml,
                'default_nav_to_pose_bt_xml': bt_xml,
            },
        ],
        arguments=['--ros-args', '--log-level', log_level]
    )

    # Lifecycle manager (brings all Nav2 nodes up)
    # Starts all nodes in correct order
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [
                'planner_server',
                'controller_server',
                'bt_navigator',
                'behavior_server'
            ]
        }],
        arguments=['--ros-args', '--log-level', log_level]
    )


    # LaunchDescription is a container for actions, collects nodes, launch arguments, etc.
    # Executes all actions in order
    return LaunchDescription([
        use_sim_time_arg,      # Declares launch argument for simulation time
        config_file_arg,       # Declares config file argument
        log_level_arg,         # Declares log_level argument
        use_map_arg,
        controller_odom_topic_arg,
        planner_node,         # Global planner (includes global costmap)
        controller_node,      # Local controller/planner (includes local costmap)
        custom_controller_node, # Custom Python path-following controller
        behavior_server_node, # Behavior server for recovery behaviors
        bt_navigator_node,    # Behavior tree navigator
        lifecycle_manager_node  # Lifecycle manager
    ])
