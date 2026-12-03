from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_arg = DeclareLaunchArgument(
        'sim',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level: debug, info, warn, error',
    )
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='depth_detection.yaml',
        description='Name of the depth detection config file in depth_detection/config/',
    )
    ramp_seg_using_lidar_arg = DeclareLaunchArgument(
        'ramp_seg_using_lidar',
        default_value='false',
        description='If true, /ramp_seg is published by the lidar filter; if false, by this node',
    )
    use_ransac_ramp_detector_arg = DeclareLaunchArgument(
        'use_ransac_ramp_detector',
        default_value='true',
        description='Use the RANSAC ramp detector instead of the legacy elevation-grid detector',
    )
    ramp_detector_use_lidar_arg = DeclareLaunchArgument(
        'ramp_detector_use_lidar',
        default_value='false',
        description='Reserved for future LiDAR input support; currently not implemented',
    )
    ramp_detector_use_lane_detection_arg = DeclareLaunchArgument(
        'ramp_detector_use_lane_detection',
        default_value='false',
        description='Reserved for future lane-restricted ramp detection; currently not implemented',
    )
    ransac_input_frame_arg = DeclareLaunchArgument(
        'ransac_input_frame',
        default_value='optical',
        description='RANSAC input coordinates: optical, camera_link, or level',
    )
    ransac_min_width_arg = DeclareLaunchArgument(
        'ransac_min_width',
        default_value='2.7',
        description='Minimum accepted ramp width in metres',
    )
    ransac_max_length_arg = DeclareLaunchArgument(
        'ransac_max_length',
        default_value='2.84',
        description='Maximum accepted visible ramp length in metres',
    )
    ransac_max_rise_arg = DeclareLaunchArgument(
        'ransac_max_rise',
        default_value='0.385',
        description='Maximum accepted visible ramp rise in metres',
    )
    ransac_ground_x_max_arg = DeclareLaunchArgument(
        'ransac_ground_x_max',
        default_value='2.0',
        description='Furthest forward distance used to estimate the near-field ground',
    )

    params_file = PathJoinSubstitution([
        FindPackageShare('depth_detection'),
        'config',
        LaunchConfiguration('config_file'),
    ])

    depth_node = Node(
        package='depth_detection',
        executable='pointcloud_filter_from_rviz.py',
        name='pointcloud_rviz_filter',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': LaunchConfiguration('sim'),
                'ramp_seg_using_lidar': LaunchConfiguration('ramp_seg_using_lidar'),
                'use_ransac_ramp_detector': LaunchConfiguration('use_ransac_ramp_detector'),
                'ramp_detector_use_lidar': LaunchConfiguration('ramp_detector_use_lidar'),
                'ramp_detector_use_lane_detection': LaunchConfiguration(
                    'ramp_detector_use_lane_detection'
                ),
                'ransac_input_frame': LaunchConfiguration('ransac_input_frame'),
                'ransac_min_width': ParameterValue(
                    LaunchConfiguration('ransac_min_width'), value_type=float
                ),
                'ransac_max_length': ParameterValue(
                    LaunchConfiguration('ransac_max_length'), value_type=float
                ),
                'ransac_max_rise': ParameterValue(
                    LaunchConfiguration('ransac_max_rise'), value_type=float
                ),
                'ransac_ground_x_max': ParameterValue(
                    LaunchConfiguration('ransac_ground_x_max'), value_type=float
                ),
            },
        ],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    return LaunchDescription([
        sim_arg,
        log_level_arg,
        config_file_arg,
        ramp_seg_using_lidar_arg,
        use_ransac_ramp_detector_arg,
        ramp_detector_use_lidar_arg,
        ramp_detector_use_lane_detection_arg,
        ransac_input_frame_arg,
        ransac_min_width_arg,
        ransac_max_length_arg,
        ransac_max_rise_arg,
        ransac_ground_x_max_arg,
        depth_node,
    ])
