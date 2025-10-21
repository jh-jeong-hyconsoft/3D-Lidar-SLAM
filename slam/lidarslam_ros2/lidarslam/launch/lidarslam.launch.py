import os

import launch
import launch_ros.actions

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Select parameter profile by mode (indoor|outdoor), while allowing override via main_param_dir
    mode = launch.substitutions.LaunchConfiguration(
        'mode',
        default='outdoor')

    outdoor_param = os.path.join(
        get_package_share_directory('lidarslam'),
        'param',
        'lidarslam_outdoor.yaml')
    indoor_param = os.path.join(
        get_package_share_directory('lidarslam'),
        'param',
        'lidarslam_indoor.yaml')

    selected_param = launch.substitutions.PythonExpression([
        "'", outdoor_param, "' if '", mode, "' == 'outdoor' else '", indoor_param, "'"
    ])

    main_param_dir = launch.substitutions.LaunchConfiguration(
        'main_param_dir',
        default=selected_param)
    
    rviz_param_dir = launch.substitutions.LaunchConfiguration(
        'rviz_param_dir',
        default=os.path.join(
            get_package_share_directory('lidarslam'),
            'rviz',
            'mapping.rviz'))

    # Prior map parameters (optional, can be overridden via command line)
    use_prior_map = launch.substitutions.LaunchConfiguration('use_prior_map', default='false')
    initial_map_pcd_path = launch.substitutions.LaunchConfiguration('initial_map_pcd_path', default='/path/to/map.pcd')
    max_submaps_to_keep = launch.substitutions.LaunchConfiguration('max_submaps_to_keep', default='50')

    mapping = launch_ros.actions.Node(
        package='scanmatcher',
        executable='scanmatcher_node',
        parameters=[
            main_param_dir,
            {
                'use_prior_map': use_prior_map,
                'initial_map_pcd_path': initial_map_pcd_path,
                'max_submaps_to_keep': max_submaps_to_keep,
            }
        ],
        output='screen'
        )

    graphbasedslam = launch_ros.actions.Node(
        package='graph_based_slam',
        executable='graph_based_slam_node',
        parameters=[main_param_dir],
        output='screen'
        )
    
    rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_param_dir]
        )

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'mode',
            default_value='indoor',
            description='Parameter profile: indoor | outdoor'),
        launch.actions.DeclareLaunchArgument(
            'main_param_dir',
            default_value=main_param_dir,
            description='Full path to main parameter file to load'),
        launch.actions.DeclareLaunchArgument(
            'use_prior_map',
            default_value='false',
            description='Enable prior map loading for hybrid SLAM'),
        launch.actions.DeclareLaunchArgument(
            'initial_map_pcd_path',
            default_value='/path/to/map.pcd',
            description='Absolute path to initial map PCD file'),
        launch.actions.DeclareLaunchArgument(
            'max_submaps_to_keep',
            default_value='50',
            description='Maximum number of submaps to keep in memory (0=unlimited)'),
        mapping,
        graphbasedslam,
        rviz,
            ])