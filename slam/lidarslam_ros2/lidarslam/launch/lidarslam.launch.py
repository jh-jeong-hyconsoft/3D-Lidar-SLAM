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

    mapping = launch_ros.actions.Node(
        package='scanmatcher',
        executable='scanmatcher_node',
        parameters=[
            main_param_dir
        ],
        output='screen'
        )

    tf = launch_ros.actions.Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0','0','0','0','0','0','1','base_link','velodyne']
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
            default_value='outdoor',
            description='Parameter profile: indoor | outdoor'),
        launch.actions.DeclareLaunchArgument(
            'main_param_dir',
            default_value=main_param_dir,
            description='Full path to main parameter file to load'),
        mapping,
        #tf,
        graphbasedslam,
        rviz,
            ])