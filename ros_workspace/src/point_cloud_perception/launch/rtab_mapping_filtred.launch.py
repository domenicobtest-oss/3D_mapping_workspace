import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('navigation_tb3'),'config')
    map_file = os.path.join(config_dir,'tb3_map.yaml')
    param_file = os.path.join(config_dir,'tb3_nav2_params.yaml')
    rviz_config_dir = os.path.join(config_dir,'navigation.rviz')
    localization = LaunchConfiguration('localization')

    set_turtlebot_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle')

    return LaunchDescription([
        DeclareLaunchArgument('localization', default_value='false', 
                              description='Se true entra in modalità localizzazione su mappa esistente'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('point_cloud_perception'),'/launch','/3d_depth_mapping_rtab.launch.py']),
            launch_arguments={'localization': localization,
            'filter_condition': 'true'
            }.items()
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([get_package_share_directory('turtlebot3_gazebo'),'/launch','/turtlebot3_world.launch.py']),

        ),

        Node(
            name='voxel_filter',
            package='point_cloud_perception',
            executable='voxel_filter_node',
            output='screen', #Serve alla visualizzazione dei messaggi di log
        ),

        Node(
            name='plane_segmentation',
            package='point_cloud_perception',
            executable='plane_segmentation_node',
            output='screen',
        )
    ])