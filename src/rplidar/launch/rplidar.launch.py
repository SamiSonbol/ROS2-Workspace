from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    emaros_base_nodes_launch_path = os.path.join(
        get_package_share_directory('emaros_bringup'),
        'launch',
        'emaros_bringup.launch.py'
    )

    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(emaros_base_nodes_launch_path)
        ),

        Node(
            package='emaros_floor_sensors',
            executable='floor_sensors_node',
            output='screen'
        ),

        Node(
            package='emaros_floor_leds',
            executable='floor_leds_service',
            output='screen'
        ),

        Node(
            package='rplidar',
            executable='main_node',
            output='screen'
        )
    ])

