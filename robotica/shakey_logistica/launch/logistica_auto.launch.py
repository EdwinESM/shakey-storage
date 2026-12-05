import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg_def = os.path.join(get_package_share_directory('shakey_logistica'), 'config', 'logistica.yaml')
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=cfg_def,
                              description='Ruta al YAML de configuracion'),
        Node(package='shakey_logistica', executable='logistica_auto', name='logistica_auto',
             output='screen', parameters=[{'config': config}]),
    ])
