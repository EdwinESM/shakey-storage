"""
Segundo map_server con el mapa EDITADO solo para planear (topico /map_planeo).
AMCL sigue localizando con el mapa ORIGINAL de navigation.launch.py.

  ros2 launch shakey_logistica mapa_planeo.launch.py mapa:=map_equipo2_lab_edit
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generar(context):
    nombre = LaunchConfiguration('mapa').perform(context)
    carpeta = LaunchConfiguration('carpeta').perform(context)
    yaml_mapa = os.path.join(os.path.expanduser(carpeta), nombre + '.yaml')
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server_planeo',
             output='screen',
             parameters=[{'yaml_filename': yaml_mapa, 'topic_name': 'map_planeo',
                          'frame_id': 'map', 'use_sim_time': False}],
             remappings=[('map', 'map_planeo')]),
        # espera 6 s: si el manager llama antes de que el nodo este descubierto, la activacion
        # se pierde por timeout y el mapa queda 'inactive'
        TimerAction(period=6.0, actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_planeo', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['map_server_planeo'],
                              'use_sim_time': False, 'bond_timeout': 0.0}])]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapa', default_value='map_equipo2_lab_edit'),
        DeclareLaunchArgument('carpeta', default_value='~/ros2_ws/src/slam/maps'),
        OpaqueFunction(function=generar),
    ])
