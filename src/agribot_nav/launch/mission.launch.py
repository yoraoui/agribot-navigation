"""Tout en une commande : Gazebo + une mission, puis fermeture.
ros2 launch agribot_nav mission.launch.py but:="va au tracteur" """
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('agribot_nav'), 'launch', 'simulation.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('but', default_value='va au tracteur', description='objet, phrase ou chemin complet d\'une photo'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim)),
        TimerAction(period=3.0, actions=[Node(package='agribot_nav', executable='aller', output='screen', emulate_tty=True,
                    arguments=[LaunchConfiguration('but')], on_exit=Shutdown(reason='mission terminée'))])])
