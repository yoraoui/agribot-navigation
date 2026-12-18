"""Ouvre Gazebo avec le verger et le robot.
ros2 launch agribot_nav simulation.launch.py site:=simple lumiere:=jour gui:=true vitesse:=1"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration


def preparer(ctx):
    site, lum, gui, vit = (LaunchConfiguration(n).perform(ctx) for n in ('site', 'lumiere', 'gui', 'vitesse'))
    os.environ['SITE'] = site                                   # à définir avant d'importer monde.py
    from agribot_nav.monde import DATA, RACINE, generer
    os.makedirs(DATA, exist_ok=True); os.makedirs(os.path.join(RACINE, 'results'), exist_ok=True)
    open(os.path.join(RACINE, 'data', 'site_actif'), 'w').write(site); open(os.path.join(DATA, 'lumiere'), 'w').write(lum)
    if os.path.exists(os.path.join(DATA, 'derniere_pose.json')): os.remove(os.path.join(DATA, 'derniere_pose.json'))
    port = os.environ.get('GAZEBO_MASTER_URI', ':11345').split(':')[-1]
    monde = generer(lum, float(vit), os.path.join(DATA, f'verger_{lum}_{port}.world'))
    actions = [ExecuteProcess(cmd=['gzserver', monde, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
                              output='log', sigterm_timeout='2', sigkill_timeout='2', on_exit=Shutdown(reason='Gazebo est fermé'))]
    if gui == 'true': actions.append(ExecuteProcess(cmd=['gzclient'], output='log', sigterm_timeout='2', sigkill_timeout='2'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('site', default_value='simple', choices=['simple', 'complet']),
        DeclareLaunchArgument('lumiere', default_value='jour', choices=['jour', 'soir', 'brume']),
        DeclareLaunchArgument('gui', default_value='true', description='afficher la fenêtre Gazebo'),
        DeclareLaunchArgument('vitesse', default_value='1', description='1 = temps réel ; 3 = trois fois plus vite'),
        OpaqueFunction(function=preparer)])
