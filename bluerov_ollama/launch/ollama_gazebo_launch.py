from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            FindPackageShare('bluerov2_description'), 'urdf', 'demo_world.sdf'])),
    ]
    environment = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('bluerov_rl'), 'launch', 'training_environment_launch.py'])),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'camera': 'false',
        }.items(),
    )
    controller = Node(package='bluerov_ollama', executable='ollama_control', output='screen')
    return LaunchDescription(arguments + [
        environment, controller,
        RegisterEventHandler(OnProcessExit(
            target_action=controller, on_exit=[EmitEvent(event=Shutdown(reason='Ollama control ended'))])),
    ])
