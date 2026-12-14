from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('model_path', description='Path to a saved DQN model'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            FindPackageShare('bluerov2_description'), 'urdf', 'demo_world.sdf'])),
        DeclareLaunchArgument('max_steps_per_episode', default_value='10'),
        DeclareLaunchArgument('action_timeout_sec', default_value='90.0'),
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
    agent = Node(
        package='bluerov_agent', executable='rl_agent', output='screen',
        parameters=[{
            'demonstrate': True,
            'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
            'max_steps_per_episode': ParameterValue(
                LaunchConfiguration('max_steps_per_episode'), value_type=int),
            'action_timeout_sec': ParameterValue(
                LaunchConfiguration('action_timeout_sec'), value_type=float),
        }],
    )
    return LaunchDescription(arguments + [
        environment, agent,
        RegisterEventHandler(OnProcessExit(
            target_action=agent, on_exit=[EmitEvent(event=Shutdown(reason='Demonstration ended'))])),
    ])
