from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('episodes', default_value='3'),
        DeclareLaunchArgument('max_steps_per_episode', default_value='10'),
        DeclareLaunchArgument('action_timeout_sec', default_value='90.0'),
        DeclareLaunchArgument('batch_size', default_value='64'),
        DeclareLaunchArgument('model_path', default_value=''),
    ]
    agent = Node(
        package='bluerov_agent', executable='rl_agent', output='screen',
        parameters=[{
            'train': True,
            'world': ParameterValue(LaunchConfiguration('world'), value_type=str),
            'episodes': ParameterValue(LaunchConfiguration('episodes'), value_type=int),
            'max_steps_per_episode': ParameterValue(
                LaunchConfiguration('max_steps_per_episode'), value_type=int),
            'action_timeout_sec': ParameterValue(
                LaunchConfiguration('action_timeout_sec'), value_type=float),
            'batch_size': ParameterValue(LaunchConfiguration('batch_size'), value_type=int),
            'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
        }],
    )
    return LaunchDescription(arguments + [
        agent,
        RegisterEventHandler(OnProcessExit(
            target_action=agent, on_exit=[EmitEvent(event=Shutdown(reason='Training ended'))])),
    ])
