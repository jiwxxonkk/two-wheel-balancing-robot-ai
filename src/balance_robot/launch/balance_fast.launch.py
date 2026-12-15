"""Start just the integrated controller and the passive CSV recorder."""
import sys
from pathlib import Path

from balance_robot.calibration_node import load_calibration
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    load_calibration()
    dry = LaunchConfiguration('dry_run')
    root = next(p for p in Path(__file__).resolve().parents if (p / 'balance_log.py').is_file())
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        DeclareLaunchArgument('dry_run', default_value='true', choices=['true', 'false']),
        ExecuteProcess(cmd=[sys.executable, '-u', str(root / 'balance_log.py'),
                            '--output', str(root / 'balance_logs_auto'),
                            '--dry-run', dry, '--fast'], name='balance_log', output='screen'),
        Node(package='balance_robot', executable='balance_fast_node', output='screen',
             on_exit=Shutdown(reason="Fast controller exited"), parameters=[{'dry_run': ParameterValue(dry, value_type=bool)}]),
    ])
