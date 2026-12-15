import sys
from balance_robot.calibration_node import load_calibration
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    load_calibration()  # Fail before launching hardware if no valid file exists.
    dry_run = LaunchConfiguration('dry_run')
    boost = LaunchConfiguration('pwm_boost')
    stand = LaunchConfiguration('stand')
    # Resolve the workspace through the launch symlink, including sudo launches.
    launch_path = Path(__file__).resolve()
    workspace = next((base for base in launch_path.parents
                      if (base / 'balance_log.py').is_file()), None)
    if workspace is None:
        raise FileNotFoundError(f'balance_log.py not found above {launch_path}')

    return LaunchDescription([
        SetEnvironmentVariable(
            name='ROS_DOMAIN_ID',
            value='42'
        ),

        SetEnvironmentVariable(
            name='ROS_LOCALHOST_ONLY',
            value='1'
        ),

        DeclareLaunchArgument(
            'dry_run',
            default_value='true'
        ),

        DeclareLaunchArgument('pwm_boost', default_value='0.0',
                              description='Peak PWM compensation in percentage points (0 to 3)'),
        DeclareLaunchArgument('stand', default_value='false', choices=['true', 'false'],
                              description='Soft D near upright and motor hysteresis, replaces quiet_stand'),
        DeclareLaunchArgument('quiet_stand', default_value='false'),

        ExecuteProcess(
            cmd=[sys.executable, '-u',
                 str(workspace / 'balance_log.py'),
                 '--output', str(workspace / 'balance_logs_auto'),
                 '--dry-run', dry_run, '--pwm-boost', boost],
            name='balance_log',
            output='screen'
        ),

        Node(
            package='balance_robot',
            executable='imu_node',
            name='imu_node',
            output='screen'
        ),

        Node(
            package='balance_robot',
            executable='balance_node',
            name='balance_node',
            output='screen'
        ),

        Node(
            package='balance_robot',
            executable='pid_node',
            name='pid_node',
            parameters=[{'stand': ParameterValue(stand, value_type=bool),
                         'quiet_stand': ParameterValue(
                LaunchConfiguration('quiet_stand'), value_type=bool)}],
            output='screen'
        ),

        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='balance_robot',
                    executable='motor_node',
                    name='motor_node',
                    output='screen',
                    parameters=[{
                        'stand': ParameterValue(stand, value_type=bool),
                        'pwm_boost': ParameterValue(boost, value_type=float),
                        'dry_run': ParameterValue(
                            dry_run,
                            value_type=bool
                        )
                    }]
                )
            ]
        )
    ])
