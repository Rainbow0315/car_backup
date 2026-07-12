from launch import LaunchDescription
from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    linear = LaunchConfiguration('linear')
    angular = LaunchConfiguration('angular')
    laser_angle = LaunchConfiguration('LaserAngle')
    response_dist = LaunchConfiguration('ResponseDist')
    warning_count = LaunchConfiguration('WarningCount')
    min_linear = LaunchConfiguration('MinLinear')
    slow_distance_factor = LaunchConfiguration('SlowDistanceFactor')
    smooth_factor = LaunchConfiguration('SmoothFactor')
    turn_hysteresis = LaunchConfiguration('TurnHysteresis')
    debug = LaunchConfiguration('Debug')

    laser_Avoidance_node = Node(
        package='yahboomcar_laser',
        executable='laser_Avoidance_a1_X3',
        parameters=[{
            'linear': ParameterValue(linear, value_type=float),
            'angular': ParameterValue(angular, value_type=float),
            'LaserAngle': ParameterValue(laser_angle, value_type=float),
            'ResponseDist': ParameterValue(response_dist, value_type=float),
            'WarningCount': ParameterValue(warning_count, value_type=int),
            'MinLinear': ParameterValue(min_linear, value_type=float),
            'SlowDistanceFactor': ParameterValue(slow_distance_factor, value_type=float),
            'SmoothFactor': ParameterValue(smooth_factor, value_type=float),
            'TurnHysteresis': ParameterValue(turn_hysteresis, value_type=float),
            'Debug': ParameterValue(debug, value_type=bool),
        }],
    )
    lidar_node = IncludeLaunchDescription(PythonLaunchDescriptionSource([os.path.join(get_package_share_directory('sllidar_ros2'), 'launch'),
'/sllidar_launch.py'])
)
    bringup_node = IncludeLaunchDescription(PythonLaunchDescriptionSource([os.path.join(get_package_share_directory('yahboomcar_bringup'), 'launch'),
'/yahboomcar_bringup_X3_launch.py'])
)
    
    launch_description = LaunchDescription([
        DeclareLaunchArgument('linear', default_value='0.5'),
        DeclareLaunchArgument('angular', default_value='1.0'),
        DeclareLaunchArgument('LaserAngle', default_value='40.0'),
        DeclareLaunchArgument('ResponseDist', default_value='0.55'),
        DeclareLaunchArgument('WarningCount', default_value='10'),
        DeclareLaunchArgument('MinLinear', default_value='0.04'),
        DeclareLaunchArgument('SlowDistanceFactor', default_value='2.2'),
        DeclareLaunchArgument('SmoothFactor', default_value='0.35'),
        DeclareLaunchArgument('TurnHysteresis', default_value='0.08'),
        DeclareLaunchArgument('Debug', default_value='false'),
        laser_Avoidance_node,
        lidar_node,
        bringup_node,
    ])
    return launch_description
