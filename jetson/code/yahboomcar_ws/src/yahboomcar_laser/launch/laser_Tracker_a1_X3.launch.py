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
    target_min_dist = LaunchConfiguration('TargetMinDist')
    target_max_dist = LaunchConfiguration('TargetMaxDist')
    recapture_angle = LaunchConfiguration('RecaptureAngle')
    recapture_frames = LaunchConfiguration('RecaptureFrames')
    recapture_angular = LaunchConfiguration('RecaptureAngular')
    command_smooth = LaunchConfiguration('CommandSmooth')
    debug = LaunchConfiguration('Debug')

    laser_Tracker_node = Node(
        package='yahboomcar_laser',
        executable='laser_Tracker_a1_X3',
        parameters=[{
            'linear': ParameterValue(linear, value_type=float),
            'angular': ParameterValue(angular, value_type=float),
            'LaserAngle': ParameterValue(laser_angle, value_type=float),
            'ResponseDist': ParameterValue(response_dist, value_type=float),
            'TargetMinDist': ParameterValue(target_min_dist, value_type=float),
            'TargetMaxDist': ParameterValue(target_max_dist, value_type=float),
            'RecaptureAngle': ParameterValue(recapture_angle, value_type=float),
            'RecaptureFrames': ParameterValue(recapture_frames, value_type=int),
            'RecaptureAngular': ParameterValue(recapture_angular, value_type=float),
            'CommandSmooth': ParameterValue(command_smooth, value_type=float),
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
        DeclareLaunchArgument('linear', default_value='0.35'),
        DeclareLaunchArgument('angular', default_value='0.85'),
        DeclareLaunchArgument('LaserAngle', default_value='24.0'),
        DeclareLaunchArgument('ResponseDist', default_value='0.55'),
        DeclareLaunchArgument('TargetMinDist', default_value='0.12'),
        DeclareLaunchArgument('TargetMaxDist', default_value='1.2'),
        DeclareLaunchArgument('RecaptureAngle', default_value='42.0'),
        DeclareLaunchArgument('RecaptureFrames', default_value='15'),
        DeclareLaunchArgument('RecaptureAngular', default_value='0.22'),
        DeclareLaunchArgument('CommandSmooth', default_value='0.35'),
        DeclareLaunchArgument('Debug', default_value='false'),
        laser_Tracker_node,
        lidar_node,
        bringup_node,
    ])
    return launch_description
