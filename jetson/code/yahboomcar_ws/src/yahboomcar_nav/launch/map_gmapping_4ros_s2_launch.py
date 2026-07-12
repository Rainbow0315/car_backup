from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_path = get_package_share_directory('yahboomcar_nav')

    laser_bringup_launch = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        [os.path.join(package_path, 'launch'),
        '/laser_bringup_launch.py'])
    )
    # 4ROS和s2的雷达单帧激光点数大于1440，gmapping只适用于单帧二维激光点数小于1440的点，所以做过滤
    scan_filter_node = Node(
        package='yahboomcar_nav',
        executable='scan_filter',
        parameters=[{
            'multiple': 2,
            'queue_depth': 10,
            'min_valid_range': 0.08,
            'max_valid_range': 12.0,
            'jump_threshold': 0.75,
            'masked_ranges': '',
        }],
    )

    slam_gmapping_node = Node(
            package='slam_gmapping', 
            executable='slam_gmapping', 
            output='screen', 
            parameters=[os.path.join(package_path, "params", "slam_gmapping.yaml")],
            remappings = [("/scan","/downsampled_scan")],
    )

    return LaunchDescription([
        laser_bringup_launch,
        scan_filter_node, 
        slam_gmapping_node
    ])
