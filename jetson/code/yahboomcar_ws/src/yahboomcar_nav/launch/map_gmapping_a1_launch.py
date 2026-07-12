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

    slam_gmapping_node = Node(
        package='slam_gmapping',
        executable='slam_gmapping',
        output='screen',
        parameters=[os.path.join(package_path, "params", "slam_gmapping.yaml")],
    )

    return LaunchDescription([laser_bringup_launch, slam_gmapping_node])
