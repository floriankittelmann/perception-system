from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import os

"""
    Start the ros bag afterwards manually by ros2 bag play <path_to_rosbag>. On ROS 2 it is unfortunately not possible 
    to pause the rosbag by spacebar. So just use Ctrl+C to shutdown the rosbag. The image get saved on the path you 
    started the launch-file. 
"""

def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_rviz_file = [os.path.join(absolute_path, 'calibration_lidar_zed.rviz')]
    return LaunchDescription([
        Node(
            package='fs_zhaw_lidar_zed_calibration',
            namespace='fs_zhaw_lidar_zed_calibration',
            executable='select_points',
            name='lidar_zed_calibration'
        ),
        Node(
            package='tf2_ros',
            namespace='',
            executable='static_transform_publisher',
            name='world_velodyne_tf',
            arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'velodyne']
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-f', 'velodyne', '-d', path_to_rviz_file]
        )
    ])
