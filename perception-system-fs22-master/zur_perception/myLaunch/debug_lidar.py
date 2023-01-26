from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

#PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220504_TestDay_Workshop/record1'
PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220629_OptimisationTestDay/qualityUltra_resolutionHD720'

"""
 This will start the whole perception system. Please make sure that you have connected the LiDAR and the ZED2i stereo camera. 
 Please also make sure that you provide in this launch file the correct translation and of zed frame to velodyne frame.
"""

def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    rviz_file = [os.path.join(absolute_path, 'debug_lidar.rviz')]
    launch_description_list = [
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2_visualisation',
            arguments=['-f', 'velodyne', '-d', rviz_file]
        ),
        Node(
            package='zur_lidar_perception',
            namespace='zur_lidar_perception',
            executable='lidar_perception_node',
            name='zur_lidar_perception',
            parameters=[
                {
                    'debug_lidar': True
                }
            ]
        ),
    ]
    if PATH_TO_ROSBAG_FOR_START is None:
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'velodyne', 'velodyne-all-nodes-VLP16-launch.py'],
            output='screen'
        ))
    else:
        launch_description_list.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', PATH_TO_ROSBAG_FOR_START],
            output='screen'
        ))
    return LaunchDescription(launch_description_list)
