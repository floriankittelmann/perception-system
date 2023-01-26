from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220629_OptimisationTestDay/qualityUltra_resolutionHD2K'
#PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220504_TestDay_Workshop/record1'

"""
 This will start the whole perception system. Please make sure that you have connected the LiDAR and the ZED2i stereo camera. 
 Please also make sure that you provide in this launch file the correct translation and of zed frame to velodyne frame.
"""

def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    rviz_file = [os.path.join(absolute_path, 'debug_zed_camera.rviz')]
    launch_description_list = [
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2_visualisation',
            arguments=['-f', 'zed2i_left_camera_frame', '-d', rviz_file]
        ),
        Node(
            package='zur_zed_perception',
            namespace='zur_zed_perception',
            executable='zur_zed_publisher',
            name='zur_zed_perception',
            parameters=[
                {'debug_zed_perception': True}
            ]
        ),
    ]
    if PATH_TO_ROSBAG_FOR_START is None:
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'zed_wrapper', 'zed2i.launch.py'],
            output='screen'
        ))
        launch_description_list.append(
            Node(
                package='tf2_ros',
                namespace='',
                executable='static_transform_publisher',
                name='center_left_camera',
                arguments=["0.0", "0.06", "0.0", "0.0", "0.0", "0.0", "zed2i_camera_center",
                           "zed2i_left_camera_frame"]))
    else:
        launch_description_list.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', PATH_TO_ROSBAG_FOR_START],
            output='screen'
        ))
    return LaunchDescription(launch_description_list)
