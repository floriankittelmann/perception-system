from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import os

"""
 This will start the Velodyne Node and the ZED2i Node and publishes the frames. The frames will be at the same place, 
 because it will is not known when we record the rosbag. After calibration it will be known. Please check in rviz, 
 if the the pointclouds of velodyne and stereocamera gets published. Afterwards the rosbag can be recorded with the 
 following command:
 ros2 bag record -o <output_name_ros_bag_file> /zed2i/zed_node/rgb/image_rect_color /zed2i/zed_node/rgb/camera_info /zed2i/zed_node/point_cloud/cloud_registered /velodyne_points
"""

def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_rviz_file_lidar = [os.path.join(absolute_path, 'lidar_sensor_raw.rviz')]
    path_to_rviz_file_zed_camera = [os.path.join(absolute_path, 'zed_camera_raw.rviz')]
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ros2', 'launch', 'velodyne', 'velodyne-all-nodes-VLP16-launch.py'],
            output='screen'
        ),
        Node(
            package='tf2_ros',
            namespace='',
            executable='static_transform_publisher',
            name='world_velodyne_tf',
            arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'zed2i_left_camera_frame', 'velodyne']
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-f', 'velodyne', '-d', path_to_rviz_file_lidar]
        ),
        ExecuteProcess(
            cmd=['ros2', 'launch', 'zed_wrapper', 'zed2i.launch.py'],
            output='screen'
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-f', 'zed2i_left_camera_frame', '-d', path_to_rviz_file_zed_camera]
        )
    ])
