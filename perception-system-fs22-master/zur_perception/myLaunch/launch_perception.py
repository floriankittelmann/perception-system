from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

TRANSLATION_LIDAR_TO_STEREOCAMERA = [-1.8, 0.0, 0.88]
QUATERNION_LIDAR_TO_STEREOCAMERA = [0.0, 0.08715574, 0.0, 0.9961947]
LIDAR_FRAME_NAME = 'velodyne'
STEREOCAMERA_FRAME_NAME = 'zed2i_camera_center'

PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220629_OptimisationTestDay/qualityUltra_resolutionHD2K'

"""This will start the whole perception system. Please make sure that you have connected the LiDAR and the ZED2i 
stereo camera. Please also make sure that you provide in this launch file the correct translation and of zed frame to 
velodyne frame. """


def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_rviz_fusion = [os.path.join(absolute_path, 'fusion.rviz')]
    translation_and_rotation_array = []
    for element in TRANSLATION_LIDAR_TO_STEREOCAMERA:
        translation_and_rotation_array.append(str(element))
    for element in QUATERNION_LIDAR_TO_STEREOCAMERA:
        translation_and_rotation_array.append(str(element))
    translation_and_rotation_array.append(LIDAR_FRAME_NAME)
    translation_and_rotation_array.append(STEREOCAMERA_FRAME_NAME)
    launch_description_list = [
        Node(
            package='tf2_ros',
            namespace='',
            executable='static_transform_publisher',
            name='world_velodyne_tf',
            arguments=translation_and_rotation_array
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2_visualisation',
            arguments=['-f', 'velodyne', '-d', path_to_rviz_fusion]
        ),
        Node(
            package='zur_lidar_perception',
            namespace='zur_lidar_perception',
            executable='lidar_perception_node',
            name='zur_lidar_perception',
        ),
        Node(
            package='zur_zed_perception',
            namespace='zur_zed_perception',
            executable='zur_zed_publisher',
            name='zur_zed_publisher',
        ),
        Node(
            package='zur_perception',
            namespace='zur_perception',
            executable='zur_perception_fusion',
            name='zur_fusion',
            parameters=[
                {
                    'velodyne_to_zed2i_translation_vector': TRANSLATION_LIDAR_TO_STEREOCAMERA,
                    'velodyne_to_zed2i_quaternion_vector': QUATERNION_LIDAR_TO_STEREOCAMERA
                }
            ]
        ),
    ]

    if PATH_TO_ROSBAG_FOR_START is not None:
        launch_description_list.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', PATH_TO_ROSBAG_FOR_START],
            output='screen'
        ))
        launch_description_list.append(
            Node(
                package='tf2_ros',
                namespace='',
                executable='static_transform_publisher',
                name='center_left_camera',
                arguments=["0.0", "0.06", "0.0", "0.0", "0.0", "0.0", "zed2i_camera_center", "zed2i_left_camera_frame"]))
    else:
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'zed_wrapper', 'zed2i.launch.py'],
            output='screen'
        ))
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'velodyne', 'velodyne-all-nodes-VLP16-launch.py'],
            output='screen'
        ))

    return LaunchDescription(launch_description_list)
