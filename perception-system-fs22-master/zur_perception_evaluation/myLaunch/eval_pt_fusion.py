from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

TRANSLATION_STEREOCAMERA_TO_LIDAR = [-0.5307346565783803, 0.016274733221549112, 0.5184163271302039]
QUATERNION_STEREOCAMERA_TO_LIDAR = [-0.10603830588614846, -0.01903059513189497, -0.01953352551410255,
                                    0.9939880057197428]
STEREOCAMERA_FRAME_NAME = 'zed2i_left_camera_frame'
LIDAR_FRAME_NAME = 'velodyne'
PATH_TO_ROSBAG_FOR_START = '/home/florian/Downloads/20220504_TestDay_Workshop/record1'


def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_rviz_fusion = [os.path.join(absolute_path, 'fusion.rviz')]
    translation_and_rotation_array = []
    for element in TRANSLATION_STEREOCAMERA_TO_LIDAR:
        translation_and_rotation_array.append(str(element))
    for element in QUATERNION_STEREOCAMERA_TO_LIDAR:
        translation_and_rotation_array.append(str(element))
    translation_and_rotation_array.append(STEREOCAMERA_FRAME_NAME)
    translation_and_rotation_array.append(LIDAR_FRAME_NAME)
    launch_description_list = [
        Node(
            package='tf2_ros',
            namespace='',
            executable='static_transform_publisher',
            name='world_velodyne_tf',
            arguments=translation_and_rotation_array
        ),
        Node(
            package='zur_lidar_perception',
            namespace='zur_lidar_perception',
            executable='lidar_perception_node',
            name='zur_lidar_perception',
            output='log'
        ),
        Node(
            package='zur_zed_perception',
            namespace='zur_zed_perception',
            executable='zur_zed_publisher',
            name='zur_zed_perception',
            output='log'
        ),
        Node(
            package='zur_perception',
            namespace='zur_perception',
            executable='zur_perception_fusion',
            name='zur_fusion',
            parameters=[
                {
                    'zed2i_to_velodyne_translation_vector': TRANSLATION_STEREOCAMERA_TO_LIDAR,
                    'zed2i_to_velodyne_quaternion_vector': QUATERNION_STEREOCAMERA_TO_LIDAR,
                    'topic_subscriber_lidar': '/zur_perception/evaluation/fusion/lidar_poses',
                    'topic_subscriber_zed2i': '/zur_perception/evaluation/fusion/zed_poses',
                }
            ]
        )
    ]

    if PATH_TO_ROSBAG_FOR_START is None:
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'zed_wrapper', 'zed2i.launch.py'],
            output='log'
        ))
        launch_description_list.insert(0, ExecuteProcess(
            cmd=['ros2', 'launch', 'velodyne', 'velodyne-all-nodes-VLP32C-launch.py'],
            output='log'
        ))
    else:
        launch_description_list.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', PATH_TO_ROSBAG_FOR_START],
            output='log'
        ))
    return LaunchDescription(launch_description_list)
