from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import os

# provide here a ros bag to verify the output. if None it will just display the coordinate systems
PATH_TO_BAG_FILE = None
#'/home/florian/Downloads/20220330_FirstTryInWorkshop/calibration.bag'

# Ransac after roation on y-axis
#TRANSLATION_AND_ROTATION = ['0.05215397', '0.63897574', '1.24221744', '-0.2915440316004379', '-0.05428361835885851', '1.5671425774591883', 'zed2i_left_camera_frame', 'velodyne']

# Ransac without rotation
#TRANSLATION_AND_ROTATION = ['0.05215397', '0.63897574', '1.24221744', '-1.75763478623408', '-1.2743833507135356', '-2.966379421140962', 'zed2i_left_camera_frame', 'velodyne']

# Inverse Transformation
#TRANSLATION_AND_ROTATION = ['-1.1405096874158305', '0.39427525381052236', '0.7056194945455626', '-1.6250803067843809', '0.0036483673615087175', '-1.8625386006159486', 'velodyne', 'zed2i_left_camera_frame']

# Inverse with Rotation on y-axis
# TRANSLATION_AND_ROTATION = ['-1.1405096874158305', '0.39427525381052236', '0.7056194945455626', '-0.05318833728125663', '0.29174027516508677', '-1.5669869945670047', 'velodyne', 'zed2i_left_camera_frame']

# 20220330_FirstTryInWorkshop.csv - Inverse with Rotation on y-axis first and afterwards on x-axies
#TRANSLATION_AND_ROTATION = ['-1.1405096874158305', '0.39427525381052236', '0.7056194945455626', '-0.05318833728125656', '0.2917402751650868', '0.0038093322278917345', 'velodyne', 'zed2i_left_camera_frame']

# 20220506_TestDay_Workshop_1.csv - end result
TRANSLATION_AND_ROTATION = ['-0.5307346565783803', '0.016274733221549112', '0.5184163271302039', '-0.2118239530530532', '-0.04198730623270026', '-0.03483397448024381', 'velodyne', 'zed2i_left_camera_frame']

def generate_launch_description():
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_rviz_file = [os.path.join(absolute_path, 'test_calibration_lidar_zed.rviz')]
    launch_description_list = [
        Node(
            package='tf2_ros',
            namespace='',
            executable='static_transform_publisher',
            name='world_velodyne_tf',
            arguments=TRANSLATION_AND_ROTATION
        )
    ]
    if PATH_TO_BAG_FILE is not None:
        launch_description_list = [ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', PATH_TO_BAG_FILE],
            output='screen'
        )]
    launch_description_list.append(Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-f', 'velodyne', '-d', path_to_rviz_file]
        ))
    return LaunchDescription(launch_description_list)
