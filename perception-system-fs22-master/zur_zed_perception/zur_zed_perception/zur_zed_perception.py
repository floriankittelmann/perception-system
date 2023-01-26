import array
import os
import sys
from std_msgs.msg import Header
from .TransformPointCloud2Helper import TransformPointCloud2Helper
import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, PointCloud2, Image, CameraInfo
from geometry_msgs.msg import PoseArray
from cv_bridge import CvBridge
import cv2
import image_geometry
from rcl_interfaces.msg import ParameterDescriptor

# this is needed that import statement within the yolov5 repository works correctly
path_to_file = os.path.dirname(os.path.abspath(__file__))
full_path_with_yolo_libraries = path_to_file + '/yolov5/'
sys.path.append(full_path_with_yolo_libraries)

from .pose_estimation import PoseEstimation
from .yolo_detection import detect, load_yolo_model


class ZurZedPerceptionNode(Node):
    def __init__(self):
        super().__init__('zur_zed_perception')
        self.declare_parameter('is_edinburgh_dataset', False, ParameterDescriptor(
            description='Set this parameter to true, if dataset which is used is the edinburgh dataset "https://gitlab.com/eufs/datasets". In this case the point in the point-cloud needs be mapped to the image pixels'))
        self.is_edinburgh_dataset = self.get_parameter('is_edinburgh_dataset').get_parameter_value().bool_value

        self.declare_parameter('debug_zed_perception', False, ParameterDescriptor(
            description='Set this parameter to true, if the zed perception should output a picture with bounding boxes, pictures with key-point extraction and cropped point clouds of the cones'))
        self.debug_zed_perception = self.get_parameter('debug_zed_perception').get_parameter_value().bool_value

        self.declare_parameter('topic_poses_cones', '/zed_perception/cones/poses',
                               ParameterDescriptor(description='Topicname on which the poses get published'))
        pose_array_publisher_topic = self.get_parameter('topic_poses_cones').get_parameter_value().string_value

        self.declare_parameter('topic_bounding_boxes', '/zed_perception/image/bounding_boxes',
                               ParameterDescriptor(description='Topicname on which the bounding boxes gets published'))
        pictures_bounding_boxes_topic = self.get_parameter('topic_bounding_boxes').get_parameter_value().string_value

        self.declare_parameter('topic_cropped_point_cloud', '/zed_perception/point_cloud/cropped', ParameterDescriptor(
            description='Topicname on which the cropped point clouds of each cones gets published'))
        cropped_point_clouds_of_cones_topic = self.get_parameter(
            'topic_cropped_point_cloud').get_parameter_value().string_value

        self.declare_parameter('topic_picture_keypoint_extraction', '/zed_perception/image/cropped_cones_key_points',
                               ParameterDescriptor(
                                   description='Topicname on which the pictures of the keypoint extraction gets published'))
        picture_of_keypoint_extraction_topic = self.get_parameter(
            'topic_picture_keypoint_extraction').get_parameter_value().string_value

        self.declare_parameter('topic_subscriber_point_cloud', '/zed2i/zed_node/point_cloud/cloud_registered',
                               ParameterDescriptor(
                                   description='Topicname on which the node subscribes the point cloud'))
        pointcloud_topic_stereo_camera = self.get_parameter(
            'topic_subscriber_point_cloud').get_parameter_value().string_value

        self.declare_parameter('topic_left_image_of_camera', '/zed2i/zed_node/rgb/image_rect_color',
                               ParameterDescriptor(
                                   description='Topicname on which the node subscribes the left camera picture'))
        left_camera_topic_stereo_camera = self.get_parameter(
            'topic_left_image_of_camera').get_parameter_value().string_value

        self.declare_parameter('is_left_camera_picture_a_compressed_image_type', False, ParameterDescriptor(
            description='Set to true if the camera msg type is CompressedImage, otherwise Image msg type is used for the subscriber'))
        is_compressed_img = self.get_parameter(
            'is_left_camera_picture_a_compressed_image_type').get_parameter_value().bool_value
        self.image_topic_type = Image
        if is_compressed_img:
            self.image_topic_type = CompressedImage

        self.has_recived_first_time_data = False
        self.has_published_first_time_data = False

        self.current_poses_ = PoseArray()

        self.camera_model_ = None
        if self.is_edinburgh_dataset:
            self.camera_model_ = image_geometry.PinholeCameraModel()

        if self.is_edinburgh_dataset:
            self.create_subscription(CameraInfo, '/rgb/camera_info', self.callback_camera_info, 10)

        image_subscriber = message_filters.Subscriber(self, self.image_topic_type, left_camera_topic_stereo_camera)
        point_cloud_zed_subscriber = message_filters.Subscriber(self, PointCloud2, pointcloud_topic_stereo_camera)

        self.publisher_poses_ = self.create_publisher(
            PoseArray,
            pose_array_publisher_topic,
            10
        )

        self.publisher_image_bounding_boxes_ = None
        self.img_bounding_boxes_msg = None

        self.publisher_point_cloud_cropped_ = None
        self.point_cloud_cropped_msg = None

        self.publisher_image_cropped_cones_and_key_points_ = None
        self.img_key_points_msg = None
        if self.debug_zed_perception:
            self.publisher_image_bounding_boxes_ = self.create_publisher(
                Image,
                pictures_bounding_boxes_topic,
                10
            )
            self.publisher_point_cloud_cropped_ = self.create_publisher(
                PointCloud2,
                cropped_point_clouds_of_cones_topic,
                10
            )
            self.publisher_image_cropped_cones_and_key_points_ = self.create_publisher(
                Image,
                picture_of_keypoint_extraction_topic,
                10
            )

        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.callback_publish_poses)

        time_synchronizer = message_filters.ApproximateTimeSynchronizer([point_cloud_zed_subscriber, image_subscriber],
                                                                        queue_size=1, slop=0.4, allow_headerless=True)
        time_synchronizer.registerCallback(self.process_data)
        self.model, self.device = load_yolo_model('small_run_640_best')
        self.is_first_time_ = True
        self.get_logger().info('ZED Perception Node is started')

    def callback_camera_info(self, msg: CameraInfo):
        if self.is_first_time_:
            self.camera_model_.fromCameraInfo(msg)

    def callback_publish_poses(self):
        self.publisher_poses_.publish(self.current_poses_)

        if self.has_published_first_time_data is False:
            self.get_logger().info("Zed Perception has published the poses")
            self.has_published_first_time_data = True

        if self.publisher_image_bounding_boxes_ is not None and self.img_bounding_boxes_msg is not None:
            self.publisher_image_bounding_boxes_.publish(self.img_bounding_boxes_msg)

        if self.publisher_point_cloud_cropped_ is not None and self.point_cloud_cropped_msg is not None:
            self.publisher_point_cloud_cropped_.publish(self.point_cloud_cropped_msg)

        if self.publisher_image_cropped_cones_and_key_points_ is not None and self.img_key_points_msg is not None:
            self.publisher_image_cropped_cones_and_key_points_.publish(self.img_key_points_msg)

    def process_data(self, point_cloud_msg: PointCloud2, compressed_image_msg: CompressedImage):
        header = point_cloud_msg.header
        if self.has_recived_first_time_data is False:
            self.get_logger().info('Zed Perception Node has received a Picture and a PointCloud')
            self.has_recived_first_time_data = True

        cv_bridge = CvBridge()
        cv_image = cv_bridge.imgmsg_to_cv2(compressed_image_msg, desired_encoding="rgb8")

        image = cv_image.astype(np.float32)
        imgsize = max([image.shape[0], image.shape[1]])
        list_cropped_cones, self.img_bounding_boxes_msg = detect(
            self.model,
            image,
            self.device,
            self.debug_zed_perception,
            imgsize
        )
        point_cloud_transformer = TransformPointCloud2Helper(point_cloud_msg, image, self.camera_model_)
        if self.is_edinburgh_dataset:
            self.set_cropped_point_cloud_edinbourgh(list_cropped_cones, point_cloud_transformer, header)
            self.set_poses_edinbourgh(list_cropped_cones, point_cloud_transformer, header)
        else:
            self.set_cropped_point_cloud(list_cropped_cones, point_cloud_transformer, header)
            self.set_poses(list_cropped_cones, point_cloud_transformer, header)

    def set_cropped_point_cloud(
            self,
            list_cropped_cones: array,
            point_cloud_transformer: TransformPointCloud2Helper,
            header: Header
    ):
        point_cloud = point_cloud_transformer.get_pointcloud2_to_xyz_array(False)
        point_cloud_cropped = np.zeros(point_cloud.shape, dtype=np.float32)
        for cropped_cone in list_cropped_cones['xyxy']:
            x1 = cropped_cone[0]
            x2 = cropped_cone[2]
            y1 = cropped_cone[1]
            y2 = cropped_cone[3]

            point_cloud_cropped[y1:y2, x1:x2] = point_cloud[y1:y2, x1:x2]
        self.point_cloud_cropped_msg = point_cloud_transformer.create_point_cloud(point_cloud_cropped, header.frame_id)

    def set_cropped_point_cloud_edinbourgh(
            self,
            list_cropped_cones: array,
            point_cloud_transformer: TransformPointCloud2Helper,
            header: Header
    ):
        for cropped_cone in list_cropped_cones['xyxy']:
            x1 = cropped_cone[0]
            x2 = cropped_cone[2]
            y1 = cropped_cone[1]
            y2 = cropped_cone[3]
            point_cloud_transformer.add_point_cloud_range_to_cropped(x1, y1, x2, y2)
        self.point_cloud_cropped_msg = point_cloud_transformer.get_cropped_point_cloud(header.frame_id)

    def set_poses(
            self,
            list_cropped_cones: array,
            point_cloud_transformer: TransformPointCloud2Helper,
            header: Header
    ):
        pose_estimation = PoseEstimation(self.get_logger())
        posesArray, self.img_key_points_msg = pose_estimation.pose_estimation(
            list_cropped_cones,
            point_cloud_transformer,
            save=self.debug_zed_perception
        )
        posesArray.header = header
        self.current_poses_ = posesArray


    def set_poses_edinbourgh(
            self,
            list_cropped_cones: array,
            point_cloud_transformer: TransformPointCloud2Helper,
            header: Header
    ):
        pose_estimation = PoseEstimation(self.get_logger())
        posesArray, self.img_key_points_msg = pose_estimation.pose_estimation_edinbourgh(
            list_cropped_cones,
            point_cloud_transformer,
            alg="center",
            save=self.debug_zed_perception
        )
        posesArray.header = header
        self.current_poses_ = posesArray


def main(args=None):
    rclpy.init(args=args)
    perception_node = ZurZedPerceptionNode()
    rclpy.spin(perception_node)
    perception_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
