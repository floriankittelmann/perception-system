import math
from operator import attrgetter

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
import tf_transformations
from geometry_msgs.msg import Quaternion


def multisort(xs, specs):
    for key, reverse in reversed(specs):
        xs.sort(key=attrgetter(key), reverse=reverse)
    return xs


class FusionAlgorithm(Node):

    def __init__(self):
        super().__init__('zur_perception_fusion_algorithm')
        self.declare_parameter('topic_subscriber_zed2i', '/zed_perception/cones/poses', ParameterDescriptor(
            description='topic name on which fusion algorithm retrieves the ZED2i poses'))
        topic_subscriber_zed = self.get_parameter('topic_subscriber_zed2i').get_parameter_value().string_value
        self.subscriber_zed = self.create_subscription(PoseArray, topic_subscriber_zed, self.zed_perception_receiver,
                                                       10)

        self.declare_parameter('topic_subscriber_lidar', '/lidar_perception/cones/poses', ParameterDescriptor(
            description='topic name on which fusion algorithm retrieves the LiDAR poses'))
        topic_subscriber_lidar = self.get_parameter('topic_subscriber_lidar').get_parameter_value().string_value
        self.subscriber_lidar = self.create_subscription(PoseArray, topic_subscriber_lidar,
                                                         self.lidar_perception_receiver, 10)

        self.declare_parameter('topic_publisher_fusion', '/zur_perception/cones/poses', ParameterDescriptor(
            description='topic name on which fusion algorithm publishes the poses of the fused signal'))
        topic_publisher_fusion = self.get_parameter('topic_publisher_fusion').get_parameter_value().string_value

        self.declare_parameter('velodyne_to_zed2i_translation_vector',
                               [-0.5307346565783803, 0.016274733221549112, 0.5184163271302039], ParameterDescriptor(
                description='translation vector of the zed2i left camera coordinate system to the velodyne coordinate system'))
        self.translation_config = self.get_parameter(
            'velodyne_to_zed2i_translation_vector').get_parameter_value().double_array_value

        self.declare_parameter('velodyne_to_zed2i_quaternion_vector',
                               [-0.10603830588614846, -0.01903059513189497, -0.01953352551410255, 0.9939880057197428],
                               ParameterDescriptor(
                                   description='quaternation vector of the zed2i left camera coordinate system to the velodyne coordinate system'))
        self.quaternion_config = self.get_parameter(
            'velodyne_to_zed2i_quaternion_vector').get_parameter_value().double_array_value

        self.declare_parameter('max_distance_to_merge_fusion', 2.0,
                               ParameterDescriptor(description='Maximum distance a cone gets merged in m'))
        self.max_distance_to_merge = self.get_parameter(
            'max_distance_to_merge_fusion').get_parameter_value().double_value

        self.declare_parameter('hight_lidar_above_floor', 0.15,
                               ParameterDescriptor(description='Hight LiDAR above floor in m'))
        self.lidar_above_floor = self.get_parameter('hight_lidar_above_floor').get_parameter_value().double_value

        self.lidar_pose_array_msg = None
        self.zed_pose_array_msg = None
        self.publisher_poses_ = self.create_publisher(PoseArray, topic_publisher_fusion, 10)

        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.callback_publish_poses)
        self.get_logger().info(
            "------------------------ zur perception fusion algorithm started ------------------------")

    def callback_publish_poses(self):
        if self.lidar_pose_array_msg is not None and self.zed_pose_array_msg is not None:
            pose_array_msg_to_publish = self.process_data(self.lidar_pose_array_msg, self.zed_pose_array_msg)
            self.publisher_poses_.publish(pose_array_msg_to_publish)

    def zed_perception_receiver(self, msg: PoseArray):
        self.zed_pose_array_msg = msg

    def lidar_perception_receiver(self, msg: PoseArray):
        self.lidar_pose_array_msg = msg

    def transform_zed_pose_to_velodyne(self, zed_pose: Pose) -> Pose:
        q_orig = [zed_pose.orientation.x, zed_pose.orientation.y, zed_pose.orientation.z, zed_pose.orientation.w]
        q_new = tf_transformations.quaternion_multiply(self.quaternion_config, q_orig)

        x_new = zed_pose.position.x + self.translation_config[0]
        y_new = zed_pose.position.y + self.translation_config[1]
        z_new = zed_pose.position.z + self.translation_config[2]

        zed_pose_transformed = Pose()
        zed_pose_transformed.position.x = x_new
        zed_pose_transformed.position.y = y_new
        zed_pose_transformed.position.z = z_new
        zed_pose_transformed.orientation = Quaternion(x=q_new[0], y=q_new[1], z=q_new[2], w=q_new[3])
        return zed_pose_transformed

    def are_points_within_distance(self, distance: float) -> bool:
        return distance <= self.max_distance_to_merge

    def get_distance(self, x1: float, x2: float, y1: float, y2: float):
        x_distance = x2 - x1
        y_distance = y2 - y1
        return math.sqrt(x_distance ** 2 + y_distance ** 2)

    def process_data(self, lidar_perception_msg: PoseArray, zed_perception_msg: PoseArray):
        pose_array_to_publish = PoseArray()
        pose_array_to_publish.header = lidar_perception_msg.header

        list_lidar_poses = lidar_perception_msg.poses
        list_zed_poses = zed_perception_msg.poses

        list_lidar_poses = multisort(list_lidar_poses, [('position.x', False), ('position.x', False)])
        list_zed_poses = multisort(list_zed_poses, [('position.x', False), ('position.x', False)])
        indices_lidar_without_correspond_zed_pose = list(range(len(list_lidar_poses)))

        distance_of_most_far_zed_pose = None
        for index_zed in range(len(list_zed_poses)):
            zed_pose = list_zed_poses[index_zed]
            zed_transformed_pose = self.transform_zed_pose_to_velodyne(zed_pose)

            x_zed_point, y_zed_point = zed_transformed_pose.position.x, zed_transformed_pose.position.y
            distance_to_lidar_sensor = self.get_distance(0, x_zed_point, 0, y_zed_point)
            if distance_of_most_far_zed_pose is None or distance_of_most_far_zed_pose < distance_to_lidar_sensor:
                distance_of_most_far_zed_pose = distance_to_lidar_sensor
            corresponding_lidar_pose = None
            distance_of_closest = None
            for index_lidar in range(len(list_lidar_poses)):
                lidar_point = list_lidar_poses[index_lidar].position
                x_lidar_point = lidar_point.x
                y_lidar_point = lidar_point.y
                distance = self.get_distance(
                    x_lidar_point,
                    x_zed_point,
                    y_lidar_point,
                    y_zed_point
                )
                are_within_distance = self.are_points_within_distance(distance)
                if are_within_distance is True and \
                        (distance_of_closest is None or distance_of_closest > distance) and \
                        index_lidar in indices_lidar_without_correspond_zed_pose:
                    corresponding_lidar_pose = lidar_point
                    distance_of_closest = distance
                    indices_lidar_without_correspond_zed_pose.remove(index_lidar)

            if corresponding_lidar_pose is not None:
                x_lidar = corresponding_lidar_pose.x
                y_lidar = corresponding_lidar_pose.y

                pose = Pose()
                pose.position.x = (x_lidar + x_zed_point) / 2
                pose.position.y = (y_lidar + y_zed_point) / 2
                pose.position.z = -self.lidar_above_floor
                pose_array_to_publish.poses.append(pose)
            else:
                pose = Pose()
                pose.position.x = x_zed_point
                pose.position.y = y_zed_point
                pose.position.z = -self.lidar_above_floor
                pose_array_to_publish.poses.append(pose)

        for index_of_lidar_pose in indices_lidar_without_correspond_zed_pose:
            pose = list_lidar_poses[index_of_lidar_pose]
            x_lidar = pose.position.x
            y_lidar = pose.position.y
            distance = self.get_distance(0, x_lidar, 0, y_lidar)
            if distance_of_most_far_zed_pose is None:
                pose_array_to_publish.poses.append(pose)
            else:
                if distance_of_most_far_zed_pose < distance:
                    pose_array_to_publish.poses.append(pose)

        return pose_array_to_publish


def main(args=None):
    rclpy.init(args=args)
    pose_publisher = FusionAlgorithm()
    rclpy.spin(pose_publisher)
    pose_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
