import copy

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, Image
import numpy as np


class ZurPerceptionTimeEvaluation(Node):

    def __init__(self):
        super().__init__('zur_zed_time_evaluation')
        self.N = 100  # nof of measurements to do
        self.measurements = []

        zed_poses_topic = "/zed_perception/cones/poses"
        lidar_poses_topic = "/lidar_perception/cones/poses"

        fusion_lidar_poses_topic = "/zur_perception/evaluation/fusion/lidar_poses"
        fusion_zed_poses_topic = "/zur_perception/evaluation/fusion/zed_poses"

        fusion_node_perception_poses_topic = "/zur_perception/cones/poses"

        self.has_sent_zed_msgs = False
        self.zed_poses_msg = None
        self.lidar_poses_msg = None

        self.sent_time_of_msgs = None

        self.zed_poses_sub = self.create_subscription(
            PoseArray,
            zed_poses_topic,
            self.listener_point_cloud_zed,
            10)
        self.lidar_poses_sub = self.create_subscription(
            PoseArray,
            lidar_poses_topic,
            self.listener_lidar_poses,
            10)

        self.publisher_lidar_poses = self.create_publisher(PoseArray, fusion_lidar_poses_topic, 10)
        self.publisher_zed_poses = self.create_publisher(PoseArray, fusion_zed_poses_topic, 10)
        self.fusion_poses_sub = self.create_subscription(
            PoseArray,
            fusion_node_perception_poses_topic,
            self.listener_poses,
            10)

        self.get_logger().info("Timer started")
        self.create_timer(0.1, self.timer_callback)

    def listener_poses(self, msg: PoseArray):
        if len(self.measurements) >= self.N:
            self.get_logger().info("Nof measurements done: " + str(len(self.measurements)))
            self.get_logger().info("mean value in ns: " + str(np.array(self.measurements).mean()))
            self.get_logger().info("std deviation in ns: " + str(np.array(self.measurements).std()))
            self.get_logger().info("sucessfully measured processing time")
            rclpy.shutdown()

        if self.sent_time_of_msgs is not None and self.has_sent_zed_msgs == True \
                and msg.header.stamp.sec == self.sent_time_of_msgs.to_msg().sec:
            current_time = self.get_clock().now()
            result = current_time.nanoseconds - self.sent_time_of_msgs.nanoseconds
            self.measurements.append(result)
            self.get_logger().info("Timestamp received msgs: " + str(self.sent_time_of_msgs.to_msg().sec))
            self.get_logger().info(
                "measurement " + str(len(self.measurements)) + " -> time evaluated in ns: " + str(result))
            self.has_sent_zed_msgs = False

    def listener_lidar_poses(self, msg: PoseArray):
        self.lidar_poses_msg = msg

    def listener_point_cloud_zed(self, msg: PoseArray):
        self.zed_poses_msg = msg

    def timer_callback(self):
        now = self.get_clock().now()
        if (self.sent_time_of_msgs is None or self.sent_time_of_msgs.to_msg().sec != now.to_msg().sec) \
                and self.has_sent_zed_msgs is False \
                and self.zed_poses_msg is not None \
                and self.lidar_poses_msg is not None:
            self.sent_time_of_msgs = now

            zed_poses = copy.deepcopy(self.zed_poses_msg)
            lidar_poses = copy.deepcopy(self.lidar_poses_msg)

            zed_poses.header.stamp = self.sent_time_of_msgs.to_msg()
            lidar_poses.header.stamp = self.sent_time_of_msgs.to_msg()

            self.publisher_zed_poses.publish(zed_poses)
            self.publisher_lidar_poses.publish(lidar_poses)

            self.get_logger().info("Msg to ZED are sent - Timestamp of current msgs: "
                                   + str(zed_poses.header.stamp.sec) + " "
                                   + str(lidar_poses.header.stamp.sec))
            self.has_sent_zed_msgs = True


def main(args=None):
    rclpy.init(args=args)
    lidar_zed_calibration = ZurPerceptionTimeEvaluation()
    rclpy.spin(lidar_zed_calibration)
    lidar_zed_calibration.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
