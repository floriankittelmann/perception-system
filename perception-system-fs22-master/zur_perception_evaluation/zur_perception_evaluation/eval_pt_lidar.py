import copy

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, Image
import numpy as np


class ZurLidarTimeEvaluation(Node):

    def __init__(self):
        super().__init__('zur_lidar_time_evaluation')
        self.N = 100  # nof of measurements to do
        self.measurements = []

        lidar_point_cloud_topic = "/velodyne_points"

        lidar_node_point_cloud_topic = "/zur_perception/evaluation/lidar/pointcloud"
        lidar_node_perception_poses_topic = "/lidar_perception/cones/poses"

        self.has_sent_msgs = False
        self.lidar_point_cloud_msg = None

        self.sent_time_of_msgs = None

        self.lidar_point_cloud_sub = self.create_subscription(
            PointCloud2,
            lidar_point_cloud_topic,
            self.listener_point_cloud_lidar,
            10)

        self.publisher_lidar_point_cloud = self.create_publisher(PointCloud2, lidar_node_point_cloud_topic, 10)

        self.lidar_poses_sub = self.create_subscription(
            PoseArray,
            lidar_node_perception_poses_topic,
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

        if self.sent_time_of_msgs is not None and self.has_sent_msgs is True \
                and msg.header.stamp.sec == self.sent_time_of_msgs.to_msg().sec:
            current_time = self.get_clock().now()
            result = current_time.nanoseconds - self.sent_time_of_msgs.nanoseconds
            self.measurements.append(result)
            self.get_logger().info("Timestamp received msgs: " + str(self.sent_time_of_msgs.to_msg().sec))
            self.get_logger().info("measurement " + str(len(self.measurements)) + " -> time evaluated in ns: " + str(result))
            self.has_sent_msgs = False

    def listener_point_cloud_lidar(self, msg: PointCloud2):
        self.lidar_point_cloud_msg = msg

    def timer_callback(self):
        now = self.get_clock().now()
        if (self.sent_time_of_msgs is None or self.sent_time_of_msgs.to_msg().sec != now.to_msg().sec) \
                and self.has_sent_msgs is False and self.lidar_point_cloud_msg is not None:
            self.sent_time_of_msgs = now
            lidar_point_cloud = copy.deepcopy(self.lidar_point_cloud_msg)
            lidar_point_cloud.header.stamp = self.sent_time_of_msgs.to_msg()
            self.publisher_lidar_point_cloud.publish(lidar_point_cloud)
            self.get_logger().info(
                "Msg to LiDAR are sent - Timestamp of current msgs: " + str(lidar_point_cloud.header.stamp.sec))
            self.has_sent_msgs = True


def main(args=None):
    rclpy.init(args=args)
    lidar_zed_calibration = ZurLidarTimeEvaluation()
    rclpy.spin(lidar_zed_calibration)
    lidar_zed_calibration.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
