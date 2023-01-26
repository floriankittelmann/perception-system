import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
import os
import csv

PATH_FOR_CSV_OUTPUT_WITHOUT_TRAILING_SLASH = "/home/florian"


class ZurPerceptionEvaluation(Node):

    def __init__(self):
        super().__init__('zur_perception_evaluation')
        poses_topic_lidar = "/lidar_perception/cones/poses"
        poses_topic_zed = "/zed_perception/cones/poses"
        poses_topic_fusion_alg = "/zur_perception/cones/poses"
        self.lidar_sub = self.create_subscription(
            PoseArray,
            poses_topic_lidar,
            self.listener_lidar,
            10)
        self.zed_sub = self.create_subscription(
            PoseArray,
            poses_topic_zed,
            self.listener_zed,
            10)
        self.fusion_sub = self.create_subscription(
            PoseArray,
            poses_topic_fusion_alg,
            self.listener_fusion,
            10)

        self.poses_lidar = PoseArray()
        self.poses_zed = PoseArray()
        self.poses_fusion = PoseArray()

        self.get_logger().info("Timer started")
        self.create_timer(1.0, self.timer_callback)
        self.counter_incoming_msg = 0
        self.last_counter_state = -1

    def listener_lidar(self, msg: PoseArray):
        self.poses_lidar = msg
        self.counter_incoming_msg += 1

    def listener_zed(self, msg: PoseArray):
        self.poses_zed = msg
        self.counter_incoming_msg += 1

    def listener_fusion(self, msg: PoseArray):
        self.poses_fusion = msg
        self.counter_incoming_msg += 1

    def timer_callback(self):
        self.get_logger().info("Callback started")
        if self.last_counter_state == self.counter_incoming_msg and self.counter_incoming_msg != 0:
            self.get_logger().info("Write all csvs")
            self.write_csv_of_all()
        else:
            self.last_counter_state = self.counter_incoming_msg

    def write_csv_of_all(self):
        self.write_csv(self.poses_lidar.poses, 'poses_lidar.csv')
        self.write_csv(self.poses_zed.poses, 'poses_zed.csv')
        self.write_csv(self.poses_fusion.poses, 'poses_fusion.csv')

    def write_csv(self, poses, csv_name):
        path = PATH_FOR_CSV_OUTPUT_WITHOUT_TRAILING_SLASH + '/' + csv_name
        if os.path.exists(path):
            self.get_logger().info("CSV already exist, please make a clean workspace at: " + PATH_FOR_CSV_OUTPUT_WITHOUT_TRAILING_SLASH)
        else:
            self.get_logger().info("Writing CSV")
            with open(path, mode='w') as file:
                writer = csv.writer(file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)
                writer.writerow(['x', 'y', 'z'])
                for i in range(len(poses)):
                    writer.writerow([poses[i].position.x, poses[i].position.y, poses[i].position.z])


def main(args=None):
    rclpy.init(args=args)
    lidar_zed_calibration = ZurPerceptionEvaluation()
    rclpy.spin(lidar_zed_calibration)
    lidar_zed_calibration.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
