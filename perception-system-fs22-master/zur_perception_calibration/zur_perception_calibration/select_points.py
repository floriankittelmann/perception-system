import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
import matplotlib.pyplot as plt

PATH_TO_SAVE_IMG_WITH_TRAILING_SLASH = '/home/florian/'


class LidarZedCalibrationNode(Node):

    def __init__(self):
        super().__init__('lidar_zed_calibration')
        zed_camera_topic = '/zed2i/zed_node/rgb/image_rect_color'
        self.current_picture = None
        self.last_picture = None
        self.current_img_index = 0
        self.last_img_index_check = 0
        self.has_already_printed = False
        self.image_i = 0
        self.cv_bridge = CvBridge()
        self.create_subscription(Image, zed_camera_topic, self.callback_camera_topic, 10)
        self.get_logger().info("Timer started")
        self.create_timer(1.0, self.timer_callback)

    def callback_camera_topic(self, msg: Image):
        self.has_already_printed = False
        self.current_img_index = self.current_img_index + 1
        if self.current_img_index > 5000:
            self.current_img_index = 0
        self.current_picture = self.cv_bridge.imgmsg_to_cv2(msg, 'rgb8')

    def timer_callback(self):
        if self.last_img_index_check == self.current_img_index \
                and self.has_already_printed is False \
                and self.current_picture is not None:
            self.has_already_printed = True
            file_name = (PATH_TO_SAVE_IMG_WITH_TRAILING_SLASH + 'calibration_img_%d.png' % self.image_i)
            plt.imsave(file_name, self.current_picture)
            plt.close()
            self.get_logger().info("Successfully saved image on: " + file_name)
            self.image_i = self.image_i + 1
        else:
            self.last_img_index_check = self.current_img_index


def main(args=None):
    rclpy.init(args=args)
    lidar_zed_calibration = LidarZedCalibrationNode()
    rclpy.spin(lidar_zed_calibration)
    lidar_zed_calibration.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
