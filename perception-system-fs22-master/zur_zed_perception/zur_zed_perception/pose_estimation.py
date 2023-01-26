import math
import numpy as np
from geometry_msgs.msg import Pose, PoseArray
from cv_bridge import CvBridge
from rclpy.impl.rcutils_logger import RcutilsLogger
from sensor_msgs.msg import Image

from .TransformPointCloud2Helper import TransformPointCloud2Helper
from .keypoint_extraction import KeyPointExtraction


class PoseEstimation:

    def __init__(self, logger: RcutilsLogger):
        self.key_point_extract_ = KeyPointExtraction()
        self.logger = logger

    def get_keypoints(self, cropped_img, i, algorithm='fast', save=False):
        if algorithm == 'fast':
            return self.key_point_extract_.fast_algorithm(cropped_img, i, save)
        elif algorithm == 'orb':
            return self.key_point_extract_.orb_algorithm(cropped_img, i, save)
        elif algorithm == 'center':
            return self.key_point_extract_.center_point_cross(cropped_img, save)
        elif algorithm == 'line':
            return self.key_point_extract_.line(cropped_img, save)

    def transform_keypoints(self, cropped_image_xyxy, keypoints):
        new_keypoints = keypoints
        for i, keypoint in enumerate(keypoints):
            new_keypoints[i] = list(new_keypoints[i])
            keypoint = list(keypoint)
            new_keypoints[i][0] = keypoint[0] + int(cropped_image_xyxy[0] * 1.0)
            new_keypoints[i][1] = keypoint[1] + int(cropped_image_xyxy[1] * 1.0)
            new_keypoints[i] = tuple(new_keypoints[i])
        return new_keypoints

    def pose_estimation_2d(self, list_cropped_cones, img) -> PoseArray:
        f = 1079.2359619140625
        h_camera = 0.88 + 0.15

        x_length_img = img.shape[1]
        y_length_img = img.shape[0]

        x_axis_medium_img_coord = x_length_img / 2
        y_axis_medium_img_coord = y_length_img / 2
        poses_array = PoseArray()
        for cropped_cone in list_cropped_cones['xyxy']:
            # get bounding box data
            x1_img, x2_img, y1_img, y2_img = cropped_cone[0], cropped_cone[2], cropped_cone[1], cropped_cone[3]
            # calculate medium coordinates
            x_medium_cone_img_coord = x1_img + (x2_img - x1_img) / 2
            y_medium_cone_img_coord = y1_img + (y2_img - y1_img) / 2

            # transform in coordinates of ros, medium of img
            z_medium_cone_ros_coord = (y_axis_medium_img_coord - y_medium_cone_img_coord) * 2.0/10**6
            y_medium_cone_ros_coord = (x_axis_medium_img_coord - x_medium_cone_img_coord) * 2.0/10**6

            self.logger.info("z medium: " + str(y_axis_medium_img_coord - y_medium_cone_img_coord) + "px")
            self.logger.info("z medium: " + str(z_medium_cone_ros_coord) + "mikrometer")

            self.logger.info("y medium: " + str(x_axis_medium_img_coord - x_medium_cone_img_coord) + "px")
            self.logger.info("y medium: " + str(y_medium_cone_ros_coord) + "mikrometer")
            height_cone = 0.283

            z1, z2 = self.get2dZPose(z_medium_cone_ros_coord)
            self.logger.info("z1: " + str(z1) + "m; z2: " + str(z2) + "m")
            """
            x_pose = self.get2dXPose(f, z_medium_cone_ros_coord, height_cone)
            y_pose = self.get2dYPose(x_pose, f, y_medium_cone_ros_coord)

            pose = Pose()
            pose.position.x = x_pose
            pose.position.y = y_pose
            pose.position.z = z_pose
            pose.orientation.z = 20.0
            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.w = 0.0
            poses_array.poses.append(pose)"""
        return poses_array

    def get2dXPose(self, f: float, a_z: float, h_cone: float) -> float:

        eightyDegreesInRad = 80.0/360.0*2.0*math.pi
        aboveFractionBar = 1.0 - ((f*math.tan(eightyDegreesInRad)) / a_z) + ((f*h_cone) / (2.0*math.tan(eightyDegreesInRad)*a_z))
        belowFractionBar = 1.0 - ((f*math.tan(eightyDegreesInRad)) / a_z)
        return aboveFractionBar / belowFractionBar

    def get2dYPose(self, x_pose: float, f:float, a_y:float):
        return ((x_pose-1.0)*a_y) / f

    def get2dZPose(self, z_medium_ros_coord: float):
        a = 2.12 * 10**-3
        b = -5.931 * z_medium_ros_coord + 3.05*10**-4
        c = -2.74412 * z_medium_ros_coord
        sqrt = (b**2-4*a*c)
        self.logger.info("sqrt: " + str(sqrt))
        z1 = -b + math.sqrt(sqrt) / (2*a)
        z2 = -b - math.sqrt(sqrt) / (2*a)
        return z1, z2

    def pose_estimation(
            self,
            cropped_cones,
            point_cloud_transformer: TransformPointCloud2Helper,
            save=False,
    ) -> (PoseArray, Image):
        _, transformed_keypoint_list, key_point_img_msg = self.keypoints_from_cropped_images(cropped_cones, 'line', save)
        cloud_point_list = []
        point_cloud = point_cloud_transformer.get_pointcloud2_to_xyz_array(False)
        index_img_point = 0
        for kp in transformed_keypoint_list:
            img = cropped_cones['cropped_images'][index_img_point]
            y_img = img.shape[0]
            max_y_shift = int((y_img / 2) - y_img * 0.05)
            clouds_values = np.zeros((len(kp), 4))
            for i, c in enumerate(kp):
                point_cloud_value = point_cloud[(int(c[1]), int(c[0]))]
                if math.isnan(point_cloud_value[0]) and point_cloud_value[0] == 0:
                    y_index = c[1]
                    while math.isnan(point_cloud_value[0]) and point_cloud_value[0] == 0 and y_index < c[1] + max_y_shift:
                        point_cloud_value = point_cloud[(int(y_index), int(c[0]))]
                        y_index = y_index + 1
                else:
                    clouds_values[i,:] = point_cloud_value
            cloud_point_list.insert(index_img_point, clouds_values)
            index_img_point = index_img_point + 1

        poses_array = PoseArray()
        for points_of_cones in cloud_point_list:
            points_of_cones = np.delete(points_of_cones, 3, axis=1)
            points_of_cones_withoutNan = points_of_cones[~np.isnan(points_of_cones).any(axis=1)]
            points_of_cones_without_zeros = points_of_cones_withoutNan[points_of_cones_withoutNan.any(axis=1) != 0]
            points_of_cones_without_inf = points_of_cones_withoutNan[points_of_cones_withoutNan.any(axis=1) != 0]

            found_points = False
            if points_of_cones_without_zeros.size != 0:
                median_values = np.median(points_of_cones_without_zeros, axis=0)
                x_median = median_values[0]
                y_median = median_values[1]
                z_median = median_values[2]
                if x_median != 0 and \
                        y_median != 0 and \
                        z_median != 0 and \
                        math.isnan(x_median) is False and \
                        math.isnan(y_median) is False and \
                        math.isnan(z_median) is False and \
                        math.isinf(x_median) is False and \
                        math.isinf(y_median) is False and \
                        math.isinf(z_median) is False:
                    pose = Pose()
                    pose.position.x = x_median
                    pose.position.y = y_median
                    pose.position.z = z_median
                    pose.orientation.z = 20.0
                    pose.orientation.x = 0.0
                    pose.orientation.y = 0.0
                    pose.orientation.w = 0.0
                    poses_array.poses.append(pose)
                    found_points = True

            """if found_points is False:
                self.pose_estimation_2d(cropped_cones['cropped_images'][i])"""

        return poses_array, key_point_img_msg

    def pose_estimation_edinbourgh(
            self,
            cropped_cones,
            point_cloud_transformer: TransformPointCloud2Helper,
            alg='fast',
            save=False,
    ) -> (PoseArray, Image):
        _, transformed_keypoint_list, msg_key_points = self.keypoints_from_cropped_images(cropped_cones, alg, save)
        pose_array = PoseArray()
        for list_key_points_per_cropped_picture in transformed_keypoint_list:
            medium_point_index = int(len(list_key_points_per_cropped_picture) / 2)
            one_key_point_coord = list_key_points_per_cropped_picture[medium_point_index]
            x_coord_in_picture = one_key_point_coord[0]
            y_coord_in_picture = one_key_point_coord[1]
            one_key_point_from_point_cloud = point_cloud_transformer.get_single_point_edinbourgh(x_coord_in_picture, y_coord_in_picture)
            if one_key_point_from_point_cloud.shape[0] > 0:
                medium_point_index = int(one_key_point_from_point_cloud.shape[0]/2)
                pose = Pose()
                pose.position.x = one_key_point_from_point_cloud[medium_point_index][0]
                pose.position.y = one_key_point_from_point_cloud[medium_point_index][1]
                pose.position.z = one_key_point_from_point_cloud[medium_point_index][2]
                pose.orientation.x = 0.0
                pose.orientation.y = 0.0
                pose.orientation.z = 0.0
                pose.orientation.w = 0.0
                pose_array.poses.append(pose)
        return pose_array, msg_key_points

    def keypoints_from_cropped_images(self, cropped_cones, alg='fast', save=False):
        keypoint_list = []
        transformed_keypoint_list = []
        for i, cropped_image in enumerate(cropped_cones['cropped_images']):
            kp = self.get_keypoints(cropped_image, i, alg, save)
            keypoint_list.append(kp)
            transformed_keypoint_list.append(self.transform_keypoints(cropped_cones['xyxy'][i], kp))
        img_key_points = self.key_point_extract_.get_img_stacked_cropped_cones()
        if img_key_points is not None:
            cv_bridge = CvBridge()
            img_key_points = img_key_points.astype('uint8')
            img_key_points = cv_bridge.cv2_to_imgmsg(img_key_points, encoding="bgr8")
        return keypoint_list, transformed_keypoint_list, img_key_points

    def pointcloud_list3d_to_distance_list(self, cloud_point_list):
        res_dist = []
        res_dist_x = []
        res_dist_y = []
        res_dist_z = []
        for cp in cloud_point_list:
            dist = []
            dist_x = []
            dist_y = []
            dist_z = []
            for dim3 in cp:
                dist_x.append(dim3[0])
                dist_y.append(dim3[2])
                dist_z.append(dim3[1])
                distance = math.sqrt(dim3[0] * dim3[0] +
                                     dim3[1] * dim3[1] +
                                     dim3[2] * dim3[2])
                dist.append(distance)
            # center of mass
            res_dist.append(np.mean(np.array(dist)))
            res_dist_x.append(np.mean(np.array(dist_x)))
            res_dist_y.append(np.mean(np.array(dist_y)))
            res_dist_z.append(np.mean(np.array(dist_z)))
        return res_dist, {'x': res_dist_x, 'y': res_dist_y, 'z': res_dist_z}

    def pointcloud_list2d_to_distance_list(self, cloud_point_list):
        res_dist = []
        res_dist_x = []
        res_dist_z = []
        for cp in cloud_point_list:
            dist = []
            dist_x = []
            dist_y = []
            for dim3 in cp:
                dist_x.append(dim3[0])
                dist_y.append(dim3[2])
                distance = math.sqrt(dim3[0] * dim3[0] +
                                     dim3[2] * dim3[2])
                dist.append(distance)
            # center of mass
            res_dist.append(np.mean(np.array(dist)))
            res_dist_x.append(np.mean(np.array(dist_x)))
            res_dist_z.append(np.mean(np.array(dist_y)))
        return res_dist, {'x': res_dist_x, 'y': res_dist_z}
