import math

import numpy as np
import math as m
import cv2
import pandas as pd
from .transformations import euler_from_matrix
import rclpy
import os
from scipy.spatial.transform import Rotation as R

D_ARRAY_OF_CAMERA = np.asarray([0.0, 0.0, 0.0, 0.0, 0.0])
K_ARRAY_OF_CAMERA = np.asarray([
    (534.3933715820312, 0.0, 626.9910888671875),
    (0.0, 534.3933715820312, 357.4866943359375),
    (0.0, 0.0, 1.0)]
)
CSV_NAME = '20220504_TestDay_Workshop.csv'
NUMBER_OF_POINTS_IN_FILE = 18


def run_calibration():
    number_of_points = NUMBER_OF_POINTS_IN_FILE
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    path_to_csv_file = os.path.join(absolute_path, '..', 'calibrationFiles', CSV_NAME)
    print("")
    print("")
    print("--------- RUN Calibration of File ", CSV_NAME, " ----------------")

    df = pd.read_csv(path_to_csv_file, delimiter=';')
    data_array = df.to_numpy()

    # extract 3D and 2D points from data_array
    points3D = data_array[0:int(number_of_points), 0:3]
    points2D = data_array[number_of_points:2 * number_of_points, 0:2]
    points2D = points2D.astype('float32')

    D = D_ARRAY_OF_CAMERA
    K = K_ARRAY_OF_CAMERA

    # rund solver
    success, rotation_vector, translation_vector, inliers = cv2.solvePnPRansac(
        points3D,
        points2D,
        K,
        D,
        flags=cv2.SOLVEPNP_ITERATIVE,
        useExtrinsicGuess=True
    )

    points2D_reproj = cv2.projectPoints(points3D, rotation_vector,
                                        translation_vector, K, D)[0].squeeze(1)

    assert (points2D_reproj.shape == points2D.shape)
    error = (points2D_reproj - points2D)  # Compute error only over inliers.
    error_inliers = np.zeros(error.shape)

    for i in inliers[:, 0]:
        error_inliers[i, :] = error[i, :]

    rmse = np.sqrt(np.mean(error_inliers[:, 0] ** 2 + error_inliers[:, 1] ** 2))

    # perform refinement
    rotation_vector, translation_vector = cv2.solvePnPRefineLM(points3D[inliers],
                                                               points2D[inliers], K, D,
                                                               rotation_vector, translation_vector)

    # Convert rotation vector to rotation matrix
    rotation_matrix = cv2.Rodrigues(rotation_vector)[0]

    print("")
    print("")
    print("--------- Results of Ransac Algorithm CV2 -----------------")
    print("")
    print('Re-projection error before LM refinement (RMSE) in px: ' + str(rmse))
    print("")
    print("Translation Vektor: ", translation_vector)
    print("")
    print("Rotation Matrix:")
    print(rotation_matrix)
    r = R.from_matrix(rotation_matrix)
    quaternations = r.as_quat()
    print("")
    print("Quaternation: ", quaternations)

    print("")
    # print('euler angles xyz: ', r.as_euler('xyz', degrees=False))
    euler = euler_from_matrix(rotation_matrix)
    print("Euler Rotation Vector: ", euler)

    print("")
    print("ROS Euler: ['" +
          str(translation_vector[0][0]) + "', '" +
          str(translation_vector[1][0]) + "', '" +
          str(translation_vector[2][0]) + "', '" +
          str(euler[0]) + "', '" +
          str(euler[1]) + "', '" +
          str(euler[2]) +  "', 'zed2i_left_camera_frame', 'velodyne']")

    print("ROS Quaternation: ['" +
        str(translation_vector[0][0]) + "', '" +
        str(translation_vector[1][0]) + "', '" +
        str(translation_vector[2][0]) + "', '" +
        str(quaternations[0]) + "', '" +
        str(quaternations[1]) + "', '" +
        str(quaternations[2]) + "', '" +
        str(quaternations[3]) + "', 'zed2i_left_camera_frame', 'velodyne']")

    print("")
    print("")
    print("------------- Result Inverse Transformation -----------------")
    print("")

    transformation_matrix = np.eye(4)
    transformation_matrix[0:3, 0:3] = rotation_matrix
    transformation_matrix[0, 3] = translation_vector[0][0]
    transformation_matrix[1, 3] = translation_vector[1][0]
    transformation_matrix[2, 3] = translation_vector[2][0]
    print("transformation matrix:")
    print(transformation_matrix)
    print("")
    print("transformation matrix inverse:")
    inverse_transformation = np.linalg.inv(transformation_matrix)
    print(inverse_transformation)
    print("")
    print("rotation matrix inverse:")
    rotation_inverse = inverse_transformation[0:3, 0:3]
    print(rotation_inverse)
    print("")
    print("translation inverse:")
    translation_inverse = inverse_transformation[0:3, 3]
    print(translation_inverse)
    euler_inverse = euler_from_matrix(rotation_inverse)
    r = R.from_matrix(rotation_inverse)
    print("")
    print("euler inverse:")
    print(euler_inverse)
    print("")
    print("quaternation inverse")
    quaternations = r.as_quat()
    print(quaternations)
    print("")
    print("ROS Euler: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(euler_inverse[0]) + "', '" +
          str(euler_inverse[1]) + "', '" +
          str(euler_inverse[2]) + "', 'velodyne', 'zed2i_left_camera_frame']")

    print("ROS Quaternation: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(quaternations[0]) + "', '" +
          str(quaternations[1]) + "', '" +
          str(quaternations[2]) + "', '" +
          str(quaternations[3]) + "', 'velodyne', 'zed2i_left_camera_frame']")

    print("")
    print("")
    print("------------- Result Inverse with Rotation -----------------")
    print("")
    rotation_result = Ry(-m.pi/2) * Rx(m.pi/2) * rotation_inverse
    r = R.from_matrix(rotation_result)
    quaternations = r.as_quat()
    euler = euler_from_matrix(rotation_result)

    print("ROS Euler: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(euler[0]) + "', '" +
          str(euler[1]) + "', '" +
          str(euler[2]) + "', 'velodyne', 'zed2i_left_camera_frame']")

    print("ROS Quaternation: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(quaternations[0]) + "', '" +
          str(quaternations[1]) + "', '" +
          str(quaternations[2]) + "', '" +
          str(quaternations[3]) + "', 'velodyne', 'zed2i_left_camera_frame']")

    print("------------- Relation from Camera to Velodyne Result Inverse with Rotation -----------------")
    transformation_matrix = np.eye(4)
    transformation_matrix[0:3, 0:3] = rotation_result
    transformation_matrix[0, 3] = translation_inverse[0]
    transformation_matrix[1, 3] = translation_inverse[1]
    transformation_matrix[2, 3] = translation_inverse[2]
    inverse_transformation = np.linalg.inv(transformation_matrix)
    translation_inverse = inverse_transformation[0:3, 3]
    rotation_matrix_inverse = inverse_transformation[0:3,0:3]
    r = R.from_matrix(rotation_matrix_inverse)
    quaternations = r.as_quat()
    euler = euler_from_matrix(rotation_matrix_inverse)

    print(rotation_matrix_inverse)

    print("ROS Euler: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(euler[0]) + "', '" +
          str(euler[1]) + "', '" +
          str(euler[2]) + "', 'zed2i_left_camera_frame', 'velodyne']")

    print("ROS Quaternation: ['" +
          str(translation_inverse[0]) + "', '" +
          str(translation_inverse[1]) + "', '" +
          str(translation_inverse[2]) + "', '" +
          str(quaternations[0]) + "', '" +
          str(quaternations[1]) + "', '" +
          str(quaternations[2]) + "', '" +
          str(quaternations[3]) + "', 'zed2i_left_camera_frame', 'velodyne']")



def Rx(theta):
    return np.matrix([
        [1, 0, 0],
        [0, m.cos(theta), -m.sin(theta)],
        [0, m.sin(theta), m.cos(theta)]
    ])


def Ry(theta):
    return np.matrix([
        [m.cos(theta), 0, m.sin(theta)],
        [0, 1, 0],
        [-m.sin(theta), 0, m.cos(theta)]
    ])


def Rz(theta):
    return np.matrix([
        [m.cos(theta), -m.sin(theta), 0],
        [m.sin(theta), m.cos(theta), 0],
        [0, 0, 1]
    ])


def main(args=None):
    rclpy.init(args=args)
    run_calibration()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
