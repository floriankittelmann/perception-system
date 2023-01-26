import array
import copy

import cv2
import matplotlib.pyplot as plt
import skimage.filters
import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg as FigureCanvas
from matplotlib.figure import Figure

import sys
import os

from rclpy.impl.rcutils_logger import RcutilsLogger

myDir = os.getcwd()
sys.path.append(myDir)

from pathlib import Path

path = Path(myDir)
a = str(path.parent.absolute())

sys.path.append(a)


class KeyPointExtraction:

    def __init__(self):
        self.stacked_img_cropped_cones_ = None

    def get_img_stacked_cropped_cones(self):
        return self.stacked_img_cropped_cones_

    def center_point_cross_algorithm(self, img, percentage):
        y, x = img.shape[0], img.shape[1]
        shift = int(((percentage * x) / 2))
        x_mean = int(x / 2)
        y_mean = int(y / 2)
        # build cross
        indices_x = [x_mean - 2 * shift, x_mean, x_mean, x_mean - shift, x_mean, x_mean + shift, x_mean, x_mean,
                     x_mean + 2 * shift]
        indices_y = [y_mean, y_mean - 2 * shift, y_mean - shift, y_mean, y_mean, y_mean, y_mean + shift,
                     y_mean + 2 * shift,
                     y_mean]
        return indices_x, indices_y

    def line_algorithm(self, img):
        y, x = img.shape[0], img.shape[1]
        y_mean = int(y / 2)

        margin_left_right = int(y * 0.2)

        indices_x = range(margin_left_right, x - margin_left_right, 1)
        indices_y = []
        for i in range(len(indices_x)):
            indices_y.append(y_mean)
        return indices_x, indices_y

    def line(self, img, save=False):
        keypoints = []
        indices_x, indices_y = self.line_algorithm(img)
        for i, c in enumerate(indices_x):
            keypoints.append(tuple([indices_x[i], indices_y[i]]))
        if save:
            self.print_key_points_to_stacked_img(img, keypoints)
        return keypoints

    def fast_algorithm(self, img, j, save=False):
        fast = cv2.FastFeatureDetector_create(threshold=2, nonmaxSuppression=True)
        # find and draw the keypoints
        kp = fast.detect(img, None)
        kp_new = []
        for c_kp in kp:
            kp_new.append(c_kp.pt)
        if save:
            self.print_key_points_to_stacked_img(img, kp_new)
        return kp_new

    def print_key_points_to_stacked_img(self, img: np, kp_new: array):
        img_picture = copy.deepcopy(img)
        for i, c in enumerate(kp_new):
            img_picture[c[1], c[0], 0] = 0
            img_picture[c[1], c[0], 1] = 0
            img_picture[c[1], c[0], 2] = 255
        height = 100
        width = int(img_picture.shape[0]/(img_picture.shape[1]/height))
        img_picture = cv2.resize(img_picture, (width, height))
        if self.stacked_img_cropped_cones_ is None:
            self.stacked_img_cropped_cones_ = img_picture
        else:
            self.stacked_img_cropped_cones_ = np.hstack((self.stacked_img_cropped_cones_, img_picture))

    def orb_algorithm(self, img, j, save=False):
        orb = cv2.ORB_create()
        orb.setMaxFeatures(25)
        orb.setEdgeThreshold(4)
        orb.setFastThreshold(25)
        orb.setNLevels(5)
        # find and draw the keypoints
        # print(img)
        kp = orb.detect(img, None)
        kp_new = []
        for c_kp in kp:
            kp_new.append(c_kp.pt)
        if save:
            self.print_key_points_to_stacked_img(img, kp_new)
        return kp_new

    def triangle_points_algorithm(self, img, save=False):
        y, x = img.shape[0], img.shape[1]
        middle_x = x / 2

        # build cross
        indices_x = range(0, x, 1)
        keypoints = []
        for index_y in range(1, y):
            for index_x in indices_x:
                if index_y > -(y / middle_x) * index_x + y and index_y > (y / middle_x) * index_x - y:
                    keypoints.append(tuple([index_x, index_y]))
        if save:
            self.print_key_points_to_stacked_img(img, keypoints)
        return keypoints

    def center_point_cross(self, img, save=False):
        percentage = 0.10
        keypoints = []
        indices_x, indices_y = self.center_point_cross_algorithm(img, percentage)
        for i, c in enumerate(indices_x):
            keypoints.append(tuple([indices_x[i], indices_y[i]]))
        if save:
            self.print_key_points_to_stacked_img(img, keypoints)
        return keypoints

    def g_filter(self, img, sigma=6):
        img = skimage.filters.gaussian(img, sigma=sigma, mode='constant', cval=0.0, multichannel=True) * 255
        img = img.astype('uint8')
        return img
