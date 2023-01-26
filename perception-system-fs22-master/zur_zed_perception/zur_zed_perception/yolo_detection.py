import cv2
import torch
import copy

from .preprocessing import preprocess_image
from .yolov5.utils.general import (non_max_suppression, scale_coords, xyxy2xywh, xywh2xyxy)
from .yolov5.utils.general import clip_coords
from .yolov5.utils.torch_utils import select_device, time_sync
from .yolov5.utils.augmentations import letterbox
import os
from cv_bridge import CvBridge
import numpy as np

BLUE_CONE_CLASS = 0
YELLOW_CONE_CLASS = 1
BIG_ORANGE_CONE_CLASS = 2
SMALL_ORANGE_CONE_CLASS = 3


def load_yolo_model(model_type: str = 'nano_best'):
    device = torch.device("cpu" if torch.cuda.is_available() else "cpu")  # chage to cuda:0 on the correct HW
    device = select_device(device)
    absolute_path = os.path.dirname(os.path.abspath(__file__))
    w = absolute_path + "/weights/" + model_type + ".pt"
    path_to_yolov5_submodule = absolute_path + "/yolov5/"
    m = torch.hub.load(path_to_yolov5_submodule, 'custom', path=w, source='local', force_reload=True)
    return m, device


def detect(model, c_img, device, debug=False, save=False, imgsz=1280):
    # Initialize
    half = False
    #imgsz = 1280  # 480 # 640
    augment = False
    conf_thres = 0.25  # .25
    iou_thres = 0.45  # .45
    classes = None
    agnostic_nms = True
    max_det = 1000  # 1000
    cropped_cones = {'classes': [], 'class_names': [], 'cropped_images': [], 'xyxy': []}
    # Load model
    model.to(device)
    stride, names_of_all_classes = 64, [f'class{i}' for i in range(1000)]
    stride = int(model.stride)  # model stride
    names_of_all_classes = model.module.names if hasattr(model, 'module') else model.names  # get class names
    # Padded resize
    # img = c_img
    img = letterbox(c_img, (imgsz, imgsz), stride=stride, auto=True)[0]

    # Convert
    img = preprocess_image(img, device)  # preprocess image
    dt, seen = [0.0, 0.0, 0.0], 0
    t1 = time_sync()
    img = img.to(device)
    if len(img.shape) == 3:
        img = img[None]  # expand for batch dim
    t2 = time_sync()
    dt[0] += t2 - t1
    # predict
    pred = model(img, augment=augment)[0]
    t3 = time_sync()
    dt[1] += t3 - t2
    # NMS
    pred = torch.unsqueeze(pred, 0)
    pred = non_max_suppression(pred, conf_thres, iou_thres, classes, agnostic_nms, max_det=max_det)
    dt[2] += time_sync() - t3

    pred_rescaled = []
    img_with_bounding_boxes = copy.deepcopy(c_img)
    for i, det in enumerate(pred):  # per image
        seen += 1
        # imc = c_img.copy()
        # gn = torch.tensor(c_img.shape)[[1, 0, 1, 0]]  # normalization gain whwh
        if len(det):
            # Rescale boxes from img_size to im0 size
            det[:, :4] = scale_coords(img.shape[2:], det[:, :4], c_img.shape).round()
            pred_rescaled.append(det)
            k = 0
            for *xyxy, conf, cls in reversed(det):
                detected_class_as_int = int(cls)  # integer class
                xyxy = torch.tensor(xyxy).view(-1, 4)
                b = xyxy2xywh(xyxy)  # boxes
                b[:, 2:] = b[:, 2:] * 1.02 + 5  # box wh * gain + pad # gain=1.02, pad=10
                xyxy = xywh2xyxy(b).long()
                clip_coords(xyxy, c_img.shape)
                x1 = int(xyxy[0, 1])
                x2 = int(xyxy[0, 3])
                y1 = int(xyxy[0, 0])
                y2 = int(xyxy[0, 2])
                if debug is True:
                    img_with_bounding_boxes = print_bounding_box_on_image(
                        img_with_bounding_boxes,
                        detected_class_as_int,
                        x1,
                        x2,
                        y1,
                        y2
                    )
                crop = c_img[x1:x2, y1:y2, ::-1]
                if save:
                    cv2.imwrite('./images/cropped_image_' + str(k) + '.png', crop)
                    k = k + 1
                cropped_cones['cropped_images'].append(crop)
                cropped_cones['class_names'].append(names_of_all_classes[detected_class_as_int])
                cropped_cones['classes'].append(detected_class_as_int)
                cropped_cones['xyxy'].append([int(xyxy[0, 0]), int(xyxy[0, 1]), int(xyxy[0, 2]), int(xyxy[0, 3])])
    img_msg = None
    if debug is True:
        cv_bridge = CvBridge()
        img_with_bounding_boxes = img_with_bounding_boxes.astype('uint8')
        img_msg = cv_bridge.cv2_to_imgmsg(img_with_bounding_boxes, encoding="rgb8")
    return cropped_cones, img_msg


def print_bounding_box_on_image(img: np, detected_class: int, x1: int, x2: int, y1: int, y2: int) -> np:
    if detected_class == BLUE_CONE_CLASS:
        # blue color
        img[x1:x2, y1 - 2:y1 + 2, 2] = 255
        img[x1:x2, y2 - 2:y2 + 2, 2] = 255
        img[x1 - 2:x1 + 2, y1:y2, 2] = 255
        img[x2 - 2:x2 + 2, y1:y2, 2] = 255
    elif detected_class == YELLOW_CONE_CLASS:
        # yellow color
        img[x1:x2, y1 - 2:y1 + 2, 0] = 255
        img[x1:x2, y2 - 2:y2 + 2, 0] = 255
        img[x1 - 2:x1 + 2, y1:y2, 0] = 255
        img[x2 - 2:x2 + 2, y1:y2, 0] = 255
        img[x1:x2, y1 - 2:y1 + 2, 1] = 215
        img[x1:x2, y2 - 2:y2 + 2, 1] = 215
        img[x1 - 2:x1 + 2, y1:y2, 1] = 215
        img[x2 - 2:x2 + 2, y1:y2, 1] = 215
    elif detected_class == BIG_ORANGE_CONE_CLASS:
        # red color
        img[x1:x2, y1 - 2:y1 + 2, 0] = 255
        img[x1:x2, y2 - 2:y2 + 2, 0] = 255
        img[x1 - 2:x1 + 2, y1:y2, 0] = 255
        img[x2 - 2:x2 + 2, y1:y2, 0] = 255
    elif detected_class == SMALL_ORANGE_CONE_CLASS:
        # orange color
        img[x1:x2, y1 - 2:y1 + 2, 0] = 255
        img[x1:x2, y2 - 2:y2 + 2, 0] = 255
        img[x1 - 2:x1 + 2, y1:y2, 0] = 255
        img[x2 - 2:x2 + 2, y1:y2, 0] = 255
        img[x1:x2, y1 - 2:y1 + 2, 1] = 140
        img[x1:x2, y2 - 2:y2 + 2, 1] = 140
        img[x1 - 2:x1 + 2, y1:y2, 1] = 140
        img[x2 - 2:x2 + 2, y1:y2, 1] = 140
    else:
        raise Exception("class not allowed")
    return img
