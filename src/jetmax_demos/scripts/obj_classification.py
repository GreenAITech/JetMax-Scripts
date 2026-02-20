#!/usr/bin/env python3
import os
import sys
import cv2
import math
import rospy
import time
import numpy as np
from sensor_msgs.msg import Image
import queue
import hiwonder
from yolov5_tensorrt import Yolov5TensorRT
import random
import threading

ROS_NODE_NAME = "virtual_calculator"
DEFAULT_X, DEFAULT_Y, DEFAULT_Z = 0 + 10, 138 + 8.14, 84 + 128.4 - 5
TRT_ENGINE_PATH = os.path.join(sys.path[0], "models/obj_classifcation.trt")
TRT_INPUT_SIZE = 160
TRT_CLASS_NAMES = ('banana', 'potato', 'apple', 'lettuce', 'lemon')
TRT_NUM_CLASSES = 5
COLORS = [(random.randint(0, 255), random.randint(0, 255), random.randint(0, 255)) for i in range(TRT_NUM_CLASSES)]

# 将所有分类又再分为水果和蔬菜
vg = ["potato", "lettuce"]  # 蔬菜
fu = ["banana", "apple", "lemon"]  # 水果

class Classification:
    def __init__(self):
        self.position = DEFAULT_X, DEFAULT_Y, DEFAULT_X
        self.lock = threading.RLock()
        self.fps = 0.0
        self.last_class = 3
        self.args = [0] * 10
        self.count = 0
        self.tic = time.time()
        self.runner = None


state = Classification()

def move_1(name):
    """
    水果搬运过程
    :param name:  水果的名字
    :return:
    """
    # 不同的水果， 有不同的大小， 根据大小有不同的爪子开合程度
    if name == "banana":
        jetmax.set_position((10, -200, 50), 1)
        rospy.sleep(1.2)
        hiwonder.pwm_servo2.set_position(75, 0.1)
        rospy.sleep(1)
    elif name == "lemon":
        jetmax.set_position((10, -200, 50), 1)
        rospy.sleep(1.2)
        hiwonder.pwm_servo2.set_position(70, 0.1)
        rospy.sleep(1)
    elif name == "apple":
        jetmax.set_position((10, -200, 50), 1)
        rospy.sleep(1.2)
        hiwonder.pwm_servo2.set_position(70, 0.1)
        rospy.sleep(1)

    # 前往目标位置
    jetmax.set_position((10, -220, 180), 1)
    rospy.sleep(1.2)
    jetmax.set_position((180, -40, 180), 2)
    rospy.sleep(2.1)
    # 松开爪子
    hiwonder.pwm_servo2.set_position(0, 0.1)
    rospy.sleep(1)
    # 回初位
    jetmax.go_home(2)
    rospy.sleep(2.2)


def move_2(name):
    """
    蔬菜搬运
    :param name:  蔬菜的名字
    :return:
    """
    # 不同的蔬菜， 有不同的大小， 根据大小有不同的爪子开合程度
    if name == "lettuce":
        jetmax.set_position((10, -200, 50), 1)
        rospy.sleep(1.2)
        hiwonder.pwm_servo2.set_position(60, 0.1)
        rospy.sleep(1)
    elif name == "potato":
        jetmax.set_position((10, -200, 50), 1)
        rospy.sleep(1.2)
        hiwonder.pwm_servo2.set_position(70, 0.1)
        rospy.sleep(1)

    # 前往目标位置  
    jetmax.set_position((10, -220, 180), 1)
    rospy.sleep(1)
    jetmax.set_position((-180, -20, 220), 2)
    rospy.sleep(2.1)
    # 松开爪子
    hiwonder.pwm_servo2.set_position(0, 0.1)
    rospy.sleep(1)
    # 回初位
    jetmax.go_home(2)
    rospy.sleep(2.2)
    
def image_proc_a():
    ros_image = image_queue.get(block=True)
    image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data)
    outputs = yolov5.detect(image)
    boxes, confs, classes = yolov5.post_process(image, outputs, 0.6)
    width = image.shape[1]
    height = image.shape[0]
    for box, cls_conf, cls_id in zip(boxes, confs, classes):
        x1 = int(box[0] / TRT_INPUT_SIZE * width)
        y1 = int(box[1] / TRT_INPUT_SIZE * height)
        x2 = int(box[2] / TRT_INPUT_SIZE * width)
        y2 = int(box[3] / TRT_INPUT_SIZE * height)
        card_name = str(TRT_CLASS_NAMES[cls_id])
        cv2.putText(image, card_name + " " + str(float(cls_conf))[:4], (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, COLORS[cls_id], 2)
        cv2.rectangle(image, (x1, y1), (x2, y2), COLORS[cls_id], 2)
        #print(x1, y1, x2, y2, card_name)
        # 这次识别的结果与上次结果相同则增加计数
        if state.last_class == cls_id:
            state.count += 1
        else:
            state.last_class = cls_id
            state.count = 0
        # 计数到一定值认为识别结果可靠
        if state.count > 10 and (state.runner is None or not state.runner.isAlive()):
            # 根据识别的结果判断是否在水果的分类内， 如果在就启动搬运动作，搬运到水果篮中
            if TRT_CLASS_NAMES[cls_id] in fu:
                state.count = 0
                state.runner = threading.Thread(target=move_1, args=(TRT_CLASS_NAMES[state.last_class],), daemon=True)
                state.runner.start()
            # 如果结果在蔬菜分类内就搬运到蔬菜篮中
            elif TRT_CLASS_NAMES[cls_id] in vg:
                state.count = 0
                state.runner = threading.Thread(target=move_2, args=(TRT_CLASS_NAMES[state.last_class],), daemon=True)
                state.runner.start()
            else:
                pass
    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    cv2.imshow(ROS_NODE_NAME, image)
    cv2.waitKey(1)


def image_callback(ros_image):
    try:
        image_queue.put_nowait(ros_image)
    except queue.Full:
        pass


if __name__ == '__main__':
    rospy.init_node(ROS_NODE_NAME, log_level=rospy.DEBUG)
    yolov5 = Yolov5TensorRT(TRT_ENGINE_PATH, TRT_INPUT_SIZE, TRT_NUM_CLASSES)
    jetmax = hiwonder.JetMax()
    hiwonder.pwm_servo2.set_position(0, 0.1)
    rospy.sleep(0.3)
    hiwonder.pwm_servo1.set_position(90, 1)
    jetmax.go_home(2)
    rospy.sleep(2)
    image_queue = queue.Queue(maxsize=1)
    image_sub = rospy.Subscriber('/usb_cam/image_rect_color', Image, image_callback, queue_size=1)  # Subscribe to the camera
    while not rospy.is_shutdown():
        image_proc_a()

