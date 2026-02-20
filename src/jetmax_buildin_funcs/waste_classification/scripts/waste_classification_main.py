#!/usr/bin/env python3
import os
import sys
import cv2
import math
import rospy
import numpy as np
import threading
import queue
import hiwonder
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool, SetBoolResponse, SetBoolRequest
from std_srvs.srv import Trigger, TriggerResponse, TriggerRequest
from std_srvs.srv import Empty
from std_msgs.msg import Bool
from jetmax_control.msg import SetServo
from yolov5_tensorrt import Yolov5TensorRT

ROS_NODE_NAME = "waste_classification"

# 垃圾分类模型
TRT_ENGINE_PATH = os.path.join(sys.path[0], "waste_v5_160.trt")
# 模型输入尺寸
TRT_INPUT_SIZE = 160
# 模型所有分类名称
TRT_CLASS_NAMES = ('Banana Peel', 'Broken Bones', 'Cigarette End', 'Disposable Chopsticks',
                   'Ketchup', 'Marker', 'Oral Liquid Bottle', 'Plate',
                   'Plastic Bottle', 'Storage Battery', 'Toothbrush', 'Umbrella')
# 模型分类个数
TRT_NUM_CLASSES = 12

# 不同垃圾对应的类型
WASTE_CLASSES = {
    'food_waste': ('Banana Peel', 'Broken Bones', 'Ketchup'),
    'hazardous_waste': ('Marker', 'Oral Liquid Bottle', 'Storage Battery'),
    'recyclable_waste': ('Plastic Bottle', 'Toothbrush', 'Umbrella'),
    'residual_waste': ('Plate', 'Cigarette End', 'Disposable Chopsticks'),
}

# 框出识别结果时不同类型垃圾有不同的颜色
COLORS = {
    'recyclable_waste': (0, 0, 255),
    'hazardous_waste': (255, 0, 0),
    'food_waste': (0, 255, 0),
    'residual_waste': (80, 80, 80)
}

# 不同类型垃圾有不同的放置位置
TARGET_POSITIONS = {
    'recyclable_waste': (163, -70, 65, 65),
    'hazardous_waste': (163, -23, 65, 85),
    'food_waste': (163, -23 + 52, 65, 100),
    'residual_waste': (163, -23 + 52 * 2, 65, 118)
}


"""
将像素坐标转换为世界坐标
"""
def camera_to_world(cam_mtx, r, t, img_points):
    inv_k = np.asmatrix(cam_mtx).I
    r_mat = np.zeros((3, 3), dtype=np.float64)
    cv2.Rodrigues(r, r_mat)
    # invR * T
    inv_r = np.asmatrix(r_mat).I  # 3*3
    transPlaneToCam = np.dot(inv_r, np.asmatrix(t))  # 3*3 dot 3*1 = 3*1
    world_pt = []
    coords = np.zeros((3, 1), dtype=np.float64)
    for img_pt in img_points:
        coords[0][0] = img_pt[0][0]
        coords[1][0] = img_pt[0][1]
        coords[2][0] = 1.0
        worldPtCam = np.dot(inv_k, coords)  # 3*3 dot 3*1 = 3*1
        # [x,y,1] * invR
        worldPtPlane = np.dot(inv_r, worldPtCam)  # 3*3 dot 3*1 = 3*1
        # zc
        scale = transPlaneToCam[2][0] / worldPtPlane[2][0]
        # zc * [x,y,1] * invR
        scale_worldPtPlane = np.multiply(scale, worldPtPlane)
        # [X,Y,Z]=zc*[x,y,1]*invR - invR*T
        worldPtPlaneReproject = np.asmatrix(scale_worldPtPlane) - np.asmatrix(transPlaneToCam)  # 3*1 dot 1*3 = 3*3
        pt = np.zeros((3, 1), dtype=np.float64)
        pt[0][0] = worldPtPlaneReproject[0][0]
        pt[1][0] = worldPtPlaneReproject[1][0]
        pt[2][0] = 0
        world_pt.append(pt.T.tolist())
    return world_pt


class WasteClassification:
    def __init__(self):
        self.lock = threading.RLock()
        self.is_running = False
        self.moving_box = None
        self.image_sub = None
        self.heartbeat_timer = None
        self.runner = None
        self.count = 0
        self.camera_params = None
        self.K = None
        self.R = None
        self.T = None

    """
    重置相关变量
    """
    def reset(self):
        self.is_running = False
        self.moving_box = None
        self.image_sub = None
        self.heartbeat_timer = None
        self.runner = None
        self.count = 0

    """
    读取相机参数
    """
    def load_camera_params(self):
        self.camera_params = rospy.get_param('/camera_cal/card_params', self.camera_params)
        if self.camera_params is not None:
            self.K = np.array(self.camera_params['K'], dtype=np.float64).reshape(3, 3)
            self.R = np.array(self.camera_params['R'], dtype=np.float64).reshape(3, 1)
            self.T = np.array(self.camera_params['T'], dtype=np.float64).reshape(3, 1)


"""
吸取垃圾卡片并放到目标位置
"""
def moving():
    try:
        c_x, c_y, waste_class_name = state.moving_box # 要搬运的卡片的位置和分类类型
        cur_x, cur_y, cur_z = jetmax.position # 机械臂当前位置

        # 将卡片的像素坐标转换为相对于吸嘴的物理坐标
        x, y, _ = camera_to_world(state.K, state.R, state.T, np.array([c_x, c_y]).reshape((1, 1, 2)))[0][0]
        print("dist", x, y)
        # 控速， 140mm/s的速度从当期位置移动到卡片上方140mm位置的用时
        t = math.sqrt(x * x + y * y + 140 * 140) / 140

        # 卡片相对于机械臂基座的坐标
        new_x, new_y = cur_x + x, cur_y + y
        nn_new_x = new_x + 15

        # 机械臂在卡片位置时，机械臂相对于初始位置（中轴）的偏移角度
        # 后面我们用小舵机旋转相同角度来抵消这个偏移，使放置时的角度跟吸起时的角度一样
        arm_angle = math.atan(new_y / new_x) * 180 / math.pi
        if arm_angle > 0:
            arm_angle = (90 - arm_angle)
        elif arm_angle < 0:
            arm_angle = (-90 - arm_angle)
        else:
            pass

        # 机械臂去到卡片上方
        jetmax.set_position((nn_new_x, new_y, 70), t)
        rospy.sleep(t)
        jetmax.set_position((new_x, new_y, 70), 0.3)
        rospy.sleep(0.4)

        # 吸起卡片
        sucker.set_state(True)
        jetmax.set_position((new_x, new_y, 50 - 4), 0.8)
        rospy.sleep(0.85)

        x, y, z, angle = TARGET_POSITIONS[waste_class_name]
        cur_x, cur_y, cur_z = jetmax.position
        jetmax.set_position((cur_x, cur_y, 140), 0.8)
        rospy.sleep(0.8)

        # 机械臂到目标位置
        hiwonder.pwm_servo1.set_position(angle + arm_angle, 0.1)
        cur_x, cur_y, cur_z = jetmax.position
        t = math.sqrt((cur_x - x) ** 2 + (cur_y - y) ** 2) / 160
        jetmax.set_position((x, y, 120), t)
        rospy.sleep(t)
        jetmax.set_position((x, y, 120), 0.3)
        rospy.sleep(0.4)

        jetmax.set_position((x, y, z), 0.8)
        rospy.sleep(0.8)

        # 放下卡片
        sucker.release(3)
        jetmax.set_position((x, y, z + 50), 0.8)
        rospy.sleep(0.3)
        hiwonder.pwm_servo1.set_position(90, 0.5)
        rospy.sleep(0.8)

    finally:
        cur_x, cur_y, cur_z = jetmax.position
        # 计算140mm/s的速度从当前位置回到初始位置时间
        t = math.sqrt((cur_x - jetmax.ORIGIN[0]) ** 2 + (cur_y - jetmax.ORIGIN[1]) ** 2) / 140
        hiwonder.pwm_servo1.set_position(90, 0.5) # 小舵机复位
        # 回去初始位置
        jetmax.go_home(t)
        rospy.sleep(t + 0.2)
        # 清理标志，开始下一次识别搬运
        state.moving_box = None
        state.runner = None
        print("FINISHED")


def image_proc():
    # 从队列中获取新的图像
    ros_image = image_queue.get(block=True)
    # 是否正在搬运，如果正在搬运就直接返回
    if state.is_running is False or state.runner is not None:
        image_pub.publish(ros_image) # 原始图像直接发布
        return
    # 将ros图像转换为 opencv 图像
    image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data)
    outputs = yolov5.detect(image) # yolov5 进行识别
    boxes, confs, classes = yolov5.post_process(image, outputs, 0.65) # 对网络输出结果进行后处理
    width = image.shape[1]
    height = image.shape[0]
    cards = []
    for box, cls_conf, cls_id in zip(boxes, confs, classes):
        # 将结果映射回原图坐标
        x1 = int(box[0] / TRT_INPUT_SIZE * width)
        y1 = int(box[1] / TRT_INPUT_SIZE * height)
        x2 = int(box[2] / TRT_INPUT_SIZE * width)
        y2 = int(box[3] / TRT_INPUT_SIZE * height)
        waste_name = TRT_CLASS_NAMES[cls_id] # 获取垃圾名字
        waste_class_name = ''
        for k, v in WASTE_CLASSES.items(): # 获取这个垃圾对应的分类
            if waste_name in v:
                waste_class_name = k
                break
        cards.append((cls_conf, x1, y1, x2, y2, waste_class_name)) # 存起来已经识别到的卡片
        # 画面上框出卡片及相应的名称等数据的显示
        image = cv2.putText(image, waste_name + " " + str(float(cls_conf))[:4], (x1, y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, COLORS[waste_class_name], 2)
        # 不同分类的垃圾用不同的COLOR
        image = cv2.rectangle(image, (x1, y1), (x2, y2), COLORS[waste_class_name], 3)

    # 没有识别到就清除相应标志，重新识别
    if len(cards) == 0:
        state.count = 0
        state.moving_box = None
    # 识别到
    else:
        # 上一帧没有识别到
        if state.moving_box is None:
            moving_box = max(cards, key=lambda card: card[0]) # 找出所有识别到的卡片中概率最大的卡片
            conf, x1, y1, x2, y2, waste_class_name = moving_box 
            c_x, c_y = (x1 + x2) / 2, (y1 + y2) / 2 
            state.moving_box = c_x, c_y, waste_class_name # 存储这张概率最大的卡片作为将要搬运的目标卡片
        # 上一帧有识别到
        else:
            # 找出帧中距离上帧识别到的卡片最近的卡片
            l_c_x, l_c_y, l_waste_class_name = state.moving_box
            moving_box = min(cards, key=lambda card: math.sqrt((l_c_x - card[1]) ** 2 + (l_c_y - card[2]) ** 2))

            conf, x1, y1, x2, y2, waste_class_name = moving_box
            c_x, c_y = (x1 + x2) / 2, (y1 + y2) / 2

            # 框出
            image = cv2.rectangle(image, (x1, y1), (x2, y2), (255, 255, 255), 6)
            image = cv2.circle(image, (int(c_x), int(c_y)), 1, (255, 255, 255), 10)

            # 如果距离过大就认为误识别， 清理相关标志重新正确开始计数
            if math.sqrt((l_c_x - c_x) ** 2 + (l_c_y - c_y) ** 2) > 30:
                state.count = 0
            else:
                c_x = l_c_x * 0.2 + c_x * 0.8
                c_y = l_c_y * 0.2 + c_y * 0.8
                state.count += 1
            state.moving_box = c_x, c_y, waste_class_name
            # 超过50次正确识别，就认为可靠，开始搬运
            if state.count > 50:
                state.count = 0
                state.runner = threading.Thread(target=moving, daemon=True)
                state.runner.start()
    # 发布结果画面
    rgb_image = image.tostring()
    ros_image.data = rgb_image
    image_pub.publish(ros_image)

"""
相机画面topic的回调
只会将接收到的画面推入队列
"""
def image_callback(ros_image):
    try:
        image_queue.put_nowait(ros_image)
    except queue.Full:
        pass


"""
进入服务
订阅相机topic, 但是不进行识别
"""
def enter_func(msg):
    rospy.loginfo("enter")
    exit_func(msg)
    jetmax.go_home()
    state.reset()
    state.load_camera_params()
    state.image_sub = rospy.Subscriber('/usb_cam/image_rect_color', Image, image_callback)
    return TriggerResponse(success=True)


"""
退出服务
取消对相机topic的订阅
"""
def exit_func(msg):
    rospy.loginfo("exit")
    state.is_running = False
    try:
        state.heartbeat_timer.cancel()
    except:
        pass
    if isinstance(state.runner, threading.Thread):
        state.runner.join()
    if isinstance(state.image_sub, rospy.Subscriber):
        rospy.loginfo('unregister image')
        state.image_sub.unregister()
    rospy.ServiceProxy('/jetmax/go_home', Empty)()
    rospy.Publisher('/jetmax/end_effector/sucker/command', Bool, queue_size=1).publish(data=False)
    rospy.Publisher('/jetmax/end_effector/servo1/command', SetServo, queue_size=1).publish(data=90, duration=0.5)
    return TriggerResponse(success=True)


"""
启动识别搬运
"""
def set_running(msg: SetBoolRequest):
    if msg.data:
        rospy.loginfo("start running")
        state.is_running = True
    else:
        rospy.loginfo("stop running")
        state.is_running = False
    return SetBoolResponse(success=True)


def heartbeat_timeout_cb():
    rospy.loginfo('heartbeat timeout. exiting...')
    rospy.ServiceProxy('/%s/exit' % ROS_NODE_NAME, Trigger)


def heartbeat_srv_cb(msg: SetBoolRequest):
    rospy.logdebug("Heartbeat")
    try:
        state.heartbeat_timer.cancel()
    except:
        pass
    if msg.data:
        state.heartbeat_timer = threading.Timer(5, heartbeat_timeout_cb)
        state.heartbeat_timer.start()
    return SetBoolResponse(success=msg.data)


if __name__ == '__main__':
    rospy.init_node(ROS_NODE_NAME, log_level=rospy.DEBUG) # 初始化节点
    image_queue = queue.Queue(maxsize=2)
    state = WasteClassification()
    state.load_camera_params() # 读取相机参数
    if state.camera_params is None:
        rospy.logerr("Can not load camera parameters")
        sys.exit(-1)

    # 机器人控制接口
    jetmax = hiwonder.JetMax() # 机械臂
    sucker = hiwonder.Sucker() # 吸嘴
    
    # yolov5 识别器
    yolov5 = Yolov5TensorRT(TRT_ENGINE_PATH, TRT_INPUT_SIZE, TRT_NUM_CLASSES)

    # 相关 topic 的订阅/发布注册， 服务注册
    image_pub = rospy.Publisher('/%s/image_result' % ROS_NODE_NAME, Image, queue_size=1)  # register result image pub
    enter_srv = rospy.Service('/%s/enter' % ROS_NODE_NAME, Trigger, enter_func)
    exit_srv = rospy.Service('/%s/exit' % ROS_NODE_NAME, Trigger, exit_func)
    running_srv = rospy.Service('/%s/set_running' % ROS_NODE_NAME, SetBool, set_running)
    heartbeat_srv = rospy.Service('/%s/heartbeat' % ROS_NODE_NAME, SetBool, heartbeat_srv_cb)
    while True:
        try:
            image_proc() # 循环处理图片
            if rospy.is_shutdown():
                break
        except Exception as e:
            rospy.logerr(e)
            break
