#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务四：飞到 AIRHUST 文字靶标上方 -> OCR -> 打印 -> 降落在靶标上"""
import cv2
import numpy as np
import pytesseract
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Image

TARGET_X, TARGET_Y, FLY_Z = 1.0, 0.0, 1.0

state = State()
cur_pose = PoseStamped()
bridge = CvBridge()
latest_frame = None


def state_cb(msg):
    global state
    state = msg


def pose_cb(msg):
    global cur_pose
    cur_pose = msg


def image_cb(msg):
    global latest_frame
    latest_frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def recognize(frame):
    if frame is None:
        return None
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    h, w = gray.shape
    crop = gray[h // 2 - 150:h // 2 + 150, w // 2 - 150:w // 2 + 150]
    big = cv2.resize(crop, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
    blur = cv2.GaussianBlur(big, (5, 5), 0)
    _, bw = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    for psm in (6, 7):
        raw = pytesseract.image_to_string(bw, lang="eng", config="--psm %d" % psm)
        txt = " ".join(raw.split()).strip()
        letters = "".join(ch for ch in txt if ch.isalnum()).upper()
        if len(letters) >= 4:
            return txt
    return None


def dist_to(x, y):
    dx = cur_pose.pose.position.x - x
    dy = cur_pose.pose.position.y - y
    return (dx * dx + dy * dy) ** 0.5


def fly_to(pos_pub, pose, rate, x, y, z=FLY_Z, tol=0.2, timeout=25.0):
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    t0 = rospy.Time.now()
    while not rospy.is_shutdown():
        pos_pub.publish(pose)
        rate.sleep()
        if dist_to(x, y) < tol:
            return True
        if (rospy.Time.now() - t0).to_sec() > timeout:
            return False
    return False


def measure(pos_pub, pose, seconds=8.0):
    t0 = rospy.Time.now()
    last_try = -1.0
    while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < seconds:
        pos_pub.publish(pose)
        now = (rospy.Time.now() - t0).to_sec()
        if now - last_try > 0.5:
            last_try = now
            result = recognize(latest_frame)
            if result is not None:
                return result
        rospy.sleep(0.02)
    return None


def main():
    rospy.init_node("vision_task4")
    rospy.Subscriber("/mavros/state", State, state_cb)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, pose_cb)
    rospy.Subscriber("/usb_cam/image_raw", Image, image_cb, queue_size=1)

    pos_pub = rospy.Publisher("/mavros/setpoint_position/local",
                              PoseStamped, queue_size=10)
    rospy.wait_for_service("/mavros/cmd/arming")
    rospy.wait_for_service("/mavros/set_mode")
    arming = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    rate = rospy.Rate(20)
    pose = PoseStamped()
    pose.pose.position.z = FLY_Z
    pose.pose.orientation.w = 1.0

    while not rospy.is_shutdown() and not state.connected:
        rate.sleep()
    print("已连接")

    for _ in range(100):
        pos_pub.publish(pose)
        rate.sleep()

    last = rospy.Time.now()
    while not rospy.is_shutdown():
        if state.mode != "OFFBOARD" and (rospy.Time.now() - last).to_sec() > 3:
            set_mode(custom_mode="OFFBOARD")
            last = rospy.Time.now()
        elif not state.armed and (rospy.Time.now() - last).to_sec() > 3:
            arming(True)
            last = rospy.Time.now()
        pos_pub.publish(pose)
        rate.sleep()
        if state.mode == "OFFBOARD" and state.armed:
            break
    print("已解锁")

    print("到位" if fly_to(pos_pub, pose, rate, TARGET_X, TARGET_Y) else "未到位")
    print("识别结果:", measure(pos_pub, pose, 8.0))

    print("降落")
    set_mode(custom_mode="AUTO.LAND")
    t0 = rospy.Time.now()
    while not rospy.is_shutdown():
        if cur_pose.pose.position.z < 0.2 or (rospy.Time.now() - t0).to_sec() > 30:
            print("结束，高度 %.2f" % cur_pose.pose.position.z)
            break
        rate.sleep()


if __name__ == "__main__":
    main()