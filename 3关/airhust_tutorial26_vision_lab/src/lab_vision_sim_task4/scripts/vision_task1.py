#!/usr/bin/env python3
import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

state = State()
cur_pose = PoseStamped()
bridge = CvBridge()
last_color = None
frame_count = 0

RANGES = {
    "red":   ((0, 0, 150),   (90, 90, 255)),
    "green": ((0, 150, 0),   (90, 255, 90)),
    "blue":  ((150, 0, 0),   (255, 90, 90)),
}

def state_cb(msg):
    global state
    state = msg

def pose_cb(msg):
    global cur_pose
    cur_pose = msg

def center_color(frame, half=40):
    h, w = frame.shape[:2]
    crop = frame[h // 2 - half:h // 2 + half, w // 2 - half:w // 2 + half]
    best, best_n = None, 0
    for name, (lo, hi) in RANGES.items():
        mask = cv2.inRange(crop, np.array(lo), np.array(hi))
        n = int((mask == 255).sum())
        if n > best_n:
            best, best_n = name, n
    return best, best_n

def on_image(msg):
    global last_color, frame_count
    frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
    color, n = center_color(frame)
    if color is not None and n > 200:
        last_color = color
    frame_count += 1
    if frame_count % 30 == 0:
        print("图像", frame.shape, "中心:", last_color)

def dist_to(x, y):
    dx = cur_pose.pose.position.x - x
    dy = cur_pose.pose.position.y - y
    return (dx * dx + dy * dy) ** 0.5

def fly_to(pos_pub, pose, rate, x, y, z=1.5, tol=0.2, timeout=20.0):
    """飞到 (x,y)，飞行中持续发目标；到点或超时返回"""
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

def measure(pos_pub, pose, seconds=2.0):
    """悬停并读数；期间持续发目标，不能停"""
    global last_color
    last_color = None
    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < seconds:
        pos_pub.publish(pose)
        rospy.sleep(0.05)
    return last_color

def main():
    rospy.init_node("vision_task1")
    rospy.Subscriber("/mavros/state", State, state_cb)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, pose_cb)
    rospy.Subscriber("/usb_cam/image_raw", Image, on_image, queue_size=1)

    pos_pub = rospy.Publisher("/mavros/setpoint_position/local",
                              PoseStamped, queue_size=10)
    rospy.wait_for_service("/mavros/cmd/arming")
    rospy.wait_for_service("/mavros/set_mode")
    arming = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    rate = rospy.Rate(20)

    pose = PoseStamped()
    pose.pose.position.z = 1.5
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
    print("已解锁，开始任务")

    # 依次飞三个点：红 (1,-1)、绿 (1,0)、蓝 (1,1)
    targets = [(1.0, -1.0, "red"), (1.0, 0.0, "green"), (1.0, 1.0, "blue")]
    for tx, ty, expect in targets:
        ok = fly_to(pos_pub, pose, rate, tx, ty)
        color = measure(pos_pub, pose, 2.0)
        print("目标(%.1f,%.1f) 期望 %-5s 实测 %-5s %s"
              % (tx, ty, expect, color, "到位" if ok else "超时未到"))

    # 最后在蓝色上方降落
    print("降落到蓝色色块上")
    set_mode(custom_mode="AUTO.LAND")
    t0 = rospy.Time.now()
    while not rospy.is_shutdown():
        if cur_pose.pose.position.z < 0.2:
            print("已降落，高度 %.2f" % cur_pose.pose.position.z)
            break
        if (rospy.Time.now() - t0).to_sec() > 30:
            print("降落超时，当前高度 %.2f" % cur_pose.pose.position.z)
            break
        rate.sleep()

if __name__ == "__main__":
    main()