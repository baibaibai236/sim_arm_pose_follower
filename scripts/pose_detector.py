#!/usr/bin/env python3
import os
import rospy
import rospkg
from ultralytics import YOLO
import cv2
from sensor_msgs.msg import Image
import message_filters
from arm_pose_follower.msg import ArmVectors
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo
import numpy as np


class PoseDetector:
    """
    YOLO 姿态检测节点。
    订阅 RGB + 深度图，检测右臂肩/肘/手，发布 3D 点位。
    """
    def __init__(self):
        # ---- 自动定位模型文件（不再硬编码路径）----
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('arm_pose_follower')
        model_path = os.path.join(pkg_path, 'scripts', 'yolov8n-pose.pt')

        self.bridge = CvBridge()
        self.model = YOLO(model_path)

        # ---- 发布者 ----
        self.pub = rospy.Publisher("arm_vectors", ArmVectors, queue_size=10)
        self.camera_info = None
        rospy.Subscriber('/camera/depth/camera_info', CameraInfo, self.info_cb)

        # ---- 订阅（时间同步 RGB + 深度）----
        rgb_sub = message_filters.Subscriber('/usb_cam/image_raw', Image)
        depth_sub = message_filters.Subscriber('/camera/depth/image_raw', Image)
        ts = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=1.0
        )
        ts.registerCallback(self.callback)

        rospy.loginfo("pose_detector 就绪，等待消息...")

    def info_cb(self, msg):
        self.fx = msg.P[0]
        self.fy = msg.P[5]
        self.cx = msg.P[2]
        self.cy = msg.P[6]

    def callback(self, rgb_msg, depth_msg):
        if not hasattr(self, 'fx'):
            rospy.logwarn("Camera info not received yet.")
            return

        cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        cv_img = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        results = self.model(cv_img, verbose=False)

        if len(results) > 0:
            cv2.imshow("Annotated Frame", results[0].plot())
            cv2.waitKey(1)

        if len(results) == 0 or results[0].keypoints is None:
            return

        kpts = results[0].keypoints
        if kpts.xy.shape[0] == 0:
            return

        xy = kpts.xy[0]
        conf = kpts.conf[0]
        shoulder = xy[6]
        elbow = xy[8]
        wrist = xy[10]

        if not all(conf[i] > 0.5 for i in [6, 8, 10]):
            return

        # 边界裁剪 + 读深度值
        h, w = cv_depth.shape
        sy = min(max(0, int(shoulder[1])), h - 1)
        sx = min(max(0, int(shoulder[0])), w - 1)
        ey = min(max(0, int(elbow[1])), h - 1)
        ex = min(max(0, int(elbow[0])), w - 1)
        wy = min(max(0, int(wrist[1])), h - 1)
        wx = min(max(0, int(wrist[0])), w - 1)

        shoulder_depth = cv_depth[sy, sx]
        elbow_depth = cv_depth[ey, ex]
        wrist_depth = cv_depth[wy, wx]

        if shoulder_depth == 0 or elbow_depth == 0 or wrist_depth == 0:
            return


        msg = ArmVectors()
        shoulder_Z = shoulder_depth / 1000.0
        elbow_Z = elbow_depth / 1000.0
        wrist_Z = wrist_depth / 1000.0

        msg.shoulder.x = (float(shoulder[0]) - self.cx) * shoulder_Z / self.fx
        msg.shoulder.y = (float(shoulder[1]) - self.cy) * shoulder_Z / self.fy
        msg.shoulder.z = shoulder_Z

        msg.elbow.x = (float(elbow[0]) - self.cx) * elbow_Z / self.fx
        msg.elbow.y = (float(elbow[1]) - self.cy) * elbow_Z / self.fy
        msg.elbow.z = elbow_Z

        msg.wrist.x = (float(wrist[0]) - self.cx) * wrist_Z / self.fx
        msg.wrist.y = (float(wrist[1]) - self.cy) * wrist_Z / self.fy
        msg.wrist.z = wrist_Z

        # 计算手臂向量
        s = np.array([msg.shoulder.x, msg.shoulder.y, msg.shoulder.z])
        e = np.array([msg.elbow.x, msg.elbow.y, msg.elbow.z])
        w = np.array([msg.wrist.x, msg.wrist.y, msg.wrist.z])
        v1 = e - s   # 上臂向量
        v2 = w - e   # 前臂向量
        msg.upper_arm.x, msg.upper_arm.y, msg.upper_arm.z = v1
        msg.forearm.x, msg.forearm.y, msg.forearm.z = v2

        self.pub.publish(msg)

        rospy.loginfo(
            f"S:{msg.shoulder.x:.3f},{msg.shoulder.y:.3f},{msg.shoulder.z:.3f}  "
            f"E:{msg.elbow.x:.3f},{msg.elbow.y:.3f},{msg.elbow.z:.3f}  "
            f"W:{msg.wrist.x:.3f},{msg.wrist.y:.3f},{msg.wrist.z:.3f}  "
            f"Upper Arm:{msg.upper_arm.x:.3f},{msg.upper_arm.y:.3f},{msg.upper_arm.z:.3f}  "
            f"Forearm:{msg.forearm.x:.3f},{msg.forearm.y:.3f},{msg.forearm.z:.3f}"
        )


if __name__ == "__main__":
    rospy.init_node("pose_detector_node")
    node = PoseDetector()
    rospy.spin()
