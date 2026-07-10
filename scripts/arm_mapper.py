#! /usr/bin/env python3
import rospy
from arm_pose_follower.msg import ArmVectors
from sensor_msgs.msg import JointState
import numpy as np

def camera_to_ur5(p):
    """相机坐标系 → UR5 基座坐标系
    相机: X=右 Y=下 Z=前(深度)
    UR5:  X=前 Y=左 Z=上
    """
    return np.array([p[2], -p[0], -p[1]])

def callback(msg):
    global pub

    # 相机坐标系下的三点
    s_cam = np.array([msg.shoulder.x, msg.shoulder.y, msg.shoulder.z])
    e_cam = np.array([msg.elbow.x, msg.elbow.y, msg.elbow.z])
    w_cam = np.array([msg.wrist.x, msg.wrist.y, msg.wrist.z])

    # 变换到 UR5 坐标系
    s = camera_to_ur5(s_cam)
    e = camera_to_ur5(e_cam)
    w = camera_to_ur5(w_cam)

    # 以肩为原点
    v1 = e - s   # 上臂向量 (UR5坐标系)
    v2 = w - e   # 前臂向量

    # 关节1: 基座旋转（UR5 XY 平面内的方位角）
    # UR5 joint1 正方向：绕 Z 轴，从 +X 转向 +Y
    joint1 = np.arctan2(v1[1], v1[0])

    # 关节2: 肩部抬升（上臂与水平面的夹角）
    # UR5 零位时手臂竖直向上，水平前伸时 joint2 ≈ -π/2
    r = np.sqrt(v1[0]**2 + v1[1]**2)  # 水平投影长度
    joint2 = np.arctan2(v1[2], r) - np.pi/2  # 减去π/2：让水平前伸对应 joint2=-π/2

    # 关节3: 肘部弯曲（上臂与前臂夹角）
    cos_angle = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
    joint3 = np.arccos(np.clip(cos_angle, -1.0, 1.0))

    rospy.loginfo(f"j1:{np.degrees(joint1):.0f}° j2:{np.degrees(joint2):.0f}° j3:{np.degrees(joint3):.0f}°")

    out = JointState()
    out.header.stamp = rospy.Time.now()
    out.position = [joint1, joint2, joint3, 0.0, 0.0, 0.0]
    pub.publish(out)

def arm_mapper():
    rospy.init_node("arm_mapper_node")
    sub = rospy.Subscriber('/arm_vectors', ArmVectors, callback)
    global pub
    pub = rospy.Publisher('/arm_pose/joint_angles', JointState, queue_size=10)
    rospy.loginfo("arm_mapper 就绪 (坐标变换版)")

if __name__ == "__main__":
    try:
        arm_mapper()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
