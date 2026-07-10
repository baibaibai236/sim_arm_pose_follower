function sysCall_init()
    sub = simROS.subscribe('/arm_pose/joint_angles', 'sensor_msgs/JointState', 'jointAnglesCallback')

    joint1 = sim.getObjectHandle('UR5_joint1')
    joint2 = sim.getObjectHandle('UR5_joint2')
    joint3 = sim.getObjectHandle('UR5_joint3')
    joint4 = sim.getObjectHandle('UR5_joint4')
    joint5 = sim.getObjectHandle('UR5_joint5')
    joint6 = sim.getObjectHandle('UR5_joint6')

    targetAngles = {0, 0, 0, 0, 0, 0}
    hasNew = false

    print("UR5 ROS 控制就绪")
end

function jointAnglesCallback(msg)
    -- JointState.position 就是 float64[] 数组
    targetAngles[1] = msg.position[1]
    targetAngles[2] = msg.position[2]
    targetAngles[3] = msg.position[3]
    targetAngles[4] = msg.position[4]
    targetAngles[5] = msg.position[5]
    targetAngles[6] = msg.position[6]
    hasNew = true
end

function sysCall_actuation()
    if hasNew then
        sim.setJointTargetPosition(joint1, targetAngles[1])
        sim.setJointTargetPosition(joint2, targetAngles[2])
        sim.setJointTargetPosition(joint3, targetAngles[3])
        sim.setJointTargetPosition(joint4, targetAngles[4])
        sim.setJointTargetPosition(joint5, targetAngles[5])
        sim.setJointTargetPosition(joint6, targetAngles[6])
        hasNew = false
    end
end
