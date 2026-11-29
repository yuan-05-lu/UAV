#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
EGO /planning/pos_cmd -> MAVROS setpoint_raw/local @ 100 Hz.
Always streams setpoints for OFFBOARD (hover until planning, then track pos_cmd).
"""
import rospy
from geometry_msgs.msg import PoseStamped
from quadrotor_msgs.msg import PositionCommand
from mavros_msgs.msg import PositionTarget


class PosCmdBridge:
    def __init__(self):
        rospy.init_node("poscmd_bridge_to_px4")

        self.hover_x = rospy.get_param("~hover_x", 0.0)
        self.hover_y = rospy.get_param("~hover_y", 0.0)
        self.hover_z = rospy.get_param("~hover_z", 1.5)
        self.hover_yaw = rospy.get_param("~hover_yaw", 0.0)
        self.seed_from_local = rospy.get_param("~seed_from_local", True)
        self.timeout = rospy.get_param("~timeout", 3.0)

        self.tracking_planner = False
        self.last_cmd_time = 0.0
        self.seeded = False

        self.hold_x = self.hover_x
        self.hold_y = self.hover_y
        self.hold_z = self.hover_z
        self.hold_yaw = self.hover_yaw
        self.hold_vx = 0.0
        self.hold_vy = 0.0
        self.hold_vz = 0.0

        self.cmd_sub = rospy.Subscriber(
            "/planning/pos_cmd",
            PositionCommand,
            self.cmd_callback,
            queue_size=1,
        )
        if self.seed_from_local:
            rospy.Subscriber(
                "/mavros/local_position/pose",
                PoseStamped,
                self.pose_callback,
                queue_size=1,
            )

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local",
            PositionTarget,
            queue_size=10,
        )
        self.rate = rospy.Rate(100)
        rospy.loginfo(
            "poscmd bridge: always ON @100Hz, hover=(%.2f,%.2f,%.2f) seed_local=%s",
            self.hover_x,
            self.hover_y,
            self.hover_z,
            self.seed_from_local,
        )

    def pose_callback(self, msg):
        if self.seeded and self.tracking_planner:
            return
        self.hold_x = msg.pose.position.x
        self.hold_y = msg.pose.position.y
        if not self.tracking_planner:
            # 未跟规划前：z 以 hover_z 为目标（解锁后爬升到任务高度）
            self.hold_z = self.hover_z
        self.seeded = True

    def cmd_callback(self, msg):
        self.tracking_planner = True
        self.last_cmd_time = rospy.Time.now().to_sec()
        self.hold_x = msg.position.x
        self.hold_y = msg.position.y
        self.hold_z = msg.position.z
        self.hold_yaw = msg.yaw
        self.hold_vx = msg.velocity.x
        self.hold_vy = msg.velocity.y
        self.hold_vz = msg.velocity.z

    def run(self):
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            timed_out = (
                self.tracking_planner
                and (now - self.last_cmd_time) > self.timeout
            )

            sp = PositionTarget()
            sp.header.stamp = rospy.Time.now()
            sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            sp.type_mask = (
                PositionTarget.IGNORE_AFX
                | PositionTarget.IGNORE_AFY
                | PositionTarget.IGNORE_AFZ
                | PositionTarget.IGNORE_YAW_RATE
            )
            sp.position.x = self.hold_x
            sp.position.y = self.hold_y
            sp.position.z = self.hold_z
            sp.yaw = self.hold_yaw

            if timed_out:
                rospy.logwarn_throttle(
                    2.0, "pos cmd timeout, holding last position (vel=0)"
                )
                sp.velocity.x = 0.0
                sp.velocity.y = 0.0
                sp.velocity.z = 0.0
            elif self.tracking_planner:
                sp.velocity.x = self.hold_vx
                sp.velocity.y = self.hold_vy
                sp.velocity.z = self.hold_vz
            else:
                # 悬停阶段：只给位置，速度 0
                sp.velocity.x = 0.0
                sp.velocity.y = 0.0
                sp.velocity.z = 0.0

            self.setpoint_pub.publish(sp)
            self.rate.sleep()


if __name__ == "__main__":
    try:
        PosCmdBridge().run()
    except rospy.ROSInterruptException:
        pass
