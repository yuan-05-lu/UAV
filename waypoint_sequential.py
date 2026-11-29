#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
固定航点顺序任务（配合 ego_planner flight_type=1）

作用：把 launch 里写好的多个航点，自动「一个一个」发给规划器，代替人在 RViz 里反复点 2D Nav Goal。

依赖：
  - roslaunch 中 fsm/flight_type = 1
  - pose_adaptation.py（推荐，提供 /mavros/odom_convert）
  - poscmd_bridge + OFFBOARD 已稳定悬停

用法：
  source devel/setup.bash
  python waypoint_sequential.py

常用参数：
  python waypoint_sequential.py _reach_radius:=1.5 _start_delay:=2.0
  python waypoint_sequential.py _ego_input:=goal          # 仅发 /move_base_simple/goal
  python waypoint_sequential.py _ego_input:=waypoints     # 仅发 /waypoint_generator/waypoints
  python waypoint_sequential.py _ego_input:=both          # 两种都发（默认）
"""
import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path

DEFAULT_WAYPOINTS = [
    (12.7, -34.5, 1.0),
    #(21.4, -29.7, 1.0),
    #(2.36, 6.94, 1.0),
    #(-7.62, -1.8, 1.0),
    #(-0.316, -0.51, 1.0),
    #(28.3, -4.56, 1.0),
]


def load_waypoints_from_params():
    n = rospy.get_param("~waypoint_num", 0)
    if n <= 0:
        n = rospy.get_param("/ego_planner_node/fsm/waypoint_num", 0)
    if n <= 0:
        return list(DEFAULT_WAYPOINTS)
    wps = []
    for i in range(n):
        x = rospy.get_param("~wp%d_x" % i, None)
        if x is None:
            x = rospy.get_param("/ego_planner_node/fsm/waypoint%d_x" % i, 0.0)
            y = rospy.get_param("/ego_planner_node/fsm/waypoint%d_y" % i, 0.0)
            z = rospy.get_param("/ego_planner_node/fsm/waypoint%d_z" % i, 1.0)
        else:
            y = rospy.get_param("~wp%d_y" % i, 0.0)
            z = rospy.get_param("~wp%d_z" % i, 1.0)
        wps.append((float(x), float(y), float(z)))
    return wps


class WaypointSequential(object):
    def __init__(self):
        rospy.init_node("waypoint_sequential", anonymous=False)
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.reach_radius = rospy.get_param("~reach_radius", 1.2)
        self.reach_z_tol = rospy.get_param("~reach_z_tol", 0.35)
        self.start_delay = rospy.get_param("~start_delay", 2.0)
        self.odom_wait_timeout = rospy.get_param("~odom_wait_timeout", 60.0)
        self.publish_without_odom = rospy.get_param("~publish_without_odom", False)
        self.goal_republish = rospy.get_param("~goal_republish", 3)
        self.ego_input = rospy.get_param("~ego_input", "both").strip().lower()
        if self.ego_input not in ("goal", "waypoints", "both"):
            self.ego_input = "both"

        primary = rospy.get_param("~odom_topic", "/mavros/odom_convert")
        fallback = rospy.get_param("~odom_fallback_topic", "/mavros/local_position/odom")

        self.goal_pub = None
        self.waypoints_pub = None
        if self.ego_input in ("goal", "both"):
            self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        if self.ego_input in ("waypoints", "both"):
            self.waypoints_pub = rospy.Publisher("/waypoint_generator/waypoints", Path, queue_size=1)

        self.waypoints = load_waypoints_from_params()
        self.index = 0
        self.odom = None
        self.sent_index = -1
        self.mission_done = False

        for t in (primary, fallback):
            if t:
                rospy.Subscriber(t, Odometry, self._make_odom_cb(t), queue_size=1)

        rospy.loginfo("waypoint_sequential: %d waypoints, ego_input=%s", len(self.waypoints), self.ego_input)

    def _make_odom_cb(self, topic):
        def _cb(msg):
            if self.odom is None:
                p = msg.pose.pose.position
                rospy.loginfo("Odom OK from %s -> (%.2f, %.2f, %.2f)", topic, p.x, p.y, p.z)
            self.odom = msg
        return _cb

    def _dist_to(self, wp):
        p = self.odom.pose.pose.position
        return math.hypot(p.x - wp[0], p.y - wp[1]), abs(p.z - wp[2])

    def _publish_goal(self, wp):
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = self.frame_id
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = wp
        pose.pose.orientation.w = 1.0
        for _ in range(max(1, self.goal_republish)):
            if self.goal_pub:
                self.goal_pub.publish(pose)
            if self.waypoints_pub:
                path = Path(header=pose.header, poses=[pose])
                self.waypoints_pub.publish(path)
            rospy.sleep(0.15)
        self.sent_index = self.index
        rospy.loginfo("Sent goal %d/%d -> (%.2f, %.2f, %.2f)", self.index + 1, len(self.waypoints), *wp)

    def _wait_for_odom(self):
        t0 = rospy.Time.now()
        rate = rospy.Rate(10)
        while self.odom is None and not rospy.is_shutdown():
            if (rospy.Time.now() - t0).to_sec() >= self.odom_wait_timeout:
                if self.publish_without_odom:
                    return
                raise RuntimeError("odom timeout — start pose_adaptation.py")
            rate.sleep()

    def run(self):
        self._wait_for_odom()
        rospy.sleep(self.start_delay)
        self._publish_goal(self.waypoints[0])
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and not self.mission_done:
            if self.odom is None or self.sent_index < 0:
                rate.sleep()
                continue
            horiz, dz = self._dist_to(self.waypoints[self.index])
            if horiz <= self.reach_radius and dz <= self.reach_z_tol:
                if self.index + 1 >= len(self.waypoints):
                    rospy.loginfo("Mission complete.")
                    break
                self.index += 1
                rospy.sleep(1.0)
                self._publish_goal(self.waypoints[self.index])
            rate.sleep()


if __name__ == "__main__":
    WaypointSequential().run()
