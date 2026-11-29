#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
EGO 任务指标采集（不修改 ego 源码）

Bspline 里只有 pos_pts / knots 等，没有「规划耗时、重规划次数」等字段。
本节点从多个话题 **推算** 论文/实验常用指标：

  1) 规划耗时 ms     — 目标触发 → 收到下一条 /planning/bspline 的时间
  2) 重规划次数       — 成功发布的 bspline 条数 - 1（首条算初始规划）
  3) 路径长度 m       — 实际飞行：积分 /mavros/odom_convert；计划：折线 pos_pts
  4) 最小障碍距离 m   — 飞机位置到 /grid_map/occupancy_inflate 点云最近距离
  5) 到达结果         — 与目标点水平+高度误差是否在阈值内

用法（与 ego + 模式1/2 同跑）:
  python ego_metrics_logger.py
  python ego_metrics_logger.py _goal_x:=28.3 _goal_y:=-4.56 _goal_z:=1.0
  python ego_metrics_logger.py _auto_goal_from_topic:=true

结束时打印汇总；可选写 CSV:
  python ego_metrics_logger.py _csv_path:=/tmp/ego_metrics.csv

依赖话题（用 rostopic list 核对名称）:
  /planning/bspline          ego_planner/Bspline
  /mavros/odom_convert       nav_msgs/Odometry
  /grid_map/occupancy_inflate sensor_msgs/PointCloud2（可选，没有则最小距离为 NaN）
"""
from __future__ import division

import csv
import math
import os
import sys
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2

try:
    from ego_planner.msg import Bspline
except ImportError:
    rospy.logfatal(
        "Cannot import ego_planner/Bspline — source devel/setup.bash in catkin_ws"
    )
    sys.exit(1)


def dist3(a, b):
    return math.sqrt(
        (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2
    )


class EgoMetricsLogger(object):
    def __init__(self):
        rospy.init_node("ego_metrics_logger")

        self.bspline_topic = rospy.get_param("~bspline_topic", "/planning/bspline")
        self.odom_topic = rospy.get_param("~odom_topic", "/mavros/odom_convert")
        self.occ_topic = rospy.get_param(
            "~occ_topic", "/grid_map/occupancy_inflate"
        )
        self.goal_topic = rospy.get_param(
            "~goal_topic", "/move_base_simple/goal"
        )
        self.auto_goal = rospy.get_param("~auto_goal_from_topic", True)

        self.goal = (
            rospy.get_param("~goal_x", 0.0),
            rospy.get_param("~goal_y", 0.0),
            rospy.get_param("~goal_z", 1.0),
        )
        self.arrive_h = rospy.get_param("~arrive_horiz", 1.2)
        self.arrive_z = rospy.get_param("~arrive_z", 0.35)
        self.csv_path = rospy.get_param("~csv_path", "")

        self.pending_plan_since = None
        self.plan_durations_ms = []
        self.bspline_count = 0
        self.last_planned_len = 0.0
        self.actual_path_len = 0.0
        self.last_odom = None
        self.min_clearance = float("inf")
        self.occ_points = None
        self.arrived = False
        self.final_err = None
        self.mission_goal_set = False

        rospy.Subscriber(self.bspline_topic, Bspline, self._bspline_cb, queue_size=50)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=50)
        if self.auto_goal:
            rospy.Subscriber(
                self.goal_topic, PoseStamped, self._goal_cb, queue_size=10
            )
        else:
            self.mission_goal_set = True

        rospy.Subscriber(self.occ_topic, PointCloud2, self._occ_cb, queue_size=1)
        rospy.loginfo(
            "ego_metrics_logger: bspline=%s odom=%s occ=%s",
            self.bspline_topic,
            self.odom_topic,
            self.occ_topic,
        )
        rospy.on_shutdown(self._report)

    def _goal_cb(self, msg):
        self.goal = (
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        )
        self.mission_goal_set = True
        self.pending_plan_since = rospy.Time.now()
        self.arrived = False
        rospy.loginfo(
            "Goal set (%.2f, %.2f, %.2f) — start planning timer",
            *self.goal
        )

    def _bspline_cb(self, msg):
        now = rospy.Time.now()
        self.bspline_count += 1
        if self.pending_plan_since is not None:
            dt = (now - self.pending_plan_since).to_sec() * 1000.0
            self.plan_durations_ms.append(dt)
            rospy.loginfo(
                "Plan #%d latency %.1f ms, traj_id=%d, ctrl_pts=%d",
                self.bspline_count,
                dt,
                msg.traj_id,
                len(msg.pos_pts),
            )
        self.pending_plan_since = now

        seg = 0.0
        pts = [(p.x, p.y, p.z) for p in msg.pos_pts]
        for i in range(1, len(pts)):
            seg += dist3(pts[i - 1], pts[i])
        self.last_planned_len = seg

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        cur = (p.x, p.y, p.z)
        if self.last_odom is not None:
            self.actual_path_len += dist3(self.last_odom, cur)
        self.last_odom = cur
        self._update_clearance(cur)
        if self.mission_goal_set and not self.arrived:
            h = math.hypot(cur[0] - self.goal[0], cur[1] - self.goal[1])
            dz = abs(cur[2] - self.goal[2])
            if h <= self.arrive_h and dz <= self.arrive_z:
                self.arrived = True
                self.final_err = (h, dz)
                rospy.loginfo(
                    "Arrival OK horiz=%.2fm dz=%.2fm",
                    h,
                    dz,
                )

    def _occ_cb(self, msg):
        try:
            pts = list(
                point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
            )
            self.occ_points = pts
        except Exception as e:
            rospy.logwarn_throttle(5.0, "occ parse: %s", e)

    def _update_clearance(self, pos):
        if not self.occ_points:
            return
        px, py, pz = pos
        best = float("inf")
        for x, y, z in self.occ_points:
            d = math.sqrt((px - x) ** 2 + (py - y) ** 2 + (pz - z) ** 2)
            if d < best:
                best = d
        if best < 50.0:
            self.min_clearance = min(self.min_clearance, best)

    def _report(self):
        replans = max(0, self.bspline_count - 1)
        if self.plan_durations_ms:
            avg_plan = sum(self.plan_durations_ms) / len(self.plan_durations_ms)
            max_plan = max(self.plan_durations_ms)
        else:
            avg_plan = max_plan = float("nan")

        if self.min_clearance == float("inf"):
            min_clr = float("nan")
        else:
            min_clr = self.min_clearance

        if self.arrived:
            arrival = "SUCCESS"
        elif self.mission_goal_set and self.last_odom is not None:
            h = math.hypot(
                self.last_odom[0] - self.goal[0],
		self.last_odom[1] - self.goal[1],
	    )
	    arrival = "FAIL (not reached, horiz err %.2fm)" % h
	else:
	    arrival = "UNKNOWN (no goal)"

	lines = [
	    "========== EGO metrics summary ==========",
	    "Planning count (bspline pub) 规划次数: %d" % self.bspline_count,
	    "Replan count (count - 1) 重规划次数:     %d" % replans,
	    "Plan latency avg / max ms 规划耗时（平均/最大）:    %.1f / %.1f" % (avg_plan, max_plan),
	    "Planned path (last ctrl polyline) m 规划路径长度: %.2f" % self.last_planned_len,
	    "Actual path length (odom) m 实际路径长度:  %.2f" % self.actual_path_len,
	    "Min obstacle distance m 最小障碍距离:      %s"
            % ("%.3f" % min_clr if not math.isnan(min_clr) else "N/A"),
	    "Arrival 到达结果:                      %s" % arrival,
	    "Goal (x,y,z) 目标点:                 (%.2f, %.2f, %.2f)" % self.goal,
            "=========================================",
	]
	text = "\n".join(lines)
	print(text)
	rospy.loginfo("\n%s", text)

	if self.csv_path:
	   row = {
		"bspline_count": self.bspline_count,
		"replan_count": replans,
		"plan_latency_avg_ms": avg_plan,
		"plan_latency_max_ms": max_plan,
		"planned_polyline_m": self.last_planned_len,
		"actual_path_m": self.actual_path_len,
		"min_clearance_m": min_clr,
		"arrival": arrival,
		"goal_x": self.goal[0],
		"goal_y": self.goal[1],
		"goal_z": self.goal[2],
	   }
	   write_header = not os.path.isfile(self.csv_path)
           with open(self.csv_path, "a") as f:
	       w = csv.DictWriter(f, fieldnames=row.keys())
	       if write_header:
		   w.writeheader()
	       w.writerow(row)


if __name__ == "__main__":
	try:
		EgoMetricsLogger()
		rospy.spin()
	except rospy.ROSInterruptException:
		pass
