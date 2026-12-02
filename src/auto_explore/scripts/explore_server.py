#!/usr/bin/env python
"""ROS1 action server for autonomous frontier exploration.

Inputs : /map (nav_msgs/OccupancyGrid, e.g. from slam_toolbox),
         TF  global_frame -> robot_frame
Outputs: goals to move_base (actionlib), ~markers (visualization), map files
Action : ~explore (auto_explore/ExploreAction)

All decision logic lives in auto_explore.manager / auto_explore.planner and
is identical to what tools/sim2d benchmarks offline.
"""
from __future__ import absolute_import, division, print_function

import math
import os
import threading

import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from auto_explore import manager as M
from auto_explore.coverage import render, save_map, write_png
from auto_explore.grid import GridMap
from auto_explore.planner import DEFAULTS as PLANNER_DEFAULTS
from auto_explore.msg import (ExploreAction, ExploreFeedback,
                              ExploreResult)

_ACTIVE = (GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.PREEMPTING,
           GoalStatus.RECALLING)
_FAILED = (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST)


def yaw_to_quat(yaw):
    return Quaternion(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ExploreServer(object):

    def __init__(self):
        self.global_frame = rospy.get_param("~global_frame", "map")
        self.robot_frame = rospy.get_param("~robot_frame", "base_footprint")
        self.rate_hz = float(rospy.get_param("~planner_frequency", 1.0))
        self.map_timeout = float(rospy.get_param("~map_timeout", 5.0))
        self.publish_markers = bool(rospy.get_param("~visualize", True))
        self.default_save = rospy.get_param("~save_map_prefix", "")

        planner_cfg = {k: rospy.get_param("~" + k, v)
                       for k, v in PLANNER_DEFAULTS.items()}
        manager_cfg = {k: rospy.get_param("~" + k, v)
                       for k, v in M.MANAGER_DEFAULTS.items()}
        self.mgr = M.ExplorationManager(planner_cfg, manager_cfg)
        rospy.loginfo("auto_explore: strategy=%s robot_radius=%.2f",
                      planner_cfg["strategy"], planner_cfg["robot_radius"])

        self._lock = threading.Lock()
        self._map_msg = None
        self._map_stamp = rospy.Time(0)
        self._goal_sent = False

        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        rospy.Subscriber(rospy.get_param("~map_topic", "map"), OccupancyGrid,
                         self._map_cb, queue_size=1)
        self.marker_pub = rospy.Publisher("~markers", MarkerArray,
                                          queue_size=1, latch=True)
        self.goal_pub = rospy.Publisher("~current_goal", PoseStamped,
                                        queue_size=1, latch=True)

        mb_ns = rospy.get_param("~move_base_action", "move_base")
        self.move_base = actionlib.SimpleActionClient(mb_ns, MoveBaseAction)
        rospy.loginfo("auto_explore: waiting for %s action server", mb_ns)
        self.move_base.wait_for_server()

        self.server = actionlib.SimpleActionServer(
            "~explore", ExploreAction, execute_cb=self.execute,
            auto_start=False)
        self.server.start()
        rospy.loginfo("auto_explore: ready, send a goal to %s",
                      rospy.resolve_name("~explore"))

    # ---------------------------------------------------------------- inputs
    def _map_cb(self, msg):
        with self._lock:
            self._map_msg = msg
            self._map_stamp = rospy.Time.now()

    def _grid(self):
        with self._lock:
            msg = self._map_msg
        if msg is None:
            return None
        q = msg.info.origin.orientation
        if abs(quat_to_yaw(q)) > 1e-3:
            rospy.logwarn_throttle(10.0, "auto_explore: rotated map origins "
                                   "are not supported, ignoring rotation")
        return GridMap.from_flat(msg.data, msg.info.width, msg.info.height,
                                 msg.info.resolution,
                                 msg.info.origin.position.x,
                                 msg.info.origin.position.y)

    def _pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_frame, rospy.Time(0),
                rospy.Duration(0.2))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "auto_explore: no TF %s -> %s: %s",
                                   self.global_frame, self.robot_frame, e)
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, quat_to_yaw(tr.rotation))

    def _nav_status(self):
        if not self._goal_sent:
            return M.NAV_IDLE
        s = self.move_base.get_state()
        if s in _ACTIVE:
            return M.NAV_ACTIVE
        if s == GoalStatus.SUCCEEDED:
            return M.NAV_SUCCEEDED
        if s in _FAILED:
            return M.NAV_FAILED
        return M.NAV_IDLE

    # --------------------------------------------------------------- outputs
    def _send(self, goal):
        x, y, yaw = goal
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = self.global_frame
        g.target_pose.header.stamp = rospy.Time.now()
        g.target_pose.pose.position.x = x
        g.target_pose.pose.position.y = y
        g.target_pose.pose.orientation = yaw_to_quat(yaw)
        self.move_base.send_goal(g)
        self._goal_sent = True
        self.goal_pub.publish(g.target_pose)

    def _cancel(self):
        if self._goal_sent:
            self.move_base.cancel_goal()
        self._goal_sent = False

    def _apply(self, cmd):
        if cmd.kind == M.Command.GOTO:
            rospy.loginfo("auto_explore: goal (%.2f, %.2f) [%s]",
                          cmd.goal[0], cmd.goal[1], cmd.reason)
            self._send(cmd.goal)
        elif cmd.kind in (M.Command.CANCEL, M.Command.FINISH):
            self._cancel()

    # ---------------------------------------------------------------- action
    def execute(self, goal):
        rate = rospy.Rate(self.rate_hz)
        fb = ExploreFeedback()
        grid = pose = None
        while not rospy.is_shutdown() and (grid is None or pose is None):
            if self.server.is_preempt_requested():
                self.server.set_preempted()
                return
            grid, pose = self._grid(), self._pose()
            rospy.loginfo_throttle(5.0, "auto_explore: waiting for map/TF")
            rate.sleep()
        if grid is None or pose is None:
            return

        t0 = rospy.Time.now().to_sec()
        self.mgr.start(t0, pose, goal.time_limit, goal.return_home)
        rospy.loginfo("auto_explore: start at (%.2f, %.2f), time_limit=%.0f s,"
                      " return_home=%s", pose[0], pose[1], goal.time_limit,
                      goal.return_home)

        while not rospy.is_shutdown() and self.mgr.state != M.FINISHED:
            if self.server.is_preempt_requested():
                self._apply(self.mgr.stop("preempted"))
                self.server.set_preempted(self._result(grid, goal, False))
                return
            now = rospy.Time.now().to_sec()
            if (rospy.Time.now() - self._map_stamp).to_sec() > self.map_timeout:
                rospy.logwarn_throttle(5.0, "auto_explore: map is stale")
            new_grid, new_pose = self._grid(), self._pose()
            if new_grid is not None:
                grid = new_grid
            if new_pose is not None:
                pose = new_pose
            cmd = self.mgr.update(now, grid, pose, self._nav_status())
            self._apply(cmd)
            self._visualize()

            fb.state = self.mgr.state
            fb.elapsed = now - t0
            fb.explored_area = grid.known_area()
            plan = self.mgr.last_plan
            fb.frontier_count = len(plan.candidates) if plan else 0
            if self.mgr.goal is not None:
                fb.current_goal = Point(self.mgr.goal[0], self.mgr.goal[1], 0)
            elif self.mgr.state == M.RETURNING:
                fb.current_goal = Point(self.mgr.start_pose[0],
                                        self.mgr.start_pose[1], 0)
            self.server.publish_feedback(fb)
            rate.sleep()

        if rospy.is_shutdown():
            return
        grid = self._grid() or grid
        ok = (self.mgr.finish_reason in ("explored", "time limit")
              and (self.mgr.returned_home or not goal.return_home))
        res = self._result(grid, goal, ok)
        rospy.loginfo("auto_explore: finished (%s), %.1f m^2 known, %.1f m "
                      "travelled, %.0f s, returned_home=%s",
                      res.finish_reason, res.explored_area, res.distance,
                      res.duration, res.returned_home)
        self.server.set_succeeded(res)

    def _result(self, grid, goal, ok):
        res = ExploreResult()
        res.success = ok
        res.returned_home = self.mgr.returned_home
        res.finish_reason = self.mgr.finish_reason
        res.explored_area = grid.known_area()
        res.free_area = grid.free_area()
        res.distance = self.mgr.travelled
        res.duration = self.mgr.elapsed(rospy.Time.now().to_sec())
        res.goals_sent = self.mgr.goals_sent
        res.goals_failed = self.mgr.goals_failed
        prefix = goal.save_map_prefix or self.default_save
        if prefix:
            prefix = os.path.expanduser(prefix)
            try:
                save_map(grid, prefix)
                write_png(prefix + ".png", render(grid, scale=2))
                res.map_file = prefix
                rospy.loginfo("auto_explore: map saved to %s.{pgm,yaml,png}",
                              prefix)
            except (IOError, OSError) as e:
                rospy.logerr("auto_explore: could not save map: %s", e)
        return res

    # --------------------------------------------------------- visualization
    def _visualize(self):
        if not self.publish_markers or self.mgr.last_plan is None:
            return
        plan = self.mgr.last_plan
        stamp = rospy.Time.now()
        arr = MarkerArray()

        def marker(mid, mtype, scale, rgba):
            m = Marker()
            m.header.frame_id = self.global_frame
            m.header.stamp = stamp
            m.ns = "auto_explore"
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = ColorRGBA(*rgba)
            return m

        res = plan._grid.resolution
        fr = marker(0, Marker.POINTS, res, (1.0, 0.55, 0.0, 0.9))
        if plan.frontier_cells is not None:
            fx, fy = plan.frontier_cells
            step = max(1, int(len(fx) // 5000))
            fr.points = [Point(float(x), float(y), 0.02)
                         for x, y in zip(fx[::step], fy[::step])]
        arr.markers.append(fr)

        cands = marker(1, Marker.SPHERE_LIST, 0.15, (0.0, 0.8, 0.0, 0.9))
        cands.points = [Point(c.goal[0], c.goal[1], 0.05)
                        for c in plan.candidates]
        arr.markers.append(cands)

        order = marker(2, Marker.LINE_STRIP, 0.04, (0.2, 0.4, 1.0, 0.8))
        if self.mgr.planner.cfg["strategy"] == "tour" and plan.candidates:
            pose = self.mgr._last_pose
            order.points = [Point(pose[0], pose[1], 0.05)] + [
                Point(c.goal[0], c.goal[1], 0.05)
                for c in sorted(plan.candidates, key=lambda c: -c.score)]
        else:
            order.action = Marker.DELETE
        arr.markers.append(order)

        goal = marker(3, Marker.ARROW, 0.1, (1.0, 0.0, 0.0, 1.0))
        g = self.mgr.goal
        if g is None and self.mgr.state == M.RETURNING:
            g = self.mgr.start_pose
        if g is not None:
            goal.scale.x, goal.scale.y, goal.scale.z = 0.5, 0.1, 0.1
            goal.pose.position = Point(g[0], g[1], 0.05)
            goal.pose.orientation = yaw_to_quat(g[2])
        else:
            goal.action = Marker.DELETE
        arr.markers.append(goal)

        home = marker(4, Marker.CYLINDER, 0.3, (0.6, 0.0, 0.8, 0.6))
        home.scale.z = 0.05
        home.pose.position = Point(self.mgr.start_pose[0],
                                   self.mgr.start_pose[1], 0.0)
        arr.markers.append(home)
        self.marker_pub.publish(arr)


def main():
    rospy.init_node("explore_server")
    ExploreServer()
    rospy.spin()


if __name__ == "__main__":
    main()
