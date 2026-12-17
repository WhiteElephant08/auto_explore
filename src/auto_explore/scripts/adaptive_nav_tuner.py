#!/usr/bin/env python
"""ROS1 online adaptive navigation parameter tuner (APPLR / LinUCB).

Monitors /scan, /odom, /move_base/status and /rosout_agg, selects among safe
bounded DWA + costmap parameter profiles via a LinUCB contextual bandit, and
applies them live through dynamic_reconfigure.

Modes:
  ~train:=true   Online LinUCB exploration (alpha > 0) + weight updates + save
  ~train:=false  Exploitation (alpha = 0) using learned/prior policy
"""
from __future__ import absolute_import, division, print_function

import math
import os
import threading

import dynamic_reconfigure.client
import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from auto_explore.adaptive_nav import (
    LinUCBTuner,
    compute_reward,
    extract_context,
)


class AdaptiveNavTunerNode(object):

    def __init__(self):
        self.train = bool(rospy.get_param("~train", False))
        self.alpha = float(rospy.get_param("~alpha", 0.55))
        self.prior_lambda = float(rospy.get_param("~prior_lambda", 2.0))
        self.min_pulls_per_arm = int(rospy.get_param("~min_pulls_per_arm", 15))
        self.decision_period = float(rospy.get_param("~decision_period", 2.0))
        self.policy_path = os.path.expanduser(
            rospy.get_param("~policy_path", ""))
        self.enable_safe_backup = bool(
            rospy.get_param("~enable_safe_backup", True))
        self.backup_rear_clearance = float(
            rospy.get_param("~backup_rear_clearance", 0.38))
        self.backup_speed = float(rospy.get_param("~backup_speed", -0.10))
        self.backup_duration = float(rospy.get_param("~backup_duration", 0.6))
        self.scan_topic = rospy.get_param("~scan_topic", "/scan")
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")

        if self.policy_path and os.path.isfile(self.policy_path):
            try:
                self.tuner = LinUCBTuner.load(
                    self.policy_path, alpha=self.alpha,
                    min_pulls_per_arm=self.min_pulls_per_arm)
                rospy.loginfo(
                    "adaptive_nav: loaded policy from %s (updates=%d, train=%s)",
                    self.policy_path, self.tuner.total_updates, self.train)
            except Exception as e:
                rospy.logwarn(
                    "adaptive_nav: failed to load %s (%s), using prior",
                    self.policy_path, e)
                self.tuner = LinUCBTuner(
                    alpha=self.alpha, prior_lambda=self.prior_lambda,
                    min_pulls_per_arm=self.min_pulls_per_arm)
        else:
            self.tuner = LinUCBTuner(
                alpha=self.alpha, prior_lambda=self.prior_lambda,
                min_pulls_per_arm=self.min_pulls_per_arm)
            rospy.loginfo("adaptive_nav: initialized prior policy (train=%s)",
                          self.train)

        self._lock = threading.Lock()
        self._scan = None
        self._odom_pos = None
        self._odom_ang_z = 0.0
        self._goal_xy = None
        self._nav_active = False
        self._dwa_fails = 0
        self._recoveries = 0
        self._goal_aborts = 0
        self._seen_abort_ids = set()
        self._last_recovery_wall = 0.0

        self._clients = {}
        self._current_arm = None
        self._prev_ctx = None
        self._prev_info = None
        self._prev_arm = None
        self._prev_pos = None
        self._prev_goal_dist = None
        self._prev_time = None
        self._consec_stalls = 0
        self._consec_backups = 0
        self._backup_anchor_pos = None
        self._switch_count = 0
        self._backup_count = 0
        self._episode_reward = 0.0
        self._episode_steps = 0

        self.mode_pub = rospy.Publisher("~mode", String, queue_size=1,
                                        latch=True)
        self.cmd_pub = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=1)

        rospy.Subscriber(self.scan_topic, LaserScan, self._scan_cb,
                         queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb,
                         queue_size=5)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self._status_cb,
                         queue_size=5)
        rospy.Subscriber("/rosout_agg", Log, self._rosout_cb, queue_size=50)
        rospy.Subscriber("/explore_server/current_goal", PoseStamped,
                         self._goal_cb, queue_size=1)

        rospy.on_shutdown(self._on_shutdown)

    # ------------------------------------------------------------- callbacks
    def _scan_cb(self, msg):
        with self._lock:
            self._scan = msg

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        wz = msg.twist.twist.angular.z
        with self._lock:
            self._odom_pos = (float(p.x), float(p.y))
            self._odom_ang_z = float(wz)

    def _goal_cb(self, msg):
        with self._lock:
            self._goal_xy = (float(msg.pose.position.x),
                             float(msg.pose.position.y))

    def _status_cb(self, msg):
        active = False
        new_aborts = 0
        for st in msg.status_list:
            if st.status in (GoalStatus.PENDING, GoalStatus.ACTIVE,
                             GoalStatus.PREEMPTING):
                active = True
            elif st.status in (GoalStatus.ABORTED, GoalStatus.REJECTED):
                gid = st.goal_id.id
                if gid and gid not in self._seen_abort_ids:
                    self._seen_abort_ids.add(gid)
                    new_aborts += 1
        with self._lock:
            self._nav_active = active
            self._goal_aborts += new_aborts

    def _rosout_cb(self, msg):
        if msg.name != "/move_base":
            return
        txt = msg.msg
        if "DWA planner failed" in txt:
            with self._lock:
                self._dwa_fails += 1
        elif ("Rotate recovery" in txt or "Clearing both costmaps" in txt
              or "NO PATH!" in txt):
            with self._lock:
                self._recoveries += 1
                if "Rotate recovery" in txt:
                    self._last_recovery_wall = rospy.get_time()

    # ---------------------------------------------------- dynamic_reconfigure
    def _ensure_clients(self):
        # Only reconfigure DWA and fixed-size rolling local_costmap; avoid
        # global_costmap/inflation_layer which dynamically resizes with /map
        # and can contend with move_base's costmap mutex.
        targets = (
            ("dwa", "/move_base/DWAPlannerROS"),
            ("local_inflation", "/move_base/local_costmap/inflation_layer"),
        )
        for key, ns in targets:
            if key in self._clients:
                continue
            try:
                self._clients[key] = dynamic_reconfigure.client.Client(
                    ns, timeout=1.5)
                rospy.loginfo("adaptive_nav: connected to %s", ns)
            except Exception:
                pass
        return "dwa" in self._clients

    def _apply_profile(self, arm):
        prof = self.tuner.profile(arm)
        ok = True
        for key in ("dwa", "local_inflation"):
            client = self._clients.get(key)
            if client is None:
                continue
            try:
                client.update_configuration(prof[key])
            except Exception as e:
                rospy.logwarn_throttle(
                    5.0, "adaptive_nav: failed updating %s: %s", key, e)
                ok = False
        if ok:
            self._current_arm = arm
            self.mode_pub.publish(String(data=prof["name"]))
        return ok

    def _safe_backup_pulse(self, d_rear):
        if not self.enable_safe_backup:
            return False
        if d_rear < self.backup_rear_clearance:
            rospy.loginfo(
                "adaptive_nav: skip safe backup (d_rear=%.2fm < %.2fm)",
                d_rear, self.backup_rear_clearance)
            return False
        rospy.loginfo(
            "adaptive_nav: executing safe micro-backup (d_rear=%.2fm)", d_rear)
        twist = Twist()
        twist.linear.x = self.backup_speed
        rate = rospy.Rate(10.0)
        steps = max(1, int(round(self.backup_duration * 10.0)))
        for _ in range(steps):
            if rospy.is_shutdown():
                break
            self.cmd_pub.publish(twist)
            rate.sleep()
        self.cmd_pub.publish(Twist())
        self._backup_count += 1
        return True

    # -------------------------------------------------------------- main loop
    def spin(self):
        rate = rospy.Rate(1.0 / max(0.5, self.decision_period))
        while not rospy.is_shutdown():
            if not self._ensure_clients():
                rospy.loginfo_throttle(
                    5.0, "adaptive_nav: waiting for move_base dynamic_reconfigure")
                rate.sleep()
                continue

            with self._lock:
                scan = self._scan
                pos = self._odom_pos
                ang_z = self._odom_ang_z
                goal_xy = self._goal_xy
                nav_active = self._nav_active
                dwa_fails = self._dwa_fails
                recoveries = self._recoveries
                goal_aborts = self._goal_aborts
                self._dwa_fails = 0
                self._recoveries = 0
                self._goal_aborts = 0

            if scan is None or pos is None:
                rate.sleep()
                continue

            now = rospy.Time.now().to_sec()
            if self._prev_time is None or now <= self._prev_time:
                dt = self.decision_period
                disp = 0.0
                prog_goal = None
            else:
                dt = now - self._prev_time
                disp = math.hypot(pos[0] - self._prev_pos[0],
                                  pos[1] - self._prev_pos[1])
                if goal_xy is not None and self._prev_goal_dist is not None:
                    cur_gdist = math.hypot(goal_xy[0] - pos[0],
                                           goal_xy[1] - pos[1])
                    # Only use goal delta if it isn't a goal-switch jump
                    if abs(self._prev_goal_dist - cur_gdist) <= disp + 0.25:
                        prog_goal = self._prev_goal_dist - cur_gdist
                    else:
                        prog_goal = None
                else:
                    prog_goal = None

            prog_speed = disp / max(1e-3, dt)
            ctx, info = extract_context(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max,
                progress_speed=prog_speed, angular_speed=ang_z,
                dwa_fails=dwa_fails, recoveries=recoveries,
                nav_active=nav_active)

            # Update LinUCB with outcome of previous decision interval
            if self._prev_arm is not None and self._prev_ctx is not None:
                prev_info = self._prev_info or {}
                reward = compute_reward(
                    displacement=disp, dt=dt, d_min=info["d_min"],
                    dwa_fails=dwa_fails, recoveries=recoveries,
                    goal_aborts=goal_aborts, nav_active=nav_active,
                    progress_toward_goal=prog_goal,
                    prev_d_min=prev_info.get("d_min"),
                    prev_stuck=prev_info.get("stuck_signal", 0.0),
                    prev_trouble=prev_info.get("nav_trouble", 0.0))
                if nav_active:
                    self._episode_reward += reward
                    self._episode_steps += 1
                    if self.train:
                        self.tuner.update(self._prev_arm, self._prev_ctx,
                                          reward)
                        if (self.policy_path
                                and self.tuner.total_updates % 10 == 0):
                            self._save_policy()

            if nav_active and disp < 0.04:
                self._consec_stalls += 1
            else:
                self._consec_stalls = 0
                if (self._backup_anchor_pos is not None
                        and math.hypot(pos[0] - self._backup_anchor_pos[0],
                                       pos[1] - self._backup_anchor_pos[1])
                        > 0.25):
                    self._consec_backups = 0
                    self._backup_anchor_pos = None

            arm, means, ucbs = self.tuner.select(ctx, explore=self.train)
            # Safety override: if stalled >= 2 windows with trouble, force escape
            if nav_active and self._consec_stalls >= 2 and (
                    dwa_fails > 0 or recoveries > 0 or info["d_min"] < 0.35):
                arm = self.tuner.n_arms - 1  # tight_escape

            with self._lock:
                in_recovery_cooldown = (
                    now - self._last_recovery_wall < 4.0)

            if arm != self._current_arm and not in_recovery_cooldown:
                prev_name = (self.tuner.profile(self._current_arm)["name"]
                             if self._current_arm is not None else "init")
                new_name = self.tuner.profile(arm)["name"]
                if self._apply_profile(arm):
                    self._switch_count += 1
                    rospy.loginfo(
                        "adaptive_nav: %s -> %s (d_min=%.2f clutter=%.2f "
                        "stuck=%.2f trouble=%.2f ucb=%.2f)",
                        prev_name, new_name, info["d_min"],
                        info["clutter_ratio"], info["stuck_signal"],
                        info["nav_trouble"], ucbs[arm])

            if (nav_active and self._current_arm == self.tuner.n_arms - 1
                    and self._consec_stalls >= 2
                    and info["d_min"] < 0.45
                    and self._consec_backups < 2):
                if self._safe_backup_pulse(info["d_rear"]):
                    self._consec_stalls = 0
                    self._consec_backups += 1
                    if self._backup_anchor_pos is None:
                        self._backup_anchor_pos = pos

            self._prev_ctx = ctx
            self._prev_info = info
            self._prev_arm = self._current_arm
            self._prev_pos = pos
            self._prev_time = now
            self._prev_goal_dist = (
                math.hypot(goal_xy[0] - pos[0], goal_xy[1] - pos[1])
                if goal_xy is not None else None)

            rate.sleep()

    def _save_policy(self):
        if not self.policy_path:
            return
        try:
            self.tuner.save(self.policy_path)
        except Exception as e:
            rospy.logwarn("adaptive_nav: failed saving policy: %s", e)

    def _on_shutdown(self):
        if self.train and self.policy_path:
            self._save_policy()
        mean_r = (self._episode_reward / self._episode_steps
                  if self._episode_steps > 0 else 0.0)
        rospy.loginfo(
            "adaptive_nav: shutdown summary steps=%d mean_reward=%.3f "
            "switches=%d backups=%d total_updates=%d counts=%s",
            self._episode_steps, mean_r, self._switch_count,
            self._backup_count, self.tuner.total_updates, self.tuner.counts)


def main():
    rospy.init_node("adaptive_nav_tuner")
    try:
        AdaptiveNavTunerNode().spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
