#!/usr/bin/env python
"""Record the mapping process for the demo / report.

Every ~period seconds it appends a CSV row (time, known area, free area,
travelled distance, robot pose) and writes a PNG snapshot of the map with
the robot trail. It also publishes the trail as nav_msgs/Path for RViz.
On shutdown a coverage-vs-time plot is written if matplotlib is available.

    out_dir/coverage.csv, out_dir/frames/map_0001.png, ..., out_dir/coverage.png
Make a video:  ffmpeg -framerate 5 -i frames/map_%04d.png -pix_fmt yuv420p mapping.mp4
"""
from __future__ import absolute_import, division, print_function

import csv
import math
import os
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

from auto_explore.coverage import render, write_png
from auto_explore.grid import GridMap


class CoverageLogger(object):

    def __init__(self):
        self.global_frame = rospy.get_param("~global_frame", "map")
        self.robot_frame = rospy.get_param("~robot_frame", "base_footprint")
        self.period = float(rospy.get_param("~period", 2.0))
        self.reference_area = float(rospy.get_param("~reference_area", 0.0))
        out = rospy.get_param("~out_dir", "~/explore_logs/%Y%m%d_%H%M%S")
        self.out_dir = os.path.expanduser(time.strftime(out))
        self.frames_dir = os.path.join(self.out_dir, "frames")
        if not os.path.isdir(self.frames_dir):
            os.makedirs(self.frames_dir)

        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.map_msg = None
        rospy.Subscriber(rospy.get_param("~map_topic", "map"), OccupancyGrid,
                         self._map_cb, queue_size=1)
        self.path_pub = rospy.Publisher("~trail", Path, queue_size=1,
                                        latch=True)
        self.path = Path()
        self.path.header.frame_id = self.global_frame
        self.trail = []
        self.travelled = 0.0
        self.rows = []
        self.t0 = None
        self.frame = 0
        self.csv_file = open(os.path.join(self.out_dir, "coverage.csv"), "w")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["t", "known_area_m2", "free_area_m2",
                           "coverage", "travelled_m", "x", "y"])
        rospy.Timer(rospy.Duration(0.2), self._track)
        rospy.Timer(rospy.Duration(self.period), self._log)
        rospy.on_shutdown(self._finish)
        rospy.loginfo("coverage_logger: writing to %s", self.out_dir)

    def _map_cb(self, msg):
        self.map_msg = msg

    def _track(self, _evt):
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_frame, rospy.Time(0))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return
        p = (t.transform.translation.x, t.transform.translation.y)
        if self.trail:
            d = math.hypot(p[0] - self.trail[-1][0], p[1] - self.trail[-1][1])
            if d < 0.05:
                return
            self.travelled += d
        self.trail.append(p)
        ps = PoseStamped()
        ps.header.frame_id = self.global_frame
        ps.header.stamp = t.header.stamp
        ps.pose.position.x, ps.pose.position.y = p
        ps.pose.orientation = t.transform.rotation
        self.path.poses.append(ps)
        self.path.header.stamp = t.header.stamp
        self.path_pub.publish(self.path)

    def _log(self, _evt):
        msg = self.map_msg
        if msg is None:
            return
        now = rospy.Time.now().to_sec()
        if self.t0 is None:
            self.t0 = now
        g = GridMap.from_flat(msg.data, msg.info.width, msg.info.height,
                              msg.info.resolution,
                              msg.info.origin.position.x,
                              msg.info.origin.position.y)
        known, free = g.known_area(), g.free_area()
        cov = known / self.reference_area if self.reference_area > 0 else -1
        x, y = self.trail[-1] if self.trail else (float("nan"),) * 2
        row = [round(now - self.t0, 2), round(known, 3), round(free, 3),
               round(cov, 4), round(self.travelled, 3), round(x, 3),
               round(y, 3)]
        self.rows.append(row)
        self.csv.writerow(row)
        self.csv_file.flush()
        self.frame += 1
        marks = [(self.trail[0], (150, 0, 200), 3)] if self.trail else []
        if self.trail:
            marks.append((self.trail[-1], (0, 0, 255), 3))
        img = render(g, path=self._dense_trail(g.resolution), marks=marks,
                     scale=2)
        write_png(os.path.join(self.frames_dir, "map_%04d.png" % self.frame),
                  img)

    def _dense_trail(self, res):
        pts = []
        for a, b in zip(self.trail[:-1], self.trail[1:]):
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / res))
            pts += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
                    for i in range(n)]
        return pts

    def _finish(self):
        self.csv_file.close()
        if not self.rows:
            return
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            return
        t = [r[0] for r in self.rows]
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.plot(t, [r[1] for r in self.rows], label="known area")
        ax.plot(t, [r[2] for r in self.rows], label="free area")
        ax.set_xlabel("time [s]")
        ax.set_ylabel("area [m$^2$]")
        ax2 = ax.twinx()
        ax2.plot(t, [r[4] for r in self.rows], "k--", label="travelled")
        ax2.set_ylabel("travelled [m]")
        ax.legend(loc="upper left")
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(self.out_dir, "coverage.png"), dpi=120)


def main():
    rospy.init_node("coverage_logger")
    CoverageLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
