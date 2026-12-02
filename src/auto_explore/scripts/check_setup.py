#!/usr/bin/env python
"""Check that the robot provides what explore_slam.launch needs.

    rosrun auto_explore check_setup.py            (robot driver + lidar running)
    rosrun auto_explore check_setup.py _full:=true   (after explore_slam.launch)

Prints one line per item with OK / FAIL and a hint.
"""
from __future__ import absolute_import, division, print_function

import math

import rospy
import rosgraph
import tf2_ros
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan


def wait_msg(topic, mtype, timeout):
    try:
        return rospy.wait_for_message(topic, mtype, timeout=timeout)
    except rospy.ROSException:
        return None


def rate(topic, mtype, seconds=3.0):
    stamps = []
    sub = rospy.Subscriber(topic, mtype, lambda _m: stamps.append(rospy.get_time()))
    rospy.sleep(seconds)
    sub.unregister()
    if len(stamps) < 2:
        return 0.0
    return (len(stamps) - 1) / (stamps[-1] - stamps[0])


def main():
    rospy.init_node("check_setup", anonymous=True)
    scan_topic = rospy.get_param("~scan_topic", "/scan")
    odom_topic = rospy.get_param("~odom_topic", "/odom")
    cmd_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
    base = rospy.get_param("~base_frame", "base_footprint")
    odom_frame = rospy.get_param("~odom_frame", "odom")
    full = bool(rospy.get_param("~full", False))
    results = []

    def report(ok, item, detail, hint=""):
        results.append(ok)
        print("[%s] %-28s %s%s" % ("OK  " if ok else "FAIL", item, detail,
                                   "" if ok or not hint else "\n       -> " + hint))

    scan = wait_msg(scan_topic, LaserScan, 5.0)
    if scan is None:
        report(False, "lidar " + scan_topic, "no message in 5 s",
               "start the lidar driver; check the serial port (ls /dev/ttyUSB*)")
    else:
        hz = rate(scan_topic, LaserScan)
        finite = [r for r in scan.ranges if scan.range_min < r < scan.range_max]
        report(hz > 4.0, "lidar " + scan_topic,
               "%.1f Hz, %d beams, %d valid, frame=%s, range_max=%.1f m"
               % (hz, len(scan.ranges), len(finite), scan.header.frame_id,
                  scan.range_max),
               "expected >= 5 Hz")
        laser_frame = scan.header.frame_id

    odom = wait_msg(odom_topic, Odometry, 5.0)
    if odom is None:
        report(False, "odometry " + odom_topic, "no message in 5 s",
               "start the chassis driver; it must publish nav_msgs/Odometry")
    else:
        report(True, "odometry " + odom_topic, "%.1f Hz, frame %s -> %s"
               % (rate(odom_topic, Odometry), odom.header.frame_id,
                  odom.child_frame_id))

    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf)  # noqa: F841 - keep subscribed
    rospy.sleep(1.5)
    pairs = [(odom_frame, base, "chassis driver must publish TF odom -> base")]
    if scan is not None:
        pairs.append((base, laser_frame,
                      "add a static_transform_publisher base -> laser "
                      "(see robot_bringup_template.launch)"))
    if full:
        pairs.append(("map", odom_frame, "slam_toolbox not running or no scans"))
    for parent, child, hint in pairs:
        try:
            t = buf.lookup_transform(parent, child, rospy.Time(0),
                                     rospy.Duration(2.0))
            tr = t.transform.translation
            q = t.transform.rotation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            report(True, "TF %s -> %s" % (parent, child),
                   "xyz=(%.2f, %.2f, %.2f) yaw=%.0f deg"
                   % (tr.x, tr.y, tr.z, yaw))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            report(False, "TF %s -> %s" % (parent, child), str(e)[:60], hint)

    master = rosgraph.Master("/check_setup")
    try:
        _pub, subs, _srv = master.getSystemState()
        nodes = [n for topic, ns in subs if topic == cmd_topic for n in ns]
    except Exception:  # noqa: BLE001 - only informative
        nodes = []
    report(bool(nodes), "cmd_vel subscriber", ", ".join(nodes) or "nobody",
           "the chassis driver must subscribe to %s" % cmd_topic)

    if full:
        m = wait_msg("/map", OccupancyGrid, 10.0)
        if m is None:
            report(False, "map /map", "no message in 10 s",
                   "check slam_toolbox output for TF / scan errors")
        else:
            known = sum(1 for v in m.data if v >= 0)
            report(known > 0, "map /map", "%dx%d @ %.2f m, %.1f m^2 known"
                   % (m.info.width, m.info.height, m.info.resolution,
                      known * m.info.resolution ** 2))
        for name in ("/move_base", "/explore_server"):
            ok = rosnode_alive(name)
            report(ok, "node " + name, "running" if ok else "not running")

    print("\n%d/%d checks passed" % (sum(results), len(results)))


def rosnode_alive(name):
    try:
        import rosnode
        return name in rosnode.get_node_names()
    except Exception:  # noqa: BLE001
        return False


if __name__ == "__main__":
    main()
