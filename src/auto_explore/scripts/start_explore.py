#!/usr/bin/env python
"""Send one exploration goal and print progress until it finishes.

    rosrun auto_explore start_explore.py _time_limit:=300 _return_home:=true \
        _save_map_prefix:=~/maps/final
"""
from __future__ import absolute_import, division, print_function

import actionlib
import rospy

from auto_explore.msg import ExploreAction, ExploreGoal


def main():
    rospy.init_node("start_explore")
    server = rospy.get_param("~server", "explore_server/explore")
    goal = ExploreGoal()
    goal.time_limit = float(rospy.get_param("~time_limit", 0.0))
    goal.return_home = bool(rospy.get_param("~return_home", True))
    goal.save_map_prefix = rospy.get_param("~save_map_prefix", "")
    delay = float(rospy.get_param("~start_delay", 0.0))

    client = actionlib.SimpleActionClient(server, ExploreAction)
    rospy.loginfo("start_explore: waiting for %s", server)
    client.wait_for_server()
    if delay > 0:
        rospy.sleep(delay)

    def feedback(fb):
        rospy.loginfo_throttle(
            5.0, "[%s] t=%.0fs known=%.1fm^2 frontiers=%d goal=(%.2f, %.2f)",
            fb.state, fb.elapsed, fb.explored_area, fb.frontier_count,
            fb.current_goal.x, fb.current_goal.y)

    client.send_goal(goal, feedback_cb=feedback)
    rospy.on_shutdown(client.cancel_goal)
    client.wait_for_result()
    res = client.get_result()
    if res is None:
        rospy.logwarn("start_explore: no result (cancelled?)")
        return
    rospy.loginfo("start_explore: success=%s reason=%s known=%.1fm^2 "
                  "distance=%.1fm time=%.0fs returned_home=%s map=%s",
                  res.success, res.finish_reason, res.explored_area,
                  res.distance, res.duration, res.returned_home,
                  res.map_file or "-")


if __name__ == "__main__":
    main()
