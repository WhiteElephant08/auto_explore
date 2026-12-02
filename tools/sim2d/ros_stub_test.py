"""Run the real ROS node scripts/explore_server.py against the 2-D simulator,
with rospy/actionlib/tf2_ros and the message modules replaced by stubs.

This checks the node's glue code (message filling, status mapping, action
flow, map saving) on a machine without ROS. It is not a substitute for a
Gazebo or real-robot test.

    python ros_stub_test.py [world] [time_limit]
"""
import importlib.util
import math
import os
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "..", "src", "auto_explore")
sys.path.insert(0, os.path.join(PKG, "src"))

import sim as simmod  # noqa: E402
import worlds  # noqa: E402
from auto_explore import manager as M  # noqa: E402

SIM = None          # set in main()
PARAMS = {}
SUBS = {}


# ------------------------------------------------------------ message stubs
class Msg(object):
    _pos = ()

    def __init__(self, *args, **kw):
        for k, v in zip(self._pos, args):
            setattr(self, k, v)
        for k, v in kw.items():
            setattr(self, k, v)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        if name in ("points", "markers", "poses"):
            v = []
        else:
            v = Msg()
        object.__setattr__(self, name, v)
        return v


def msg_class(name, pos=(), **consts):
    return type(name, (Msg,), dict(_pos=pos, **consts))


def module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


class GoalStatus:
    PENDING, ACTIVE, PREEMPTED, SUCCEEDED, ABORTED, REJECTED = 0, 1, 2, 3, 4, 5
    PREEMPTING, RECALLING, RECALLED, LOST = 6, 7, 8, 9


Point = msg_class("Point", ("x", "y", "z"))
Quaternion = msg_class("Quaternion", ("x", "y", "z", "w"))
ColorRGBA = msg_class("ColorRGBA", ("r", "g", "b", "a"))
Marker = msg_class("Marker", POINTS=8, SPHERE_LIST=7, LINE_STRIP=4, ARROW=0,
                   CYLINDER=3, ADD=0, DELETE=2)
for name in ("geometry_msgs", "geometry_msgs.msg"):
    module(name, Point=Point, Quaternion=Quaternion,
           PoseStamped=msg_class("PoseStamped"))
module("actionlib_msgs"); module("actionlib_msgs.msg", GoalStatus=GoalStatus)
module("move_base_msgs"); module("move_base_msgs.msg", MoveBaseAction=object,
                                 MoveBaseGoal=msg_class("MoveBaseGoal"))
module("nav_msgs"); module("nav_msgs.msg", OccupancyGrid=object,
                           Path=msg_class("Path"))
module("std_msgs"); module("std_msgs.msg", ColorRGBA=ColorRGBA)
module("visualization_msgs"); module("visualization_msgs.msg", Marker=Marker,
                                     MarkerArray=msg_class("MarkerArray"))
module("auto_explore.msg", ExploreAction=object,
       ExploreGoal=msg_class("ExploreGoal"),
       ExploreFeedback=msg_class("ExploreFeedback"),
       ExploreResult=msg_class("ExploreResult"))


# ---------------------------------------------------------------- rospy stub
class Duration(object):
    def __init__(self, s=0.0):
        self.s = float(s)

    def to_sec(self):
        return self.s


class Time(object):
    def __init__(self, s=0.0):
        self.s = float(s)

    @staticmethod
    def now():
        return Time(SIM.t)

    def to_sec(self):
        return self.s

    def __sub__(self, o):
        return Duration(self.s - o.s)


def publish_map():
    msg = Msg()
    msg.info.width = SIM.known.shape[1]
    msg.info.height = SIM.known.shape[0]
    msg.info.resolution = SIM.res
    msg.info.origin.position.x = 0.0
    msg.info.origin.position.y = 0.0
    msg.info.origin.orientation = Quaternion(0.0, 0.0, 0.0, 1.0)
    msg.data = tuple(int(v) for v in SIM.known.ravel())
    for cb in SUBS.get("map", []):
        cb(msg)


class Rate(object):
    def __init__(self, hz):
        self.period = 1.0 / hz

    def sleep(self):
        t_end = SIM.t + self.period
        while SIM.t < t_end - 1e-9:
            SIM.tick()
        publish_map()           # slam_toolbox map_update_interval = 1 s


class Publisher(object):
    def __init__(self, topic, *a, **k):
        self.topic, self.last = topic, None

    def publish(self, m):
        self.last = m


def Subscriber(topic, _type, cb, **_k):
    SUBS.setdefault(topic.strip("/"), []).append(cb)


LOG = []


def _log(level):
    def f(fmt, *args):
        LOG.append((level, fmt % args if args else fmt))
        if level != "info" or "goal (" not in (fmt % args if args else fmt):
            print("[%s] t=%.1f %s" % (level, SIM.t, fmt % args if args else fmt))
    return f


def _throttled(level):
    f = _log(level)
    return lambda _period, fmt, *args: f(fmt, *args)


module("rospy", Time=Time, Duration=Duration, Rate=Rate,
       Publisher=Publisher, Subscriber=Subscriber,
       get_param=lambda n, d=None: PARAMS.get(n.lstrip("~"), d),
       is_shutdown=lambda: SIM.t > 3000, resolve_name=lambda n: n,
       loginfo=_log("info"), logwarn=_log("warn"), logerr=_log("error"),
       loginfo_throttle=_throttled("info"),
       logwarn_throttle=_throttled("warn"),
       init_node=lambda *a, **k: None, spin=lambda: None)


# ------------------------------------------------------------- actionlib/tf
class MoveBaseClient(object):
    def __init__(self, ns, _t):
        pass

    def wait_for_server(self):
        return True

    def send_goal(self, g):
        p = g.target_pose.pose
        q = p.orientation
        SIM.nav.send((p.position.x, p.position.y,
                      2 * math.atan2(q.z, q.w)))

    def cancel_goal(self):
        SIM.nav.cancel()

    def get_state(self):
        return {M.NAV_ACTIVE: GoalStatus.ACTIVE,
                M.NAV_SUCCEEDED: GoalStatus.SUCCEEDED,
                M.NAV_FAILED: GoalStatus.ABORTED,
                M.NAV_IDLE: GoalStatus.PREEMPTED}[SIM.nav.status]


class ActionServer(object):
    def __init__(self, name, _t, execute_cb, auto_start):
        self.cb, self.feedback, self.result = execute_cb, [], None

    def start(self):
        pass

    def is_preempt_requested(self):
        return False

    def publish_feedback(self, fb):
        self.feedback.append((fb.state, fb.elapsed, fb.explored_area))

    def set_succeeded(self, r):
        self.result = r

    set_preempted = set_succeeded


module("actionlib", SimpleActionClient=MoveBaseClient,
       SimpleActionServer=ActionServer)


class Buffer(object):
    def __init__(self, *_a):
        pass

    def lookup_transform(self, *_a):
        t = Msg()
        x, y, yaw = SIM.pose
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation = Quaternion(0.0, 0.0, math.sin(yaw / 2),
                                          math.cos(yaw / 2))
        return t


class _TfErr(Exception):
    pass


module("tf2_ros", Buffer=Buffer, TransformListener=lambda b: None,
       LookupException=_TfErr, ConnectivityException=_TfErr,
       ExtrapolationException=_TfErr)


def main():
    global SIM
    wname = sys.argv[1] if len(sys.argv) > 1 else "arena"
    limit = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    SIM = simmod.Sim(worlds.BUILDERS[wname](0))
    SIM.scan()
    PARAMS.update(strategy="tour")
    spec = importlib.util.spec_from_file_location(
        "explore_server", os.path.join(PKG, "scripts", "explore_server.py"))
    node = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(node)

    server = node.ExploreServer()
    publish_map()
    goal = sys.modules["auto_explore.msg"].ExploreGoal()
    goal.time_limit, goal.return_home = limit, True
    goal.save_map_prefix = os.path.join(tempfile.mkdtemp(), "final")
    server.server.cb(goal)
    r = server.server.result
    print("\nRESULT success=%s reason=%s returned_home=%s area=%.1f m^2 "
          "distance=%.1f m duration=%.0f s goals=%d failed=%d map=%s"
          % (r.success, r.finish_reason, r.returned_home, r.explored_area,
             r.distance, r.duration, r.goals_sent, r.goals_failed, r.map_file))
    print("sim coverage %.3f, distance to start %.2f m, markers=%d"
          % (SIM.coverage(), math.hypot(SIM.pose[0] - SIM.world.start[0],
                                        SIM.pose[1] - SIM.world.start[1]),
             len(server.marker_pub.last.markers)))
    for ext in (".pgm", ".yaml", ".png"):
        assert os.path.getsize(r.map_file + ext) > 0
    assert r.success and r.returned_home
    print("OK")


if __name__ == "__main__":
    main()
