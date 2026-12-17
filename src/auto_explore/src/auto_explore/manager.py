"""Exploration state machine, independent of ROS.

The caller feeds it the latest map, robot pose and the status of the last
navigation goal; it answers with a Command. The ROS node maps Commands to
move_base actions, the 2-D simulator maps them to its own path follower.
"""
from __future__ import absolute_import, division, print_function

import math

from auto_explore.planner import FrontierPlanner, PlanResult

# status of the most recent navigation goal, as seen by the caller
NAV_IDLE = "idle"            # no goal, or the goal was cancelled by us
NAV_ACTIVE = "active"
NAV_SUCCEEDED = "succeeded"
NAV_FAILED = "failed"

EXPLORING = "EXPLORING"
RETURNING = "RETURNING"
FINISHED = "FINISHED"

MANAGER_DEFAULTS = {
    "done_confirmations": 3,     # consecutive empty plans before "explored"
    "goal_change_dist": 0.5,     # m, re-send goal only if it moved this much
    "progress_timeout": 25.0,    # s without progress_dist motion -> give up
    "progress_dist": 0.15,       # m
    "return_speed": 0.0,         # m/s for the drive-home time reserve;
                                 # 0 = 0.8 * measured average speed
    "min_return_speed": 0.08,    # m/s, floor for the measured estimate
    "return_margin": 15.0,       # s, extra reserve on top of the estimate
    "return_retries": 2,
    "no_seed_timeout": 15.0,     # s stuck off the safe area -> finish
}


class Command(object):
    NONE = "none"
    GOTO = "goto"
    CANCEL = "cancel"
    FINISH = "finish"

    def __init__(self, kind, goal=None, reason=""):
        self.kind = kind
        self.goal = goal      # (x, y, yaw)
        self.reason = reason

    def __repr__(self):
        return "Command(%s, %s, %r)" % (self.kind, self.goal, self.reason)


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class ExplorationManager(object):

    def __init__(self, planner_config=None, manager_config=None):
        self.cfg = dict(MANAGER_DEFAULTS)
        if manager_config:
            unknown = set(manager_config) - set(MANAGER_DEFAULTS)
            if unknown:
                raise KeyError("unknown manager parameters: %s"
                               % sorted(unknown))
            self.cfg.update(manager_config)
        self.planner = FrontierPlanner(planner_config)
        self.state = FINISHED
        self.last_plan = None
        self.finish_reason = ""
        self.returned_home = False

    # ------------------------------------------------------------------ API
    def start(self, now, pose, time_limit=0.0, return_home=True):
        self.state = EXPLORING
        self.t0 = now
        self.start_pose = tuple(pose)
        self.time_limit = float(time_limit)
        self.return_home = bool(return_home)
        self.goal = None            # current exploration goal (x, y, yaw)
        self.goals_sent = 0
        self.goals_failed = 0
        self.empty_plans = 0
        self.no_seed_since = None
        self._stale_nav = False
        self.travelled = 0.0
        self._last_pose = tuple(pose)
        self._last_t = now
        self._progress_pose = tuple(pose)
        self._progress_time = now
        self._return_attempts = 0
        self.finish_reason = ""
        self.returned_home = False
        self.last_plan = None
        self.planner.clear_blacklist()

    def elapsed(self, now):
        return now - self.t0

    def update(self, now, grid, pose, nav_status):
        if self.state == FINISHED:
            return Command(Command.NONE)
        self.travelled += _dist(pose, self._last_pose)
        self._last_pose = tuple(pose)
        self._last_t = now
        if _dist(pose, self._progress_pose) >= self.cfg["progress_dist"]:
            self._progress_pose = tuple(pose)
            self._progress_time = now
        if self.state == EXPLORING:
            return self._explore(now, grid, pose, nav_status)
        return self._returning(now, nav_status)

    def stop(self, reason="stopped"):
        """External abort (e.g. action preempted)."""
        self.state = FINISHED
        self.finish_reason = reason
        return Command(Command.CANCEL, reason=reason)

    # ------------------------------------------------------------ internals
    def _explore(self, now, grid, pose, nav_status):
        cfg = self.cfg
        if self.goal is not None:
            if nav_status == NAV_SUCCEEDED:
                # reached; if its frontier is still there it is not
                # observable from here, so never pick it again
                self.planner.add_blacklist(self.goal[0], self.goal[1])
                self.goal = None
            elif nav_status == NAV_FAILED:
                self.planner.add_blacklist(self.goal[0], self.goal[1])
                self.goals_failed += 1
                self.goal = None
            elif now - self._progress_time > cfg["progress_timeout"]:
                self.planner.add_blacklist(self.goal[0], self.goal[1])
                self.goals_failed += 1
                self.goal = None
                self._progress_time = now
                # the next GOTO preempts the stuck goal; without one, cancel
                self._stale_nav = True

        cur = None if self.goal is None else self.goal[:2]
        budget = None
        if self.time_limit > 0.0 and self.last_plan is not None:
            # time left after reserving the trip home (estimated last cycle)
            budget = (self.time_limit - (now - self.t0)
                      - self._home_reserve(self.last_plan, pose))
        home = self.start_pose[:2] if self.return_home else None
        plan = self.planner.plan(grid, pose, cur, budget, home=home)
        self.last_plan = plan

        if plan.status == PlanResult.NO_SEED:
            if self.no_seed_since is None:
                self.no_seed_since = now
            if now - self.no_seed_since > cfg["no_seed_timeout"]:
                return self._finish_exploring(now, "robot off safe area")
            return self._idle("robot off safe area")
        self.no_seed_since = None

        if self.time_limit > 0.0:
            reserve = self._home_reserve(plan, pose)
            if self.return_home and now - self.t0 + reserve >= self.time_limit:
                return self._finish_exploring(now, "time limit")
            if not self.return_home and now - self.t0 >= self.time_limit:
                return self._finish_exploring(now, "time limit")

        if plan.status == PlanResult.NO_FRONTIER:
            self.empty_plans += 1
            if self.empty_plans >= cfg["done_confirmations"]:
                return self._finish_exploring(now, "explored")
            return self._idle("confirming completion")
        self.empty_plans = 0

        best = plan.best
        new_goal = (best.goal[0], best.goal[1], best.goal_yaw)
        if self.goal is None:
            self._progress_time = now
        elif _dist(new_goal, self.goal) < cfg["goal_change_dist"]:
            return Command(Command.NONE)
        self.goal = new_goal
        self.goals_sent += 1
        self._stale_nav = False
        return Command(Command.GOTO, new_goal, "frontier")

    def _idle(self, reason):
        if self._stale_nav:
            self._stale_nav = False
            return Command(Command.CANCEL, reason=reason)
        return Command(Command.NONE, reason=reason)

    def _home_reserve(self, plan, pose):
        """Seconds to keep for driving back to the start (0 if not needed)."""
        if not self.return_home:
            return 0.0
        home = plan.path_distance(self.start_pose[0], self.start_pose[1])
        if not home < float("inf"):
            home = _dist(pose, self.start_pose) * 1.5
        return home / self._return_speed() + self.cfg["return_margin"]

    def _return_speed(self):
        cfg = self.cfg
        if cfg["return_speed"] > 0.0:
            return cfg["return_speed"]
        elapsed = self._last_t - self.t0
        if elapsed < 30.0:
            return cfg["min_return_speed"] * 1.5
        return max(cfg["min_return_speed"], 0.8 * self.travelled / elapsed)

    def _finish_exploring(self, now, reason):
        self.finish_reason = reason
        self.goal = None
        if not self.return_home:
            self.state = FINISHED
            return Command(Command.FINISH, reason=reason)
        self.state = RETURNING
        self._return_attempts = 1
        self._progress_time = now
        return Command(Command.GOTO, self.start_pose, "return home")

    def _returning(self, now, nav_status):
        if nav_status == NAV_SUCCEEDED:
            self.state = FINISHED
            self.returned_home = True
            return Command(Command.FINISH, reason=self.finish_reason)
        stuck = now - self._progress_time > self.cfg["progress_timeout"]
        if nav_status in (NAV_FAILED, NAV_IDLE) or stuck:
            if self._return_attempts > self.cfg["return_retries"]:
                self.state = FINISHED
                return Command(Command.FINISH,
                               reason=self.finish_reason + "; return failed")
            self._return_attempts += 1
            self._progress_time = now
            return Command(Command.GOTO, self.start_pose, "return home retry")
        return Command(Command.NONE)
