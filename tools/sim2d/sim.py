"""Minimal 2-D exploration simulator used to test auto_explore without ROS.

What is simulated: a 360-degree 2-D LiDAR (range limit, random beam dropout),
occupancy mapping with perfect localisation, a move_base-like navigator
(global Dijkstra on the inflated map with unknown space allowed, rotate-then-
drive path following, abort when no path) and the ExplorationManager from the
ROS package, called once per second exactly like the ROS node does.

What is NOT simulated: SLAM drift/loop closure, dynamics, local planner
behaviour. Results compare exploration strategies, not absolute robot times.
"""
import math
import os
import sys

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "src", "auto_explore", "src"))

from auto_explore.geodesic import DistanceField, nearest_true  # noqa: E402
from auto_explore.grid import GridMap  # noqa: E402
from auto_explore import manager as M  # noqa: E402
from auto_explore.coverage import render  # noqa: E402


class Navigator:
    """move_base stand-in: global plan + simple path follower."""

    def __init__(self, sim, inflation, replan_period=1.0, goal_tol=0.25):
        self.sim = sim
        self.inflation = inflation
        self.replan_period = replan_period
        self.goal_tol = goal_tol
        self.goal = None
        self.path = None
        self.status = M.NAV_IDLE
        self.last_plan_t = -1e9

    def send(self, goal):
        self.goal = goal
        self.status = M.NAV_ACTIVE
        self.last_plan_t = -1e9

    def cancel(self):
        self.goal = None
        self.path = None
        self.status = M.NAV_IDLE

    def _plan(self):
        s = self.sim
        known_occ = s.known >= 65
        if known_occ.any():
            clear = ndimage.distance_transform_edt(~known_occ) * s.res
        else:
            clear = np.full(known_occ.shape, np.inf)
        passable = clear >= self.inflation
        rgx, rgy = s.cell(s.pose[0], s.pose[1])
        seed = nearest_true(passable, rgx, rgy, int(0.5 / s.res))
        ggx, ggy = s.cell(self.goal[0], self.goal[1])
        goal = nearest_true(passable, ggx, ggy, 2)  # navfn default_tolerance
        if seed is None or goal is None:
            return None
        field = DistanceField(passable, seed, s.res, with_paths=True)
        cells = field.path_to(*goal)
        if cells is None:
            return None
        return [((cx + 0.5) * s.res, (cy + 0.5) * s.res) for cx, cy in cells]

    def step(self):
        s = self.sim
        if self.status != M.NAV_ACTIVE:
            return
        if math.hypot(self.goal[0] - s.pose[0], self.goal[1] - s.pose[1]) < self.goal_tol:
            self.status = M.NAV_SUCCEEDED
            self.path = None
            return
        if s.t - self.last_plan_t >= self.replan_period:
            self.path = self._plan()
            self.last_plan_t = s.t
            if self.path is None:
                self.status = M.NAV_FAILED
                return
        s.follow(self.path)


class Sim:
    def __init__(self, world, lidar_range=6.0, beams=360, dropout=0.03,
                 robot_radius=0.17, v=0.3, w=1.2, dt=0.2, inflation=0.20,
                 seed=0):
        self.world = world
        self.res = world.res
        self.truth = world.occ
        self.truth_clear = ndimage.distance_transform_edt(~self.truth) * self.res
        self.known = np.full(self.truth.shape, -1, np.int8)
        self.pose = list(world.start)
        self.lidar_range, self.beams, self.dropout = lidar_range, beams, dropout
        self.robot_radius, self.v, self.w, self.dt = robot_radius, v, w, dt
        self.rng = np.random.RandomState(seed)
        self.t = 0.0
        self.trail = [tuple(self.pose[:2])]
        self.nav = Navigator(self, inflation)
        self.collisions = 0
        free = ~self.truth
        lab, _ = ndimage.label(free, structure=np.ones((3, 3)))
        sx, sy = self.cell(*world.start[:2])
        self.target = lab == lab[sy, sx]
        self.target_cells = int(self.target.sum())

    def cell(self, x, y):
        return int(math.floor(x / self.res)), int(math.floor(y / self.res))

    def grid(self):
        return GridMap(self.known.copy(), self.res, 0.0, 0.0)

    def coverage(self):
        return float(np.count_nonzero((self.known >= 0) & self.target)) / self.target_cells

    def scan(self):
        x, y, yaw = self.pose
        ang = yaw + np.linspace(0, 2 * np.pi, self.beams, endpoint=False)
        ang = ang[self.rng.rand(self.beams) >= self.dropout]
        steps = np.arange(0.0, self.lidar_range, self.res * 0.5)
        px = x + np.cos(ang)[:, None] * steps[None, :]
        py = y + np.sin(ang)[:, None] * steps[None, :]
        gx = np.floor(px / self.res).astype(int)
        gy = np.floor(py / self.res).astype(int)
        h, w = self.truth.shape
        oob = (gx < 0) | (gy < 0) | (gx >= w) | (gy >= h)
        gxc, gyc = np.clip(gx, 0, w - 1), np.clip(gy, 0, h - 1)
        hit = self.truth[gyc, gxc] | oob
        has = hit.any(1)
        first = np.where(has, hit.argmax(1), steps.size)
        k = np.arange(steps.size)[None, :]
        free = (k < first[:, None]) & ~oob
        self.known[gyc[free], gxc[free]] = 0
        rows = np.flatnonzero(has)
        hx, hy = gxc[rows, first[rows]], gyc[rows, first[rows]]
        real = ~oob[rows, first[rows]]
        self.known[hy[real], hx[real]] = 100

    def follow(self, path):
        """Kinematic path tracking: turn in place when the path heading is
        off by more than 0.6 rad, otherwise advance v*dt along the path."""
        x, y, yaw = self.pose
        pts = np.asarray(path)
        d = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
        i = int(np.argmin(d))
        rest = np.vstack(([x, y], pts[i + 1:])) if i + 1 < len(pts) else np.array([[x, y], pts[-1]])
        seg = np.hypot(np.diff(rest[:, 0]), np.diff(rest[:, 1]))
        ahead = np.flatnonzero(np.cumsum(seg) >= 0.15)
        tx, ty = rest[ahead[0] + 1] if ahead.size else rest[-1]
        err = (math.atan2(ty - y, tx - x) - yaw + math.pi) % (2 * math.pi) - math.pi
        yaw += max(-self.w * self.dt, min(self.w * self.dt, err))
        if abs(err) >= 0.6:
            self.pose = [x, y, yaw]
            return
        # walk the polyline
        left = self.v * self.dt
        nx, ny = x, y
        for (ax, ay), (bx, by), L in zip(rest[:-1], rest[1:], seg):
            if L >= left:
                nx, ny = ax + (bx - ax) * left / L, ay + (by - ay) * left / L
                break
            nx, ny, left = bx, by, left - L
        gx, gy = self.cell(nx, ny)
        if self.truth_clear[gy, gx] >= self.robot_radius:
            self.pose = [nx, ny, yaw]
        else:
            self.collisions += 1
            self.pose = [x, y, yaw]

    def tick(self):
        self.nav.step()
        self.t += self.dt
        self.scan()
        self.trail.append(tuple(self.pose[:2]))


def run(world, planner_cfg=None, manager_cfg=None, time_limit=0.0,
        max_time=1500.0, plan_period=1.0, frame_period=0.0, seed=0,
        sim_kwargs=None, no_budget=False):
    sim = Sim(world, seed=seed, **(sim_kwargs or {}))
    sim.scan()
    mgr = M.ExplorationManager(planner_cfg, manager_cfg)
    mgr.start(0.0, tuple(sim.pose), time_limit=time_limit, return_home=True)
    if no_budget:  # ablation: tour ignores the time budget
        plan = mgr.planner.plan
        mgr.planner.plan = lambda g, p, c=None, b=None, home=None: plan(g, p, c, None, home=home)
    log, frames, events = [], [], []
    next_plan, next_frame = 0.0, 0.0
    explored_t = None
    while sim.t < max_time and mgr.state != M.FINISHED:
        if sim.t >= next_plan:
            next_plan += plan_period
            cmd = mgr.update(sim.t, sim.grid(), tuple(sim.pose), sim.nav.status)
            if cmd.kind == M.Command.GOTO:
                sim.nav.send(cmd.goal)
                events.append((sim.t, cmd.reason, cmd.goal))
            elif cmd.kind in (M.Command.CANCEL, M.Command.FINISH):
                sim.nav.cancel()
            if mgr.state != M.EXPLORING and explored_t is None:
                explored_t = sim.t
            log.append((sim.t, sim.coverage(), mgr.travelled))
        if frame_period and sim.t >= next_frame:
            next_frame += frame_period
            frames.append(snapshot(sim, mgr))
        sim.tick()
    if frame_period:
        frames.append(snapshot(sim, mgr))
    log = np.array(log)

    def first_time(th):
        idx = np.flatnonzero(log[:, 1] >= th)
        return (float(log[idx[0], 0]), float(log[idx[0], 2])) if idx.size else (np.nan, np.nan)

    t90, d90 = first_time(0.90)
    t95, d95 = first_time(0.95)
    home = math.hypot(sim.pose[0] - world.start[0], sim.pose[1] - world.start[1])
    return {
        "world": world.name,
        "final_coverage": float(log[-1, 1]),
        "coverage_at_explored": float(np.interp(explored_t, log[:, 0], log[:, 1]))
        if explored_t is not None else float(log[-1, 1]),
        "t90": t90, "t95": t95, "d90": d90, "d95": d95,
        "explore_time": explored_t if explored_t is not None else np.nan,
        "total_time": sim.t,
        "distance": mgr.travelled,
        "goals": mgr.goals_sent,
        "failed_goals": mgr.goals_failed,
        "finish_reason": mgr.finish_reason if mgr.state == M.FINISHED else "max_time",
        "returned_home": bool(mgr.returned_home),
        "home_error": home,
        "collisions": sim.collisions,
        "log": log,
        "frames": frames,
        "events": events,
    }


def snapshot(sim, mgr):
    g = sim.grid()
    marks = []
    plan = mgr.last_plan
    if plan is not None and plan.frontier_cells is not None:
        fx, fy = plan.frontier_cells
        marks += [((x, y), (255, 140, 0), 0) for x, y in zip(fx, fy)]
    if plan is not None:
        marks += [(c.goal, (0, 170, 0), 1) for c in plan.candidates]
    if mgr.goal is not None:
        marks.append((mgr.goal[:2], (220, 0, 0), 3))
    marks.append((sim.world.start[:2], (150, 0, 200), 3))
    marks.append((tuple(sim.pose[:2]), (0, 0, 255), 3))
    img = render(g, path=sim.trail, marks=marks, scale=2)
    return sim.t, sim.coverage(), mgr.state, img
