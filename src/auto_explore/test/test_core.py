"""Unit tests for the ROS-independent core (run with pytest or nosetests)."""
from __future__ import absolute_import, division, print_function

import itertools
import math
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "src"))

from auto_explore import manager as M  # noqa: E402
from auto_explore.coverage import save_map  # noqa: E402
from auto_explore.frontier import cluster_frontiers, frontier_mask  # noqa: E402
from auto_explore.geodesic import (DistanceField, clearance,  # noqa: E402
                                   pairwise_distances)
from auto_explore.grid import GridMap  # noqa: E402
from auto_explore.planner import FrontierPlanner, PlanResult  # noqa: E402
from auto_explore.tour import solve_open_tour, tour_cost  # noqa: E402

RES = 0.05


def room(w=80, h=60, known_cols=None):
    """Walled room; columns >= known_cols are unknown (None = all known)."""
    d = np.zeros((h, w), np.int8)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    if known_cols is not None:
        d[:, known_cols:] = -1
    return GridMap(d, RES)


def test_world_grid_roundtrip():
    g = GridMap(np.zeros((10, 20), np.int8), 0.1, -1.0, 2.0)
    gx, gy = g.world_to_grid(-0.95, 2.35)
    assert (gx, gy) == (0, 3)
    x, y = g.grid_to_world(gx, gy)
    assert abs(x + 0.95) < 1e-9 and abs(y - 2.35) < 1e-9


def test_from_flat_is_row_major_y_rows():
    flat = [0] * 6
    flat[1 * 3 + 2] = 100          # row y=1, column x=2
    g = GridMap.from_flat(flat, 3, 2, 1.0, 0.0, 0.0)
    assert g.occupied[1, 2] and g.occupied.sum() == 1


def test_frontier_mask_on_known_unknown_border():
    g = room(known_cols=40)
    m = frontier_mask(g)
    ys, xs = np.nonzero(m)
    assert set(xs.tolist()) == {39}
    assert ys.min() == 1 and ys.max() == g.height - 2
    clusters, _ = cluster_frontiers(m, 5)
    assert len(clusters) == 1 and clusters[0].size == g.height - 2


def test_distance_field_and_pairwise_agree():
    g = room()
    safe = g.free & (clearance(g.occupied, RES) >= 0.1)
    a, b, c = (10, 10), (60, 40), (30, 50)
    f = DistanceField(safe, a, RES)
    # 8-connected: 50 diagonal-ish moves -> 30 diagonal + 20 straight cells
    assert abs(f.at(*b) - (30 * math.sqrt(2) + 20) * RES) < 1e-9
    d = pairwise_distances(safe, [a, b, c], RES)
    assert np.allclose(d, d.T)
    assert abs(d[0, 1] - f.at(*b)) < 1e-9
    dc = pairwise_distances(safe, [a, b, c], RES, factor=2)
    assert np.all(np.abs(dc - d) < 0.2)


def test_planner_goal_is_safe_and_faces_frontier():
    g = room(known_cols=40)
    for strategy in ("nearest", "greedy", "utility", "tour"):
        p = FrontierPlanner({"strategy": strategy, "robot_radius": 0.2})
        r = p.plan(g, (0.5, 1.5, 0.0))
        assert r.status == PlanResult.OK, strategy
        gx, gy = g.world_to_grid(*r.best.goal)
        assert clearance(g.occupied, RES)[gy, gx] >= 0.2
        assert g.free[gy, gx]
        assert abs(r.best.goal_yaw) < 0.8      # frontier is towards +x
        assert r.best.path_length > 0.5


def test_planner_reports_no_frontier_when_closed():
    r = FrontierPlanner().plan(room(), (1.0, 1.0, 0.0))
    assert r.status == PlanResult.NO_FRONTIER


def test_planner_no_seed_inside_wall():
    g = room()
    g.data[:, :] = 100
    g._occupied = g._free = g._unknown = None
    r = FrontierPlanner().plan(g, (1.0, 1.0, 0.0))
    assert r.status == PlanResult.NO_SEED


def test_blacklist_removes_frontier():
    g = room(known_cols=40)
    p = FrontierPlanner({"blacklist_radius": 10.0})
    first = p.plan(g, (0.5, 1.5, 0.0)).best
    p.add_blacklist(*first.goal)
    assert p.plan(g, (0.5, 1.5, 0.0)).status == PlanResult.NO_FRONTIER


def test_unreachable_frontier_is_ignored():
    g = room(known_cols=60)
    g.data[:, 30] = 100                      # wall splits the known area
    g._occupied = g._free = g._unknown = None
    r = FrontierPlanner().plan(g, (0.5, 1.5, 0.0))
    assert r.status == PlanResult.NO_FRONTIER


def test_held_karp_matches_brute_force():
    rng = np.random.RandomState(0)
    for n in (2, 4, 7):
        pts = rng.rand(n, 2) * 10
        start = np.hypot(pts[:, 0], pts[:, 1])
        cost = np.hypot(pts[:, None, 0] - pts[None, :, 0],
                        pts[:, None, 1] - pts[None, :, 1])
        best = min(tour_cost(start, cost, list(o))
                   for o in itertools.permutations(range(n)))
        order = solve_open_tour(start, cost)
        assert sorted(order) == list(range(n))
        assert abs(tour_cost(start, cost, order) - best) < 1e-9


def test_large_tour_is_permutation_and_not_worse_than_nn():
    rng = np.random.RandomState(1)
    n = 20
    pts = rng.rand(n, 2) * 10
    start = np.hypot(pts[:, 0], pts[:, 1])
    cost = np.hypot(pts[:, None, 0] - pts[None, :, 0],
                    pts[:, None, 1] - pts[None, :, 1])
    order = solve_open_tour(start, cost)
    assert sorted(order) == list(range(n))
    # nearest-neighbour tour from the closest start
    cur, left, nn = int(np.argmin(start)), set(range(n)), []
    while left:
        left.discard(cur)
        nn.append(cur)
        if left:
            cur = min(left, key=lambda j: cost[cur, j])
    assert tour_cost(start, cost, order) <= tour_cost(start, cost, nn) + 1e-9


def test_tour_with_tight_budget_switches_to_utility():
    g = room(known_cols=40)
    p = FrontierPlanner({"strategy": "tour"})
    assert p.plan(g, (0.5, 1.5, 0.0)).mode == "tour"
    assert p.plan(g, (0.5, 1.5, 0.0), time_budget=0.1).mode == "utility"


def _mgr(**kw):
    m = M.ExplorationManager({"strategy": "nearest"}, kw)
    return m


def test_manager_explores_then_returns_home():
    g = room(known_cols=40)
    m = _mgr()
    m.start(0.0, (0.5, 1.5, 0.0), time_limit=0.0, return_home=True)
    c = m.update(1.0, g, (0.5, 1.5, 0.0), M.NAV_IDLE)
    assert c.kind == M.Command.GOTO and m.state == M.EXPLORING
    closed = room()
    for t in range(2, 2 + m.cfg["done_confirmations"]):
        c = m.update(float(t), closed, (1.5, 1.5, 0.0), M.NAV_SUCCEEDED)
    assert c.kind == M.Command.GOTO and c.goal == (0.5, 1.5, 0.0)
    assert m.state == M.RETURNING and m.finish_reason == "explored"
    c = m.update(10.0, closed, (0.5, 1.5, 0.0), M.NAV_SUCCEEDED)
    assert c.kind == M.Command.FINISH and m.returned_home


def test_manager_time_limit_reserves_return_time():
    g = room(known_cols=40)
    m = _mgr(return_speed=0.1, return_margin=5.0)
    m.start(0.0, (0.5, 1.5, 0.0), time_limit=100.0, return_home=True)
    assert m.update(1.0, g, (0.5, 1.5, 0.0), M.NAV_IDLE).kind == M.Command.GOTO
    # 1.5 m from home -> ~15 s + 5 s reserve -> must turn back by t ~ 80 s
    c = m.update(70.0, g, (2.0, 1.5, 0.0), M.NAV_ACTIVE)
    assert m.state == M.EXPLORING
    c = m.update(82.0, g, (2.0, 1.5, 0.0), M.NAV_ACTIVE)
    assert m.state == M.RETURNING and c.kind == M.Command.GOTO
    assert m.finish_reason == "time limit"


def test_manager_blacklists_failed_goal():
    g = room(known_cols=40)
    m = _mgr()
    m.planner.cfg["blacklist_radius"] = 10.0
    m.start(0.0, (0.5, 1.5, 0.0))
    m.update(1.0, g, (0.5, 1.5, 0.0), M.NAV_IDLE)
    assert m.goal is not None
    c = m.update(2.0, g, (0.5, 1.5, 0.0), M.NAV_FAILED)
    assert m.goals_failed == 1 and c.kind != M.Command.GOTO


def test_manager_stuck_goal_gets_cancelled():
    g = room(known_cols=40)
    m = _mgr(progress_timeout=5.0)
    m.planner.cfg["blacklist_radius"] = 10.0
    m.start(0.0, (0.5, 1.5, 0.0))
    m.update(1.0, g, (0.5, 1.5, 0.0), M.NAV_IDLE)
    c = m.update(10.0, g, (0.5, 1.5, 0.0), M.NAV_ACTIVE)
    assert c.kind == M.Command.CANCEL and m.goals_failed == 1


def test_return_failure_finishes_after_retries():
    m = _mgr(return_retries=1)
    m.start(0.0, (0.5, 1.5, 0.0))
    closed = room()
    for t in range(1, 1 + m.cfg["done_confirmations"]):
        c = m.update(float(t), closed, (1.5, 1.5, 0.0), M.NAV_IDLE)
    assert m.state == M.RETURNING
    c = m.update(5.0, closed, (1.5, 1.5, 0.0), M.NAV_FAILED)
    assert c.kind == M.Command.GOTO and m.state == M.RETURNING
    c = m.update(6.0, closed, (1.5, 1.5, 0.0), M.NAV_FAILED)
    assert c.kind == M.Command.FINISH and not m.returned_home


def test_save_map_writes_map_server_files():
    g = room(known_cols=40)
    d = tempfile.mkdtemp()
    save_map(g, os.path.join(d, "m"))
    with open(os.path.join(d, "m.pgm"), "rb") as f:
        raw = f.read()
    assert raw.startswith(b"P5")
    img = np.frombuffer(raw[-g.width * g.height:], np.uint8)
    img = img.reshape(g.height, g.width)[::-1]       # back to y-up
    assert img[5, 5] == 254 and img[5, 50] == 205 and img[0, 0] == 0
    with open(os.path.join(d, "m.yaml")) as f:
        y = f.read()
    assert "image: m.pgm" in y and "resolution: 0.050000" in y


def test_long_frontier_splits_along_principal_axis():
    g = room(known_cols=40)
    m = frontier_mask(g)
    unsplit, _ = cluster_frontiers(m, min_size=5, max_size=0)
    assert len(unsplit) == 1
    split, _ = cluster_frontiers(m, min_size=5, max_size=25)
    assert len(split) >= 2
    assert sum(fr.size for fr in split) == unsplit[0].size


def test_multi_viewpoint_avoids_occluded_centroid():
    # Vertical frontier at x=39; place an obstacle just behind the centroid
    # (y=25..34, x=40) so the centroid viewpoint sees little unknown space,
    # while offset viewpoints near top/bottom see open unknown space.
    g = room(known_cols=40)
    g.data[24:36, 40] = 100
    g._occupied = g._free = g._unknown = None
    p = FrontierPlanner({"strategy": "utility", "robot_radius": 0.2,
                         "max_frontier_size": 0.0, "viewpoint_samples": 3,
                         "min_gain": 0.5})
    r = p.plan(g, (0.5, 1.5, 0.0))
    assert r.status == PlanResult.OK
    assert r.best.gain >= 0.5


def test_held_karp_with_end_cost_matches_brute_force():
    rng = np.random.RandomState(2)
    for n in (4, 6):
        pts = rng.rand(n, 2) * 10
        home = np.array([1.0, 9.0])
        start = np.hypot(pts[:, 0], pts[:, 1])
        end = np.hypot(pts[:, 0] - home[0], pts[:, 1] - home[1])
        cost = np.hypot(pts[:, None, 0] - pts[None, :, 0],
                        pts[:, None, 1] - pts[None, :, 1])
        best = min(tour_cost(start, cost, list(o), end)
                   for o in itertools.permutations(range(n)))
        order = solve_open_tour(start, cost, end)
        assert sorted(order) == list(range(n))
        assert abs(tour_cost(start, cost, order, end) - best) < 1e-9


def test_tour_with_home_prefers_ending_near_home():
    # Room is 6 m wide; robot at center (3.0, 1.5), home near left (0.6, 1.5).
    # Left frontier at x ~ 1.0, right frontier at x ~ 5.0 -> symmetric from robot,
    # so return-aware tour should go right first and finish on the left near home.
    d = np.zeros((60, 120), np.int8)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[:, :20] = -1
    d[:, 100:] = -1
    g = GridMap(d, RES)
    p = FrontierPlanner({"strategy": "tour", "robot_radius": 0.2})
    r = p.plan(g, (3.0, 1.5, 0.0), home=(0.6, 1.5))
    assert r.status == PlanResult.OK
    assert r.best.goal[0] > 3.0


def test_tour_switch_penalty_keeps_current_goal():
    d = np.zeros((60, 120), np.int8)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[:, :20] = -1
    d[:, 100:] = -1
    g = GridMap(d, RES)
    p = FrontierPlanner({"strategy": "tour", "robot_radius": 0.2,
                         "tour_switch_penalty": 2.0})
    # Robot is slightly closer to left, but current_goal is on the right.
    r = p.plan(g, (2.9, 1.5, 0.0), current_goal=(4.5, 1.5))
    assert r.status == PlanResult.OK
    assert r.best.goal[0] > 3.0
