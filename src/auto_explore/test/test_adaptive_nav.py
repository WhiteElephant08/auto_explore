"""Unit tests for the APPLR / LinUCB adaptive navigation parameter tuner."""
from __future__ import absolute_import, division, print_function

import math
import os
import tempfile

import numpy as np

from auto_explore.adaptive_nav import (
    CONTEXT_DIM,
    PROFILES,
    LinUCBTuner,
    compute_reward,
    eligible_arms_for_context,
    extract_context,
)


def _uniform_scan(dist, n=360):
    return np.full(n, dist, dtype=float), 0.0, 2.0 * math.pi / n


def test_extract_context_open_vs_cluttered():
    r_open, a0, da = _uniform_scan(3.0)
    ctx_open, info_open = extract_context(
        r_open, a0, da, progress_speed=0.25, nav_active=True)
    assert ctx_open.shape == (CONTEXT_DIM,)
    assert info_open["d_min"] > 2.5
    assert info_open["clutter_ratio"] == 0.0
    assert info_open["stuck_signal"] == 0.0

    r_tight, a0, da = _uniform_scan(0.35)
    ctx_tight, info_tight = extract_context(
        r_tight, a0, da, progress_speed=0.0, dwa_fails=3, recoveries=1,
        nav_active=True)
    assert info_tight["clutter_ratio"] == 1.0
    assert info_tight["stuck_signal"] == 1.0
    assert info_tight["nav_trouble"] == 1.0
    assert ctx_tight[1] > 0.7  # closeness


def test_context_gating_and_balanced_warmup():
    tuner = LinUCBTuner(alpha=0.5, min_pulls_per_arm=3)
    ctx_open = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    ctx_clut = np.array([1.0, 0.7, 0.6, 0.5, 0.1, 0.0, 0.3])
    ctx_stuck = np.array([1.0, 0.8, 0.7, 0.5, 0.9, 0.8, 0.1])

    assert eligible_arms_for_context(ctx_open) == [0, 1]
    assert eligible_arms_for_context(ctx_clut) == [1, 2]
    assert eligible_arms_for_context(ctx_stuck) == [2, 3]

    # Warmup ensures every eligible arm gets min_pulls_per_arm pulls
    for _ in range(6):
        a, _, _ = tuner.select(ctx_open, explore=True)
        tuner.update(a, ctx_open, 0.5)
    assert tuner.counts[0] == 3 and tuner.counts[1] == 3

    for _ in range(4):
        a, _, _ = tuner.select(ctx_clut, explore=True)
        tuner.update(a, ctx_clut, 0.5)
    assert tuner.counts[2] >= 3

    for _ in range(4):
        a, _, _ = tuner.select(ctx_stuck, explore=True)
        tuner.update(a, ctx_stuck, 0.2)
    assert tuner.counts[3] >= 3


def test_prior_selects_appropriate_profiles_by_regime():
    tuner = LinUCBTuner(alpha=0.0)
    r_open, a0, da = _uniform_scan(3.0)
    ctx_open, _ = extract_context(r_open, a0, da, progress_speed=0.25)
    a_open, _, _ = tuner.select(ctx_open, explore=False)
    assert tuner.profile(a_open)["name"] == "open_fast"

    r_clutter, a0, da = _uniform_scan(0.45)
    ctx_clutter, _ = extract_context(
        r_clutter, a0, da, progress_speed=0.14, angular_speed=0.6)
    a_clutter, _, _ = tuner.select(ctx_clutter, explore=False)
    assert tuner.profile(a_clutter)["name"] == "cluttered_cautious"

    ctx_stuck, _ = extract_context(
        r_clutter, a0, da, progress_speed=0.0, dwa_fails=4, recoveries=1)
    a_stuck, _, _ = tuner.select(ctx_stuck, explore=False)
    assert tuner.profile(a_stuck)["name"] == "tight_escape"


def test_compute_reward_with_relative_escape_improvement():
    r_good = compute_reward(0.48, dt=2.0, d_min=0.90, nav_active=True)
    r_close = compute_reward(0.48, dt=2.0, d_min=0.22, nav_active=True)
    r_stuck = compute_reward(0.01, dt=2.0, d_min=0.25, dwa_fails=3,
                             recoveries=1, nav_active=True)
    r_abort = compute_reward(0.0, dt=2.0, d_min=0.25, goal_aborts=1,
                             nav_active=True)
    assert r_good > 0.5
    assert r_good > r_close > r_stuck > r_abort
    assert compute_reward(0.0, dt=2.0, d_min=0.2, nav_active=False) == 0.0

    # Escaping from prior stall + trouble + close wall earns strong bonus
    r_escaped = compute_reward(
        0.24, dt=2.0, d_min=0.45, dwa_fails=0, recoveries=0, nav_active=True,
        prev_d_min=0.25, prev_stuck=0.95, prev_trouble=1.0)
    r_no_prior = compute_reward(
        0.24, dt=2.0, d_min=0.45, dwa_fails=0, recoveries=0, nav_active=True)
    assert r_escaped > r_no_prior + 1.5


def test_linucb_learns_context_dependent_optimal_arms():
    rng = np.random.RandomState(42)
    tuner = LinUCBTuner(alpha=0.5, prior_lambda=1.0, min_pulls_per_arm=5,
                        prior_weights=np.zeros((len(PROFILES), CONTEXT_DIM)))
    ctx_open = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    ctx_clut = np.array([1.0, 0.75, 0.7, 0.85, 0.1, 0.0, 0.4])
    ctx_stuck = np.array([1.0, 0.85, 0.7, 0.7, 0.95, 0.8, 0.2])
    true_r = {
        "open": [1.1, 0.6, 0.1, -0.5],
        "clut": [-0.8, 0.3, 1.0, 0.1],
        "stuck": [-1.5, -0.8, 0.0, 1.2],
    }
    regimes = [("open", ctx_open), ("clut", ctx_clut), ("stuck", ctx_stuck)]

    for step in range(150):
        name, ctx = regimes[step % 3]
        arm, _, _ = tuner.select(ctx, explore=True)
        r = true_r[name][arm] + rng.normal(0.0, 0.05)
        tuner.update(arm, ctx, r)

    assert tuner.select(ctx_open, explore=False)[0] == 0
    assert tuner.select(ctx_clut, explore=False)[0] == 2
    assert tuner.select(ctx_stuck, explore=False)[0] == 3
    assert all(c >= 5 for c in tuner.counts)


def test_linucb_save_and_load_roundtrip():
    tuner = LinUCBTuner(alpha=0.5, min_pulls_per_arm=10)
    ctx = np.array([1.0, 0.5, 0.4, 0.6, 0.2, 0.3, 0.1])
    tuner.update(1, ctx, 0.75)
    tuner.update(2, ctx, -0.40)

    d = tempfile.mkdtemp()
    path = os.path.join(d, "policy.json")
    tuner.save(path)
    loaded = LinUCBTuner.load(path)
    assert loaded.total_updates == 2
    assert loaded.min_pulls_per_arm == 10
    assert loaded.counts == tuner.counts
    for a in range(tuner.n_arms):
        assert np.allclose(loaded.A[a], tuner.A[a])
        assert np.allclose(loaded.b[a], tuner.b[a])
        assert np.allclose(loaded.theta(a), tuner.theta(a))


def test_blacklisted_goal_advances_corridor_frontier():
    """Blacklisting a reached goal at a corridor exit must not drop a frontier
    when another un-blacklisted safe cell exists within max_goal_offset."""
    from auto_explore.grid import GridMap
    from auto_explore.planner import FrontierPlanner, PlanResult

    # 3m x 4m corridor: x in [0, 2.2m] known free, x > 2.2m unknown
    d = np.full((60, 80), -1, dtype=np.int8)
    d[10:50, 4:44] = 0
    d[10, 4:44] = 100
    d[49, 4:44] = 100
    d[10:50, 4] = 100
    g = GridMap(d, 0.05)

    p = FrontierPlanner({"strategy": "nearest", "robot_radius": 0.25,
                         "blacklist_radius": 0.5, "max_goal_offset": 1.0})
    r1 = p.plan(g, (0.8, 1.5, 0.0))
    assert r1.status == PlanResult.OK
    g1 = r1.best.goal

    # Blacklist the first chosen goal; planner must pick an adjacent un-blacklisted
    # safe cell rather than dropping the entire corridor frontier.
    p.add_blacklist(g1[0], g1[1])
    r2 = p.plan(g, (0.8, 1.5, 0.0))
    assert r2.status == PlanResult.OK
    assert math.hypot(r2.best.goal[0] - g1[0], r2.best.goal[1] - g1[1]) > 0.45
