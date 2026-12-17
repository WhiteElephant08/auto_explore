"""Contextual-bandit (LinUCB) adaptive parameter tuning for move_base / DWA.

Inspired by APPLR (Xiao et al., IEEE RA-L 2021, "Adaptive Planner Parameter
Learning from Reinforcement") and Disjoint LinUCB (Li et al., WWW 2010):
instead of replacing the classical navigation stack with an end-to-end policy,
a lightweight contextual bandit selects among safe, bounded DWA + costmap
parameter profiles online based on local LiDAR geometry and navigation health.

Key robotics-RL safeguards built into this module:
  1. Safe context-gated exploration + per-arm minimum warmup pulls to prevent
     early arm collapse without running unsafe profiles in mismatched regimes.
  2. Relative-improvement reward shaping so escape/recovery profiles receive
     positive credit when they clear stalls, increase obstacle clearance, or
     reduce DWA/recovery errors.

Pure Python + NumPy (no ROS dependency) so the learning logic is unit-testable
offline and identical to what runs inside scripts/adaptive_nav_tuner.py.
"""
from __future__ import absolute_import, division, print_function

import json
import math
import os

import numpy as np

# 7-dimensional normalized context feature vector:
#   0: bias (1.0)
#   1: closeness       - proximity of 5th-percentile obstacle distance
#   2: front_closeness - proximity of obstacle in front +/-45 deg sector
#   3: clutter_ratio   - fraction of valid beams within 0.85 m
#   4: stuck_signal    - low forward progress while a nav goal is active
#   5: nav_trouble     - recent DWA failures / recovery triggers
#   6: high_turn       - high angular velocity (tight maneuvering)
FEATURE_NAMES = (
    "bias",
    "closeness",
    "front_closeness",
    "clutter_ratio",
    "stuck_signal",
    "nav_trouble",
    "high_turn",
)
CONTEXT_DIM = len(FEATURE_NAMES)

# Safe discrete parameter profiles applied via ROS1 dynamic_reconfigure.
# Every parameter is bounded inside verified move_base/DWA/costmap limits.
PROFILES = (
    {
        "name": "open_fast",
        "dwa": {
            "max_vel_x": 0.30,
            "max_vel_trans": 0.30,
            "min_vel_x": -0.05,
            "max_vel_theta": 1.2,
            "occdist_scale": 0.04,
            "path_distance_bias": 32.0,
            "goal_distance_bias": 20.0,
            "sim_time": 1.8,
            "vx_samples": 10,
            "vth_samples": 20,
        },
        "local_inflation": {
            "inflation_radius": 0.42,
            "cost_scaling_factor": 4.2,
        },
        "global_inflation": {
            "inflation_radius": 0.45,
            "cost_scaling_factor": 3.8,
        },
    },
    {
        "name": "balanced_cruise",
        "dwa": {
            "max_vel_x": 0.24,
            "max_vel_trans": 0.24,
            "min_vel_x": -0.08,
            "max_vel_theta": 1.1,
            "occdist_scale": 0.10,
            "path_distance_bias": 28.0,
            "goal_distance_bias": 20.0,
            "sim_time": 1.6,
            "vx_samples": 12,
            "vth_samples": 24,
        },
        "local_inflation": {
            "inflation_radius": 0.50,
            "cost_scaling_factor": 3.0,
        },
        "global_inflation": {
            "inflation_radius": 0.52,
            "cost_scaling_factor": 3.0,
        },
    },
    {
        "name": "cluttered_cautious",
        "dwa": {
            "max_vel_x": 0.18,
            "max_vel_trans": 0.18,
            "min_vel_x": -0.10,
            "max_vel_theta": 1.0,
            "occdist_scale": 0.22,
            "path_distance_bias": 24.0,
            "goal_distance_bias": 16.0,
            "sim_time": 1.4,
            "vx_samples": 14,
            "vth_samples": 28,
        },
        "local_inflation": {
            "inflation_radius": 0.56,
            "cost_scaling_factor": 2.2,
        },
        "global_inflation": {
            "inflation_radius": 0.58,
            "cost_scaling_factor": 2.2,
        },
    },
    {
        "name": "tight_escape",
        "dwa": {
            "max_vel_x": 0.15,
            "max_vel_trans": 0.15,
            "min_vel_x": -0.14,
            "max_vel_theta": 1.2,
            "occdist_scale": 0.05,
            "path_distance_bias": 18.0,
            "goal_distance_bias": 24.0,
            "sim_time": 1.0,
            "vx_samples": 14,
            "vth_samples": 32,
        },
        "local_inflation": {
            "inflation_radius": 0.30,
            "cost_scaling_factor": 6.0,
        },
        "global_inflation": {
            "inflation_radius": 0.48,
            "cost_scaling_factor": 3.0,
        },
    },
)

# Informative Bayesian ridge prior weights theta_0 per profile so episode 1
# already behaves safely before online experience accumulates.
# Columns match FEATURE_NAMES:
#   [bias, closeness, front_close, clutter, stuck, nav_trouble, high_turn]
DEFAULT_PRIOR_WEIGHTS = np.array([
    [0.75, -0.75, -0.55, -0.80, -0.60, -0.90, -0.25],  # open_fast
    [0.55, -0.15, -0.15,  0.15, -0.25, -0.45,  0.10],  # balanced_cruise
    [0.35,  0.55,  0.50,  0.85,  0.15,  0.10,  0.35],  # cluttered_cautious
    [-0.25, 0.25,  0.20,  0.10,  0.95,  1.35,  0.15],  # tight_escape
], dtype=float)


def _wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def extract_context(ranges, angle_min, angle_increment,
                    range_min=0.05, range_max=3.5,
                    progress_speed=0.0, angular_speed=0.0,
                    dwa_fails=0, recoveries=0, nav_active=True):
    """Build the 7-D normalized context vector and raw diagnostic metrics.

    ranges: 1-D sequence of LiDAR distances (may contain inf/nan).
    """
    arr = np.asarray(ranges, dtype=float)
    n = arr.size
    if n == 0:
        d_min = d_front = d_rear = float(range_max)
        clutter_ratio = 0.0
    else:
        angles = angle_min + np.arange(n, dtype=float) * angle_increment
        angles = np.array([_wrap_angle(float(a)) for a in angles], dtype=float)
        valid = (np.isfinite(arr)
                 & (arr >= max(1e-3, float(range_min)))
                 & (arr <= float(range_max)))
        if not np.any(valid):
            d_min = d_front = d_rear = float(range_max)
            clutter_ratio = 0.0
        else:
            vr = arr[valid]
            va = angles[valid]
            # 5th percentile suppresses single-ray noise while reacting quickly
            d_min = float(np.percentile(vr, 5))
            clutter_ratio = float(np.mean(vr < 0.85))

            front_mask = np.abs(va) <= math.radians(45.0)
            if np.any(front_mask):
                d_front = float(np.percentile(vr[front_mask], 10))
            else:
                d_front = float(range_max)

            rear_mask = np.abs(va) >= math.radians(145.0)
            if np.any(rear_mask):
                d_rear = float(np.percentile(vr[rear_mask], 10))
            else:
                d_rear = float(range_max)

    closeness = float(np.clip((1.0 - d_min) / 0.80, 0.0, 1.0))
    front_closeness = float(np.clip((1.0 - d_front) / 0.80, 0.0, 1.0))
    clutter = float(np.clip(clutter_ratio, 0.0, 1.0))
    if nav_active:
        stuck_signal = float(np.clip(1.0 - float(progress_speed) / 0.12,
                                     0.0, 1.0))
    else:
        stuck_signal = 0.0
    nav_trouble = float(np.clip(
        (float(dwa_fails) + 3.0 * float(recoveries)) / 5.0, 0.0, 1.0))
    high_turn = float(np.clip(abs(float(angular_speed)) / 1.0, 0.0, 1.0))

    ctx = np.array([
        1.0,
        closeness,
        front_closeness,
        clutter,
        stuck_signal,
        nav_trouble,
        high_turn,
    ], dtype=float)
    info = {
        "d_min": d_min,
        "d_front": d_front,
        "d_rear": d_rear,
        "clutter_ratio": clutter,
        "stuck_signal": stuck_signal,
        "nav_trouble": nav_trouble,
    }
    return ctx, info


def eligible_arms_for_context(ctx, n_arms=4):
    """Return safe, context-appropriate candidate arms for exploration.

    Prevents cross-regime poisoning during training (e.g. never forces
    open_fast while wedged against a pillar, and never wastes tight_escape
    pulls when cruising smoothly in wide-open space).
    """
    if n_arms != 4:
        return list(range(n_arms))
    closeness = float(ctx[1])
    clutter = float(ctx[3])
    stuck = float(ctx[4])
    trouble = float(ctx[5])

    # Trouble / stall regime: compare cautious vs escape
    if stuck >= 0.70 or trouble >= 0.40:
        return [2, 3]
    # Cluttered / tight obstacle regime (d_min < ~0.65 m or clutter > 0.22)
    if closeness >= 0.44 or clutter >= 0.22:
        return [1, 2]
    # Open space / corridor regime: compare open_fast vs balanced_cruise
    return [0, 1]


def compute_reward(displacement, dt, d_min, dwa_fails=0, recoveries=0,
                   goal_aborts=0, nav_active=True, progress_toward_goal=None,
                   prev_d_min=None, prev_stuck=0.0, prev_trouble=0.0):
    """Compute bounded step reward with relative-improvement shaping.

    Positive reward for smooth forward/goal progress AND for escaping prior
    trouble/stalls or gaining obstacle clearance; penalties for scraping close
    to obstacles, stalling, DWA failures, recovery triggers, and goal aborts.
    """
    dt = max(1e-3, float(dt))
    if not nav_active:
        return 0.0

    speed = float(displacement) / dt
    if progress_toward_goal is not None:
        speed_metric = float(progress_toward_goal) / dt
    else:
        speed_metric = speed

    # Smooth cruising (~0.24 m/s -> +0.96, open_fast ~0.30 m/s -> +1.20)
    r_progress = 4.0 * float(np.clip(speed_metric, -0.10, 0.35))

    # Penalize encroaching closer than 0.34 m to obstacles
    r_clearance = -1.2 * max(0.0, (0.34 - float(d_min)) / 0.15)

    # Explicit penalty when nearly stationary under an active navigation goal
    r_stall = -1.0 if float(displacement) < 0.04 else 0.0

    # Navigation health penalties
    r_dwa = -0.20 * min(float(dwa_fails), 6.0)
    r_rec = -1.2 * float(recoveries)
    r_abort = -2.5 * float(goal_aborts)

    # Relative-improvement shaping: credit arms that successfully resolve
    # prior stalls, clear DWA/recovery trouble, or pull away from obstacles
    cur_stuck = float(np.clip(1.0 - speed / 0.12, 0.0, 1.0))
    cur_trouble = float(np.clip(
        (float(dwa_fails) + 3.0 * float(recoveries)) / 5.0, 0.0, 1.0))
    r_improve = 0.0
    if float(prev_trouble) > 0.30 and cur_trouble < float(prev_trouble):
        r_improve += 1.2 * (float(prev_trouble) - cur_trouble)
    if float(prev_stuck) > 0.60 and cur_stuck < float(prev_stuck):
        r_improve += 1.0 * (float(prev_stuck) - cur_stuck)
    if (prev_d_min is not None and float(prev_d_min) < 0.35
            and float(d_min) > float(prev_d_min) + 0.03):
        r_improve += 1.0 * min(1.0, (float(d_min) - float(prev_d_min)) / 0.15)

    total = (r_progress + r_clearance + r_stall + r_dwa + r_rec
             + r_abort + r_improve)
    return float(np.clip(total, -4.0, 2.5))


class LinUCBTuner(object):
    """Disjoint LinUCB contextual bandit over discrete safe parameter profiles."""

    def __init__(self, profiles=None, alpha=0.55, prior_lambda=2.0,
                 prior_weights=None, min_pulls_per_arm=12):
        self.profiles = tuple(PROFILES if profiles is None else profiles)
        self.n_arms = len(self.profiles)
        self.dim = CONTEXT_DIM
        self.alpha = float(alpha)
        self.prior_lambda = float(prior_lambda)
        self.min_pulls_per_arm = int(min_pulls_per_arm)

        if prior_weights is None:
            if self.n_arms == DEFAULT_PRIOR_WEIGHTS.shape[0]:
                prior = DEFAULT_PRIOR_WEIGHTS.copy()
            else:
                prior = np.zeros((self.n_arms, self.dim), dtype=float)
        else:
            prior = np.asarray(prior_weights, dtype=float)
            if prior.shape != (self.n_arms, self.dim):
                raise ValueError("prior_weights shape mismatch: expected %s"
                                 % ((self.n_arms, self.dim),))

        # Bayesian ridge initialization: A_a = lambda * I, b_a = lambda * theta_0
        self.A = [self.prior_lambda * np.eye(self.dim, dtype=float)
                  for _ in range(self.n_arms)]
        self.b = [self.prior_lambda * prior[i].copy()
                  for i in range(self.n_arms)]
        self.counts = [0 for _ in range(self.n_arms)]
        self.reward_sums = [0.0 for _ in range(self.n_arms)]
        self.total_updates = 0

    def theta(self, arm):
        return np.linalg.solve(self.A[arm], self.b[arm])

    def select(self, ctx, explore=True, use_context_gate=True):
        """Return (best_arm, expected_rewards, ucb_scores).

        In training mode (explore=True):
          - Restricts exploration to context-appropriate safe arms when
            use_context_gate=True.
          - Guarantees balanced warmup: if any eligible arm has fewer than
            min_pulls_per_arm updates, picks the least-pulled eligible arm.
        In evaluation mode (explore=False):
          - Picks the highest expected-reward arm among eligible arms (or all
            arms if use_context_gate=False) with alpha=0.
        """
        x = np.asarray(ctx, dtype=float).reshape(self.dim)
        means = np.zeros(self.n_arms, dtype=float)
        ucbs = np.zeros(self.n_arms, dtype=float)
        alpha = self.alpha if explore else 0.0
        for a in range(self.n_arms):
            A_inv_x = np.linalg.solve(self.A[a], x)
            th = np.linalg.solve(self.A[a], self.b[a])
            mu = float(np.dot(th, x))
            bonus = alpha * math.sqrt(max(0.0, float(np.dot(x, A_inv_x))))
            means[a] = mu
            ucbs[a] = mu + bonus

        candidates = (eligible_arms_for_context(x, self.n_arms)
                      if use_context_gate else list(range(self.n_arms)))

        if explore and self.min_pulls_per_arm > 0:
            under = [a for a in candidates
                     if self.counts[a] < self.min_pulls_per_arm]
            if under:
                best = min(under, key=lambda a: (self.counts[a], -ucbs[a]))
                return int(best), means, ucbs

        best = max(candidates, key=lambda a: ucbs[a])
        return int(best), means, ucbs

    def update(self, arm, ctx, reward):
        """Online ridge update for the chosen arm."""
        a = int(arm)
        x = np.asarray(ctx, dtype=float).reshape(self.dim)
        r = float(reward)
        self.A[a] = self.A[a] + np.outer(x, x)
        self.b[a] = self.b[a] + r * x
        self.counts[a] += 1
        self.reward_sums[a] += r
        self.total_updates += 1

    def profile(self, arm):
        return self.profiles[int(arm)]

    def to_dict(self):
        return {
            "version": 2,
            "feature_names": list(FEATURE_NAMES),
            "profile_names": [p["name"] for p in self.profiles],
            "alpha": self.alpha,
            "prior_lambda": self.prior_lambda,
            "min_pulls_per_arm": self.min_pulls_per_arm,
            "total_updates": int(self.total_updates),
            "counts": [int(c) for c in self.counts],
            "reward_sums": [float(s) for s in self.reward_sums],
            "A": [m.tolist() for m in self.A],
            "b": [v.tolist() for v in self.b],
            "theta": [self.theta(i).tolist() for i in range(self.n_arms)],
        }

    @classmethod
    def from_dict(cls, data, profiles=None, alpha=None,
                  min_pulls_per_arm=None):
        tuner = cls(
            profiles=profiles,
            alpha=data.get("alpha", 0.55) if alpha is None else alpha,
            prior_lambda=data.get("prior_lambda", 2.0),
            min_pulls_per_arm=(data.get("min_pulls_per_arm", 12)
                               if min_pulls_per_arm is None
                               else min_pulls_per_arm),
        )
        if len(data.get("A", [])) != tuner.n_arms:
            raise ValueError("saved policy arm count does not match profiles")
        tuner.A = [np.asarray(m, dtype=float) for m in data["A"]]
        tuner.b = [np.asarray(v, dtype=float) for v in data["b"]]
        tuner.counts = [int(c) for c in data.get("counts", [0] * tuner.n_arms)]
        tuner.reward_sums = [float(s) for s in data.get("reward_sums",
                                                        [0.0] * tuner.n_arms)]
        tuner.total_updates = int(data.get("total_updates",
                                           sum(tuner.counts)))
        return tuner

    def save(self, path):
        path = os.path.expanduser(path)
        parent = os.path.dirname(path)
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=2, sort_keys=True)

    @classmethod
    def load(cls, path, profiles=None, alpha=None, min_pulls_per_arm=None):
        path = os.path.expanduser(path)
        with open(path, "r") as f:
            data = json.load(f)
        return cls.from_dict(data, profiles=profiles, alpha=alpha,
                             min_pulls_per_arm=min_pulls_per_arm)
