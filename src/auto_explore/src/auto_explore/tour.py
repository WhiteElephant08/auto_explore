"""Open travelling-salesman tour over frontier goals.

The tour starts at the robot, visits every candidate once and does not
return. This is the global-tour idea of FUEL (Zhou et al., RA-L 2021), which
solves the same open ATSP with LKH; here the candidate count is small, so an
exact Held-Karp DP is used up to EXACT_MAX goals and nearest-neighbour +
2-opt above that.
"""
from __future__ import absolute_import, division, print_function

import itertools

import numpy as np

EXACT_MAX = 10
BIG = 1e6


def tour_cost(start_cost, cost, order, end_cost=None):
    if not order:
        return 0.0
    c = start_cost[order[0]]
    for a, b in zip(order[:-1], order[1:]):
        c += cost[a, b]
    if end_cost is not None:
        c += end_cost[order[-1]]
    return float(c)


def _held_karp(start_cost, cost, end_cost=None):
    n = len(start_cost)
    full = 1 << n
    dp = np.full((full, n), np.inf)
    parent = np.full((full, n), -1, dtype=np.int64)
    for i in range(n):
        dp[1 << i, i] = start_cost[i]
    for mask in range(1, full):
        row = dp[mask]
        for last in range(n):
            v = row[last]
            if not (mask >> last) & 1 or v == np.inf:
                continue
            for nxt in range(n):
                if (mask >> nxt) & 1:
                    continue
                m2 = mask | (1 << nxt)
                c = v + cost[last, nxt]
                if c < dp[m2, nxt]:
                    dp[m2, nxt] = c
                    parent[m2, nxt] = last
    mask = full - 1
    final = dp[mask] + end_cost if end_cost is not None else dp[mask]
    last = int(np.argmin(final))
    order = []
    while last >= 0:
        order.append(last)
        prev = int(parent[mask, last])
        mask &= ~(1 << last)
        last = prev
    order.reverse()
    return order


def _nn_2opt(start_cost, cost, end_cost=None):
    n = len(start_cost)
    left = set(range(n))
    cur = int(np.argmin(start_cost))
    order = [cur]
    left.discard(cur)
    while left:
        cur = min(left, key=lambda j: cost[cur, j])
        order.append(cur)
        left.discard(cur)
    best = tour_cost(start_cost, cost, order, end_cost)

    if end_cost is not None:
        left_rev = set(range(n))
        cur_rev = int(np.argmin(end_cost))
        rev = [cur_rev]
        left_rev.discard(cur_rev)
        while left_rev:
            cur_rev = min(left_rev, key=lambda j: cost[j, cur_rev])
            rev.append(cur_rev)
            left_rev.discard(cur_rev)
        rev.reverse()
        rev_cost = tour_cost(start_cost, cost, rev, end_cost)
        if rev_cost < best:
            order, best = rev, rev_cost

    improved = True
    while improved:
        improved = False
        for i, j in itertools.combinations(range(n), 2):
            cand = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
            c = tour_cost(start_cost, cost, cand, end_cost)
            if c < best - 1e-9:
                order, best, improved = cand, c, True
    return order


def solve_open_tour(start_cost, cost, end_cost=None):
    """start_cost[i]: robot -> goal i; cost[i, j]: goal i -> goal j.

    When end_cost is given, minimizes open tour cost plus end_cost[order[-1]]
    (e.g. return-to-home cost). Infinite costs (no path) are replaced by a
    large constant so the solver still returns an order.
    """
    start_cost = np.where(np.isfinite(start_cost), start_cost, BIG)
    cost = np.where(np.isfinite(cost), cost, BIG)
    if end_cost is not None:
        end_cost = np.where(np.isfinite(end_cost), end_cost, BIG)
    n = len(start_cost)
    if n == 0:
        return []
    if n == 1:
        return [0]
    if n <= EXACT_MAX:
        return _held_karp(start_cost, cost, end_cost)
    return _nn_2opt(start_cost, cost, end_cost)
