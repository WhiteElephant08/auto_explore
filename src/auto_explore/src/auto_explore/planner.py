"""Frontier goal selection.

Each planning cycle:
  1. safe cells = known free cells with clearance >= robot_radius;
  2. geodesic distance field from the robot over the safe cells;
  3. frontier clusters; each one is anchored to a reachable safe goal cell
     within max_goal_offset of a frontier cell;
  4. candidates are scored and the best one is returned.

Scoring strategies (only the score differs, goal anchoring is shared):
  nearest  -- shortest path length (Yamauchi 1997, frontier-based exploration)
  greedy   -- explore_lite style cost: potential_scale * euclidean distance
              - gain_scale * frontier length
  utility  -- information gain discounted by path length and heading change,
              U = G * exp(-lambda * L) * exp(-mu * |dtheta|),
              G = unknown area visible from the goal (ray casting)
              (Gonzalez-Banos & Latombe 2002), plus goal hysteresis.
  tour     -- FUEL-style global tour (Zhou et al., RA-L 2021): open TSP over
              all candidate goals with path-length/turn time costs; the first
              goal of the tour is chosen, so pockets near the robot are
              finished before it leaves an area. With a time budget that the
              tour cannot fit into, it falls back to the utility score
              (largest gain per cost first).
"""
from __future__ import absolute_import, division, print_function

import math

import numpy as np
from scipy import ndimage

from auto_explore.frontier import cluster_frontiers, frontier_mask
from auto_explore.geodesic import (DistanceField, clearance, nearest_true,
                                   pairwise_distances)
from auto_explore.tour import solve_open_tour, tour_cost

DEFAULTS = {
    "strategy": "tour",
    "robot_radius": 0.25,        # m, clearance required along paths/at goals;
                                 # keep >= costmap inscribed radius + margin
    "min_frontier_size": 0.30,   # m, shorter frontier clusters are ignored
    "max_frontier_size": 4.0,    # m, split clusters longer than this (0=off)
    "viewpoint_samples": 3,      # anchor samples per frontier cluster
    "max_goal_offset": 1.0,      # m, max distance goal cell <-> frontier cell
    "gain_radius": 2.5,          # m, range of the information-gain rays
    "gain_rays": 48,             # rays cast from each candidate goal
    "min_gain": 0.25,            # m^2, candidates seeing less are ignored
    "distance_weight": 0.25,     # lambda [1/m]
    "turn_weight": 0.1,          # mu [1/rad]
    "hysteresis": 0.7,           # keep current goal while U >= ratio * U_best
    "goal_match_dist": 0.8,      # m, candidate this close = the current goal
    "blacklist_radius": 0.5,     # m
    "seed_search_radius": 0.6,   # m, robot cell -> nearest safe cell
    "potential_scale": 3.0,      # greedy only
    "gain_scale": 1.0,           # greedy only
    "tour_max_candidates": 25,   # tour only, nearest ones are kept
    "nominal_speed": 0.3,        # m/s, tour time cost
    "nominal_turn_speed": 1.0,   # rad/s, tour time cost
    "tour_resolution": 0.1,      # m, grid used for goal-to-goal distances
    "budget_factor": 2.0,        # use utility when factor * tour time > budget
    "tour_return_weight": 1.0,   # weight on candidate->home time in tour (0=open)
    "tour_switch_penalty": 2.0,  # s added to switching away from current_goal
}

STRATEGIES = ("utility", "nearest", "greedy", "tour")


def make_config(overrides=None):
    cfg = dict(DEFAULTS)
    if overrides:
        unknown = set(overrides) - set(DEFAULTS)
        if unknown:
            raise KeyError("unknown planner parameters: %s" % sorted(unknown))
        cfg.update(overrides)
    if cfg["strategy"] not in STRATEGIES:
        raise ValueError("strategy must be one of %s" % (STRATEGIES,))
    return cfg


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Candidate(object):
    __slots__ = ("goal", "goal_yaw", "frontier_point", "path_length", "gain",
                 "size", "score", "label", "cell")

    def __init__(self, goal, goal_yaw, frontier_point, path_length, gain,
                 size, label, cell=None):
        self.cell = cell                    # (gx, gy) of the goal
        self.goal = goal                    # (x, y) world
        self.goal_yaw = goal_yaw
        self.frontier_point = frontier_point  # (x, y) world
        self.path_length = path_length      # m
        self.gain = gain                    # m^2 unknown visible from goal
        self.size = size                    # m frontier length
        self.score = 0.0
        self.label = label


class PlanResult(object):
    OK = "ok"                   # goal chosen
    NO_FRONTIER = "no_frontier"  # nothing left to explore from here
    NO_SEED = "no_seed"          # robot is not on a safe known cell

    def __init__(self, status, grid, best=None, candidates=(),
                 frontier_cells=None, field=None, reach_offset=None,
                 mode="", tour_time=float("nan")):
        self.status = status
        self.mode = mode              # scoring actually used
        self.tour_time = tour_time    # s, estimated time of the full tour
        self.best = best
        self.candidates = list(candidates)
        self.frontier_cells = frontier_cells  # (xs, ys) world, for display
        self._grid = grid
        self._field = field
        self._reach_offset = reach_offset

    def path_distance(self, x, y):
        """Approximate path length from the robot to (x, y); inf if unknown."""
        if self._field is None:
            return float("inf")
        gx, gy = self._grid.world_to_grid(x, y)
        if not self._grid.in_bounds(gx, gy):
            return float("inf")
        dist_cells, (iy, ix) = self._reach_offset
        d = self._field.dist[iy[gy, gx], ix[gy, gx]]
        return float(d + dist_cells[gy, gx] * self._grid.resolution)


class FrontierPlanner(object):

    def __init__(self, config=None):
        self.cfg = make_config(config)
        self.blacklist = []     # world points never to be chosen again
        self._rays_key = None

    def _visible_unknown(self, grid, gx, gy):
        """Unknown area (m^2) seen from cell (gx, gy): rays stop at occupied
        cells, unknown cells are see-through, off-map counts as unknown."""
        key = (grid.resolution, self.cfg["gain_radius"], self.cfg["gain_rays"])
        if self._rays_key != key:
            res = grid.resolution
            ang = np.linspace(0.0, 2.0 * math.pi, self.cfg["gain_rays"],
                              endpoint=False)
            steps = np.arange(res, self.cfg["gain_radius"], 0.7 * res)
            self._ray_dx = np.rint(np.cos(ang)[:, None] * steps / res).astype(int)
            self._ray_dy = np.rint(np.sin(ang)[:, None] * steps / res).astype(int)
            self._rays_key = key
        xs = gx + self._ray_dx
        ys = gy + self._ray_dy
        inside = (xs >= 0) & (ys >= 0) & (xs < grid.width) & (ys < grid.height)
        occ = np.zeros(xs.shape, dtype=bool)
        occ[inside] = grid.occupied[ys[inside], xs[inside]]
        unk = np.ones(xs.shape, dtype=bool)
        unk[inside] = grid.unknown[ys[inside], xs[inside]]
        visible = ~np.maximum.accumulate(occ, axis=1)
        sel = visible & unk
        if not sel.any():
            return 0.0
        span = 2 * self._ray_dx.max() + grid.width + 1
        keys = ys[sel].astype(np.int64) * span + xs[sel]
        return float(np.unique(keys).size) * grid.resolution ** 2

    def add_blacklist(self, x, y):
        self.blacklist.append((float(x), float(y)))

    def clear_blacklist(self):
        self.blacklist = []

    def _blacklisted(self, xs, ys):
        out = np.zeros(np.shape(xs), dtype=bool)
        if not self.blacklist:
            return out
        r2 = self.cfg["blacklist_radius"] ** 2
        for bx, by in self.blacklist:
            out |= (xs - bx) ** 2 + (ys - by) ** 2 <= r2
        return out

    def plan(self, grid, pose, current_goal=None, time_budget=None, home=None):
        """pose = (x, y, yaw) in the map frame; current_goal = (x, y) or None.

        time_budget: seconds left for exploring (None = unlimited); only the
        tour strategy uses it.
        home: optional (x, y) start pose for return-aware tour ordering.
        """
        cfg = self.cfg
        res = grid.resolution
        safe = grid.free & (clearance(grid.occupied, res) >= cfg["robot_radius"])

        rx, ry, ryaw = pose
        rgx, rgy = grid.world_to_grid(rx, ry)
        seed = nearest_true(safe, rgx, rgy,
                            int(math.ceil(cfg["seed_search_radius"] / res)))
        if seed is None:
            return PlanResult(PlanResult.NO_SEED, grid)
        field = DistanceField(safe, seed, res)
        reach = field.reachable()
        # distance (cells) and index of the nearest reachable cell, per cell
        offset, inds = ndimage.distance_transform_edt(~reach,
                                                      return_indices=True)
        reach_offset = (offset, (inds[0], inds[1]))

        fmask = frontier_mask(grid)
        fys, fxs = np.nonzero(fmask)
        fwx, fwy = grid.grid_to_world(fxs, fys)
        min_cells = max(1, int(math.ceil(cfg["min_frontier_size"] / res)))
        max_cells = (int(math.ceil(cfg["max_frontier_size"] / res))
                     if cfg["max_frontier_size"] > 0.0 else 0)
        clusters, _ = cluster_frontiers(fmask, min_cells, max_cells)

        max_off = cfg["max_goal_offset"] / res
        n_samples = max(1, int(cfg["viewpoint_samples"]))

        cands = []
        for fr in clusters:
            cx, cy = fr.cells_x, fr.cells_y
            wx, wy = grid.grid_to_world(cx, cy)
            ok = (offset[cy, cx] <= max_off) & ~self._blacklisted(wx, wy)
            if not ok.any():
                continue
            cx, cy = cx[ok], cy[ok]
            mx, my = fr.centroid
            k_cent = int(np.argmin((cx - mx) ** 2 + (cy - my) ** 2))
            anchors = [k_cent]
            if n_samples > 1 and cx.size >= 3:
                pts = np.column_stack((cx.astype(float), cy.astype(float)))
                pts_c = pts - pts.mean(axis=0)
                vals, vecs = np.linalg.eigh(np.cov(pts_c, rowvar=False))
                proj = pts_c.dot(vecs[:, int(np.argmax(vals))])
                order_p = np.argsort(proj)
                for q in np.linspace(0.25, 0.75, n_samples):
                    idx = int(order_p[min(len(order_p) - 1,
                                          int(round(q * (len(order_p) - 1))))])
                    if idx not in anchors:
                        anchors.append(idx)

            best_vp = None
            best_vp_val = -1.0
            centroid_val = None
            seen_cells = set()
            for i_anc, k in enumerate(anchors):
                fx, fy = int(cx[k]), int(cy[k])
                gyc, gxc = int(inds[0][fy, fx]), int(inds[1][fy, fx])
                if (gxc, gyc) in seen_cells:
                    continue
                seen_cells.add((gxc, gyc))
                gwx, gwy = grid.grid_to_world(gxc, gyc)
                gwx, gwy = float(gwx), float(gwy)
                if self._blacklisted(np.array([gwx]), np.array([gwy]))[0]:
                    continue
                gain = self._visible_unknown(grid, gxc, gyc)
                if gain < cfg["min_gain"]:
                    continue
                length = float(field.dist[gyc, gxc] + offset[fy, fx] * res)
                val = gain * math.exp(-cfg["distance_weight"] * length)
                if i_anc == 0:
                    centroid_val = val
                    best_vp_val = val
                    best_vp = (gxc, gyc, gwx, gwy, fx, fy, gain, length)
                elif centroid_val is None:
                    if val > best_vp_val:
                        best_vp_val = val
                        best_vp = (gxc, gyc, gwx, gwy, fx, fy, gain, length)
                elif val > 1.15 * centroid_val and val > best_vp_val:
                    best_vp_val = val
                    best_vp = (gxc, gyc, gwx, gwy, fx, fy, gain, length)

            if best_vp is None:
                continue
            gxc, gyc, gwx, gwy, fx, fy, gain, length = best_vp
            fpx, fpy = grid.grid_to_world(fx, fy)
            fpx, fpy = float(fpx), float(fpy)
            yaw = math.atan2(fpy - gwy, fpx - gwx)
            c = Candidate((gwx, gwy), yaw, (fpx, fpy), length, gain,
                          fr.size * res, fr.label, (gxc, gyc))
            c.score = self._score(c, wx, wy, rx, ry, ryaw)
            cands.append(c)

        if not cands:
            return PlanResult(PlanResult.NO_FRONTIER, grid,
                              frontier_cells=(fwx, fwy), field=field,
                              reach_offset=reach_offset)
        mode, tour_time = cfg["strategy"], float("nan")
        if mode == "tour":
            cands, tour_time = self._order_by_tour(
                cands, safe, res, rx, ry, ryaw,
                grid=grid, current_goal=current_goal, home=home)
            if (time_budget is not None
                    and cfg["budget_factor"] * tour_time > time_budget):
                mode = "utility"
                for c in cands:
                    c.score = self._utility(c, rx, ry, ryaw)
        cands.sort(key=lambda c: -c.score)
        best = cands[0]
        if current_goal is not None and mode == "utility":
            best = self._apply_hysteresis(cands, current_goal)
        return PlanResult(PlanResult.OK, grid, best, cands, (fwx, fwy),
                          field, reach_offset, mode, tour_time)

    def _score(self, c, wx, wy, rx, ry, ryaw):
        """Higher is better. wx, wy: world coords of the cluster's cells."""
        cfg = self.cfg
        s = cfg["strategy"]
        if s == "nearest":
            return -c.path_length
        if s == "greedy":
            # explore_lite: euclidean distance to the closest frontier cell
            d = math.sqrt(float(np.min((wx - rx) ** 2 + (wy - ry) ** 2)))
            return -(cfg["potential_scale"] * d - cfg["gain_scale"] * c.size)
        return self._utility(c, rx, ry, ryaw)

    def _utility(self, c, rx, ry, ryaw):
        cfg = self.cfg
        dtheta = abs(_wrap(math.atan2(c.goal[1] - ry, c.goal[0] - rx) - ryaw))
        return (c.gain * math.exp(-cfg["distance_weight"] * c.path_length)
                * math.exp(-cfg["turn_weight"] * dtheta))

    def _order_by_tour(self, cands, safe, res, rx, ry, ryaw,
                       grid=None, current_goal=None, home=None):
        """Score = minus position in the tour.

        Returns (kept candidates, estimated exploration tour time in s)."""
        cfg = self.cfg
        cands = sorted(cands, key=lambda c: c.path_length)
        cands = cands[:cfg["tour_max_candidates"]]
        v, w = cfg["nominal_speed"], cfg["nominal_turn_speed"]
        start = np.array([
            c.path_length / v + abs(_wrap(math.atan2(c.goal[1] - ry,
                                                     c.goal[0] - rx) - ryaw)) / w
            for c in cands])
        start_opt = start.copy()
        if current_goal is not None and cfg["tour_switch_penalty"] > 0.0:
            gx, gy = current_goal
            r2 = cfg["goal_match_dist"] ** 2
            dists2 = np.array([(c.goal[0] - gx) ** 2 + (c.goal[1] - gy) ** 2
                               for c in cands])
            if np.any(dists2 <= r2):
                start_opt[dists2 > r2] += cfg["tour_switch_penalty"]

        factor = max(1, int(round(cfg["tour_resolution"] / res)))
        home_cell = None
        if home is not None and grid is not None and cfg["tour_return_weight"] > 0.0:
            hgx, hgy = grid.world_to_grid(home[0], home[1])
            home_cell = nearest_true(
                safe, hgx, hgy,
                int(math.ceil(max(cfg["seed_search_radius"],
                                  cfg["max_goal_offset"]) / res)))
        end_cost = None
        if home_cell is not None:
            full = pairwise_distances(
                safe, [c.cell for c in cands] + [home_cell], res, factor) / v
            cost = full[:-1, :-1]
            end_cost = full[:-1, -1] * cfg["tour_return_weight"]
        else:
            cost = pairwise_distances(safe, [c.cell for c in cands], res,
                                      factor) / v

        order = solve_open_tour(start_opt, cost, end_cost=end_cost)
        for rank, i in enumerate(order):
            cands[i].score = -float(rank)
        return cands, tour_cost(start, cost, order)

    def _apply_hysteresis(self, cands, current_goal):
        cfg = self.cfg
        best = cands[0]
        if cfg["hysteresis"] >= 1.0:
            return best
        gx, gy = current_goal
        r2 = cfg["goal_match_dist"] ** 2
        for c in cands:
            if (c.goal[0] - gx) ** 2 + (c.goal[1] - gy) ** 2 <= r2:
                if c.score >= cfg["hysteresis"] * best.score:
                    return c
                break
        return best
