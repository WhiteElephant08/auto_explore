"""Procedural ground-truth worlds for the 2-D exploration simulator.

Each builder returns (occupied bool array [gy, gx], resolution, start pose).
Origin is (0, 0); index conventions match auto_explore.grid.GridMap.
"""
import numpy as np

RES = 0.05


class World:
    def __init__(self, name, w_m, h_m, res=RES):
        self.name = name
        self.res = res
        self.occ = np.zeros((int(round(h_m / res)), int(round(w_m / res))), bool)
        self.start = (1.0, 1.0, 0.0)

    def rect(self, x0, y0, x1, y1):
        r = self.res
        a, b = sorted((x0, x1))
        c, d = sorted((y0, y1))
        self.occ[int(round(c / r)):max(int(round(d / r)), int(round(c / r)) + 1),
                 int(round(a / r)):max(int(round(b / r)), int(round(a / r)) + 1)] = True

    def clear(self, x0, y0, x1, y1):
        r = self.res
        self.occ[int(round(y0 / r)):int(round(y1 / r)),
                 int(round(x0 / r)):int(round(x1 / r))] = False

    def border(self, t=0.1):
        h, w = self.occ.shape
        W, H = w * self.res, h * self.res
        self.rect(0, 0, W, t)
        self.rect(0, H - t, W, H)
        self.rect(0, 0, t, H)
        self.rect(W - t, 0, W, H)


def arena(seed=0):
    """8 x 6 m competition-style arena with boxes."""
    rng = np.random.RandomState(seed)
    w = World("arena", 8.0, 6.0)
    w.border()
    w.rect(2.5, 0.0, 2.65, 3.6)          # partition wall
    w.rect(5.2, 2.4, 5.35, 6.0)          # partition wall
    for _ in range(5):
        x, y = rng.uniform(0.8, 7.2), rng.uniform(0.8, 5.2)
        if abs(x - 0.8) < 1.0 and abs(y - 0.8) < 1.0:
            continue
        s = rng.uniform(0.3, 0.6)
        w.rect(x, y, x + s, y + s)
    w.start = (0.8, 0.8, 0.0)
    return w


def office(seed=0):
    """24 x 14 m: central corridor with rooms on both sides."""
    rng = np.random.RandomState(seed)
    w = World("office", 24.0, 14.0)
    w.border()
    t = 0.12
    w.rect(0, 6.0, 24, 6.0 + t)           # corridor walls
    w.rect(0, 8.0, 24, 8.0 + t)
    for x in np.arange(4.0, 24.0, 4.0):   # room separators
        w.rect(x, 0, x + t, 6.0)
        w.rect(x, 8.0, x + t, 14.0)
    for x0 in np.arange(0.0, 24.0, 4.0):  # one door per room
        for wall_y in (6.0, 8.0):
            dx = rng.uniform(0.6, 2.6)
            w.clear(x0 + dx, wall_y - 0.05, x0 + dx + 0.9, wall_y + t + 0.05)
        for yr in ((0.6, 5.4), (8.6, 13.4)):   # furniture
            for _ in range(2):
                bx = x0 + rng.uniform(0.6, 3.0)
                by = rng.uniform(*yr)
                w.rect(bx, by, bx + rng.uniform(0.4, 1.0),
                       by + rng.uniform(0.3, 0.6))
    w.start = (1.0, 7.0, 0.0)
    return w


def maze(seed=0, n=7, cell=2.0):
    """n x n perfect maze (randomised DFS), corridor width ~cell."""
    rng = np.random.RandomState(seed)
    size = n * cell
    w = World("maze", size + 0.2, size + 0.2)
    t = 0.12
    walls_v = np.ones((n, n + 1), bool)   # wall left of cell (i, j)
    walls_h = np.ones((n + 1, n), bool)   # wall below cell (i, j)
    seen = np.zeros((n, n), bool)
    stack = [(0, 0)]
    seen[0, 0] = True
    while stack:
        i, j = stack[-1]
        nb = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
              if 0 <= i + di < n and 0 <= j + dj < n and not seen[i + di, j + dj]]
        if not nb:
            stack.pop()
            continue
        a, b = nb[rng.randint(len(nb))]
        if a != i:
            walls_h[max(a, i), j] = False
        else:
            walls_v[i, max(b, j)] = False
        seen[a, b] = True
        stack.append((a, b))
    o = 0.1
    for i in range(n):
        for j in range(n + 1):
            if walls_v[i, j]:
                w.rect(o + j * cell, o + i * cell, o + j * cell + t, o + (i + 1) * cell + t)
    for i in range(n + 1):
        for j in range(n):
            if walls_h[i, j]:
                w.rect(o + j * cell, o + i * cell, o + (j + 1) * cell + t, o + i * cell + t)
    w.start = (o + cell / 2, o + cell / 2, 0.0)
    return w


def hall(seed=0):
    """16 x 12 m open hall with random pillars and boxes."""
    rng = np.random.RandomState(seed)
    w = World("hall", 16.0, 12.0)
    w.border()
    for _ in range(25):
        x, y = rng.uniform(0.5, 15.0), rng.uniform(0.5, 11.0)
        if x < 2.5 and y < 2.5:
            continue
        if rng.rand() < 0.5:
            w.rect(x, y, x + 0.3, y + 0.3)
        else:
            w.rect(x, y, x + rng.uniform(0.5, 2.5), y + rng.uniform(0.2, 0.5))
    w.start = (1.0, 1.0, 0.0)
    return w


BUILDERS = {"arena": arena, "office": office, "maze": maze, "hall": hall}
