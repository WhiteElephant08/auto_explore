"""Grid path distances (8-connected Dijkstra via scipy.sparse.csgraph)."""
from __future__ import absolute_import, division, print_function

import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

SQRT2 = math.sqrt(2.0)
# (dy, dx, cost); the reverse directions come from the undirected graph.
_OFFSETS = ((0, 1, 1.0), (1, 0, 1.0), (1, 1, SQRT2), (1, -1, SQRT2))


def clearance(occupied, resolution):
    """Distance in metres from every cell to the nearest occupied cell."""
    if not occupied.any():
        return np.full(occupied.shape, np.inf)
    return ndimage.distance_transform_edt(~occupied) * resolution


def _build_graph(passable):
    h, w = passable.shape
    node_of = -np.ones(h * w, dtype=np.int64)
    flat = np.flatnonzero(passable.ravel())
    node_of[flat] = np.arange(flat.size)
    rows, cols, vals = [], [], []
    for dy, dx, cost in _OFFSETS:
        x0, x1 = max(0, -dx), w - max(0, dx)
        src = passable[0:h - dy, x0:x1]
        dst = passable[dy:h, x0 + dx:x1 + dx]
        both = src & dst
        ys, xs = np.nonzero(both)
        if ys.size == 0:
            continue
        a = node_of[ys * w + (xs + x0)]
        b = node_of[(ys + dy) * w + (xs + x0 + dx)]
        rows.append(a)
        cols.append(b)
        vals.append(np.full(a.size, cost))
    n = flat.size
    if rows:
        graph = coo_matrix((np.concatenate(vals),
                            (np.concatenate(rows), np.concatenate(cols))),
                           shape=(n, n)).tocsr()
    else:
        graph = coo_matrix((n, n)).tocsr()
    return graph, node_of, flat


class DistanceField(object):
    """Single-source path distances over the passable cells of a grid.

    dist[gy, gx] is the path length in metres from the source, np.inf when
    unreachable. Paths can be recovered with path_to().
    """

    def __init__(self, passable, source, resolution, with_paths=False):
        gx, gy = source
        h, w = passable.shape
        self.shape = passable.shape
        self.resolution = resolution
        self.dist = np.full(passable.shape, np.inf)
        self._pred = None
        self._flat = None
        self._node_of = None
        if not (0 <= gx < w and 0 <= gy < h) or not passable[gy, gx]:
            return
        graph, node_of, flat = _build_graph(passable)
        src = node_of[gy * w + gx]
        if with_paths:
            d, pred = dijkstra(graph, directed=False, indices=src,
                               return_predecessors=True)
            self._pred = pred
        else:
            d = dijkstra(graph, directed=False, indices=src)
        out = self.dist.ravel()
        out[flat] = d * resolution
        self.dist = out.reshape(passable.shape)
        self._flat = flat
        self._node_of = node_of

    def reachable(self):
        return np.isfinite(self.dist)

    def at(self, gx, gy):
        h, w = self.shape
        if 0 <= gx < w and 0 <= gy < h:
            return float(self.dist[gy, gx])
        return float("inf")

    def path_to(self, gx, gy):
        """List of (gx, gy) cells from the source to the target, or None."""
        if self._pred is None:
            raise RuntimeError("DistanceField built without with_paths=True")
        if not np.isfinite(self.at(gx, gy)):
            return None
        w = self.shape[1]
        node = self._node_of[gy * w + gx]
        cells = []
        while node >= 0:
            f = self._flat[node]
            cells.append((int(f % w), int(f // w)))
            node = self._pred[node]
        cells.reverse()
        return cells


def pairwise_distances(passable, cells, resolution, factor=1):
    """K x K path lengths (m) between passable cells [(gx, gy), ...].

    factor > 1 runs Dijkstra on a grid downsampled by that factor (a coarse
    cell is passable if any of its cells is), which is much faster and
    accurate enough for ordering goals.
    """
    if factor > 1:
        h, w = passable.shape
        ph, pw = -h % factor, -w % factor
        p = np.pad(passable, ((0, ph), (0, pw)), mode="constant")
        p = p.reshape(p.shape[0] // factor, factor,
                      p.shape[1] // factor, factor).any(axis=(1, 3))
        cells = [(gx // factor, gy // factor) for gx, gy in cells]
        passable, resolution = p, resolution * factor
    k = len(cells)
    out = np.full((k, k), np.inf)
    if k == 0:
        return out
    h, w = passable.shape
    graph, node_of, _ = _build_graph(passable)
    nodes = np.array([node_of[gy * w + gx] for gx, gy in cells])
    ok = np.flatnonzero(nodes >= 0)
    if ok.size == 0:
        return out
    d = dijkstra(graph, directed=False, indices=nodes[ok])
    out[np.ix_(ok, ok)] = d[:, nodes[ok]] * resolution
    return out


def nearest_true(mask, gx, gy, max_cells):
    """Closest cell of mask to (gx, gy) within max_cells (Chebyshev window)."""
    h, w = mask.shape
    x0, x1 = max(0, gx - max_cells), min(w, gx + max_cells + 1)
    y0, y1 = max(0, gy - max_cells), min(h, gy + max_cells + 1)
    if x0 >= x1 or y0 >= y1:
        return None
    ys, xs = np.nonzero(mask[y0:y1, x0:x1])
    if ys.size == 0:
        return None
    d2 = (xs + x0 - gx) ** 2 + (ys + y0 - gy) ** 2
    i = int(np.argmin(d2))
    if d2[i] > max_cells * max_cells:
        return None
    return int(xs[i] + x0), int(ys[i] + y0)
