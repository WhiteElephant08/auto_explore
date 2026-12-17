"""Frontier detection: free cells next to unknown space, grouped into clusters."""
from __future__ import absolute_import, division, print_function

import numpy as np
from scipy import ndimage

_EIGHT = np.ones((3, 3), dtype=bool)


def frontier_mask(grid):
    """Free cells with at least one unknown 8-neighbour.

    Cells outside the map count as unknown, so free cells on the map border
    are frontiers too (slam_toolbox grows the map only where it has seen).
    """
    near_unknown = ndimage.binary_dilation(grid.unknown, structure=_EIGHT,
                                           border_value=1)
    return grid.free & near_unknown


class Frontier(object):
    __slots__ = ("cells_x", "cells_y", "size", "centroid", "label")

    def __init__(self, cells_x, cells_y, label):
        self.cells_x = cells_x
        self.cells_y = cells_y
        self.size = int(cells_x.size)
        self.centroid = (float(cells_x.mean()), float(cells_y.mean()))
        self.label = label


def split_frontier(fr, max_span_cells, min_size=1):
    """Recursively split an elongated frontier along its principal axis."""
    if max_span_cells <= 0 or fr.size < 2 * min_size:
        return [fr]
    pts = np.column_stack((fr.cells_x.astype(float), fr.cells_y.astype(float)))
    pts = pts - pts.mean(axis=0)
    cov = np.cov(pts, rowvar=False)
    vals, vecs = np.linalg.eigh(cov)
    v = vecs[:, int(np.argmax(vals))]
    proj = pts.dot(v)
    if float(proj.max() - proj.min()) <= max_span_cells:
        return [fr]
    med = float(np.median(proj))
    left = proj <= med
    if left.all() or (~left).all():
        left = proj < med
        if left.all() or (~left).all():
            return [fr]
    out = []
    for mask in (left, ~left):
        if int(mask.sum()) >= min_size:
            sub = Frontier(fr.cells_x[mask], fr.cells_y[mask], fr.label)
            out.extend(split_frontier(sub, max_span_cells, min_size))
    return out


def cluster_frontiers(mask, min_size=1, max_size=0):
    """8-connected clusters of frontier cells with at least min_size cells.

    If max_size > 0, clusters whose principal-axis span exceeds max_size cells
    are recursively split via PCA.
    """
    labels, n = ndimage.label(mask, structure=_EIGHT)
    if n == 0:
        return [], labels
    ys, xs = np.nonzero(labels)
    lab = labels[ys, xs]
    order = np.argsort(lab, kind="mergesort")
    ys, xs, lab = ys[order], xs[order], lab[order]
    bounds = np.flatnonzero(np.diff(lab)) + 1
    starts = np.concatenate(([0], bounds))
    ends = np.concatenate((bounds, [lab.size]))
    out = []
    next_label = 1
    for s, e in zip(starts, ends):
        if e - s >= min_size:
            fr = Frontier(xs[s:e], ys[s:e], int(lab[s]))
            parts = split_frontier(fr, max_size, min_size) if max_size > 0 else [fr]
            for p in parts:
                if max_size > 0:
                    p.label = next_label
                    next_label += 1
                out.append(p)
    return out, labels
