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


def cluster_frontiers(mask, min_size=1):
    """8-connected clusters of frontier cells with at least min_size cells."""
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
    for s, e in zip(starts, ends):
        if e - s >= min_size:
            out.append(Frontier(xs[s:e], ys[s:e], int(lab[s])))
    return out, labels
