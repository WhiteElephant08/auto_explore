"""Occupancy grid container using ROS nav_msgs/OccupancyGrid conventions.

data[gy, gx]: row gy is the y index, column gx the x index, cell (0, 0) is the
bottom-left cell whose corner sits at (origin_x, origin_y). Values follow ROS:
-1 unknown, 0..100 occupancy probability in percent.
"""
from __future__ import absolute_import, division, print_function

import math

import numpy as np

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


class GridMap(object):

    def __init__(self, data, resolution, origin_x=0.0, origin_y=0.0,
                 occupied_thresh=65):
        self.data = np.asarray(data, dtype=np.int8)
        if self.data.ndim != 2:
            raise ValueError("grid data must be 2-D (height, width)")
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.occupied_thresh = int(occupied_thresh)
        self._free = None
        self._unknown = None
        self._occupied = None

    @classmethod
    def from_flat(cls, flat, width, height, resolution, origin_x, origin_y,
                  occupied_thresh=65):
        """Build from the flat row-major list stored in OccupancyGrid.data."""
        arr = np.asarray(flat, dtype=np.int8).reshape(int(height), int(width))
        return cls(arr, resolution, origin_x, origin_y, occupied_thresh)

    @property
    def height(self):
        return self.data.shape[0]

    @property
    def width(self):
        return self.data.shape[1]

    @property
    def unknown(self):
        if self._unknown is None:
            self._unknown = self.data < 0
        return self._unknown

    @property
    def occupied(self):
        if self._occupied is None:
            self._occupied = self.data >= self.occupied_thresh
        return self._occupied

    @property
    def free(self):
        if self._free is None:
            self._free = (self.data >= 0) & (self.data < self.occupied_thresh)
        return self._free

    def world_to_grid(self, x, y):
        gx = int(math.floor((x - self.origin_x) / self.resolution))
        gy = int(math.floor((y - self.origin_y) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx, gy):
        """Centre of cell (gx, gy). Works element-wise on numpy arrays."""
        x = self.origin_x + (np.asarray(gx) + 0.5) * self.resolution
        y = self.origin_y + (np.asarray(gy) + 0.5) * self.resolution
        return x, y

    def in_bounds(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.height

    def cell_area(self):
        return self.resolution * self.resolution

    def known_area(self):
        """Observed area (free + occupied) in m^2."""
        return float(np.count_nonzero(~self.unknown)) * self.cell_area()

    def free_area(self):
        return float(np.count_nonzero(self.free)) * self.cell_area()
