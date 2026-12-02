"""Coverage statistics, map images and map_server-compatible map files."""
from __future__ import absolute_import, division, print_function

import os
import struct
import zlib

import numpy as np

UNKNOWN_RGB = (205, 205, 205)
FREE_RGB = (255, 255, 255)
OCC_RGB = (0, 0, 0)


def coverage_stats(grid, reference_area=0.0):
    """Known/free area in m^2 and, if a reference area is given, the ratio."""
    known = grid.known_area()
    stats = {"known_area": known, "free_area": grid.free_area()}
    if reference_area > 0.0:
        stats["coverage"] = min(1.0, known / reference_area)
    return stats


def render(grid, path=None, marks=None, scale=1):
    """RGB image (top row = max y, like RViz/map_server) of the grid.

    path: iterable of (x, y) world points drawn in blue.
    marks: iterable of ((x, y), (r, g, b), radius_px) drawn as squares.
    """
    img = np.empty(grid.data.shape + (3,), dtype=np.uint8)
    img[...] = UNKNOWN_RGB
    img[grid.free] = FREE_RGB
    img[grid.occupied] = OCC_RGB

    def put(x, y, rgb, r):
        gx, gy = grid.world_to_grid(x, y)
        y0, y1 = max(0, gy - r), min(grid.height, gy + r + 1)
        x0, x1 = max(0, gx - r), min(grid.width, gx + r + 1)
        if y0 < y1 and x0 < x1:
            img[y0:y1, x0:x1] = rgb

    if path is not None:
        for x, y in path:
            put(x, y, (30, 90, 230), 0)
    if marks is not None:
        for (x, y), rgb, r in marks:
            put(x, y, rgb, r)
    img = img[::-1]
    if scale > 1:
        img = img.repeat(scale, 0).repeat(scale, 1)
    return img


def write_png(path, rgb):
    """Minimal PNG writer (no PIL/OpenCV dependency on the robot)."""
    rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
    h, w = rgb.shape[:2]
    raw = b"".join(b"\x00" + rgb[i].tobytes() for i in range(h))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff)

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6))
           + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(png)


def save_map(grid, prefix):
    """Write prefix.pgm + prefix.yaml in the format map_server loads."""
    d = os.path.dirname(prefix)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    img = np.full(grid.data.shape, 205, dtype=np.uint8)
    img[grid.free] = 254
    img[grid.occupied] = 0
    img = img[::-1]
    with open(prefix + ".pgm", "wb") as f:
        f.write(("P5\n# auto_explore\n%d %d\n255\n"
                 % (grid.width, grid.height)).encode("ascii"))
        f.write(img.tobytes())
    with open(prefix + ".yaml", "w") as f:
        f.write("image: %s.pgm\n" % os.path.basename(prefix))
        f.write("resolution: %f\n" % grid.resolution)
        f.write("origin: [%f, %f, 0.000000]\n" % (grid.origin_x, grid.origin_y))
        f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
