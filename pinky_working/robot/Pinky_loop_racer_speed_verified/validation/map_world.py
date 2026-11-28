"""Simulator world from a ROS map_server map (pgm + yaml), e.g. the real track's SLAM map.

Drivable area = free cells connected to the start point, with walls grown by
`seal` cells so small gaps in thin walls do not leak into unknown space.
Everything else (walls, unknown, unreachable free space) blocks rays and the body.
"""
import math, re
from pathlib import Path
import numpy as np
from simulate import World


def load_map(yaml_path):
    import cv2
    y = Path(yaml_path).read_text()
    get = lambda k: re.search(rf'^{k}:\s*(.+)$', y, re.M).group(1).strip()
    img = cv2.imread(str(Path(yaml_path).with_name(get('image'))), cv2.IMREAD_UNCHANGED)
    origin = [float(v) for v in get('origin').strip('[]').split(',')]
    return img, float(get('resolution')), np.array(origin[:2]), int(get('negate'))


class MapWorld(World):
    def __init__(self, yaml_path, start_xy, seal=1):
        import cv2
        img, res, origin, negate = load_map(yaml_path)
        occ = img < 50 if not negate else img > 205
        free = img > 250 if not negate else img < 5
        if seal: occ = cv2.dilate(occ.astype(np.uint8), np.ones((2 * seal + 1,) * 2, np.uint8)) > 0
        free &= ~occ
        flipped = free[::-1]                                   # row 0 = lowest y (world-up)
        n, labels = cv2.connectedComponents(flipped.astype(np.uint8), connectivity=4)
        sx, sy = ((np.asarray(start_xy) - origin) / res).astype(int)
        lab = labels[sy, sx]
        if lab == 0: raise ValueError('start point is not in free space')
        self.grid = labels == lab; self.step = res; self.origin = origin; self.blockers = []
        self.resolution = res

    def free(self, p):
        idx = np.floor((p - self.origin) / self.step).astype(int)
        x, y = idx[..., 0], idx[..., 1]; ok = (x >= 0) & (x < self.grid.shape[1]) & (y >= 0) & (y < self.grid.shape[0])
        return ok & self.grid[np.clip(y, 0, self.grid.shape[0] - 1), np.clip(x, 0, self.grid.shape[1] - 1)]

    def clearance(self):
        """Distance [m] from every drivable cell to the nearest blocked cell."""
        import cv2
        return cv2.distanceTransform(self.grid.astype(np.uint8), cv2.DIST_L2, 5) * self.step
