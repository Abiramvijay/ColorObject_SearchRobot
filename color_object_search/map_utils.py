"""Map loading, coordinate conversion, and obstacle-clearance utilities."""

import math
import os
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import yaml


class OccupancyMap:
    """Loads a ROS 2 PGM/YAML occupancy grid and provides clearance queries."""

    def __init__(self, yaml_path: Optional[str] = None):
        """Load occupancy map metadata, image, and Euclidean clearance field."""
        if not yaml_path:
            pkg_dir = get_package_share_directory('color_object_search')
            yaml_path = os.path.join(pkg_dir, 'maps', 'current_simulation_map.yaml')

        with open(yaml_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)

        image_rel = meta['image']
        image_path = (
            image_rel
            if os.path.isabs(image_rel)
            else os.path.join(os.path.dirname(yaml_path), image_rel)
        )
        grid = cv2.imread(image_path, cv2.IMREAD_UNCHANGED)
        if grid is None:
            raise FileNotFoundError(f'Could not load map image: {image_path}')

        self.yaml_path = yaml_path
        self.resolution = float(meta['resolution'])
        origin = meta['origin']
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.height, self.width = grid.shape[:2]

        # Trinary map: 254 = free, 0 = occupied, 205 = unknown
        self.grid = grid
        self.free_mask = (grid >= 250).astype(np.uint8)
        self.occupied_mask = (grid <= 50).astype(np.uint8)

        # Distance in meters to nearest non-free cell (walls, pillars, unknown)
        self.free_clearance_m = cv2.distanceTransform(
            self.free_mask, cv2.DIST_L2, 5
        ) * self.resolution

        # Distance in meters to nearest static occupied cell (for LiDAR filtering)
        not_occupied = (1 - self.occupied_mask).astype(np.uint8)
        self.obstacle_dist_m = cv2.distanceTransform(
            not_occupied, cv2.DIST_L2, 5
        ) * self.resolution

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        """Convert world (x, y) in map frame to image (row, col)."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = self.height - 1 - int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def pixel_to_world(self, row: int, col: int) -> Tuple[float, float]:
        """Convert image (row, col) to world (x, y) cell center in map frame."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (self.height - 1 - row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        """Check whether (row, col) lies within map bounds."""
        return 0 <= row < self.height and 0 <= col < self.width

    def clearance_at(self, x: float, y: float) -> float:
        """Return distance in meters from (x, y) to nearest non-free cell."""
        row, col = self.world_to_pixel(x, y)
        if not self.in_bounds(row, col):
            return 0.0
        return float(self.free_clearance_m[row, col])

    def distance_to_static_obstacle(self, x: float, y: float) -> float:
        """Return distance in meters from (x, y) to nearest static occupied cell."""
        row, col = self.world_to_pixel(x, y)
        if not self.in_bounds(row, col):
            return 0.0
        return float(self.obstacle_dist_m[row, col])

    def is_free(self, x: float, y: float, min_clearance: float = 0.25) -> bool:
        """Return True if (x, y) is free space with at least min_clearance meters."""
        return self.clearance_at(x, y) >= min_clearance

    def candidate_points(
        self,
        min_clearance: float = 0.40,
        exclude_point: Optional[Tuple[float, float]] = None,
        min_exclude_dist: float = 0.90,
    ) -> List[Tuple[float, float]]:
        """Return all world (x, y) points meeting clearance and distance constraints."""
        rows, cols = np.where(self.free_clearance_m >= min_clearance)
        points: List[Tuple[float, float]] = []
        for row, col in zip(rows, cols):
            wx, wy = self.pixel_to_world(int(row), int(col))
            if exclude_point is not None:
                dx = wx - exclude_point[0]
                dy = wy - exclude_point[1]
                if math.hypot(dx, dy) < min_exclude_dist:
                    continue
            points.append((wx, wy))
        return points
