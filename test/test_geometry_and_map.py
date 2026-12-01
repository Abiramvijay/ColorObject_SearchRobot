"""Unit tests for occupancy map clearance and camera ray projection."""

import math

import numpy as np

from color_object_search.map_utils import OccupancyMap


def test_occupancy_map_clearance_and_candidates():
    """Verify start pose is free, pillars are blocked, and candidates are valid."""
    occ = OccupancyMap()
    assert occ.is_free(-2.0, -0.5, min_clearance=0.25)
    # (0.0, 0.0) and (1.1, 0.0) are pillars in turtlebot3_world
    assert not occ.is_free(0.0, 0.0, min_clearance=0.25)
    assert not occ.is_free(1.1, 0.0, min_clearance=0.25)

    pts = occ.candidate_points(
        min_clearance=0.40,
        exclude_point=(-2.0, -0.5),
        min_exclude_dist=0.90,
    )
    assert len(pts) > 500
    for x, y in pts[:50]:
        assert occ.clearance_at(x, y) >= 0.40
        assert math.hypot(x + 2.0, y + 0.5) >= 0.90


def test_wideangle_ray_projection_symmetry():
    """Verify wide-angle lens inverse projection matches expected geometry."""
    hfov = 3.183
    c2 = 4.0
    width = 320
    height = 240
    scale_inv = math.tan((hfov * 0.5) / c2)

    def proj(u, v):
        half_w = width * 0.5
        un = (u - half_w) / half_w
        vn = (v - height * 0.5) / half_w
        r = math.hypot(un, vn)
        if r < 1e-6:
            return np.array([1.0, 0.0, 0.0])
        theta = c2 * math.atan(r * scale_inv)
        return np.array([
            math.cos(theta),
            -math.sin(theta) * (un / r),
            -math.sin(theta) * (vn / r),
        ])

    center = proj(160.0, 120.0)
    assert np.allclose(center, [1.0, 0.0, 0.0], atol=1e-6)

    # Right edge u=320 should have angle hfov/2 toward -Y
    right_edge = proj(320.0, 120.0)
    ang = math.acos(np.clip(np.dot(center, right_edge), -1.0, 1.0))
    assert math.isclose(ang, hfov * 0.5, rel_tol=1e-4)
    assert right_edge[1] < 0.0
