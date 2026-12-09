"""Offline tests for route segment detection / projection."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yellow_line_detector.route_gate import (  # noqa: E402
    PathProjector,
    detect_straight_segments,
    load_route_points,
    parse_segment_list,
    segment_at,
)

REAL_ROUTE = '/home/yu/cleaner/mapping_sessions/2026-11-04_09-56-46_leveled/joined.yaml'


def make_synthetic_route(n_legs=7, leg=60.0, gap=8.0, spacing=5.0):
    """Boustrophedon: long legs joined by in-place turns + connectors."""
    pts = [(0.0, 0.0, 0.0)]
    x = 0.0
    for leg_i in range(n_legs):
        # long straight leg (alternate direction)
        y = leg_i * (gap + 2.0)
        target_x = leg if leg_i % 2 == 0 else 0.0
        n = max(2, int(abs(target_x - x) / spacing))
        for i in range(1, n + 1):
            xi = x + (target_x - x) * i / n
            yaw = 0.0 if target_x > x else math.pi
            pts.append((xi, y, yaw))
        x = target_x
        if leg_i == n_legs - 1:
            break
        # in-place turn cluster: tiny steps with big yaw change
        for i in range(12):
            pts.append((x, y + 0.05 * i, yaw + math.radians(30.0) * i))
        # short connector to the next leg
        y_next = (leg_i + 1) * (gap + 2.0)
        n = max(2, int(abs(y_next - (y + 0.55)) / 1.0))
        for i in range(1, n + 1):
            yi = y + 0.55 + (y_next - (y + 0.55)) * i / n
            pts.append((x, yi, 0.0))
    return pts


def test_parse_segment_list():
    assert parse_segment_list('1,2,3') == {1, 2, 3}
    assert parse_segment_list('1-6') == {1, 2, 3, 4, 5, 6}
    assert parse_segment_list('') == set()


def test_synthetic_seven_legs():
    pts = make_synthetic_route()
    segs, _edges = detect_straight_segments(pts, min_length_m=50.0)
    assert len(segs) == 7
    assert [s.index for s in segs] == list(range(1, 8))
    for s in segs:
        assert s.length >= 50.0


def test_projection_tracks_forward_only():
    pts = make_synthetic_route()
    proj = PathProjector(pts)
    s_prev = None
    recovered = []
    s = 1.0
    while s < proj.length - 1.0:
        x, y = proj.point_at(s)
        got, dist = proj.project(x, y, s_prev)
        assert got is not None
        assert dist < 0.05
        # forward-only window must not jump backwards on this route
        assert s_prev is None or got >= s_prev - 2.0
        recovered.append(got)
        s_prev = got
        s += 0.5
    assert len(recovered) > 100


def test_segment_at_connectors_are_gaps():
    pts = make_synthetic_route()
    segs, _ = detect_straight_segments(pts, min_length_m=50.0)
    # Mid-leg points must map to a segment; a point between legs to none.
    proj = PathProjector(pts)
    for seg in segs:
        x, y = proj.point_at((seg.s_start + seg.s_end) / 2)
        got, _ = proj.project(x, y)
        assert segment_at(segs, got).index == seg.index
    between = (segs[0].s_end + segs[1].s_start) / 2
    assert segment_at(segs, between) is None


def test_real_joined_route_if_present():
    if not os.path.exists(REAL_ROUTE):
        return
    pts = load_route_points(REAL_ROUTE)
    assert len(pts) > 100
    segs, _edges = detect_straight_segments(pts, min_length_m=50.0)
    assert len(segs) == 7, [round(s.length, 1) for s in segs]
    # The last leg is the long return leg along x~5, y -87 -> -19.
    assert segs[-1].length > 60.0
    assert abs(segs[-1].end_xy[1] - (-19.4)) < 2.0
    # Walking forward from the start must visit legs 1..7 in order and never
    # jump back to leg 1 when approaching the end near the route start.
    proj = PathProjector(pts)
    s_prev = None
    seen = []
    s = 1.0
    while s < proj.length - 1.0:
        x, y = proj.point_at(s)
        got, dist = proj.project(x, y, s_prev)
        assert dist < 0.3
        seg = segment_at(segs, got)
        idx = seg.index if seg else 0
        if not seen or seen[-1] != idx:
            seen.append(idx)
        s_prev = got
        s += 0.5
    assert [i for i in seen if i > 0] == [1, 2, 3, 4, 5, 6, 7]
