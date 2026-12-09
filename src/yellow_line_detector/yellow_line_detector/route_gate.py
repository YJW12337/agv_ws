"""Route geometry helpers for gating yellow-line avoidance to straight legs.

Pure functions only (no ROS) so the segment detection and projection can be
unit-tested against the real joined.yaml.

A cleaning route is a sequence of long straight legs (the cleaning rows plus
the return leg) separated by short in-place turns / lane-change connectors.
`detect_straight_segments` finds the long legs by splitting the polyline at
turn points and keeping runs longer than `min_length_m`.
"""

import math
import re
from dataclasses import dataclass

_POINT_RE = re.compile(
    r'\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)')


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_route_points(path):
    """Parse a path_recorder/joined YAML into [(x, y, yaw), ...]."""
    pts = []
    in_path = False
    with open(path, 'r', errors='ignore') as f:
        for line in f:
            if 'recorded_path:' in line:
                in_path = True
                continue
            if not in_path:
                continue
            m = _POINT_RE.search(line)
            if m:
                pts.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
            elif line.strip() and not line.lstrip().startswith('#'):
                if not line.lstrip().startswith('-'):
                    break
    return pts


@dataclass(frozen=True)
class Edge:
    end_idx: int          # index into points of the end point
    length: float
    s0: float             # cumulative arc length at the start of the edge
    heading: float        # geometric direction of the edge (rad)
    dyaw: float           # change of recorded yaw along the edge (rad)


@dataclass(frozen=True)
class StraightSegment:
    index: int            # 1-based, in traversal order
    s_start: float
    s_end: float
    length: float
    start_xy: tuple
    end_xy: tuple


def build_edges(points):
    edges = []
    s = 0.0
    for i in range(1, len(points)):
        x0, y0, yaw0 = points[i - 1]
        x1, y1, yaw1 = points[i]
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length < 1e-9:
            continue
        edges.append(Edge(
            end_idx=i,
            length=length,
            s0=s,
            heading=math.atan2(dy, dx),
            dyaw=wrap_pi(yaw1 - yaw0),
        ))
        s += length
    return edges


def total_length(edges):
    return edges[-1].s0 + edges[-1].length if edges else 0.0


def detect_straight_segments(points, min_length_m=50.0):
    """Return the long straight legs, numbered in traversal order."""
    edges = build_edges(points)
    if not edges:
        return [], edges

    # 1) Dense, rotating clusters = in-place turns.
    turn = set()
    i = 0
    while i < len(edges):
        if edges[i].length < 0.15 and abs(edges[i].dyaw) > math.radians(20.0):
            j = i
            while j < len(edges) and edges[j].length < 0.15:
                j += 1
            turn.update(range(i, j))
            i = j
        else:
            i += 1

    # 2) Sharp heading change between two moving edges = corner.
    for k in range(1, len(edges)):
        if edges[k].length >= 0.15 and edges[k - 1].length >= 0.15:
            dh = wrap_pi(edges[k].heading - edges[k - 1].heading)
            if abs(dh) > math.radians(25.0):
                turn.add(k)

    # 3) Runs of non-turn edges, keep the long ones.
    runs, cur = [], []
    for k, e in enumerate(edges):
        if k in turn:
            if cur:
                runs.append(cur)
                cur = []
        else:
            cur.append(e)
    if cur:
        runs.append(cur)

    segments = []
    for run in runs:
        length = sum(e.length for e in run)
        if length < min_length_m:
            continue
        s_start = run[0].s0
        s_end = run[-1].s0 + run[-1].length
        p_start = points[run[0].end_idx - 1]
        p_end = points[run[-1].end_idx]
        segments.append(StraightSegment(
            index=len(segments) + 1,
            s_start=s_start,
            s_end=s_end,
            length=length,
            start_xy=(p_start[0], p_start[1]),
            end_xy=(p_end[0], p_end[1]),
        ))
    return segments, edges


class PathProjector:
    """Project a 2D pose onto the route polyline.

    `s_prev` restricts the search to a forward window, so a route that passes
    close to itself (e.g. the return leg near the start) cannot jump the
    progress backwards.
    """

    def __init__(self, points):
        self.points = points
        self.edges = build_edges(points)
        self.length = total_length(self.edges)

    def point_at(self, s):
        if not self.edges:
            return None
        s = max(0.0, min(self.length, s))
        for e in self.edges:
            if s <= e.s0 + e.length or e is self.edges[-1]:
                t = 0.0 if e.length < 1e-9 else (s - e.s0) / e.length
                t = max(0.0, min(1.0, t))
                p0 = self.points[e.end_idx - 1]
                p1 = self.points[e.end_idx]
                return (p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]))
        return None

    def project(self, x, y, s_prev=None, back_m=2.0, forward_m=20.0):
        """Return (s, lateral_distance). s is None when no candidate edge."""
        if not self.edges:
            return None, float('inf')
        lo = -float('inf') if s_prev is None else s_prev - back_m
        hi = float('inf') if s_prev is None else s_prev + forward_m
        best = None
        best_d2 = float('inf')
        for e in self.edges:
            if e.s0 > hi or e.s0 + e.length < lo:
                continue
            p0 = self.points[e.end_idx - 1]
            p1 = self.points[e.end_idx]
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            l2 = dx * dx + dy * dy
            if l2 < 1e-12:
                continue
            t = ((x - p0[0]) * dx + (y - p0[1]) * dy) / l2
            t = max(0.0, min(1.0, t))
            qx, qy = p0[0] + t * dx, p0[1] + t * dy
            d2 = (x - qx) ** 2 + (y - qy) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best = e.s0 + t * e.length
        if best is None:
            return None, float('inf')
        return best, math.sqrt(best_d2)

    def project_directional(self, x, y, yaw, max_dist=None):
        """无窗口投影，多条边都近时按「车头朝向 vs 边切向」挑。

        为什么需要：环形路线（首尾只差几米）做首次全局投影时，「最近的边」可能
        在路线的另一端——一旦把进度初始化到那里，之后前向窗口就再也回不来了。
        方向可以把两条平行/反向的候选边分开。
        """
        if not self.edges:
            return None, float('inf')
        cands = []
        for e in self.edges:
            p0 = self.points[e.end_idx - 1]
            p1 = self.points[e.end_idx]
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            l2 = dx * dx + dy * dy
            if l2 < 1e-12:
                continue
            t = ((x - p0[0]) * dx + (y - p0[1]) * dy) / l2
            t = max(0.0, min(1.0, t))
            qx, qy = p0[0] + t * dx, p0[1] + t * dy
            cands.append((math.hypot(x - qx, y - qy), e.s0 + t * e.length, e.heading))
        if not cands:
            return None, float('inf')
        near = [c for c in cands if max_dist is None or c[0] <= max_dist]
        if not near:
            d, s, _h = min(cands, key=lambda c: c[0])
            return s, d
        near.sort(key=lambda c: (abs(math.remainder(c[2] - yaw, 2.0 * math.pi)), c[0]))
        d, s, _h = near[0]
        return s, d


def segment_at(segments, s, margin_m=0.0):
    for seg in segments:
        if seg.s_start - margin_m <= s <= seg.s_end + margin_m:
            return seg
    return None


def parse_segment_list(text):
    """'1,2,3' / '1-6' / '' -> set of ints. Empty means 'all'."""
    text = str(text).strip()
    if not text:
        return set()
    out = set()
    for part in text.split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            a, b = part.split('-', 1)
            out.update(range(int(a), int(b) + 1))
        else:
            out.add(int(part))
    return out
