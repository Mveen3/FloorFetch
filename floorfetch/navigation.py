"""Occupancy planning with swept-disc clearance and line-of-sight pruning."""

import math
from heapq import heappop, heappush

from .scenarios import ROOM


class RoomMap:
    def __init__(self, room=ROOM, tracking_margin=0.04):
        self.bounds = room["bounds_m"]
        self.radius = room["footprint_radius_m"] + tracking_margin
        self.step = room["resolution_m"]
        x, y, w, h = room["obstacle_xywh_m"]
        self.box = x - w / 2, y - h / 2, x + w / 2, y + h / 2

    def free(self, p):
        x, y = p
        a, b, c, d = self.bounds
        l, bottom, r, top = self.box
        # Rectangle inflated with a square margin, conservative at corners.
        return (
            a + self.radius <= x <= c - self.radius
            and b + self.radius <= y <= d - self.radius
            and not (
                l - self.radius <= x <= r + self.radius
                and bottom - self.radius <= y <= top + self.radius
            )
        )

    def clear(self, start, end):
        if not self.free(start) or not self.free(end):
            return False
        # Slab intersection of the segment with the inflated obstacle.
        lo, hi = 0.0, 1.0
        for a, b, lower, upper in zip(start, end, self.box[:2], self.box[2:]):
            lower, upper = lower - self.radius, upper + self.radius
            if abs(b - a) < 1e-12:
                if a < lower or a > upper:
                    return True
                continue
            t, u = sorted(((lower - a) / (b - a), (upper - a) / (b - a)))
            lo, hi = max(lo, t), min(hi, u)
            if lo > hi:
                return True
        return False

    def plan(self, start, goal):
        start, goal = tuple(start), tuple(goal)
        if not self.free(start) or not self.free(goal):
            raise ValueError("Blocked start or goal")
        if self.clear(start, goal):
            return [goal]

        def node(p):
            return tuple(round((v - o) / self.step) for v, o in zip(p, self.bounds[:2]))

        def xy(n):
            return tuple(o + v * self.step for v, o in zip(n, self.bounds[:2]))

        def anchor(p):
            ix, iy = node(p)
            nearby = [(ix + dx, iy + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)]
            return min(
                (n for n in nearby if self.clear(p, xy(n))),
                key=lambda n: math.dist(p, xy(n)),
            )

        source, dest = anchor(start), anchor(goal)
        queue, costs, parent = [(0, 0, source)], {source: 0}, {}
        while queue:
            _, cost, cur = heappop(queue)
            if cur == dest:
                break
            if cost > costs[cur]:
                continue
            for dx, dy in (
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (1, -1),
                (-1, 1),
                (-1, -1),
            ):
                nxt = cur[0] + dx, cur[1] + dy
                alt = cost + math.hypot(dx, dy)
                if alt < costs.get(nxt, math.inf) and self.clear(xy(cur), xy(nxt)):
                    parent[nxt], costs[nxt] = cur, alt
                    heappush(queue, (alt + math.dist(nxt, dest), alt, nxt))
        else:
            raise ValueError("No route")
        reverse = [dest]
        while reverse[-1] != source:
            reverse.append(parent[reverse[-1]])
        raw = [start] + [xy(n) for n in reversed(reverse)] + [goal]
        path, i = [], 0
        while i < len(raw) - 1:
            j = len(raw) - 1
            while j > i + 1 and not self.clear(raw[i], raw[j]):
                j -= 1
            path.append(raw[j])
            i = j
        return path
