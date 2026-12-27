from __future__ import annotations

"""
path_follower.py

Continuous path following for drone_motion (replaces stop/rotate/moveToPosition per waypoint).

Why: the old motion stopped at every waypoint, rotated in place to face the next one and used a
blocking moveToPosition that overshoots; the "refine" passes then turned the drone around and
flew it back. Here the drone flies the whole polyline in one go:

  - progress along the path is monotonic, so a point that was passed is never chased again
    (no turning back, no backward moves),
  - a carrot point ahead on the path gives smooth cross-track correction,
  - speed is planned from acceleration limits: slows before sharp corners and stops exactly at
    the end (v = sqrt(2 a d)), so there is no overshoot,
  - the commanded velocity never has a component against the path direction,
  - yaw follows the path heading with a rate limit; while the heading error is large the drone
    slows down instead of spinning in place, which keeps a forward-looking camera usable.

Pure logic, no I/O. Units: meters, seconds, degrees, local NED (x north, y east, z down).
"""

import math
from dataclasses import dataclass
from typing import Optional, Sequence


def _norm_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


@dataclass
class FollowerParams:
    v_max: float = 1.5          # m/s cruise speed
    v_min: float = 0.25         # m/s minimum forward speed while following
    a_max: float = 0.8          # m/s^2 accel/decel along the path
    a_lat: float = 0.6          # m/s^2 lateral accel allowed in corners
    lookahead_min: float = 1.2  # m
    lookahead_gain: float = 0.8  # s, lookahead grows with speed
    yaw_rate_max: float = 30.0  # deg/s
    face_travel: bool = True    # yaw along the path (forward camera); False keeps the current yaw
    heading_slowdown_deg: float = 45.0  # above this heading error the speed is scaled down
    goal_tol: float = 0.35      # m, done when this close to the end and slow
    cross_track_gain: float = 0.6  # 1/s, pull towards the path
    response_lag_s: float = 0.5  # s, vehicle velocity-tracking lag: braking starts this much earlier
    settle_gain: float = 0.8    # 1/s, position correction at the goal (overshoot / drift)
    settle_v_max: float = 0.3   # m/s, max correction speed at the goal


@dataclass
class Command:
    vx: float
    vy: float
    z: float
    yaw_deg: float
    done: bool
    progress_m: float
    remaining_m: float


class Path:
    def __init__(self, points: Sequence[Sequence[float]]):
        pts: list[tuple[float, float, float]] = []
        for p in points:
            q = (float(p[0]), float(p[1]), float(p[2]))
            if not pts or math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) > 1e-3:
                pts.append(q)
            else:
                pts[-1] = q  # same xy: keep the latest altitude
        if not pts:
            raise ValueError("empty path")
        self.pts = pts
        self.s: list[float] = [0.0]
        for a, b in zip(pts, pts[1:]):
            self.s.append(self.s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.length = self.s[-1]
        # Speed limit at each vertex from the turn angle there.
        self._corner_angle = [0.0] * len(pts)
        for i in range(1, len(pts) - 1):
            h0 = self.heading_of_segment(i - 1)
            h1 = self.heading_of_segment(i)
            self._corner_angle[i] = abs(_norm_deg(h1 - h0))

    def heading_of_segment(self, i: int) -> float:
        i = max(0, min(i, len(self.pts) - 2))
        if len(self.pts) < 2:
            return 0.0
        a, b = self.pts[i], self.pts[i + 1]
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

    def _segment_at(self, s: float) -> int:
        lo, hi = 0, len(self.s) - 1
        while lo < hi - 1:
            mid = (lo + hi) // 2
            if self.s[mid] <= s:
                lo = mid
            else:
                hi = mid
        return min(lo, max(0, len(self.pts) - 2))

    def point_at(self, s: float) -> tuple[float, float, float]:
        if len(self.pts) == 1:
            return self.pts[0]
        s = max(0.0, min(s, self.length))
        i = self._segment_at(s)
        a, b = self.pts[i], self.pts[i + 1]
        seg = self.s[i + 1] - self.s[i]
        t = 0.0 if seg <= 0 else (s - self.s[i]) / seg
        return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)

    def heading_at(self, s: float) -> float:
        return self.heading_of_segment(self._segment_at(max(0.0, min(s, self.length - 1e-6))))

    def project(self, x: float, y: float, s_min: float, s_max: float) -> float:
        """Closest arc length to (x, y) restricted to [s_min, s_max]."""
        best_s, best_d = s_min, float("inf")
        if len(self.pts) == 1:
            return 0.0
        i0 = self._segment_at(s_min)
        i1 = self._segment_at(s_max)
        for i in range(i0, i1 + 1):
            a, b = self.pts[i], self.pts[i + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 <= 0 else ((x - a[0]) * dx + (y - a[1]) * dy) / seg2
            t = max(0.0, min(1.0, t))
            s = self.s[i] + t * (self.s[i + 1] - self.s[i])
            s = max(s_min, min(s, s_max))
            px, py, _ = self.point_at(s)
            d = math.hypot(x - px, y - py)
            if d < best_d:
                best_d, best_s = d, s
        return best_s

    def corner_speed(self, i: int, lookahead: float, a_lat: float, v_min: float, v_max: float) -> float:
        """Speed allowed through vertex i: the carrot cuts the corner with radius ~ L / (2 tan(angle/2))."""
        ang = self._corner_angle[i]
        if ang < 1.0:
            return v_max
        r = lookahead / (2.0 * math.tan(math.radians(min(ang, 179.0)) / 2.0))
        return max(v_min, min(v_max, math.sqrt(a_lat * max(r, 0.05))))

    def speed_limit_ahead(self, s: float, v_max: float, a_max: float, a_lat: float, v_min: float, lookahead: float, lag_m: float = 0.0) -> float:
        """
        Max speed at arc length s so that every corner ahead and the end can be reached at their limits.
        lag_m: distance covered before the vehicle starts responding, subtracted from every braking distance.
        """
        lim = math.sqrt(max(0.0, 2.0 * a_max * (self.length - s - lag_m)))
        horizon = (v_max * v_max) / (2.0 * a_max) + lookahead
        for i in range(1, len(self.pts) - 1):
            d = self.s[i] - s
            if d < -lookahead * 0.5:
                continue  # corner is behind us
            if d > horizon:
                break  # far corners cannot limit more than v_max
            cv = self.corner_speed(i, lookahead, a_lat, v_min, v_max)
            if cv >= v_max:
                continue
            lim = min(lim, math.sqrt(cv * cv + 2.0 * a_max * max(0.0, d - lag_m)))
        return min(v_max, lim)


class PathFollower:
    def __init__(self, path: Path, params: Optional[FollowerParams] = None, *, start_speed: float = 0.0, start_yaw_deg: Optional[float] = None):
        self.path = path
        self.p = params or FollowerParams()
        self.s = 0.0
        self.speed = max(0.0, start_speed)
        self.yaw_cmd = start_yaw_deg
        self.done = False
        self.carrot: Optional[tuple[float, float, float]] = None  # last steering target (for display)

    def step(self, x: float, y: float, z: float, yaw_deg: float, dt: float) -> Command:
        p, path = self.p, self.path
        dt = max(1e-3, min(dt, 0.5))
        if self.yaw_cmd is None:
            self.yaw_cmd = yaw_deg

        # 1) Monotonic progress: only search a window ahead of the current progress.
        window = max(2.0, self.speed * dt * 4.0 + 1.0)
        self.s = max(self.s, path.project(x, y, self.s, min(path.length, self.s + window)))
        remaining = path.length - self.s
        end = path.pts[-1]
        dist_end = math.hypot(end[0] - x, end[1] - y)
        # Closed loops start at their end point, so "near the end" also needs the progress.
        near_end = remaining < 1.5 and dist_end < 1.5

        # 2) Speed target from the profile, ramped with the accel limit.
        v_target = path.speed_limit_ahead(self.s, p.v_max, p.a_max, p.a_lat, p.v_min, p.lookahead_min, self.speed * p.response_lag_s)
        if remaining > p.goal_tol:
            v_target = max(v_target, min(p.v_min, remaining))
        else:
            # At the goal: P-control onto the end point (catches overshoot and drift; the
            # flight controller does not hold position on its own in velocity mode).
            v_target = min(p.settle_v_max, p.settle_gain * dist_end)

        # 3) Heading.
        lookahead = p.lookahead_min + p.lookahead_gain * self.speed
        carrot = path.point_at(self.s + lookahead)
        self.carrot = (carrot[0], carrot[1], carrot[2])
        if p.face_travel and not near_end:
            yaw_des = path.heading_at(self.s + min(lookahead, remaining) * 0.5)
        else:
            yaw_des = self.yaw_cmd
        yaw_err = _norm_deg(yaw_des - self.yaw_cmd)
        max_step = p.yaw_rate_max * dt
        self.yaw_cmd = _norm_deg(self.yaw_cmd + max(-max_step, min(max_step, yaw_err)))

        heading_err = abs(_norm_deg(yaw_des - yaw_deg)) if p.face_travel and not near_end else 0.0
        if heading_err >= 90.0:
            # Path is behind the nose: brake and turn first, so the drone never flies tail-first.
            v_target = 0.0
        elif heading_err > p.heading_slowdown_deg:
            scale = max(0.15, math.cos(math.radians(heading_err)) / math.cos(math.radians(p.heading_slowdown_deg)))
            v_target = min(v_target, max(p.v_min * 0.5, v_target * scale))

        if v_target > self.speed:
            self.speed = min(v_target, self.speed + p.a_max * dt)
        else:
            self.speed = max(v_target, self.speed - p.a_max * 1.5 * dt)

        # 4) Velocity direction: towards the carrot, never against the path tangent.
        if remaining <= lookahead or near_end:
            tx, ty = end[0] - x, end[1] - y
        else:
            tx, ty = carrot[0] - x, carrot[1] - y
        n = math.hypot(tx, ty)
        if n > 1e-6:
            ux, uy = tx / n, ty / n
        else:
            ux = uy = 0.0
        th = math.radians(path.heading_at(self.s))
        hx, hy = math.cos(th), math.sin(th)
        along = ux * hx + uy * hy
        if along < 0.0 and remaining > p.goal_tol:
            # Never fly against the path direction: drop the backward component.
            ux, uy = ux - along * hx, uy - along * hy
            n2 = math.hypot(ux, uy)
            ux, uy = (ux / n2, uy / n2) if n2 > 1e-6 else (hx, hy)
        elif along < 0.0:
            # Past the goal: come back slowly (yaw is held, so never a fast tail-first move).
            self.speed = min(self.speed, p.settle_v_max)

        vx, vy = ux * self.speed, uy * self.speed
        z_cmd = path.point_at(self.s + min(lookahead, remaining))[2]

        if near_end and dist_end <= p.goal_tol and self.speed <= max(0.3, p.v_min):
            self.done = True
            vx = vy = 0.0
            self.speed = 0.0
            z_cmd = end[2]

        return Command(vx, vy, z_cmd, self.yaw_cmd, self.done, self.s, max(0.0, remaining))


def rounded_square(x0: float, y0: float, z: float, heading_deg: float, side: float, radius: float, *, right_turns: bool = True, arc_step_deg: float = 15.0) -> list[tuple[float, float, float]]:
    """
    Closed square loop (side length `side`) starting at (x0, y0) along heading_deg, turning right
    (NED: positive yaw) by default, with corners rounded by `radius`. Ends back at the start.
    """
    radius = max(0.0, min(radius, side / 2.0 - 0.01))
    sign = 1.0 if right_turns else -1.0
    pts: list[tuple[float, float, float]] = [(x0, y0, z)]
    cx, cy, h = x0, y0, heading_deg
    n = max(2, int(round(90.0 / arc_step_deg)))
    for _ in range(4):
        hr = math.radians(h)
        straight = side - 2.0 * radius
        cx += math.cos(hr) * straight
        cy += math.sin(hr) * straight
        pts.append((cx, cy, z))
        if radius > 0:
            # Arc centre is to the turn side of the current heading.
            ox = cx + math.cos(hr + sign * math.pi / 2) * radius
            oy = cy + math.sin(hr + sign * math.pi / 2) * radius
            a0 = math.atan2(cy - oy, cx - ox)
            for k in range(1, n + 1):
                a = a0 + sign * (math.pi / 2) * k / n
                pts.append((ox + math.cos(a) * radius, oy + math.sin(a) * radius, z))
            cx, cy = pts[-1][0], pts[-1][1]
        h = _norm_deg(h + sign * 90.0)
    return pts
