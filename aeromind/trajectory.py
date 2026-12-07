"""Trajectory prediction and conflict detection.

Given an aircraft and the landing time a planner assigned to it, ``build_profile``
works out how the aircraft must fly to make that time (speed change and/or
holding). ``position`` then gives its 2D position at any time, and
``predict_conflicts`` steps through time to find pairs of aircraft that would
come closer than ``min_horizontal_sep_nm``.

Scope of the conflict check: only the terminal phase (from leaving the hold fix
to touchdown) is checked. Aircraft holding at a fix are assumed to be stacked
vertically, and en-route spacing before the hold fix is assumed to be handled
upstream. Both are stated simulation assumptions.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

from .config import SimConfig
from .models import Aircraft, Point, interpolate_path


@dataclass(frozen=True)
class Profile:
    """How one aircraft flies to land at ``landing_s``."""

    callsign: str
    landing_s: float
    hold_arrival_s: float
    hold_s: float          # time spent holding at the hold fix
    terminal_s: float      # time from leaving the hold fix to touchdown
    speed_factor: float    # terminal speed / nominal approach speed

    @property
    def hold_exit_s(self) -> float:
        return self.landing_s - self.terminal_s

    @property
    def speed_change_s(self) -> float:
        """Seconds gained (negative) or lost (positive) through speed control."""
        return self.terminal_s - (self.terminal_s * self.speed_factor)


def build_profile(ac: Aircraft, landing_s: float, cfg: SimConfig) -> Profile:
    hold_arrival = ac.hold_arrival_s(cfg)
    nominal = ac.nominal_terminal_s(cfg)
    available = landing_s - hold_arrival
    # Absorb as much as possible by speed control, the rest by holding.
    terminal = min(max(available, ac.min_terminal_s(cfg)), ac.max_terminal_s(cfg))
    hold = max(0.0, available - terminal)
    if available < terminal:  # landing earlier than physically possible
        terminal = max(available, 1e-6)
    return Profile(
        callsign=ac.callsign,
        landing_s=landing_s,
        hold_arrival_s=hold_arrival,
        hold_s=hold,
        terminal_s=terminal,
        speed_factor=nominal / terminal,
    )


def position(ac: Aircraft, prof: Profile, t: float, cfg: SimConfig) -> tuple[Point, str] | None:
    """Return ``((x, y), phase)`` at time ``t``, or ``None`` if not airborne here.

    Phases: ``inbound`` (entry to hold fix), ``holding``, ``terminal``.
    """
    if t < ac.entry_time_s or t > prof.landing_s:
        return None
    if t < prof.hold_arrival_s:
        f = (t - ac.entry_time_s) / max(prof.hold_arrival_s - ac.entry_time_s, 1e-6)
        return interpolate_path([ac.entry_point(cfg), ac.hold_fix(cfg)], f), "inbound"
    if t < prof.hold_exit_s:
        return ac.hold_fix(cfg), "holding"
    f = (t - prof.hold_exit_s) / max(prof.terminal_s, 1e-6)
    return interpolate_path(ac.terminal_path(cfg), f), "terminal"


@dataclass(frozen=True)
class Conflict:
    """A predicted loss of separation between two aircraft."""

    first: str
    second: str
    time_s: float          # time of closest approach
    min_distance_nm: float
    location: Point

    def involves(self, callsign: str) -> bool:
        return callsign in (self.first, self.second)


def predict_conflicts(
    aircraft: Iterable[Aircraft],
    landing_times: dict[str, float],
    cfg: SimConfig,
) -> list[Conflict]:
    """Predict every pair that loses separation during the terminal phase."""
    profiles = []
    for ac in aircraft:
        if ac.callsign in landing_times:
            profiles.append((ac, build_profile(ac, landing_times[ac.callsign], cfg)))

    conflicts: list[Conflict] = []
    for i in range(len(profiles)):
        ac_a, pa = profiles[i]
        path_a = ac_a.terminal_path(cfg)
        for j in range(i + 1, len(profiles)):
            ac_b, pb = profiles[j]
            start = max(pa.hold_exit_s, pb.hold_exit_s)
            end = min(pa.landing_s, pb.landing_s)
            if end <= start:
                continue
            path_b = ac_b.terminal_path(cfg)
            best = (math.inf, start, (0.0, 0.0))
            steps = max(1, int(math.ceil((end - start) / cfg.conflict_dt_s)))
            for k in range(steps + 1):
                t = start + (end - start) * k / steps
                p = interpolate_path(path_a, (t - pa.hold_exit_s) / pa.terminal_s)
                q = interpolate_path(path_b, (t - pb.hold_exit_s) / pb.terminal_s)
                d = math.dist(p, q)
                if d < best[0]:
                    best = (d, t, ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2))
            # Refine around the closest coarse sample at 0.5 s resolution.
            t_mid = best[1]
            lo, hi = max(start, t_mid - cfg.conflict_dt_s), min(end, t_mid + cfg.conflict_dt_s)
            for k in range(int((hi - lo) / 0.5) + 1):
                t = lo + 0.5 * k
                p = interpolate_path(path_a, (t - pa.hold_exit_s) / pa.terminal_s)
                q = interpolate_path(path_b, (t - pb.hold_exit_s) / pb.terminal_s)
                d = math.dist(p, q)
                if d < best[0]:
                    best = (d, t, ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2))
            if best[0] < cfg.min_horizontal_sep_nm:
                first, second = sorted((ac_a.callsign, ac_b.callsign),
                                       key=lambda c: landing_times[c])
                conflicts.append(Conflict(first, second, best[1], best[0], best[2]))
    conflicts.sort(key=lambda c: c.time_s)
    return conflicts
