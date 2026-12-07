"""Aircraft model and approach geometry.

Each aircraft flies a fixed lateral route:

    entry point --(cruise speed)--> hold fix --(approach speed)--> FAF --> runway

* The entry point and the hold fix lie on the aircraft's own bearing from the
  runway, at ``entry_radius_nm`` and ``hold_radius_nm``.
* The final approach fix (FAF) is shared by everyone, so all routes merge there
  and then follow the same final approach segment to the runway threshold.
* Delay assigned by a planner is absorbed after the hold fix: first by flying
  slower (up to ``max_slowdown_frac``), then by holding at the hold fix. An
  aircraft may also be expedited by flying faster (up to ``max_speedup_frac``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .config import SimConfig

KT_TO_NM_PER_S = 1.0 / 3600.0

Point = tuple[float, float]


@dataclass(frozen=True)
class Aircraft:
    """One arriving aircraft as known to the planner at a given moment.

    ``delay_s`` is the unexpected delay that has been *revealed so far*. It
    pushes back the time the aircraft reaches its hold fix (and therefore its
    estimated time of arrival, ETA).
    """

    callsign: str
    category: str           # wake category: "H", "M" or "L"
    bearing_deg: float      # bearing of the route, 0 = on the extended centreline
    entry_time_s: float     # time the aircraft crosses the entry radius
    cruise_kt: float        # speed between the entry point and the hold fix
    approach_kt: float      # nominal speed from the hold fix to the runway
    max_hold_s: float       # endurance limit: latest landing = ETA + max_hold_s
    delay_s: float = 0.0

    # ----------------------------------------------------------- geometry
    def _point_on_bearing(self, radius_nm: float) -> Point:
        rad = math.radians(self.bearing_deg)
        return (radius_nm * math.cos(rad), radius_nm * math.sin(rad))

    def entry_point(self, cfg: SimConfig) -> Point:
        return self._point_on_bearing(cfg.entry_radius_nm)

    def hold_fix(self, cfg: SimConfig) -> Point:
        return self._point_on_bearing(cfg.hold_radius_nm)

    def terminal_path(self, cfg: SimConfig) -> list[Point]:
        """Waypoints flown after the hold fix: hold fix, FAF, runway threshold."""
        return [self.hold_fix(cfg), faf_point(cfg), (0.0, 0.0)]

    def terminal_distance_nm(self, cfg: SimConfig) -> float:
        return path_length(self.terminal_path(cfg))

    # ----------------------------------------------------------- timing
    def hold_arrival_s(self, cfg: SimConfig) -> float:
        """Time the aircraft reaches its hold fix (including revealed delay)."""
        cruise_nm = cfg.entry_radius_nm - cfg.hold_radius_nm
        return self.entry_time_s + cruise_nm / (self.cruise_kt * KT_TO_NM_PER_S) + self.delay_s

    def nominal_terminal_s(self, cfg: SimConfig) -> float:
        """Time from the hold fix to the runway at the nominal approach speed."""
        return self.terminal_distance_nm(cfg) / (self.approach_kt * KT_TO_NM_PER_S)

    def eta_s(self, cfg: SimConfig) -> float:
        """Estimated time of arrival at the runway if nobody intervenes."""
        return self.hold_arrival_s(cfg) + self.nominal_terminal_s(cfg)

    def min_terminal_s(self, cfg: SimConfig) -> float:
        return self.nominal_terminal_s(cfg) / (1.0 + cfg.max_speedup_frac)

    def max_terminal_s(self, cfg: SimConfig) -> float:
        """Longest terminal time reachable by slowing down only (no holding)."""
        return self.nominal_terminal_s(cfg) / (1.0 - cfg.max_slowdown_frac)

    def earliest_s(self, cfg: SimConfig, now: float = 0.0) -> float:
        """Earliest landing time reachable by speeding up after the hold fix.

        If the hold fix has already been reached (``now`` is later), the
        aircraft can leave the hold no earlier than ``now``.
        """
        return max(self.hold_arrival_s(cfg), now) + self.min_terminal_s(cfg)

    def latest_s(self, cfg: SimConfig) -> float:
        return self.eta_s(cfg) + self.max_hold_s

    def with_delay(self, extra_delay_s: float) -> "Aircraft":
        return replace(self, delay_s=self.delay_s + extra_delay_s)


def faf_point(cfg: SimConfig) -> Point:
    return (cfg.faf_distance_nm, 0.0)


def path_length(points: list[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def interpolate_path(points: list[Point], fraction: float) -> Point:
    """Point at ``fraction`` (0..1) of the way along a polyline."""
    fraction = min(max(fraction, 0.0), 1.0)
    total = path_length(points)
    target = fraction * total
    for a, b in zip(points, points[1:]):
        seg = math.dist(a, b)
        if target <= seg or seg == 0.0:
            f = 0.0 if seg == 0.0 else target / seg
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        target -= seg
    return points[-1]
