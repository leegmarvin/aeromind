"""Simulation assumptions for AeroMind.

Every number in this file is a *simulation assumption* chosen to make the
scheduling problem realistic in shape. None of them are real air traffic
control operating standards, and AeroMind must not be used to direct aircraft.

Units used throughout the project:
    time      seconds (s), measured from the start of the scenario (t = 0)
    distance  nautical miles (NM)
    speed     knots (kt, NM per hour)
"""

from __future__ import annotations

from dataclasses import dataclass, field

# Wake turbulence categories: Heavy, Medium, Light.
CATEGORIES: tuple[str, ...] = ("H", "M", "L")

# Minimum time between two consecutive runway arrivals (seconds), indexed as
# WAKE_SEPARATION_S[leader][follower]. The values follow the shape of the
# time-based separation matrices used in the aircraft landing literature
# (e.g. Balakrishnan & Chandran, 2010): a light aircraft behind a heavy one
# needs the largest gap, and the matrix is asymmetric, so the landing ORDER
# changes how much runway time is used.
WAKE_SEPARATION_S: dict[str, dict[str, float]] = {
    "H": {"H": 96.0, "M": 157.0, "L": 196.0},
    "M": {"H": 60.0, "M": 69.0, "L": 131.0},
    "L": {"H": 60.0, "M": 69.0, "L": 82.0},
}


@dataclass(frozen=True)
class SimConfig:
    """All tunable parameters of the simulator and the planners."""

    # --- Airspace geometry (runway threshold at the origin, aircraft land
    # towards -x along the x axis, so the final approach lies on +x). ---
    entry_radius_nm: float = 60.0      # aircraft enter the terminal area here
    hold_radius_nm: float = 25.0       # each aircraft has a hold fix on its bearing
    faf_distance_nm: float = 8.0       # final approach fix, on the extended centreline
    arrival_sector_deg: float = 70.0   # entry bearings lie within +/- this of the centreline

    # --- Separation rules ---
    wake_separation_s: dict[str, dict[str, float]] = field(
        default_factory=lambda: {k: dict(v) for k, v in WAKE_SEPARATION_S.items()}
    )
    min_horizontal_sep_nm: float = 3.0   # loss of separation threshold in the 2D model
    conflict_dt_s: float = 5.0           # time step for trajectory conflict prediction
    conflict_repair_buffer_s: float = 20.0  # extra spacing added per predicted conflict
    max_repair_iterations: int = 25

    # --- Allowed adjustments for each aircraft ---
    max_speedup_frac: float = 0.06    # may fly up to 6 % faster after the hold fix
    max_slowdown_frac: float = 0.10   # may fly up to 10 % slower after the hold fix
    # (delay beyond what slowing down absorbs is absorbed by holding at the hold fix)

    # --- Objective weights ---
    delay_weight: float = 1.0        # cost per second landed after the ETA
    expedite_weight: float = 0.5     # cost per second landed before the ETA (speeding up)
    late_penalty_weight: float = 20.0  # cost per second beyond an aircraft's latest time

    # --- Planner settings ---
    beam_width: int = 40
    position_shift_limit: int | None = 4  # constrained position shifting vs. ETA order

    # --- Replanning ---
    replan_lock_margin_s: float = 0.0  # aircraft that left their hold fix are frozen

    def separation(self, leader_cat: str, follower_cat: str) -> float:
        return self.wake_separation_s[leader_cat][follower_cat]

    @property
    def min_separation_s(self) -> float:
        return min(min(row.values()) for row in self.wake_separation_s.values())


DEFAULT_CONFIG = SimConfig()
