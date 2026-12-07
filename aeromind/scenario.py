"""Reproducible random arrival scenarios.

A scenario is fully determined by ``(seed, n_aircraft, traffic, delay_level)``,
so every method can be tested on exactly the same traffic.

* ``traffic`` sets the mean time between ETAs at the runway:
  ``light`` = 150 s (below runway capacity), ``busy`` = 75 s (above capacity,
  so queues build and the landing order matters).
* ``delay_level`` sets how many aircraft suffer an unexpected delay, how large
  it is, and when it becomes known (always before the aircraft reaches its hold
  fix, so a planner still has time to react).
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field

from .config import CATEGORIES, SimConfig
from .models import Aircraft

TRAFFIC_LEVELS: dict[str, float] = {"light": 150.0, "busy": 75.0}

# probability an aircraft is delayed, (min, max) delay in seconds
DELAY_LEVELS: dict[str, tuple[float, float, float]] = {
    "none": (0.0, 0.0, 0.0),
    "low": (0.2, 60.0, 240.0),
    "high": (0.4, 120.0, 480.0),
}

CATEGORY_WEIGHTS = {"H": 0.25, "M": 0.60, "L": 0.15}
APPROACH_SPEED_KT = {"H": (190.0, 210.0), "M": (170.0, 195.0), "L": (140.0, 165.0)}
MAX_HOLD_S = {"H": (900.0, 1500.0), "M": (600.0, 1200.0), "L": (300.0, 700.0)}
AIRLINES = ["ACA", "WJA", "POE", "TSC", "JZA", "FLE", "SWG", "DAL", "UAL", "BAW", "AFR", "KLM"]

FIRST_ETA_S = 900.0  # first ETA; leaves time for the first aircraft to fly in


@dataclass(frozen=True)
class DelayEvent:
    """At ``time_s`` the planner learns that ``callsign`` is ``delay_s`` late."""

    time_s: float
    callsign: str
    delay_s: float


@dataclass
class Scenario:
    seed: int
    n_aircraft: int
    traffic: str
    delay_level: str
    aircraft: list[Aircraft]
    events: list[DelayEvent] = field(default_factory=list)

    @property
    def name(self) -> str:
        return f"n{self.n_aircraft}-{self.traffic}-{self.delay_level}-s{self.seed}"

    def true_aircraft(self) -> list[Aircraft]:
        """Aircraft with every delay applied (what actually happens)."""
        delays: dict[str, float] = {}
        for ev in self.events:
            delays[ev.callsign] = delays.get(ev.callsign, 0.0) + ev.delay_s
        return [ac.with_delay(delays.get(ac.callsign, 0.0)) for ac in self.aircraft]


def generate_scenario(seed: int, n_aircraft: int, traffic: str = "busy",
                      delay_level: str = "low", cfg: SimConfig | None = None) -> Scenario:
    cfg = cfg or SimConfig()
    # Traffic and delays use separate random streams, so the same seed gives the
    # same traffic at every delay level (paired comparison across delay levels).
    rng = random.Random(f"{seed}-{n_aircraft}-{traffic}")
    delay_rng = random.Random(f"{seed}-{n_aircraft}-{traffic}-delays")
    mean_gap = TRAFFIC_LEVELS[traffic]
    p_delay, d_min, d_max = DELAY_LEVELS[delay_level]

    aircraft: list[Aircraft] = []
    used: set[str] = set()
    eta = FIRST_ETA_S
    for i in range(n_aircraft):
        if i > 0:
            eta += rng.expovariate(1.0 / mean_gap)
        cat = rng.choices(CATEGORIES, weights=[CATEGORY_WEIGHTS[c] for c in CATEGORIES])[0]
        callsign = _callsign(rng, used)
        bearing = rng.uniform(-cfg.arrival_sector_deg, cfg.arrival_sector_deg)
        cruise = rng.uniform(250.0, 300.0)
        approach = rng.uniform(*APPROACH_SPEED_KT[cat])
        max_hold = rng.uniform(*MAX_HOLD_S[cat])
        # Work backwards from the target ETA to the entry time.
        probe = Aircraft(callsign, cat, bearing, 0.0, cruise, approach, max_hold)
        entry_time = eta - probe.eta_s(cfg)
        aircraft.append(Aircraft(callsign, cat, bearing, entry_time, cruise, approach, max_hold))

    events: list[DelayEvent] = []
    for ac in aircraft:
        # Draw all three numbers for every aircraft so the streams stay aligned.
        u_hit, u_time, u_size = delay_rng.random(), delay_rng.random(), delay_rng.random()
        latest_reveal = ac.hold_arrival_s(cfg) - 120.0
        if u_hit >= p_delay or latest_reveal < 30.0:
            continue
        events.append(DelayEvent(
            time_s=round(30.0 + u_time * (latest_reveal - 30.0)),
            callsign=ac.callsign,
            delay_s=round(d_min + u_size * (d_max - d_min)),
        ))
    events.sort(key=lambda e: (e.time_s, e.callsign))
    return Scenario(seed, n_aircraft, traffic, delay_level, aircraft, events)


def _callsign(rng: random.Random, used: set[str]) -> str:
    while True:
        cs = f"{rng.choice(AIRLINES)}{rng.randint(10, 999)}"
        if cs not in used:
            used.add(cs)
            return cs


