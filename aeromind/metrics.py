"""Evaluation metrics, computed independently of the planners.

Every final schedule is checked against the *true* aircraft (all delays
applied), so a planner cannot hide a violation by using stale information.
"""

from __future__ import annotations

from typing import Sequence

from .config import SimConfig
from .models import Aircraft
from .trajectory import build_profile, predict_conflicts


def runway_violations(times: dict[str, float], aircraft: dict[str, Aircraft], cfg: SimConfig) -> int:
    """Number of aircraft pairs closer at the runway than the wake separation."""
    order = sorted(times, key=times.get)
    count = 0
    for i, a in enumerate(order):
        for b in order[i + 1:]:
            gap = times[b] - times[a]
            if gap < cfg.separation(aircraft[a].category, aircraft[b].category) - 1e-6:
                count += 1
    return count


def evaluate_landings(times: dict[str, float], aircraft: Sequence[Aircraft], cfg: SimConfig) -> dict:
    """Safety and efficiency metrics for one set of landing times."""
    by_id = {ac.callsign: ac for ac in aircraft}
    eta = {cs: ac.eta_s(cfg) for cs, ac in by_id.items()}
    delays = [max(0.0, times[cs] - eta[cs]) for cs in by_id]
    profiles = [build_profile(by_id[cs], times[cs], cfg) for cs in by_id]

    window_viol = sum(
        1 for cs, ac in by_id.items()
        if times[cs] > ac.latest_s(cfg) + 1e-6 or times[cs] < ac.earliest_s(cfg) - 1e-6
    )
    rwy = runway_violations(times, by_id, cfg)
    los = len(predict_conflicts(aircraft, times, cfg))

    eta_rank = {cs: i for i, cs in enumerate(sorted(by_id, key=lambda c: (eta[c], c)))}
    land_rank = {cs: i for i, cs in enumerate(sorted(by_id, key=lambda c: times[c]))}

    return {
        "n": len(by_id),
        "feasible": int(window_viol == 0 and rwy == 0 and los == 0),
        "window_violations": window_viol,
        "runway_violations": rwy,
        "los_conflicts": los,
        "total_delay_s": sum(delays),
        "avg_delay_s": sum(delays) / len(delays) if delays else 0.0,
        "max_delay_s": max(delays) if delays else 0.0,
        "holding_s": sum(p.hold_s for p in profiles),
        "speed_adjust_s": sum(abs(p.terminal_s - by_id[p.callsign].nominal_terminal_s(cfg)) for p in profiles),
        "expedited": sum(1 for cs in by_id if times[cs] < eta[cs] - 1.0),
        "position_shifts": sum(abs(eta_rank[cs] - land_rank[cs]) for cs in by_id),
        "makespan_s": max(times.values()) - min(times.values()) if times else 0.0,
    }
