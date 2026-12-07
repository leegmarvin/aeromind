"""Closed-loop simulation: plan, reveal delays over time, replan.

``run_scenario`` plays a scenario forward in time. At t = 0 the planner sees
the nominal ETAs. Each delay report is revealed at its own time; the planner
then receives the updated estimates, aircraft that already left their hold fix
are frozen, and the planner produces a revised plan. The final plan is scored
against the true aircraft with ``metrics.evaluate_landings``.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from itertools import groupby

from .config import SimConfig
from .explain import explain_plan, explain_repairs, explain_revision
from .metrics import evaluate_landings
from .models import Aircraft
from .planners import Planner, build_context, plan_with_repair
from .scenario import DelayEvent, Scenario
from .scheduling import Schedule, SeparationModel, retime
from .trajectory import Conflict, predict_conflicts


@dataclass
class PlanRevision:
    time_s: float
    schedule: Schedule
    events: list[DelayEvent]
    explanations: list[str]
    repaired: list[Conflict]
    compute_s: float
    knowledge: dict[str, Aircraft]


@dataclass
class RunResult:
    scenario: Scenario
    method: str
    final: Schedule
    revisions: list[PlanRevision] = field(default_factory=list)
    metrics: dict = field(default_factory=dict)

    @property
    def true_aircraft(self) -> list[Aircraft]:
        return self.scenario.true_aircraft()


def run_scenario(scenario: Scenario, planner: Planner, cfg: SimConfig,
                 explain: bool = True) -> RunResult:
    knowledge = {ac.callsign: ac for ac in scenario.aircraft}
    sep = SeparationModel(cfg)  # conflict buffers are rebuilt at every (re)plan
    revisions: list[PlanRevision] = []

    # ---- initial plan
    ctx = build_context(0.0, knowledge, None, cfg)
    t0 = time.perf_counter()
    sched, repaired, _ = plan_with_repair(planner, ctx, sep, None)
    elapsed = time.perf_counter() - t0
    lines = []
    if explain:
        lines = explain_repairs(repaired, cfg) + explain_plan(sched, ctx.requests(), sep)
    revisions.append(PlanRevision(0.0, sched, [], lines, repaired, elapsed, dict(knowledge)))

    # ---- delay reports, grouped by the time they become known
    replans = sequence_changes = 0
    for t_now, group in groupby(scenario.events, key=lambda e: e.time_s):
        events = list(group)
        for ev in events:
            knowledge[ev.callsign] = knowledge[ev.callsign].with_delay(ev.delay_s)
        ctx = build_context(t_now, knowledge, sched, cfg, unfreeze={e.callsign for e in events})
        sep = SeparationModel(cfg)
        t0 = time.perf_counter()
        new, repaired, _ = plan_with_repair(planner, ctx, sep, sched)
        elapsed = time.perf_counter() - t0

        open_set = set(ctx.open_ids)
        old_open = [cs for cs in sched.order if cs in open_set]
        new_open = [cs for cs in new.order if cs in open_set]
        sequence_changes += order_swaps(old_open, new_open)
        replans += 1

        lines = []
        if explain:
            keep = retime(old_open, ctx.requests(), sep, cfg, ctx.frozen)
            lines = explain_revision(sched, new, events, ctx.requests(), sep,
                                     keep_order=keep, repairs=repaired)
        revisions.append(PlanRevision(t_now, new, events, lines, repaired, elapsed, dict(knowledge)))
        sched = new

    truth = scenario.true_aircraft()
    metrics = evaluate_landings(sched.times, truth, cfg)
    metrics.update({
        "compute_ms": 1000.0 * sum(r.compute_s for r in revisions),
        "replans": replans,
        "sequence_changes": sequence_changes,
        "conflicts_repaired": sum(len(r.repaired) for r in revisions),
    })
    return RunResult(scenario, planner.name, sched, revisions, metrics)


def order_swaps(old: list[str], new: list[str]) -> int:
    """Number of aircraft pairs whose relative order differs (Kendall tau distance)."""
    pos = {cs: i for i, cs in enumerate(new)}
    return sum(1 for i, a in enumerate(old) for b in old[i + 1:] if pos[a] > pos[b])


def unmanaged_landings(aircraft: list[Aircraft], cfg: SimConfig) -> dict[str, float]:
    """Landing times if nobody intervenes: every aircraft lands at its ETA."""
    return {ac.callsign: ac.eta_s(cfg) for ac in aircraft}


def predict_unmanaged_conflicts(aircraft: list[Aircraft], cfg: SimConfig) -> list[Conflict]:
    return predict_conflicts(aircraft, unmanaged_landings(aircraft, cfg), cfg)
