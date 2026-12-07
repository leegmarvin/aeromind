"""The four scheduling strategies compared in the experiments.

==================  ===========================================================
FCFS                Land in current ETA order, each at its earliest legal time.
                    After a delay it simply re-sorts by the new ETAs.
Static AeroMind     Optimise the order once at t = 0 with beam search. After a
                    delay, keep that order and only re-time the landings.
Dynamic AeroMind    Re-run beam search on every new delay report (replanning).
Robust AeroMind     Dynamic, but when choosing an order it also scores each
                    candidate against sampled future delays (stretch goal).
==================  ===========================================================

All planners share the same constraint model and are wrapped by the same
predict-and-repair loop (``plan_with_repair``), so they face identical rules.
"""

from __future__ import annotations

import random
from abc import ABC, abstractmethod
from dataclasses import dataclass, replace

from .config import SimConfig
from .models import Aircraft
from .scheduling import (Request, Schedule, SeparationModel, Slot, beam_search,
                         best_schedule, fcfs, retime)
from .trajectory import Conflict, build_profile, predict_conflicts


@dataclass
class PlanningContext:
    """Everything a planner knows at the moment it is asked to (re)plan."""

    now: float
    aircraft: dict[str, Aircraft]   # current knowledge, revealed delays included
    frozen: list[Slot]              # landings that can no longer change
    open_ids: list[str]             # aircraft that may still be (re)scheduled
    cfg: SimConfig

    def requests(self) -> list[Request]:
        reqs = []
        for cs in self.open_ids:
            ac = self.aircraft[cs]
            reqs.append(Request(cs, ac.category, ac.eta_s(self.cfg),
                                ac.earliest_s(self.cfg, self.now), ac.latest_s(self.cfg)))
        return reqs


def build_context(now: float, aircraft: dict[str, Aircraft], previous: Schedule | None,
                  cfg: SimConfig, unfreeze: set[str] = frozenset()) -> PlanningContext:
    """Freeze every aircraft that has already left its hold fix (or landed)."""
    frozen: list[Slot] = []
    if previous is not None:
        for s in previous.slots:
            if s.callsign in unfreeze:
                continue
            prof = build_profile(aircraft[s.callsign], s.time, cfg)
            if prof.hold_exit_s <= now + cfg.replan_lock_margin_s:
                frozen.append(s)
    frozen_ids = {s.callsign for s in frozen}
    open_ids = [cs for cs in aircraft if cs not in frozen_ids]
    return PlanningContext(now, aircraft, frozen, open_ids, cfg)


class Planner(ABC):
    name: str = "planner"

    @abstractmethod
    def plan(self, ctx: PlanningContext, sep: SeparationModel,
             previous: Schedule | None) -> Schedule:
        """Return a schedule for ``ctx.open_ids`` after the frozen landings."""


class FCFSPlanner(Planner):
    name = "FCFS"

    def plan(self, ctx, sep, previous):
        return fcfs(ctx.requests(), sep, ctx.cfg, ctx.frozen)


class StaticPlanner(Planner):
    name = "Static"

    def plan(self, ctx, sep, previous):
        if previous is None:
            return best_schedule(ctx.requests(), sep, ctx.cfg, ctx.frozen)
        order = [cs for cs in previous.order if cs in set(ctx.open_ids)]
        sched = retime(order, ctx.requests(), sep, ctx.cfg, ctx.frozen)
        sched.method = "static-retime"
        return sched


class DynamicPlanner(Planner):
    name = "Dynamic"

    def plan(self, ctx, sep, previous):
        return best_schedule(ctx.requests(), sep, ctx.cfg, ctx.frozen)


class RobustPlanner(Planner):
    """Dynamic replanning plus sampling-based robustness to future delays.

    The planner does not know which aircraft will be delayed. It assumes a
    generic forecast model: each aircraft that has not reported a delay yet is
    late with probability ``p_delay`` by U(``delay_min``, ``delay_max``)
    seconds. Among the ``candidates`` best orders found by beam search (plus
    FCFS order), it picks the one with the lowest *average* cost over
    ``samples`` sampled futures, each re-timed with that order fixed.
    """

    name = "Robust"

    def __init__(self, samples: int = 12, candidates: int = 5, p_delay: float = 0.3,
                 delay_min: float = 60.0, delay_max: float = 360.0, seed: int = 0):
        self.samples = samples
        self.candidates = candidates
        self.p_delay = p_delay
        self.delay_min = delay_min
        self.delay_max = delay_max
        self.seed = seed

    def plan(self, ctx, sep, previous):
        cfg = ctx.cfg
        requests = ctx.requests()
        options = beam_search(requests, sep, cfg, ctx.frozen, width=cfg.beam_width,
                              top_k=self.candidates)
        fcfs_order = [r.callsign for r in sorted(requests, key=lambda r: (r.eta, r.callsign))]
        orders = [s.order for s in options]
        if fcfs_order not in [o[len(ctx.frozen):] for o in orders]:
            orders.append([s.callsign for s in ctx.frozen] + fcfs_order)

        # Only aircraft that have not reported a delay and are still more than
        # 120 s from their hold fix can still be delayed (scenario model).
        can_slip = {cs for cs in ctx.open_ids
                    if ctx.aircraft[cs].delay_s == 0
                    and ctx.aircraft[cs].hold_arrival_s(cfg) - ctx.now > 120.0}
        rng = random.Random(f"{self.seed}-{ctx.now}-{len(requests)}")
        futures = [self._sample(requests, can_slip, rng) for _ in range(self.samples)]

        best, best_score = None, float("inf")
        for order in orders:
            open_order = order[len(ctx.frozen):]
            nominal = retime(open_order, requests, sep, cfg, ctx.frozen)
            score = nominal.cost + sum(
                retime(open_order, fut, sep, cfg, ctx.frozen).cost for fut in futures
            )
            score /= 1 + len(futures)
            if score < best_score:
                best, best_score = nominal, score
        best.method = "robust"
        return best

    def _sample(self, requests: list[Request], can_slip: set[str],
                rng: random.Random) -> list[Request]:
        out = []
        for r in requests:
            if r.callsign in can_slip and rng.random() < self.p_delay:
                d = rng.uniform(self.delay_min, self.delay_max)
                r = replace(r, eta=r.eta + d, earliest=r.earliest + d, latest=r.latest + d)
            out.append(r)
        return out


def plan_with_repair(planner: Planner, ctx: PlanningContext, sep: SeparationModel,
                     previous: Schedule | None) -> tuple[Schedule, list[Conflict], list[Conflict]]:
    """Plan, predict 2D conflicts, add spacing for each conflict, and replan.

    Returns ``(schedule, repaired_conflicts, residual_conflicts)``. ``sep`` is
    updated in place. The simulator passes a fresh model at every replan, so
    buffers always match the current traffic and never go stale.
    """
    frozen_ids = {s.callsign for s in ctx.frozen}
    repaired: list[Conflict] = []
    for iteration in range(ctx.cfg.max_repair_iterations + 1):
        sched = planner.plan(ctx, sep, previous)
        conflicts = [
            c for c in predict_conflicts(ctx.aircraft.values(), sched.times, ctx.cfg)
            if not (c.first in frozen_ids and c.second in frozen_ids)
        ]
        if not conflicts or iteration == ctx.cfg.max_repair_iterations:
            return sched, repaired, conflicts
        for c in conflicts:
            sep.add_buffer(c.first, c.second, ctx.cfg.conflict_repair_buffer_s)
            repaired.append(c)
    raise AssertionError("unreachable")


PLANNERS: dict[str, type[Planner]] = {
    "FCFS": FCFSPlanner,
    "Static": StaticPlanner,
    "Dynamic": DynamicPlanner,
    "Robust": RobustPlanner,
}
