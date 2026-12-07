"""Runway sequencing: constraint model, FCFS, beam search and exact search.

The scheduling problem
----------------------
Each aircraft ``i`` has an ETA ``e_i``, an earliest feasible landing time
``E_i <= e_i`` (reachable by speeding up) and a latest time ``L_i`` (endurance
limit). A schedule is an order plus a landing time ``T_i`` for every aircraft.

Hard constraints (a schedule that breaks them is rejected):
    * ``T_i >= E_i``
    * for every pair where ``i`` lands before ``j``:  ``T_j - T_i >= S(i, j)``
      where ``S`` is the wake separation plus any extra spacing the conflict
      predictor asked for.

Soft constraint: ``T_i <= L_i`` (violations are heavily penalised and the
schedule is reported as infeasible).

Cost of one aircraft (``delay_weight`` = 1 by default):
    delay_weight * max(0, T_i - e_i)  +  expedite_weight * max(0, e_i - T_i)
    + late_penalty_weight * max(0, T_i - L_i)

Slot-timing rule
----------------
Once an order is fixed, each aircraft is given either its *nominal* time
``max(c, e_i)`` or, when speeding up is possible, its *expedited* time
``max(c, E_i)``, where ``c`` is the earliest time allowed by the separation
from aircraft already scheduled. Search branches on both options.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, Sequence

from .config import SimConfig


# ----------------------------------------------------------------- data types
@dataclass(frozen=True)
class Request:
    """What the scheduler needs to know about one aircraft."""

    callsign: str
    category: str
    eta: float
    earliest: float
    latest: float


@dataclass(frozen=True)
class Slot:
    """One landing in a schedule, with the reason for its time."""

    callsign: str
    category: str
    time: float
    reason: str                 # "eta", "expedite", "separation", "earliest", "frozen"
    binding_leader: str | None = None   # aircraft whose separation fixed this time
    required_gap_s: float = 0.0


@dataclass
class Schedule:
    slots: list[Slot]
    cost: float
    feasible: bool
    method: str = ""
    nodes_expanded: int = 0

    @property
    def order(self) -> list[str]:
        return [s.callsign for s in self.slots]

    @property
    def times(self) -> dict[str, float]:
        return {s.callsign: s.time for s in self.slots}

    def slot(self, callsign: str) -> Slot:
        for s in self.slots:
            if s.callsign == callsign:
                return s
        raise KeyError(callsign)


@dataclass
class SeparationModel:
    """Wake separation plus extra pairwise spacing from the conflict predictor."""

    cfg: SimConfig
    extra_s: dict[frozenset[str], float] = field(default_factory=dict)

    def required(self, leader: Slot | Request, follower: Request) -> float:
        base = self.cfg.separation(leader.category, follower.category)
        return base + self.extra_s.get(frozenset((leader.callsign, follower.callsign)), 0.0)

    def add_buffer(self, a: str, b: str, seconds: float) -> None:
        key = frozenset((a, b))
        self.extra_s[key] = self.extra_s.get(key, 0.0) + seconds

    def copy(self) -> "SeparationModel":
        return SeparationModel(self.cfg, dict(self.extra_s))


# ------------------------------------------------------------- core helpers
def slot_cost(req: Request, t: float, cfg: SimConfig) -> float:
    cost = cfg.delay_weight * max(0.0, t - req.eta)
    cost += cfg.expedite_weight * max(0.0, req.eta - t)
    cost += cfg.late_penalty_weight * max(0.0, t - req.latest)
    return cost


def separation_bound(prefix: Sequence[Slot], req: Request, sep: SeparationModel) -> tuple[float, Slot | None, float]:
    """Earliest time allowed by separation from every aircraft in ``prefix``.

    Returns ``(time, binding_slot, required_gap)``.
    """
    bound, binding, gap = -math.inf, None, 0.0
    for s in prefix:
        g = sep.required(s, req)
        if s.time + g > bound:
            bound, binding, gap = s.time + g, s, g
    return bound, binding, gap


def timing_options(prefix: Sequence[Slot], req: Request, sep: SeparationModel) -> list[Slot]:
    """The (at most two) candidate slots for ``req`` after ``prefix``."""
    bound, binding, gap = separation_bound(prefix, req, sep)
    leader = binding.callsign if binding else None

    def make(t: float, own_reason: str) -> Slot:
        if binding is not None and bound >= t - 1e-9:
            return Slot(req.callsign, req.category, bound, "separation", leader, gap)
        return Slot(req.callsign, req.category, t, own_reason)

    # An aircraft that is already holding past its ETA cannot land at the ETA.
    nominal_time = max(req.eta, req.earliest)
    nominal = make(max(bound, nominal_time), "eta" if nominal_time == req.eta else "earliest")
    options = [nominal]
    expedited_time = max(bound, req.earliest)
    if expedited_time < nominal.time - 1.0:
        options.append(make(req.earliest, "expedite"))
    return options


def evaluate(slots: Sequence[Slot], requests: dict[str, Request], cfg: SimConfig) -> tuple[float, bool]:
    cost, feasible = 0.0, True
    for s in slots:
        if s.reason == "frozen":
            continue
        req = requests[s.callsign]
        cost += slot_cost(req, s.time, cfg)
        if s.time > req.latest + 1e-6:
            feasible = False
    return cost, feasible


def frozen_slots(frozen: Iterable[Slot]) -> list[Slot]:
    return sorted(
        (Slot(s.callsign, s.category, s.time, "frozen") for s in frozen),
        key=lambda s: s.time,
    )


# ---------------------------------------------------------------- baselines
def fcfs(requests: Sequence[Request], sep: SeparationModel, cfg: SimConfig,
         frozen: Iterable[Slot] = ()) -> Schedule:
    """First-come, first-served: ETA order, each at its earliest legal time >= ETA."""
    order = sorted(requests, key=lambda r: (r.eta, r.callsign))
    slots = frozen_slots(frozen)
    for req in order:
        slots.append(timing_options(slots, req, sep)[0])  # nominal option only
    cost, feasible = evaluate(slots, {r.callsign: r for r in requests}, cfg)
    return Schedule(slots, cost, feasible, method="FCFS", nodes_expanded=len(order))


# ------------------------------------------------------------- beam search
@dataclass
class _State:
    slots: tuple[Slot, ...]
    remaining: frozenset[str]
    cost: float
    placed: int  # number of non-frozen aircraft placed so far

    @property
    def last_time(self) -> float:
        return self.slots[-1].time if self.slots else -math.inf


def _completion_estimate(state: _State, requests: dict[str, Request], cfg: SimConfig) -> float:
    """Rough estimate of the cost still to come, used only to rank beam states.

    Remaining aircraft are placed in ETA order with the smallest separation in
    the matrix. It ignores wake-category effects (optimistic) but also ignores
    expediting (can be pessimistic), so it is a heuristic, not a bound.
    """
    t = state.last_time
    min_sep = cfg.min_separation_s
    est = 0.0
    for req in sorted((requests[c] for c in state.remaining), key=lambda r: r.eta):
        t = max(req.eta, t + min_sep)
        est += cfg.delay_weight * (t - req.eta)
    return est


def _candidates(state: _State, requests: dict[str, Request], rank: dict[str, int],
                shift_limit: int | None, fixed_order: Sequence[str] | None) -> list[str]:
    if fixed_order is not None:
        return [fixed_order[state.placed]]
    remaining = sorted(state.remaining, key=lambda c: rank[c])
    if shift_limit is None:
        return remaining
    p = state.placed
    # An aircraft that has already been pushed back by the maximum number of
    # positions must be placed now.
    forced = [c for c in remaining if rank[c] + shift_limit <= p]
    if forced:
        return forced[:1] if len(forced) == 1 else []
    return [c for c in remaining if rank[c] <= p + shift_limit]


def _prune_dominated(states: list[_State], sep: SeparationModel) -> list[_State]:
    """Drop states that can never be completed into a better schedule.

    States are compared only when they placed the same aircraft and end with
    the same aircraft. State A dominates B when A costs no more and:

    * without conflict buffers: A's last landing is no later. The wake matrix
      satisfies the triangle inequality, so only the last aircraft can bind
      the next one's separation and this test is sufficient;
    * with conflict buffers: EVERY aircraft lands no later in A than in B.
      A buffer between two non-adjacent aircraft can make an earlier landing
      the binding one, so comparing the last landing alone would be unsound.
    """
    groups: dict[tuple[frozenset[str], str], list[_State]] = {}
    for st in states:
        key = (st.remaining, st.slots[-1].callsign)
        groups.setdefault(key, []).append(st)
    kept: list[_State] = []
    for group in groups.values():
        group.sort(key=lambda s: (s.cost, s.last_time))
        if not sep.extra_s:
            best_time = math.inf
            for st in group:
                if st.last_time < best_time - 1e-9:
                    kept.append(st)
                    best_time = st.last_time
            continue
        front: list[tuple[_State, dict[str, float]]] = []
        for st in group:
            times = {s.callsign: s.time for s in st.slots}
            dominated = any(all(t_a <= times[cs] + 1e-9 for cs, t_a in t_kept.items())
                            for _, t_kept in front)
            if not dominated:
                front.append((st, times))
        kept.extend(st for st, _ in front)
    return kept


def beam_search(
    requests: Sequence[Request],
    sep: SeparationModel,
    cfg: SimConfig,
    frozen: Iterable[Slot] = (),
    width: int | None = None,
    shift_limit: int | None | str = "config",
    fixed_order: Sequence[str] | None = None,
    top_k: int = 1,
) -> list[Schedule]:
    """Beam search over landing orders and slot timings.

    Args:
        width: beam width; ``None`` means unlimited (exact search, see below).
        shift_limit: maximum positions an aircraft may move relative to its
            ETA rank (constrained position shifting); ``None`` disables it.
        fixed_order: if given, only the slot timings are optimised.
        top_k: number of distinct best complete schedules to return.

    Returns up to ``top_k`` schedules sorted by cost (best first).
    """
    if shift_limit == "config":
        shift_limit = cfg.position_shift_limit
    req_by_id = {r.callsign: r for r in requests}
    rank = {r.callsign: i for i, r in enumerate(sorted(requests, key=lambda r: (r.eta, r.callsign)))}
    start = _State(tuple(frozen_slots(frozen)), frozenset(req_by_id), 0.0, 0)
    beam = [start]
    expanded = 0

    for _ in range(len(requests)):
        children: list[_State] = []
        for st in beam:
            for cs in _candidates(st, req_by_id, rank, shift_limit, fixed_order):
                req = req_by_id[cs]
                for slot in timing_options(st.slots, req, sep):
                    expanded += 1
                    children.append(_State(
                        st.slots + (slot,),
                        st.remaining - {cs},
                        st.cost + slot_cost(req, slot.time, cfg),
                        st.placed + 1,
                    ))
        if not children:
            break
        children = _prune_dominated(children, sep)
        if width is not None and len(children) > width:
            children.sort(key=lambda s: s.cost + _completion_estimate(s, req_by_id, cfg))
            children = children[:width]
        beam = children

    complete = [st for st in beam if not st.remaining]
    complete.sort(key=lambda s: s.cost)
    schedules = []
    seen_orders: set[tuple[str, ...]] = set()
    for st in complete:
        order = tuple(s.callsign for s in st.slots)
        if order in seen_orders:
            continue
        seen_orders.add(order)
        cost, feasible = evaluate(st.slots, req_by_id, cfg)
        schedules.append(Schedule(list(st.slots), cost, feasible, "beam", expanded))
        if len(schedules) >= top_k:
            break
    return schedules


def retime(order: Sequence[str], requests: Sequence[Request], sep: SeparationModel,
           cfg: SimConfig, frozen: Iterable[Slot] = ()) -> Schedule:
    """Best slot timings for a fixed landing order."""
    return beam_search(requests, sep, cfg, frozen, width=None, shift_limit=None,
                       fixed_order=list(order))[0]


def exact_search(requests: Sequence[Request], sep: SeparationModel, cfg: SimConfig,
                 frozen: Iterable[Slot] = ()) -> Schedule:
    """Optimal schedule over all landing orders, under the slot-timing rule.

    Each aircraft lands either at its nominal or at its expedited slot, never
    at a time in between, so "optimal" is relative to that rule.

    This is beam search with unlimited width and no position-shift limit,
    i.e. dynamic programming over (set of placed aircraft, last aircraft) with
    Pareto dominance. Its cost grows like ``2^n * n``, so use it for small
    instances only (validation of the beam search).
    """
    result = beam_search(requests, sep, cfg, frozen, width=None, shift_limit=None)[0]
    result.method = "exact"
    return result


def best_schedule(requests: Sequence[Request], sep: SeparationModel, cfg: SimConfig,
                  frozen: Iterable[Slot] = (), width: int | None = None) -> Schedule:
    """AeroMind's scheduler: beam search, never worse than FCFS.

    The FCFS order is a legal candidate of the search space, but a narrow beam
    can prune it. As an anytime safeguard we also time the FCFS order and keep
    whichever schedule is cheaper.
    """
    frozen = list(frozen)
    width = cfg.beam_width if width is None else width
    found = beam_search(requests, sep, cfg, frozen, width=width)
    fcfs_order = [r.callsign for r in sorted(requests, key=lambda r: (r.eta, r.callsign))]
    fallback = retime(fcfs_order, requests, sep, cfg, frozen)
    best = min(found + [fallback], key=lambda s: s.cost)
    best.method = "fcfs-fallback" if best is fallback else "beam"
    best.nodes_expanded = (found[0].nodes_expanded if found else 0) + fallback.nodes_expanded
    return best
