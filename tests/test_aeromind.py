"""Unit and integration tests. Run with:  python -m pytest -q"""

from __future__ import annotations

import itertools
import math

import pytest

from aeromind.config import SimConfig
from aeromind.metrics import runway_violations
from aeromind.models import Aircraft
from aeromind.planners import PLANNERS, DynamicPlanner, StaticPlanner, build_context
from aeromind.scenario import generate_scenario
from aeromind.scheduling import (Request, SeparationModel, beam_search, best_schedule,
                                 exact_search, fcfs, retime, slot_cost, timing_options)
from aeromind.simulation import run_scenario
from aeromind.trajectory import build_profile, position, predict_conflicts

CFG = SimConfig()


def requests_for(seed: int, n: int, traffic: str = "busy") -> list[Request]:
    sc = generate_scenario(seed, n, traffic, "none", CFG)
    return [Request(a.callsign, a.category, a.eta_s(CFG), a.earliest_s(CFG), a.latest_s(CFG))
            for a in sc.aircraft]


def assert_separated(schedule, sep: SeparationModel):
    slots = sorted(schedule.slots, key=lambda s: s.time)
    for a, b in itertools.combinations(slots, 2):
        req_b = Request(b.callsign, b.category, 0, 0, 0)
        assert b.time - a.time >= sep.required(a, req_b) - 1e-6, (a, b)


# ------------------------------------------------------------- geometry
def test_profile_lands_at_assigned_time():
    ac = Aircraft("TST1", "M", 30.0, 0.0, 280.0, 180.0, 900.0)
    for t in (ac.eta_s(CFG), ac.eta_s(CFG) + 400, ac.earliest_s(CFG)):
        prof = build_profile(ac, t, CFG)
        (x, y), phase = position(ac, prof, t - 1e-6, CFG)
        assert phase == "terminal"
        assert math.hypot(x, y) < 0.05  # at the threshold at touchdown
        assert prof.hold_s >= 0


def test_delay_absorbed_by_speed_before_holding():
    ac = Aircraft("TST1", "M", 0.0, 0.0, 280.0, 180.0, 900.0)
    small = build_profile(ac, ac.eta_s(CFG) + 10, CFG)
    big = build_profile(ac, ac.eta_s(CFG) + 600, CFG)
    assert small.hold_s == pytest.approx(0.0)
    assert big.hold_s > 0
    assert big.speed_factor == pytest.approx(1 - CFG.max_slowdown_frac)


def test_conflict_detected_for_simultaneous_landings():
    a = Aircraft("AAA1", "M", 40.0, 0.0, 280.0, 180.0, 900.0)
    b = Aircraft("BBB2", "M", -40.0, 0.0, 280.0, 180.0, 900.0)
    t = max(a.eta_s(CFG), b.eta_s(CFG))
    assert predict_conflicts([a, b], {"AAA1": t, "BBB2": t}, CFG)
    assert not predict_conflicts([a, b], {"AAA1": t, "BBB2": t + 600}, CFG)


# ------------------------------------------------------------- scheduling
def test_slot_cost_penalises_delay_expedite_and_lateness():
    r = Request("X", "M", eta=100.0, earliest=80.0, latest=200.0)
    assert slot_cost(r, 100.0, CFG) == 0
    assert slot_cost(r, 110.0, CFG) == pytest.approx(10.0)
    assert slot_cost(r, 90.0, CFG) == pytest.approx(10.0 * CFG.expedite_weight)
    assert slot_cost(r, 210.0, CFG) == pytest.approx(110.0 + 10.0 * CFG.late_penalty_weight)


def test_timing_respects_wake_separation():
    sep = SeparationModel(CFG)
    heavy = timing_options([], Request("H1", "H", 100, 90, 1000), sep)[0]
    light = timing_options([heavy], Request("L1", "L", 110, 100, 1000), sep)[0]
    assert light.time == pytest.approx(100 + CFG.separation("H", "L"))
    assert light.reason == "separation" and light.binding_leader == "H1"


@pytest.mark.parametrize("seed", range(5))
def test_all_schedules_respect_separation(seed):
    reqs = requests_for(seed, 8)
    sep = SeparationModel(CFG)
    for sched in (fcfs(reqs, sep, CFG), best_schedule(reqs, sep, CFG), exact_search(reqs, sep, CFG)):
        assert len(sched.slots) == len(reqs)
        assert_separated(sched, sep)
        for s in sched.slots:
            assert s.time >= next(r.earliest for r in reqs if r.callsign == s.callsign) - 1e-6


@pytest.mark.parametrize("seed", range(5))
def test_exact_le_beam_le_fcfs(seed):
    reqs = requests_for(seed, 8)
    sep = SeparationModel(CFG)
    exact = exact_search(reqs, sep, CFG).cost
    beam = best_schedule(reqs, sep, CFG).cost
    first = retime([r.callsign for r in sorted(reqs, key=lambda r: r.eta)], reqs, sep, CFG).cost
    assert exact <= beam + 1e-6
    assert beam <= first + 1e-6


def brute_force_cost(reqs: list[Request], sep: SeparationModel) -> float:
    """Every order x every timing option, with no pruning at all."""
    best = math.inf

    def extend(prefix, remaining, cost):
        nonlocal best
        if not remaining:
            best = min(best, cost)
            return
        for r in remaining:
            for slot in timing_options(prefix, r, sep):
                extend(prefix + [slot], [x for x in remaining if x is not r],
                       cost + slot_cost(r, slot.time, CFG))

    extend([], list(reqs), 0.0)
    return best


@pytest.mark.parametrize("seed", range(4))
def test_exact_matches_unpruned_brute_force(seed):
    reqs = requests_for(seed, 5)
    sep = SeparationModel(CFG)
    assert exact_search(reqs, sep, CFG).cost == pytest.approx(brute_force_cost(reqs, sep))


def test_exact_matches_brute_force_with_conflict_buffers():
    """Buffers between non-adjacent aircraft broke an earlier pruning rule."""
    import random
    rng = random.Random(0)
    for seed in range(200):
        reqs = requests_for(seed, 5)
        sep = SeparationModel(CFG)
        for _ in range(4):  # random buffers between possibly non-adjacent pairs
            a, b = rng.sample([r.callsign for r in reqs], 2)
            sep.add_buffer(a, b, rng.choice([20.0, 60.0, 120.0, 200.0]))
        assert exact_search(reqs, sep, CFG).cost == pytest.approx(brute_force_cost(reqs, sep)), seed


def test_wide_beam_without_shift_limit_is_exact():
    reqs = requests_for(2, 7)
    sep = SeparationModel(CFG)
    wide = beam_search(reqs, sep, CFG, width=10_000, shift_limit=None)[0].cost
    assert wide == pytest.approx(exact_search(reqs, sep, CFG).cost)


def test_position_shift_limit_is_respected():
    reqs = requests_for(3, 10)
    sep = SeparationModel(CFG)
    sched = beam_search(reqs, sep, CFG, width=20, shift_limit=2)[0]
    rank = {r.callsign: i for i, r in enumerate(sorted(reqs, key=lambda r: (r.eta, r.callsign)))}
    for pos, cs in enumerate(sched.order):
        assert abs(rank[cs] - pos) <= 2


def test_conflict_buffer_increases_required_gap():
    sep = SeparationModel(CFG)
    a = Request("A", "M", 0, 0, 0)
    b = Request("B", "M", 0, 0, 0)
    base = sep.required(a, b)
    sep.add_buffer("A", "B", 20)
    assert sep.required(a, b) == base + 20
    assert sep.required(b, a) == base + 20


# ------------------------------------------------------------- scenarios & simulation
def test_scenarios_are_reproducible():
    a = generate_scenario(11, 10, "busy", "high")
    b = generate_scenario(11, 10, "busy", "high")
    assert a.aircraft == b.aircraft and a.events == b.events
    assert generate_scenario(12, 10, "busy", "high").aircraft != a.aircraft


def test_delay_levels_share_the_same_traffic():
    none, low, high = (generate_scenario(9, 15, "busy", d) for d in ("none", "low", "high"))
    assert none.aircraft == low.aircraft == high.aircraft
    assert not none.events
    assert {e.callsign for e in low.events} <= {e.callsign for e in high.events}


def test_delays_revealed_before_hold_fix():
    for seed in range(20):
        sc = generate_scenario(seed, 15, "busy", "high")
        by_id = {a.callsign: a for a in sc.aircraft}
        for ev in sc.events:
            assert ev.time_s < by_id[ev.callsign].hold_arrival_s(CFG)


@pytest.mark.parametrize("name", list(PLANNERS))
def test_every_planner_produces_safe_schedule(name):
    sc = generate_scenario(4, 10, "busy", "high")
    res = run_scenario(sc, PLANNERS[name](), CFG)
    m = res.metrics
    assert m["n"] == 10
    assert m["runway_violations"] == 0
    assert m["los_conflicts"] == 0
    assert sorted(res.final.order) == sorted(a.callsign for a in sc.aircraft)


def test_frozen_aircraft_never_move_when_replanning():
    sc = generate_scenario(5, 15, "busy", "high")
    res = run_scenario(sc, DynamicPlanner(), CFG)
    for prev, cur in zip(res.revisions, res.revisions[1:]):
        ctx = build_context(cur.time_s, cur.knowledge, prev.schedule, CFG,
                            unfreeze={e.callsign for e in cur.events})
        for s in ctx.frozen:
            assert cur.schedule.times[s.callsign] == pytest.approx(s.time)


def test_static_keeps_its_initial_order():
    sc = generate_scenario(6, 10, "busy", "high")
    res = run_scenario(sc, StaticPlanner(), CFG)
    initial = res.revisions[0].schedule.order
    assert res.final.order == initial


def test_no_delay_means_static_equals_dynamic():
    sc = generate_scenario(7, 10, "busy", "none")
    s = run_scenario(sc, StaticPlanner(), CFG).final.times
    d = run_scenario(sc, DynamicPlanner(), CFG).final.times
    assert s == d


def test_runway_violation_counter():
    acs = {"A": Aircraft("A", "H", 0, 0, 280, 180, 900), "B": Aircraft("B", "L", 0, 0, 280, 180, 900)}
    assert runway_violations({"A": 0.0, "B": 100.0}, acs, CFG) == 1
    assert runway_violations({"A": 0.0, "B": 200.0}, acs, CFG) == 0


def test_explanations_mention_delayed_aircraft():
    sc = generate_scenario(3, 10, "busy", "high")
    res = run_scenario(sc, DynamicPlanner(), CFG)
    for rev in res.revisions[1:]:
        text = " ".join(rev.explanations)
        for ev in rev.events:
            assert ev.callsign in text
