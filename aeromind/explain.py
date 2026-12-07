"""Plain-language explanations of scheduling decisions.

The scheduler records *why* every landing time was chosen (``Slot.reason`` and
``Slot.binding_leader``). This module turns those records, and the difference
between two consecutive plans, into short sentences for the controller.
"""

from __future__ import annotations

from typing import Sequence

from .config import SimConfig
from .scheduling import Request, Schedule, SeparationModel, Slot
from .scenario import DelayEvent
from .trajectory import Conflict


def fmt_time(t: float) -> str:
    """Format seconds since scenario start as ``T+mm:ss``."""
    sign = "-" if t < 0 else "+"
    t = abs(int(round(t)))
    return f"T{sign}{t // 60:02d}:{t % 60:02d}"


def explain_slot(slot: Slot, req: Request, sep: SeparationModel,
                 leader_category: str | None = None) -> str:
    cs, t = slot.callsign, slot.time
    if slot.reason == "frozen":
        return f"{cs} is already on final approach; its landing at {fmt_time(t)} is fixed."
    if slot.reason == "eta":
        return f"{cs} lands at its ETA {fmt_time(t)}; nothing ahead constrains it."
    if slot.reason == "earliest":
        return f"{cs} lands at {fmt_time(t)}, the earliest it can make from the hold."
    if slot.reason == "expedite":
        return (f"{cs} is expedited {req.eta - t:.0f}s (faster approach) to land at "
                f"{fmt_time(t)} and open space for the aircraft behind it.")
    # separation-limited
    leader = slot.binding_leader or "?"
    leader_cat = leader_category or "?"
    extra = sep.extra_s.get(frozenset((leader, cs)), 0.0)
    wait = t - req.eta
    timing = f"{wait:.0f}s after its ETA" if wait > 0.5 else f"{-wait:.0f}s before its ETA"
    text = (f"{cs} lands at {fmt_time(t)} ({timing}): it must keep "
            f"{slot.required_gap_s:.0f}s behind {leader} ({leader_cat}->{slot.category} wake separation")
    if extra > 0:
        text += f" + {extra:.0f}s conflict buffer"
    return text + ")."


def explain_plan(schedule: Schedule, requests: Sequence[Request], sep: SeparationModel) -> list[str]:
    req_by_id = {r.callsign: r for r in requests}
    category = {s.callsign: s.category for s in schedule.slots}
    lines = []
    for i, s in enumerate(schedule.slots, 1):
        if s.callsign in req_by_id:
            leader_cat = category.get(s.binding_leader) if s.binding_leader else None
            lines.append(f"#{i:<2} {explain_slot(s, req_by_id[s.callsign], sep, leader_cat)}")
    return lines


def explain_repairs(conflicts: Sequence[Conflict], cfg: SimConfig) -> list[str]:
    return [
        f"Predicted loss of separation: {c.first} and {c.second} would be "
        f"{c.min_distance_nm:.1f} NM apart (< {cfg.min_horizontal_sep_nm:.0f} NM) at "
        f"{fmt_time(c.time_s)} near ({c.location[0]:.0f}, {c.location[1]:.0f}) NM; "
        f"added {cfg.conflict_repair_buffer_s:.0f}s spacing between them and replanned."
        for c in conflicts
    ]


def explain_revision(old: Schedule, new: Schedule, events: Sequence[DelayEvent],
                     requests: Sequence[Request], sep: SeparationModel,
                     keep_order: Schedule | None = None,
                     repairs: Sequence[Conflict] = ()) -> list[str]:
    """Explain how ``new`` differs from ``old`` after ``events``.

    ``keep_order`` is the best schedule that keeps the old landing order
    (what the Static planner would do); it shows what replanning gained.
    """
    req_by_id = {r.callsign: r for r in requests}
    delayed = {e.callsign for e in events}
    lines = [
        f"{e.callsign} reports a {e.delay_s:.0f}s delay "
        f"(new ETA {fmt_time(req_by_id[e.callsign].eta) if e.callsign in req_by_id else '?'})."
        for e in events
    ]
    lines += explain_repairs(repairs, sep.cfg)

    open_ids = [cs for cs in new.order if cs in req_by_id]
    old_open = [cs for cs in old.order if cs in req_by_id]
    old_pos = {cs: i for i, cs in enumerate(old_open)}
    new_pos = {cs: i for i, cs in enumerate(open_ids)}
    old_t, new_t = old.times, new.times

    for cs in open_ids:
        shift = old_pos[cs] - new_pos[cs]
        dt = new_t[cs] - old_t[cs]
        if shift > 0:
            passed = [o for o in old_open if old_pos[o] < old_pos[cs] and new_pos[o] > new_pos[cs]]
            lines.append(f"{cs} moves UP {shift} place(s), ahead of {', '.join(passed)}: "
                         f"lands {_signed(dt)} vs. the previous plan.")
        elif shift < 0:
            why = ("its own ETA slipped" if cs in delayed
                   else "letting earlier-ready traffic go first reduces total waiting")
            lines.append(f"{cs} moves BACK {-shift} place(s) because {why}; "
                         f"lands {_signed(dt)} vs. the previous plan.")
        elif abs(dt) >= 5:
            slot = new.slot(cs)
            if slot.reason == "separation":
                cause = f"it must keep {slot.required_gap_s:.0f}s behind {slot.binding_leader}"
            elif cs in delayed:
                cause = "its own ETA slipped"
            elif slot.reason == "expedite":
                cause = "it is now sped up to open space behind it"
            elif slot.reason in ("eta", "earliest"):
                cause = "it no longer needs to speed up or wait"
            else:
                cause = "the traffic ahead changed"
            lines.append(f"{cs} keeps its place but is re-timed {_signed(dt)} because {cause}.")

    if old_open == open_ids:
        lines.append("Landing order unchanged.")
    if keep_order is not None and keep_order.order != new.order:
        saved = total_delay(keep_order, req_by_id) - total_delay(new, req_by_id)
        late = sum(1 for s in keep_order.slots
                   if s.callsign in req_by_id and s.time > req_by_id[s.callsign].latest + 1e-6)
        msg = f"Compared with keeping the old order: {saved:.0f}s less total delay"
        if late:
            msg += f", and {late} aircraft would have exceeded its holding limit"
        lines.append(msg + ".")
    return lines


def total_delay(schedule: Schedule, req_by_id: dict[str, Request]) -> float:
    return sum(max(0.0, s.time - req_by_id[s.callsign].eta)
               for s in schedule.slots if s.callsign in req_by_id)


def _signed(dt: float) -> str:
    if abs(dt) < 0.5:
        return "at the same time"
    return f"{abs(dt):.0f}s {'later' if dt > 0 else 'earlier'}"
