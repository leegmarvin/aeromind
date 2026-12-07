"""2D display of the approach area, predicted conflicts and the landing order.

* ``plot_airspace``      static picture at one moment (positions + conflicts)
* ``plot_runway_timeline`` landing times of every method side by side
* ``animate_run``        animated replay of one run, with the live landing
                         sequence and the planner's explanations
"""

from __future__ import annotations

import math
from typing import Sequence

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Arc

from .config import SimConfig
from .explain import fmt_time
from .models import Aircraft, faf_point
from .simulation import RunResult
from .trajectory import Conflict, build_profile, position

# Validated categorical palette (fixed order, see README "Figures").
METHOD_COLORS = {"FCFS": "#257de0", "Static": "#f47230", "Dynamic": "#00b894", "Robust": "#f2a600"}
CATEGORY_COLORS = {"H": "#257de0", "M": "#f47230", "L": "#00b894"}
CATEGORY_MARKERS = {"H": "s", "M": "o", "L": "^"}   # second encoding, not colour alone
CONFLICT_COLOR = "#dc3c3d"
INK, INK_SOFT, GRID = "#1f1f1f", "#6b6b6b", "#d9d9d9"


def style_axes(ax) -> None:
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=INK_SOFT, labelsize=8)
    ax.grid(color=GRID, linewidth=0.6, alpha=0.7)
    ax.set_axisbelow(True)


def draw_airspace(ax, cfg: SimConfig) -> None:
    """Runway, final approach, FAF, hold ring and entry ring."""
    sector = cfg.arrival_sector_deg
    for radius, label in ((cfg.entry_radius_nm, "entry"), (cfg.hold_radius_nm, "hold fixes")):
        ax.add_patch(Arc((0, 0), 2 * radius, 2 * radius, theta1=-sector, theta2=sector,
                         color=GRID, linestyle="--", linewidth=1))
        ax.text(radius * math.cos(math.radians(sector)) + 1, radius * math.sin(math.radians(sector)),
                label, fontsize=7, color=INK_SOFT)
    fx, fy = faf_point(cfg)
    ax.plot([0, fx], [0, fy], color=INK_SOFT, linewidth=1)
    ax.plot([0, -1.5], [0, 0], color=INK, linewidth=4, solid_capstyle="butt")
    ax.plot(fx, fy, marker="D", color=INK_SOFT, markersize=5)
    ax.text(fx, fy - 2.5, "FAF", fontsize=7, color=INK_SOFT, ha="center")
    ax.text(-1, -2.5, "RWY", fontsize=7, color=INK, ha="center")
    ax.set_aspect("equal")
    ax.set_xlim(-5, cfg.entry_radius_nm + 5)
    lim = cfg.entry_radius_nm * math.sin(math.radians(sector)) + 5
    ax.set_ylim(-lim, lim)
    ax.set_xlabel("x (NM)", fontsize=8, color=INK_SOFT)
    ax.set_ylabel("y (NM)", fontsize=8, color=INK_SOFT)


def draw_aircraft(ax, aircraft: Sequence[Aircraft], times: dict[str, float], t: float,
                  cfg: SimConfig, label: bool = True) -> list:
    artists = []
    for ac in aircraft:
        if ac.callsign not in times:
            continue
        pos = position(ac, build_profile(ac, times[ac.callsign], cfg), t, cfg)
        if pos is None:
            continue
        (x, y), phase = pos
        artists += ax.plot(x, y, marker=CATEGORY_MARKERS[ac.category], markersize=8,
                           color=CATEGORY_COLORS[ac.category], markeredgecolor="white",
                           markeredgewidth=1.5, linestyle="none")
        if label:
            suffix = " (hold)" if phase == "holding" else ""
            artists.append(ax.text(x + 1, y + 1, ac.callsign + suffix, fontsize=7, color=INK))
    return artists


def draw_conflicts(ax, conflicts: Sequence[Conflict], cfg: SimConfig, listing: bool = True) -> list:
    """Numbered rings at each predicted conflict, plus a numbered list beside the plot."""
    artists = []
    for c in conflicts:
        artists += ax.plot(*c.location, marker="o", markersize=14, markerfacecolor="none",
                           markeredgecolor=CONFLICT_COLOR, markeredgewidth=1.5, linestyle="none")
    if listing and conflicts:
        rows = [f"{fmt_time(c.time_s)} {c.first}/{c.second} {c.min_distance_nm:.1f} NM"
                for c in conflicts]
        artists.append(ax.text(1.02, 1.0, "Predicted conflicts\n" + "\n".join(rows),
                               transform=ax.transAxes, va="top", fontsize=7,
                               family="monospace", color=INK))
    return artists


def plot_airspace(aircraft: Sequence[Aircraft], times: dict[str, float], t: float, cfg: SimConfig,
                  conflicts: Sequence[Conflict] = (), title: str = "", ax=None):
    """Static snapshot. Also draws every terminal route so merges are visible."""
    if ax is None:
        _, ax = plt.subplots(figsize=(10, 7))
    draw_airspace(ax, cfg)
    for ac in aircraft:
        pts = [ac.entry_point(cfg)] + ac.terminal_path(cfg)
        ax.plot(*zip(*pts), color=CATEGORY_COLORS[ac.category], linewidth=0.8, alpha=0.35)
    draw_aircraft(ax, aircraft, times, t, cfg)
    draw_conflicts(ax, conflicts, cfg)
    _category_legend(ax, conflicts=bool(conflicts))
    ax.set_title(title or f"Airspace at {fmt_time(t)}", fontsize=10, color=INK, loc="left")
    return ax


def _category_handles(conflicts: bool = False) -> list:
    handles = [plt.Line2D([], [], marker=CATEGORY_MARKERS[c], color=CATEGORY_COLORS[c], linestyle="none",
                          markersize=7, label={"H": "Heavy", "M": "Medium", "L": "Light"}[c])
               for c in ("H", "M", "L")]
    if conflicts:
        handles.append(plt.Line2D([], [], marker="o", markerfacecolor="none", markeredgecolor=CONFLICT_COLOR,
                                  linestyle="none", markersize=9, label="predicted conflict"))
    return handles


def _category_legend(ax, conflicts: bool = False) -> None:
    ax.legend(handles=_category_handles(conflicts), loc="lower left", fontsize=7, frameon=False)


def plot_runway_timeline(results: dict[str, RunResult], cfg: SimConfig, ax=None):
    """One row per method: when each aircraft lands, against its true ETA."""
    if ax is None:
        _, ax = plt.subplots(figsize=(11, 1.2 + 0.7 * (len(results) + 1)))
    truth = next(iter(results.values())).true_aircraft
    rows = ["True ETA"] + list(results)
    for ac in truth:
        ax.plot(ac.eta_s(cfg) / 60, 0, marker=CATEGORY_MARKERS[ac.category], markersize=8,
                markerfacecolor="white", markeredgecolor=CATEGORY_COLORS[ac.category], linestyle="none")
    for row, (name, res) in enumerate(results.items(), start=1):
        for ac in truth:
            t = res.final.times[ac.callsign]
            ax.plot([ac.eta_s(cfg) / 60, t / 60], [0, row], color=GRID, linewidth=0.6, zorder=0)
            ax.plot(t / 60, row, marker=CATEGORY_MARKERS[ac.category], markersize=8,
                    color=CATEGORY_COLORS[ac.category], markeredgecolor="white", linestyle="none")
        m = res.metrics
        ax.text(1.01, row, f"avg delay {m['avg_delay_s']:.0f}s, max {m['max_delay_s']:.0f}s",
                transform=ax.get_yaxis_transform(), fontsize=8, color=INK, va="center")
    ax.set_yticks(range(len(rows)), rows)
    ax.invert_yaxis()
    ax.set_xlabel("time (minutes from scenario start)", fontsize=8, color=INK_SOFT)
    style_axes(ax)
    ax.legend(handles=_category_handles(), loc="upper center", bbox_to_anchor=(0.5, -0.22),
              ncol=3, fontsize=7, frameon=False)
    return ax


def animate_run(result: RunResult, cfg: SimConfig, step_s: float = 10.0,
                interval_ms: int = 60, save_path: str | None = None):
    """Replay a run. Positions follow the plan that was current at each moment."""
    revisions = result.revisions
    start = min(ac.entry_time_s for ac in result.scenario.aircraft)
    end = max(result.final.times.values()) + 30
    frames = [start + k * step_s for k in range(int((end - start) / step_s) + 1)]

    fig = plt.figure(figsize=(12, 7))
    ax = fig.add_axes([0.05, 0.08, 0.55, 0.85])
    panel = fig.add_axes([0.63, 0.05, 0.35, 0.9])
    panel.axis("off")
    draw_airspace(ax, cfg)
    _category_legend(ax)
    dynamic: list = []

    def current(t: float):
        rev = revisions[0]
        for r in revisions:
            if r.time_s <= t:
                rev = r
        return rev

    def update(t: float):
        for a in dynamic:
            a.remove()
        dynamic.clear()
        rev = current(t)
        aircraft = list(rev.knowledge.values())
        dynamic.extend(draw_aircraft(ax, aircraft, rev.schedule.times, t, cfg))
        ax.set_title(f"{result.method} | {result.scenario.name} | {fmt_time(t)}",
                     fontsize=10, color=INK, loc="left")
        lines = ["LANDING SEQUENCE"]
        upcoming = [s for s in rev.schedule.slots if s.time >= t]
        for s in upcoming[:10]:
            eta = rev.knowledge[s.callsign].eta_s(cfg)
            lines.append(f"  {s.callsign:<7} {s.category}  {fmt_time(s.time)}  ({s.time - eta:+.0f}s)")
        lines.append("")
        lines.append(f"PLAN REVISION @ {fmt_time(rev.time_s)}")
        for text in rev.explanations[:9]:
            lines.append(_wrap(text, 60))
        dynamic.append(panel.text(0, 1, "\n".join(lines), va="top", fontsize=7.5,
                                  family="monospace", color=INK))
        return dynamic

    anim = FuncAnimation(fig, update, frames=frames, interval=interval_ms, blit=False, repeat=False)
    if save_path:
        anim.save(save_path, writer="pillow", fps=max(1, 1000 // interval_ms))
    return fig, anim


def _wrap(text: str, width: int) -> str:
    words, lines, cur = text.split(), [], ""
    for w in words:
        if len(cur) + len(w) + 1 > width:
            lines.append(cur)
            cur = w
        else:
            cur = f"{cur} {w}".strip()
    lines.append(cur)
    return "\n".join(("- " if i == 0 else "  ") + line for i, line in enumerate(lines))
