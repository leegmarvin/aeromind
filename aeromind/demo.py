"""Live demonstration of AeroMind in four stages.

Usage (from the repository root):

    python -m aeromind.demo                     # default: 10 busy aircraft, seed 0
    python -m aeromind.demo --seed 5 --n 12     # other traffic
    python -m aeromind.demo --delay-aircraft ACA206 --delay-s 300
    python -m aeromind.demo --animate           # animated replay of Dynamic AeroMind

Stages:
  1. Generate traffic and predict conflicts if nobody intervenes.
  2. Show the beam-search schedule, with the reason for every landing time.
  3. Introduce one unexpected delay and show how AeroMind replans, and why.
  4. Compare the revised schedule with first-come-first-served (FCFS).

Static and Robust AeroMind are supporting experiments; their results are in
results/summary.md (produced by experiments/run_experiments.py).
"""

from __future__ import annotations

import argparse
import os

from .config import SimConfig
from .explain import fmt_time
from .metrics import evaluate_landings
from .planners import DynamicPlanner, FCFSPlanner
from .scenario import DelayEvent, Scenario, generate_scenario
from .simulation import predict_unmanaged_conflicts, run_scenario, unmanaged_landings

REVEAL_AT_S = 60.0  # when the delay is reported


def stage(number: int, title: str) -> None:
    print("\n" + "=" * 78 + f"\nSTAGE {number}. {title}\n" + "=" * 78)


def pick_delayed_aircraft(sc: Scenario, order: list[str], cfg: SimConfig) -> str:
    """An aircraft early in the sequence (so many others are affected) that is
    still far enough out to be delayed at REVEAL_AT_S."""
    by_id = {a.callsign: a for a in sc.aircraft}
    for cs in order[1:]:
        if by_id[cs].hold_arrival_s(cfg) - 120.0 > REVEAL_AT_S:
            return cs
    raise SystemExit("No aircraft can be delayed in this scenario; try another --seed.")


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n", type=int, default=10, help="number of aircraft")
    ap.add_argument("--traffic", choices=["light", "busy"], default="busy")
    ap.add_argument("--delay-aircraft", default=None, help="callsign to delay (default: chosen automatically)")
    ap.add_argument("--delay-s", type=float, default=300.0, help="size of the unexpected delay (s)")
    ap.add_argument("--animate", action="store_true", help="open an animated replay window")
    ap.add_argument("--save-gif", default=None, help="save the replay as a GIF")
    ap.add_argument("--figures", default="figures", help="folder for the static figures")
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args(argv)

    cfg = SimConfig()
    traffic = generate_scenario(args.seed, args.n, args.traffic, "none", cfg)

    # ---------------------------------------------------------------- 1
    stage(1, f"Generate traffic  ({args.n} aircraft, {args.traffic}, seed {args.seed})")
    print("Simulation only: separation values are assumptions, not real ATC standards.\n")
    print(f"{'callsign':<9}{'category':<10}{'ETA':>9}")
    for ac in sorted(traffic.aircraft, key=lambda a: a.eta_s(cfg)):
        print(f"{ac.callsign:<9}{ {'H': 'Heavy', 'M': 'Medium', 'L': 'Light'}[ac.category]:<10}"
              f"{fmt_time(ac.eta_s(cfg)):>9}")
    conflicts = predict_unmanaged_conflicts(traffic.aircraft, cfg)
    base = evaluate_landings(unmanaged_landings(traffic.aircraft, cfg), traffic.aircraft, cfg)
    print(f"\nIf every aircraft lands at its ETA: {base['runway_violations']} runway separation "
          f"violations and {len(conflicts)} predicted losses of {cfg.min_horizontal_sep_nm:.0f} NM separation.")

    # ---------------------------------------------------------------- 2
    stage(2, "Beam-search schedule")
    plan = run_scenario(traffic, DynamicPlanner(), cfg)
    initial = plan.revisions[0]
    print(f"Order: {' > '.join(initial.schedule.order)}\n")
    for line in initial.explanations:
        if not line.startswith("Predicted loss"):
            print("  " + line)
    if initial.repaired:
        print(f"\n  ({len(initial.repaired)} predicted conflict(s) removed by adding spacing and re-searching.)")

    # ---------------------------------------------------------------- 3
    delayed = args.delay_aircraft or pick_delayed_aircraft(traffic, initial.schedule.order, cfg)
    if delayed not in {a.callsign for a in traffic.aircraft}:
        raise SystemExit(f"Unknown callsign {delayed}.")
    event = DelayEvent(REVEAL_AT_S, delayed, args.delay_s)
    scenario = Scenario(traffic.seed, traffic.n_aircraft, traffic.traffic, "demo", traffic.aircraft, [event])

    stage(3, f"Unexpected delay: at {fmt_time(REVEAL_AT_S)} {delayed} reports +{args.delay_s:.0f}s")
    dynamic = run_scenario(scenario, DynamicPlanner(), cfg)
    revision = dynamic.revisions[-1]
    print(f"Old order: {' > '.join(initial.schedule.order)}")
    print(f"New order: {' > '.join(revision.schedule.order)}\n")
    for line in revision.explanations:
        if not line.startswith("Predicted loss"):
            print("  - " + line)
    if revision.repaired:
        print(f"  - Conflict check: {len(revision.repaired)} predicted loss(es) of separation in the new "
              f"order removed by adding spacing and re-searching.")

    # ---------------------------------------------------------------- 4
    stage(4, "Revised AeroMind schedule vs FCFS (same traffic, same delay)")
    fcfs = run_scenario(scenario, FCFSPlanner(), cfg)
    results = {"FCFS": fcfs, "AeroMind": dynamic}
    rows = [
        ("Separation violations (runway + 3 NM)", lambda m: f"{m['runway_violations'] + m['los_conflicts']:.0f}"),
        ("Feasible (all limits met)", lambda m: "yes" if m["feasible"] else "no"),
        ("Average delay per aircraft", lambda m: f"{m['avg_delay_s']:.0f}s"),
        ("Worst-case delay", lambda m: f"{m['max_delay_s']:.0f}s"),
        ("Total holding", lambda m: f"{m['holding_s']:.0f}s"),
        ("Total speed adjustment", lambda m: f"{m['speed_adjust_s']:.0f}s"),
        ("Positions moved vs ETA order", lambda m: f"{m['position_shifts']:.0f}"),
        ("Computation time", lambda m: f"{m['compute_ms']:.0f}ms"),
    ]
    print(f"{'':<40}{'FCFS':>10}{'AeroMind':>12}")
    for label, fmt in rows:
        print(f"{label:<40}{fmt(fcfs.metrics):>10}{fmt(dynamic.metrics):>12}")
    saved = fcfs.metrics["total_delay_s"] - dynamic.metrics["total_delay_s"]
    print(f"\nAeroMind saves {saved:.0f}s of total delay on this scenario.")
    print("This is one scenario. Averages over 360 scenarios, including the Static and Robust")
    print("variants, are in results/summary.md.")

    if args.no_plots and not args.animate and not args.save_gif:
        return
    import matplotlib
    if not args.animate:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .visualize import animate_run, plot_airspace, plot_runway_timeline

    if not args.no_plots:
        os.makedirs(args.figures, exist_ok=True)
        t_show = conflicts[0].time_s if conflicts else min(a.eta_s(cfg) for a in traffic.aircraft)
        ax = plot_airspace(traffic.aircraft, unmanaged_landings(traffic.aircraft, cfg), t_show, cfg, conflicts,
                           title=f"Stage 1: {len(conflicts)} predicted conflicts if unmanaged")
        p1 = os.path.join(args.figures, "demo_stage1_conflicts.png")
        ax.figure.savefig(p1, dpi=150, bbox_inches="tight")
        ax = plot_runway_timeline(results, cfg)
        ax.set_title(f"Stage 4: landing times after the {delayed} delay", fontsize=10, loc="left")
        p4 = os.path.join(args.figures, "demo_stage4_timeline.png")
        ax.figure.savefig(p4, dpi=150, bbox_inches="tight")
        print(f"\nSaved {p1} and {p4}")

    if args.animate or args.save_gif:
        fig, anim = animate_run(dynamic, cfg, save_path=args.save_gif)
        if args.save_gif:
            print(f"Saved {args.save_gif}")
        if args.animate:
            plt.show()


if __name__ == "__main__":
    main()
