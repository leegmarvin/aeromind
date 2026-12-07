"""Run every experiment in the report and write tables and figures.

    python experiments/run_experiments.py              # full run (360 scenarios)
    python experiments/run_experiments.py --seeds 3    # quick check

Experiments
-----------
E1  Main comparison. 3 sizes (5/10/15 aircraft) x 2 traffic levels x 3 delay
    levels x N seeds. FCFS, Static, Dynamic and Robust each run on exactly the
    same scenarios with the same separation rules and conflict repair.
E2  Search validation. On delay-free scheduling problems (no conflict repair)
    the beam search is compared with the exact search to measure the
    optimality gap and run time for several beam widths.

Outputs go to ``results/`` (CSV + summary.md) and ``figures/`` (PNG).
"""

from __future__ import annotations

import argparse
import csv
import os
import random
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from aeromind.config import SimConfig  # noqa: E402
from aeromind.planners import PLANNERS  # noqa: E402
from aeromind.scenario import generate_scenario  # noqa: E402
from aeromind.scheduling import (Request, SeparationModel, beam_search,  # noqa: E402
                                 exact_search, fcfs)
from aeromind.simulation import predict_unmanaged_conflicts, run_scenario  # noqa: E402

SIZES = (5, 10, 15)
TRAFFIC = ("light", "busy")
DELAYS = ("none", "low", "high")
METHODS = tuple(PLANNERS)
METRICS = ("feasible", "window_violations", "runway_violations", "los_conflicts", "avg_delay_s",
           "max_delay_s", "total_delay_s", "holding_s", "speed_adjust_s", "position_shifts",
           "sequence_changes", "conflicts_repaired", "compute_ms")


# ------------------------------------------------------------------ E1
def run_one(job: tuple[int, int, str, str]) -> list[dict]:
    seed, n, traffic, delay = job
    cfg = SimConfig()
    sc = generate_scenario(seed, n, traffic, delay, cfg)
    unmanaged = len(predict_unmanaged_conflicts(sc.aircraft, cfg))
    rows = []
    for name, cls in PLANNERS.items():
        res = run_scenario(sc, cls(), cfg, explain=False)
        row = {"scenario": sc.name, "seed": seed, "n": n, "traffic": traffic, "delay": delay,
               "events": len(sc.events), "unmanaged_conflicts": unmanaged, "method": name}
        row.update({k: res.metrics[k] for k in METRICS})
        rows.append(row)
    return rows


# ------------------------------------------------------------------ E2
def validation_problem(seed: int, n: int, cfg: SimConfig) -> list[Request]:
    sc = generate_scenario(seed, n, "busy", "none", cfg)
    return [Request(a.callsign, a.category, a.eta_s(cfg), a.earliest_s(cfg), a.latest_s(cfg))
            for a in sc.aircraft]


def run_validation(job: tuple[int, int]) -> list[dict]:
    seed, n = job
    cfg = SimConfig()
    reqs = validation_problem(seed, n, cfg)
    sep = SeparationModel(cfg)
    t0 = time.perf_counter()
    opt = exact_search(reqs, sep, cfg)
    exact_ms = 1000 * (time.perf_counter() - t0)
    rows = [{"seed": seed, "n": n, "method": "exact", "width": "", "shift_limit": "",
             "cost": opt.cost, "gap_pct": 0.0, "optimal": 1, "ms": exact_ms}]

    def add(method, width, shift, sched, ms):
        gap = 100 * (sched.cost - opt.cost) / opt.cost if opt.cost > 1e-9 else 0.0
        rows.append({"seed": seed, "n": n, "method": method, "width": width, "shift_limit": shift,
                     "cost": sched.cost, "gap_pct": gap, "optimal": int(sched.cost <= opt.cost + 1e-6),
                     "ms": ms})

    t0 = time.perf_counter()
    add("FCFS", "", "", fcfs(reqs, sep, cfg), 1000 * (time.perf_counter() - t0))
    for shift in (cfg.position_shift_limit, None):
        for width in (1, 5, 10, 40, 100):
            t0 = time.perf_counter()
            sched = beam_search(reqs, sep, cfg, width=width, shift_limit=shift)[0]
            add("beam", width, "none" if shift is None else shift, sched, 1000 * (time.perf_counter() - t0))
    return rows


# ------------------------------------------------------------------ analysis helpers
def mean(xs):
    return statistics.fmean(xs) if xs else float("nan")


def bootstrap_ci(xs, reps=2000, seed=0):
    rng = random.Random(seed)
    n = len(xs)
    means = sorted(statistics.fmean(rng.choices(xs, k=n)) for _ in range(reps))
    return means[int(0.025 * reps)], means[int(0.975 * reps)]


def group(rows, *keys):
    out: dict = {}
    for r in rows:
        out.setdefault(tuple(r[k] for k in keys), []).append(r)
    return out


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def read_csv(path):
    """Load a results CSV, turning numeric strings back into numbers."""
    def convert(v):
        for cast in (int, float):
            try:
                return cast(v)
            except ValueError:
                pass
        return v
    with open(path, newline="", encoding="utf-8") as f:
        return [{k: convert(v) for k, v in row.items()} for row in csv.DictReader(f)]


def md_table(header, rows):
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]
    return "\n".join(lines)


def summarise(rows, vrows, out_dir):
    md = ["# AeroMind experiment results", "",
          f"{len(rows) // len(METHODS)} scenarios x {len(METHODS)} methods. "
          "All values are from the simulator; they are not evidence of real-world safety.", ""]

    md += ["## Measures promised in the proposal and where they are reported", "",
           md_table(["proposal measure", "reported in"], [
               ["separation violations", "runway viol. + LoS columns (overall and by traffic level)"],
               ["% scenarios with feasible schedules", "feasible column; feasibility by delay level"],
               ["average arrival delay", "avg delay columns; tables by traffic, size, delay level"],
               ["worst-case arrival delay", "mean of per-scenario max, and single worst over all scenarios"],
               ["amount of adjustment", "holding, speed adj., position shifts columns"],
               ["computation time", "compute mean and p95 columns; figure f4 by size"],
               ["results by traffic level", "'All measures by traffic level' table"],
               ["improvement from replanning", "paired Static - Dynamic comparison; figure f3"],
           ]), ""]

    # Overall table
    md += ["## E1 Overall (all scenarios)", ""]
    table = []
    by_m = group(rows, "method")
    for m in METHODS:
        rs = by_m[(m,)]
        table.append([
            m, f"{100 * mean([r['feasible'] for r in rs]):.1f}%",
            sum(r["runway_violations"] for r in rs), sum(r["los_conflicts"] for r in rs),
            sum(r["window_violations"] for r in rs),
            f"{mean([r['avg_delay_s'] for r in rs]):.1f}", f"{mean([r['max_delay_s'] for r in rs]):.1f}",
            f"{max(r['max_delay_s'] for r in rs):.0f}",
            f"{mean([r['holding_s'] for r in rs]):.0f}", f"{mean([r['speed_adjust_s'] for r in rs]):.0f}",
            f"{mean([r['position_shifts'] for r in rs]):.1f}",
            f"{mean([r['compute_ms'] for r in rs]):.0f}",
            f"{sorted(r['compute_ms'] for r in rs)[int(0.95 * len(rs)) - 1]:.0f}",
        ])
    md.append(md_table(["method", "feasible", "runway viol.", "LoS", "holding-limit viol.",
                        "avg delay (s)", "max delay, mean (s)", "max delay, worst (s)", "holding (s)",
                        "speed adj. (s)", "position shifts", "compute mean (ms)", "compute p95 (ms)"], table))

    md += ["", "## E1 All measures by traffic level", "",
           "Per-scenario means unless stated. Separation = runway violations + losses of separation.", ""]
    table = []
    for tr in TRAFFIC:
        g = group([r for r in rows if r["traffic"] == tr], "method")
        for m in METHODS:
            rs = g[(m,)]
            table.append([
                tr, m, len(rs), sum(r["runway_violations"] + r["los_conflicts"] for r in rs),
                f"{100 * mean([r['feasible'] for r in rs]):.1f}%",
                f"{mean([r['avg_delay_s'] for r in rs]):.1f}", f"{mean([r['max_delay_s'] for r in rs]):.1f}",
                f"{max(r['max_delay_s'] for r in rs):.0f}",
                f"{mean([r['holding_s'] for r in rs]):.0f}", f"{mean([r['speed_adjust_s'] for r in rs]):.0f}",
                f"{mean([r['position_shifts'] for r in rs]):.1f}", f"{mean([r['compute_ms'] for r in rs]):.0f}",
            ])
    md.append(md_table(["traffic", "method", "scenarios", "separation viol.", "feasible", "avg delay (s)",
                        "max delay, mean (s)", "max delay, worst (s)", "holding (s)", "speed adj. (s)",
                        "position shifts", "compute mean (ms)"], table))

    # Avg delay by size x traffic
    md += ["", "## E1 Average delay (s) by traffic level and size", ""]
    table = []
    for tr in TRAFFIC:
        for n in SIZES:
            g = group([r for r in rows if r["traffic"] == tr and r["n"] == n], "method")
            table.append([tr, n] + [f"{mean([r['avg_delay_s'] for r in g[(m,)]]):.1f}" for m in METHODS])
    md.append(md_table(["traffic", "n"] + list(METHODS), table))

    # By delay level
    md += ["", "## E1 Average delay (s) by delay level (busy traffic)", ""]
    table = []
    for d in DELAYS:
        g = group([r for r in rows if r["delay"] == d and r["traffic"] == "busy"], "method")
        table.append([d] + [f"{mean([r['avg_delay_s'] for r in g[(m,)]]):.1f}" for m in METHODS])
    md.append(md_table(["delay level"] + list(METHODS), table))

    # Feasibility by delay level
    md += ["", "## E1 Feasible scenarios (%) by delay level (all traffic)", ""]
    table = []
    for d in DELAYS:
        g = group([r for r in rows if r["delay"] == d], "method")
        table.append([d] + [f"{100 * mean([r['feasible'] for r in g[(m,)]]):.1f}" for m in METHODS])
    md.append(md_table(["delay level"] + list(METHODS), table))

    # Paired comparisons
    md += ["", "## E1 Paired differences in average delay (s), scenarios with delays", "",
           "Positive = the second method has lower delay. 95% bootstrap CI.", ""]
    with_delay = [r for r in rows if r["events"] > 0]
    sc_rows = group(with_delay, "scenario")
    table = []
    for a, b in (("FCFS", "Dynamic"), ("Static", "Dynamic"), ("FCFS", "Static"), ("Dynamic", "Robust")):
        diffs, wins, losses = [], 0, 0
        for rs in sc_rows.values():
            ma = next(r for r in rs if r["method"] == a)["avg_delay_s"]
            mb = next(r for r in rs if r["method"] == b)["avg_delay_s"]
            diffs.append(ma - mb)
            wins += mb < ma - 0.5
            losses += mb > ma + 0.5
        lo, hi = bootstrap_ci(diffs)
        table.append([f"{a} - {b}", len(diffs), f"{mean(diffs):.1f}", f"[{lo:.1f}, {hi:.1f}]",
                      wins, losses, len(diffs) - wins - losses])
    md.append(md_table(["comparison", "scenarios", "mean diff", "95% CI", f"second better",
                        "second worse", "tie"], table))

    # Conflict prediction
    md += ["", "## E1 Conflict prediction", ""]
    table = []
    for tr in TRAFFIC:
        for n in SIZES:
            g = group([r for r in rows if r["traffic"] == tr and r["n"] == n and r["method"] == "Dynamic"],
                      "method")[("Dynamic",)]
            table.append([tr, n, f"{mean([r['unmanaged_conflicts'] for r in g]):.1f}",
                          f"{mean([r['conflicts_repaired'] for r in g]):.1f}",
                          sum(r["los_conflicts"] for r in g)])
    md.append(md_table(["traffic", "n", "predicted conflicts if unmanaged",
                        "repairs made by Dynamic", "residual LoS (Dynamic)"], table))

    # Validation
    md += ["", "## E2 Beam search vs exact search (busy, no delays, no conflict repair)", ""]
    table = []
    for n in sorted({r["n"] for r in vrows}):
        for key, label in ((("exact", "", ""), "exact"), (("FCFS", "", ""), "FCFS")):
            rs = [r for r in vrows if r["n"] == n and (r["method"], r["width"], r["shift_limit"]) == key]
            table.append([n, label, "", "", f"{mean([r['gap_pct'] for r in rs]):.2f}",
                          f"{100 * mean([r['optimal'] for r in rs]):.0f}%", f"{mean([r['ms'] for r in rs]):.1f}"])
        for shift in sorted({str(r["shift_limit"]) for r in vrows if r["method"] == "beam"}):
            for w in sorted({r["width"] for r in vrows if r["method"] == "beam"}):
                rs = [r for r in vrows if r["n"] == n and r["method"] == "beam" and r["width"] == w
                      and str(r["shift_limit"]) == shift]
                table.append([n, "beam", w, shift, f"{mean([r['gap_pct'] for r in rs]):.2f}",
                              f"{100 * mean([r['optimal'] for r in rs]):.0f}%",
                              f"{mean([r['ms'] for r in rs]):.1f}"])
    md.append(md_table(["n", "method", "width", "shift limit", "mean gap to optimum (%)",
                        "optimal found", "time (ms)"], table))

    path = os.path.join(out_dir, "summary.md")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    return path


# ------------------------------------------------------------------ figures
def make_figures(rows, vrows, fig_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from aeromind.visualize import INK, METHOD_COLORS, style_axes

    os.makedirs(fig_dir, exist_ok=True)

    def grouped_bars(ax, groups, labels, values_fn):
        k = len(METHODS)
        width = 0.8 / k
        for i, m in enumerate(METHODS):
            xs = [g + (i - (k - 1) / 2) * width for g in range(len(groups))]
            vals = [values_fn(grp, m) for grp in groups]
            bars = ax.bar(xs, vals, width=width * 0.92, color=METHOD_COLORS[m], label=m)
            for b, v in zip(bars, vals):
                ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.0f}", ha="center", va="bottom",
                        fontsize=6.5, color=INK)
        ax.set_xticks(range(len(groups)), labels)
        style_axes(ax)
        ax.legend(fontsize=8, frameon=False, ncol=len(METHODS), loc="upper left")

    # F1 delay by traffic and size
    fig, ax = plt.subplots(figsize=(10, 4))
    groups = [(tr, n) for tr in TRAFFIC for n in SIZES]
    grouped_bars(ax, groups, [f"{tr}\n{n} aircraft" for tr, n in groups],
                 lambda g, m: mean([r["avg_delay_s"] for r in rows
                                    if (r["traffic"], r["n"], r["method"]) == (g[0], g[1], m)]))
    ax.set_ylabel("average delay per aircraft (s)", fontsize=8)
    ax.set_title("Average delay by traffic level and size (all delay levels)", fontsize=10, loc="left")
    fig.savefig(os.path.join(fig_dir, "f1_delay_by_traffic.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)

    # F2 delay by delay level (busy)
    fig, ax = plt.subplots(figsize=(8, 4))
    grouped_bars(ax, list(DELAYS), [f"{d} delays" for d in DELAYS],
                 lambda d, m: mean([r["avg_delay_s"] for r in rows
                                    if (r["delay"], r["traffic"], r["method"]) == (d, "busy", m)]))
    ax.set_ylabel("average delay per aircraft (s)", fontsize=8)
    ax.set_title("Busy traffic: average delay as unexpected delays increase", fontsize=10, loc="left")
    fig.savefig(os.path.join(fig_dir, "f2_delay_by_uncertainty.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)

    # F3 replanning gain per scenario (Static - Dynamic)
    with_delay = group([r for r in rows if r["events"] > 0], "scenario")
    diffs = sorted(next(r for r in rs if r["method"] == "Static")["avg_delay_s"]
                   - next(r for r in rs if r["method"] == "Dynamic")["avg_delay_s"]
                   for rs in with_delay.values())
    fig, ax = plt.subplots(figsize=(8, 3.5))
    ax.hist(diffs, bins=40, color=METHOD_COLORS["Dynamic"], edgecolor="white", linewidth=1)
    ax.axvline(0, color=INK, linewidth=1)
    ax.set_xlabel("Static avg delay - Dynamic avg delay (s); > 0 means replanning helped", fontsize=8)
    ax.set_ylabel("scenarios", fontsize=8)
    ax.set_title(f"Gain from replanning on {len(diffs)} scenarios with delays", fontsize=10, loc="left")
    style_axes(ax)
    fig.savefig(os.path.join(fig_dir, "f3_replanning_gain.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)

    # F4 compute time by size
    fig, ax = plt.subplots(figsize=(7, 3.5))
    for m in METHODS:
        ys = [mean([r["compute_ms"] for r in rows if r["n"] == n and r["method"] == m]) for n in SIZES]
        ax.plot(SIZES, ys, marker="o", linewidth=2, markersize=8, color=METHOD_COLORS[m], label=m)
        ax.text(SIZES[-1] + 0.3, ys[-1], m, fontsize=8, color=INK, va="center")
    ax.set_yscale("log")
    ax.set_xticks(SIZES)
    ax.set_xlabel("aircraft per scenario", fontsize=8)
    ax.set_ylabel("total planning time per scenario (ms, log)", fontsize=8)
    ax.set_title("Computation time (includes all replans and conflict repairs)", fontsize=10, loc="left")
    ax.legend(fontsize=8, frameon=False)
    style_axes(ax)
    fig.savefig(os.path.join(fig_dir, "f4_compute_time.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)

    # F5 beam width vs gap (with CPS)
    beam = [r for r in vrows if r["method"] == "beam" and str(r["shift_limit"]) != "none"]
    widths = sorted({r["width"] for r in beam})
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.5))
    palette = ["#257de0", "#f47230", "#00b894"]
    for color, n in zip(palette, sorted({r["n"] for r in vrows})):
        gaps = [mean([r["gap_pct"] for r in beam if r["n"] == n and r["width"] == w]) for w in widths]
        ms = [mean([r["ms"] for r in beam if r["n"] == n and r["width"] == w]) for w in widths]
        axes[0].plot(widths, gaps, marker="o", linewidth=2, color=color, label=f"{n} aircraft")
        axes[1].plot(widths, ms, marker="o", linewidth=2, color=color, label=f"{n} aircraft")
    for ax, lab in zip(axes, ("mean gap to exact optimum (%)", "time (ms)")):
        ax.set_xscale("log")
        ax.set_xlabel("beam width", fontsize=8)
        ax.set_ylabel(lab, fontsize=8)
        ax.legend(fontsize=8, frameon=False)
        style_axes(ax)
    axes[0].set_title("Beam search quality vs width", fontsize=10, loc="left")
    axes[1].set_title("Beam search time vs width", fontsize=10, loc="left")
    fig.savefig(os.path.join(fig_dir, "f5_beam_width.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20, help="seeds per cell (20 -> 360 scenarios)")
    ap.add_argument("--val-seeds", type=int, default=50, help="seeds per size for E2")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", default="results")
    ap.add_argument("--figures", default="figures")
    ap.add_argument("--summary-only", action="store_true",
                    help="rebuild summary.md and figures from the existing CSVs without rerunning")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    if args.summary_only:
        rows = read_csv(os.path.join(args.out, "runs.csv"))
        vrows = read_csv(os.path.join(args.out, "beam_validation.csv"))
        path = summarise(rows, vrows, args.out)
        make_figures(rows, vrows, args.figures)
        print(f"Rebuilt {path} and figures from existing CSVs")
        return

    jobs = [(s, n, tr, d) for n in SIZES for tr in TRAFFIC for d in DELAYS for s in range(args.seeds)]
    vjobs = [(s, n) for n in (6, 8, 10) for s in range(args.val_seeds)]
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = [r for rs in pool.map(run_one, jobs, chunksize=2) for r in rs]
        print(f"E1: {len(jobs)} scenarios done in {time.time() - t0:.0f}s")
        vrows = [r for rs in pool.map(run_validation, vjobs, chunksize=2) for r in rs]
        print(f"E2: {len(vjobs)} problems done in {time.time() - t0:.0f}s")

    write_csv(os.path.join(args.out, "runs.csv"), rows)
    write_csv(os.path.join(args.out, "beam_validation.csv"), vrows)
    path = summarise(rows, vrows, args.out)
    make_figures(rows, vrows, args.figures)
    print(f"Wrote {path}, CSVs and figures in {args.figures}/")


if __name__ == "__main__":
    main()
