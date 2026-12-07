# AeroMind — Arrival Scheduling and Predictive Conflict Avoidance

COMP 3106 (Introduction to Artificial Intelligence) project.

AeroMind is a decision-support prototype for a **simulated** airport with one
runway. It predicts conflicts between arriving aircraft, chooses a landing order
and landing times with **beam search**, recommends speed changes or holding, and
**replans** when an aircraft reports an unexpected delay. Every decision comes
with a plain-language explanation.

> **Classroom simulation only.** All separation values, speeds and limits are
> simulation assumptions (see `aeromind/config.py`), not real air traffic
> control standards. Nothing here should be used to direct real aircraft.

## Research question

Can a scheduler that replans after unexpected delays reduce arrival delay while
still respecting the modelled safety constraints, compared with
first-come-first-served (FCFS) and a static AI scheduler that never changes its
order?

## Quick start

Requires Python 3.10+.

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate     macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt

python -m aeromind.demo                      # four-stage demo + figures
python -m aeromind.demo --animate            # animated replay window
python -m aeromind.demo --seed 5 --n 12 --delay-s 200   # other traffic and delay
python -m pytest -q                          # 35 tests
python experiments/run_experiments.py        # all experiments (~ a few minutes)
python experiments/run_experiments.py --summary-only   # rebuild tables from saved CSVs
```

## What the demo shows

`python -m aeromind.demo` runs four stages on one scenario (10 busy aircraft, seed 0 by default):

1. **Generate traffic.** The aircraft, their wake categories and ETAs, and the
   conflicts predicted if every aircraft simply landed at its ETA.
2. **Beam-search schedule.** The landing order, with the reason for every
   landing time, e.g. `it must keep 131s behind AFR255 (M->L wake separation)`.
3. **Unexpected delay.** One aircraft reports a delay (default +300 s at T+01:00).
   AeroMind replans and explains each change, e.g.
   `AFR255 moves BACK 5 place(s) because its own ETA slipped`.
4. **Comparison with FCFS** on the same traffic and delay: separation violations,
   feasibility, average and worst-case delay, holding, speed adjustment,
   position shifts and computation time.

Choose the delay with `--delay-aircraft CALLSIGN --delay-s SECONDS`, and other
traffic with `--seed` and `--n`. The default scenario was picked because it
shows the effect clearly. The 360-scenario averages in `results/summary.md` are
the representative results, and include the Static and Robust variants.

## How it works

### Simulation environment (`models.py`, `scenario.py`, `trajectory.py`)

* Runway threshold at the origin; aircraft land towards −x. A shared final
  approach fix (FAF) sits 8 NM out on the extended centreline.
* Each aircraft enters a 60 NM ring on its own bearing (within ±70° of the
  centreline), flies to its own hold fix at 25 NM, then via the FAF to the runway.
* Delay is absorbed after the hold fix: first by flying up to 10 % slower, then
  by holding. Aircraft can be expedited by flying up to 6 % faster.
* Each aircraft has an endurance limit (`max_hold_s`, shorter for light aircraft):
  landing later than `ETA + max_hold_s` makes the schedule infeasible.
* Scenarios are generated from a seed with 5, 10 or 15 aircraft, **light**
  (mean 150 s between ETAs) or **busy** (75 s, above runway capacity) traffic,
  and **none / low / high** unexpected delays (20 % or 40 % of aircraft, 60–480 s,
  revealed at a random time before the aircraft reaches its hold fix). Traffic
  and delays use separate random streams, so the three delay levels share the
  same traffic for a given seed.

### Constraint model (`scheduling.py`)

A schedule assigns each aircraft a landing time `T_i`.

* **Hard:** `T_i ≥ earliest_i`, and for any `i` landing before `j`,
  `T_j − T_i ≥ S(cat_i, cat_j) + buffer(i, j)`, where `S` is an asymmetric wake
  separation matrix (e.g. Heavy→Light 196 s, Medium→Medium 69 s) and `buffer`
  is extra spacing added by the conflict predictor.
* **Soft:** `T_i ≤ latest_i`, penalised at 20 per second.
* **Objective:** total delay after ETA + 0.5 × total time expedited + lateness penalty.

### AI methods

| Component | Method |
|---|---|
| Sequencing | **Beam search** over partial landing sequences. Each node appends one aircraft at either its nominal or expedited slot. Nodes are ranked by cost so far plus a heuristic estimate of the remaining cost. A node is pruned when another node with the same aircraft placed and the same last aircraft costs no more and lands no later. With conflict buffers present, "no later" must hold for every aircraft, not just the last one. A **constrained position shifting** limit (max 4 places from ETA order) keeps the search small and the plan fair. |
| Validation baseline | **Exact search**: the same search with unlimited width and no shift limit. It is exact *under the slot-timing rule*, where each aircraft lands at its nominal or expedited slot, never in between. The tests compare it with an unpruned brute force over every order and timing choice, with and without random conflict buffers. |
| Conflict prediction | Time-step simulation (5 s) of every pair's 2D terminal trajectory. A loss of separation is a distance below 3 NM. |
| Predict-and-repair | After each plan, predicted conflicts become extra spacing constraints and the planner runs again, until no conflicts remain (at most 25 rounds). Buffers are rebuilt from scratch at every replan, so they always match the current traffic. |
| Replanning | When a delay is reported, aircraft that have already left their hold fix are frozen. Every other aircraft is rescheduled with the updated estimates. |
| Uncertainty (stretch goal) | **Robust** planner: the best orders from the beam search are each re-timed against the nominal future plus 12 sampled futures. The samples only delay aircraft that can still be delayed. The order with the lowest average cost wins. |
| Explanations | The scheduler records why each time was chosen (ETA, expedite, or which leader's separation bound it). `explain.py` turns plan differences into sentences. |

### Methods compared (`planners.py`)

| Method | Initial plan | When a delay is reported |
|---|---|---|
| FCFS | ETA order | re-sort by new ETAs |
| Static AeroMind | beam search | keep the order, re-time only (a delayed aircraft keeps its place, so everyone behind it waits) |
| Dynamic AeroMind | beam search | full beam-search replan |
| Robust AeroMind | beam search + sampled delays | robust replan |

All four use the same constraint model and the same predict-and-repair loop. Each builds its own conflict buffers for its own plan. All
are scored against the *true* delayed traffic by `metrics.py`, independently of
the planners.

## Experiments

`experiments/run_experiments.py` runs:

* **E1:** 3 sizes × 2 traffic levels × 3 delay levels × 20 seeds = **360
  scenarios**, each solved by all four methods. Metrics: feasibility, runway
  separation violations, losses of separation, holding-limit violations,
  average and maximum delay, holding time, speed-adjustment time, position
  shifts, and computation time. The script also reports paired differences with
  bootstrap confidence intervals.
* **E2:** beam search vs exact search (same slot-timing rule) on 150 delay-free problems (6, 8 and 10
  aircraft) for beam widths 1–100, with and without the shift limit: the
  optimality gap and the run time.

Outputs: `results/runs.csv`, `results/beam_validation.csv`,
`results/summary.md`, `figures/f1…f5*.png`.

## Repository layout

```
aeromind/
  config.py       simulation assumptions (separation matrix, geometry, weights)
  models.py       Aircraft and approach geometry
  scenario.py     seeded scenario and delay-event generator
  trajectory.py   flight profiles, 2D positions, conflict prediction
  scheduling.py   constraint model, FCFS, beam search, exact search
  planners.py     FCFS / Static / Dynamic / Robust planners, predict-and-repair loop
  simulation.py   closed-loop run with delay reports and replanning
  explain.py      natural-language explanations
  metrics.py      independent evaluation of final schedules
  visualize.py    airspace view, runway timeline, animation
  demo.py         command-line demonstration
experiments/run_experiments.py
tests/test_aeromind.py
```

## Main simplifications

* One runway and arrivals only, with no departures, weather or altitude.
* Conflicts are only checked after the hold fix. Holding aircraft are assumed to
  be stacked vertically, and en-route spacing is assumed to be handled upstream.
* An aircraft that is not frozen can be moved anywhere in the sequence. Frozen
  aircraft keep their slot, and the others land after them.
* The robust planner uses a generic delay forecast. It is not given the
  scenario's true delay distribution.

## References

* Beasley, J. E., Krishnamoorthy, M., Sharaiha, Y. M., & Abramson, D. (2000).
  Scheduling aircraft landings — the static case. *Transportation Science*, 34(2), 180–197.
* Balakrishnan, H., & Chandran, B. G. (2010). Algorithms for scheduling runway
  operations under constrained position shifting. *Operations Research*, 58(6), 1650–1665.
* Dear, R. G. (1976). *The dynamic scheduling of aircraft in the near terminal area.*
  MIT Flight Transportation Laboratory, Report R76-9.
* Russell, S., & Norvig, P. (2021). *Artificial Intelligence: A Modern Approach* (4th ed.). Pearson.
