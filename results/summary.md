# AeroMind experiment results

360 scenarios x 4 methods. All values are from the simulator; they are not evidence of real-world safety.

## Measures promised in the proposal and where they are reported

| proposal measure | reported in |
|---|---|
| separation violations | runway viol. + LoS columns (overall and by traffic level) |
| % scenarios with feasible schedules | feasible column; feasibility by delay level |
| average arrival delay | avg delay columns; tables by traffic, size, delay level |
| worst-case arrival delay | mean of per-scenario max, and single worst over all scenarios |
| amount of adjustment | holding, speed adj., position shifts columns |
| computation time | compute mean and p95 columns; figure f4 by size |
| results by traffic level | 'All measures by traffic level' table |
| improvement from replanning | paired Static - Dynamic comparison; figure f3 |

## E1 Overall (all scenarios)

| method | feasible | runway viol. | LoS | holding-limit viol. | avg delay (s) | max delay, mean (s) | max delay, worst (s) | holding (s) | speed adj. (s) | position shifts | compute mean (ms) | compute p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FCFS | 88.9% | 0 | 0 | 54 | 119.5 | 275.1 | 1023 | 1007 | 379 | 0.0 | 206 | 806 |
| Static | 83.1% | 0 | 0 | 94 | 141.9 | 385.3 | 1203 | 1273 | 402 | 8.6 | 687 | 2107 |
| Dynamic | 92.8% | 0 | 0 | 34 | 87.5 | 280.4 | 893 | 746 | 349 | 5.5 | 1589 | 7215 |
| Robust | 92.8% | 0 | 0 | 36 | 93.0 | 274.3 | 882 | 790 | 361 | 4.1 | 3451 | 12742 |

## E1 All measures by traffic level

Per-scenario means unless stated. Separation = runway violations + losses of separation.

| traffic | method | scenarios | separation viol. | feasible | avg delay (s) | max delay, mean (s) | max delay, worst (s) | holding (s) | speed adj. (s) | position shifts | compute mean (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| light | FCFS | 180 | 0 | 97.8% | 65.2 | 188.5 | 725 | 469 | 294 | 0.0 | 174 |
| light | Static | 180 | 0 | 91.1% | 92.7 | 306.7 | 1002 | 781 | 338 | 6.2 | 726 |
| light | Dynamic | 180 | 0 | 98.3% | 44.9 | 192.1 | 856 | 323 | 268 | 3.6 | 1626 |
| light | Robust | 180 | 0 | 98.9% | 48.3 | 188.5 | 839 | 351 | 277 | 3.1 | 4946 |
| busy | FCFS | 180 | 0 | 80.0% | 173.8 | 361.8 | 1023 | 1545 | 464 | 0.0 | 239 |
| busy | Static | 180 | 0 | 75.0% | 191.0 | 463.9 | 1203 | 1766 | 466 | 11.1 | 648 |
| busy | Dynamic | 180 | 0 | 87.2% | 130.2 | 368.8 | 893 | 1168 | 430 | 7.4 | 1552 |
| busy | Robust | 180 | 0 | 86.7% | 137.6 | 360.1 | 882 | 1229 | 445 | 5.0 | 1956 |

## E1 Average delay (s) by traffic level and size

| traffic | n | FCFS | Static | Dynamic | Robust |
|---|---|---|---|---|---|
| light | 5 | 31.8 | 56.2 | 20.9 | 23.0 |
| light | 10 | 65.8 | 89.4 | 45.6 | 49.3 |
| light | 15 | 98.1 | 132.6 | 68.1 | 72.6 |
| busy | 5 | 91.8 | 105.6 | 58.7 | 65.7 |
| busy | 10 | 174.6 | 199.2 | 126.4 | 131.9 |
| busy | 15 | 254.8 | 268.3 | 205.5 | 215.3 |

## E1 Average delay (s) by delay level (busy traffic)

| delay level | FCFS | Static | Dynamic | Robust |
|---|---|---|---|---|
| none | 190.7 | 143.7 | 143.7 | 151.3 |
| low | 182.0 | 177.1 | 139.3 | 145.9 |
| high | 148.5 | 252.3 | 107.5 | 115.8 |

## E1 Feasible scenarios (%) by delay level (all traffic)

| delay level | FCFS | Static | Dynamic | Robust |
|---|---|---|---|---|
| none | 87.5 | 93.3 | 93.3 | 93.3 |
| low | 86.7 | 86.7 | 90.8 | 90.8 |
| high | 92.5 | 69.2 | 94.2 | 94.2 |

## E1 Paired differences in average delay (s), scenarios with delays

Positive = the second method has lower delay. 95% bootstrap CI.

| comparison | scenarios | mean diff | 95% CI | second better | second worse | tie |
|---|---|---|---|---|---|---|
| FCFS - Dynamic | 228 | 31.3 | [26.7, 36.1] | 211 | 10 | 7 |
| Static - Dynamic | 228 | 85.8 | [74.5, 96.0] | 186 | 17 | 25 |
| FCFS - Static | 228 | -54.5 | [-65.7, -43.3] | 69 | 153 | 6 |
| Dynamic - Robust | 228 | -5.0 | [-7.7, -2.2] | 42 | 88 | 98 |

## E1 Conflict prediction

| traffic | n | predicted conflicts if unmanaged | repairs made by Dynamic | residual LoS (Dynamic) |
|---|---|---|---|---|
| light | 5 | 1.6 | 2.1 | 0 |
| light | 10 | 4.6 | 18.2 | 0 |
| light | 15 | 6.8 | 42.4 | 0 |
| busy | 5 | 3.8 | 8.8 | 0 |
| busy | 10 | 8.1 | 36.9 | 0 |
| busy | 15 | 13.4 | 73.2 | 0 |

## E2 Beam search vs exact search (busy, no delays, no conflict repair)

| n | method | width | shift limit | mean gap to optimum (%) | optimal found | time (ms) |
|---|---|---|---|---|---|---|
| 6 | exact |  |  | 0.00 | 100% | 5.2 |
| 6 | FCFS |  |  | 57.40 | 0% | 0.1 |
| 6 | beam | 1 | 4 | 38.65 | 18% | 0.4 |
| 6 | beam | 5 | 4 | 0.97 | 92% | 1.2 |
| 6 | beam | 10 | 4 | 0.33 | 98% | 1.9 |
| 6 | beam | 40 | 4 | 0.33 | 98% | 4.1 |
| 6 | beam | 100 | 4 | 0.33 | 98% | 5.2 |
| 6 | beam | 1 | none | 38.65 | 18% | 0.5 |
| 6 | beam | 5 | none | 0.64 | 94% | 1.2 |
| 6 | beam | 10 | none | 0.00 | 100% | 1.9 |
| 6 | beam | 40 | none | 0.00 | 100% | 4.6 |
| 6 | beam | 100 | none | 0.00 | 100% | 5.7 |
| 8 | exact |  |  | 0.00 | 100% | 63.2 |
| 8 | FCFS |  |  | 60.47 | 2% | 0.1 |
| 8 | beam | 1 | 4 | 107.32 | 16% | 1.0 |
| 8 | beam | 5 | 4 | 3.40 | 78% | 3.1 |
| 8 | beam | 10 | 4 | 0.94 | 92% | 5.3 |
| 8 | beam | 40 | 4 | 0.32 | 96% | 14.2 |
| 8 | beam | 100 | 4 | 0.32 | 96% | 24.9 |
| 8 | beam | 1 | none | 124.17 | 16% | 1.2 |
| 8 | beam | 5 | none | 2.88 | 82% | 3.6 |
| 8 | beam | 10 | none | 0.45 | 96% | 6.4 |
| 8 | beam | 40 | none | 0.00 | 100% | 17.8 |
| 8 | beam | 100 | none | 0.00 | 100% | 35.1 |
| 10 | exact |  |  | 0.00 | 100% | 473.0 |
| 10 | FCFS |  |  | 61.73 | 0% | 0.1 |
| 10 | beam | 1 | 4 | 138.21 | 8% | 1.4 |
| 10 | beam | 5 | 4 | 8.95 | 64% | 4.5 |
| 10 | beam | 10 | 4 | 6.40 | 74% | 7.8 |
| 10 | beam | 40 | 4 | 1.07 | 86% | 22.3 |
| 10 | beam | 100 | 4 | 0.96 | 86% | 41.3 |
| 10 | beam | 1 | none | 224.16 | 8% | 1.8 |
| 10 | beam | 5 | none | 14.12 | 66% | 5.9 |
| 10 | beam | 10 | none | 2.43 | 78% | 10.8 |
| 10 | beam | 40 | none | 0.00 | 100% | 33.2 |
| 10 | beam | 100 | none | 0.00 | 100% | 71.3 |
