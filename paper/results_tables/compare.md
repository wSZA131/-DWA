# External baseline comparison

| Scenario | Method | n | Succ. | Coll. | Length [m] | Time [s] | d [m] | C = d - r [m] |
|---|---|---|---|---|---|---|---|---|
| open_hall | DWA | 3 | 100% | 0% | 12.49 ± 0.02 | 29.3 ± 0.0 | 0.70 | 0.48 |
| open_hall | DWB | 3 | 100% | 0% | 12.49 ± 0.02 | 29.7 ± 0.2 | 0.70 | 0.48 |
| open_hall | MPPI | 3 | 100% | 0% | 12.48 ± 0.11 | 29.6 ± 1.1 | 0.74 ± 0.06 | 0.52 ± 0.06 |
| open_hall | RA-DWA | 3 | 100% | 0% | 12.45 ± 0.06 | 29.1 ± 0.2 | 0.72 ± 0.04 | 0.50 ± 0.04 |
| open_hall | Proposed (ours) | 3 | 100% | 0% | 12.34 ± 0.18 | 30.0 ± 0.5 | 0.81 ± 0.10 | 0.59 ± 0.10 |
| narrow_corridor | DWA | 3 | 100% | 0% | 10.24 ± 0.38 | 28.2 ± 7.5 | 0.33 ± 0.08 | 0.11 ± 0.08 |
| narrow_corridor | DWB | 3 | 100% | 0% | 10.02 ± 0.03 | 24.1 ± 0.1 | 0.37 ± 0.01 | 0.15 ± 0.01 |
| narrow_corridor | MPPI | 3 | 100% | 0% | 10.09 ± 0.02 | 24.6 ± 0.4 | 0.40 ± 0.01 | 0.18 ± 0.01 |
| narrow_corridor | RA-DWA | 3 | 100% | 0% | 9.94 ± 0.14 | 23.7 ± 0.4 | 0.38 ± 0.01 | 0.16 ± 0.01 |
| narrow_corridor | Proposed (ours) | 3 | 100% | 0% | 9.98 ± 0.02 | 23.5 ± 0.2 | 0.37 ± 0.02 | 0.15 ± 0.02 |
| intersection | DWA | 9 | 67% | 33% | 8.65 ± 2.15 | 28.4 ± 7.0 | 0.39 ± 0.20 | 0.17 ± 0.20 |
| intersection | DWB | 9 | 89% | 22% | 9.46 ± 1.66 | 24.6 ± 1.6 | 0.43 ± 0.17 | 0.21 ± 0.17 |
| intersection | MPPI | 9 | 89% | 33% | 9.54 ± 1.55 | 27.3 ± 4.8 | 0.39 ± 0.18 | 0.17 ± 0.18 |
| intersection | RA-DWA | 9 | 100% | 11% | 9.94 ± 0.19 | 24.1 ± 1.0 | 0.49 ± 0.14 | 0.27 ± 0.14 |
| intersection | Proposed (ours) | 9 | 78% | 22% | 9.13 ± 1.73 | 26.1 ± 4.3 | 0.34 ± 0.17 | 0.12 ± 0.17 |
| dense_obstacles | DWA | 3 | 67% | 33% | 11.83 ± 3.25 | 66.0 ± 46.9 | 0.23 ± 0.03 | 0.01 ± 0.03 |
| dense_obstacles | DWB | 3 | 67% | 0% | 13.91 ± 0.86 | 64.2 ± 48.3 | 0.28 ± 0.04 | 0.06 ± 0.04 |
| dense_obstacles | MPPI | 3 | 100% | 0% | 14.45 ± 0.08 | 40.7 ± 2.9 | 0.45 ± 0.01 | 0.23 ± 0.01 |
| dense_obstacles | RA-DWA | 5 | 60% | 60% | 11.27 ± 4.17 | 60.4 ± 34.4 | 0.21 ± 0.04 | -0.01 ± 0.04 |
| dense_obstacles | Proposed (ours) | 3 | 100% | 0% | 13.97 ± 0.13 | 39.5 ± 1.1 | 0.26 ± 0.01 | 0.04 ± 0.01 |
| intersection_slow | DWA | 9 | 78% | 33% | 9.05 ± 1.89 | 38.8 ± 33.2 | 0.36 ± 0.18 | 0.14 ± 0.18 |
| intersection_slow | Proposed (ours) | 9 | 89% | 11% | 9.63 ± 1.19 | 25.8 ± 5.1 | 0.41 ± 0.14 | 0.19 ± 0.14 |
| intersection_fast | DWA | 9 | 89% | 11% | 9.46 ± 1.67 | 25.4 ± 3.7 | 0.46 ± 0.14 | 0.24 ± 0.14 |
| intersection_fast | Proposed (ours) | 9 | 89% | 11% | 9.38 ± 1.76 | 22.5 ± 3.9 | 0.48 ± 0.15 | 0.26 ± 0.15 |

## Per-cycle compute cost

| Method | wall mean [ms] | wall p95 [ms] | process CPU [ms] | share of 66.7 ms |
|---|---|---|---|---|
| DWA | 0.35 | 0.52 | nan | 0.5% |
| DWB | 3.89 | 5.57 | 4.00 | 5.8% |
| MPPI | 2.95 | 4.11 | 4.26 | 4.4% |
| RA-DWA | 0.41 | 0.60 | 0.42 | 0.6% |
| Proposed (ours) | 0.44 | 0.64 | nan | 0.7% |

## Status of every run

- dwa/open_hall (n=3): succeeded, succeeded, succeeded
- dwa/narrow_corridor (n=3): succeeded, succeeded, succeeded
- dwa/intersection (n=9): succeeded, succeeded, aborted, succeeded, succeeded, aborted, succeeded, succeeded, aborted
- dwa/dense_obstacles (n=3): succeeded, timeout, succeeded
- dwa/intersection_slow (n=9): succeeded, succeeded, aborted, succeeded, succeeded, aborted, succeeded, succeeded, succeeded
- dwa/intersection_fast (n=9): succeeded, succeeded, aborted, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded
- dwb/open_hall (n=3): succeeded, succeeded, succeeded
- dwb/narrow_corridor (n=3): succeeded, succeeded, succeeded
- dwb/intersection (n=9): succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, aborted
- dwb/dense_obstacles (n=3): timeout, succeeded, succeeded
- mppi/open_hall (n=3): succeeded, succeeded, succeeded
- mppi/narrow_corridor (n=3): succeeded, succeeded, succeeded
- mppi/intersection (n=9): succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, aborted, succeeded, succeeded
- mppi/dense_obstacles (n=3): succeeded, succeeded, succeeded
- ra_dwa/open_hall (n=3): succeeded, succeeded, succeeded
- ra_dwa/narrow_corridor (n=3): succeeded, succeeded, succeeded
- ra_dwa/intersection (n=9): succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded
- ra_dwa/dense_obstacles (n=5): timeout, succeeded, aborted, succeeded, succeeded
- proposed/open_hall (n=3): succeeded, succeeded, succeeded
- proposed/narrow_corridor (n=3): succeeded, succeeded, succeeded
- proposed/intersection (n=9): succeeded, succeeded, succeeded, aborted, succeeded, aborted, succeeded, succeeded, succeeded
- proposed/dense_obstacles (n=3): succeeded, succeeded, succeeded
- proposed/intersection_slow (n=9): succeeded, succeeded, succeeded, succeeded, succeeded, aborted, succeeded, succeeded, succeeded
- proposed/intersection_fast (n=9): succeeded, succeeded, aborted, succeeded, succeeded, succeeded, succeeded, succeeded, succeeded
