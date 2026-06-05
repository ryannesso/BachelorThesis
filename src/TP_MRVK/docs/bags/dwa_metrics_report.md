# DWA metrics report

| Metric | DWA | improved_DWA |
|---|---:|---:|
| Runs | 60 | 60 |
| Goal success | 22 | 27 |
| Goal success rate | 0.367 | 0.450 |
| Failed to goal | 38 | 33 |
| Collision runs | 60 | 41 |
| Collision rate | 1.000 | 0.683 |
| Collision events | 186 | 96 |
| Avg collision events | 3.10 | 1.60 |
| Avg duration [s] | 35.81 | 33.10 |
| Avg min center distance [m] | 0.127 | 0.416 |
| Avg min clearance [m] | -0.423 | -0.134 |
| Avg collision time [s] | 3.24 | 1.82 |

## Statistical tests

- collision_events: Mann-Whitney p=1.722e-07; Welch t-test p=1.287e-07
- duration_s: Mann-Whitney p=0.09002; Welch t-test p=0.1969
- min_clearance_m: Mann-Whitney p=9.005e-08; Welch t-test p=1.007e-07
- collision_time_s: Mann-Whitney p=1.596e-05; Welch t-test p=3.911e-05
- goal_success_rate: Fisher exact p=0.4577
- collision_rate: Fisher exact p=7.01e-07
