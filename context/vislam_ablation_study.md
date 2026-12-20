# Ablation Study of the Two Level VISLAM, Results (2026-11-25)

This file records the results of the replay ablation designed in `../plans/vislam_ablation.md`, round by round, with the facts each round established. The bags, the harness, the metrics and the code of every candidate are described in the plan, and §17 states the mathematics of every change tested. Logs are under `/ws/logs/slam_ablation/<round>/`, each round with `runs.csv`, `table.md` (median and interquartile range per variant over all bags), `table_by_bag.md` and `per_run.csv`.

## 1. Facts about the harness

1. Replays are not fully deterministic. The asynchronous coarse jobs of the delayed marginalisation (`vio_gs_dm_async` true) and the mapper both finish at times set by the scheduler, and their results enter the window at the next frame after they finish. In a fast take-off this changes nothing measurable, the working tree's `base` replay of 22:13 reproducing every accuracy metric of the replay of 19:40 on `telemetry_118`. In slow take-offs it decides the outcome. On `telemetry_114` variants with the same estimator configuration had $R_\text{win}[-1, 2]$ of 0.24 or 0.32, and on `telemetry_110` every variant ended near 3 m or near 10 m of window error depending on whether a coarse job freed the scale at 5.4 s after $T_0$ or never. Single replays of slow take-offs therefore need repetitions, and a difference between two variants on one slow bag is not evidence by itself.
2. The bags hold about 60 s of flight each, the simulator having run at 0.33 of real time. The frame period is 54 ms of flight time and the mapper's keyframe period 300 ms (`local_mapper_vi_kf_min_interval_s`), which are the real time budgets used for the loads.
3. The lanes of a round run in parallel on separate cores. Compute is comparable within a round.

## 2. Round 1, twelve variants on four bags

Variants as in §3.2 of the plan, one replay each, 48 replays on 2026-11-25 between 22:17 and 23:28.

Output position error RMS (m) per bag, the output being the window when $\mathbf{T}_{mw}$ is off.

| Variant | `t110` slow | `t113` mid | `t114` slow | `t118` fast |
|---|---|---|---|---|
| `master` | 10.5 | 28 | 132 | 2.95 |
| `base` | 5.01 | 4.08 | 2.45 | 2.68 |
| `tmwoff` | 9.93 | 1.84 | 1.39 | 1.79 |
| `decoupled` | 3.07 | 1.74 | 1.47 | 1.75 |
| `noc8` | 3.17 | 5.83 | 2.55 | 6.85 |
| `nfr` | 9.97 | 1.67 | 0.763 | 1.78 |
| `nfr_tmwoff` | 3.02 | 1.68 | 1.53 | 1.78 |
| `fold_tmwoff` | 9.97 | 1.87 | 1.37 | 1.33 |
| `liba_follow_fold` | 23.7 | 47.5 | 16.2 | 13.2 |
| `liba_follow_fold_tmwoff` | 10.4 | 1.65 | 0.607 | 1.07 |
| `liba_own_fold_tmwoff` | 10.3 | 1.68 | 0.658 | 1.08 |
| `base_thr4` | 9.57 | 4.08 | 2.21 | 2.66 |

Map scale, the median of $|\ln|$ of the map's displacement over the truth on 4 s intervals, and map tilt, the 95th percentile of the angle between the map's and the truth's up vector, in degrees.

| Variant | scale `t110` | `t113` | `t114` | `t118` | tilt p95 `t110` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|---|
| `base` | 0.173 | 0.146 | 0.223 | 0.081 | 4.0 | 3.6 | 2.7 | 2.5 |
| `noc8` | 0.156 | 0.162 | 0.380 | 0.388 | 2.6 | 2.9 | 2.7 | 2.0 |
| `nfr_tmwoff` | 0.066 | 0.056 | 0.107 | 0.069 | 3.4 | 2.0 | 1.3 | 1.1 |
| `liba_follow_fold_tmwoff` | 0.316 | 0.304 | 0.117 | 0.097 | 3.8 | 2.3 | 2.0 | 0.8 |
| `liba_own_fold_tmwoff` | 2.67 | 0.138 | 0.117 | 0.147 | 45.8 | 1.5 | 0.9 | 1.0 |

Compute, median over the four bags of each bag's value.

| Variant | VIO `measure` p95 (ms) | VIO converged fraction | mapper busy median (ms) | mapper busy p95 (ms) |
|---|---|---|---|---|
| `master` | 13.1 to 22.3 | 0.49 to 0.74 | 57 to 64 | 127 to 401 |
| `base` | 10.7 to 40.3 | 0.15 to 0.69 | 153 to 261 | 506 to 826 |
| `nfr_tmwoff` | 11.9 to 27.8 | 0.17 to 0.71 | 55 to 66 | 122 to 358 |
| `liba_follow_fold_tmwoff` | 12.9 to 31 | 0.12 to 0.72 | 170 to 284 | 302 to 646 |
| `base_thr4` | 11.4 to 40.2 | 0.14 to 0.71 | 189 to 366 | 653 to 1,470 |

What round 1 established.

1. $\mathbf{T}_{mw}$ makes the output worse in every family where the map's world can depart from the window's. With the ORB-SLAM3 style map, the output's error was 13 to 48 m with it and 0.6 to 1.7 m without it on the three bags that took off well, and the working tree's `base` was 2.5 to 4.1 m against 1.4 to 1.8 m for `tmwoff`. The output should be the window.
2. Change 8 of `local_mapper_vislam.md` is necessary for the working tree's visual inertial mapper. Without it the map's scale error on 4 s intervals was 0.38 in log scale on `t114` and `t118` against 0.08 to 0.22 with it, and the output error rose to 5.8 and 6.9 m on `t113` and `t118`.
3. The prototype of Change 9 works once its seeding is fixed (§4 item 2 of the plan). On the bags with a good take-off its map's scale ratio was 1.07 and 0.94, its tilt p95 0.8 to 2.3°, and its window error the lowest of any variant, 0.61 m on `t114` and 1.07 m on `t118`, which comes from the fold at the coarse convergence rather than from the map, since `fold_tmwoff` with the working tree's mapper reached 1.33 m on `t118`. Its mapper is not real time, a median of 170 to 284 ms and a p95 of 302 to 646 ms against the 300 ms budget, and it solves 10 iterations at about 29 ms each in every cycle without terminating early.
4. The NFR mapper, which inherits the window's scale through its relative pose factors, is the cheapest mapper at a median of 55 to 75 ms and holds the map's scale best, 0.055 to 0.11 in log scale. Its tilt p95 was 1.1 to 3.4°, with one spike of 12° in the last second of `t118`, at 55 s.
5. Limiting the mapper to four threads (`base_thr4`) did not lower the VIO's time and made the mapper 20 to 80 % slower. Thread contention is not why the working tree's VIO is slower than master's.
6. The working tree's VIO solver converges on only 10 to 30 % of frames after the fold in every variant, including `decoupled` with the local map rows and $\mathbf{T}_{mw}$ off, against 49 to 74 % for master, whose tolerances and configuration are the same. Each frame then runs to the iteration cap, eight iterations against master's five, with steps of 2 to 5 × 10⁻⁴ and cost decreases of 10⁻⁴ to 10⁻⁵ from the second iteration on, a linear creep that the tolerance of 10⁻⁴ on the step never stops. Neither coupling to the map causes it, so its source is in the working tree's estimator (the prior installed by the delayed marginalisation or the stationary terms), and its accuracy cost is nil.
7. Slow and mid take-offs remain the weakest point. On `t110`, `t113` and `t114` the window kept only 0.13 to 0.32 of the true displacement over $[-1, 2]$ s in every variant including master, and recovered only when a coarse job freed the scale, at 2.5 to 5.4 s, or never on half the runs of `t110`. No variant of round 1 addresses this interval.

## 3. The rest velocity anchor, a candidate for slow take-offs

The observability argument of `takeoff_scale_initialisation.md` §4.6 holds the initial velocity $v_0$ unknown, so that a constant velocity climb leaves the scale free. The stationary detector, however, establishes $v_0 = 0$ at its release, and `ResetPriorToLastState` keeps exactly that state in the prior. With $v_0 = 0$ known the vertical relation becomes

$$s \Delta z_\text{vis}(t) = \frac{1}{2} (\bar{a}_z(t) - b_z) t^2,$$

where $\Delta z_\text{vis}(t)$ is the window's displacement since the release, $s$ the scale, $\bar{a}_z(t) t^2 / 2$ the double integral of the measured specific force less gravity and $b_z$ the accelerometer bias. The whole velocity gained since rest then informs the scale, not only its changes, and §14.6 of the take-off file found that this integral from rest matched the truth within 3 cm at 2 s. `DelayedMargJob::Coarse` estimates every keyframe's velocity with no prior (`include/basalt/vi_estimator/delayed_marginalisation.h`, the unknowns of `Coarse`), so it discards that knowledge. The scratch build `abl3` adds a zero velocity prior on the rest keyframe of the coarse problem, `vio_gs_dm_coarse_rest_vel_std`, described in §4 of the plan.

## 4. Round 2, real time settings and decoupling

Variants of `../plans/vislam_ablation.md` §4 items 7 and the configurations of `/ws/scratch/ablation/make_configs.py`, on build `abl2`, written to `/ws/logs/slam_ablation/r2/`. `A` is the ORB-SLAM3 style map following the window with the fold at convergence and $\mathbf{T}_{mw}$ off (round 1's `liba_follow_fold_tmwoff`), `_dec` turns the local map rows off, `_rtmap` sets the local inertial BA to 4 iterations, a step tolerance of $10^{-3}$, 27 keyframes and 4 threads, `_rt` adds the VIO step tolerance of $10^{-3}$ (`vio_converge_step`), `B_nfr_dec_rt` is the NFR mapper with the same estimator as `A_dec_rt`, and `B_nfr_fold` the NFR mapper with its rows on and the VIO tolerance at its default. Sixteen jobs of the first pass failed because the runner numbered `ROS_DOMAIN_ID` past 232, which DDS refuses, and were run again with one domain per lane.

Output position error RMS (m), two numbers where the job was repeated.

| Variant | `t110` slow | `t113` mid | `t114` slow | `t118` fast | mean |
|---|---|---|---|---|---|
| `A` | 10.3, 10.4 | 1.66, 1.64 | 1.41, 1.40 | 1.08, 1.06 | 3.62 |
| `A_dec` | 9.98 | 1.73 | 1.44 | 1.30 | 3.61 |
| `A_dec_rtmap` | 9.98 | 1.73 | 1.44 | 1.30 | 3.61 |
| `A_dec_rt` | 3.08, 3.08 | 2.56, 2.56 | 0.959, 0.959 | 1.30, 1.30 | 1.97 |
| `A_rt` | 3.14 | 2.64 | 1.39 | 1.38 | 2.14 |
| `B_nfr_dec_rt` | 2.89, 3.08 | 2.56, 2.56 | 0.959, 0.959 | 1.30, 1.30 | 1.95 |
| `B_nfr_fold` | 2.17 | 1.66 | 1.51 | 1.29 | 1.66 |
| `base_rtvio` | 4.84 | 5.71 | 2.26 | 2.68 | 3.87 |

Map scale error (median $|\ln|$ of the 4 s displacement ratio), map tilt p95 (°) and mapper busy p95 (ms), per bag in the order `t110`, `t113`, `t114`, `t118`.

| Variant | scale | tilt p95 | mapper busy p95 |
|---|---|---|---|
| `A` | 0.41, 0.30, 0.14, 0.10 | 3.0, 2.3, 2.3, 0.8 | 343 to 679 |
| `A_dec_rt` | 0.12, 0.06, 0.04, 0.07 | 2.3, 1.7, 1.9 to 3.2, 1.6 | 101 to 538 |
| `A_rt` | 0.11, 0.06, 0.11, 0.06 | 2.3, 1.7, 1.4, 1.8 | 154 to 330 |
| `Aown_dec_rt` | 2.17, 0.23, 0.09, 0.10 | 42.7, 3.2, 3.1, 3.9 | 161 to 392 |
| `B_nfr_dec_rt` | 0.09 to 0.12, 0.09, 0.06, 0.07 | 3.0 to 4.2, 1.8, 1.1, 0.7 | 82 to 131 |
| `B_nfr_fold` | 0.09, 0.06, 0.11, 0.07 | 1.9, 2.0, 1.4, 0.9 | 90 to 227 |

What round 2 established.

1. With the local map rows off the replays are deterministic, both repetitions of `A_dec_rt` and of `B_nfr_dec_rt` agreeing to the last digit on three bags, and the window is then the same whatever mapper runs, `A_dec_rt`, `Aown_dec_rt` and `B_nfr_dec_rt` giving 3.08, 2.56, 0.959 and 1.30 m. The window's accuracy is then a property of the estimator alone, and the mapper is judged by its own map and its cost.
2. The VIO step tolerance of $10^{-3}$ restored convergence, 70 % of frames against 14 %, a median of 3 iterations against 8, and a `measure` p95 of 5 to 10 ms against 17 to 30 ms, below master's 13 to 22 ms. Its effect on accuracy is through the take-off, where it changed the path of a slow take-off. On `t110` it moved every decoupled variant from the 10 m outcome to the 3 m one, and on `t113` it worsened 1.73 to 2.56 m, a mean over the four bags of 1.97 m against 3.61 m.
3. The real time settings of the local inertial BA, 4 iterations, a step tolerance of $10^{-3}$, 27 keyframes and 4 threads, cut its busy time from a median of 164 to 312 ms to 36 to 74 ms and improved its map's scale error to 0.04 to 0.12, the window being unchanged (`A_dec` and `A_dec_rtmap` identical). Its p95 of 101 to 538 ms still exceeds the 300 ms budget on three of the eight runs.
4. The NFR mapper had a busy p95 of 82 to 131 ms on every run with its rows off, the only mapper inside the real time budget with margin, a map scale error of 0.06 to 0.12 and a tilt p95 of 0.7 to 4.2°.
5. A local inertial map that keeps its own world (`Aown_dec_rt`) diverged on the failed take-off of `t110`, 42.7° of tilt, so the map must follow the window's corrections until the fold.
6. With its rows on, the NFR mapper fed back into the window gave the lowest mean error of the round, 1.66 m, from one replay of each bag, and lifted `t110`'s $R_\text{win}[2, 5]$ to 0.48 against 0.10. Since the rows make replays non deterministic, round 3 repeats it.

## 5. Round 3, the rest velocity anchor at 0.05 m/s

Build `abl3`, six variants, two repetitions on the slow and mid bags and one on `t118`, written to `/ws/logs/slam_ablation/r3/`. `B` is the NFR mapper with the estimator of round 2's best decoupled variant (fold at convergence, $\mathbf{T}_{mw}$ and rows off, VIO tolerance $10^{-3}$), `_rest` adds `vio_gs_dm_coarse_rest_vel_std` 0.05 m/s, `_s2` raises `vio_gs_dm_coarse_step_max` to 0.2, `_rows` turns the rows on, and `A_rt_rest` and `A_dec_rt_rest` use the real time local inertial BA with the rows on and off. Two bags were added, `t106` (flight `2026-11-24_18-15-31`, slow) and `t111` (`2026-11-25_16-50-53`, mid). The first smoke replay found the prior never attached, because `DelayedMargKfChain::Add` starts spans only at keyframes and the rest state is not one, and the reset now registers it (§4 item 8 of the plan).

Output error RMS (m) and $R_\text{win}[-1, 2]$ per bag, the second repetition omitted where it agreed.

| Variant | `t106` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|
| `B` error | 2.82 | 3.08 | 23.1 | 2.56 | 0.959 | 1.30 |
| `B_rest` error | 0.84 | 1.77 | 5.82 | 28.2 | 0.629 | 7.46 |
| `B_rest_rows` error | 0.97, 1.01 | 3.5, 3.6 | 3.9, 8.4 | 2.2, 2.1 | 1.08, 0.65 | 7.34 |
| `A_rt_rest` error | 1.37 | 1.79 | 5.31 | 2.21 | 1.48, 1.23 | 7.79 |
| `B_rest_s2` error | 1.89 | 1.64, 10.7 | 14.9 | 1.45 | 0.867 | 9.91 |
| `B` $R_\text{win}[-1, 2]$ | 0.22 | 0.15 | 0.28 | 0.24 | 0.24 | 0.88 |
| `B_rest` $R_\text{win}[-1, 2]$ | 0.72 | 0.14 | 0.80 | 0.59 | 0.55 | 0.89 |

What round 3 established.

1. The anchor lifted the take-off. $R_\text{win}[-1, 2]$ of the slow and mid bags rose from 0.15 to 0.28 to 0.55 to 0.80, except on `t110`, and the first coarse job freed the scale before $T_0$, at $-0.26$ to $-0.05$ s, against 2.3 to 5.1 s without it.
2. The same anchor broke later phases. On `t118` the coarse phase never converged with it, ran to the delay at 10.6 s and folded at 15.7 s against 4.9 s without it, and the window's scale fell to 0.70 over $[5, 10]$ s. On `t113` the coarse cost rose from 21 to 2,900 over 4 s while every anchored job asked for a scale step of $+0.3$ to $+1.1$ that the limit of 0.1 cut, and once the rest keyframe left the chain of 30 spans at 4.0 s the scale was held, the accelerometer bias ratcheted to 0.5 m/s², and the window stayed at 0.12 to 0.19 of the truth for the rest of the flight.
3. The rest state is not always at rest. Its true vertical velocity, differenced backward, was 0.12 to 0.32 m/s on `t118`, `t110` and `t114` and 0.00 to 0.06 m/s on the others (§6), so a zero velocity prior of 0.05 m/s on it is wrong by two to six deviations on half the bags. Note, 2026-11-26. This item first gave 0.28 to 0.35 m/s from a centred difference, which overstates the velocity at an onset of acceleration, and drew from it a release lag that §6 now refutes.
4. A map that feeds the window through its rows bounded the damage of a wrong anchor, `B_rest_rows` and `A_rt_rest` holding `t113` at 2.1 to 2.2 m where the decoupled `B_rest` reached 28.2 m.
5. A larger coarse step limit, 0.2, gave the best take-off ratios ($R_\text{win}[-1, 2]$ of 0.96 to 1.45) and failed one of two repetitions of `t110` at 10.7 m, so it is not robust.
6. The VIO and the NFR mapper stayed real time in every variant, a `measure` p95 of at most 10 ms and a mapper p95 of at most 142 ms, and the real time local inertial BA reached a p95 of 330 to 376 ms.

Round 4 therefore widens the anchor to 0.2 and 0.4 m/s, which admits the rest state's motion while still bounding the velocity a slow climb gains in its first seconds, about 1 m/s.

## 6. The stationary release and the window's velocity at lift-off

The time of the stationary reset, the last `ResetPriorToLastState` (event 3 of `vio_prior.csv`), was compared with the lift-off, the first frame at which the ground truth height rises 1.5 cm above the ground, and the window's vertical velocity (`vio_state.csv`) at the reset with the truth's, differenced backward over three frames so that no motion after the reset enters it. Measured on the `B` replays of round 3.

| Bag | Reset minus lift-off (s) | Truth $v_z$ at reset (m/s) | Window $v_z$ at reset (m/s) |
|---|---|---|---|
| `t114` slow | $-0.06$ | 0.13 | 0.24 |
| `t118` fast | $+0.53$ | 0.12 | 0.10 |
| `t110` slow | $+0.05$ | 0.32 | 0.22 |
| `t106` slow | $0.00$ | 0.06 | 0.01 |
| `t113` mid | $-0.21$ | 0.00 | 0.00 |
| `t111` mid | $-0.11$ | 0.06 | 0.03 |

The stationary flag clears within about 0.1 s of the lift-off on four of the six bags, late by 0.53 s on `t118` and early by 0.21 s on `t113`, and at the reset the window's velocity is within 0.1 m/s of the truth. The window therefore starts its climb at the right velocity, and the deficit that follows, 0.56 against 0.82 m/s at 0.2 s after the reset on `t114`, forms inside the window after the reset, as `takeoff_scale_initialisation.md` §14.6 found. The rest state, the last flagged state, moves at up to 0.1 to 0.3 m/s in the bags whose spool up tilts or lifts the vehicle before the flag clears, which is why the rest anchor of 0.05 m/s was wrong by several deviations on `t118` and `t110` while one of 0.2 m/s carried too little information to lift the take-off. Note, 2026-11-26. This section first stated that the flag clears 0.1 to 0.4 s after the motion starts and that the zero velocity rows hand the window a velocity deficit of 40 to 75 % at lift-off. That reading used a centred difference over eight frames, which at an onset of acceleration includes the motion after the reset, and the backward difference above does not support it.

## 7. Round 4, wider anchors and the fast stress bag

Build `abl4`, seven variants on seven bags, one replay each, written to `/ws/logs/slam_ablation/r4/` (an aborted first start with the 0.05 m/s anchor is in `r4_aborted`). `_r02` and `_r04` are anchors of 0.2 and 0.4 m/s, `_p005` the coarse held position deviation of 5 mm (§4 item 9 of the plan), `_k60` a coarse chain of 60 keyframes, `_rows` the NFR mapper's rows on, and `A_rt_r02` the real time local inertial BA with its rows on. A fast bag was added, `t108` (flight `2026-11-24_23-01-56`, 4.9 m/s at 2 s).

Output error RMS (m).

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `B_r02` | 3.65 | 23.8 | 3.98 | 1.66 | 3.02 | 1.19 | 1.29 |
| `B_r04` | 5.02 | 46.0 | 12.6 | 2.43 | 2.90 | 0.979 | 1.25 |
| `B_r02_k60` | 3.33 | 4.24 | 11.0 | 1.21 | 3.01 | 1.34 | 1.25 |
| `B_r02_rows` | 3.41 | 15.2 | 2.48 | 1.68 | 1.66 | 0.973 | 1.31 |
| `A_rt_r02` | 3.20 | 48.2 | 2.65 | 1.89 | 1.59 | 0.957 | 1.41 |
| `B_p005` | 1.35 | 48.2 | 10.5 | 26.1 | 16.5 | 2.51 | 1.48 |
| `B_r02_p005` | 1.72 | 47.5 | 2.31 | 22.8 | 20.1 | 2.12 | 1.50 |

What round 4 established.

1. An anchor wide enough to admit the rest state's motion, 0.2 or 0.4 m/s, no longer lifts the take-off, $R_\text{win}[-1, 2]$ of slow and mid bags staying at 0.22 to 0.41 against 0.55 to 0.80 with 0.05 m/s. Its gains, `t111` at 1.66 m against 23.1 m for `B`, come later in the flight and are not consistent across bags. The rest anchor is therefore not a robust fix (§6).
2. The coarse held position deviation of 5 mm made the coarse phase overconfident, `t111` and `t113` failing at 16 to 26 m, and is rejected.
3. `t108` loses 90 % of its displacement over $[-1, 2]$ s in every variant although it is the fastest take-off, with a coarse accelerometer bias of 0.49 to 0.80 m/s² under a prior of 0.05 m/s², the inconsistency between window and inertial data recorded for this flight in `takeoff_scale_initialisation.md` §4.7. Variants then differ only in whether they recover, the chain of 60 keyframes reaching $R_\text{win}[5, 10]$ of 1.11 and an error of 4.24 m, the rows 1.03 and 15.2 m, the rest 0.07 to 0.58. It is kept as a stress bag.
4. With the rows on, the NFR mapper (`B_r02_rows`) and the real time local inertial BA (`A_rt_r02`) again bounded the failures of the decoupled variants on `t110` and `t113`, 1.6 to 2.7 m against 3.0 to 4.0 m.

## 8. Round 5, a longer window and a shorter detector window

Build `abl4`, written to `/ws/logs/slam_ablation/r5/`. Two configuration only candidates were meant to remove the release lag that §6 first claimed, a window of 6 or 8 states (`vio_max_states`) so that a flag is withdrawn before its state leaves, and a detector window of 0.25 s (`vio_stationary_window_s`). §6 has since shown that the release is timely, and the round found two facts.

1. The working tree's estimator aborts with `vio_max_states` above 3. Every replay of `B_ms6`, `B_ms8`, `B_rest_ms6` and `B_rest_ms8` stopped about 7 s into the bag, on the ground, at the assertion `aom.abs_order_map.count(lm.host_kf_id.frame_id) > 0` of `LandmarkBlockAbsDynamic::allocateLandmark`, raised from a `LinearizationAbsQR` built on a TBB worker, so a landmark's host keyframe was missing from the order map. Every configuration in `data/` sets 3, so no flight has met it. The caller was not identified, and the stationary reset, which erases the keyframes of `frame_poses` only (`ResetPriorToLastState`), is the first suspect.
2. `B_sw025` reproduced `B` exactly on `t110` and `t114`. On `t114` the flag cleared at the frame at which both the SHOE statistic (7.26 against 6.6) and the flow (1.53 against 1.5 px) crossed their tolerances, one frame after the lift-off, so the detector window did not set the release there.
3. The decoupled `B` is not reproducible across rounds. On `t111` it reached 1.14 m in round 5 against 23.1 m in both repetitions of round 3, and `B_sw025`, whose detector window did not change the release, reached 23.1 m there and 1.63 m on `t113` against `B`'s 2.56 m. Repetitions within one round agree because the lanes then run the same mix of variants, so the scheduler times the asynchronous coarse jobs alike, but the take-off of a slow or mid bag is bimodal between rounds. The coarse job takes a median of 3 ms and at most 18 ms in the VIO's measure (`job` of `vio_delayed_marg.csv`), so running it synchronously, `vio_gs_dm_async` false, fits the 54 ms frame period and removes the scheduler from the outcome, which round 7 tests.

## 9. Round 6, the finalists with the rows on, two repetitions

Build `abl4`, written to `/ws/logs/slam_ablation/r6/`. `F1_B_rows` is the NFR mapper with its rows on, the fold at the coarse convergence, $\mathbf{T}_{mw}$ off and the VIO tolerance of $10^{-3}$, `F3_A_rt` the same estimator with the real time local inertial BA following the window, `F4_B_r02_rows` adds the anchor of 0.2 m/s to `F1`, and `master`, `base` and `B` were run on the bags they had not met.

Output error RMS (m), two repetitions.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `F1_B_rows` | 1.84, 2.22 | 34.2, 2.13 | 3.57, 3.52 | 24.8, 1.12 | 2.06, 2.12 | 1.27, 1.30 | 1.30, 1.30 |
| `F3_A_rt` | 2.86, 2.86 | 3.06, 3.04 | 2.72, 3.14 | 19.5, 19.5 | 2.64, 2.64 | 1.39, 1.39 | 1.38, 1.38 |
| `F4_B_r02_rows` | 3.36, 1.92 | 25.3, 48.0 | 3.50, 3.89 | 1.68, 1.69 | 1.19, 2.00 | 0.97, 0.98 | 1.31, 1.29 |
| `base` | 4.35 | 17.1 | | 4.06 | | | |
| `master` | 5.0 | 44.7 | | 28.3 | | | |

Every finalist met both real time budgets, a VIO `measure` p95 of at most 11 ms and a mapper p95 of at most 156 ms for the NFR variants and 333 ms for the local inertial BA. Every finalist also failed at least one replay of `t108` or `t111` at 19 to 48 m, and a repetition of the same variant could land in either mode, `F1_B_rows` reaching 34.2 and 2.13 m on `t108` and 24.8 and 1.12 m on `t111`. No mapper or anchor removed the bimodal take-off.

## 10. Round 7, the coarse jobs run synchronously

`B_sync` and `F1_sync` are `B` and `F1_B_rows` with `vio_gs_dm_async` false, two repetitions on the seven bags, written to `/ws/logs/slam_ablation/r7/`.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `B_sync` error RMS (m) | 3.36, 3.36 | 1.95, 1.95 | 3.38, 3.38 | 1.60, 1.07 | 2.31, 2.31 | 0.927, 0.927 | 1.37, 1.42 |
| `F1_sync` error RMS (m) | 3.32, 3.32 | 1.89, 1.89 | 2.62, 2.58 | 1.24, 1.18 | 2.15, 2.34 | 1.01, 0.989 | 1.43, 1.44 |
| `B_sync` $R_\text{win}[-1, 2]$ | 0.27 | 0.26 | 0.14 | 0.28 | 0.24 | 0.20 | 0.87, 0.90 |
| `B_sync` $R_\text{win}[2, 5]$ | 0.64 | 1.31 | 0.12 | 1.13 | 1.02 | 0.53 | 0.97, 0.94 |

What round 7 established.

1. Synchronous coarse jobs removed every failure. No replay of the 28 exceeded 3.4 m, `t108` reaching 1.9 m against 2.1 to 48 m in round 6 and `t111` 1.1 to 1.6 m against 1.1 to 25 m, and the repetitions agreed within 0.5 m. The asynchronous job is solved on a snapshot of the window and installed at a later frame, after the window has moved, and in a take-off whose window changes fast between those frames the late installation is what made the outcome depend on the scheduler.
2. The cost is small. The VIO's `measure` p95 stayed at 5.5 to 11.8 ms against the frame period of 54 ms, since the coarse job takes at most 18 ms and runs only during the coarse phase.
3. The NFR mapper's rows added a little, `F1_sync` averaging 1.96 m over the seven bags against 2.09 m for `B_sync`, and it held its map's scale error at 0.04 to 0.18 and its tilt p95 at 0.9 to 3.7°, with a mapper p95 of 69 to 146 ms.
4. The slow take-off still loses most of its scale over $[-1, 2]$ s, $R_\text{win}$ of 0.14 to 0.29, and `t110` recovers only after 5 s. The scale now converges in every take-off, later in the slow ones, and the remaining error of 2.3 to 3.4 m on the slow bags is formed there.

## 11. Round 8, the visual side of the take-off on the synchronous estimator

Three configuration only changes of `B_sync`, one replay each, written to `/ws/logs/slam_ablation/r8/`, motivated by the shallow and sparse first landmarks of `takeoff_scale_initialisation.md` §4.2 and §14.6. `Bs_tri02` raises `vio_min_triangulation_dist` from 0.05 to 0.2 (in the units of the window, the baseline a new landmark needs), `Bs_par2` raises `vio_min_triangulation_parallax_deg` from 0.9 to 2.0°, and `Bs_obs1` doubles `vio_obs_std_dev` to 1.0 px.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `B_sync` (round 7) | 3.36 | 1.95 | 3.38 | 1.07 to 1.60 | 2.31 | 0.927 | 1.37 to 1.42 |
| `Bs_tri02` | 1.80 | 15.6 | 2.82 | 1.18 | 2.06 | 0.531 | 1.47 |
| `Bs_obs1` | 1.86 | 18.4 | 3.61 | 0.792 | 1.49 | 0.656 | 1.39 |
| `Bs_par2` | 3.27 | 19.8 | 1.94 | 31.8 | 15.5 | 1.82 | 6.2 |
| `Bs_tri02` $R_\text{win}[-1, 2]$ | 0.28 | 0.58 | 0.24 | 0.40 | 0.43 | 0.67 | 0.89 |

What round 8 established.

1. The larger triangulation baseline lifted every slow and mid take-off, $R_\text{win}[-1, 2]$ of 0.24 to 0.67 against 0.14 to 0.28 for `B_sync`, and lowered the error on six of the seven bags, which supports the account that the first landmarks, triangulated from a few centimetres of climb, are what shrink the window.
2. Every visual change broke `t108`, 15.6 to 19.8 m against 1.95 m. In each, the coarse phase failed its convergence test, ran to the delay at 10.9 s and folded on the clock at 15.6 s, against convergence and a fold at 5.2 s for `B_sync`, and the window's scale fell to 0.39 to 0.70 over $[5, 10]$ s while the coarse jobs kept re-deciding it. A long coarse phase is the failure, as in `takeoff_scale_initialisation.md` §14.7, so round 10 bounds it, with an easier convergence test (`vio_gs_dm_coarse_converge_step` 0.02 and `_count` 3) and a shorter delay (`vio_gs_dm_delay` 100).
3. The parallax of 2° starved the window of landmarks and failed two bags, and is rejected.

## 12. Round 9, the ORB-SLAM3 style map on the synchronous estimator

`A_rt_sync` and `A_dec_rt_sync` are the real time local inertial BA following the window, with the rows on and off, on the estimator of `B_sync`, one replay each, written to `/ws/logs/slam_ablation/r9/`.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `A_dec_rt_sync` error (m) | 3.36 | 1.95 | 3.38 | 1.60 | 2.31 | 0.927 | 1.42 |
| `A_rt_sync` error (m) | 3.32 | 2.38 | 3.66 | 1.00 | 2.38 | 1.02 | 1.57 |
| `A_rt_sync` map scale error | 0.19 | 0.07 | 0.09 | 0.05 | 0.05 | 0.10 | 0.06 |
| `A_rt_sync` map tilt p95 (°) | 1.7 | 0.7 | 2.8 | 1.6 | 1.5 | 2.4 | 1.9 |
| `A_rt_sync` mapper busy p95 (ms) | 76 | 278 | 145 | 322 | 319 | 99 | 241 |

With its rows off, the local inertial BA left the window exactly as the NFR mapper does, `A_dec_rt_sync` reproducing `B_sync` on every bag, so the synchronous estimator is deterministic. With its rows on it neither improved nor harmed the window, 2.19 m on average against 1.96 m for `F1_sync`. Its map held scale and gravity as well as the NFR mapper's, a scale error of 0.05 to 0.19 against 0.04 to 0.18 and a tilt p95 of 0.7 to 2.8° against 0.9 to 3.7°, at twice the cost, a busy p95 above the 300 ms budget on `t111` and `t113`.

## 13. Round 10, combinations of the visual changes

One replay each on `abl4`, written to `/ws/logs/slam_ablation/r10/`. The three variants that bound the coarse phase were written with no configuration file in the first pass, through a failed edit of `make_configs.py`, and ran again in `/ws/logs/slam_ablation/r10b/`. The runner now refuses a missing configuration.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `Bs_tri03`, baseline 0.3 | 1.17 | 11.4 | 1.07 | 1.28 | 1.69 | 1.04 | 1.60 |
| `Bs_tri02_obs1`, baseline 0.2 and 1 px | 1.95 | 2.89 | 5.65 | 0.865 | 1.71 | 0.711 | 1.59 |
| `F1s_tri02`, baseline 0.2 with the NFR rows | 1.92 | 21.1 | 4.51 | 1.12 | 1.43 | 0.537 | 1.46 |
| `As_tri02`, baseline 0.2 with the local inertial BA rows | 7.09 | 22.3 | 3.06 | 1.33 | 2.36 | 0.512 | 1.46 |

The visual changes lifted the slow and mid take-offs further, $R_\text{win}[-1, 2]$ of 0.33 to 0.81 for `Bs_tri02_obs1` against 0.14 to 0.28 for `B_sync`, and each of them failed or nearly failed one bag, `t108` or `t110`, wherever the coarse phase ran to its delay of 10 to 11 s without converging. None was as robust as `B_sync` and `F1_sync` of round 7, whose worst bag was 3.4 m.

Bounding the coarse phase, `/ws/logs/slam_ablation/r10b/`, one replay each.

| Variant | `t106` | `t108` | `t110` | `t111` | `t113` | `t114` | `t118` |
|---|---|---|---|---|---|---|---|
| `Bs_cc`, convergence step 0.02 and count 3 | 3.21 | 2.01 | 4.35 | 0.983 | 2.38 | 0.832 | 1.81 |
| `Bs_tri02_cc`, the same with the baseline 0.2 | 1.73 | 4.39 | 2.82 | 1.29 | 2.07 | 0.54 | 2.32 |
| `Bs_tri02_d100`, delay 100 with the baseline 0.2 | 4.11 | 2.84 | 4.83 | 2.55 | 8.51 | 2.68 | 1.54 |

The easier convergence test folded `t108` at 4.0 s and rescued it, 4.39 m against 15.6 m for `Bs_tri02`, and folded `t118` at 2.7 s, too early, 2.32 m against 1.47 m. The shorter delay worsened five bags, since it moves the end of the coarse phase into the delayed phase rather than ending the period. With the baseline of 0.2, the easier convergence gave a mean of 2.17 m and a worst bag of 4.39 m against 2.09 and 3.38 m for `B_sync`, so it trades robustness for a better slow take-off.

## 14. Round 11, the rows on the synchronous estimator are still not reproducible

`/ws/logs/slam_ablation/r11/`, one replay each. A third repetition of `F1_sync` failed two bags that round 7 had held, 10.8 m on `t110` and 11.6 m on `t113` against 2.6 and 2.2 m, while `F1s_tri02_cc`, `F1_sync` with the baseline of 0.2 and the easier convergence test, reached 1.64, 2.63, 2.08, 0.715, 1.35, 0.618 and 2.40 m on `t106`, `t108`, `t110`, `t111`, `t113`, `t114` and `t118`. With the rows on the mapper's poses enter the window at the frame after the mapper publishes them, so the mapper's timing still enters the outcome even with synchronous coarse jobs, and a variant with its rows on needs several repetitions before it can be judged. Round 12 repeats `F1s_tri02_cc` twice and the decoupled `B_sync` and `Bs_tri02_cc` once more, across rounds.

## 15. Round 12, frames dropped under load make every replay load dependent

`/ws/logs/slam_ablation/r12/`. The decoupled `B_sync`, deterministic between its two repetitions of round 7, reached 3.94, 1.39, 7.04, 13.4, 21.1, 1.04 and 6.01 m on `t106`, `t108`, `t110`, `t111`, `t113`, `t114` and `t118`, against 3.36, 1.95, 3.38, 1.07 to 1.60, 2.31, 0.93 and 1.37 to 1.42 m there, with an identical `config.json` and the same build. The replay of `t113` in round 12 delivered 1,204 frames to the estimator against 1,255 in round 7 (`of_frame.csv` and `vio_state.csv` agreeing in each), with 157 gaps between frames above 60 ms against 117. Images are therefore dropped before the optical flow, in the ROS transport of the replay, by an amount that depends on the load of the other lanes, and every variant, with or without the rows and with synchronous coarse jobs, sees a slightly different input in each round. Repetitions within a round agree because the lanes then run the same mix. This is also the condition of an edge device, where frames are lost under load, so the comparison of §16 pools every replay of a variant across rounds and counts the replays that fail, above 5 m of error RMS.

`Bs_tri02_cc` reached 1.41, 1.73, 2.11, 0.91, 3.88, 0.547 and 1.94 m in round 12, close to its replay of round 10, and `F1s_tri02_cc` 1.04 and 1.16, 2.17 and 9.27, 2.62 and 2.26, 1.71 and 34.7, 1.96 and 1.63, 0.644 and 0.539, 1.71 and 1.81 m in its two repetitions, so the rows on gave the lowest typical error and the worst failures.

## 16. The comparison of all candidates

Every replay of each candidate across the rounds that ran it is pooled, so that the load dependent loss of frames of §15 counts against every candidate alike. A metric over bags is the mean, or the worst, of the per bag medians, and the two rows on failures count single replays. Produced on 2026-11-26 by `/ws/scratch/ablation/final_table.py`, written to `/ws/logs/slam_ablation/final_table.md`. `wt + Tmw off` and the fixed ORB-SLAM3 prototype of round 1 ran only on the four bags of round 1, without `t106`, `t108` and `t111`.

| Requirement | Metric | master (runs 7, bags 7) | wt base (runs 7, bags 7) | wt + Tmw off (runs 4, bags 4) | ORB-SLAM3 LIBA proto fixed (runs 4, bags 4) | B (NFR, async) (runs 19, bags 7) | F1_sync (NFR rows, sync) (runs 21, bags 7) | B_sync (NFR dec, sync) (runs 21, bags 7) | A_rt_sync (LIBA rows, sync) (runs 7, bags 7) | F1s_tri02_cc (NFR rows) (runs 21, bags 7) | Bs_tri02_cc (NFR dec) RECOMMENDED (runs 28, bags 7) | As_dec_tri02_cc (LIBA dec) (runs 7, bags 7) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 window scale and gravity | R_win[-1,2] slow+mid, min | 0.132 | 0.129 | 0.135 | 0.135 | 0.146 | 0.135 | 0.135 | 0.135 | 0.17 | 0.163 | 0.152 |
|  | R_win[-1,2] fast, min | 0.29 | 0.25 | 0.873 | 0.879 | 0.241 | 0.23 | 0.263 | 0.27 | 0.746 | 0.767 | 0.591 |
|  | R_win[2,5] slow+mid, min | 0.1 | 0.0902 | 0.0763 | 0.0763 | 0.0992 | 0.111 | 0.115 | 0.115 | 0.233 | 0.193 | 0.292 |
|  | window 4 s scale error, mean | 1.18 | 0.147 | 0.527 | 0.611 | 0.256 | 0.0794 | 0.0888 | 0.0901 | 0.063 | 0.0655 | 0.111 |
|  | window tilt p95 (deg), max | 12.4 | 2.39 | 1.64 | 1.54 | 2.79 | 2.12 | 2.17 | 2.09 | 2.44 | 2.27 | 6.08 |
| 1 map scale and gravity | map 4 s scale error, mean | – | 0.187 | 0.345 | 0.209 | 0.265 | 0.0806 | 0.0886 | 0.0865 | 0.0762 | 0.0716 | 0.0936 |
|  | map 4 s scale error, max | – | 0.393 | 0.987 | 0.316 | 0.979 | 0.178 | 0.182 | 0.191 | 0.114 | 0.113 | 0.209 |
|  | map tilt p95 (deg), mean | – | 3.33 | 5.25 | 2.22 | 2.42 | 1.8 | 1.79 | 1.81 | 1.42 | 1.42 | 2.31 |
|  | map tilt p95 (deg), max | – | 4 | 12 | 3.76 | 4.04 | 3.64 | 3.84 | 2.75 | 2.11 | 2.28 | 4.35 |
| 2 mapper real time | busy median (ms), mean | 68.3 | 215 | 219 | 235 | 58.4 | 55.9 | 57.7 | 48.3 | 55 | 56.5 | 46.9 |
|  | busy p95 (ms), max | 401 | 826 | 796 | 646 | 126 | 128 | 123 | 322 | 116 | 122 | 305 |
|  | cycles over 300 ms, mean fraction | 0.0362 | 0.303 | 0.279 | 0.321 | 0 | 0 | 0 | 0.0236 | 0 | 0 | 0.0129 |
| 3 VIO real time | measure p95 (ms), max | 23.9 | 41.6 | 38.9 | 31 | 8.41 | 10.5 | 11.4 | 11.6 | 11.4 | 11 | 11 |
|  | frames over 54 ms, mean fraction | 0.000128 | 0.00709 | 0.00607 | 0.00978 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
|  | converged fraction, mean | 0.677 | 0.335 | 0.346 | 0.285 | 0.818 | 0.797 | 0.804 | 0.799 | 0.784 | 0.79 | 0.807 |
| 4 take-off convergence | first free coarse (s) slow+mid, max | 5.48 | 5.43 | 3.16 | 2.59 | 5.08 | 4.67 | 4.67 | 4.67 | 4.84 | 5.19 | 4.33 |
|  | error RMS slow (m), mean | 49.2 | 3.94 | 5.66 | 5.48 | 2.28 | 2.31 | 2.56 | 2.66 | 1.35 | 1.45 | 1.76 |
|  | error RMS mid (m), mean | 28.2 | 4.07 | 1.84 | 1.65 | 12.8 | 1.76 | 1.95 | 1.69 | 1.67 | 2.1 | 8.11 |
|  | error RMS fast (m), mean | 23.8 | 9.91 | 1.79 | 1.07 | 13.1 | 1.66 | 1.68 | 1.97 | 2.22 | 2.58 | 1.93 |
| output | error RMS all bags (m), mean | 36 | 5.68 | 3.74 | 3.42 | 8.37 | 1.97 | 2.13 | 2.19 | 1.69 | 1.96 | 3.63 |
|  | runs over 5 m, fraction | 0.86 | 0.29 | 0.25 | 0.25 | 0.21 | 0.14 | 0.19 | 0.00 | 0.10 | 0.04 | 0.14 |
|  | error RMS, worst single run (m) | 132 | 17.1 | 9.93 | 10.4 | 24.8 | 11.6 | 21.1 | 3.66 | 34.7 | 5.31 | 14 |
|  | error RMS all bags (m), worst | 132 | 17.1 | 9.93 | 10.4 | 24.8 | 3.32 | 3.38 | 3.66 | 2.63 | 3.18 | 14 |
|  | error max (m), worst | 603 | 31.1 | 16.3 | 17.2 | 39.9 | 13.3 | 9.76 | 8.65 | 6.09 | 7.85 | 22.5 |
|  | sim3 scale 30 s, mean | 4.97 | 1.14 | 2.64 | 3.4 | 1.41 | 1.03 | 1.05 | 1.06 | 0.998 | 0.987 | 1.03 |

What the comparison establishes, by requirement.

1. Scale and gravity. With the output taken from the window, every NFR candidate of the synchronous family and `A_rt_sync` kept the window's scale error on 4 s intervals at 0.06 to 0.09 in log scale and its tilt p95 at 2.1 to 2.4°, and the map's scale error at 0.07 to 0.09 and its tilt p95 at 1.4 to 1.8° on average and at most 2.1 to 3.8°. `As_dec_tri02_cc` reached 6.1° in the window and 4.4° in the map, in its replay of `t111` that failed at 14 m. The working tree's mapper reached 0.19 and 3.3°, and the NFR mapper on the recommended estimator 0.07 and 1.4°.
2. Mapper real time. The NFR mapper had a busy p95 of at most 116 to 128 ms in every candidate and never exceeded the 300 ms keyframe period, against 826 ms for the working tree's mapper and 401 ms for master's. The real time local inertial BA reached 305 to 322 ms.
3. VIO real time. The step tolerance of $10^{-3}$ held the VIO's `measure` p95 at 8 to 12 ms against the 54 ms frame period in every candidate, against 41.6 ms in the working tree and 23.9 ms in master, and no frame of any candidate exceeded the period.
4. Take-off. Synchronous coarse jobs removed the bimodal failures of the asynchronous ones, and the triangulation baseline of 0.2 with the easier convergence test lowered the slow bags' error to 1.45 m against 2.56 m for `B_sync` and 3.94 m for the working tree. The scale still converges late in slow take-offs, $R_\text{win}[-1, 2]$ of 0.15 to 0.17 at worst on the slow and mid bags, recovering by 5 s.
5. Robustness. `Bs_tri02_cc`, the decoupled NFR mapper on the synchronous estimator with the triangulation baseline of 0.2 and the easier convergence test, failed one of 28 replays, at 5.31 m, against 86 % of master's replays and 29 % of the working tree's. Turning the rows on gave the lowest typical error, `F1s_tri02_cc` at 1.69 m, but a replay of 34.7 m and a failure rate of 10 %, since the mapper's timing then enters the window.

## 17. The changes tested and their mathematics

The rounds above name their candidates by the suffixes of `/ws/scratch/ablation/make_configs.py`. This section lists every change those suffixes stand for, grouped by the part of the system it acts on, and states the mathematics of each in the notation of `doc/VIO.md` §3.2.8 to §3.3, so that a result can be read against the mechanism that produced it. The code of the five changes that needed new code is in `../plans/vislam_ablation.md` §4, and every other change is a configuration value of the working tree's code. Values are those of `data/sitl_config_vo.json` on 2026-11-26 unless a variant overrides them.

### 17.1 Notation and identities

$\mathbf{T}_k = (\mathbf{R}_k, \mathbf{p}_k)$ is the window's pose of state or keyframe $k$ in its stored world, $\mathbf{v}_k$ its velocity, $\mathbf{T}^\ast_k$ the mapper's pose of the same keyframe, $s = e^{\sigma}$ the scale of the gravity and scale block and $\mathbf{g}_D = |\mathbf{g}| \mathbf{d}$ its gravity vector (`doc/VIO.md` §3.3.1). $\text{se3\_logd}$ is the decoupled logarithm of `include/basalt/utils/ba_utils.h`, which returns the translation difference and the rotation logarithm. $\mathbf{e}_z$ is the third unit vector. For a residual $\mathbf{r}$ of covariance $\mathbf{\Sigma}$ the cost is $\frac{1}{2} \mathbf{r}^\top \mathbf{\Sigma}^{-1} \mathbf{r}$, and a weight $w$ written alone means $\mathbf{\Sigma}^{-1} = w \mathbf{I}$.

The following identities are used.

(I1) First order propagation of variance. For a scalar $y = f(x)$ of a Gaussian $x$, $\text{var}(y) \approx f'(x)^2 \, \text{var}(x)$. Standard, and the form `DelayedMargJob::Coarse` uses for the marginal variance of the log scale.

(I2) Marginal variance from the information matrix. For a Gaussian of information $\mathbf{H}$, the variance of coordinate $i$ is $(\mathbf{H}^{-1})_{ii} = \mathbf{e}_i^\top \mathbf{H}^{-1} \mathbf{e}_i$, which `Coarse` evaluates by one LDLT solve against $\mathbf{e}_i$.

(I3) Fixing coordinates of a linear system. Splitting the unknowns into a free set $F$ and a fixed set $X$ held at zero increment, the minimiser of $\frac{1}{2} \boldsymbol{\delta}^\top \mathbf{H} \boldsymbol{\delta} + \mathbf{b}^\top \boldsymbol{\delta}$ subject to $\boldsymbol{\delta}_X = \mathbf{0}$ is $\boldsymbol{\delta}_F = -\mathbf{H}_{FF}^{-1} \mathbf{b}_F$. Substituting $\boldsymbol{\delta}_X = \mathbf{0}$ removes every term containing $\mathbf{H}_{FX}$, $\mathbf{H}_{XX}$ and $\mathbf{b}_X$, and setting the gradient in $\boldsymbol{\delta}_F$ to zero gives the result. Zeroing the rows and columns of $X$ and setting their diagonal to one yields the same $\boldsymbol{\delta}_F$ with a matrix of the full size.

(I4) Information of a scalar parameter in a linear residual. For $\mathbf{r} = \mathbf{a} \, \eta + \mathbf{c}$ with covariance $\mathbf{\Sigma}$, the information on $\eta$ is $\mathbf{a}^\top \mathbf{\Sigma}^{-1} \mathbf{a}$. It follows from differentiating the cost twice in $\eta$.

### 17.2 Coupling between the map and the window

Two mechanisms let the mapper act on the estimator, and the round 1 variants `tmwoff` and `decoupled` remove them one after the other.

1. The output correction $\mathbf{T}_{mw}$, switched off by `vio_global_map_drift_pos_std` 0 (the variants `tmwoff`, `decoupled`, every name ending in `_tmwoff`, and every variant built on `A`, `Aown`, `B` or `F`). With it on, the estimator fits a translation $\mathbf{t}$ and a yaw $\psi$ such that $\mathbf{T}_{mw} = (\mathbf{R}_z(\psi), \mathbf{t})$ carries the window's keyframes onto the mapper's, minimising over the $N$ shared keyframes, with $\sigma_p$ = 0.15 m and $\sigma_R$ = 0.11° each multiplied by $\sqrt{N}$ (`doc/VIO.md` §3.2.10),

$$\mathbf{r}_k = \text{se3\_logd}(\mathbf{T}^{\ast -1}_k \mathbf{T}_{mw} \mathbf{T}_k),$$

and every published pose is $\mathbf{T}_{mw} \mathbf{T}_k$. Off, $\mathbf{T}_{mw}$ stays the identity and the output is the window's pose. The fit runs only with the VI or LIBA mapper, so it is inert in `nfr`, whose name does not mark it off. Its effect on the output is therefore exactly the departure of the mapper's world from the window's, which is why it worsened the output wherever the map's scale or position drifted from the window's (§2 item 1).

2. The local map rows, switched off by `vio_local_map_pos_std` 0 (the suffix `_dec`, the variant `decoupled`, and `B` with every variant built on it unless it turns them back on). They are on, at 0.15 m and 0.11°, in the working tree's configuration and therefore in every variant that does not set the key to 0, which includes `base`, `tmwoff`, `nfr`, `B_nfr_fold` and every `A` variant without `_dec`, and the `B` family turns them back on in the variants with `_rows`, `F1` and `F4`. With them on, every pair $(i, j)$ of the $N$ keyframes shared with the map adds to the window's objective, with both variances multiplied by $N^2$ (`doc/VIO.md` §3.2.9),

$$\hat{\mathbf{T}}_{ij} = \mathbf{T}^{\ast -1}_i \mathbf{T}^\ast_j,$$

$$\mathbf{r}_{ij} = \text{se3\_logd}(\hat{\mathbf{T}}_{ij} \, \mathbf{T}_j^{-1} \mathbf{T}_i (s)),$$

where $\mathbf{T}_j^{-1} \mathbf{T}_i (s)$ has its translation multiplied by $s$. The rows are relative, so they carry the map's scale and tilt into the window but not its position and yaw. They are not marginalised, and each frame solves them at whatever map poses were published before it, so the time at which the mapper finishes a cycle enters the window's solution (§14, §15).

### 17.3 The level two mappers

Three mappers were compared, all fed the same keyframes by the estimator.

1. The working tree's visual inertial mapper, `LocalMapperVI`, with Change 8 of `../plans/local_mapper_vislam.md` (variant `base` and its relatives). It optimises up to 30 keyframes with visual and preintegrated inertial residuals and applies a closed form scale step $s_m$ of variance $\text{var}(\ln s_m)$. Change 8 applies the step only when it is significant and bounds it, with $n_\sigma$ = `local_mapper_vi_scale_min_sigmas` = 2 and $\Delta_m$ = `local_mapper_vi_scale_step_max` = 0.05,

$$|\ln s_m| \geq n_\sigma \sqrt{\text{var}(\ln s_m)},$$

$$\ln s_\text{applied} = \text{clamp}(\ln s_m, -\Delta_m, \Delta_m),$$

and adds a prior of $\sigma_v$ = `local_mapper_vi_vel_prior_std` = 0.3 m/s on every keyframe velocity towards the estimator's velocity $\mathbf{v}^\text{vio}_k$ rotated into the map's world,

$$E_v = \frac{1}{2 \sigma_v^2} \sum_k |\mathbf{v}_k - \mathbf{v}^\text{vio}_k|^2.$$

The variant `noc8` sets all three keys to 0, which applies every step unbounded and removes the prior.

2. The NFR mapper, `LocalMapper` (`local_mapper_type` NFR, variants `nfr*`, `B*`, `F1*`, `F4*`), after Usenko et al. [3]. It holds no inertial residual. From each marginalisation packet of the window it recovers, by non linear factor recovery, relative pose factors between keyframes and roll pitch factors on single keyframes, whose information is that of the window's marginal prior projected onto the factor (`include/basalt/utils/nfr.h`). With $\tilde{\mathbf{T}}_{ij}$ and $\tilde{\mathbf{R}}_i$ the window's values at marginalisation,

$$\mathbf{r}^\text{rel}_{ij} = \text{Log}(\tilde{\mathbf{T}}_{ij}^{-1} \mathbf{T}^{\ast -1}_i \mathbf{T}^\ast_j),$$

$$\mathbf{r}^\text{rp}_i = \left[ \tilde{\mathbf{R}}_i \mathbf{R}^{\ast\top}_i (-\mathbf{e}_z) \right]_{xy},$$

the second being `rollPitchError`, the horizontal part of the measured up vector seen through the map's rotation. The map's bundle adjustment adds these to its reprojection residuals. The relative translations of $\tilde{\mathbf{T}}_{ij}$ carry the window's scale and the roll pitch factors its gravity, so the map inherits both, and `LocalMapper::ApplyGravityScaleCorrection` applies every correction $(\mathbf{Q}, s_c)$ of the gravity and scale log to the map by $\mathbf{R} \leftarrow \mathbf{Q} \mathbf{R}$, $\mathbf{p} \leftarrow s_c \mathbf{Q} \mathbf{p}$ and the inverse distances divided by $s_c$ (`doc/VIO.md` §3.3.6).

3. ORB-SLAM3's local inertial bundle adjustment [5] in place of the optimisation of `LocalMapperVI`, the prototype of Change 9 of `../plans/local_mapper_vislam.md` (variants `liba_*`, `A*`, `F3`). The newest $N_d$ keyframes are free in pose, velocity and both biases, with $N_d$ = 25 when the newest keyframe sees more than 75 of the map's landmarks and 10 otherwise. Their predecessor is fixed in pose, the remaining keyframes of the map are fixed in pose as anchors, and the preintegrated factor from the predecessor into the window enters with its information multiplied by $10^{-2}$, which the prototype realises by integrating that interval with $10^2$ times the noise covariance. Change 8's keys are 0 under it, and the visual residual is weighted as ORB-SLAM3's level 0, $\sigma$ = `mapper_obs_std_dev` = 1 px with a Huber threshold of $\sqrt{5.991}$ = 2.4477. Four further changes were tested around it.

   1. Following the window, `local_mapper_vi_follow_corrections` (`../plans/vislam_ablation.md` §4 items 2 and 3, all `liba_follow_*` and `A*` variants). A new keyframe is seeded by the estimator's motion since the newest keyframe the map holds, brought to the map's epoch by the correction log, $\mathbf{T} \leftarrow (\mathbf{Q} \mathbf{R}, s_c \mathbf{Q} \mathbf{p})$ and $\mathbf{v} \leftarrow s_c \mathbf{Q} \mathbf{v}$, and not by the map's own inertial prediction, so that the map's scale is the window's. The variants `liba_own_*` and `Aown_*` keep the map's own metric world instead.
   2. The free column solve (§4 item 4 of the plan, every LIBA variant from round 1). Each Levenberg-Marquardt step solves $(\mathbf{H}_{FF} + \lambda \, \text{diag}(\mathbf{H}_{FF})) \boldsymbol{\delta}_F = -\mathbf{b}_F$ over the free set $F$ only, which by (I3) is the step of the prototype's zeroed rows, at the cost of the window rather than of the whole map.
   3. The real time settings, suffix `_rtmap` and every `_rt` LIBA variant. At most 4 iterations (`local_mapper_vi_liba_iterations`), an end of the iterations once the largest component of $\boldsymbol{\delta}_F$ falls below $10^{-3}$ (`local_mapper_vi_liba_converge_step`), a map capacity of 27 keyframes (`local_mapper_max_local_map_size`), which with a window of 25 leaves the predecessor and one anchor, and 4 threads.
   4. The thread cap, `local_mapper_max_threads` (§4 item 5 of the plan, variant `base_thr4` and the `_rtmap` settings). The mapping thread runs inside a `tbb::task_arena` of that many threads, so that its parallel loops use at most that many cores. It changes no equation.

### 17.4 The gravity and scale period of the window

The take-off candidates act on the coarse phase of `doc/VIO.md` §3.3.4, in which a job solves DM-VIO's coarse inertial problem over the keyframe chain while the block is held in the window. The changes are stated against that problem, so it is written first, as `DelayedMargJob::Coarse` implements it in `include/basalt/vi_estimator/delayed_marginalisation.h`.

The unknowns are the gravity tilt $\boldsymbol{\delta}_\theta \in \mathbb{R}^2$, a relative scale increment $\eta$ with $s = s_0 (1 + \eta)$ around the block's scale $s_0$ at the snapshot, one gyroscope bias $\mathbf{b}_g$, one accelerometer bias $\mathbf{b}_a$ and the metric velocity $\mathbf{u}_k$ of every keyframe of the chain. The keyframe poses are held at the window's values. Each span from keyframe $a$ to keyframe $b$ of duration $T$ carries the preintegrated measurements $\Delta\hat{\mathbf{p}}$, $\Delta\hat{\mathbf{R}}$, $\Delta\hat{\mathbf{v}}$, their bias Jacobians $\mathbf{J}_g$ and $\mathbf{J}_a$ and covariance $\mathbf{C}_{ab}$, and contributes the residual of GTSAM's `ImuFactor`, with $\mathbf{c} = \mathbf{J}_g \mathbf{b}_g + \mathbf{J}_a \mathbf{b}_a$ split into its position, rotation and velocity parts $\mathbf{c}_p$, $\mathbf{c}_R$ and $\mathbf{c}_v$,

$$\mathbf{r}_p = \mathbf{R}_a^\top \left( s (\mathbf{p}_b - \mathbf{p}_a) - \mathbf{u}_a T - \frac{1}{2} \mathbf{g}_D T^2 \right) - (\Delta\hat{\mathbf{p}} + \mathbf{c}_p),$$

$$\mathbf{r}_R = \text{Log}\left( \text{Exp}(\mathbf{c}_R) \, \Delta\hat{\mathbf{R}} \, \mathbf{R}_b^\top \mathbf{R}_a \right),$$

$$\mathbf{r}_v = \mathbf{R}_a^\top (\mathbf{u}_b - \mathbf{u}_a - \mathbf{g}_D T) - (\Delta\hat{\mathbf{v}} + \mathbf{c}_v).$$

The span is whitened by the lower Cholesky factor $\mathbf{L}_{ab}$ of its covariance augmented by the noise of the two held positions, $\sigma_c$ being the held position deviation of item 5 below,

$$\mathbf{S}_{ab} = \mathbf{C}_{ab} + \text{diag}(2 s_0^2 \sigma_c^2 \mathbf{I}_3, \mathbf{0}, \mathbf{0}),$$

and the job minimises, with a tilt prior $w_\theta$ towards the initial gravity direction and bias priors of $\sigma_g$ = 0.002 rad/s and $\sigma_a$ = 0.05 m/s² centred on the biases $\bar{\mathbf{b}}_g$ and $\bar{\mathbf{b}}_a$ of the last stationary state,

$$E_c = \frac{1}{2} \sum_{(a, b)} |\mathbf{L}_{ab}^{-1} \mathbf{r}_{ab}|^2 + \frac{w_\theta}{2} |\mathbf{r}_\theta|^2 + \frac{1}{2 \sigma_g^2} |\mathbf{b}_g - \bar{\mathbf{b}}_g|^2 + \frac{1}{2 \sigma_a^2} |\mathbf{b}_a - \bar{\mathbf{b}}_a|^2.$$

The scale is released only when its marginal variance at the solution is below $\sigma^2_\text{max}$ = `vio_gs_dm_coarse_scale_var` = 0.1. Since $\ln s = \ln s_0 + \ln(1 + \eta)$, the derivative of $\ln s$ in $\eta$ is $\frac{1}{1 + \eta}$, and (I1) with (I2) give

$$\text{var}(\ln s) = \frac{(\mathbf{H}^{-1})_{\eta\eta}}{(1 + \eta)^2}.$$

Otherwise the problem is solved again with $\eta$ held at 0. A released scale changes the block's log scale by the clamped step, $\Delta_c$ = `vio_gs_dm_coarse_step_max` = 0.1,

$$\sigma_\text{new} = \sigma_0 + \text{clamp}(\ln s - \sigma_0, -\Delta_c, \Delta_c).$$

The changes tested on this phase follow.

1. Synchronous coarse jobs, `vio_gs_dm_async` false (prefix `Bs_`, `As_`, `F1s_` and suffix `_sync`). The job of marginalisation $k$ is solved on a snapshot of the window at $k$. Asynchronously it runs on a worker and is installed at marginalisation $k + 1$, after the window has solved one more frame without it, at a time set by the scheduler. Synchronously it runs in the VIO thread and is installed at $k$, so the snapshot and the installation see the same window. The equations are unchanged. The coarse job took a median of 3 ms and at most 18 ms, inside the 54 ms frame period (§8 item 3).

2. The convergence test, `vio_gs_dm_coarse_converge_step` $\varepsilon$ and `vio_gs_dm_coarse_converge_count` $K$ (suffix `_cc`). A counter $c$ counts consecutive installations that released the scale with a small step,

$$c_k = \begin{cases} c_{k-1} + 1 & \text{if the scale was released and } |\sigma_\text{new} - \sigma_0| \leq \varepsilon, \\ 0 & \text{otherwise,} \end{cases}$$

and the coarse phase ends once $c_k \geq K$ rather than at the delay. The working tree has $\varepsilon$ = 0.01 and $K$ = 5, and `_cc` has $\varepsilon$ = 0.02 and $K$ = 3, which ends a coarse phase whose scale has settled to within 2 % over three installations.

3. The fold at convergence, `vio_gs_fold_at_convergence` (§4 item 1 of the plan, every variant whose name carries `fold`, `A`, `B` or `F`). Without it the end of the coarse phase starts the delayed phase, in which the block is free in the window and the period folds `vio_gs_duration_s` = 5 s after the first delayed installation. With it, a coarse phase that ended by the test of item 2 forces one readvance of the delayed store at the final block, and the marginalisation that installs it folds the period at once. The fold conditions the square root prior on the block's current value. Writing the prior as $|\mathbf{J}_x \boldsymbol{\delta}_x + \mathbf{J}_\text{gs} \boldsymbol{\delta}_\text{gs} + \mathbf{r}|^2$ in the window's increments $\boldsymbol{\delta}_x$ and the block's $\boldsymbol{\delta}_\text{gs}$, conditioning sets $\boldsymbol{\delta}_\text{gs} = \mathbf{0}$, which deletes the columns $\mathbf{J}_\text{gs}$ (`FoldGravityScale`), and from then on scale and gravity are no longer variables of the window. A coarse phase that ends at the delay still runs the delayed phase.

4. The rest velocity anchor, `vio_gs_dm_coarse_rest_vel_std` $\sigma_r$ (§4 item 8 of the plan, suffixes `_rest` at 0.05 m/s, `_r02` at 0.2 m/s and `_r04` at 0.4 m/s). The last state flagged stationary by `ResetPriorToLastState` is registered as a keyframe of the chain, and when it is a node $r$ of the chain the coarse cost gains

$$E_r = \frac{1}{2 \sigma_r^2} |\mathbf{u}_r|^2.$$

Its purpose, derived in §3, is to make $\mathbf{u}_r = \mathbf{0}$ known, so that the double integral of the specific force since rest informs the scale through $\mathbf{r}_p$ of the first span, rather than only the velocity changes. It was rejected because the rest state moved at 0.12 to 0.32 m/s on half the bags (§6), which is two to six deviations of the anchor at 0.05 m/s.

5. The held position deviation, `vio_gs_dm_coarse_position_std` $\sigma_c$ (§4 item 9 of the plan, suffix `_p005` at 5 mm against the working tree's constant of 2 cm). It enters $\mathbf{S}_{ab}$ above. By (I4), with $\mathbf{a} = s_0 \mathbf{R}_a^\top (\mathbf{p}_b - \mathbf{p}_a)$ the coefficient of $\eta$ in $\mathbf{r}_p$, and treating the position block of $\mathbf{S}_{ab}$ as $(\sigma_\text{pre}^2 + 2 s_0^2 \sigma_c^2) \mathbf{I}_3$ with $\sigma_\text{pre}^2$ the preintegration's position variance, one span contributes the scale information

$$\mathcal{I}_\eta = \frac{s_0^2 |\mathbf{p}_b - \mathbf{p}_a|^2}{\sigma_\text{pre}^2 + 2 s_0^2 \sigma_c^2}.$$

A window that has shrunk each span's displacement to about 1 cm, below $\sqrt{2} \sigma_c$ = 2.8 cm, therefore gives the scale almost no information, so the shrink removes the information that would correct it (§4 item 9 of the plan). Lowering $\sigma_c$ to 5 mm raises $\mathcal{I}_\eta$ but treats the window's positions as more accurate than they are, which made the phase overconfident (§7 item 2).

6. The chain length, `vio_gs_dm_coarse_max_keyframes` (suffix `_k60`, 60 keyframes against 30). The sum of $E_c$ runs over up to 59 spans rather than 29, which keeps the earliest spans of the take-off, and the rest keyframe of item 4, in the problem for twice as long.

7. The coarse step limit $\Delta_c$ (suffix `_s2`, 0.2 against 0.1). It doubles the largest change of the block's log scale per installation.

8. The delay, `vio_gs_dm_delay` $d$ (suffix `_d100`, 100 against 200). The coarse phase ends at the latest when the store holds $d$ steps counted from the first moving frame, so halving $d$ moves an unconverged coarse phase into the delayed phase earlier, without ending the period.

### 17.5 The window's solver termination

The window's Levenberg-Marquardt loop in `SqrtKeypointVioEstimator::optimize` ends at `vio_max_iterations` or, after an accepted step $\boldsymbol{\delta}$ with cost decrease $\Delta E = E_\text{before} - E_\text{after}$, when

$$0 < \Delta E < 10^{-6},$$

$$\max_i |\delta_i| < \epsilon_\text{step},$$

$$0 < \Delta E < \epsilon_\text{rel} \, |E_\text{after}|,$$

whichever holds first (§4 item 7 of the plan). The working tree has $\epsilon_\text{step} = 10^{-4}$ as a constant and no third test. The scratch key `vio_converge_step` sets $\epsilon_\text{step}$, $10^{-3}$ in every variant with `_rt` or `_rtvio` and in `B` with every variant built on it, but not in `B_nfr_fold`, `A`, `A_dec` or `A_dec_rtmap`, and `vio_converge_rel_cost` sets $\epsilon_\text{rel}$, which stayed 0 in every variant run, because the estimator's total cost is near zero once the prior's dropped constant is counted (§2 item 6). The tolerance of $10^{-3}$ stops the linear creep of steps of 2 to $5 \times 10^{-4}$ that round 1 found running every frame to the cap.

### 17.6 The window's visual front at take-off

Three configuration values of the working tree govern which landmarks the window triangulates and how much it trusts them (round 8 and round 10).

1. The triangulation baseline, `vio_min_triangulation_dist` $b_\text{min}$ (suffixes `_tri02` at 0.2 and `_tri03` at 0.3, against 0.05). A new landmark is triangulated from the newest frame and an earlier frame only when the camera to camera translation of $\mathbf{T}_{01} = \mathbf{T}_{i,c}^{-1} \mathbf{T}_0^{-1} \mathbf{T}_1 \mathbf{T}_{i,c}$ satisfies

$$|\mathbf{t}_{01}| \geq b_\text{min},$$

in the window's units, which are metres only once the scale is right. In a slow climb the first landmarks are otherwise triangulated from a few centimetres of baseline, where a pixel of error is a large error of depth, and those depths shrink the window (`takeoff_scale_initialisation.md` §14.6). A larger $b_\text{min}$ waits for a longer baseline.

2. The triangulation parallax, `vio_min_triangulation_parallax_deg` $\alpha_\text{min}$ (suffix `_par2`, 2° against 0.9°). With $\mathbf{f}_0$ and $\mathbf{f}_1$ the unit bearing rays of the two observations, the second rotated into the first camera, a landmark is triangulated only when

$$\mathbf{f}_0^\top \mathbf{R}_{01} \mathbf{f}_1 \leq \cos \alpha_\text{min}.$$

3. The observation deviation, `vio_obs_std_dev` (suffix `_obs1`, 1.0 px against 0.5 px). Every reprojection residual of the window is whitened by $\frac{1}{\sigma_\text{obs}}$, so doubling it quarters the visual information relative to the inertial and prior terms.

### 17.7 The window's size and the stationary detector

1. The number of states with velocity and biases, `vio_max_states` (suffixes `_ms6` and `_ms8`, against 3). It lengthens the window of full states, so that a stationary flag cleared by the detector is withdrawn before its state leaves the window (`doc/VIO.md` §3.2.8). Every replay aborted at the landmark assertion of §8 item 1, so no result exists.
2. The detector's averaging window, `vio_stationary_window_s` (suffix `_sw025`, 0.25 s against 0.5 s). The SHOE statistic averages the inertial samples over this window, so a shorter window reports motion sooner after a lift-off. It did not move the release on the bags tested (§8 item 2).

### 17.8 Index of the variant names

Each name of the rounds is a base and a list of suffixes, and each suffix switches one change of this section. The rounds are those whose `runs.csv` under `/ws/logs/slam_ablation/` lists a variant carrying the base or suffix. The full composition of every variant is the matrix of `../plans/vislam_ablation.md` §7, and the controlled comparison of every change is its §6.4.

| Base or suffix | Change, by subsection | Rounds |
|---|---|---|
| `master` | the build of `master` from the comparison of 2026-11-25, with its own configuration | 1, 6 |
| `base` | the working tree, 17.3 item 1 with Change 8, 17.2 items 1 and 2 on, asynchronous coarse jobs, delayed phase, $\epsilon_\text{step} = 10^{-4}$ | 1, 6 |
| `tmwoff` | 17.2 item 1 off | 1 |
| `decoupled` | 17.2 items 1 and 2 off | 1 |
| `noc8` | 17.3 item 1 without Change 8 | 1 |
| `nfr` | 17.3 item 2 | 1 |
| `fold` | 17.4 item 3 | 1 |
| `liba_follow` | 17.3 item 3 with its items 1 and 2 | 1 |
| `liba_own`, `Aown` | 17.3 item 3 with its item 2 only | 1, 2 |
| `_thr4` | 17.3 item 3.4 at 4 threads on the working tree's mapper | 1 |
| `A` | 17.3 item 3 with its items 1 and 2, 17.4 item 3, 17.2 item 1 off, rows on | base of 2, 3, 4, 6, 9, 10, 13 |
| `B` | 17.3 item 2, 17.4 item 3, 17.2 items 1 and 2 off, 17.5 at $10^{-3}$ | base of 2 to 13 |
| `B_nfr_fold` | 17.3 item 2, 17.4 item 3, 17.2 item 1 off, rows on, $\epsilon_\text{step} = 10^{-4}$ | 2 |
| `_dec` | 17.2 item 2 off | 2, 3, 9, 13 |
| `_rtmap` | 17.3 item 3.3 | 2 |
| `_rt` | 17.3 item 3.3 and 17.5 at $10^{-3}$ | 2, 3, 4, 6, 9, 10, 13 |
| `_rtvio` | 17.5 at $10^{-3}$ on `base` | 2 |
| `_rows`, `F1`, `F4` | 17.2 item 2 back on at 0.15 m in the `B` family | 3, 4, 6, 7, 10, 11, 12 |
| `F3` | `A_rt`, the LIBA map with its rows on | 6 |
| `_rest`, `_r02`, `_r04` | 17.4 item 4 at 0.05, 0.2 and 0.4 m/s | 3, 4, 5, 6 |
| `_s2` | 17.4 item 7 at 0.2 | 3 |
| `_p005` | 17.4 item 5 at 5 mm | 4 |
| `_k60` | 17.4 item 6 at 60 keyframes | 4 |
| `_ms6`, `_ms8` | 17.7 item 1 at 6 and 8 states | 5 |
| `_sw025` | 17.7 item 2 at 0.25 s | 5 |
| `_sync`, prefix `Bs_`, `As_`, `F1s_` | 17.4 item 1 | 7 to 13 |
| `_tri02`, `_tri03` | 17.6 item 1 at 0.2 and 0.3 | 8, 10, 10b, 11, 12, 13 |
| `_par2` | 17.6 item 2 at 2° | 8 |
| `_obs1` | 17.6 item 3 at 1 px | 8, 10 |
| `_cc` | 17.4 item 2 at $\varepsilon$ = 0.02 and $K$ = 3 | 10b, 11, 12, 13 |
| `_d100` | 17.4 item 8 at 100 | 10b |

The recommendation of `../plans/vislam_ablation.md` §6, `Bs_tri02_cc`, is therefore the NFR mapper of 17.3 item 2 with the rows and $\mathbf{T}_{mw}$ of 17.2 off, the fold at convergence, synchronous coarse jobs and the convergence test at 0.02 and 3 of 17.4, the step tolerance of $10^{-3}$ of 17.5 and the baseline of 0.2 of 17.6.

### References of this section

[3] V. Usenko, N. Demmel, D. Schubert, J. Stückler and D. Cremers, Visual-inertial mapping with non-linear factor recovery, IEEE Robotics and Automation Letters 5(2), 2020.

[5] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel and J. D. Tardós, ORB-SLAM3, an accurate open-source library for visual, visual-inertial and multi-map SLAM, IEEE Transactions on Robotics 37(6), 2021.

[6] L. von Stumberg and D. Cremers, DM-VIO, delayed marginalization visual-inertial odometry, IEEE Robotics and Automation Letters 7(2), 2022. https://arxiv.org/abs/2201.04114

## 18. The NFR mapper's rows in steady flight (analysis of 2026-11-26)

The question was whether turning the local map rows on with the NFR mapper harms the window or the map over the length of a flight, beyond the take-off. Every replay of `F1_sync` and `F1s_tri02_cc` (rows on) and of `B_sync` and `Bs_tri02_cc` (rows off) in rounds 7 and 10b to 13 was read from `gt_eval.csv` and `vio_local_map.csv`, with $T_0$ the first time the true position departs 0.3 m from its start, the window's displacement over the truth's on 10 s intervals from $T_0 + 15$ s on, and the median of `scale_gap` (the log of the map's over the window's summed relative translations) over 3 s intervals.

1. In replays that took off well, the rows changed nothing measurable in steady flight. The late 10 s displacement ratio had medians of 0.88 to 1.04 with and without the rows on every bag, the pooled map 4 s scale error was 0.081 against 0.089 and 0.076 against 0.072 (K6 against K7 and K9 against K10 of `../plans/vislam_ablation.md` §6.5), the map tilt p95 1.42° in both of the latter, and the mapper's busy p95 116 against 122 ms.
2. Every failure with the rows on began 5 to 10 s after $T_0$, at the end of the take-off and around the fold, not in steady flight. `F1_sync` on `t110` in round 11 kept 0.02 to 0.2 of the true displacement from 5 s to the end of the flight, an error of 17.5 m at 15 s, and `F1s_tri02_cc` on `t111` in round 12 kept 0.28 to 0.39 from 10 s on, 40 m at 30 s, while the same variants' other replays held 0.9 to 1.2.
3. Through each failure `scale_gap` stayed within $\pm 0.07$ until about 20 s after $T_0$, so the map shrank with the window rather than holding the truth against it. The NFR map's scale is derived from the window's own marginalisation (§17.3 item 2), so its rows carry no scale information independent of the window and cannot correct a window that has lost its scale. They feed back the window's own earlier estimate, at a time set by the mapper.
4. A decoupled replay can degrade in the same way. `B_sync` on `t110` in round 12 fell to a ratio of 0.43 to 0.69 from 15 s on, so frames dropped under load (§15) can start such a collapse without the rows. The evidence that the rows make it worse is therefore the failure counts of §16 item 5 and round 11, not a mechanism isolated in one replay.
5. The replays cover 50 to 73 s after $T_0$. Drift over minutes, and any benefit the NFR map's relinearised older keyframes could give the window over a long flight, were not measured. A variant that opens the rows only after the fold, outside the take-off where every failure began, was not tested and would need a change of the gate of `doc/VIO.md` §3.2.9.

## 19. Why $\mathbf{T}_{mw}$ failed, VINS-Mono's drift, and the local inertial BA with its rows on (analysis of 2026-11-26)

### 19.1 The mechanism of the failure

`vio_global_map_drift.csv` of round 1 shows that the output's error is the fitted translation of $\mathbf{T}_{mw}$ itself. In `liba_follow_fold` the fit started when its gate opened, 5 to 15 s after $T_0$, and its translation jumped from 0 to 7.7 m on `t118`, 33 m on `t113` and 18.7 m on `t114`, while the output error became 6.2, 32 and 19 m. The map's scale over the window's, `scale_gap`, was then 0.30 to 0.35, 0.77 and 0.60 in log, a map 1.35 to 2.2 times larger than the window. The translation stayed near its value for the rest of the flight, 12.9, 46.6 and 17.3 m at 50 s, although the vehicle had returned to within 1 to 5 m of its start. In the working tree's `base` the same fit reached 0.6 to 3.5 m of translation and 1.5° of yaw, and the output error rose by about that amount at the moment the fit started, from 1.7 to 5.7 m on `t113` at 15 s.

The fit assumes that the map and the window differ by a translation and a yaw only. With a map whose positions are $\mathbf{p}^\ast_j = k \, \mathbf{R}_z \mathbf{p}_j + \mathbf{c}$ for a scale ratio $k = e^{\text{gap}}$, the translation that minimises $\sum_j |\mathbf{p}^\ast_j - \mathbf{R}_z \mathbf{p}_j - \mathbf{t}|^2$ over the $N$ shared keyframes of mode 2 is found by setting the gradient in $\mathbf{t}$ to zero,

$$\mathbf{t} = \frac{1}{N} \sum_j (\mathbf{p}^\ast_j - \mathbf{R}_z \mathbf{p}_j),$$

and substituting the map's positions,

$$\mathbf{t} = (k - 1) \, \mathbf{R}_z \bar{\mathbf{p}} + \mathbf{c},$$

with $\bar{\mathbf{p}}$ the centroid of the shared keyframes in the window's world. The scale disagreement therefore appears as a translation proportional to the distance of the keyframes from the origin, and the output, $\mathbf{R}_z \mathbf{p} + \mathbf{t}$, is displaced by it whatever the window's accuracy. On `t113` at 10 s, $k = e^{0.77} = 2.16$ and a centroid about 28 m from the start give $1.16 \times 28 = 33$ m, the logged translation. A yaw fitted from keyframes spread mostly vertically during a climb is also weakly determined, and its error is multiplied by the distance flown.

### 19.2 VINS-Mono's drift

VINS-Mono's source (`pose_graph/src/pose_graph.cpp`, `pose_graph_node.cpp`, `vins_estimator/src/estimator.cpp`, master branch, read on 2026-11-26) keeps the same kind of transform on its outputs, but under three conditions that the implementation of `plans/vio_abs_pose_fix.md` does not meet.

1. Its pose graph cannot disagree with the odometry in scale or tilt. The variables of `PoseGraph::optimize4DoF` are a yaw and a position per keyframe, roll and pitch enter as constants from the odometry, and the sequential edges join each keyframe to its four predecessors with the odometry's own relative translation and relative yaw. Without a loop edge the graph's solution is the odometry itself, so the drift is the identity.
2. The drift changes only after a loop closure. The optimisation thread works only when `addKeyFrame` has queued a detected and verified loop, and then sets `yaw_drift`, `r_drift = ypr2R(yaw_drift, 0, 0)` and `t_drift = cur_t - r_drift * vio_t` from one keyframe, the newest optimised one, comparing its optimised and odometry poses. A second writer, `updateKeyFrameLoop`, sets the drift from a fast relocalisation's relative pose. Between loops the drift is constant.
3. The estimator's window never receives pose graph poses as priors. A loop enters the window, through `setReloFrame`, only as reprojection residuals of the matched old features against a relocalisation pose, and the drift computed there, `drift_correct_r` and `drift_correct_t`, is reported out of the window.

The drift of VINS-Mono is therefore a step correction justified by a revisit, computed against a graph that shares the odometry's scale and gravity by construction. The $\mathbf{T}_{mw}$ of the working tree is re-fitted at every solve against a map that keeps its own scale and gravity, the VI mapper's own metric world or the local inertial BA's inertial factors, so every scale disagreement between the two becomes a translation of the output. With the NFR mapper, whose scale is the window's (§18), the fit is not run (`doc/VIO.md` §3.2.10).

### 19.3 The local inertial BA with its rows on

Unlike the NFR map, the local inertial BA moves its scale through its own inertial factors. Its `scale_gap` had a median of 0.006 to 0.2 in log and a 95th percentile of 0.12 to 1.3 across the replays of `F3_A_rt`, `A_rt_sync`, `As_tri02`, `A_rt_rest` and `A_rt_r02`, against $\pm 0.07$ for the NFR map until a failure (§18 item 3). Its rows therefore carry scale information that the window does not hold, which can correct the window or pull it away. Both were measured. With the wrong rest anchor of round 3 the rows bounded `t113` at 2.21 m against 28.2 m decoupled (§5 item 4). With a failed coarse phase, the rows did not rescue `t108`, 22.3 m for `As_tri02` and 48.2 m for `A_rt_r02`, and `F3_A_rt` failed `t111` in both replays of round 6 at 19.5 m with asynchronous coarse jobs. On the synchronous estimator `A_rt_sync` had no replay over 5 m in 7, a mean of 2.19 m against 2.13 m for `B_sync`, and a mapper busy p95 of 322 ms, over the 300 ms budget (§12, §16). The combination of the local inertial BA with its rows on and the recommended estimator, synchronous coarse jobs, the baseline of 0.2 and the easier convergence test, was never run.

## 20. Where the time goes, and what a GPU could offload (analysis of 2026-11-26)

The per stage timers of `map_cycle_timing.csv` and `vio_solver_timing.csv` were read for `t114` in `r1/logs/base__telemetry_114__1`, `r9/logs/A_rt_sync__telemetry_114__1` and `r13/logs/Bs_tri02_cc__telemetry_114__1`. The mapper's busy time is `total` less `queue_wait`.

1. The VIO's Levenberg-Marquardt iteration took a median of 0.50 ms and a p95 of 0.90 ms in `A_rt_sync`, with a median of 160 landmarks and 1,157 observations. Of the summed time `get_dense_H_b` took 39 %, `allocateLMB` 27 %, `linearizeProblem` 22 %, `performQR` 10 % and `solve` 4.5 %, at a median of 0.021 ms. The working tree's `base` gave the same proportions.
2. The working tree's mapper had a busy median of 234 ms and a p95 of 495 ms, 88 % of it in `optimize_1` and `optimize_2`, over 30 keyframes and a median of 897 landmarks. The real time local inertial BA (`A_rt_sync`) had a busy median of 45 ms and a p95 of 99 ms, with 55 % in `optimize_1`, 4 iterations, 27 keyframes and a median of 349 landmarks, and `Bs_tri02_cc` a busy median of 50 ms and a p95 of 109 ms with 59 % in optimisation. The remainder is mostly `detect_keypoints`, a median of 9 ms, and `match_local`, a median of 7 ms and a p95 of 38 ms.
3. The reduced camera system of the mapper has at most $27 \cdot 15 = 405$ unknowns, so its dense Cholesky factorisation costs about $\frac{405^3}{3} \approx 2.2 \cdot 10^7$ floating point operations, about a millisecond on one core. Offloading the solve to a GPU can therefore save at most 4.5 % of the VIO's iteration and a few milliseconds of the mapper's cycle, less than the latency of the transfer and the kernel launches it adds. The costly part is the per landmark linearisation, QR and assembly of hundreds of small blocks, which TBB already finishes in about 0.4 ms in the VIO. GPU bundle adjusters gain at problems of tens of thousands of landmarks and more, not at windows of this size.
4. The budgets were met on the 32 core x86 host by the algorithmic settings of §4 and §17 (iteration caps, step tolerances, the map's capacity), which cut the mapper's busy p95 by a factor of about five. Whether they hold on the edge device was not measured. The levers that remain before a GPU are a replay on the device, the single precision instantiation that Basalt's square root formulation is designed to tolerate (`BASALT_INSTANTIATIONS_FLOAT`, `data/iccv21`), and moving the image work of the front end and of `detect_keypoints` to the device's GPU or vision accelerator.

## 23. Second ablation, facts about the harness (2026-11-26)

The second ablation of `../plans/vislam_ablation.md` §8 replays the four bags `t110`, `t113`, `t114` and `t118` through the scratch builds `abl5`, `abl6` and `abl7` under `/ws/scratch/ablation`, with logs in `/ws/logs/slam_ablation/r14` onwards. Running it in parallel lanes established the following, which any later replay study must respect.

1. A replay needs about one core on average. The bags play at their recorded pace, about three times slower than real time, so on 2026-11-26 the host was 96 % idle with three replays, and memory rather than CPU bounded the number of lanes. The launch file of the scratch install spaces wraps `basalt_slam_node` in `gdb` (`slam/share/slam/launch/basalt_slam.launch.py`, `prefix='gdb -ex ...'`), which holds about 1.7 GB per replay against 0.6 GB for the node itself. Removing the prefix from a copy of the install space (`abl6/install_ng`, `abl7/install`) allowed 15 concurrent replays in 18 GB. `colcon` builds beside them must use few jobs, since a build of `-j8` was killed by the kernel's out of memory handler at 18:05.
2. The bag started before the SLAM node was ready. `basalt_slam_test_recorded.launch.py` starts `ros2 bag play` on a fixed timer of 10 s, and under `gdb` and concurrent starts the node took longer, so the pipeline joined the bag up to 36 s late and initialised in flight. Late starts were none in rounds 1 to 13, where every replay's first frame fell within 0.2 s of the bag's first, and 25 of 60 in round 14, 50 of 57 in round 15a and 11 of 112 in round 15b. `/ws/scratch/ablation/recorded_delayed.launch.py` is a copy that waits `ABL_BAG_DELAY_S`, 40 s by default, and `run_matrix.py` takes it through `ABL_LAUNCH` with `--margin 70`. The analysis measures every replay's start offset, the first time of `of_frame.csv` minus the earliest over all replays of that bag, written to `/ws/logs/slam_ablation/start_offsets.json`, and excludes replays later than 0.5 s. With the delayed launch every replay of round 16 started within 0.01 s and delivered the same frames, 1,007, 1,038, 1,151 and 1,261 on `t114`, `t110`, `t118` and `t113`.
3. With on time starts, the number of frames delivered does not depend on the host's load. The reference delivered 1,255 to 1,261 frames on `t113` with three, seven and fifteen concurrent replays. The 5 to 7 % fewer frames of round 13 (1,173 on `t113`) therefore did not come from CPU contention, and their cause is not known. Note, 2026-11-26. This qualifies §15, whose attribution of the dropped frames to the host's load was an inference that this measurement does not support, while its observation that frames were lost in round 12 and 13 stands.
4. Compute times measured on lanes that share cores are not comparable. When rounds 15a and 15b were added on lanes overlapping round 14's, the reference's VIO `measure` p95 rose from 6 to 9 ms to 30 to 38 ms and its mapper busy p95 from 100 to 120 ms to 360 to 430 ms, while its accuracy was unchanged. Timing in the second ablation is therefore taken from round 18, on four lanes of four whole physical cores each (item 7), a budget of four physical cores per replay for the optical flow, the VIO, the mapper and the decoder together, and timing of rounds 16 and 17 is comparable only between replays whose paired lanes ran similar mappers. Note, 2026-11-26. This sentence first stated that the eight lanes of four logical CPUs of rounds 16 and 17 shared no core, which item 7 found to be wrong on this host's two threads per core.
5. The coarse job's deadline makes the take-off depend on compute. `DelayedMargJob::Coarse` stops after a quarter of the frame period of wall time and then installs nothing (`doc/VIO.md` §3.3.4). Coarse jobs timed out in no replay of round 13, and in 3 of 60, 9 of 56 and 5 of 112 replays of rounds 14, 15a and 15b under contention. A take-off whose coarse jobs time out converges later or not at all, so on an edge device whose cores are shared with the mapper the deadline is a failure path of its own.
6. A mapper that is slow takes the window's cores even when it is decoupled. In round 14, mappers 4 and 5, whose cycles linearise every landmark of the map, reached a busy p95 of 1.4 to 3.6 s, and the window beside them, which received nothing from the mapper, had a `measure` p95 of 60 to 300 ms against 7.5 ms for the reference. Its failures in those replays, 9 to 629 m on `t113` and `t114`, all fell on replays that started 7.7 to 11.8 s late (item 2), so the starvation is measured but its effect on accuracy is not established by round 14. With the NFR mapper the estimator's `out_marg_queue` push blocks when the mapper's queue of ten packets is full (`SqrtKeypointVioEstimator::marginalize`), which is a second path from a slow mapper into the window.

7. Frames were lost to leaked shared memory. FastDDS's shared memory transport leaves its segments in `/dev/shm` when a replay is ended by a signal, and by 21:15 the replays since 14:17 had left 1,536 `fastrtps*` segments of 16.3 GB there. `/dev/shm` is held in memory, so shared memory reached 13 GB, 2 GB of the system had been swapped out, and from about 20:28 every replay, with every mapper and on every lane layout, lost 5 to 10 % of its frames as single dropped frames spread over the flight, against none before 20:26. Deleting the segments older than the running replays restored 26 GB of available memory. Replays of rounds 17 and 18 that started after 20:28 and before the cleanup at 21:21 are therefore not used for accuracy, and a long replay campaign must clear stale `fastrtps*` segments between replays. The host is an AMD Ryzen 9 9950X whose logical CPU $k$ shares its physical core with $k + 16$, so the eight lanes of four logical CPUs of rounds 16 and 17 shared physical cores in pairs, and round 18 gives each of four lanes four whole physical cores, `--lane-cpus "0-3,16-19;4-7,20-23;8-11,24-27;12-15,28-31"`. Note, 2026-11-26. This item first attributed the frames lost after 20:30 to paired lanes running two local inertial BA replays, which the losses of NFR replays at 20:44 and of the reference in round 18 refuted.

## 24. Second ablation, mechanisms of failure (2026-11-26)

Each mechanism below was traced in the logs of replays that started on time (§23 item 2). Defects are numbered as in `../plans/vislam_ablation.md` §9.

1. D5, a closed loop through $\mathbf{T}_{mw}$. The estimator publishes its keyframes to the mapper multiplied by $\mathbf{T}_{mw}$ (`ToMapFrame` in `SqrtKeypointVioEstimator`), and the local inertial BA seeds each new keyframe from the change of the published poses since its newest keyframe. A change of $\mathbf{T}_{mw}$ between two keyframes therefore enters the map as motion, and the next fit of $\mathbf{T}_{mw}$ to the map responds to it, a loop of gain close to one. In round 15b, with mappers 3 and 5 and any form of $\mathbf{T}_{mw}$, the map drifted by 15 to 308 % of the distance flown against 5 to 9 % when decoupled. Publishing the window's own poses and packets to the mapper (`vio_global_map_drift_raw_kf`, round 17) restored the map, 6.5 to 7.8 % with mapper 3, which confirms the loop. VINS-Mono has no such loop, since its pose graph keeps the odometry's own poses for its sequential edges and applies the drift to its outputs only (§19.2).
2. $\mathbf{T}_{mw}$ against a map of its own scale. With the loop removed, every form of $\mathbf{T}_{mw}$ with mapper 3 still worsened the output, 2.8 to 4.0 m against 1.8 to 2.0 m for the window beneath it, with one replay over 5 m each. On `t113` the fitted translation reached 2.4 m at 10 s after $T_0$ with the vehicle 31 m from its start and stayed at 2.8 to 3.4 m, while the map's 4 s scale error was about 0.08 in log, so that $(k - 1) |\bar{\mathbf{p}}| \approx 0.08 \times 31 = 2.5$ m, the mechanism of §19.1. The map was better than the window on the keyframes they share, a 4 DoF aligned ATE of 0.93 against 1.42 m, but a transform of translation and yaw cannot carry a scale correction and carries the disagreement into the output as an offset. The NFR map shares the window's scale, so its $\mathbf{T}_{mw}$ stayed below 0.2 m and changed the output by at most 0.3 m in round 16, except where the map itself failed (item 4).
3. Late starts, not coupling, caused the failures of round 15a. Every failure of the NFR mapper with rows or $\mathbf{T}_{mw}$ in round 15a, 6 to 150 m, was a replay that joined its bag late and initialised in flight (§23 item 2). Rerun on time in round 16, the same 17 variants had no replay over 5 m except one, an output RMS of 1.84 to 2.13 m against 2.02 m decoupled, and the window's own error RMS stayed within 1.69 to 2.07 m against 2.02 m. Note, 2026-11-26. An interim reading of round 15a during the run, that almost every coupling of the NFR mapper to the window failed, was wrong for this reason.
4. D6, the NFR map collapses when the window's prior has no position. On `t110` every marginalisation packet of the window, in rounds 13, 14 and 16 alike, carried an information of about $10^{-10}$ along the three position directions (`vio_marg_nullspace.csv`, `marg_ns_0` to `_2`), against about 150 on `t113`, `t114` and `t118`. `NfrMapper::extractNonlinearFactors` inverts the packet's prior and rejects a packet whose QR rank is short, so from 0.6 s before the fold on, the NFR map of the reference held no relative pose or roll pitch factor at all (`rel_error` and `roll_pitch_error` 0 in `mapper_solver_iter.csv`). It was then a visual BA with a free gauge and a free scale, and its Levenberg-Marquardt damping, which is carried across cycles and has a floor of `mapper_lm_lambda_min` = $10^{-32}$, had decayed to $5 \times 10^{-5}$, so at 55.7 s one step of $9 \times 10^4$ m moved all 35 keyframes to about $10^{12}$ m. The map's live drift on `t110` was 26 to 36 % in every NFR variant against 2 to 6 % on the other bags. `t110` is the only bag of the four whose coarse phase did not converge, which ran the delayed phase with 104 coarse and delayed installations and folded on the clock, and whose first marginalisation packet came at the fold. That the delayed phase's prior rebuilds drop the position information of the initial pose prior is the leading hypothesis and has not been verified in the code. When the NFR map collapses, $\mathbf{T}_{mw}$ carries the collapse into the output, 13.1 m on `t110` for the NFR mapper started after the fold with the anchored transform. Over all 148 valid NFR replays of rounds 14 to 19 the map collapsed, a 4 DoF ATE above 20 m, three times, on `t110` (the reference of round 16) and twice on `t113` (with $\mathbf{T}_{mw}$ per solve on the newest keyframe in round 16 and on all keyframes in round 18), each in the last 1 to 6 s of the flight, at 55.7 s of a 56.6 s replay and at 64 to 66 s of a 69.6 s one, that is at the touchdown. On `t113` the factors were present, and the relative pose error rose from about $10^3$ to $10^8$ to $10^{14}$ within three cycles while the damping swung between $2 \times 10^{-5}$ and $10^3$. The collapse is therefore a failure of the NFR map's Levenberg-Marquardt at the touchdown transient, with the damping carried across cycles and floored at $10^{-32}$, and the loss of factors on `t110` is one way into it. The output of the two `t113` replays stayed at 1.99 and 2.25 m, and why $\mathbf{T}_{mw}$ did not carry this collapse into it, as it did on `t110`, was not examined.
5. D4, a heavy mapper starves the front end. Beside mapper 5 on overlapping lanes in round 15b the optical flow received 171 of the 1,151 frames of `t118` and 642 of the 1,261 of `t113`, with gaps of up to 2.4 s, so the take-off failed. On non overlapping lanes of four cores in round 16 every replay received all its frames, but the window's `measure` p95 rose to 54 to 95 ms beside mappers 4 and 5 with their full map of landmarks, at or above the 54 ms frame period, against 7.5 ms beside the NFR mapper. On an edge device whose cores the mapper shares, the mapper's cost is therefore a failure path of the window, and the mapper must be bounded in time.
6. The large window is the local inertial BA's cost. On `t113` in round 16, mapper 3's optimisation took a median of 39 ms and a p90 of 84 ms in 165 cycles with ORB-SLAM3's window of 10 keyframes and 197 local landmarks, and 327 and 1,020 ms in 63 cycles with its window of 25 keyframes and 1,326 landmarks, which it selects when the newest keyframe tracks more than 75 landmarks (`local_mapper_vi_large_tracked`). Every cycle of mapper 3 above the 300 ms budget was a large window cycle.

## 25. Second ablation, results (2026-11-26)

Every number below pools the replays of rounds 14 to 19 that started on time (§23 item 2), outside the shared memory window of §23 item 7, and, for rounds 14 and 15b, received at least 97 % of their frames. A metric over bags is the mean, or the worst, of the per bag medians, and the failure column counts single replays over 5 m of output error RMS. Compute is taken from rounds 18 and 19, four whole physical cores per replay, where an architecture ran there, and otherwise from round 16, four logical CPUs on lanes that shared physical cores in pairs, marked $^\dagger$. The tables were produced by `/ws/scratch/ablation/final_table2.py` and are in `/ws/logs/slam_ablation/final2_nfr.md` and `final2_liba.md`. The window is the recommended estimator of §16, `Bs_tri02_cc`, in every row, and its output error depends on the bag's take-off only, so differences of 0.2 m in output error between decoupled rows are the spread of `t110`, whose window ends at 2.85 or 3.65 m between replays.

### 25.1 The combination of all architectures

| # | Mapper | Mapper's world | Window's use of the map | Replays | Output RMS mean, worst bag (m) | Over 5 m | Map ATE 4 DoF (m) | Map over window | Map drift mean, worst bag (%) | Mapper busy p95, worst bag (ms) | VIO `measure` p95, worst bag (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A | NFR | follows | none | 28 | 2.02, 3.65 | 0 | 0.95 | 0.86 | 12.0, 28.7 | 111 | 8.4 |
| B | NFR | starts after the fold | none | 8 | 1.91, 3.23 | 0 | 0.84 | 0.91 | 10.2, 21.7 | 130$^\dagger$ | 8.4$^\dagger$ |
| C | NFR | follows | rows from the first free coarse job | 4 | 2.07, 3.57 | 0 | 0.95 | 0.89 | 8.8, 26.0 | 136$^\dagger$ | 9.5$^\dagger$ |
| D | NFR | follows | rows from the fold | 4 | 1.90, 3.64 | 0 | 0.90 | 0.87 | 9.4, 29.5 | 133$^\dagger$ | 8.7$^\dagger$ |
| E | NFR | follows | rows and $\mathbf{T}_{mw}$ on all shared keyframes, from the fold | 16 | 2.03, 3.67 | 0 | 0.87 | 0.84 | 8.9, 28.9 | 116 | 9.0 |
| F | NFR | follows | as E, raw keyframes | 4 | 1.94, 3.68 | 0 | 0.90 | 0.87 | 9.3, 29.5 | 132$^\dagger$ | 9.2$^\dagger$ |
| G | NFR | follows | rows and VINS-Mono's anchored $\mathbf{T}_{mw}$, from the fold | 4 | 2.08, 3.55 | 0 | 1.01 | 0.98 | 10.7, 34.2 | 132$^\dagger$ | 8.9$^\dagger$ |
| H | NFR | follows | VINS-Mono's anchored $\mathbf{T}_{mw}$ only, from the fold | 4 | 1.95, 2.92 | 0 | 2.27 | 1.67 | 6.4, 13.2 | 127$^\dagger$ | 8.6$^\dagger$ |
| I | NFR | starts after the fold | rows and anchored $\mathbf{T}_{mw}$ | 4 | 4.71, 13.1 | 1 | 2.40 | 7.22 | 48, 181 | 175$^\dagger$ | 9.6$^\dagger$ |
| J | working tree's VI mapper | own | none | 8 | 1.78, 2.84 | 0 | 1.63 | 1.67 | 18.2, 34.4 | 1,188$^\dagger$ | 55.4$^\dagger$ |
| K | ORB-SLAM3 local inertial BA, window 10 or 25 | follows | none | 8 | 1.81, 2.84 | 0 | 0.94 | 0.74 | 7.6, 12.6 | 894$^\dagger$ | 54.1$^\dagger$ |
| L | local inertial BA | own | none | 4 | 1.81, 2.82 | 0 | 200 | 93 | 5,062, 20,100 | – | – |
| M | local inertial BA, window 10 | starts after the fold | none | 12 | 2.02, 3.65 | 0 | 0.94 | 0.94 | 10.8, 28.2 | 1,648 | 61.5 |
| N | local inertial BA | follows | rows from the fold | 4 | 1.82, 2.83 | 0 | 0.91 | 0.74 | 7.3, 12.3 | – | – |
| O | local inertial BA | follows | rows and anchored $\mathbf{T}_{mw}$, raw keyframes | 4 | 3.95, 9.74 | 1 | 0.93 | 0.74 | 7.8, 12.8 | 610$^\dagger$ | 18.2$^\dagger$ |
| P | local inertial BA | follows | rows and $\mathbf{T}_{mw}$ on all shared keyframes from the coarse phase, keyframes multiplied by $\mathbf{T}_{mw}$ | 4 | 8.54, 12.5 | 3 | 6.01 | 3.91 | 127, 478 | – | – |
| Q | inertial window with free visual only outer keyframes | follows | none | 5 | 1.95, 3.65 | 0 | 1.02 | 0.87 | 6.4, 14.9 | 2,258$^\dagger$ | 156$^\dagger$ |
| R | as Q with recovered NFR factors on the outer keyframes, window 10 | starts after the fold | none | 12 | 2.02, 3.65 | 0 | 0.91 | 0.89 | 10.7, 28.1 | 2,412 | 111 |
| S | as R | starts after the fold | rows from the fold | 4 | 1.91, 3.65 | 0 | 0.88 | 1.07 | 9.2, 28.2 | 1,391 | 56.4 |
| T | adaptive relative BA, $\delta$ = 0.25 px | follows | none | 4 | 2.02, 3.65 | 0 | 0.95 | 0.76 | 6.6, 9.6 | 738$^\dagger$ | 36.3$^\dagger$ |
| U | adaptive relative BA, $\delta$ = 0.25 px, window 10 | starts after the fold | none | 12 | 1.82, 2.85 | 0 | 0.87 | 0.95 | 8.1, 17.4 | 1,804 | 57.4 |
| V | as U | starts after the fold | rows from the fold | 4 | 1.95, 3.65 | 0 | 0.91 | 1.05 | 9.7, 28.0 | 771 | 28.4 |

### 25.2 What the comparison establishes

1. The mapper. Every mapper that follows the window or starts after the fold, decoupled or with rows only, built a map of 0.84 to 1.02 m of 4 DoF aligned ATE, within 0.2 m of each other, against 1.63 m for the working tree's visual inertial mapper. The ORB-SLAM3 family drifted least, 6.4 to 7.6 % of the distance flown on average and 9.6 to 14.9 % on the worst bag when following (K, Q, T), against 12.0 and 28.7 % for the NFR mapper (A), whose worst bag is `t110`, the bag whose NFR map collapses (§24 item 4). Only the NFR mapper met the real time budget on four physical cores, a busy p95 of 111 to 116 ms against 300 ms, beside a window whose `measure` p95 stayed at 7.4 to 9.0 ms. The ORB-SLAM3 family exceeded the budget on the fast and mid bags by a factor of 2 to 8 and pushed the window to 54 to 156 ms, at or above its 54 ms frame period, because its cost grows with the number of landmarks its window observes, 1,500 to 1,600 on `t113` and `t118` even with a window of 10 keyframes (§24 item 6).
2. The mapper's world. A map that keeps its own world diverged with every ORB-SLAM3 style mapper, 200 m of ATE and 5,062 % of drift for L and 483 m for the visual only variant in the one replay of round 14 that started on time, as `Aown` did in round 2 (§4 item 5). Following the window's corrections and starting only after the fold were equivalent within the spread of the replays, 0.95 against 0.84 m for the NFR mapper (A, B) and 0.94 against 0.94 m for the local inertial BA (K, M). Starting after the fold leaves the take-off keyframes out of the map, which a later loop closure to the take-off area would need, and following costs nothing once the period has folded.
3. The window's use of the map, with the NFR mapper. With the window's scale and gravity fixed by the fold, no coupling made the output worse except where the map itself failed. Rows opened at the first free coarse job, at the fold or at the fold with post fold keyframes only gave 2.07, 1.90 and 1.90 m against 2.02 m decoupled (C, D, round 16 `M1_fol_C1_A2`), and every form of $\mathbf{T}_{mw}$ 1.94 to 2.13 m (E to H), so the NFR map carries nothing the window lacks, as §18 found for the scale. The one failure, I, was $\mathbf{T}_{mw}$ carrying the NFR map's collapse on `t110` into the output, 13.1 m.
4. The window's use of the map, with a map of its own scale. Rows from the fold were harmless with the local inertial BA, 1.82 m (N), and with the window of 10 started after the fold, 1.91 to 1.95 m (S, V). Every form of $\mathbf{T}_{mw}$ worsened the output, 3.95 m with raw keyframes (O) and 8.54 m with keyframes multiplied by $\mathbf{T}_{mw}$ (P), by the two mechanisms of §24 items 1 and 2.
5. The acceptance start. With rows only, opening them in the coarse phase rather than at the fold cost 0.17 m with the NFR mapper (C against D) and 0.56 m with the local inertial BA in round 15b (2.38 against 1.82 m). The window should set the map's scale and gravity during the coarse phase and accept the map only after the fold, as the hypothesis of `../plans/vislam_ablation.md` §8.1 proposed, although the measured benefit is small because the NFR map adds little to the window either way.
6. Adaptive relative bundle adjustment. Sibley et al.'s adaptive region over the outer keyframes [7 of the plan] gave the lowest drift of any mapper that follows, 6.6 % on average and 9.6 % on the worst bag (T), and with the window of 10 started after the fold the lowest worst bag of the pooled finalists, 17.4 % against 28 % for every other mapper (U). Its cost is that of the inertial window it keeps, not of the adaptive region, which stayed small, so it is not real time on four cores either (1,804 ms).

### 25.3 Items for the design of the SLAM system

1. A transform of the outputs with four degrees of freedom is valid only against a map that shares the window's scale and gravity by construction, as VINS-Mono's pose graph does. A map that estimates its own scale needs either a similarity transform or no transform.
2. The estimator must publish its own poses to the mapper and apply any output transform to its outputs only, or the transform closes a loop through the map (D5).
3. The mapper's cost must be bounded in time, not in keyframes, since its landmarks, not its keyframes, set its cost, and an unbounded mapper starves the window and the front end on a shared edge device (D4, §24 item 5, item 6).
4. The NFR mapper's damping must not decay without bound across cycles, and the window's prior must keep its absolute position information through the delayed phase, or the NFR map collapses at touchdown (D6).
5. The coarse job's deadline must not depend on wall time on a shared device, or the take-off depends on the mapper's load (D3).
6. Replay campaigns must start the bag after the node is ready (D2), clear leaked FastDDS shared memory between replays (D8), and build CPU lanes from hardware thread siblings.

## 26. Why ORB-SLAM3's local inertial BA is not slow in its own system (source read, 2026-11-26)

The question was whether ORB-SLAM3 meets a real time window with the same local inertial bundle adjustment because of its g2o formulation. The source in `/ws/ros_ws/src/slam/orb_slam3/src` answers that the formulation is not the cause, and that ORB-SLAM3 does not run the adjustment inside the real time window at all. It has not been timed in this workspace, since `REGISTER_TIMES` was not built, so every statement about its latency below is structural.

1. The solver is equivalent in structure. `Optimizer::LocalInertialBA` (`Optimizer.cc:2385`) builds a `g2o::BlockSolverX` over `LinearSolverEigen`, marks every map point vertex marginalised (`Optimizer.cc:2718`) and runs Levenberg-Marquardt, so it solves a Schur reduced camera system exactly as Basalt's per landmark QR does (`vio_opt.md`). Basalt's dense $\text{ldlt}$ of at most $27 \cdot 15 = 405$ unknowns costs about a millisecond (§20 item 3), so neither the sparse g2o solve nor the dense one is the bottleneck. The cost of both sits in linearising the visual edges, which scales with iterations times observations.
2. The problem is smaller by construction. `LocalInertialBA` frees at most `maxOpt` = 10 keyframes and runs `opt_it` = 10 iterations, or 25 keyframes and 4 iterations when `bLarge` holds, that is when the tracker has more than 75 inlier matches in monocular mode (`LocalMapping.cc:144`, `Optimizer.cc:2389` to `2397`). Only the points seen by the free keyframes are optimised, and up to `maxFixKF` = 200 further keyframes enter as fixed vertices that add edges but no unknowns (`Optimizer.cc:2484`). The working tree's `LocalMapperVI` frees up to 30 keyframes, runs `Optimise` twice per cycle with `local_mapper_opt_iterations` = 5 each around a `filterOutliers` pass (`local_mapper_vi.cpp:187` to `207`), and linearises about 900 landmarks, so it does roughly 10 iterations over 900 landmarks against 10 iterations over about 200 for ORB-SLAM3's small window. The measured medians in §20 and §24 item 6 follow that ratio, 234 ms against 39 ms, while ORB-SLAM3's own large window (25 keyframes, 1,326 landmarks, 4 iterations) took a median of 327 ms and a p90 of 1,020 ms inside Basalt's prototype, so ORB-SLAM3's parameters are not real time here either.
3. The adjustment can be abandoned. `LocalMapping::Run` clears `mbAbortBA` before each adjustment (`LocalMapping.cc:103`), skips the adjustment when another keyframe is already queued (`LocalMapping.cc:124`), and `Tracking::NeedNewKeyFrame` calls `InterruptBA()` whenever it wants a keyframe and mapping is busy (`Tracking.cc:3229`). `LocalMapperVI::Optimise` has no abort flag, so a cycle always runs its iterations to completion.
4. Keyframe creation is throttled by mapping load. In monocular inertial mode `NeedNewKeyFrame` returns false while `LocalMapping::AcceptKeyFrames()` is false, that is while a cycle is running (`Tracking.cc:3142`, `3197`, `3232` to `3251`), so a slow adjustment lowers the keyframe rate and the offered load, whereas the window's marginalisation produces keyframes at the pace the vehicle moves, and the mapper of the working tree drops keyframes with `try_push` (`sqrt_keypoint_vio.cpp:2621`) while the packet queue blocks the window when full (D4, `sqrt_keypoint_vio.cpp:1500`).
5. The real time output is not produced by the adjustment. ORB-SLAM3's pose per frame comes from the tracking thread, a motion only optimisation against the existing local map, and the local inertial BA corrects the map asynchronously on the mapping thread. This corresponds to Basalt's window, whose `measure` p95 stayed at 7.4 to 9.0 ms beside the NFR mapper (§25.2 item 1), and not to the mapper, so the mapper's latency is a freshness and starvation question (D4) rather than a deadline of the output.
6. ORB-SLAM3 also spends its larger solves rarely. The full inertial adjustments `InitializeIMU` run at fixed times of `mTinit` and `ScaleRefinement` at 25, 35 and up to 75 s only while the map holds at most 200 keyframes (`LocalMapping.cc:215` to `258`), where Basalt's scale maintenance runs every cycle.

Consequences for the design, none implemented. An abort flag read between iterations of `LocalMapperVI::Optimise`, a cycle skipped when a keyframe is already queued, a keyframe gate on mapper idleness (the existing `local_mapper_vi_kf_min_interval_s` is a fixed interval, not a load gate), and a bound on landmarks rather than keyframes (§25.3 item 3) would reproduce ORB-SLAM3's behaviour without changing the formulation.

## 27. Third ablation, a real time visual inertial local mapper on one core (2026-11-27)

The third ablation asked whether a visual inertial local mapper over a short window, run at every keyframe on a single CPU core, can replace the NFR mapper beside the window `Bs_tri02_cc`, and how long its local map should be. Its design and decision are in `../plans/vislam_ablation.md` §11. The harness, the scratch code and the logs are under `/ws/scratch/vislam_rt`, with the runs in `runs/s1` to `runs/s4`.

### 27.1 Harness facts

1. The container of 2026-11-27 had no ROS, `colcon`, `cmake`, Eigen or OpenCV, and `apt-get install libopencv-dev libeigen3-dev cmake ninja-build libtbb-dev libfmt-dev libglew-dev libgl-dev libepoxy-dev libboost-filesystem-dev libboost-serialization-dev libboost-date-time-dev libboost-regex-dev libboost-thread-dev libboost-program-options-dev libbz2-dev liblz4-dev` installed a complete toolchain for Basalt without ROS (Debian 12, OpenCV 4.6, Eigen 3.4.0, CMake 3.25). Debian's `fmt` 9 raises `-Wstringop-overflow` inside `fmt/core.h` under GCC 12, so the scratch copy builds with `-Wno-error`. `python3-opencv` from the same repository fails to import beside the installed NumPy 2.4, so images are written as PGM, which `cv::imread` reads.
2. Replays run without ROS through `basalt_slam` (`src/basalt_slam.cpp`) on EuRoC folders converted from the sqlite bags by `/ws/scratch/vislam_rt/tools/bag2euroc.py`. The converter decodes the CDR of `sensor_msgs/Image`, `sensor_msgs/Imu` and `geometry_msgs/PoseStamped` with the standard library and NumPy, converts BGR to grey with cv_bridge's MONO8 weights, keeps the header stamps, and writes the ground truth of `/ap/pose/filtered` as the ROS node does for the `enu` type (`GeodeticConverter::PoseToEnu`, $\mathbf{R} \text{diag}(1, -1, -1)$). Three scratch only edits make the driver match the ROS path. `img_data` is cut to the calibrated cameras, since the EuRoC reader always returns two and an empty second image ends the optical flow at the first frame. The log directory comes from `ABL_LOG_DIR`. `ABL_GT_RAW` stops `dataset_io_euroc.h` from multiplying the ground truth by the inverse of its first pose, which would tilt the world of the 4 DoF alignment.
3. `basalt_slam` paces frames at the mean interval of their header stamps, that is at sensor time. The ROS replays of the first two ablations played the bags at their recorded wall time, about 3.0 times slower than sensor time for every SITL bag (§23 item 1), so a mapper there had three times more wall time per keyframe than on a vehicle. Timing in this ablation is therefore the stricter and the realistic one.
4. The window and the optical flow run synchronously in the feeder thread (`useProducerConsumerArchitecture` false, as in the ROS node), and with the window decoupled from the mapper the output is bit identical across mappers on a bag, which every decoupled row of §27.3 shows. With rows on, the mapper's timing feeds back into the window, and two runs of the same configuration differed by about 0.2 m in map ATE (`LIBA_C1` against `LIBA_C1b`).
5. Each run had one physical core for the optical flow and the window (logical CPUs $2k$ and $2k + 16$) and the mapper thread pinned alone to logical CPU $2k + 1$ through `ABL_MAPPER_CPU`, a scratch only `pthread_setaffinity_np` in `MapperBase::Initialise`, with its sibling $2k + 17$ idle and `local_mapper_max_threads` 1, so the mapper ran on exactly one core.
6. The square trajectory bags are `t40`, `t107`, `t115` and `t120` (a footprint of 155 by 122 m and an altitude of 150 m). The vehicle climbs a helix of radius 3 m to about 110 m, then vertically to 150 m, and flies the first edge of the square at about 14 m/s. The segment replayed runs from rest to 1.5 s after the vehicle is 57 m along the first edge, 45 to 56 s of sensor time and 818 to 1,017 frames (`/ws/scratch/vislam_rt/segments.json`).

### 27.2 Mechanisms found

1. The NFR mapper as committed is not real time on one core, and the cause is local matching, not its optimisation. `MapperBase::MatchLocal` queries the bag of words database with `mapper_num_frames_to_match` 100 and a threshold of 0.04, which at 150 m altitude admits about 30 candidates per new keyframe, and verifies each pair by descriptor matching and RANSAC at about 6.5 ms. A backlog of keyframes is drained as one batch, so a slow cycle makes the next batch larger, up to 11 keyframes, 358 verified pairs and 2.5 s per cycle on `t40`, with almost none of the pairs yielding inliers. With `mapper_num_frames_to_match` 0 only the five temporal neighbours of the existing code remain, the matching p95 fell from 1,539 to 99 ms, and the map was unchanged (3.29 m against 3.29 m).
2. The window's output error on these bags is a scale error fixed at take-off. The ratio of the window's displacement to the truth stayed at 0.98 on `t40`, 1.07 on `t107` and 0.90 to 0.91 on `t115` and `t120` from 10 s to the end of the segment. No mapper of 1 to 5 s changed it, with or without rows.
3. A one dimensional inertial scale fit over the local map is ill posed on these flights. `LocalMapperVI::RescaleMap` called before every local inertial BA estimated a scale of 0.2 to 0.85 in 112 of 134 cycles on `t115`, each with a log variance of about $2 \times 10^{-3}$ that passed its gate, and its steps, though limited to 0.02 per cycle, shrank the map to a 4 s scale error of 0.29 to 0.40 in log (`LIBA_RS`, `LIBA_RS_C1`). The climb is at nearly constant velocity, so the map's 3 s holds little acceleration, and the small variance came from the curvature of the inertial cost, not from information about the scale. Through the rows this map also degraded the window, 9.9 m of keyframe ATE against 3.1 m.
4. The recovered NFR factors conflict with an inertially refined window. With the outer keyframes free and held by the relative pose and roll pitch factors of the window's marginalisation (`local_mapper_vi_liba_outer` 2), the map's ATE was 21.0 m against 3.1 m with fixed outer keyframes, 8.7 m without the span bound, 56.7 m without the landmark budget and 18.3 m without the abort, so no real time lever caused it. The cost before each optimisation reached $10^5$ to $7 \times 10^5$ against about $10^4$ for the other variants, so the new keyframe and the factors disagreed at every cycle. Its cause was not isolated further.
5. The cost of the local inertial BA per cycle is set by the landmarks it linearises and the keyframes of its map. With the span bound and 300 landmarks its optimisation p95 was 17 ms, with 150 landmarks 10 ms, with 600 landmarks 28 ms, and without the budget 50 ms for the NFR factor variant. The busy p95 grew with the span, 61, 78, 86 and 118 ms at 1, 2, 3 and 5 s with 300 landmarks, of which about 50 ms is the matching of the five neighbours and 10 ms the keypoint detection, which do not depend on the optimisation.

### 27.3 Results

Every cell is the mean over the four bags of the per bag median, then the worst bag. Output is the window's output RMS. Map ATE is the 4 DoF aligned ATE of the map's final keyframes (`compare2.py`), window ATE the same for the window's estimate of those keyframes, busy the mapper's cycle less its wait, and span and keyframes the map's median length.

| Label | Experiment | Mapper | Rows | Output RMS (m) | Map ATE (m) | Window ATE (m) | Map 4 s $\vert\log(s)\vert$ | Busy p95 (ms) | Optimisation p95 (ms) | Matching p95 (ms) | Largest batch | Span (s) / keyframes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `REF` | 1 | NFR as committed | no | 21.88 / 31.25 | 3.29 / 4.03 | 3.43 / 4.25 | 0.08 / 0.10 | 1,935 / 2,867 | 184 / 216 | 1,539 / 2,328 | 11 | 4.8 / 30 |
| `NFR_N` | 1 | NFR, neighbour matching | no | 21.88 / 31.25 | 3.29 / 4.01 | 3.44 / 4.25 | 0.08 / 0.10 | 345 / 419 | 185 / 213 | 99 / 122 | 3 | 5.4 / 30 |
| `NFR_N_S3` | 3, 4 | NFR, neighbour matching, 3 s | no | 21.88 / 31.25 | 3.16 / 3.86 | 3.32 / 4.06 | 0.07 / 0.11 | 119 to 129 / 135 to 164 | 50 to 60 / 67 to 86 | 56 / 63 | 1 to 2 | 2.9 / 12.6 |
| `NFR_N_S3_C1` | 3 | as above | yes | 22.05 / 32.67 | 3.74 / 4.87 | 3.68 / 4.88 | 0.07 / 0.10 | 128 / 152 | 57 / 79 | 58 / 60 | 2 | 2.9 / 12.6 |
| `LIBA_RT` | 1 | local inertial BA, 10 keyframe window, fixed outer keyframes, 300 landmarks, abort, 3 s | no | 21.88 / 31.25 | 3.10 / 3.89 | 3.09 / 3.75 | 0.07 / 0.11 | 86 / 98 | 17 / 21 | 51 / 57 | 1 | 2.8 / 9.5 |
| `ARBA_RT` | 1 | as `LIBA_RT`, Sibley's adaptive region, $\delta$ = 0.25 px | no | 21.88 / 31.25 | 3.03 / 3.67 | 3.09 / 3.75 | 0.07 / 0.12 | 83 / 96 | 18 / 20 | 49 / 55 | 1 | 2.8 / 9.5 |
| `DWNFR_RT` | 1 | as `LIBA_RT`, free outer keyframes with NFR factors | no | 21.88 / 31.25 | 21.02 / 47.67 | 3.09 / 3.75 | 0.11 / 0.12 | 83 / 88 | 16 / 18 | 50 / 53 | 1 | 2.8 / 9.5 |
| `DW_noSpan` | 2 | `DWNFR_RT` without the span bound | no | 21.88 / 31.25 | 8.66 / 18.62 | 3.09 / 3.75 | 0.09 / 0.13 | 286 / 306 | 193 / 202 | 49 / 51 | 2 | 13.3 / 40 |
| `DW_noBudget` | 2 | `DWNFR_RT` without the landmark budget | no | 21.88 / 31.25 | 56.72 / 140.84 | 3.09 / 3.75 | 0.10 / 0.12 | 114 / 134 | 50 / 64 | 49 / 52 | 1 | 2.8 / 9.5 |
| `DW_noAbort` | 2 | `DWNFR_RT` without the abort | no | 21.88 / 31.25 | 18.30 / 47.83 | 3.09 / 3.75 | 0.10 / 0.11 | 82 / 96 | 16 / 20 | 49 / 55 | 1 | 2.8 / 9.5 |
| `LIBA_S1` | 2 | `LIBA_RT`, 1 s, every keyframe inertial | no | 21.88 / 31.25 | 3.39 / 3.97 | 3.09 / 3.75 | 0.07 / 0.09 | 61 / 65 | 2.5 / 2.6 | 43 / 45 | 1 | 1.0 / 4 |
| `LIBA_S2` | 2 | `LIBA_RT`, 2 s, every keyframe inertial | no | 21.88 / 31.25 | 3.20 / 4.04 | 3.09 / 3.75 | 0.07 / 0.09 | 78 / 83 | 7.7 / 8.6 | 52 / 56 | 1 | 1.8 / 6.5 |
| `LIBA_S5` | 2 | `LIBA_RT`, 5 s, every keyframe inertial | no | 21.88 / 31.25 | 4.06 / 6.35 | 3.09 / 3.75 | 0.08 / 0.13 | 118 / 126 | 53 / 60 | 52 / 56 | 1 | 4.8 / 15 |
| `LIBA_RS` | 2 | `LIBA_RT` with `RescaleMap` | no | 21.88 / 31.25 | 13.98 / 14.62 | 3.09 / 3.75 | 0.29 / 0.34 | 83 / 90 | 17 / 19 | 50 / 54 | 1 | 2.8 / 9.5 |
| `LIBA_RS_C1` | 2 | as above | yes | 26.77 / 33.84 | 16.49 / 18.42 | 9.86 / 13.29 | 0.40 / 0.48 | 89 / 95 | 20 / 23 | 52 / 57 | 1 | 2.8 / 9.3 |
| `LIBA_C1`, `LIBA_C1b` | 2, 3 | `LIBA_RT` | yes | 21.65 to 21.68 / 31.3 to 31.5 | 2.63 to 2.84 / 3.10 to 3.71 | 2.49 to 2.61 / 2.93 to 3.15 | 0.05 to 0.07 / 0.08 to 0.11 | 83 to 87 / 93 | 17 / 19 | 50 to 52 / 54 to 57 | 1 | 2.8 / 9.5 |
| `LIBA_C1_L150` | 3 | 150 landmarks | yes | 21.76 / 31.27 | 2.79 / 3.51 | 2.66 / 3.13 | 0.07 / 0.13 | 78 / 82 | 9.7 / 10.2 | 49 / 50 | 1 | 2.8 / 9.5 |
| `LIBA_C1_L600` | 3 | 600 landmarks | yes | 21.73 / 31.53 | 2.84 / 3.52 | 2.70 / 3.13 | 0.07 / 0.11 | 93 / 105 | 28 / 32 | 51 / 57 | 1 | 2.8 / 9.5 |
| `LIBA_C1_I5` | 3 | 5 keyframe inertial window | yes | 21.94 / 31.48 | 3.00 / 3.81 | 2.87 / 3.30 | 0.08 / 0.13 | 84 / 95 | 17 / 19 | 49 / 53 | 1 | 2.8 / 9.5 |
| `LIBA_C1_S2` | 3 | 2 s, every keyframe inertial | yes | 21.89 / 31.51 | 3.11 / 3.65 | 2.93 / 3.14 | 0.07 / 0.09 | 74 / 78 | 7.4 / 8.2 | 49 / 52 | 1 | 1.8 / 6.5 |
| `ARBA_C1` | 3 | adaptive region | yes | 21.78 / 31.45 | 2.85 / 3.71 | 2.66 / 3.30 | 0.07 / 0.12 | 83 / 91 | 18 / 20 | 50 / 52 | 1 | 2.8 / 9.5 |
| `FINAL` | 4 | `LIBA_C1_L150`, two repetitions | yes | 21.88 / 31.27 | 2.83 / 3.49 | 2.72 / 3.23 | 0.07 / 0.13 | 81 / 86 | 10.1 / 10.5 | 51 / 56 | 1 | 2.8 / 9.5 |
| `FINAL_S2` | 4 | `FINAL`, 2 s | yes | 22.19 / 31.62 | 3.29 / 3.99 | 3.07 / 3.29 | 0.08 / 0.10 | 74 / 79 | 4.5 / 4.7 | 51 / 54 | 1 | 1.8 / 6.5 |
| `FINAL_S4` | 4 | `FINAL`, 4 s, 10 keyframe inertial window | yes | 21.80 / 31.30 | 3.24 / 4.11 | 2.72 / 3.43 | 0.07 / 0.13 | 84 / 87 | 17 / 18 | 50 / 53 | 1 | 3.8 / 12.3 |
| `FINAL_S5` | 4 | `FINAL`, 5 s, 10 keyframe inertial window | yes | 21.95 / 31.59 | 3.45 / 4.27 | 2.83 / 3.48 | 0.08 / 0.13 | 95 / 108 | 30 / 36 | 49 / 56 | 1 | 4.8 / 15 |

Per bag, `FINAL` built maps of 1.74, 3.82, 2.63 and 3.46 m on `t40`, `t107`, `t115` and `t120`, and `NFR_N_S3` of 1.67, 3.42, 3.69 and 3.86 m, so the visual inertial map was better on two bags by 0.4 to 1.1 m and worse on two by 0.07 and 0.4 m. Every configuration delivered every frame, and the window's `measure` p95 stayed at 24 to 28 ms beside every mapper.

### 27.4 What the comparison establishes

1. A local inertial BA bounded in span, landmarks and iterations is real time on one core at sensor rate, a busy p95 of 81 to 86 ms against keyframes about 300 ms apart once the scale has settled (`local_mapper_vi_kf_min_interval_s` 0.3), with one keyframe per cycle in every run. The bounded NFR mapper is also real time with the same matching and span, at 119 to 164 ms, and the committed NFR mapper is not, at 1.9 to 2.9 s.
2. Its map is at least as good as the NFR mapper's, 2.83 m against 3.16 m on average, and its rows improve the window's keyframes, 2.72 m against 3.09 m decoupled, where the NFR mapper's rows worsened them, 3.68 m against 3.32 m. Neither changes the output, because a 3 s map cannot observe the scale error the window carries from its take-off (§27.2 items 2 and 3).
3. The local map's length is best at about 3 s, 9 to 10 keyframes at 0.3 s spacing. One second holds too little parallax for the map to add to the window (3.39 m), and 4 to 5 s with an inertial window of 10 keyframes adds fixed outer keyframes that the window's drift has already displaced (3.24 and 3.45 m) at a higher cost.
4. ORB-SLAM3's fixed outer keyframes are the right outer window. Sibley's adaptive region gave the same map (2.85 against 2.84 m), and free outer keyframes held by the recovered NFR factors broke it (§27.2 item 4).
5. Scale anchoring of the window cannot come from a local map of 1 to 5 s on these flights. It needs a horizon that holds the accelerations of the take-off, the helix and the start of the edge, as ORB-SLAM3's scale refinement over all keyframes up to 75 s after initialisation does [5 of the plan], which belongs to the global map of the planned third level rather than to the local mapper.

## 28. Fourth ablation, take-off accumulation, map levels, the $\mathbf{T}_{mw}$ gate and edge devices (2026-11-27)

The fourth ablation answered the review of §11 of `../plans/vislam_ablation.md`, whose decision is §12 there. It ran on the harness of §27.1 with four additions in the scratch tree `/ws/scratch/vislam_rt/basalt`, and its runs are `runs/s5` to `runs/s7`.

### 28.1 Harness additions

1. Longer segments. `data_long` holds the four square bags from rest to 20 s after the vehicle is 57 m along the first edge, 65 to 76 s of sensor time and 1,229 frames on `t115`, which include the first corner of the square, a 90 degree turn at about 14 m/s and 150 m altitude.
2. Edge device emulation. `ABL_MAPPER_DILATE` $= k$ makes the mapper thread sleep $(k - 1)$ times the time of each stage of `MapperBase::MapLocally` and of each iteration of `LocalMapperVI::LocalInertialBa` and `NfrMapper::optimize`, so the mapper runs $k$ times slower while the abort still sees keyframes arrive between iterations. The window is not dilated. The factors come from Geekbench 6 single core scores, 3,359 for the Ryzen 9 9950X at 5.7 GHz, 774 for the Raspberry Pi 5 (Raspberry Pi's own average of one hundred runs, against 340 for the Raspberry Pi 4 in the same table) and about 780 to 810 for user submitted runs of the Jetson Orin Nano Super developer kit, so $k$ = 4.3 stands for the Pi 5 and the Orin Nano Super and $k$ = 10 for the Pi 4B. A single core score does not capture memory bandwidth or cache size, so these factors are a first order emulation.
3. Map levels. `map_kf_pose.csv` gained a `level` column, 2 for a keyframe the next optimisation frees, 1 for a constant keyframe of the local map and 0 for a keyframe written once when it leaves the local map, and a record `map_levels.csv` counts the keyframes and landmarks of each level per cycle. `MapperBase::mvpGlobalKfs` holds every culled keyframe's last pose.
4. New mechanisms, each behind a key. `local_mapper_match_neighbours` sets the temporal neighbours of `MatchLocal` (5 before). `local_mapper_vi_init` and `local_mapper_nfr_init` make either mapper hold every keyframe from the first, run an inertial only optimisation of scale, gravity, biases and velocities over them each cycle (`coarseInertialOptimise` in `include/basalt/vi_estimator/coarse_inertial.h`, on the residual `IntegratedImuMeasurement::residualGS` of the window's own gravity and scale block), and once a gate passes apply the similarity and run one large adjustment before culling resumes. `local_mapper_nfr_active_kfs` frees only the newest keyframes of the NFR map and linearises only the landmarks they observe, and `local_mapper_nfr_active_sim3` fits a scale, roll and pitch of the active keyframes about the oldest of them before each optimisation. `vio_global_map_drift_refit_m` and `_reject_m` are the gate of §10.5 Change 6 of the plan, refitting $\mathbf{T}_{mw}$ above 0.5 m until the disagreement falls below 0.125 m and rejecting the map above 5 m.

### 28.2 Mechanisms found

1. The window diverges at the first corner. Over the longer segments every configuration's output RMS was 85 to 100 m against 21.9 m to the halfway point, identically for every mapper when decoupled, so the window, not the mapper, fails in the turn at 14 m/s. The rows of the NFR mapper started at its own coarse fit lowered it to 86.7 m and those of the visual inertial mapper did not change it.
2. The inertial only fit over fixed poses needs the poses' own noise in its covariance. Over the NFR mapper's keyframes, 0.16 s apart, the preintegrated position covariance of an interval is about $10^{-8}$ m$^2$, so centimetre noise of the window's poses dominated the residuals and the fit returned a scale of 0.11 to 0.3 at a cost 30 to 70 times that of the same fit over the visual inertial map, whose poses its local inertial BA had already made inertially consistent. Fitting the window's published poses instead of the map's gave the same failure, so the poses' origin was not the cause. Adding $2 \sigma_p^2$ to the position block and $2 \sigma_r^2$ to the rotation block of each interval's covariance, with $\sigma_p$ = 0.02 m and $\sigma_r$ = 0.2 degree (`local_mapper_init_pose_std`, `_rot_std_deg`), brought both mappers' fits to 0.99 to 1.07 on `t115`.
3. Even with that term the take-off fit is not reliable. Against the correction each bag needs, the inverse of the window's scale ratio of §27.2 item 2 (1.02, 0.93, 1.11 and 1.10 on `t40`, `t107`, `t115` and `t120`), the scale applied was 0.82, 0.93, 1.06 and 0.57 by the visual inertial mapper and 0.94, 0.83, 0.98 and 0.64 by the NFR mapper, right on one bag in four, with a reported standard deviation of 0.023 to 0.041 throughout. The gate's 0.01 was never met, so every start was forced at the 30 s bound. The estimates lean below one, as the errors in variables bias of a regression on noisy fixed poses predicts, over a climb at nearly constant velocity that holds little acceleration.
4. The large adjustment after the fit stalls the mapper. Over about 100 keyframes it took 4.6 to 7.1 s with 300 landmarks and 3 iterations, and 53 to 64 s with 1,000 landmarks and 10 iterations, during which 40 to 100 keyframes queued, and the maps that followed were worse, 11 to 15 m against 4.0 m.
5. The NFR active window does not save time at an equal map length. With 10 active keyframes and the rest of a 6 s map constant, its busy p95 was 396 ms against 205 ms for the whole 3 s map, because every landmark an active keyframe observes is still linearised with all its observations, and the active variant adds a full cost evaluation per iteration to keep its error comparable.
6. The $\mathbf{T}_{mw}$ gate stays open once the window drifts. With the threshold of 0.5 m it refitted on 53 % of frames beside the NFR mapper and 73 % beside the visual inertial one, with transforms of up to 1.9 and 9.6 m, and changed neither map by more than 0.2 m.
7. On a slower core the front end, not the adjustment, breaks the budget. At $k$ = 4.3 the visual inertial mapper's median cycle grew from 80 to 307 ms against keyframes about 300 ms apart, its p95 reached 1.9 to 3.1 s with backlogs of 16 to 39 keyframes, and its optimisation p95 only from 10 to 22 ms. The matching of ten neighbours reached 347 to 536 ms and the detection of 1,800 ORB corners about 47 ms. The NFR mapper's p95 reached 4.9 to 7.4 s at $k$ = 4.3 and 11.5 to 16.4 s at $k$ = 10.

### 28.3 Results

Every cell is the mean over the four bags of the per bag value, then the worst bag. Experiment 5 ran on the longer segments and Experiment 6 on the segments of §27, so their absolute errors are not comparable with each other. Start is the time of the coarse similarity from the first frame, $s$ the scale it applied, and active, constant and global the median keyframes of each level.

Experiment 5, desktop, longer segments.

| Label | Mapper and changes | Map ATE (m) | Window ATE (m) | Busy p95 (ms) | Optimisation p95 (ms) | Largest batch | Start (s) | $s$ applied | Active / constant / global keyframes | $\mathbf{T}_{mw}$ refit fraction, largest (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| `E5_VI` | VI, 3 s, start at the fold, rows, 10 neighbours | 3.98 / 4.94 | 3.43 / 3.83 | 122 / 135 | 11 / 13 | 1 | – | – | 7 / 2 / 181 | – |
| `E5_VI_TMW` | as above with the gate | 4.16 / 4.92 | 3.33 / 3.76 | 127 / 146 | 12 / 15 | 1 | – | – | 7 / 2 / 181 | 0.73, 9.6 |
| `E5_VI_INIT` | VI, accumulation from the first keyframe, coarse fit, adjustment of 300 landmarks and 3 iterations | 15.06 / 31.75 | 8.13 / 12.71 | 541 / 674 | 411 / 470 | 40 / 52 | 30.3 | 0.84 / 1.06 | 9 / 3 / 227 | – |
| `E5_VI_INIT_TMW` | as above with the gate | 15.37 / 30.13 | 4.65 / 6.36 | 411 / 488 | 309 / 373 | 25 / 35 | 30.3 | 0.84 / 1.06 | 8 / 2 / 227 | 0.48, 22.0 |
| `E5_VI_INIT_BIG` | as `E5_VI_INIT`, 1,000 landmarks and 10 iterations | 11.03 / 26.63 | 3.53 / 4.85 | 801 / 997 | 623 / 774 | 100 | 30.9 | 0.82 / 1.05 | 10 / 43 / 160 | – |
| `E5_NFR` | NFR, 3 s, 10 neighbours | 3.37 / 4.18 | 3.59 / 4.46 | 205 / 272 | 75 / 81 | 2 | – | – | 17 / 0 / 411 | – |
| `E5_NFR_ROWS` | as above with rows | 2.88 / 3.53 | 3.01 / 3.68 | 185 / 195 | 73 / 80 | 2 | – | – | 17 / 0 / 411 | – |
| `E5_NFR_TMW` | as `E5_NFR` with the gate | 3.36 / 4.14 | 3.58 / 4.42 | 199 / 220 | 79 / 91 | 2 / 3 | – | – | 17 / 0 / 411 | 0.53, 1.9 |
| `E5_NFR_ACT` | NFR, 10 active keyframes in a 6 s map | 3.56 / 4.57 | 3.72 / 4.68 | 396 / 458 | 167 / 201 | 3 / 4 | – | – | 10 / 19 / 392 | – |
| `E5_NFR_ACT_ROWS` | as above with rows | 3.67 / 5.94 | 3.76 / 6.08 | 399 / 482 | 172 / 203 | 4 | – | – | 10 / 17 / 391 | – |
| `E5_NFR_ACT_SIM3` | as `E5_NFR_ACT` with the scale and tilt of the active keyframes | 3.59 / 4.70 | 3.72 / 4.69 | 524 / 694 | 223 / 250 | 4 / 5 | – | – | 10 / 20 / 391 | – |
| `E5_NFR_ACT_SIM3_ROWS` | as above with rows | 3.39 / 4.53 | 3.48 / 4.46 | 838 / 1,461 | 326 / 510 | 8 / 11 | – | – | 10 / 21 / 389 | – |
| `E5_NFR_INIT` | NFR, accumulation and coarse fit | 13.78 / 31.78 | 3.78 / 4.76 | 708 / 980 | 316 / 427 | 11 | 30.8 | 0.85 / 0.98 | 19 / 0 / 411 | – |
| `E5_NFR_INIT_ROWS` | as above with rows | 22.20 / 45.71 | 14.11 / 28.25 | 713 / 1,033 | 324 / 445 | 11 | 31.0 | 0.85 / 0.98 | 19 / 0 / 411 | – |
| `E5_NFR_ACT_INIT` | NFR, active window, accumulation and coarse fit | 13.66 / 31.82 | 3.77 / 4.76 | 848 / 1,293 | 259 / 317 | 11 | 30.4 | 0.85 / 0.98 | 10 / 27 / 391 | – |
| `E5_NFR_ACT_INIT_ROWS` | as above with rows | 20.13 / 42.19 | 11.53 / 21.35 | 804 / 1,288 | 260 / 344 | 11 | 30.6 | 0.85 / 0.98 | 10 / 26 / 392 | – |
| `E5_NFR_ACT_INIT_TMW` | as `E5_NFR_ACT_INIT` with the gate | 13.66 / 31.55 | 3.72 / 4.74 | 741 / 1,050 | 255 / 296 | 10 / 11 | 30.3 | 0.85 / 0.98 | 10 / 26 / 392 | 0.95, 19.8 |

Experiment 6, the constant window at three core speeds, the segments of §27. The visual inertial mapper ran with a 10 keyframe inertial window, so a longer span adds constant keyframes, and the NFR mapper with every keyframe active at 3 s and 10 active keyframes at 6 and 12 s.

| Label | $k$ | Map ATE (m) | Window ATE (m) | Busy median (ms) | Busy p95 (ms) | Optimisation p95 (ms) | Matching p95 (ms) | Largest batch | Span (s) | Active / constant keyframes |
|---|---|---|---|---|---|---|---|---|---|---|
| `E6_VI_S3` | 1 | 3.19 / 3.86 | 2.75 / 3.46 | 80 / 83 | 116 / 125 | 10 / 12 | 82 / 91 | 1 | 3.2 | 8 / 2 |
| `E6_VI_S6` | 1 | 4.35 / 5.57 | 2.95 / 3.71 | 107 / 119 | 167 / 175 | 51 / 58 | 89 / 98 | 1 | 6.2 | 10 / 8 |
| `E6_VI_S12` | 1 | 5.89 / 6.73 | 3.17 / 3.73 | 175 / 178 | 215 / 246 | 104 / 112 | 88 / 92 | 1 | 12.1 | 10 / 23 |
| `E6_VI_S3` | 4.3 | 3.18 / 3.97 | 2.75 / 3.47 | 307 / 318 | 1,901 / 2,442 | 22 / 26 | 347 / 453 | 16 / 26 | 3.2 | 8 / 2 |
| `E6_VI_S6` | 4.3 | 3.12 / 3.73 | 2.88 / 3.53 | 322 / 333 | 2,353 / 3,079 | 71 / 82 | 418 / 553 | 22 / 32 | 6.1 | 10 / 9 |
| `E6_VI_S12` | 4.3 | 2.95 / 3.61 | 2.80 / 3.56 | 332 / 348 | 3,119 / 3,758 | 298 / 340 | 536 / 653 | 28 / 39 | 10.3 | 10 / 22 |
| `E6_VI_S3` | 10 | 2.56 / 3.29 | 2.59 / 3.29 | 478 / 492 | 15,731 / 22,542 | 12 / 13 | 1,287 / 1,869 | 80 / 100 | 2.6 | 7 / 2 |
| `E6_VI_S6` | 10 | 2.55 / 3.13 | 2.56 / 3.14 | 449 / 486 | 17,878 / 25,123 | 25 / 37 | 1,457 / 2,073 | 83 / 100 | 2.5 | 7 / 2 |
| `E6_VI_S12` | 10 | 2.67 / 3.32 | 2.68 / 3.32 | 468 / 501 | 18,427 / 23,796 | 46 / 119 | 1,504 / 1,972 | 90 / 100 | 2.5 | 7 / 2 |
| `E6_NFR_S3` | 1 | 2.83 / 3.36 | 2.93 / 3.42 | 105 / 113 | 198 / 253 | 68 / 85 | 108 / 134 | 2 | 3.0 | 14 / 0 |
| `E6_NFRA_S6` | 1 | 3.92 / 6.86 | 3.77 / 6.19 | 129 / 138 | 303 / 349 | 100 / 127 | 159 / 192 | 3 | 6.0 | 10 / 14 |
| `E6_NFRA_S12` | 1 | 3.13 / 4.03 | 3.21 / 3.91 | 140 / 149 | 725 / 939 | 257 / 362 | 337 / 469 | 8 / 11 | 12.0 | 10 / 39 |
| `E6_NFR_S3` | 4.3 | 3.11 / 4.06 | 3.23 / 4.13 | 1,730 / 3,327 | 4,900 / 5,560 | 322 / 419 | 883 / 1,001 | 14 / 18 | 3.9 | 19 / 0 |
| `E6_NFRA_S6` | 4.3 | 3.37 / 4.40 | 3.47 / 4.50 | 1,713 / 3,433 | 5,587 / 6,403 | 888 / 1,095 | 882 / 1,033 | 13 / 18 | 6.6 | 10 / 23 |
| `E6_NFRA_S12` | 4.3 | 3.45 / 4.47 | 3.56 / 4.54 | 1,769 / 3,542 | 7,411 / 8,848 | 2,394 / 3,145 | 893 / 1,057 | 14 / 18 | 9.5 | 10 / 40 |
| `E6_NFR_S3` | 10 | 3.09 / 3.99 | 3.21 / 4.06 | 5,310 / 7,385 | 11,548 / 12,489 | 802 / 930 | 905 / 981 | 14 / 18 | 4.4 | 19 / 0 |

When the mapper cannot keep up, its cycles drain batches of up to 100 keyframes and the culling then leaves maps of 2.5 s, so the map errors of the rows with $k$ = 10 come from a map that is updated every 15 to 20 s and are not a sign of a better mapper.

Experiment 7, the front end budget of the visual inertial mapper at three core speeds, the segments of §27. Every variant keeps the 3 s map, the 10 keyframe inertial window and 150 landmarks of `FINAL` unless stated. P is `mapper_detection_num_points` (1,800 before), N `local_mapper_match_neighbours` and I `local_mapper_vi_kf_min_interval_s`, the keyframe spacing once the scale has settled (0.3 s before).

| Label | $k$ | Map ATE (m) | Window ATE (m) | Busy median (ms) | Busy p95 (ms) | Optimisation p95 (ms) | Matching p95 (ms) | Largest batch | Span (s) / keyframes |
|---|---|---|---|---|---|---|---|---|---|
| `E7_VI_P600`, N 10 | 1 | 2.80 / 4.38 | 2.90 / 3.60 | 23 / 24 | 43 / 44 | 8.3 / 9.2 | 25 / 26 | 1 | 3.1 / 9 |
| `E7_VI_P600`, N 10 | 4.3 | 3.32 / 4.58 | 2.85 / 3.56 | 122 / 134 | 181 / 192 | 43 / 46 | 26 / 29 | 1 | 3.1 / 9 |
| `E7_VI_P600`, N 10 | 10 | 3.02 / 3.62 | 2.87 / 3.22 | 207 / 223 | 677 / 966 | 41 / 44 | 45 / 66 | 6 / 7 | 3.2 / 9 |
| `E7_VI_N5P600` | 1 | 2.71 / 4.22 | 3.04 / 3.64 | 21 / 23 | 32 / 34 | 8.0 / 8.5 | 17 / 21 | 1 | 3.1 / 9 |
| `E7_VI_N5P600` | 4.3 | 2.77 / 4.28 | 2.91 / 3.48 | 104 / 110 | 159 / 166 | 45 / 49 | 18 / 21 | 1 | 3.1 / 9 |
| `E7_VI_N5P600` | 10 | 3.44 / 5.60 | 2.70 / 3.17 | 203 / 216 | 315 / 326 | 46 / 56 | 18 / 19 | 2 | 3.1 / 9 |
| `E7_VI_N5P600I05`, 4 s | 1 | 2.85 / 4.04 | 2.78 / 3.33 | 15 / 16 | 27 / 29 | 4.6 / 5.4 | 14 / 15 | 1 | 4.3 / 7 |
| `E7_VI_N5P600I05`, 4 s | 4.3 | 2.90 / 4.18 | 2.76 / 3.22 | 73 / 77 | 137 / 142 | 30 / 33 | 15 / 17 | 1 | 4.3 / 7 |
| `E7_VI_N5P600I05`, 4 s | 10 | 3.65 / 4.96 | 3.00 / 3.62 | 163 / 172 | 281 / 289 | 36 / 41 | 15 / 16 | 1 | 4.3 / 7 |
| `E7_VI_N3P400I08`, 6 s, 6 keyframe inertial window | 1 | 3.07 / 4.34 | 2.84 / 3.39 | 8.6 / 10 | 17 / 19 | 4.1 / 4.6 | 6.5 / 7.5 | 1 | 6.6 / 8 |
| `E7_VI_N3P400I08`, 6 s, 6 keyframe inertial window | 4.3 | 3.27 / 4.35 | 2.87 / 3.39 | 43 / 45 | 88 / 97 | 27 / 29 | 7.1 / 9.5 | 1 | 6.6 / 8 |
| `E7_VI_N3P400I08`, 6 s, 6 keyframe inertial window | 10 | 3.59 / 4.47 | 2.91 / 3.43 | 106 / 114 | 177 / 185 | 55 / 62 | 6.4 / 6.8 | 1 | 6.6 / 8 |
| `E7_NFR_N5P600`, NFR 3 s | 1 | 3.49 / 4.08 | 3.44 / 4.20 | 28 / 30 | 55 / 67 | 28 / 35 | 22 / 27 | 1 | 3.0 / 11 |
| `E7_NFR_N5P600`, NFR 3 s | 4.3 | 2.72 / 3.23 | 2.86 / 3.35 | 136 / 141 | 264 / 301 | 98 / 103 | 29 / 38 | 3 / 4 | 3.0 / 11 |
| `E7_NFR_N5P600`, NFR 3 s | 10 | 2.91 / 3.72 | 3.06 / 3.90 | 331 / 471 | 2,495 / 2,860 | 288 / 357 | 133 / 148 | 14 / 18 | 3.2 / 18 |

8. The number of ORB corners the mapper detects sets the cost of its front end. Matching a new keyframe against a neighbour compares every pair of descriptors, so its cost grows with the square of the corners, and 600 corners instead of 1,800 cut the matching p95 from 82 to 25 ms and the busy p95 from 116 to 43 ms on the desktop without worsening the map (2.80 against 3.19 m), since the adjustment keeps 150 landmarks either way.
9. A mapper is real time on a device when its busy p95 stays below the keyframe spacing and its batches stay at one keyframe. With 600 corners the visual inertial mapper meets that on the Pi 5 and the Orin Nano Super with ten neighbours and 0.3 s spacing (181 ms), and on the Pi 4B with five neighbours and 0.5 s spacing (281 ms), or three neighbours, 400 corners and 0.8 s spacing (177 ms). The NFR mapper with 600 corners and five neighbours keeps a batch of 3 to 4 at $k$ = 4.3, since it takes every keyframe the window publishes, about 0.16 s apart, and is not real time at $k$ = 10.
10. A longer constant window does not improve the map on the desktop. At $k$ = 1 the visual inertial map's ATE grew from 3.19 m at 3 s (2 constant keyframes) to 4.35 m at 6 s (8) and 5.89 m at 12 s (23), because the constant keyframes keep the window's drift of the seconds before and the active keyframes are fitted to their landmarks. The NFR mapper at 12 s with 10 active keyframes reached 3.13 m against 2.83 m at 3 s with every keyframe active. The history beyond 3 s therefore belongs to the global map, which keeps it for a loop closure, rather than to the constant window.
11. The window itself was not dilated. Its `measure` p95 of 24 to 28 ms on one desktop core would be about 105 to 120 ms at $k$ = 4.3 against a frame period of 54 ms, so on the edge devices the window, not the mapper, is the first budget to fail, and it needs its own measurement on the device.

## 29. Fifth ablation, the take-off keyframes of the local mapper (2026-11-28)

The fifth ablation asked why the visual inertial mapper of the third and fourth ablations drops every keyframe published before the fold, whether holding those keyframes in the local inertial BA hurts, and whether either of two alternatives keeps them without harm, collecting them unadjusted until the fold, or adjusting them while the map's own scale is blended with the window's corrections. Its plan and decision are §13 of `../plans/vislam_ablation.md`, its experiment identifiers are decoded in Appendix A.4 (Experiment 8), and its runs are `/ws/scratch/vislam_rt/runs/s8`.

### 29.1 Harness facts

1. The container changed its operating system between two sessions of 2026-11-28, from Debian 12 to Ubuntu 22.04 with OpenCV 4.5.4 and `fmt` 8, and the binary built on 2026-11-27 stopped at load (`libfmt.so.9: cannot open shared object file`, status 127 in 0 s), which ended 66 replays of the first launch. The same scratch sources were rebuilt in `/ws/scratch/vislam_rt/build_jammy`, and every replay of Experiment 8 ran on that build, the 42 replays of the old build being kept in `runs/s8_debian` and not used. On the new build `E8_VI_DROP`, which is `E7_VI_P600`, reproduced Experiment 7 within 0.2 m, a map ATE of 2.83 m and 4.21 m against 2.80 m and 4.38 m, and a busy p95 of 45 ms against 43 ms on the desktop and 180 ms against 181 ms at $k$ = 4.3.
2. `map_ate4` of `compare2.py` counts only the keyframes whose last row in `map_kf_pose.csv` carries the final correction epoch, so a take-off keyframe culled before the fold drops out of it, and a map that holds the take-off keyframes is scored on a different set from one that does not. Experiment 8 therefore reports the map ATE over the keyframes published from the fold on, which every variant holds, and the take-off ATE over the keyframes published before it, each set aligned by a yaw and a translation on its own (`/ws/scratch/vislam_rt/tools/takeoff.py`, summarised by `tools/e8.py`). The fold time of a bag is the first keyframe of `E8_VI_DROP`'s map. Every variant opens its rows at the fold, so the window is decoupled from the mapper and identical across variants up to it.
3. Three scratch keys carry the mechanisms. `local_mapper_vi_hold_until_fold` 1 returns from `LocalMapperVI::OptimiseMap` while the newest keyframe was published in the gravity and scale period, so the map collects keyframes, landmarks and the window's corrections without adjusting them, and 2 also holds the culling through `CullingHeld`. `local_mapper_vi_scale_fuse_w` $w \ge 0$ replaces the scale of each correction the map follows by the blend of §29.2 item 2, writing each correction's gap and applied scale to `map_scale_fuse.csv`, and keeps a copy of the window's pose of every keyframe held, `mvpVioPose`, in the window's current world. `local_mapper_archive_takeoff` keeps the window's pose and correction epoch of every keyframe that `local_mapper_start_after_fold` drops, and at the first keyframe after the fold carries each one to the latest epoch with `GravityScaleCorrectionLog::Between` and writes it to the global map and to `map_kf_pose.csv` at level 0.

### 29.2 Why the keyframes were dropped, and the blend of the scale

1. The documents show that the drop was inherited, not measured on these flights. The second ablation tested the start as its dimension S (§8.3 of the plan), on the hypothesis that the window should fix scale and gravity before the map sees a keyframe. Its clean pairs found the two starts equivalent within the spread, and the start at the fold slightly better, a map ATE of 0.84 m against 0.95 m for the NFR mapper (`M1_S1_C0_A0` against `REF`), 0.85 m against 0.94 m for the local inertial BA decoupled (`M3_S1_C0_A0` against `M3_fol_C0_A0`) and 0.71 m against 0.91 m with rows (`M3_S1_C1_A1` against `M3_fol_C1_A1`), with a map tilt p95 of 1.49 to 1.56° against 2.57 to 2.61° for the local inertial BA (§25.2 item 2, pooled with `final_table2.py` on 2026-11-28). The second ablation's decision kept the NFR mapper following from the release so that a loop closure could use the take-off keyframes (§9.1 item 5 of the plan). The third ablation then built every visual inertial candidate from the configuration `M3_S1_C0_A0` (`/ws/scratch/vislam_rt/tools/mkcfg.py`), and the plan's Change 12 justified the start at the fold afterwards by the equivalence of §25.2 item 2 and by the 3 s span, which culls the period's keyframes within 3 s anyway. No experiment of the third or fourth ablation compared the two starts, and the NFR mapper of both followed from the release, so only the visual inertial mapper dropped the take-off keyframes. Experiment 5's accumulation variants did hold them, but together with a coarse fit and a large adjustment whose failures (§28.2 items 3 and 4) say nothing about the keyframes themselves.
2. The blend. Let $g$ be the map's log scale over the window's just before a correction, measured as the log of the ratio of the map's to the window's summed displacements between consecutive keyframes held, and let $\Delta$ be the correction's log scale step. A map that follows applies $\Delta$ and keeps the gap $g$. Two estimates of the true scale relative to the window's world before the correction are then at hand, the map's own, which its inertial factors have moved to $g$, and the window's corrected one, $\Delta$. The blended log scale with the window's weight $w$ is

$$\ell = w \Delta + (1 - w) g,$$

and the map is scaled by the difference between it and its present log scale $g$,

$$\delta = \ell - g = w (\Delta - g),$$

so $w$ = 0 leaves the map at its own scale, $w$ = 1 moves it onto the window's corrected scale at every correction, and $w$ = 0.5 halves the disagreement. The rotation of the correction is applied in full in every case, so the map keeps the window's gravity.
3. The window rescales its own world substantially before the fold. Summed over the corrections the map received, the window's world grew by a factor of 1.85 on `t40` over 41 corrections, 1.70 on `t107` over 65, 1.12 on `t115` over 30 and 2.62 on `t120` over 44, and the map that kept its own scale (`E8_VI_OWN`) disagreed with it by up to 1.31, 0.62, 0.12 and 0.38 in log scale on the same bags.

### 29.3 Results

Every cell is the mean over the four bags of each bag's median, then the worst bag, as in §28.3, with two repetitions per bag at $k$ = 1 and one at $k$ = 4.3. The map ATE after the fold and the take-off ATE are those of §29.1 item 2. The scale gap is the mean $|g|$ over a run's corrections, and the scale applied the sum of $\delta$ over them.

| ID | $k$ | Replays | Output RMS (m) | Map ATE after the fold (m) | Take-off ATE (m) | Take-off keyframes | Global keyframes | Map drift (%) | Busy p95 (ms) | Optimisation p95 (ms) | Largest batch | Scale gap at corrections | Scale applied at corrections |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `E8_VI_DROP` | 1 | 8 | 22.31 / 32.32 | 2.83 / 4.21 | – | 0 / 0 | 125 / 133 | 6.89 / 9.56 | 44.90 / 46.93 | 7.29 / 8.00 | 1 / 1 | – | – |
| `E8_VI_DROP` | 4.3 | 4 | 22.34 / 32.07 | 3.55 / 4.60 | – | 0 / 0 | 125 / 133 | 7.92 / 10.83 | 180.36 / 185.19 | 38.02 / 40.36 | 1 / 1 | – | – |
| `E8_VI_DROPARCH` | 1 | 8 | 22.18 / 32.32 | 2.87 / 4.32 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 6.90 / 9.62 | 44.00 / 46.37 | 7.34 / 7.97 | 1 / 1 | – | – |
| `E8_VI_DROPARCH` | 4.3 | 4 | 22.38 / 32.07 | 3.32 / 4.85 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 7.56 / 9.83 | 184.41 / 194.81 | 38.93 / 42.37 | 1 / 1 | – | – |
| `E8_VI_FOL` | 1 | 8 | 22.64 / 33.10 | 3.43 / 6.51 | 0.97 / 1.87 | 46 / 66 | 171 / 198 | 7.46 / 13.00 | 60.20 / 85.57 | 18.53 / 30.52 | 1 / 1 | – | – |
| `E8_VI_FOL` | 4.3 | 4 | 22.56 / 32.88 | 3.65 / 6.97 | 0.44 / 0.80 | 46 / 66 | 171 / 198 | 7.28 / 14.43 | 194.48 / 219.27 | 47.06 / 78.46 | 8 / 17 | – | – |
| `E8_VI_HOLD` | 1 | 8 | 22.64 / 32.92 | 3.54 / 6.54 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 7.24 / 12.54 | 61.63 / 85.48 | 7.35 / 7.96 | 1 / 1 | – | – |
| `E8_VI_HOLD` | 4.3 | 4 | 22.57 / 32.82 | 3.76 / 7.11 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 7.05 / 13.34 | 202.25 / 223.11 | 36.78 / 38.67 | 8 / 17 | – | – |
| `E8_VI_HOLDALL` | 1 | 8 | 22.64 / 32.90 | 3.53 / 6.54 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 7.20 / 12.55 | 58.62 / 75.69 | 7.07 / 7.84 | 1 / 1 | – | – |
| `E8_VI_HOLDALL` | 4.3 | 4 | 22.55 / 32.81 | 3.81 / 7.31 | 0.42 / 0.86 | 46 / 66 | 171 / 198 | 7.11 / 13.57 | 197.64 / 220.55 | 36.49 / 37.49 | 9 / 20 | – | – |
| `E8_VI_OWN` | 1 | 8 | 22.26 / 32.08 | 2.98 / 4.58 | 0.69 / 1.50 | 46 / 66 | 171 / 198 | 6.48 / 8.97 | 58.71 / 79.14 | 19.08 / 30.41 | 1 / 1 | 0.14 / 0.24 | 0.00 / 0.00 |
| `E8_VI_OWN` | 4.3 | 4 | 22.25 / 31.89 | 3.13 / 4.65 | 0.62 / 1.19 | 46 / 66 | 171 / 198 | 5.63 / 9.07 | 193.74 / 222.85 | 48.26 / 79.42 | 7 / 15 | 0.06 / 0.20 | 0.00 / 0.00 |
| `E8_VI_FUSE05` | 1 | 8 | 22.69 / 33.23 | 3.63 / 7.20 | 0.44 / 0.95 | 46 / 66 | 171 / 198 | 8.33 / 15.78 | 57.70 / 82.72 | 18.90 / 31.34 | 1 / 1 | 0.04 / 0.09 | -0.42 / -0.04 |
| `E8_VI_FUSE05` | 4.3 | 4 | 22.54 / 32.94 | 3.88 / 8.17 | 0.42 / 0.82 | 46 / 66 | 171 / 198 | 7.66 / 17.38 | 200.24 / 230.97 | 47.29 / 78.37 | 8 / 16 | 0.02 / 0.04 | 0.19 / 0.55 |
| `E8_VI_FUSE1` | 1 | 8 | 22.84 / 33.82 | 3.71 / 7.54 | 0.45 / 1.00 | 46 / 66 | 171 / 198 | 8.49 / 16.58 | 59.69 / 83.38 | 19.03 / 31.18 | 1 / 1 | 0.03 / 0.06 | -0.62 / -0.10 |
| `E8_VI_FUSE1` | 4.3 | 4 | 22.51 / 32.55 | 3.54 / 7.01 | 0.41 / 0.82 | 46 / 66 | 171 / 198 | 7.56 / 14.98 | 191.63 / 220.08 | 46.41 / 75.24 | 8 / 20 | 0.01 / 0.02 | 0.34 / 0.95 |
| `E8_NFR_DROP` | 1 | 8 | 21.87 / 32.04 | 2.96 / 3.62 | – | 0 / 0 | 250 / 265 | 7.19 / 8.31 | 70.19 / 78.91 | 28.71 / 34.56 | 1 / 1 | – | – |
| `E8_NFR_DROP` | 4.3 | 4 | 21.86 / 31.21 | 2.74 / 3.36 | – | 0 / 0 | 248 / 263 | 7.56 / 8.26 | 896.95 / 1295.95 | 118.27 / 139.30 | 8 / 11 | – | – |
| `E8_NFR_REL` | 1 | 8 | 21.89 / 32.38 | 3.01 / 4.19 | 0.43 / 0.75 | 46 / 66 | 296 / 330 | 7.33 / 8.46 | 71.39 / 80.30 | 27.79 / 34.90 | 1 / 1 | – | – |
| `E8_NFR_REL` | 4.3 | 4 | 21.86 / 31.34 | 2.72 / 3.41 | 0.43 / 0.75 | 46 / 66 | 294 / 330 | 7.42 / 8.40 | 746.57 / 1172.50 | 107.30 / 122.55 | 12 / 17 | – | – |

### 29.4 What the comparison establishes

1. Holding the take-off keyframes in the local inertial BA hurts in three ways. After the fold the map was worse, 3.43 m against 2.83 m on average and 6.51 m against 4.21 m on the worst bag, `t107`, while `t120` gained slightly (2.73 m against 3.12 m). The take-off keyframes themselves were worse after the adjustment, 0.97 m against 0.42 m for the window's own poses of the same keyframes. The cost rose, a busy p95 of 60 ms against 45 ms on the desktop and batches of up to 17 keyframes at $k$ = 4.3, so the mapper is no longer real time on the Pi 5 and the Orin Nano Super. Before the fold the keyframe spacing does not apply (it starts once the scale has settled), so the 46 to 66 take-off keyframes arrive at the window's rate of about one per 0.16 s.
2. Collecting the take-off keyframes without adjusting them until the fold, the first alternative, removes only the second harm. With or without culling before the fold (`E8_VI_HOLD`, `E8_VI_HOLDALL`) the take-off keyframes kept the window's 0.42 m, but the map after the fold was as poor as with the adjustment, 3.53 m and 3.54 m, and the batches at $k$ = 4.3 reached 17 to 20 keyframes, since detection and matching still run on every take-off keyframe. The harm after the fold is therefore made by the take-off structure the map still holds at the fold, its constant keyframes and the landmarks triangulated in a world the window rescaled by 1.1 to 2.6 (§29.2 item 3), and not by the adjustment. That these landmarks are inconsistent with the folded world is the explanation the measurements support, and it was not traced landmark by landmark.
3. Blending the scale, the second alternative, did not help. With $w$ = 0.5 and 1 the map after the fold reached 3.63 m and 3.71 m and drifted 8.3 to 8.5 %, worse than following (3.43 m, 7.5 %), and the applied scale summed to $-0.42$ and $-0.62$ in log on the desktop, shrinking the map. With $w$ = 0, which keeps the map's own scale and takes only the window's rotation, the map was the best of those that keep the take-off keyframes, 2.98 m and 4.58 m, with the lowest drift of the experiment, 6.48 % and 8.97 % against 6.89 % and 9.56 % for dropping, so applying the window's coarse scale corrections to the take-off structure is the step that damages the map. It is still 0.15 m worse than dropping on average, its take-off keyframes are worse than the window's (0.69 m), and it batches 7 to 15 keyframes at $k$ = 4.3.
4. Dropping the take-off keyframes from the local map and archiving the window's poses of them in the global map at the fold (`E8_VI_DROPARCH`) keeps every benefit of dropping and loses nothing. Its map after the fold, 2.87 m and 4.32 m, equals the dropping map within the 0.2 m spread of replays with rows (§27.1 item 4), its busy p95 stayed at 44 ms on the desktop and 184 ms at $k$ = 4.3 with one keyframe per cycle, and its global map gained the 46 to 66 take-off keyframes at the window's 0.42 m, the most accurate take-off poses of any variant. This is the architecture selected, and it closes the gap that §12.10 of the plan recorded, where the take-off keyframes of the visual inertial mapper reached neither level.
5. The NFR mapper is indifferent to its start. Following from the release (`E8_NFR_REL`) and dropping (`E8_NFR_DROP`) gave a map after the fold of 3.01 m and 2.96 m, the take-off keyframes of the following map reached the global map at 0.43 m, and both batched 8 to 17 keyframes at $k$ = 4.3 as Experiment 7 found. The NFR mapper therefore keeps following from the release, which archives its take-off keyframes through its ordinary culling.
6. The archived take-off keyframes carry a pose, an epoch and no observations, because the mapper's detection never runs on a dropped keyframe. A loop closure that must recognise the take-off area needs their ORB descriptors, which a detection at the fold or in idle cycles would provide and which was not measured.

## 30. Sixth ablation, the active window, the covisible constant history and the take-off keyframes (2026-11-28)

The sixth ablation asked two questions of the visual inertial mapper selected in §29. First, whether a map whose whole 3 s are active, with constant keyframes taken from a longer history in the covisible neighbourhood of the active ones as ORB-SLAM3 fixes them [5], anchors the map's scale in real time. Second, on the better of those maps, which way of handling the take-off keyframes is best, archiving them unadjusted, collecting them unadjusted in the local map, blending the map's own scale with the window's corrections at several weights, or adjusting them once at the fold. Its plan and decision are §14 of `../plans/vislam_ablation.md`, its identifiers are decoded in Appendix A.4 (Experiments 9 and 10), and its runs are `/ws/scratch/vislam_rt/runs/s9` and `runs/s10`.

### 30.1 Harness facts

1. Experiments 9 and 10 ran on the Ubuntu build of §29.1 item 1, on the half edge segments of the four square bags with two repetitions at $k$ = 1 and one at $k$ = 4.3, and `E9_BASE` and `E9_A3_H0` with a second repetition at $k$ = 4.3 to separate them. `E9_BASE` is `E8_VI_DROPARCH` and reproduced it, a map ATE after the fold of 2.87 m and 4.28 m against 2.87 m and 4.32 m. The build changed once between the runs, to add the spacing key of item 3, whose default is inert, and the spacing variants `E10_*_SP` ran on that binary. Every one of the 248 replays exited cleanly.
2. Four scratch keys carry the mechanisms. `local_mapper_vi_active_s` frees every keyframe of the last 3 s, keeping at least one keyframe fixed (`LocalMapperVI::ActiveCount`, shared by `LocalInertialBa` and the level logging). `local_mapper_vi_prev_link_scale` scales the noise of the inertial factor that joins the fixed previous keyframe to the active window, 100 for ORB-SLAM3's weak link and 1 for full information. `local_mapper_vi_fold_ba_landmarks` and `_iterations` run one local inertial BA over every keyframe held at the first cycle after the fold, without the abort, after `local_mapper_vi_hold_until_fold` 2 has held the culling. `local_mapper_vi_space_before_fold` applies `local_mapper_vi_kf_min_interval_s` also before the scale has settled. `map_const_covis.csv` logs, for each adjustment, the active and constant keyframes, the constant keyframes that observe a landmark of the adjustment, their age and their shared observations. Its first name, `map_covis.csv`, collided with an existing record of the logger, which overwrote it.
3. The constant keyframes of the local inertial BA are covisible by construction. The linearisation takes every observation of the selected landmarks from every keyframe of the map (`LinearizationAbsQR`, whose landmark set is the `local` argument), so a fixed keyframe contributes exactly when it observes a selected landmark, which is ORB-SLAM3's set of fixed covisible keyframes. The size of the constant window is therefore the history the map holds beyond the active window, the span less 3 s, and the covisibility table of §30.2 counts how much of it shares landmarks.
4. Detection and matching run on every keyframe the map ingests before the fold in each variant that starts at the release, a median of 5.1 ms and 10.2 ms per cycle on the desktop in `E8_VI_HOLDALL`, with no optimisation when the adjustment is held. Its take-off keyframes therefore carry ORB corners, tracks and landmarks, and reach the global map with their observations and points when culled, unlike the pose only archive of `E8_VI_DROPARCH` (§29.4 item 6).

### 30.2 Results

Every cell is the mean over the four bags of each bag's median, then the worst bag, as in §29.3, with the map ATE after the fold, the take-off ATE and the window ATE after the fold of §29.1 item 2.

Experiment 9, the active window and the covisible constant history. `E9_BASE` frees the newest 10 keyframes of a 3 s map (7 to 8 in practice, since at least two stay fixed), and every `E9_A3_*` frees the whole of the last 3 s, followed by a constant history of 0.3, 3, 6 or 12 s.

| ID | $k$ | Replays | Output RMS (m) | Map ATE after the fold (m) | Window ATE after the fold (m) | Map 4 s scale error | Map drift (%) | Busy p95 (ms) | Cycles over 300 ms | Optimisation p95 (ms) | Largest batch |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `E9_BASE` | 1 | 8 | 22.26 / 32.33 | 2.87 / 4.28 | 2.88 / 3.61 | 0.06 / 0.09 | 6.95 / 9.63 | 44.46 / 45.86 | 0.00 / 0.00 | 7.41 / 8.36 | 1 / 1 |
| `E9_BASE` | 4.3 | 8 | 22.39 / 32.04 | 3.31 / 4.78 | 2.87 / 3.69 | 0.07 / 0.09 | 7.55 / 9.83 | 182.75 / 188.93 | 0.00 / 0.00 | 37.24 / 40.75 | 1 / 1 |
| `E9_A3_H0` | 1 | 8 | 22.16 / 32.07 | 2.77 / 3.69 | 2.87 / 3.39 | 0.07 / 0.09 | 6.29 / 9.24 | 46.41 / 49.36 | 0.00 / 0.00 | 8.60 / 9.45 | 1 / 1 |
| `E9_A3_H0` | 4.3 | 8 | 22.26 / 31.96 | 3.56 / 4.35 | 3.11 / 3.71 | 0.07 / 0.09 | 7.81 / 11.34 | 189.00 / 199.12 | 0.00 / 0.00 | 40.71 / 42.91 | 1 / 1 |
| `E9_A3_H3` | 1 | 8 | 21.89 / 31.35 | 3.15 / 4.24 | 2.84 / 3.65 | 0.07 / 0.10 | 7.00 / 8.31 | 63.61 / 67.16 | 0.00 / 0.00 | 26.37 / 32.27 | 1 / 1 |
| `E9_A3_H3` | 4.3 | 4 | 22.08 / 31.76 | 3.31 / 4.38 | 2.69 / 3.15 | 0.07 / 0.09 | 7.50 / 10.67 | 215.82 / 228.36 | 0.00 / 0.00 | 80.75 / 85.39 | 1 / 1 |
| `E9_A3_H6` | 1 | 8 | 21.86 / 31.13 | 3.54 / 4.56 | 3.02 / 3.84 | 0.07 / 0.10 | 7.53 / 8.88 | 95.98 / 117.25 | 0.00 / 0.00 | 59.31 / 83.15 | 1 / 1 |
| `E9_A3_H6` | 4.3 | 4 | 21.91 / 31.68 | 3.49 / 5.43 | 2.66 / 3.12 | 0.06 / 0.08 | 8.06 / 12.89 | 272.98 / 329.42 | 0.04 / 0.11 | 114.95 / 128.85 | 2 / 2 |
| `E9_A3_H12` | 1 | 8 | 21.87 / 31.16 | 3.45 / 4.22 | 2.96 / 3.53 | 0.07 / 0.10 | 7.35 / 8.63 | 189.01 / 214.57 | 0.00 / 0.00 | 145.20 / 172.98 | 1 / 1 |
| `E9_A3_H12` | 4.3 | 4 | 21.87 / 31.39 | 3.19 / 4.46 | 2.87 / 3.54 | 0.07 / 0.10 | 6.92 / 9.22 | 498.65 / 689.85 | 0.31 / 0.37 | 240.34 / 356.33 | 4 / 6 |
| `E9_A3_H6_N20` | 1 | 8 | 21.85 / 31.13 | 3.52 / 4.55 | 3.02 / 3.84 | 0.07 / 0.10 | 7.52 / 8.93 | 110.05 / 130.22 | 0.00 / 0.00 | 58.94 / 72.08 | 1 / 1 |
| `E9_A3_H6_N20` | 4.3 | 4 | 21.90 / 31.54 | 3.35 / 5.15 | 2.74 / 3.43 | 0.06 / 0.08 | 7.73 / 11.91 | 316.96 / 372.34 | 0.10 / 0.21 | 99.95 / 114.93 | 2 / 3 |
| `E9_A3_H6_IN1` | 1 | 8 | 22.03 / 31.34 | 4.70 / 8.13 | 3.26 / 4.65 | 0.07 / 0.10 | 9.16 / 12.55 | 108.84 / 121.33 | 0.00 / 0.00 | 67.54 / 81.91 | 1 / 1 |
| `E9_A3_H6_IN1` | 4.3 | 4 | 21.91 / 31.58 | 4.07 / 5.71 | 2.89 / 3.43 | 0.07 / 0.08 | 8.49 / 12.66 | 276.41 / 319.82 | 0.05 / 0.14 | 118.64 / 128.39 | 1 / 2 |
| `E9_A3_H6_L300` | 1 | 8 | 21.83 / 31.12 | 3.42 / 4.49 | 2.98 / 3.79 | 0.07 / 0.10 | 7.62 / 9.20 | 134.87 / 169.67 | 0.00 / 0.00 | 99.31 / 125.54 | 1 / 1 |
| `E9_A3_H6_L300` | 4.3 | 4 | 21.90 / 31.57 | 3.64 / 6.18 | 2.72 / 3.29 | 0.06 / 0.08 | 8.13 / 12.39 | 296.47 / 359.55 | 0.08 / 0.21 | 134.92 / 165.13 | 2 / 3 |

The constant keyframes at $k$ = 1, medians over each run's second half, mean over the bags.

| ID | Active keyframes | Constant keyframes | Covisible constant keyframes | Covisible history (s) | Shared observations |
|---|---|---|---|---|---|
| `E9_BASE` | 7.2 | 2.0 | 2.0 | 2.8 | 189 |
| `E9_A3_H0` | 8.8 | 1.0 | 1.0 | 3.1 | 84 |
| `E9_A3_H3` | 8.8 | 7.9 | 7.5 | 5.8 | 433 |
| `E9_A3_H6` | 8.5 | 15.2 | 11.8 | 8.1 | 483 |
| `E9_A3_H12` | 8.5 | 29.5 | 14.8 | 8.8 | 481 |
| `E9_A3_H6_N20` | 8.5 | 15.2 | 11.8 | 8.1 | 484 |
| `E9_A3_H6_IN1` | 9.0 | 15.8 | 12.2 | 8.2 | 490 |
| `E9_A3_H6_L300` | 8.5 | 15.5 | 12.0 | 8.1 | 564 |

Experiment 10, the take-off keyframes on the 3 s active window of `E9_A3_H0`.

| ID | $k$ | Replays | Output RMS (m) | Map ATE after the fold (m) | Take-off ATE (m) | Take-off keyframes | Global keyframes | Window ATE after the fold (m) | Map drift (%) | Busy p95 (ms) | Cycles over 300 ms | Largest batch | Scale gap at corrections | Scale applied at corrections |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `E10_DROPARCH` | 1 | 8 | 22.15 / 32.08 | 2.73 / 3.69 | 0.42 / 0.86 | 46 / 66 | 170 / 197 | 2.84 / 3.42 | 6.32 / 9.20 | 46.63 / 49.15 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_DROPARCH` | 4.3 | 4 | 22.21 / 31.97 | 3.67 / 4.69 | 0.42 / 0.86 | 46 / 66 | 170 / 197 | 3.22 / 4.26 | 7.97 / 11.94 | 190.55 / 201.03 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_HOLD` | 1 | 8 | 22.34 / 32.12 | 2.96 / 4.27 | 0.41 / 0.85 | 46 / 66 | 170 / 197 | 2.99 / 3.52 | 5.80 / 9.15 | 60.24 / 80.11 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_HOLD` | 4.3 | 4 | 22.34 / 32.08 | 3.18 / 4.20 | 0.42 / 0.85 | 46 / 66 | 170 / 197 | 2.90 / 3.43 | 5.98 / 8.96 | 199.19 / 221.72 | 0.02 / 0.03 | 8 / 17 | – | – |
| `E10_HOLD_SP` | 1 | 8 | 22.21 / 31.68 | 2.79 / 4.05 | 0.41 / 0.83 | 23 / 33 | 147 / 164 | 2.88 / 3.41 | 5.68 / 8.26 | 47.50 / 54.36 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_HOLD_SP` | 4.3 | 4 | 22.35 / 31.96 | 3.59 / 4.39 | 0.41 / 0.83 | 23 / 33 | 147 / 164 | 3.04 / 3.54 | 7.35 / 12.29 | 197.38 / 216.16 | 0.01 / 0.02 | 2 / 2 | – | – |
| `E10_FOLDBA` | 1 | 8 | 22.37 / 32.11 | 2.99 / 4.28 | 0.41 / 0.85 | 46 / 66 | 170 / 197 | 3.07 / 3.52 | 5.99 / 9.16 | 60.92 / 82.77 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_FOLDBA` | 4.3 | 4 | 22.38 / 32.01 | 3.26 / 4.47 | 0.41 / 0.85 | 46 / 66 | 170 / 197 | 2.94 / 3.56 | 6.34 / 9.65 | 200.75 / 223.86 | 0.02 / 0.03 | 8 / 18 | – | – |
| `E10_FOLDBA_BIG` | 1 | 8 | 22.39 / 32.20 | 3.11 / 5.09 | 0.38 / 0.82 | 46 / 66 | 170 / 197 | 3.02 / 3.82 | 6.27 / 9.92 | 61.81 / 89.03 | 0.00 / 0.00 | 1 / 1 | – | – |
| `E10_FOLDBA_BIG` | 4.3 | 4 | 22.47 / 32.37 | 3.30 / 5.14 | 0.38 / 0.82 | 46 / 66 | 170 / 197 | 2.99 / 3.85 | 6.76 / 10.36 | 197.83 / 214.42 | 0.02 / 0.03 | 9 / 21 | – | – |
| `E10_W0` | 1 | 8 | 22.10 / 32.13 | 2.77 / 3.54 | 0.77 / 1.69 | 46 / 66 | 170 / 197 | 2.86 / 3.28 | 6.23 / 8.55 | 62.87 / 86.07 | 0.00 / 0.00 | 1 / 1 | 0.09 / 0.19 | 0.00 / 0.00 |
| `E10_W0` | 4.3 | 4 | 22.19 / 31.95 | 2.89 / 3.59 | 0.72 / 1.54 | 46 / 66 | 170 / 197 | 2.81 / 3.22 | 5.40 / 7.61 | 215.02 / 248.65 | 0.02 / 0.04 | 8 / 19 | 0.08 / 0.19 | 0.00 / 0.00 |
| `E10_W0_SP` | 1 | 8 | 22.09 / 31.75 | 2.61 / 3.58 | 0.72 / 1.50 | 23 / 33 | 147 / 164 | 2.86 / 3.17 | 5.63 / 7.25 | 47.34 / 54.34 | 0.00 / 0.00 | 1 / 1 | 0.09 / 0.18 | 0.00 / 0.00 |
| `E10_W0_SP` | 4.3 | 4 | 22.27 / 31.71 | 3.36 / 4.45 | 0.74 / 1.50 | 23 / 33 | 147 / 164 | 2.93 / 3.38 | 7.12 / 13.05 | 197.19 / 237.86 | 0.01 / 0.01 | 2 / 3 | 0.08 / 0.18 | 0.00 / 0.00 |
| `E10_W025` | 1 | 8 | 22.21 / 32.17 | 2.86 / 3.74 | 0.42 / 0.81 | 46 / 66 | 170 / 197 | 3.00 / 3.34 | 6.31 / 8.87 | 62.22 / 80.87 | 0.00 / 0.00 | 1 / 1 | 0.04 / 0.08 | 0.08 / 0.39 |
| `E10_W025` | 4.3 | 4 | 22.17 / 32.03 | 3.12 / 3.85 | 0.44 / 0.87 | 46 / 66 | 170 / 197 | 2.76 / 3.19 | 5.37 / 7.50 | 204.89 / 230.50 | 0.02 / 0.04 | 7 / 17 | 0.03 / 0.08 | 0.10 / 0.38 |
| `E10_W05` | 1 | 8 | 22.23 / 32.13 | 2.84 / 3.80 | 0.41 / 0.87 | 46 / 66 | 170 / 197 | 2.99 / 3.38 | 6.19 / 8.84 | 62.44 / 88.51 | 0.00 / 0.00 | 1 / 1 | 0.02 / 0.04 | 0.05 / 0.40 |
| `E10_W05` | 4.3 | 4 | 22.26 / 31.98 | 2.92 / 4.01 | 0.40 / 0.79 | 46 / 66 | 170 / 197 | 2.77 / 3.35 | 6.14 / 7.31 | 201.13 / 222.54 | 0.02 / 0.04 | 9 / 22 | 0.02 / 0.04 | 0.20 / 0.58 |
| `E10_W05_SP` | 1 | 8 | 22.09 / 31.75 | 2.57 / 3.69 | 0.45 / 0.98 | 23 / 33 | 147 / 164 | 2.79 / 3.15 | 5.69 / 7.11 | 47.96 / 50.74 | 0.00 / 0.00 | 1 / 1 | 0.02 / 0.04 | -0.02 / 0.39 |
| `E10_W05_SP` | 4.3 | 4 | 22.17 / 31.66 | 3.22 / 3.89 | 0.45 / 0.98 | 23 / 33 | 147 / 164 | 2.84 / 3.23 | 6.58 / 11.44 | 192.79 / 216.50 | 0.01 / 0.02 | 2 / 3 | 0.02 / 0.04 | 0.08 / 0.39 |
| `E10_W075` | 1 | 8 | 22.24 / 32.06 | 2.89 / 3.78 | 0.42 / 0.91 | 46 / 66 | 170 / 197 | 3.08 / 3.38 | 6.23 / 8.88 | 63.68 / 85.55 | 0.00 / 0.00 | 1 / 1 | 0.02 / 0.03 | 0.03 / 0.38 |
| `E10_W075` | 4.3 | 4 | 22.27 / 32.04 | 2.95 / 3.99 | 0.40 / 0.81 | 46 / 66 | 170 / 197 | 2.82 / 3.25 | 5.27 / 7.50 | 207.13 / 238.72 | 0.02 / 0.04 | 9 / 21 | 0.01 / 0.03 | 0.28 / 0.88 |
| `E10_W1` | 1 | 8 | 22.23 / 32.07 | 2.94 / 3.79 | 0.43 / 0.94 | 46 / 66 | 170 / 197 | 3.13 / 3.40 | 6.26 / 8.82 | 64.19 / 89.60 | 0.00 / 0.00 | 1 / 1 | 0.02 / 0.02 | -0.01 / 0.35 |
| `E10_W1` | 4.3 | 4 | 22.25 / 32.03 | 2.97 / 3.88 | 0.41 / 0.84 | 46 / 66 | 170 / 197 | 2.84 / 3.29 | 5.77 / 7.37 | 200.38 / 219.70 | 0.02 / 0.04 | 9 / 19 | 0.01 / 0.02 | 0.31 / 0.95 |

### 30.3 What the comparison establishes

1. A 3 s active window with only the previous keyframe fixed is at least as good as the current one. `E9_A3_H0` built a map of 2.77 m and 3.69 m after the fold against 2.87 m and 4.28 m on the desktop, and 3.56 m and 4.35 m against 3.31 m and 4.78 m at $k$ = 4.3 over eight replays each, so it is equal on average within the 0.2 m spread of replays with rows (§27.1 item 4) and better on the worst bag at both speeds, at 2 to 6 ms more busy time and one keyframe per cycle.
2. A longer constant history does not anchor the scale. The constant keyframes were genuinely covisible, 7.5 to 14.8 of them sharing 433 to 564 observations with the active landmarks, yet the map's 4 s scale error stayed at 0.06 to 0.07 in every variant and the window's error after the fold moved by at most 0.15 m, while the map worsened to 3.15, 3.54 and 3.45 m at 3, 6 and 12 s of history and the busy p95 rose to 64, 96 and 189 ms. At 12 s the mapper is not real time on the Pi 5, 31 % of its cycles above 300 ms. Covisibility saturates at about 9 s, since with ten matching neighbours no landmark track lasts longer, so beyond that the history adds keyframes that share nothing. The constant keyframes are fixed at poses set by the window's drift and by earlier cycles, so their observations transfer that past scale and error into the active keyframes rather than an independent scale, which is §28.3 item 10's finding repeated with ORB-SLAM3's covisible constants.
3. Neither wider covisibility nor a stronger inertial anchor helped. Twenty matching neighbours (`E9_A3_H6_N20`) and 300 landmarks (`E9_A3_H6_L300`) left the 6 s map at 3.52 m and 3.42 m. Joining the previous keyframe to the window at full inertial information (`E9_A3_H6_IN1`) worsened it to 4.70 m and 8.13 m, since the fixed keyframe's velocity and biases then constrain the whole active window.
4. On the 3 s active window, keeping the take-off keyframes no longer harms the map, which reverses §29.4 item 1. Every variant that starts at the release built a map within 0.25 m of `E10_DROPARCH` on the desktop (2.77 to 2.99 m against 2.73 m, except `E10_FOLDBA_BIG` at 3.11 m) and better at $k$ = 4.3 (2.89 to 3.30 m against 3.67 m). Since every keyframe of the last 3 s is active and one is fixed, the take-off structure is not held constant against the first adjustments after the fold, the mechanism §29.4 item 2 identified.
5. Of the alternatives, blending the scale is the best. Collecting the take-off keyframes unadjusted (`E10_HOLD`) gave 2.96 m and 3.18 m at the two speeds. One adjustment at the fold over every held keyframe gave 2.99 m with 300 landmarks and 4 iterations and 3.11 m and 5.09 m with 600 and 10, worse than not adjusting at all. The blend gave 2.77 m to 2.94 m across the weights, with $w$ = 0 building the best map (2.77 m and 3.54 m) but leaving its take-off keyframes at 0.77 m, against 0.41 to 0.45 m for every weight from 0.25 to 1 and for the unadjusted variants.
6. The take-off keyframes arrive at the window's rate, about one per 0.16 s, so without spacing every variant that keeps them batched 7 to 22 keyframes at $k$ = 4.3, real time on the desktop only. Applying the keyframe spacing before the fold cut the batches to 2 to 3, the desktop busy p95 from about 62 ms to 48 ms and the take-off keyframes from 46 to 23 on average, at the same take-off ATE.
7. `E10_W05_SP`, the blend at $w$ = 0.5 with spacing before the fold, is the best configuration of the six ablations on these segments. It built a map of 2.57 m and 3.69 m after the fold on the desktop and 3.22 m and 3.89 m at $k$ = 4.3, against 2.73 m and 3.67 m for `E10_DROPARCH`, the best window after the fold (2.79 m and 3.15 m) and the lowest drift (5.69 % and 7.11 %), with a busy p95 of 48 ms and 193 ms, and it kept 23 to 33 take-off keyframes at 0.45 m with their observations. Its edge figures rest on four replays per bag, its largest batch at $k$ = 4.3 is 2 to 3 keyframes rather than 1, and the Pi 4B profile was not run.

## 31. Final review and validation of the selected architectures (2026-11-28)

The final review assembled the changes of the six ablations into one change set on the working tree, `../plans/vio_vislam_architecture.md`, built it on a scratch copy and replayed it. The copy is `/ws/scratch/vislam_rt/final/basalt`, a git repository whose tags `base`, `final` and `harness` hold the working tree, the change set and the harness edits, built in `/ws/scratch/vislam_rt/final/build`, with its configurations in `final/cfg`, its matrices `final/m1.txt` to `m3b.txt` and its runs in `final/runs/m1` and `m3`.

1. A following visual inertial mapper's poses must be carried to the window's latest epoch. `SqrtKeypointVioEstimator::GetLocalMapPoses` carried only the NFR mapper's poses, because the working tree's visual inertial mapper kept its own metric world. The scratch tree carried a following mapper's poses too, through `local_mapper_vi_follow_corrections`, which no plan of the ablations ported, so a port of the plans' changes alone would have compared every pose published before a correction with the window's poses after it. The final change set carries both mappers' poses (its Change F7).
2. The final visual inertial architecture reproduces `E10_W05_SP` replay by replay within 0.05 m of map ATE after the fold, with its keys turned into code (follow, abort, spacing from the release, the local inertial BA), the scratch branches removed and the iterations carried by `local_mapper_opt_iterations`, so the cleanup changed nothing measurable.
3. With the $\mathbf{T}_{mw}$ gate on, as the final SITL configuration has it, the map is unchanged and the output moves by the transform, 22.47 against 22.07 m of output RMS on average over the half edge segments, better on `t40` (4.84 against 5.58 m) and worse on `t120` (33.53 against 31.72 m). `E10_W05_SP` and `E8_NFR_REL` had run with the transform off.
4. The NFR mapper's replays with rows on are not reproducible to 0.2 m. The Experiment 8 build rerun on 2026-11-28 with `E8_NFR_REL` gave a map after the fold of 5.88 and 3.88 m on `t115` and 1.59 and 1.90 m on `t40`, against 3.64 and 3.45 m and 1.51 and 1.47 m in §29.3, and the final build lay in the same range, pooled medians of 3.38 against 3.06 m over four replays per bag. Turning the NFR step bound off did not bring them closer. Pooled comparisons of the NFR mapper need eight or more replays per bag. Configurations of the Experiment 8 build must gain the five keys added for the sixth ablation (`local_mapper_vi_active_s`, `local_mapper_vi_prev_link_scale`, `local_mapper_vi_fold_ba_landmarks`, `local_mapper_vi_fold_ba_iterations`, `local_mapper_vi_space_before_fold`) at their inert defaults before the rebuilt binary accepts them, since a missing key aborts the replay at load (`final/cfg/E8_NFR_REL_v10.json`).
5. `BASALT_BUILD_TESTS` also adds `thirdparty/basalt-headers/test`, which needs Google benchmark, absent in the container, so a scratch copy comments out that `add_subdirectory` (line 513 of `CMakeLists.txt`) to build `test_vio` and `test_nfr`, which then passed 17 and 6 tests.

## 32. Seventh ablation, the scale and pose drift of the visual inertial mapper on long flights (2026-11-28)

The seventh ablation asked how the local mapper selected in §30 and applied by `../plans/vio_vislam_architecture.md` can keep the most accurate last few keyframes and a global map without drift on flights longer and faster than the square bags, where its world drifts away from the window's and the output transform $\mathbf{T}_{mw}$ carries that drift into the published pose as an oscillation ([`excitation_anchored_local_map.md`](excitation_anchored_local_map.md) §1). It compared the selected architecture, the same without the output transform, a gauge anchored to the window, excited segments as anchors joined by relative pose factors, the same with a scale (and gravity tilt) shared with the anchors or refined only over the newest segment, a scale prior while the excitation is low, and the marginalisation of culled keyframes, each with and without the transform, the window's recovered NFR factors in the adjustment in place of the gauge, the NFR mapper of the fallback profile under each coupling, together with six candidates of a literature survey and, in a second round, the combinations the first round pointed to. Its plan and decision are `../plans/vislam_ablation.md` §15, and its identifiers are decoded in Appendix A.5 (Experiment 11).

### 32.1 Harness facts

1. The flights are `/ws/data/telemetry_121` to `telemetry_124`, recorded on 2026-11-28 while the three runs of [`excitation_anchored_local_map.md`](excitation_anchored_local_map.md) §1 flew (`telemetry_121` to `123` are those runs, `124` a fourth of 290 s), converted whole to `/ws/scratch/vislam_rt/data7/t121` to `t124` (2,912, 3,065, 3,567 and 5,374 frames) by `tools/bag2euroc.py`, which takes the bag directory and not its `.db3` file. Each replay runs from the ground through the take-off, the climb, the cruise and the landing, so it covers the onset of the oscillation and a long stretch after it.
2. The build is the scratch tree `/ws/scratch/vislam_rt/final/basalt` on its branch `abl7`, the final change set of §31 with the harness of this ablation, built in `final/build` and run by `tools/run.py` with `ABL_DATA=/ws/scratch/vislam_rt/data7`. Every mechanism is switched by an `ABL7_*` environment variable read in `LocalMapperVI::LoadAbl7`, so one binary ran every variant, and all switches at zero reproduce the final change set. The row gate is `ABL7_ROWGATE` in `SqrtKeypointVioEstimator`. `ABL7_NFR` wires the window's `out_marg_queue` to the visual inertial mapper in `Controller`, which recovers the relative pose and roll pitch factors of each marginalisation packet with an `NfrMapper` helper after carrying the packet to the map's epoch, keeps those whose keyframes it holds, carries them through each gravity and scale correction, drops them with their keyframes and adds them, whitened by the Cholesky factor of their information, to the dense system of the local inertial BA, the path of `local_mapper_vi_liba_outer` 2 of §27 ported to the final tree. On `t121` it used 11.4 factors per cycle on 480 of 486 cycles. And `ABL_MAPPER_DILATE` was ported to `MapperBase::MapLocally` at the granularity of a cycle, a sleep of $(k - 1)$ times the cycle's busy time before the poses are published, coarser than the per stage dilation of §28.1.
3. The replay starts the window at an arbitrary yaw, unlike the host runs that seed it from the truth, so `/ws/scratch/vislam_rt/abl7/m7.py` aligns every estimate to the truth by the yaw and translation of the first frame, which reproduced the host runs (`E11_BASE` on `t121` an output ATE of 16.7 m, a window ATE of 3.2 m and a largest $|\mathbf{t}_{mw}|$ of 21 m against 13.5 m, 3.0 m and 17.7 m on the host). Without the alignment the ATE reads about 120 m.
4. The metrics of `m7.py` are the output ATE and its jumps (frame to frame second differences above 0.2 m) and their 99th percentile, the window ATE, the local map ATE over every active keyframe of every cycle, the error of the newest keyframe, the local shape (the active keyframes' errors after removing their mean, the error a decision taken on the local map sees), the local scale error (the absolute log ratio of the active keyframes' path to the truth's), the global ATE over the archived keyframes, the global drift (the error of the displacement over every 100 m of true path, relative to it) and the mapper's busy p95. `t7.py` aggregates them as the mean over the flights of each flight's median, then the worst flight, `a5.py` writes Appendix A.5, and the per run values are `abl7/metrics.json`. All 284 replays exited cleanly.
5. The code of `../plans/vislam_ablation.md` §15.8 Changes 30 and 31, transcribed from the harness without its switches, is the scratch branch `abl7_plan` (from `work`, without the harness of this ablation or its slowdown). Its replays `E11_PLAN` with `VI_T0_NR.json` reproduced `E11_MGGA_NR` within 0.01 m on every flight. Its `E11_PLAN_K43` replays are not slowed, since `ABL_MAPPER_DILATE` exists only on `abl7`, and their busy p95 of 51 ms confirms it, so they are not a measurement at $k$ = 4.3. The final change set of `../plans/vio_vislam_architecture.md` Changes F16 to F18, the same code with its two free functions `lmvi::boxMinus` and `lmvi::yawAlignment`, is the scratch branch `final2` (from `work`), on which `test_vio` passed all 19 tests and `E11_FINAL_VI` and `E11_FINAL_NFR`, the final visual inertial and NFR profiles, reproduced `E11_MGGA_NR` and `E11_NFRM_NR` within 0.01 m on every flight, two replays each.

The metrics of item 4 in formulas, added on 2026-11-29. Every estimated position $\mathbf{p}$ is first carried into the truth's world by the yaw rotation $\mathbf{R}_z$ and translation $\mathbf{t}_z$ that make the first frame's estimate coincide with its truth, $\mathbf{p} \mapsto \mathbf{R}_z \, \mathbf{p} + \mathbf{t}_z$, and $\mathbf{g}_k$ is the true position at the time of frame or keyframe $k$.

1. Output ATE, the root mean square error of the published positions $\mathbf{p}_t$ over the $N$ frames with truth,

$$e_\text{out} = \sqrt{\frac{1}{N} \sum_t |\mathbf{p}_t - \mathbf{g}_t|^2}.$$

The window ATE is the same with the window's own positions of `vio_state.csv`.

2. Output jumps and jitter, from the second difference of consecutive published positions,

$$j_t = |\mathbf{p}_{t+1} - 2 \, \mathbf{p}_t + \mathbf{p}_{t-1}|,$$

the jumps being the number of frames with $j_t > 0.2$ m and the jitter the 99th percentile of $j_t$. A smooth trajectory at 18 fps has $j_t$ of a few centimetres, so a jump is a discontinuity of the published pose.

3. Local map ATE, over every mapper cycle $c$ and every keyframe $k$ of its active set $\mathcal{A}_c$ with at least three keyframes, the error of the map's position $\mathbf{p}_{k,c}$ of that keyframe at that cycle,

$$\mathbf{e}_{k,c} = \mathbf{p}_{k,c} - \mathbf{g}_k,$$

$$e_\text{loc} = \sqrt{\frac{1}{M} \sum_c \sum_{k \in \mathcal{A}_c} |\mathbf{e}_{k,c}|^2},$$

with $M$ the number of terms. The newest keyframe error is the same over the newest keyframe of each cycle only.

4. Local shape, the local map ATE after removing each cycle's mean error $\bar{\mathbf{e}}_c$ over its active keyframes,

$$\bar{\mathbf{e}}_c = \frac{1}{|\mathcal{A}_c|} \sum_{k \in \mathcal{A}_c} \mathbf{e}_{k,c},$$

$$e_\text{shape} = \sqrt{\frac{1}{M} \sum_c \sum_{k \in \mathcal{A}_c} |\mathbf{e}_{k,c} - \bar{\mathbf{e}}_c|^2}.$$

A map that is right but displaced as a whole has a shape error of zero, so this is the error of the map's internal geometry, the positions of its keyframes relative to one another, which is what a decision taken in the local map's frame sees. Only the common translation is removed, so an error of the map's rotation or scale still counts.

5. Local scale error, over the cycles whose active keyframes, ordered in time, travelled more than 2 m in truth, the absolute log ratio of the map's path length to the true one,

$$L_c^\text{map} = \sum_{i} |\mathbf{p}_{k_{i+1},c} - \mathbf{p}_{k_i,c}|,$$

$$L_c^\text{true} = \sum_{i} |\mathbf{g}_{k_{i+1}} - \mathbf{g}_{k_i}|,$$

$$e_\text{scale} = \text{mean}_c \left|\log \frac{L_c^\text{map}}{L_c^\text{true}}\right|.$$

An error of 0.049 means the 3 s map is on average about 5 % too long or too short, so a distance measured in it is wrong by about 5 %. Jitter of the keyframes lengthens the map's path, so this measure also rises with an uneven map.

6. Global ATE, the root mean square error of the position with which each keyframe was archived to the global map, its last row of level 0 in `map_kf_pose.csv`.

7. Global drift per 100 m, over every archived keyframe $i$, ordered in time with the cumulative true path length $s_i$, and the first archived keyframe $j$ with $s_j \geq s_i + 100$ m, the error of the map's displacement relative to the true one,

$$d_i = \frac{|(\mathbf{p}_j - \mathbf{p}_i) - (\mathbf{g}_j - \mathbf{g}_i)|}{|\mathbf{g}_j - \mathbf{g}_i|},$$

$$e_\text{drift} = \text{mean}_i \, d_i.$$

It is independent of where the global map starts, unlike the global ATE, so a value of 0.045 means that two places of the global map about 100 m of flight apart are misplaced relative to each other by about 4.5 % of their separation, the error a planner sees between two points of the map.

8. Busy p95, the 95th percentile over the mapper's cycles of the cycle's time less its wait for keyframes, from `map_cycle_timing.csv`.

Each metric is taken per replay, its median over the replays of a flight, and then the mean and the largest of those medians over the four flights, the two numbers of every cell of §32.3.

### 32.2 Mechanisms found

1. The 5 m rejection of the acceptance gate is the only thing that keeps a drifting mapper's relative pose rows out of the window, and it exists only while the output transform is fitted, because `GetGlobalMapPairs` returns before `MapAcceptance::Update` when `vio_global_map_drift_pos_std` is 0. With the transform off, `E11_T0` applied the rows on every frame of `t124` with a median disagreement of 13.8 m and up to 48 m in the 5 s before the window's velocity exceeded 60 m/s at 195 s, and the window diverged to an ATE of 4.5 km. `E11_BASE` survived the same flight because rejection held the rows off for 4,136 of its frames. Every variant whose map drifts diverged on `t124` without the transform (`E11_AR_T0` 2.1 km, `E11_SP_T0` 4.0 km, `E11_GASP_T0` 1.3 km, `E11_AF_T0` 0.55 km).
2. The output transform cannot be fitted open loop. On `E11_MGGA_T1`, whose map is aligned to the window, its yaw swung from −124° to 40° on `t123` and from −24° to 75° on `t124`, because a yaw and translation fitted to one or two nearby keyframe pairs is ill conditioned in yaw, and it rotates the output about the world origin, up to 324 m away, a lever of hundreds of metres. Every variant with the transform had 67 to 525 output jumps per flight against 4 to 30 for every variant without it that did not diverge, the fewest with the NFR factors (`E11_NF_T1` 67, `E11_MGNF_T1` 69), whose map stays closest to the window.
3. The relative pose rows do not improve the window on these flights. The window alone (`E11_T0_NR`) gave an output of 5.29 m and 8.07 m, the best of the ablation, and every gated variant with rows lay between 5.43 m and 7.67 m.
4. Marginalising the culled keyframe into a prior on its successor keeps the map's scale. With the keyframe's prior and its inertial factor into its successor marginalised by a Schur complement (`LocalMapperVI::CaptureHistory`), the previous keyframe free under that prior and its inertial link into the active window at full information, the local scale error fell from 0.087 to between 0.049 and 0.062 and the local shape from 0.90 m to between 0.39 m and 0.65 m in every marginalising variant. The prior was valid on 98 % of the cycles, a broken inertial chain resetting it to a fixed pose. The window keeps its own scale through low excitation ([`excitation_anchored_local_map.md`](excitation_anchored_local_map.md) §3), and the inertial chain carried by the prior gives the map the same continuity of velocity, which the fixed previous keyframe with ORB-SLAM3's weak link did not.
5. Aligning the map's yaw and translation to the window after each cycle removes the drift of its placement without touching its shape. The local map ATE fell from 37.5 m to 5.6 to 9.6 m with the gauge alone, while its shape and scale stayed those of the unaligned map (0.77 to 1.06 m, 0.083 to 0.097). The gauge and the marginalisation are therefore complementary, one fixing where the map is and the other what it is.
6. A scale refined from the inertial factors alone is overconfident wherever the excitation is low, as `RescaleMap` was (§27.2 item 3). The shared scale of `E11_AS_*`, accepted below a posterior $\sigma$ of 0.02 and clamped to 3 % per cycle, was applied about 330 times per flight and walked to 0.37 to 0.71 on two flights, and the refinement over all of the last 60 s (`E11_GSR_T0`) walked to 0.65 on `t124`. Over the excited segments only (`E11_GSRE_T0`) it stayed within 0.97 to 1.03 and gave the best scale of the refining variants (0.065), still worse than the marginalisation.
7. Anchors joined by relative pose factors did not anchor anything. Free anchors bridged by the window's relative motion (`E11_AR_*`) left the local scale at 0.094 and diverged on `t124` without the transform, fixed anchors (`E11_AF_T0`, Strasdat et al.'s inferior variant) were worse, and ranking them by acceleration energy (`E11_AI_T0`) changed little. A bridge across a stretch of constant velocity carries the window's scale and no scale of its own, as [`excitation_anchored_local_map.md`](excitation_anchored_local_map.md) §5 item 1 argued, and the 13 to 17 anchor keyframes they held added 4 to 8 ms of busy time.
8. The scale prior while the excitation is low was active on 33 % to 42 % of the cycles and changed nothing measurable with the transform (`E11_SP_T1`) and diverged without it, since it holds the scale of consecutive keyframes and not their placement.
9. A row gate on the rows' own disagreement, independent of the transform, protects the window. At 1 m, combined with the gauge, it switched the rows on and off often enough to add output jumps (14 and 30 against 10 and 12 without the gate) and worsened `E11_MGGA` from 6.11 m to 7.17 m. At 5 m it fired only on a collapse and cost nothing measurable (`E11_MGGA_RG5` 6.27 m against 6.11 m, within the spread of two replays).
10. The window's recovered NFR factors [8] keep the map's scale and shape as well as the marginalisation does, but not its placement. With them alone (`E11_NF_NR`) the local scale error was 0.052 and the local shape 0.40 m, against 0.049 and 0.40 m for the winner and 0.087 and 0.90 m for the baseline, since a relative pose factor carries the window's relative motion with the information of its marginal, which fixes the scale and shape of the keyframes it joins to the window's. Relative pose and roll pitch factors are invariant to a rotation about gravity and a translation of the whole map, so they leave those four directions to the map's own gauge, and the local map ATE stayed at 7.91 m against 5.33 m with the gauge aligned. Adding the marginalisation to them (`E11_MGNF_NR`) changed nothing measurable (8.23 m), and adding the gauge (`E11_MGNFGA_NR`) brought the map to 5.34 m, within 0.02 m of the winner on every metric but the local shape (0.41 m against 0.40 m) and the scale (0.052 against 0.049). Unlike §27.2 item 4, where the factors held free outer keyframes against a fixed inner window and broke the map, here they join keyframes that the adjustment frees together. The NFR variants' busy p95 was 45 ms to 47 ms against 52 ms, at the same 4 iterations per cycle, a difference whose cause was not isolated.
11. The NFR mapper of the fallback profile (`sitl_config_vo_nfr.json`) shows the same coupling failure and the same remedy. With the transform and its gate as configured (`E11_NFRM_T1`) its output had 302 jumps per flight and 5.67 m, with the transform off and the rows unguarded (`E11_NFRM_T0`) one replay of `t123` reached 23.4 m, and with both off (`E11_NFRM_NR`) it published the window's 5.29 m and 8.07 m and kept a local map of 5.32 m and 8.15 m with a shape of 0.42 m, a scale error of 0.056 and a global drift of 4.5 % per 100 m, at a busy p95 of 71 ms and 80 ms. Its placement needs no gauge, since it seeds each keyframe at the window's own pose rather than chaining the window's motion onto its own map, and its scale and shape come from the recovered factors, as for `E11_NF_NR`.
12. The yaw of the gauge alignment fitted to the keyframes' horizontal positions is undefined when they share one horizontal point, so it turned the local map about $z$ during the vertical take-off and in hovers. Found on 2026-11-29 in a full SITL run (`/ws/logs/slam/2026-11-29_14-18-25`, bag `telemetry_125`, converted to `data7/t125`), whose map turned by up to 169.5° between cycles and by more than 20° in 57 of 487 cycles where its keyframes spread less than 0.3 m horizontally, and present in every gauged replay of this ablation (`t121` 44 cycles above 20°, at most 152°). No metric of §32.1 item 4 measures it, since a map whose keyframes nearly coincide has a small position error whatever its yaw. Fitting the yaw to the keyframes' orientations, $\psi = \operatorname{atan2}(M_{10} - M_{01}, M_{00} + M_{11})$ with $\mathbf{M} = \sum_k \mathbf{R}_k \mathbf{R}^{\ast\top}_k$, bounded the yaw step between cycles to 0.1° to 0.2° and the map's offset from the window's heading to 0.5° on all five flights (`E11_FINAL_VI_OR`, `runs/r10`), with every metric of §32.3 within 0.02 m of `E11_FINAL_VI`. `m7.py` now reports the largest yaw step of the local map between cycles (`loc_yaw_step_max`) and the steps above 5° (`loc_yaw_steps_5deg`). The rankings of §32.3 were measured with the position fit, and the gauged variants' positions are unaffected by the change.

### 32.3 Results

Every cell is the mean over the four flights of each flight's median, then the worst flight. The first round ran once per flight, the second twice, and the identifiers of the first round that the second repeated carry eight replays. The experiments are ranked by their mean rank over seven metrics, each taken twice, as the mean over the flights and as the worst flight, so fourteen ranks per experiment with ties shared. The metrics are the output ATE, the output jumps, the local map ATE, the newest keyframe's error, the local shape, the local scale error and the global drift per 100 m, which together measure the goal of §32, the most accurate last few keyframes and a global map without drift. The busy p95 does not enter the rank, since every experiment was within the budget of its core, and the 43 desktop experiments and the 7 edge experiments at $k$ = 4.3 are ranked among themselves.

An identifier is `E11_` followed by its mechanisms and a suffix for the output transform, the rows and the core, so `E11_MGGA_NR` is the marginalisation with the gauge, the rows and the transform off, on the desktop core. Appendix A.5 lists every setting.

| Token | Meaning |
|---|---|
| `E11_` | Experiment 11, the seventh ablation |
| `BASE` | the selected architecture of `vio_vislam_architecture.md`, with `T_mw` and its gate on |
| `GA` | the map's yaw and translation aligned to the window's poses after each cycle (gauge anchored to the window) |
| `MG` | each culled keyframe marginalised into a prior on its successor, the previous keyframe freed under it with its full inertial link |
| `NFRM` | the NFR mapper `LocalMapper` of the fallback profile `sitl_config_vo_nfr.json` in place of the visual inertial mapper |
| `NF` | the window's recovered NFR relative pose and roll pitch factors added to the local inertial BA |
| `AR` | excited segments kept as free anchors, bridged to the active window by the window's relative motion |
| `AF` | the same anchors held fixed (Strasdat's fixed outer window) |
| `AI` | anchors ranked by acceleration energy (Schneider's informative segments) |
| `AS`, `AST` | anchors with a scale, and a gravity tilt, refined over the anchors and the map together |
| `AL`, `ALT` | anchors with a scale, and a gravity tilt, refined over the map's keyframes only |
| `GSR`, `GSRE` | ORB-SLAM3 style scale and tilt refinement over the last 60 s of keyframes, all or excited only |
| `MGS` | `MG` with the scale refinement of `AL` |
| `SP` | the map's keyframe distances held to the window's while the excitation is low |
| `GASP` | `GA` with `SP` |
| `_T1` | `T_mw` on the outputs, with its gate rejecting the rows above 5 m |
| `_T0` | `T_mw` off, the rows on and unguarded |
| `_NR` | `T_mw` off and the relative pose rows off |
| `_RG1`, `_RG5` | `T_mw` off, the rows gated on their own disagreement at 1 m or 5 m |
| `_K43` | the mapper's core slowed by $k$ = 4.3, the Raspberry Pi 5 and Jetson Orin Nano Super |

Experiment 11 on the desktop core, ranked.

| Rank | ID | Mean rank | Replays | Output ATE (m) | Output jumps | Output jitter p99 (m) | Window ATE (m) | Local map ATE (m) | Newest keyframe (m) | Local shape (m) | Local scale error | Global ATE (m) | Global drift per 100 m | Busy p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `E11_MGGA_NR` | 3.79 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 5.33 / 8.08 | 5.33 / 8.12 | 0.395 / 0.410 | 0.049 / 0.058 | 5.31 / 8.07 | 0.045 / 0.053 | 52 / 54 |
| 2 | `E11_MGNFGA_NR` | 5.29 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 5.34 / 8.08 | 5.36 / 8.12 | 0.410 / 0.447 | 0.052 / 0.067 | 5.28 / 8.06 | 0.045 / 0.052 | 47 / 50 |
| 3 | `E11_NFRM_NR` | 5.93 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 5.32 / 8.15 | 5.32 / 8.09 | 0.420 / 0.445 | 0.056 / 0.070 | 5.26 / 8.03 | 0.045 / 0.051 | 71 / 80 |
| 4 | `E11_NF_NR` | 7.57 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 7.91 / 10.06 | 7.95 / 10.13 | 0.401 / 0.444 | 0.052 / 0.067 | 7.91 / 10.05 | 0.046 / 0.053 | 45 / 48 |
| 5 | `E11_MGNF_NR` | 8.43 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 8.23 / 11.55 | 8.28 / 11.63 | 0.402 / 0.458 | 0.052 / 0.067 | 8.24 / 11.54 | 0.045 / 0.050 | 46 / 49 |
| 6 | `E11_NFRM_RG5` | 8.79 | 8 | 5.42 / 8.55 | 4 / 17 | 0.056 / 0.061 | 5.42 / 8.55 | 5.47 / 8.63 | 5.44 / 8.56 | 0.418 / 0.437 | 0.057 / 0.069 | 5.39 / 8.51 | 0.052 / 0.063 | 76 / 94 |
| 7 | `E11_MG_RG1` | 9.50 | 8 | 5.66 / 8.00 | 4 / 17 | 0.055 / 0.062 | 5.66 / 8.00 | 7.60 / 12.14 | 7.65 / 12.29 | 0.460 / 0.524 | 0.051 / 0.058 | 7.62 / 12.25 | 0.046 / 0.062 | 53 / 58 |
| 8 | `E11_MGGA_RG5` | 10.29 | 8 | 6.27 / 10.30 | 11 / 20 | 0.074 / 0.113 | 6.27 / 10.30 | 6.30 / 10.28 | 6.30 / 10.35 | 0.418 / 0.426 | 0.051 / 0.059 | 6.31 / 10.34 | 0.049 / 0.055 | 52 / 53 |
| 9 | `E11_MGGA_T0` | 10.46 | 8 | 6.11 / 8.51 | 10 / 17 | 0.076 / 0.121 | 6.11 / 8.51 | 6.14 / 8.54 | 6.12 / 8.54 | 0.428 / 0.506 | 0.052 / 0.062 | 6.13 / 8.55 | 0.053 / 0.067 | 52 / 58 |
| 10 | `E11_MGGA_RG1` | 12.86 | 8 | 7.17 / 10.99 | 14 / 28 | 0.097 / 0.187 | 7.17 / 10.99 | 7.25 / 11.02 | 7.20 / 11.05 | 0.408 / 0.448 | 0.052 / 0.067 | 7.16 / 11.03 | 0.053 / 0.072 | 50 / 53 |
| 11 | `E11_MGGA_T1` | 13.00 | 4 | 20.23 / 55.04 | 227 / 318 | 0.843 / 1.17 | 5.74 / 9.78 | 5.78 / 9.80 | 5.75 / 9.81 | 0.393 / 0.431 | 0.049 / 0.059 | 5.76 / 9.80 | 0.046 / 0.054 | 51 / 53 |
| 12 | `E11_GA_RG1` | 13.79 | 8 | 5.45 / 7.82 | 30 / 60 | 0.168 / 0.375 | 5.45 / 7.82 | 5.55 / 7.91 | 5.58 / 7.90 | 0.811 / 1.50 | 0.083 / 0.127 | 5.60 / 8.44 | 0.048 / 0.061 | 51 / 53 |
| 13 | `E11_MGNF_T1` | 14.36 | 8 | 8.10 / 12.07 | 69 / 140 | 0.329 / 0.413 | 5.33 / 7.57 | 8.19 / 12.13 | 8.24 / 12.23 | 0.414 / 0.451 | 0.055 / 0.068 | 8.21 / 12.16 | 0.047 / 0.055 | 47 / 49 |
| 14 | `E11_MG_T0` | 14.71 | 8 | 6.98 / 13.06 | 4 / 17 | 0.055 / 0.061 | 6.98 / 13.06 | 9.04 / 18.73 | 9.09 / 18.80 | 0.494 / 0.603 | 0.057 / 0.074 | 9.06 / 18.79 | 0.051 / 0.086 | 51 / 54 |
| 15 | `E11_NFRM_T1` | 14.93 | 8 | 5.67 / 9.21 | 302 / 613 | 0.496 / 0.654 | 5.93 / 9.45 | 5.94 / 9.58 | 5.95 / 9.48 | 0.425 / 0.431 | 0.057 / 0.068 | 5.88 / 9.39 | 0.057 / 0.070 | 70 / 79 |
| 16 | `E11_NFRM_T0` | 16.25 | 8 | 7.65 / 15.79 | 4 / 17 | 0.058 / 0.068 | 7.65 / 15.79 | 7.76 / 15.99 | 7.68 / 15.78 | 0.523 / 0.624 | 0.061 / 0.067 | 7.54 / 15.47 | 0.068 / 0.117 | 71 / 77 |
| 17 | `E11_NF_T1` | 16.64 | 8 | 9.16 / 13.61 | 67 / 110 | 0.330 / 0.390 | 6.33 / 9.13 | 9.24 / 13.71 | 9.27 / 13.77 | 0.426 / 0.458 | 0.056 / 0.068 | 9.24 / 13.70 | 0.052 / 0.065 | 46 / 50 |
| 18 | `E11_T0_NR` | 17.21 | 8 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 25.91 / 42.97 | 26.16 / 43.27 | 0.699 / 0.987 | 0.071 / 0.080 | 25.56 / 41.84 | 0.066 / 0.097 | 52 / 56 |
| 19 | `E11_GSRE_T0` | 18.14 | 4 | 8.19 / 17.48 | 4 / 17 | 0.056 / 0.060 | 8.19 / 17.48 | 13.48 / 35.24 | 13.61 / 35.74 | 0.518 / 0.772 | 0.065 / 0.098 | 13.44 / 35.44 | 0.057 / 0.102 | 56 / 62 |
| 20 | `E11_GA_T1` | 19.64 | 4 | 52.61 / 99.91 | 284 / 415 | 0.951 / 1.48 | 5.58 / 8.04 | 5.64 / 8.12 | 5.73 / 8.06 | 0.765 / 1.17 | 0.083 / 0.112 | 5.63 / 8.39 | 0.047 / 0.058 | 53 / 55 |
| 21 | `E11_MGS_T0` | 19.64 | 4 | 8.28 / 20.41 | 4 / 17 | 0.058 / 0.071 | 8.28 / 20.41 | 13.80 / 36.77 | 13.91 / 37.08 | 0.651 / 1.25 | 0.062 / 0.080 | 13.79 / 36.84 | 0.058 / 0.096 | 51 / 56 |
| 22 | `E11_T0_RG1` | 20.57 | 8 | 5.43 / 7.89 | 4 / 17 | 0.055 / 0.062 | 5.43 / 7.89 | 36.78 / 92.86 | 37.12 / 93.66 | 0.720 / 1.07 | 0.078 / 0.102 | 36.66 / 92.58 | 0.073 / 0.104 | 52 / 54 |
| 23 | `E11_MG_T1` | 22.21 | 4 | 9.50 / 21.05 | 286 / 491 | 0.476 / 0.820 | 7.61 / 15.79 | 9.58 / 21.33 | 9.62 / 21.45 | 0.520 / 0.715 | 0.059 / 0.083 | 9.59 / 21.41 | 0.055 / 0.099 | 51 / 55 |
| 24 | `E11_GSR_T0` | 22.71 | 4 | 10.82 / 23.79 | 4 / 17 | 0.058 / 0.063 | 10.82 / 23.79 | 22.10 / 41.07 | 22.21 / 41.36 | 0.762 / 1.05 | 0.088 / 0.134 | 21.98 / 41.24 | 0.086 / 0.139 | 74 / 79 |
| 25 | `E11_GA_T0` | 23.36 | 8 | 9.55 / 15.01 | 12 / 24 | 0.104 / 0.151 | 9.55 / 15.01 | 9.62 / 14.90 | 9.97 / 16.17 | 1.06 / 2.20 | 0.097 / 0.155 | 9.37 / 14.78 | 0.070 / 0.090 | 52 / 55 |
| 26 | `E11_T0_RG5` | 24.07 | 8 | 7.67 / 13.76 | 4 / 17 | 0.056 / 0.059 | 7.67 / 13.76 | 35.97 / 78.86 | 36.20 / 79.42 | 0.875 / 1.42 | 0.089 / 0.114 | 35.56 / 77.63 | 0.085 / 0.122 | 51 / 56 |
| 27 | `E11_ALT_T1` | 26.86 | 4 | 14.63 / 20.48 | 301 / 357 | 0.735 / 0.957 | 7.47 / 13.89 | 36.09 / 65.79 | 36.63 / 66.79 | 0.782 / 0.974 | 0.086 / 0.111 | 35.99 / 65.39 | 0.076 / 0.107 | 59 / 67 |
| 28 | `E11_AI_T0` | 26.96 | 4 | 14.85 / 27.46 | 5 / 17 | 0.064 / 0.086 | 14.85 / 27.46 | 34.15 / 59.21 | 34.37 / 59.62 | 1.06 / 1.75 | 0.112 / 0.155 | 33.98 / 58.88 | 0.114 / 0.188 | 60 / 68 |
| 29 | `E11_AR_T1` | 28.86 | 4 | 15.17 / 16.56 | 328 / 392 | 0.849 / 1.20 | 7.22 / 11.45 | 33.10 / 63.27 | 33.33 / 63.61 | 0.923 / 1.58 | 0.094 / 0.126 | 32.61 / 61.66 | 0.093 / 0.147 | 56 / 60 |
| 30 | `E11_BASE` | 29.07 | 8 | 14.16 / 17.66 | 278 / 380 | 0.703 / 0.923 | 6.09 / 9.60 | 37.50 / 86.18 | 37.81 / 86.87 | 0.902 / 1.62 | 0.087 / 0.120 | 37.07 / 84.74 | 0.084 / 0.132 | 52 / 57 |
| 31 | `E11_AL_T1` | 30.07 | 4 | 20.32 / 37.59 | 525 / 672 | 1.01 / 1.17 | 10.66 / 21.51 | 30.58 / 71.45 | 31.03 / 72.56 | 0.924 / 1.50 | 0.088 / 0.119 | 30.68 / 72.60 | 0.088 / 0.128 | 57 / 60 |
| 32 | `E11_SP_T1` | 30.57 | 4 | 15.06 / 18.75 | 348 / 388 | 0.846 / 1.21 | 6.94 / 12.95 | 35.71 / 77.36 | 36.05 / 78.23 | 1.04 / 2.13 | 0.091 / 0.127 | 35.07 / 75.12 | 0.095 / 0.165 | 51 / 54 |
| 33 | `E11_ALT_T0` | 31.82 | 4 | 20.99 / 49.06 | 6 / 17 | 0.069 / 0.097 | 20.99 / 49.06 | 53.29 / 111.49 | 53.42 / 110.98 | 1.59 / 3.73 | 0.140 / 0.241 | 51.93 / 106.45 | 0.147 / 0.319 | 59 / 64 |
| 34 | `E11_AS_T0` | 31.93 | 4 | 27.76 / 50.18 | 7 / 18 | 0.087 / 0.103 | 27.76 / 50.18 | 46.71 / 70.90 | 47.13 / 71.43 | 1.99 / 3.13 | 0.204 / 0.275 | 46.58 / 71.12 | 0.218 / 0.284 | 56 / 59 |
| 35 | `E11_AS_T1` | 33.00 | 4 | 14.50 / 19.12 | 247 / 410 | 0.992 / 1.12 | 8.95 / 12.67 | 50.72 / 76.30 | 51.33 / 77.56 | 1.76 / 2.77 | 0.176 / 0.249 | 50.72 / 76.74 | 0.182 / 0.235 | 58 / 63 |
| 36 | `E11_AST_T1` | 33.14 | 4 | 14.87 / 20.60 | 194 / 337 | 0.891 / 1.28 | 7.21 / 11.20 | 53.27 / 93.09 | 54.08 / 95.70 | 1.63 / 2.25 | 0.154 / 0.170 | 53.39 / 94.71 | 0.155 / 0.181 | 56 / 61 |
| 37 | `E11_AL_T0` | 33.71 | 4 | 21.71 / 69.32 | 16 / 48 | 0.090 / 0.189 | 21.71 / 69.32 | 47.06 / 146.20 | 48.02 / 149.49 | 1.72 / 4.85 | 0.123 / 0.270 | 47.39 / 148.08 | 0.135 / 0.333 | 56 / 59 |
| 38 | `E11_AST_T0` | 35.93 | 4 | 37.36 / 100.62 | 15 / 34 | 0.094 / 0.162 | 37.36 / 100.62 | 73.80 / 167.69 | 74.26 / 168.45 | 2.67 / 6.03 | 0.238 / 0.490 | 72.43 / 162.38 | 0.239 / 0.484 | 58 / 60 |
| 39 | `E11_AF_T0` | 37.43 | 4 | 151.25 / 553.17 | 69 / 256 | 0.198 / 0.581 | 151.25 / 553.17 | 163.24 / 534.40 | 171.60 / 567.31 | 9.19 / 33.41 | 0.225 / 0.512 | 145.34 / 463.76 | 0.335 / 0.978 | 53 / 57 |
| 40 | `E11_GASP_T0` | 38.93 | 4 | 329.38 / 1290.49 | 150 / 565 | 0.367 / 1.17 | 329.38 / 1290.49 | 304.25 / 1189.57 | 317.83 / 1243.88 | 19.76 / 76.82 | 0.208 / 0.568 | 260.08 / 1013.82 | 0.346 / 1.17 | 50 / 52 |
| 41 | `E11_AR_T0` | 40.07 | 4 | 529.40 / 2077.95 | 152 / 593 | 0.307 / 1.05 | 529.40 / 2077.95 | 545.57 / 2100.27 | 550.98 / 2121.68 | 22.57 / 87.61 | 0.242 / 0.640 | 480.55 / 1840.78 | 0.722 / 2.59 | 59 / 67 |
| 42 | `E11_SP_T0` | 41.21 | 4 | 1009.10 / 4013.89 | 186 / 728 | 0.506 / 1.86 | 1009.10 / 4013.89 | 897.34 / 3526.65 | 906.59 / 3563.28 | 36.38 / 143.44 | 0.280 / 0.887 | 824.68 / 3236.45 | 1.35 / 5.17 | 50 / 57 |
| 43 | `E11_T0` | 42.29 | 4 | 1126.86 / 4476.68 | 215 / 842 | 0.511 / 1.87 | 1126.86 / 4476.68 | 1083.93 / 4270.20 | 1110.38 / 4375.62 | 37.17 / 146.53 | 0.309 / 0.971 | 1004.86 / 3954.19 | 1.57 / 6.05 | 52 / 58 |

Experiment 11 at $k$ = 4.3, ranked.

| Rank | ID | Mean rank | Replays | Output ATE (m) | Output jumps | Output jitter p99 (m) | Window ATE (m) | Local map ATE (m) | Newest keyframe (m) | Local shape (m) | Local scale error | Global ATE (m) | Global drift per 100 m | Busy p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `E11_MGGA_NR_K43` | 1.86 | 4 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 5.33 / 8.08 | 5.33 / 8.13 | 0.394 / 0.407 | 0.049 / 0.058 | 5.31 / 8.07 | 0.045 / 0.053 | 214 / 224 |
| 2 | `E11_MGNFGA_NR_K43` | 2.71 | 4 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 5.34 / 8.08 | 5.36 / 8.12 | 0.409 / 0.447 | 0.052 / 0.067 | 5.28 / 8.06 | 0.045 / 0.052 | 201 / 213 |
| 3 | `E11_MGNF_NR_K43` | 3.50 | 4 | 5.29 / 8.07 | 4 / 17 | 0.055 / 0.061 | 5.29 / 8.07 | 8.21 / 11.53 | 8.25 / 11.60 | 0.401 / 0.457 | 0.052 / 0.067 | 8.21 / 11.51 | 0.045 / 0.050 | 198 / 214 |
| 4 | `E11_MGGA_RG1_K43` | 3.93 | 4 | 6.52 / 10.39 | 18 / 37 | 0.120 / 0.223 | 6.52 / 10.39 | 6.55 / 10.40 | 6.56 / 10.44 | 0.408 / 0.428 | 0.052 / 0.061 | 6.55 / 10.42 | 0.050 / 0.058 | 223 / 245 |
| 5 | `E11_MG_RG1_K43` | 4.29 | 4 | 6.00 / 8.21 | 4 / 17 | 0.056 / 0.062 | 6.00 / 8.21 | 7.76 / 13.62 | 7.79 / 13.68 | 0.452 / 0.472 | 0.052 / 0.057 | 7.77 / 13.68 | 0.046 / 0.066 | 224 / 235 |
| 6 | `E11_MGGA_RG5_K43` | 4.71 | 4 | 6.81 / 10.28 | 11 / 23 | 0.067 / 0.080 | 6.81 / 10.28 | 6.89 / 10.51 | 6.84 / 10.23 | 0.415 / 0.434 | 0.053 / 0.066 | 6.76 / 10.08 | 0.053 / 0.076 | 221 / 240 |
| 7 | `E11_BASE_K43` | 7.00 | 4 | 13.66 / 16.91 | 366 / 545 | 1.49 / 2.04 | 5.76 / 9.91 | 38.52 / 92.96 | 38.82 / 93.56 | 0.862 / 1.48 | 0.087 / 0.120 | 38.16 / 91.72 | 0.085 / 0.132 | 220 / 235 |

Each flight's median output ATE, local map ATE and global drift per 100 m for the architectures that decide the comparison.

| ID | `t121` | `t122` | `t123` | `t124` |
|---|---|---|---|---|
| `E11_BASE` | 17.66 / 17.71 / 5.2 % | 10.49 / 10.67 / 4.5 % | 14.02 / 35.45 / 10.7 % | 14.47 / 86.18 / 13.2 % |
| `E11_T0` | 3.13 / 15.71 / 4.8 % | 3.39 / 9.15 / 4.3 % | 24.24 / 40.68 / 14.2 % | 4476.68 / 4270.20 / 605.2 % |
| `E11_T0_NR` | 4.03 / 12.06 / 3.8 % | 2.82 / 14.99 / 5.0 % | 6.26 / 33.61 / 9.7 % | 8.07 / 42.97 / 7.9 % |
| `E11_GA_RG1` | 4.94 / 4.98 / 6.1 % | 4.06 / 4.23 / 3.8 % | 4.99 / 5.09 / 4.1 % | 7.82 / 7.91 / 5.4 % |
| `E11_MG_RG1` | 4.38 / 5.61 / 4.3 % | 3.39 / 2.77 / 3.1 % | 6.88 / 12.14 / 6.2 % | 8.00 / 9.88 / 4.7 % |
| `E11_NF_NR` | 4.03 / 7.09 / 5.3 % | 2.82 / 4.80 / 3.5 % | 6.26 / 9.70 / 4.9 % | 8.07 / 10.06 / 4.6 % |
| `E11_MGNF_NR` | 4.03 / 6.85 / 5.0 % | 2.82 / 5.30 / 3.4 % | 6.26 / 9.23 / 4.8 % | 8.07 / 11.55 / 4.7 % |
| `E11_MGNFGA_NR` | 4.03 / 4.06 / 5.2 % | 2.82 / 2.93 / 3.4 % | 6.26 / 6.28 / 4.6 % | 8.07 / 8.08 / 4.9 % |
| `E11_MGGA_RG5` | 5.48 / 5.46 / 5.5 % | 2.91 / 2.99 / 3.9 % | 6.41 / 6.45 / 5.3 % | 10.30 / 10.28 / 5.0 % |
| `E11_MGGA_T1` | 4.73 / 4.33 / 5.4 % | 15.93 / 3.70 / 3.7 % | 5.23 / 5.27 / 4.9 % | 55.04 / 9.80 / 4.3 % |
| `E11_MGGA_NR` | 4.03 / 4.04 / 5.3 % | 2.82 / 2.92 / 3.4 % | 6.26 / 6.28 / 4.6 % | 8.07 / 8.08 / 5.0 % |
| `E11_NFRM_T1` | 3.50 / 3.47 / 5.9 % | 2.83 / 3.09 / 4.0 % | 7.16 / 7.60 / 7.0 % | 9.21 / 9.58 / 5.9 % |
| `E11_NFRM_T0` | 3.44 / 3.33 / 6.4 % | 2.87 / 3.14 / 4.0 % | 15.79 / 15.99 / 11.7 % | 8.48 / 8.57 / 5.3 % |
| `E11_NFRM_NR` | 4.03 / 3.90 / 5.1 % | 2.82 / 3.03 / 3.4 % | 6.26 / 6.17 / 4.6 % | 8.07 / 8.15 / 4.9 % |

### 32.4 What the comparison establishes

1. The oscillation of the published pose is the output transform, and it is removed only by not applying the transform open loop. With it, every variant had 67 to 525 jumps per flight, the winner's map aligned to the window included, because its yaw is ill conditioned on one or two pairs and acts on a lever of hundreds of metres (§32.2 item 2). VINS-Mono applies its drift only at a loop closure, which is where the transform belongs.
2. Switching the transform off must not switch off the protection of the window. Without it, every variant whose map drifts diverged on the 290 s flight, by 0.55 km to 4.5 km (§32.2 item 1). On these flights the rows did not improve the window (§32.2 item 3), so the selected architecture turns them off, and a future configuration that turns them on needs the row gate of item 9 at 5 m.
3. The marginalisation of culled keyframes is what anchors the map's scale in the long history. It is the only mechanism that lowered the local scale error (0.087 to 0.049) and the local shape (0.90 m to 0.40 m), on every flight and at both core speeds, at no measurable busy time. The anchors of the review's proposal, with or without a shared or latest scale and tilt, were no better than the baseline on scale (0.086 to 0.242 against 0.087), and the inertial refinements walked wherever their data held no excitation (§32.2 items 6 and 7).
4. The gauge anchored to the window is what removes the pose drift of the map. It brought the local map ATE from 37.5 m to within 0.1 m of the window's own error in every gauged variant and the global drift from 8.4 % to between 4.5 % and 7.0 % per 100 m.
5. `E11_MGGA_NR`, the marginalisation with the gauge, the rows off and the transform off, is the best configuration of the ablation, first by mean rank (3.79 against 5.29 for its NFR counterpart `E11_MGNFGA_NR`) and best or within 0.03 m and 0.003 of the best on every metric. It published 5.29 m and 8.07 m with the window's own 4 to 17 jumps, kept a local map of 5.33 m and 8.08 m whose newest keyframe was at 5.33 m, a local shape of 0.40 m and 0.41 m and a scale error of 0.049, and a global map of 5.31 m and 8.07 m with a drift of 4.5 % and 5.3 % per 100 m, against 14.16 m, 37.50 m, 0.90 m, 0.087 and 8.4 % for the selected architecture. Its busy p95 was 52 ms on the desktop and 214 ms and 224 ms at $k$ = 4.3, with 0.1 % of the cycles above 300 ms and batches of at most 2, so it is real time on the Raspberry Pi 5 and the Jetson Orin Nano Super by the condition of §12. Its accuracy at $k$ = 4.3 was identical to the desktop's.
6. The window's recovered NFR factors are an equal alternative to the marginalisation for the map's scale and shape but no alternative to the gauge for its placement (§32.2 item 10). With the gauge they rank second, within 0.02 m of the winner on the local map and the global map, and they need the window to publish its marginalisation packets and the mapper to recover factors from each, so the marginalisation, which needs neither, is kept.
7. The NFR fallback is selected with the same coupling, the rows and the transform off (`E11_NFRM_NR`, rank 3, §32.2 item 11), which removes its oscillation and its exposure to unguarded rows and keeps it within 0.01 m of the winner's output, the same window publishing both. It stays real time on the desktop only.
8. The remaining error is the window's. The local and global maps of the winner sit within 0.1 m of the window's ATE on every flight, since the gauge places them on it, and the window's error (2.8 m to 8.1 m by flight) is its take-off scale error and drift, which a scale refinement of the global map or a loop closure must correct (§27.4 item 5).
9. The Raspberry Pi 4B ($k$ = 10) was not measured, and the marginalisation and the gauge were measured only on the flights of item 1 of §32.1, with the square bags of the earlier ablations not rerun.

### References of this section

[1] Y. Yang and G. Huang, Observability analysis of aided INS with heterogeneous features of points, lines and planes, arXiv:1805.05876, §7. https://arxiv.org/abs/1805.05876

[2] T. Schneider, M. Li, M. Burri, J. Nieto, R. Siegwart and I. Gilitschenski, Visual-inertial self-calibration on informative motion segments, ICRA 2017, arXiv:1708.02382. https://arxiv.org/abs/1708.02382

[3] L. von Stumberg and D. Cremers, DM-VIO, delayed marginalization visual-inertial odometry, IEEE Robotics and Automation Letters 7, 2022, arXiv:2201.04114. https://arxiv.org/abs/2201.04114

[4] L. von Stumberg, V. Usenko and D. Cremers, Direct sparse visual-inertial odometry using dynamic marginalization, ICRA 2018, arXiv:1804.05625. https://arxiv.org/abs/1804.05625

[5] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel and J. D. Tardós, ORB-SLAM3, an accurate open-source library for visual, visual-inertial and multi-map SLAM, IEEE Transactions on Robotics 37(6), 2021, arXiv:2007.11898. https://arxiv.org/abs/2007.11898

[6] H. Strasdat, A. J. Davison, J. M. M. Montiel and K. Konolige, Double window optimisation for constant time visual SLAM, ICCV 2011. https://www.doc.ic.ac.uk/~ajd/Publications/strasdat_etal_iccv2011.pdf

[7] A. Rosinol, M. Abate, Y. Chang and L. Carlone, Kimera, an open-source library for real-time metric-semantic localization and mapping, ICRA 2020, arXiv:1910.02490. https://arxiv.org/abs/1910.02490

[8] V. Usenko, N. Demmel, D. Schubert, J. Stückler and D. Cremers, Visual-inertial mapping with non-linear factor recovery, IEEE Robotics and Automation Letters 5(2), 2020, arXiv:1904.06504. https://arxiv.org/abs/1904.06504

## Appendix A. Index of every experiment of the ablations (2026-11-28)

This appendix decodes every experiment identifier used in this file and in `../plans/vislam_ablation.md`, so that a table of results needs only an identifier and its metrics. Each column of a table is one experiment and each row one independent change, and a cell gives the value the experiment ran with, a number where the change is a setting, yes or no where it is an architectural choice, and – where the change does not apply to that mapper or was not part of that build. The ablations ran on two harnesses and each varied its own changes on top of the previous ablation's selection, so the index has one subsection per harness group, the first ablation (Appendix A.2), the second (Appendix A.3) and the third to sixth together (Appendix A.4), each split into tables of related experiments named by round, mapper or experiment, and Appendix A.1 lists every change with its configuration key. A change that a subsection does not show holds, for every experiment of that subsection, the value stated above its tables. §17.8 (the suffixes of the first ablation) and the matrix of §7 of the plan remain and agree with Appendix A.2. Note, 2026-11-28. This index was §29 and stood before the fifth ablation. It was moved to the end as Appendix A at the user's request so that it stays last as ablations are added, and the fifth ablation was renumbered from §30 to §29. This introduction counted four ablations and grouped the third and fourth in A.4 before the fifth and sixth were added there. Note, 2026-11-28. The index first held one table per subsection with an experiment per row and a change per column, which gave tables of up to 24 columns, and was transposed and split at the user's request with every cell unchanged.

The tables were generated on 2026-11-28 from the matrix of §7 of the plan for the first ablation, from `/ws/scratch/ablation/make_configs2.py` and the `runs.csv` of rounds 14 to 19 for the second, and from `/ws/scratch/vislam_rt/cfg/*.json` compared key by key with `REF.json`, with the run folders of `/ws/scratch/vislam_rt/runs`, for the third and fourth. The generator is `/ws/scratch/vislam_rt/tools/lookup.py`, and `/ws/scratch/vislam_rt/tools/transpose.py` turns its tables into the groups below.

### A.1 The changes, every row of the tables

| Change | Key or mechanism | Values | Tables |
|---|---|---|---|
| Alias | the short names of the pooled comparisons | K1 to K11 of §16 and §6.5 of the plan, A to V of §25.1 | A.2, A.3 |
| Mapper | `local_mapper_type`, `local_mapper_vi_local_inertial_ba` and the build | NFR of `master` (the build of `master` with its own configuration), VI with or without Change 8 of `local_mapper_vislam.md`, NFR, LIBA (ORB-SLAM3's local inertial BA in `LocalMapperVI`) | all |
| LIBA world, Map world | `local_mapper_vi_follow_corrections` | follows the window's gravity and scale corrections, or keeps its own world (token `fol` or `own`) | A.2, A.3 |
| LIBA real time | §17.3 item 3.3 | 4 iterations, a step tolerance of $10^{-3}$, 27 keyframes and 4 threads, or the prototype's settings | A.2 |
| Mapper threads | `local_mapper_max_threads` | all, 4 | A.2 |
| $\mathbf{T}_{mw}$ | `vio_global_map_drift_pos_std` above 0 | on, off, on but inert (the working tree fits it only beside the VI mapper), in Appendix A.4 the gate of `vio_global_map_drift_refit_m` and `vio_global_map_drift_reject_m` with mode 2 and raw keyframes | all |
| Rows | `vio_local_map_pos_std` 0.15 or 0 | yes, no, opened where Coupling opens at says, at the fold in every row of Appendix A.4 | all |
| Fold at convergence | `vio_gs_fold_at_convergence` | yes, no | A.2 |
| Coarse jobs | `vio_gs_dm_async` | async, sync | A.2 |
| Converge $\varepsilon$, Converge $K$ | `vio_gs_dm_coarse_converge_step`, `vio_gs_dm_coarse_converge_count` | 0.01 and 5, 0.02 and 3 | A.2 |
| VIO $\epsilon_\text{step}$ | `vio_converge_step` | $10^{-4}$, $10^{-3}$ | A.2 |
| Baseline | `vio_min_triangulation_dist` | 0.05, 0.2, 0.3 | A.2 |
| Parallax | `vio_min_triangulation_parallax_deg` | 0.9, 2.0 | A.2 |
| Obs std | `vio_obs_std_dev` | 0.5, 1.0 px | A.2 |
| Rest anchor | `vio_gs_dm_coarse_rest_vel_std` | off, 0.05, 0.2, 0.4 m/s | A.2 |
| Coarse step max | `vio_gs_dm_coarse_step_max` | 0.1, 0.2 | A.2 |
| Held position std | `vio_gs_dm_coarse_position_std` | 0.02, 0.005 m | A.2 |
| Coarse chain | `vio_gs_dm_coarse_max_keyframes` | 30, 60 | A.2 |
| Coarse delay | `vio_gs_dm_delay` | 200, 100 | A.2 |
| Window states | `vio_max_states` | 3, 6, 8 | A.2 |
| Stationary window | `vio_stationary_window_s` | 0.5, 0.25 s | A.2 |
| Outer keyframes | `local_mapper_vi_liba_outer` | 0 fixed, 1 free and visual only, 2 free with recovered NFR factors, 3 Sibley's adaptive region | A.3, A.4 |
| Adaptive $\delta$ | `local_mapper_rba_delta_px` | 0.05 (`M6`), 0.25 px (`M6b`) | A.3, A.4 |
| Window of 25 allowed | `local_mapper_vi_large_tracked` | yes at 75, no at $10^9$ (suffix `w`), so that only ORB-SLAM3's window of 10 runs | A.3 |
| Map capacity | `local_mapper_max_local_map_size` | 40, 30 (suffix `c`, and the default of M1 and M2) | A.3 |
| Starts after the fold, Map starts at | `local_mapper_start_after_fold` (token `S1`), `local_mapper_vi_init`, `local_mapper_nfr_init` | release, fold, or first keyframe when the map accumulates from the take-off | A.3, A.4 |
| $\mathbf{T}_{mw}$ fitted to | `vio_global_map_drift_mode` | 2 all shared keyframes in every solve (`C2`), 3 VINS-Mono's drift anchored to the newest refined keyframe (`C3`, and `T3` without rows), 1 the newest shared keyframe in every solve (`C4`) | A.3 |
| Coupling opens at | `vio_local_map_open_at` | 0 the first free coarse job (`A0`), 1 the fold (`A1`), 2 the fold with keyframes created after it only (`A2`) | A.3 |
| Raw keyframes | `vio_global_map_drift_raw_kf` (suffix `_raw`) | yes, the window publishes its own poses to the mapper and applies $\mathbf{T}_{mw}$ to its outputs only | A.3 |
| BoW candidates | `mapper_num_frames_to_match` | 100 bag of words candidates per keyframe, 0 for temporal neighbours only | A.4 |
| Match neighbours | `local_mapper_match_neighbours` | 3, 5, 10 | A.4 |
| ORB corners | `mapper_detection_num_points` | 1,800, 600, 400 | A.4 |
| Keyframe spacing | `local_mapper_vi_kf_min_interval_s` | 0.3, 0.5, 0.8 s once the scale has settled, the NFR mapper taking every keyframe the window publishes | A.4 |
| Span | `local_mapper_max_span_s` | off, 1 to 12 s | A.4 |
| Inertial window | `local_mapper_vi_inner_kfs` | 5, 6, 10 or all keyframes of the map, replacing ORB-SLAM3's choice of 10 or 25 | A.4 |
| Landmark budget | `local_mapper_vi_max_landmarks` | off, 150, 300, 600 | A.4 |
| Abort on queue | `local_mapper_abort_on_queue` | yes, no | A.4 |
| `RescaleMap` | `local_mapper_vi_liba_rescale` | yes, no | A.4 |
| NFR active | `local_mapper_nfr_active_kfs` | all, 10 | A.4 |
| NFR active scale and tilt | `local_mapper_nfr_active_sim3` | yes, no | A.4 |
| Take-off accumulation and coarse fit | `local_mapper_vi_init`, `local_mapper_nfr_init`, gated between `local_mapper_vi_init_min_s` 10 and `local_mapper_vi_init_max_s` 30 s | yes, no | A.4 |
| Pose noise of the fit | `local_mapper_init_pose_std`, `local_mapper_init_rot_std_deg` | none, 0.02 m and 0.2° | A.4 |
| Take-off adjustment | `local_mapper_vi_init_max_landmarks`, `local_mapper_vi_init_ba_iterations` | 300 and 3, 1,000 and 10, or for the NFR mapper its own optimisation at twice its iterations | A.4 |
| Before the fold | `local_mapper_vi_hold_until_fold` | no, no adjustment (1, the map collects keyframes, landmarks and the corrections), no adjustment and no culling (2) | A.4 |
| Scale blend weight $w$ | `local_mapper_vi_scale_fuse_w` | off, 0 (the map keeps its own scale and takes the window's rotation), 0.5, 1 (the map is moved to the window's scale at each correction), §29.2 item 2 | A.4 |
| Take-off keyframes archived at the fold | `local_mapper_archive_takeoff` | yes, no, the window's pose of every keyframe the start at the fold drops, carried to the latest epoch at the fold and written to the global map | A.4 |
| Active window (s) | `local_mapper_vi_active_s` | off (the inertial window column holds), 3, every keyframe of the last 3 s free with at least one keyframe fixed, §30.1 item 2 | A.4 |
| Link into the window, covariance scale | `local_mapper_vi_prev_link_scale` | 100 (ORB-SLAM3's weak link, the default), 1 (the inertial factor from the fixed previous keyframe at full information) | A.4 |
| Adjustment at the fold (landmarks, iterations) | `local_mapper_vi_fold_ba_landmarks`, `local_mapper_vi_fold_ba_iterations` | no, 300 and 4, 600 and 10, one local inertial BA over every keyframe held at the first cycle after the fold | A.4 |
| Map capacity (kfs) | `local_mapper_max_local_map_size` | 30, 40, 80 | A.3, A.4 |
| Keyframe spacing before the fold | `local_mapper_vi_space_before_fold` | no, yes (the spacing of `local_mapper_vi_kf_min_interval_s` also before the scale has settled) | A.4 |
| Core slowdown $k$ | `ABL_MAPPER_DILATE` (§28.1 item 2), suffix `_k<k>` of the run folders | 1 desktop, 4.3 Pi 5 and Orin Nano Super, 10 Pi 4B | A.4 |
| Segment | `data` or `data_long` of `/ws/scratch/vislam_rt` | half edge (§27.1 item 6), long (§28.1 item 1) | A.4 |
| Rounds, Experiment | the round of `/ws/logs/slam_ablation/r<n>` or the experiment of `/ws/scratch/vislam_rt/runs/s<n>` | smoke marks the single replays of `runs/smoke2` and `runs/dbg` on `t115` that diagnosed §28.2 item 2 | all |

### A.2 First ablation, rounds 1 to 13

ROS replays at a third of real time on `t106`, `t108`, `t110`, `t111`, `t113`, `t114` and `t118`, every other setting that of the working tree's `data/sitl_config_vo.json`.

Round 1, `master` and the working tree's mappers, part 1 of 2.

| Change | `master` | `base` | `tmwoff` | `decoupled` | `noc8` |
|---|---|---|---|---|---|
| Alias | K1 | K2 | K3 |  |  |
| Mapper | NFR of `master` | VI, Change 8 | VI, Change 8 | VI, Change 8 | VI, no Change 8 |
| LIBA world | – | – | – | – | – |
| LIBA real time | – | – | – | – | – |
| Mapper threads | – | all | all | all | all |
| $\mathbf{T}_{mw}$ | off | on | off | off | on |
| Rows | off | on | on | off | on |
| Fold at convergence | – | no | no | no | no |
| Coarse jobs | – | async | async | async | async |
| Converge $\varepsilon$ | – | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | – | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | – | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | – | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | – | off | off | off | off |
| Coarse step max | – | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | – | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | – | 30 | 30 | 30 | 30 |
| Coarse delay | – | 200 | 200 | 200 | 200 |
| Window states | – | 3 | 3 | 3 | 3 |
| Stationary window (s) | – | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 1, 6 | 1, 6 | 1 | 1 | 1 |

Round 1, `master` and the working tree's mappers, part 2 of 2.

| Change | `nfr` | `nfr_tmwoff` | `base_thr4` | `fold_tmwoff` |
|---|---|---|---|---|
| Alias |  |  |  |  |
| Mapper | NFR | NFR | VI, Change 8 | VI, Change 8 |
| LIBA world | – | – | – | – |
| LIBA real time | – | – | – | – |
| Mapper threads | all | all | 4 | all |
| $\mathbf{T}_{mw}$ | on, inert | off | on | off |
| Rows | on | on | on | on |
| Fold at convergence | no | no | no | yes |
| Coarse jobs | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 1 | 1 | 1 | 1 |

Round 1, the ORB-SLAM3 prototype.

| Change | `liba_follow_fold` | `liba_follow_fold_tmwoff` | `liba_own_fold_tmwoff` |
|---|---|---|---|
| Alias |  | K4 |  |
| Mapper | LIBA | LIBA | LIBA |
| LIBA world | follows | follows | own |
| LIBA real time | no | no | no |
| Mapper threads | all | all | all |
| $\mathbf{T}_{mw}$ | on | off | off |
| Rows | on | on | on |
| Fold at convergence | yes | yes | yes |
| Coarse jobs | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-4}$ | $10^{-4}$ | $10^{-4}$ |
| Baseline | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 |
| Rounds | 1 | 1 | 1 |

Round 2, the real time settings and the decoupling, part 1 of 2.

| Change | `A` | `A_dec_rt` | `B_nfr_dec_rt` | `A_dec` | `A_dec_rtmap` |
|---|---|---|---|---|---|
| Alias |  |  |  |  |  |
| Mapper | LIBA | LIBA | NFR | LIBA | LIBA |
| LIBA world | follows | follows | – | follows | follows |
| LIBA real time | no | yes | – | no | yes |
| Mapper threads | all | 4 | all | all | 4 |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Rows | on | off | off | off | off |
| Fold at convergence | yes | yes | yes | yes | yes |
| Coarse jobs | async | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-4}$ | $10^{-3}$ | $10^{-3}$ | $10^{-4}$ | $10^{-4}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 2 | 2 | 2 | 2 | 2 |

Round 2, the real time settings and the decoupling, part 2 of 2.

| Change | `A_rt` | `Aown_dec_rt` | `B_nfr_fold` | `base_rtvio` |
|---|---|---|---|---|
| Alias |  |  |  |  |
| Mapper | LIBA | LIBA | NFR | VI, Change 8 |
| LIBA world | follows | own | – | – |
| LIBA real time | yes | yes | – | – |
| Mapper threads | 4 | 4 | all | all |
| $\mathbf{T}_{mw}$ | off | off | off | on |
| Rows | on | off | on | on |
| Fold at convergence | yes | yes | yes | no |
| Coarse jobs | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-4}$ | $10^{-3}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 2 | 2 | 2 | 2 |

Round 3, the rest velocity anchor at 0.05 m/s.

| Change | `B` | `B_rest` | `B_rest_s2` | `B_rest_rows` | `A_rt_rest` | `A_dec_rt_rest` |
|---|---|---|---|---|---|---|
| Alias | K5 |  |  |  |  |  |
| Mapper | NFR | NFR | NFR | NFR | LIBA | LIBA |
| LIBA world | – | – | – | – | follows | follows |
| LIBA real time | – | – | – | – | yes | yes |
| Mapper threads | all | all | all | all | 4 | 4 |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off |
| Rows | off | off | off | on | on | off |
| Fold at convergence | yes | yes | yes | yes | yes | yes |
| Coarse jobs | async | async | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Coarse step max | 0.1 | 0.1 | 0.2 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 3, 5, 6 | 3 | 3 | 3 | 3 | 3 |

Round 4, the wider anchors, the held position and the chain.

| Change | `B_p005` | `B_r02` | `B_r04` | `B_r02_p005` | `B_r02_k60` | `B_r02_rows` | `A_rt_r02` |
|---|---|---|---|---|---|---|---|
| Alias |  |  |  |  |  |  |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | LIBA |
| LIBA world | – | – | – | – | – | – | follows |
| LIBA real time | – | – | – | – | – | – | yes |
| Mapper threads | all | all | all | all | all | all | 4 |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off |
| Rows | off | off | off | off | off | on | on |
| Fold at convergence | yes | yes | yes | yes | yes | yes | yes |
| Coarse jobs | async | async | async | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | 0.2 | 0.4 | 0.2 | 0.2 | 0.2 | 0.2 |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.005 | 0.02 | 0.02 | 0.005 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 60 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 4 | 4 | 4 | 4 | 4 | 4 | 4 |

Rounds 5 and 6, the window size, the detector window and the finalists.

| Change | `B_ms6` | `B_ms8` | `B_sw025` | `B_rest_ms6` | `B_rest_ms8` | `F1_B_rows` | `F3_A_rt` | `F4_B_r02_rows` |
|---|---|---|---|---|---|---|---|---|
| Alias |  |  |  |  |  |  |  |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | LIBA | NFR |
| LIBA world | – | – | – | – | – | – | follows | – |
| LIBA real time | – | – | – | – | – | – | yes | – |
| Mapper threads | all | all | all | all | all | all | 4 | all |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off | off |
| Rows | off | off | off | off | off | on | on | on |
| Fold at convergence | yes | yes | yes | yes | yes | yes | yes | yes |
| Coarse jobs | async | async | async | async | async | async | async | async |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | 0.05 | 0.05 | off | off | 0.2 |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 | 200 | 200 | 200 |
| Window states | 6 | 8 | 3 | 6 | 8 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.25 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 5 | 5 | 5 | 5 | 5 | 6 | 6 | 6 |

Rounds 7 to 9, the synchronous coarse jobs and the visual side of the take-off.

| Change | `B_sync` | `F1_sync` | `Bs_tri02` | `Bs_par2` | `Bs_obs1` | `A_rt_sync` | `A_dec_rt_sync` |
|---|---|---|---|---|---|---|---|
| Alias | K7 | K6 |  |  |  | K8 |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | LIBA | LIBA |
| LIBA world | – | – | – | – | – | follows | follows |
| LIBA real time | – | – | – | – | – | yes | yes |
| Mapper threads | all | all | all | all | all | 4 | 4 |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off |
| Rows | off | on | off | off | off | on | off |
| Fold at convergence | yes | yes | yes | yes | yes | yes | yes |
| Coarse jobs | sync | sync | sync | sync | sync | sync | sync |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 | 0.01 |
| Converge $K$ | 5 | 5 | 5 | 5 | 5 | 5 | 5 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.05 | 0.05 | 0.2 | 0.05 | 0.05 | 0.05 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 2.0 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 | 1.0 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 7, 12 | 7, 11 | 8 | 8 | 8 | 9 | 9 |

Rounds 10 to 13, the combinations and the bounded coarse phase, part 1 of 2.

| Change | `Bs_tri03` | `Bs_tri02_obs1` | `F1s_tri02` | `As_tri02` | `Bs_cc` |
|---|---|---|---|---|---|
| Alias |  |  |  |  |  |
| Mapper | NFR | NFR | NFR | LIBA | NFR |
| LIBA world | – | – | – | follows | – |
| LIBA real time | – | – | – | yes | – |
| Mapper threads | all | all | all | 4 | all |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Rows | off | off | on | on | off |
| Fold at convergence | yes | yes | yes | yes | yes |
| Coarse jobs | sync | sync | sync | sync | sync |
| Converge $\varepsilon$ | 0.01 | 0.01 | 0.01 | 0.01 | 0.02 |
| Converge $K$ | 5 | 5 | 5 | 5 | 3 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.3 | 0.2 | 0.2 | 0.2 | 0.05 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 1.0 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 200 | 200 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 10 | 10 | 10 | 10 | 10b |

Rounds 10 to 13, the combinations and the bounded coarse phase, part 2 of 2.

| Change | `Bs_tri02_cc` | `Bs_tri02_d100` | `F1s_tri02_cc` | `As_dec_tri02_cc` |
|---|---|---|---|---|
| Alias | K10 |  | K9 | K11 |
| Mapper | NFR | NFR | NFR | LIBA |
| LIBA world | – | – | – | follows |
| LIBA real time | – | – | – | yes |
| Mapper threads | all | all | all | 4 |
| $\mathbf{T}_{mw}$ | off | off | off | off |
| Rows | off | off | on | off |
| Fold at convergence | yes | yes | yes | yes |
| Coarse jobs | sync | sync | sync | sync |
| Converge $\varepsilon$ | 0.02 | 0.01 | 0.02 | 0.02 |
| Converge $K$ | 3 | 5 | 3 | 3 |
| VIO $\epsilon_\text{step}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ | $10^{-3}$ |
| Baseline | 0.2 | 0.2 | 0.2 | 0.2 |
| Parallax (°) | 0.9 | 0.9 | 0.9 | 0.9 |
| Obs std (px) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rest anchor (m/s) | off | off | off | off |
| Coarse step max | 0.1 | 0.1 | 0.1 | 0.1 |
| Held position std (m) | 0.02 | 0.02 | 0.02 | 0.02 |
| Coarse chain (kfs) | 30 | 30 | 30 | 30 |
| Coarse delay | 200 | 100 | 200 | 200 |
| Window states | 3 | 3 | 3 | 3 |
| Stationary window (s) | 0.5 | 0.5 | 0.5 | 0.5 |
| Rounds | 10b, 12, 13 | 10b | 11, 12 | 13 |

### A.3 Second ablation, rounds 14 to 19

Every variant runs the estimator `Bs_tri02_cc` (K10 of Appendix A.2) in ROS replays on `t110`, `t113`, `t114` and `t118`, and a name is `<mapper>_<world>_<coupling>_<acceptance>` with an optional `_raw`, the tokens of Appendix A.1 and of `../plans/vislam_ablation.md` §8.3. Every LIBA variant runs the real time settings of Appendix A.2. `REF` is `M1_fol_C0_A0`.

Mapper M1, the NFR mapper, decoupled or with rows only.

| Change | `REF` | `M1_S1_C0_A0` | `M1_S1_C1_A1` | `M1_fol_C1_A0` | `M1_fol_C1_A1` | `M1_fol_C1_A2` |
|---|---|---|---|---|---|---|
| §25.1 row | A | B |  | C | D |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – | – |
| Adaptive $\delta$ (px) | – | – | – | – | – | – |
| Window of 25 allowed | – | – | – | – | – | – |
| Map capacity (kfs) | 30 | 30 | 30 | 30 | 30 | 30 |
| Map world | – | – | – | – | – | – |
| Starts after the fold | no | yes | yes | no | no | no |
| Rows | no | no | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | no | no | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – | – | – |
| Coupling opens at | – | – | fold | first free coarse job | fold | fold, keyframes after it only |
| Raw keyframes | no | no | no | no | no | no |
| Rounds | 14, 15a, 15b, 16, 17, 18, 19 | 14, 16 | 15a, 16, 17 | 15a, 16 | 15a, 16, 17 | 15a, 16 |

Mapper M1, the NFR mapper, with $\mathbf{T}_{mw}$, part 1 of 3.

| Change | `M1_S1_C2_A1_raw` | `M1_S1_C3_A1` | `M1_S1_C3_A1_raw` | `M1_S1_C4_A1_raw` | `M1_S1_T3_A1_raw` | `M1_fol_C2_A0` | `M1_fol_C2_A1` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  | I |  |  |  |  | E |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – | – | – |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | – | – | – | – | – | – | – |
| Map capacity (kfs) | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| Map world | – | – | – | – | – | – | – |
| Starts after the fold | yes | yes | yes | yes | yes | no | no |
| Rows | yes | yes | yes | yes | no | yes | yes |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | all shared keyframes | anchored to the newest refined keyframe | anchored to the newest refined keyframe | newest shared keyframe | anchored to the newest refined keyframe | all shared keyframes | all shared keyframes |
| Coupling opens at | fold | fold | fold | fold | fold | first free coarse job | fold |
| Raw keyframes | yes | no | yes | yes | yes | no | no |
| Rounds | 17 | 15a, 16 | 17 | 17 | 17 | 15a, 16 | 15a, 16, 18 |

Mapper M1, the NFR mapper, with $\mathbf{T}_{mw}$, part 2 of 3.

| Change | `M1_fol_C2_A1_raw` | `M1_fol_C2_A2` | `M1_fol_C3_A0` | `M1_fol_C3_A1` | `M1_fol_C3_A1_raw` | `M1_fol_C3_A2` | `M1_fol_C4_A0` |
|---|---|---|---|---|---|---|---|
| §25.1 row | F |  |  | G |  |  |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – | – | – |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | – | – | – | – | – | – | – |
| Map capacity (kfs) | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| Map world | – | – | – | – | – | – | – |
| Starts after the fold | no | no | no | no | no | no | no |
| Rows | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | all shared keyframes | all shared keyframes | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | newest shared keyframe |
| Coupling opens at | fold | fold, keyframes after it only | first free coarse job | fold | fold | fold, keyframes after it only | first free coarse job |
| Raw keyframes | yes | no | no | no | yes | no | no |
| Rounds | 17 | 15a, 16 | 15a, 16 | 15a, 16 | 17 | 15a, 16 | 15a, 16 |

Mapper M1, the NFR mapper, with $\mathbf{T}_{mw}$, part 3 of 3.

| Change | `M1_fol_C4_A1` | `M1_fol_C4_A1_raw` | `M1_fol_C4_A2` | `M1_fol_T3_A0` | `M1_fol_T3_A1` | `M1_fol_T3_A1_raw` | `M1_fol_T3_A2` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  | H |  |  |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – | – | – |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | – | – | – | – | – | – | – |
| Map capacity (kfs) | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| Map world | – | – | – | – | – | – | – |
| Starts after the fold | no | no | no | no | no | no | no |
| Rows | yes | yes | yes | no | no | no | no |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | newest shared keyframe | newest shared keyframe | newest shared keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe |
| Coupling opens at | fold | fold | fold, keyframes after it only | first free coarse job | fold | fold | fold, keyframes after it only |
| Raw keyframes | no | yes | no | no | no | yes | no |
| Rounds | 15a, 16 | 17 | 15a, 16 | 15a, 16 | 15a, 16 | 17 | 15a, 16 |

Mapper M2, the working tree's VI mapper.

| Change | `M2_S1_C0_A0` | `M2_fol_C0_A0` | `M2_own_C0_A0` |
|---|---|---|---|
| §25.1 row |  |  | J |
| Mapper | VI, Change 8 | VI, Change 8 | VI, Change 8 |
| Outer keyframes | – | – | – |
| Adaptive $\delta$ (px) | – | – | – |
| Window of 25 allowed | – | – | – |
| Map capacity (kfs) | 30 | 30 | 30 |
| Map world | follows | follows | own |
| Starts after the fold | yes | no | no |
| Rows | no | no | no |
| $\mathbf{T}_{mw}$ | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – |
| Coupling opens at | – | – | – |
| Raw keyframes | no | no | no |
| Rounds | 14, 16 | 14, 16 | 14, 16 |

Mappers M3 and M3w, LIBA with fixed outer keyframes, decoupled or with rows only, part 1 of 2.

| Change | `M3_S1_C0_A0` | `M3_S1_C1_A1` | `M3_fol_C0_A0` | `M3_fol_C1_A0` | `M3_fol_C1_A1` | `M3_fol_C1_A2` |
|---|---|---|---|---|---|---|
| §25.1 row |  |  | K |  | N |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed |
| Adaptive $\delta$ (px) | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows |
| Starts after the fold | yes | yes | no | no | no | no |
| Rows | no | yes | no | yes | yes | yes |
| $\mathbf{T}_{mw}$ | no | no | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – | – | – |
| Coupling opens at | – | fold | – | first free coarse job | fold | fold, keyframes after it only |
| Raw keyframes | no | no | no | no | no | no |
| Rounds | 14, 16 | 15b, 17 | 14, 16 | 15b | 15b | 15b |

Mappers M3 and M3w, LIBA with fixed outer keyframes, decoupled or with rows only, part 2 of 2.

| Change | `M3_own_C0_A0` | `M3w_S1_C0_A0` | `M3w_S1_C1_A1` | `M3w_fol_C0_A0` | `M3w_fol_C1_A1` |
|---|---|---|---|---|---|
| §25.1 row | L | M |  |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed |
| Adaptive $\delta$ (px) | – | – | – | – | – |
| Window of 25 allowed | yes | no | no | no | no |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 |
| Map world | own | follows | follows | follows | follows |
| Starts after the fold | no | yes | yes | no | no |
| Rows | no | no | yes | no | yes |
| $\mathbf{T}_{mw}$ | no | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – | – |
| Coupling opens at | – | – | fold | – | fold |
| Raw keyframes | no | no | no | no | no |
| Rounds | 14 | 17, 18 | 17, 18 | 17 | 17 |

Mappers M3 and M3w, LIBA with fixed outer keyframes, with $\mathbf{T}_{mw}$, part 1 of 3.

| Change | `M3_S1_C2_A1_raw` | `M3_S1_C3_A1` | `M3_S1_C3_A1_raw` | `M3_S1_C4_A1_raw` | `M3_S1_T3_A1_raw` | `M3_fol_C2_A0` | `M3_fol_C2_A1` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  |  | P |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed | fixed |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows | follows |
| Starts after the fold | yes | yes | yes | yes | yes | no | no |
| Rows | yes | yes | yes | yes | no | yes | yes |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | all shared keyframes | anchored to the newest refined keyframe | anchored to the newest refined keyframe | newest shared keyframe | anchored to the newest refined keyframe | all shared keyframes | all shared keyframes |
| Coupling opens at | fold | fold | fold | fold | fold | first free coarse job | fold |
| Raw keyframes | yes | no | yes | yes | yes | no | no |
| Rounds | 17 | 15b | 17 | 17 | 17 | 15b | 15b, 16 |

Mappers M3 and M3w, LIBA with fixed outer keyframes, with $\mathbf{T}_{mw}$, part 2 of 3.

| Change | `M3_fol_C2_A1_raw` | `M3_fol_C2_A2` | `M3_fol_C3_A0` | `M3_fol_C3_A1` | `M3_fol_C3_A1_raw` | `M3_fol_C3_A2` | `M3_fol_C4_A0` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  | O |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed | fixed |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows | follows |
| Starts after the fold | no | no | no | no | no | no | no |
| Rows | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | all shared keyframes | all shared keyframes | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | newest shared keyframe |
| Coupling opens at | fold | fold, keyframes after it only | first free coarse job | fold | fold | fold, keyframes after it only | first free coarse job |
| Raw keyframes | yes | no | no | no | yes | no | no |
| Rounds | 17 | 15b | 15b | 15b | 17 | 15b | 15b, 16 |

Mappers M3 and M3w, LIBA with fixed outer keyframes, with $\mathbf{T}_{mw}$, part 3 of 3.

| Change | `M3_fol_C4_A1` | `M3_fol_C4_A1_raw` | `M3_fol_C4_A2` | `M3_fol_T3_A0` | `M3_fol_T3_A1` | `M3_fol_T3_A1_raw` | `M3_fol_T3_A2` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  |  |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed | fixed |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows | follows |
| Starts after the fold | no | no | no | no | no | no | no |
| Rows | yes | yes | yes | no | no | no | no |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | newest shared keyframe | newest shared keyframe | newest shared keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe |
| Coupling opens at | fold | fold | fold, keyframes after it only | first free coarse job | fold | fold | fold, keyframes after it only |
| Raw keyframes | no | yes | no | no | no | yes | no |
| Rounds | 15b, 16 | 17 | 15b | 15b | 15b | 17 | 15b |

Mappers M4 and M4c, LIBA with free visual only outer keyframes.

| Change | `M4_S1_C0_A0` | `M4_fol_C0_A0` | `M4_own_C0_A0` | `M4c_fol_C0_A0` |
|---|---|---|---|---|
| §25.1 row |  | Q |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | free, visual only | free, visual only | free, visual only | free, visual only |
| Adaptive $\delta$ (px) | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 30 |
| Map world | follows | follows | own | follows |
| Starts after the fold | yes | no | no | no |
| Rows | no | no | no | no |
| $\mathbf{T}_{mw}$ | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – |
| Coupling opens at | – | – | – | – |
| Raw keyframes | no | no | no | no |
| Rounds | 14, 16 | 14, 16 | 14 | 14, 16 |

Mappers M5, M5c and M5w, LIBA with NFR factors on the outer keyframes, decoupled or with rows only, part 1 of 2.

| Change | `M5_S1_C0_A0` | `M5_S1_C1_A1` | `M5_fol_C0_A0` | `M5_fol_C1_A0` | `M5_fol_C1_A1` |
|---|---|---|---|---|---|
| §25.1 row |  |  |  |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors |
| Adaptive $\delta$ (px) | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows |
| Starts after the fold | yes | yes | no | no | no |
| Rows | no | yes | no | yes | yes |
| $\mathbf{T}_{mw}$ | no | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – | – |
| Coupling opens at | – | fold | – | first free coarse job | fold |
| Raw keyframes | no | no | no | no | no |
| Rounds | 14, 16 | 15b, 17 | 14, 16 | 15b, 16 | 15b |

Mappers M5, M5c and M5w, LIBA with NFR factors on the outer keyframes, decoupled or with rows only, part 2 of 2.

| Change | `M5_fol_C1_A2` | `M5c_fol_C0_A0` | `M5w_S1_C0_A0` | `M5w_S1_C1_A1` |
|---|---|---|---|---|
| §25.1 row |  |  | R | S |
| Mapper | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors |
| Adaptive $\delta$ (px) | – | – | – | – |
| Window of 25 allowed | yes | yes | no | no |
| Map capacity (kfs) | 40 | 30 | 40 | 40 |
| Map world | follows | follows | follows | follows |
| Starts after the fold | no | no | yes | yes |
| Rows | yes | no | no | yes |
| $\mathbf{T}_{mw}$ | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – |
| Coupling opens at | fold, keyframes after it only | – | – | fold |
| Raw keyframes | no | no | no | no |
| Rounds | 15b, 16 | 14, 16 | 17, 18 | 17, 19 |

Mappers M5, M5c and M5w, LIBA with NFR factors on the outer keyframes, with $\mathbf{T}_{mw}$, part 1 of 2.

| Change | `M5_S1_C3_A1` | `M5_fol_C2_A0` | `M5_fol_C2_A1` | `M5_fol_C2_A2` | `M5_fol_C3_A0` | `M5_fol_C3_A1` | `M5_fol_C3_A2` |
|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  |  |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors |
| Adaptive $\delta$ (px) | – | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows | follows |
| Starts after the fold | yes | no | no | no | no | no | no |
| Rows | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | anchored to the newest refined keyframe | all shared keyframes | all shared keyframes | all shared keyframes | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe |
| Coupling opens at | fold | first free coarse job | fold | fold, keyframes after it only | first free coarse job | fold | fold, keyframes after it only |
| Raw keyframes | no | no | no | no | no | no | no |
| Rounds | 15b | 15b | 15b, 16 | 15b | 15b | 15b, 16 | 15b |

Mappers M5, M5c and M5w, LIBA with NFR factors on the outer keyframes, with $\mathbf{T}_{mw}$, part 2 of 2.

| Change | `M5_fol_C4_A0` | `M5_fol_C4_A1` | `M5_fol_C4_A2` | `M5_fol_T3_A0` | `M5_fol_T3_A1` | `M5_fol_T3_A2` |
|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  |  |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors | free, NFR factors |
| Adaptive $\delta$ (px) | – | – | – | – | – | – |
| Window of 25 allowed | yes | yes | yes | yes | yes | yes |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows |
| Starts after the fold | no | no | no | no | no | no |
| Rows | yes | yes | yes | no | no | no |
| $\mathbf{T}_{mw}$ | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ fitted to | newest shared keyframe | newest shared keyframe | newest shared keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe | anchored to the newest refined keyframe |
| Coupling opens at | first free coarse job | fold | fold, keyframes after it only | first free coarse job | fold | fold, keyframes after it only |
| Raw keyframes | no | no | no | no | no | no |
| Rounds | 15b, 16 | 15b | 15b | 15b | 15b, 16 | 15b |

Mappers M6, M6b and M6bw, LIBA with the adaptive region.

| Change | `M6_S1_C0_A0` | `M6_S1_C1_A1` | `M6_fol_C0_A0` | `M6_fol_C1_A1` | `M6b_fol_C0_A0` | `M6bw_S1_C0_A0` | `M6bw_S1_C1_A1` | `M6bw_fol_C0_A0` |
|---|---|---|---|---|---|---|---|---|
| §25.1 row |  |  |  |  | T | U | V |  |
| Mapper | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA | LIBA |
| Outer keyframes | adaptive region | adaptive region | adaptive region | adaptive region | adaptive region | adaptive region | adaptive region | adaptive region |
| Adaptive $\delta$ (px) | 0.05 | 0.05 | 0.05 | 0.05 | 0.25 | 0.25 | 0.25 | 0.25 |
| Window of 25 allowed | yes | yes | yes | yes | yes | no | no | no |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 40 | 40 |
| Map world | follows | follows | follows | follows | follows | follows | follows | follows |
| Starts after the fold | yes | yes | no | no | no | yes | yes | no |
| Rows | no | yes | no | yes | no | no | yes | no |
| $\mathbf{T}_{mw}$ | no | no | no | no | no | no | no | no |
| $\mathbf{T}_{mw}$ fitted to | – | – | – | – | – | – | – | – |
| Coupling opens at | – | fold | – | fold | – | – | fold | – |
| Raw keyframes | no | no | no | no | no | no | no | no |
| Rounds | 16 | 17 | 16 | 17 | 16 | 17, 18 | 17, 19 | 17 |

### A.4 Third to sixth ablations, experiments 1 to 10

Every experiment runs the estimator `Bs_tri02_cc` through `basalt_slam` at sensor rate on `t40`, `t107`, `t115` and `t120` (§27.1), with the mapper alone on one core and one thread. Every VI row is the LIBA of Appendix A.2 with its real time iterations and step tolerance, following the window's corrections, and its rows and its gate of $\mathbf{T}_{mw}$ open at the fold. Experiments 6 and 7 ran each identifier at every core slowdown its row lists, as the run folders `<ID>_k<k>`. `REF` here is the configuration of `REF` in Appendix A.3 on this harness. Experiment 8, the fifth ablation (§29), ran on the rebuild of the same scratch sources on Ubuntu 22.04 (§29.1 item 1). Note, 2026-11-28. This subsection was titled for experiments 1 to 7, then 1 to 8, before the fifth and sixth ablations added Experiments 8 to 10, and Experiments 9 and 10 ran on the same Ubuntu build as Experiment 8.

Experiment 1, the screen of the mappers.

| Change | `ARBA_RT` | `DWNFR_RT` | `LIBA_RT` | `NFR_N` | `REF` |
|---|---|---|---|---|---|
| Experiment | 1 | 1 | 1 | 1 | 1 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | NFR | NFR |
| Outer keyframes | adaptive, $\delta$ = 0.25 px | free, NFR factors | fixed | – | – |
| BoW candidates | 0 | 0 | 0 | 0 | 100 |
| Match neighbours | 5 | 5 | 5 | 5 | 5 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | every window keyframe | every window keyframe |
| Span (s) | 3 | 3 | 3 | off | off |
| Inertial window (kfs) | 10 | 10 | 10 | – | – |
| Landmark budget | 300 | 300 | 300 | – | – |
| Abort on queue | yes | yes | yes | – | – |
| `RescaleMap` | no | no | no | – | – |
| NFR active (kfs) | – | – | – | all | all |
| NFR active scale and tilt | – | – | – | no | no |
| Map starts at | fold | fold | fold | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no |
| Before the fold | no | no | no | – | – |
| Scale blend weight $w$ | off | off | off | – | – |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | off | off | off | – | – |
| Link into the window, covariance scale | 100 | 100 | 100 | – | – |
| Adjustment at the fold (landmarks, iterations) | no | no | no | – | – |
| Map capacity (kfs) | 40 | 40 | 40 | 30 | 30 |
| Keyframe spacing before the fold | no | no | no | – | – |
| Pose noise of the fit | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – |
| Rows | no | no | no | no | no |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |
| Segment | half edge | half edge | half edge | half edge | half edge |

Experiment 2, the double window, the span and `RescaleMap`, part 1 of 2.

| Change | `DW_noAbort` | `DW_noBudget` | `DW_noSpan` | `LIBA_C1` | `LIBA_RS_C1` |
|---|---|---|---|---|---|
| Experiment | 2 | 2 | 2 | 2 | 2 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | free, NFR factors | free, NFR factors | free, NFR factors | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 5 | 5 | 5 | 5 | 5 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3 | 3 | off | 3 | 3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 300 | off | 300 | 300 | 300 |
| Abort on queue | no | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | yes |
| NFR active (kfs) | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – |
| Map starts at | fold | fold | fold | fold | fold |
| Take-off accumulation and coarse fit | no | no | no | no | no |
| Before the fold | no | no | no | no | no |
| Scale blend weight $w$ | off | off | off | off | off |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | off | off | off | off | off |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 |
| Keyframe spacing before the fold | no | no | no | no | no |
| Pose noise of the fit | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – |
| Rows | no | no | no | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |
| Segment | half edge | half edge | half edge | half edge | half edge |

Experiment 2, the double window, the span and `RescaleMap`, part 2 of 2.

| Change | `LIBA_RS` | `LIBA_S1` | `LIBA_S2` | `LIBA_S5` |
|---|---|---|---|---|
| Experiment | 2 | 2 | 2 | 2 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 |
| Match neighbours | 5 | 5 | 5 | 5 |
| ORB corners | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3 | 1 | 2 | 5 |
| Inertial window (kfs) | 10 | all | all | all |
| Landmark budget | 300 | 300 | 300 | 300 |
| Abort on queue | yes | yes | yes | yes |
| `RescaleMap` | yes | no | no | no |
| NFR active (kfs) | – | – | – | – |
| NFR active scale and tilt | – | – | – | – |
| Map starts at | fold | fold | fold | fold |
| Take-off accumulation and coarse fit | no | no | no | no |
| Before the fold | no | no | no | no |
| Scale blend weight $w$ | off | off | off | off |
| Take-off keyframes archived at the fold | no | no | no | no |
| Active window (s) | off | off | off | off |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no |
| Map capacity (kfs) | 40 | 40 | 40 | 40 |
| Keyframe spacing before the fold | no | no | no | no |
| Pose noise of the fit | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – |
| Rows | no | no | no | no |
| $\mathbf{T}_{mw}$ | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 |
| Segment | half edge | half edge | half edge | half edge |

Experiment 3, the landmark budget, the inertial window and the bounded NFR mapper.

| Change | `ARBA_C1` | `LIBA_C1_I5` | `LIBA_C1_L150` | `LIBA_C1_L600` | `LIBA_C1_S2` | `LIBA_C1b` | `NFR_N_S3_C1` | `NFR_N_S3` |
|---|---|---|---|---|---|---|---|---|
| Experiment | 3 | 3 | 3 | 3 | 3 | 3, repeats `LIBA_C1` | 3 | 3 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | NFR | NFR |
| Outer keyframes | adaptive, $\delta$ = 0.25 px | fixed | fixed | fixed | fixed | fixed | – | – |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | every window keyframe | every window keyframe |
| Span (s) | 3 | 3 | 3 | 3 | 2 | 3 | 3 | 3 |
| Inertial window (kfs) | 10 | 5 | 10 | 10 | all | 10 | – | – |
| Landmark budget | 300 | 300 | 150 | 600 | 300 | 300 | – | – |
| Abort on queue | yes | yes | yes | yes | yes | yes | – | – |
| `RescaleMap` | no | no | no | no | no | no | – | – |
| NFR active (kfs) | – | – | – | – | – | – | all | all |
| NFR active scale and tilt | – | – | – | – | – | – | no | no |
| Map starts at | fold | fold | fold | fold | fold | fold | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no | no | no | no |
| Before the fold | no | no | no | no | no | no | – | – |
| Scale blend weight $w$ | off | off | off | off | off | off | – | – |
| Take-off keyframes archived at the fold | no | no | no | no | no | no | no | no |
| Active window (s) | off | off | off | off | off | off | – | – |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 | 100 | – | – |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no | no | – | – |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 | 40 | 30 | 30 |
| Keyframe spacing before the fold | no | no | no | no | no | no | – | – |
| Pose noise of the fit | – | – | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes | yes | no |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge | half edge | half edge |

Experiment 4, the finalist and its span.

| Change | `FINAL_S2` | `FINAL_S4` | `FINAL_S5` | `FINAL` | `NFR_N_S3b` |
|---|---|---|---|---|---|
| Experiment | 4 | 4 | 4 | 4 | 4, repeats `NFR_N_S3` |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | NFR |
| Outer keyframes | fixed | fixed | fixed | fixed | – |
| BoW candidates | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 5 | 5 | 5 | 5 | 5 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | every window keyframe |
| Span (s) | 2 | 4 | 5 | 3 | 3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | – |
| Landmark budget | 150 | 150 | 150 | 150 | – |
| Abort on queue | yes | yes | yes | yes | – |
| `RescaleMap` | no | no | no | no | – |
| NFR active (kfs) | – | – | – | – | all |
| NFR active scale and tilt | – | – | – | – | no |
| Map starts at | fold | fold | fold | fold | release |
| Take-off accumulation and coarse fit | no | no | no | no | no |
| Before the fold | no | no | no | no | – |
| Scale blend weight $w$ | off | off | off | off | – |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | off | off | off | off | – |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | – |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | – |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 30 |
| Keyframe spacing before the fold | no | no | no | no | – |
| Pose noise of the fit | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – |
| Rows | yes | yes | yes | yes | no |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |
| Segment | half edge | half edge | half edge | half edge | half edge |

Experiment 5, the VI mapper on the long segments.

| Change | `E5_VI_INIT_BIG` | `E5_VI_INIT_TMW` | `E5_VI_INIT` | `E5_VI_TMW` | `E5_VI` |
|---|---|---|---|---|---|
| Experiment | 5 | 5 | 5 | 5 | 5 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3 | 3 | 3 | 3 | 3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 150 | 150 | 150 | 150 | 150 |
| Abort on queue | yes | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | no |
| NFR active (kfs) | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – |
| Map starts at | first keyframe | first keyframe | first keyframe | fold | fold |
| Take-off accumulation and coarse fit | yes | yes | yes | no | no |
| Before the fold | no | no | no | no | no |
| Scale blend weight $w$ | off | off | off | off | off |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | off | off | off | off | off |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no |
| Map capacity (kfs) | 40 | 40 | 40 | 40 | 40 |
| Keyframe spacing before the fold | no | no | no | no | no |
| Pose noise of the fit | 0.02 m, 0.2° | 0.02 m, 0.2° | 0.02 m, 0.2° | – | – |
| Take-off adjustment (landmarks, iterations) | 1000, 10 | 300, 3 | 300, 3 | – | – |
| Rows | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | gate, 0.5 m, 5 m | off | gate, 0.5 m, 5 m | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |
| Segment | long | long | long | long | long |

Experiment 5, the NFR mapper and its active window on the long segments.

| Change | `E5_NFR_ACT_ROWS` | `E5_NFR_ACT_SIM3_ROWS` | `E5_NFR_ACT_SIM3` | `E5_NFR_ACT` | `E5_NFR_ROWS` | `E5_NFR_TMW` | `E5_NFR` |
|---|---|---|---|---|---|---|---|
| Experiment | 5 | 5 | 5 | 5 | 5 | 5 | 5 |
| Mapper | NFR | NFR | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – | – | – |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | every window keyframe | every window keyframe | every window keyframe | every window keyframe | every window keyframe | every window keyframe | every window keyframe |
| Span (s) | 6 | 6 | 6 | 6 | 3 | 3 | 3 |
| Inertial window (kfs) | – | – | – | – | – | – | – |
| Landmark budget | – | – | – | – | – | – | – |
| Abort on queue | – | – | – | – | – | – | – |
| `RescaleMap` | – | – | – | – | – | – | – |
| NFR active (kfs) | 10 | 10 | 10 | 10 | all | all | all |
| NFR active scale and tilt | no | yes | yes | no | no | no | no |
| Map starts at | release | release | release | release | release | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no | no | no |
| Before the fold | – | – | – | – | – | – | – |
| Scale blend weight $w$ | – | – | – | – | – | – | – |
| Take-off keyframes archived at the fold | no | no | no | no | no | no | no |
| Active window (s) | – | – | – | – | – | – | – |
| Link into the window, covariance scale | – | – | – | – | – | – | – |
| Adjustment at the fold (landmarks, iterations) | – | – | – | – | – | – | – |
| Map capacity (kfs) | 60 | 60 | 60 | 60 | 30 | 30 | 30 |
| Keyframe spacing before the fold | – | – | – | – | – | – | – |
| Pose noise of the fit | – | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – | – |
| Rows | yes | yes | no | no | yes | no | no |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | gate, 0.5 m, 5 m | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Segment | long | long | long | long | long | long | long |

Experiment 5, the NFR mapper's take-off accumulation on the long segments.

| Change | `E5_NFR_ACT_INIT_ROWS` | `E5_NFR_ACT_INIT_TMW` | `E5_NFR_ACT_INIT` | `E5_NFR_INIT_ROWS` | `E5_NFR_INIT` |
|---|---|---|---|---|---|
| Experiment | 5 | 5 | 5 | 5 | 5 |
| Mapper | NFR | NFR | NFR | NFR | NFR |
| Outer keyframes | – | – | – | – | – |
| BoW candidates | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | every window keyframe | every window keyframe | every window keyframe | every window keyframe | every window keyframe |
| Span (s) | 6 | 6 | 6 | 3 | 3 |
| Inertial window (kfs) | – | – | – | – | – |
| Landmark budget | – | – | – | – | – |
| Abort on queue | – | – | – | – | – |
| `RescaleMap` | – | – | – | – | – |
| NFR active (kfs) | 10 | 10 | 10 | all | all |
| NFR active scale and tilt | no | no | no | no | no |
| Map starts at | first keyframe | first keyframe | first keyframe | first keyframe | first keyframe |
| Take-off accumulation and coarse fit | yes | yes | yes | yes | yes |
| Before the fold | – | – | – | – | – |
| Scale blend weight $w$ | – | – | – | – | – |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | – | – | – | – | – |
| Link into the window, covariance scale | – | – | – | – | – |
| Adjustment at the fold (landmarks, iterations) | – | – | – | – | – |
| Map capacity (kfs) | 60 | 60 | 60 | 30 | 30 |
| Keyframe spacing before the fold | – | – | – | – | – |
| Pose noise of the fit | 0.02 m, 0.2° | 0.02 m, 0.2° | 0.02 m, 0.2° | 0.02 m, 0.2° | 0.02 m, 0.2° |
| Take-off adjustment (landmarks, iterations) | NFR, twice its iterations | NFR, twice its iterations | NFR, twice its iterations | NFR, twice its iterations | NFR, twice its iterations |
| Rows | yes | no | no | yes | no |
| $\mathbf{T}_{mw}$ | off | gate, 0.5 m, 5 m | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |
| Segment | long | long | long | long | long |

Experiment 5, the smoke replays of the coarse fit on `t115`.

| Change | `FINAL10` | `NFR10` | `NFR_INITP` | `NFR_INIT` | `VI_INITP` | `VI_INIT` |
|---|---|---|---|---|---|---|
| Experiment | 5, smoke | 5, smoke | 5, smoke | 5, smoke | 5, smoke | 5, smoke |
| Mapper | VI, LIBA | NFR | NFR | NFR | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | – | – | – | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | 0.3 | every window keyframe | every window keyframe | every window keyframe | 0.3 | 0.3 |
| Span (s) | 3 | 3 | 3 | 3 | 3 | 3 |
| Inertial window (kfs) | 10 | – | – | – | 10 | 10 |
| Landmark budget | 150 | – | – | – | 150 | 150 |
| Abort on queue | yes | – | – | – | yes | yes |
| `RescaleMap` | no | – | – | – | no | no |
| NFR active (kfs) | – | all | all | all | – | – |
| NFR active scale and tilt | – | no | no | no | – | – |
| Map starts at | fold | release | first keyframe | first keyframe | first keyframe | first keyframe |
| Take-off accumulation and coarse fit | no | no | yes | yes | yes | yes |
| Before the fold | no | – | – | – | no | no |
| Scale blend weight $w$ | off | – | – | – | off | off |
| Take-off keyframes archived at the fold | no | no | no | no | no | no |
| Active window (s) | off | – | – | – | off | off |
| Link into the window, covariance scale | 100 | – | – | – | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | – | – | – | no | no |
| Map capacity (kfs) | 40 | 30 | 30 | 30 | 40 | 40 |
| Keyframe spacing before the fold | no | – | – | – | no | no |
| Pose noise of the fit | – | – | 0.02 m, 0.2° | none | 0.02 m, 0.2° | none |
| Take-off adjustment (landmarks, iterations) | – | – | NFR, twice its iterations | NFR, twice its iterations | 1000, 10 | 1000, 10 |
| Rows | yes | no | no | no | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 |
| Segment | long | long | half edge | long | half edge | long |

Experiment 6, the constant window at three core speeds.

| Change | `E6_NFRA_S12` | `E6_NFRA_S6` | `E6_NFR_S3` | `E6_VI_S12` | `E6_VI_S3` | `E6_VI_S6` |
|---|---|---|---|---|---|---|
| Experiment | 6 | 6 | 6 | 6 | 6 | 6 |
| Mapper | NFR | NFR | NFR | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | – | – | – | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 |
| Keyframe spacing (s) | every window keyframe | every window keyframe | every window keyframe | 0.3 | 0.3 | 0.3 |
| Span (s) | 12 | 6 | 3 | 12 | 3 | 6 |
| Inertial window (kfs) | – | – | – | 10 | 10 | 10 |
| Landmark budget | – | – | – | 150 | 150 | 150 |
| Abort on queue | – | – | – | yes | yes | yes |
| `RescaleMap` | – | – | – | no | no | no |
| NFR active (kfs) | 10 | 10 | all | – | – | – |
| NFR active scale and tilt | no | no | no | – | – | – |
| Map starts at | release | release | release | fold | fold | fold |
| Take-off accumulation and coarse fit | no | no | no | no | no | no |
| Before the fold | – | – | – | no | no | no |
| Scale blend weight $w$ | – | – | – | off | off | off |
| Take-off keyframes archived at the fold | no | no | no | no | no | no |
| Active window (s) | – | – | – | off | off | off |
| Link into the window, covariance scale | – | – | – | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | – | – | – | no | no | no |
| Map capacity (kfs) | 80 | 80 | 30 | 80 | 80 | 80 |
| Keyframe spacing before the fold | – | – | – | no | no | no |
| Pose noise of the fit | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge |

Experiment 7, the front end budget at three core speeds.

| Change | `E7_NFR_N5P600` | `E7_VI_N3P400I08` | `E7_VI_N5P600I05` | `E7_VI_N5P600` | `E7_VI_P600` |
|---|---|---|---|---|---|
| Experiment | 7 | 7 | 7 | 7 | 7 |
| Mapper | NFR | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | – | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 5 | 3 | 5 | 5 | 10 |
| ORB corners | 600 | 400 | 600 | 600 | 600 |
| Keyframe spacing (s) | every window keyframe | 0.8 | 0.5 | 0.3 | 0.3 |
| Span (s) | 3 | 6 | 4 | 3 | 3 |
| Inertial window (kfs) | – | 6 | 10 | 10 | 10 |
| Landmark budget | – | 150 | 150 | 150 | 150 |
| Abort on queue | – | yes | yes | yes | yes |
| `RescaleMap` | – | no | no | no | no |
| NFR active (kfs) | all | – | – | – | – |
| NFR active scale and tilt | no | – | – | – | – |
| Map starts at | release | fold | fold | fold | fold |
| Take-off accumulation and coarse fit | no | no | no | no | no |
| Before the fold | – | no | no | no | no |
| Scale blend weight $w$ | – | off | off | off | off |
| Take-off keyframes archived at the fold | no | no | no | no | no |
| Active window (s) | – | off | off | off | off |
| Link into the window, covariance scale | – | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | – | no | no | no | no |
| Map capacity (kfs) | 30 | 80 | 80 | 80 | 80 |
| Keyframe spacing before the fold | – | no | no | no | no |
| Pose noise of the fit | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 | 1, 4.3, 10 |
| Segment | half edge | half edge | half edge | half edge | half edge |

Experiment 8, the VI mapper's take-off keyframes.

| Change | `E8_VI_DROPARCH` | `E8_VI_DROP` | `E8_VI_FOL` | `E8_VI_FUSE05` | `E8_VI_FUSE1` | `E8_VI_HOLDALL` | `E8_VI_HOLD` | `E8_VI_OWN` |
|---|---|---|---|---|---|---|---|---|
| Experiment | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 8 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 600 | 600 | 600 | 600 | 600 | 600 | 600 | 600 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 150 | 150 | 150 | 150 | 150 | 150 | 150 | 150 |
| Abort on queue | yes | yes | yes | yes | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | no | no | no | no |
| NFR active (kfs) | – | – | – | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – | – | – | – |
| Map starts at | fold | fold | release | release | release | release | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no | no | no | no |
| Before the fold | no | no | no | no | no | no adjustment, no culling | no adjustment | no |
| Scale blend weight $w$ | off | off | off | 0.5 | 1 | off | off | 0 |
| Take-off keyframes archived at the fold | yes | no | no | no | no | no | no | no |
| Active window (s) | off | off | off | off | off | off | off | off |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no | no | no | no |
| Map capacity (kfs) | 80 | 80 | 80 | 80 | 80 | 80 | 80 | 80 |
| Keyframe spacing before the fold | no | no | no | no | no | no | no | no |
| Pose noise of the fit | – | – | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge | half edge | half edge |

Experiment 8, the NFR mapper's take-off keyframes.

| Change | `E8_NFR_DROP` | `E8_NFR_REL` |
|---|---|---|
| Experiment | 8 | 8 |
| Mapper | NFR | NFR |
| Outer keyframes | – | – |
| BoW candidates | 0 | 0 |
| Match neighbours | 10 | 10 |
| ORB corners | 600 | 600 |
| Keyframe spacing (s) | every window keyframe | every window keyframe |
| Span (s) | 3 | 3 |
| Inertial window (kfs) | – | – |
| Landmark budget | – | – |
| Abort on queue | – | – |
| `RescaleMap` | – | – |
| NFR active (kfs) | all | all |
| NFR active scale and tilt | no | no |
| Map starts at | fold | release |
| Take-off accumulation and coarse fit | no | no |
| Before the fold | – | – |
| Scale blend weight $w$ | – | – |
| Take-off keyframes archived at the fold | no | no |
| Active window (s) | – | – |
| Link into the window, covariance scale | – | – |
| Adjustment at the fold (landmarks, iterations) | – | – |
| Map capacity (kfs) | 30 | 30 |
| Keyframe spacing before the fold | – | – |
| Pose noise of the fit | – | – |
| Take-off adjustment (landmarks, iterations) | – | – |
| Rows | yes | yes |
| $\mathbf{T}_{mw}$ | off | off |
| Core slowdown $k$ | 1, 4.3 | 1, 4.3 |
| Segment | half edge | half edge |

Experiment 9, the active window and the covisible constant history.

| Change | `E9_A3_H0` | `E9_A3_H12` | `E9_A3_H3` | `E9_A3_H6_IN1` | `E9_A3_H6_L300` | `E9_A3_H6_N20` | `E9_A3_H6` | `E9_BASE` |
|---|---|---|---|---|---|---|---|---|
| Experiment | 9 | 9 | 9 | 9 | 9 | 9 | 9 | 9 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 20 | 10 | 10 |
| ORB corners | 600 | 600 | 600 | 600 | 600 | 600 | 600 | 600 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3.3 | 15 | 6 | 9 | 9 | 9 | 9 | 3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 150 | 150 | 150 | 150 | 300 | 150 | 150 | 150 |
| Abort on queue | yes | yes | yes | yes | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | no | no | no | no |
| NFR active (kfs) | – | – | – | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – | – | – | – |
| Map starts at | fold | fold | fold | fold | fold | fold | fold | fold |
| Take-off accumulation and coarse fit | no | no | no | no | no | no | no | no |
| Before the fold | no | no | no | no | no | no | no | no |
| Scale blend weight $w$ | off | off | off | off | off | off | off | off |
| Take-off keyframes archived at the fold | yes | yes | yes | yes | yes | yes | yes | yes |
| Active window (s) | 3 | 3 | 3 | 3 | 3 | 3 | 3 | off |
| Link into the window, covariance scale | 100 | 100 | 100 | 1 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no | no | no | no |
| Map capacity (kfs) | 80 | 80 | 80 | 80 | 80 | 80 | 80 | 80 |
| Keyframe spacing before the fold | no | no | no | no | no | no | no | no |
| Pose noise of the fit | – | – | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge | half edge | half edge |

Experiment 10, the take-off keyframes on the 3 s active window, part 1 of 2.

| Change | `E10_DROPARCH` | `E10_FOLDBA_BIG` | `E10_FOLDBA` | `E10_HOLD_SP` | `E10_HOLD` | `E10_W025` |
|---|---|---|---|---|---|---|
| Experiment | 10 | 10 | 10 | 10 | 10 | 10 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 600 | 600 | 600 | 600 | 600 | 600 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3.3 | 3.3 | 3.3 | 3.3 | 3.3 | 3.3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 150 | 150 | 150 | 150 | 150 | 150 |
| Abort on queue | yes | yes | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | no | no |
| NFR active (kfs) | – | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – | – |
| Map starts at | fold | release | release | release | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no | no |
| Before the fold | no | no adjustment, no culling | no adjustment, no culling | no adjustment | no adjustment | no |
| Scale blend weight $w$ | off | off | off | off | off | 0.25 |
| Take-off keyframes archived at the fold | yes | no | no | no | no | no |
| Active window (s) | 3 | 3 | 3 | 3 | 3 | 3 |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | 600, 10 | 300, 4 | no | no | no |
| Map capacity (kfs) | 80 | 80 | 80 | 80 | 80 | 80 |
| Keyframe spacing before the fold | no | no | no | yes | no | no |
| Pose noise of the fit | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge |

Experiment 10, the take-off keyframes on the 3 s active window, part 2 of 2.

| Change | `E10_W05_SP` | `E10_W05` | `E10_W075` | `E10_W0_SP` | `E10_W0` | `E10_W1` |
|---|---|---|---|---|---|---|
| Experiment | 10 | 10 | 10 | 10 | 10 | 10 |
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| Outer keyframes | fixed | fixed | fixed | fixed | fixed | fixed |
| BoW candidates | 0 | 0 | 0 | 0 | 0 | 0 |
| Match neighbours | 10 | 10 | 10 | 10 | 10 | 10 |
| ORB corners | 600 | 600 | 600 | 600 | 600 | 600 |
| Keyframe spacing (s) | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 | 0.3 |
| Span (s) | 3.3 | 3.3 | 3.3 | 3.3 | 3.3 | 3.3 |
| Inertial window (kfs) | 10 | 10 | 10 | 10 | 10 | 10 |
| Landmark budget | 150 | 150 | 150 | 150 | 150 | 150 |
| Abort on queue | yes | yes | yes | yes | yes | yes |
| `RescaleMap` | no | no | no | no | no | no |
| NFR active (kfs) | – | – | – | – | – | – |
| NFR active scale and tilt | – | – | – | – | – | – |
| Map starts at | release | release | release | release | release | release |
| Take-off accumulation and coarse fit | no | no | no | no | no | no |
| Before the fold | no | no | no | no | no | no |
| Scale blend weight $w$ | 0.5 | 0.5 | 0.75 | 0 | 0 | 1 |
| Take-off keyframes archived at the fold | no | no | no | no | no | no |
| Active window (s) | 3 | 3 | 3 | 3 | 3 | 3 |
| Link into the window, covariance scale | 100 | 100 | 100 | 100 | 100 | 100 |
| Adjustment at the fold (landmarks, iterations) | no | no | no | no | no | no |
| Map capacity (kfs) | 80 | 80 | 80 | 80 | 80 | 80 |
| Keyframe spacing before the fold | yes | no | no | yes | no | no |
| Pose noise of the fit | – | – | – | – | – | – |
| Take-off adjustment (landmarks, iterations) | – | – | – | – | – | – |
| Rows | yes | yes | yes | yes | yes | yes |
| $\mathbf{T}_{mw}$ | off | off | off | off | off | off |
| Core slowdown $k$ | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 | 1, 4.3 |
| Segment | half edge | half edge | half edge | half edge | half edge | half edge |

### A.5 Seventh ablation, experiment 11 (2026-11-28)

Experiment 11 ran on the build and flights of §32.1, every identifier with the final change set of §31 and `data/sitl_config_vo.json` (`/ws/scratch/vislam_rt/final/cfg/VI.json`), `VI_T0.json` setting `vio_global_map_drift_pos_std` to 0 and `VI_T0_NR.json` also `vio_local_map_pos_std`. Each row is one mechanism of `LocalMapperVI`, switched by the `ABL7_*` variable `/ws/scratch/vislam_rt/abl7/a5.py` decodes, and a cell holds the setting the experiment ran with. The output transform ran with the gate of 0.5 m and 5 m wherever it is on, the anchors are segments of at least three culled keyframes whose acceleration from their velocities exceeds 1 m/s², at most three segments of six keyframes, bridged at 0.1 m plus 1 % of the distance and 0.5°, the scale refinements are accepted below a posterior $\sigma$ of 0.02 and clamped to 3 % and 0.5° per cycle, and the scale prior acts while the active keyframes' mean acceleration is below 0.7 m/s², and the NFR factors are those of every marginalisation packet whose two keyframes the map holds.

Experiment 11, the seven architectures with the output transform.

| Change | `E11_BASE` | `E11_GA_T1` | `E11_AR_T1` | `E11_AS_T1` | `E11_AST_T1` | `E11_AL_T1` | `E11_ALT_T1` | `E11_SP_T1` | `E11_MG_T1` | `E11_MGGA_T1` | `E11_NF_T1` | `E11_MGNF_T1` | `E11_NFRM_T1` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | NFR |
| $\mathbf{T}_{mw}$ on the outputs | on | on | on | on | on | on | on | on | on | on | on | on | on |
| Gate of the rows | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate |
| Rows | yes | yes | yes | yes | yes | yes | yes | yes | yes | yes | yes | yes | yes |
| Gauge aligned to the window | no | yes | no | no | no | no | no | no | no | yes | no | no | no |
| Recovered NFR factors in the adjustment | no | no | no | no | no | no | no | no | no | no | yes | yes | no |
| Excited anchors | – | – | free | free | free | free | free | – | – | – | – | – | – |
| Anchor selection | – | – | newest | newest | newest | newest | newest | – | – | – | – | – | – |
| Scale refinement over | – | – | – | anchors and map | anchors and map | map | map | – | – | – | – | – | – |
| Gravity tilt refined | – | – | – | – | yes | – | yes | – | – | – | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – | – | – | 0.02 | – | – | – | – | – |
| Culled keyframes marginalised | no | no | no | no | no | no | no | no | yes | yes | no | yes | no |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |

Experiment 11, the seven architectures without it.

| Change | `E11_T0` | `E11_GA_T0` | `E11_AR_T0` | `E11_AS_T0` | `E11_AST_T0` | `E11_AL_T0` | `E11_ALT_T0` | `E11_SP_T0` | `E11_MG_T0` | `E11_NFRM_T0` |
|---|---|---|---|---|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | NFR |
| $\mathbf{T}_{mw}$ on the outputs | off | off | off | off | off | off | off | off | off | off |
| Gate of the rows | none | none | none | none | none | none | none | none | none | none |
| Rows | yes | yes | yes | yes | yes | yes | yes | yes | yes | yes |
| Gauge aligned to the window | no | yes | no | no | no | no | no | no | no | no |
| Recovered NFR factors in the adjustment | no | no | no | no | no | no | no | no | no | no |
| Excited anchors | – | – | free | free | free | free | free | – | – | – |
| Anchor selection | – | – | newest | newest | newest | newest | newest | – | – | – |
| Scale refinement over | – | – | – | anchors and map | anchors and map | map | map | – | – | – |
| Gravity tilt refined | – | – | – | – | yes | – | yes | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – | – | – | 0.02 | – | – |
| Culled keyframes marginalised | no | no | no | no | no | no | no | no | yes | no |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |

Experiment 11, the candidates of the literature survey.

| Change | `E11_AF_T0` | `E11_AI_T0` | `E11_GSR_T0` | `E11_GSRE_T0` | `E11_MGS_T0` | `E11_GASP_T0` |
|---|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| $\mathbf{T}_{mw}$ on the outputs | off | off | off | off | off | off |
| Gate of the rows | none | none | none | none | none | none |
| Rows | yes | yes | yes | yes | yes | yes |
| Gauge aligned to the window | no | no | no | no | no | yes |
| Recovered NFR factors in the adjustment | no | no | no | no | no | no |
| Excited anchors | fixed | free | – | – | – | – |
| Anchor selection | newest | energy | – | – | – | – |
| Scale refinement over | – | – | 60 s history and map | excited 60 s history and map | map | – |
| Gravity tilt refined | – | – | yes | yes | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – | 0.02 |
| Culled keyframes marginalised | no | no | no | no | yes | no |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 |

Experiment 11, the row gate and the combinations.

| Change | `E11_T0_NR` | `E11_T0_RG1` | `E11_T0_RG5` | `E11_MG_RG1` | `E11_GA_RG1` | `E11_MGGA_T0` | `E11_MGGA_RG1` | `E11_MGGA_RG5` | `E11_MGGA_T1` | `E11_MGGA_NR` |
|---|---|---|---|---|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| $\mathbf{T}_{mw}$ on the outputs | off | off | off | off | off | off | off | off | on | off |
| Gate of the rows | none | rows, 1 m | rows, 5 m | rows, 1 m | rows, 1 m | none | rows, 1 m | rows, 5 m | $\mathbf{T}_{mw}$ gate | none |
| Rows | no | yes | yes | yes | yes | yes | yes | yes | yes | no |
| Gauge aligned to the window | no | no | no | no | yes | yes | yes | yes | yes | yes |
| Recovered NFR factors in the adjustment | no | no | no | no | no | no | no | no | no | no |
| Excited anchors | – | – | – | – | – | – | – | – | – | – |
| Anchor selection | – | – | – | – | – | – | – | – | – | – |
| Scale refinement over | – | – | – | – | – | – | – | – | – | – |
| Gravity tilt refined | – | – | – | – | – | – | – | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – | – | – | – | – | – |
| Culled keyframes marginalised | no | no | no | yes | no | yes | yes | yes | yes | yes |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |

Experiment 11, the recovered NFR factors in place of the gauge.

| Change | `E11_NF_T1` | `E11_MGNF_T1` | `E11_NF_NR` | `E11_MGNF_NR` | `E11_MGNFGA_NR` |
|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| $\mathbf{T}_{mw}$ on the outputs | on | on | off | off | off |
| Gate of the rows | $\mathbf{T}_{mw}$ gate | $\mathbf{T}_{mw}$ gate | none | none | none |
| Rows | yes | yes | no | no | no |
| Gauge aligned to the window | no | no | no | no | yes |
| Recovered NFR factors in the adjustment | yes | yes | yes | yes | yes |
| Excited anchors | – | – | – | – | – |
| Anchor selection | – | – | – | – | – |
| Scale refinement over | – | – | – | – | – |
| Gravity tilt refined | – | – | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – |
| Culled keyframes marginalised | no | yes | no | yes | yes |
| Core slowdown $k$ | 1 | 1 | 1 | 1 | 1 |

Experiment 11, the NFR mapper fallback.

| Change | `E11_NFRM_T1` | `E11_NFRM_T0` | `E11_NFRM_RG5` | `E11_NFRM_NR` |
|---|---|---|---|---|
| Mapper | NFR | NFR | NFR | NFR |
| $\mathbf{T}_{mw}$ on the outputs | on | off | off | off |
| Gate of the rows | $\mathbf{T}_{mw}$ gate | none | rows, 5 m | none |
| Rows | yes | yes | yes | no |
| Gauge aligned to the window | no | no | no | no |
| Recovered NFR factors in the adjustment | no | no | no | no |
| Excited anchors | – | – | – | – |
| Anchor selection | – | – | – | – |
| Scale refinement over | – | – | – | – |
| Gravity tilt refined | – | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – |
| Culled keyframes marginalised | no | no | no | no |
| Core slowdown $k$ | 1 | 1 | 1 | 1 |

Experiment 11, the edge core.

| Change | `E11_BASE_K43` | `E11_MG_RG1_K43` | `E11_MGGA_RG1_K43` | `E11_MGGA_RG5_K43` | `E11_MGGA_NR_K43` | `E11_MGNF_NR_K43` | `E11_MGNFGA_NR_K43` |
|---|---|---|---|---|---|---|---|
| Mapper | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA | VI, LIBA |
| $\mathbf{T}_{mw}$ on the outputs | on | off | off | off | off | off | off |
| Gate of the rows | $\mathbf{T}_{mw}$ gate | rows, 1 m | rows, 1 m | rows, 5 m | none | none | none |
| Rows | yes | yes | yes | yes | no | no | no |
| Gauge aligned to the window | no | no | yes | yes | yes | no | yes |
| Recovered NFR factors in the adjustment | no | no | no | no | no | yes | yes |
| Excited anchors | – | – | – | – | – | – | – |
| Anchor selection | – | – | – | – | – | – | – |
| Scale refinement over | – | – | – | – | – | – | – |
| Gravity tilt refined | – | – | – | – | – | – | – |
| Low excitation scale prior $\sigma$ | – | – | – | – | – | – | – |
| Culled keyframes marginalised | no | yes | yes | yes | yes | yes | yes |
| Core slowdown $k$ | 4.3 | 4.3 | 4.3 | 4.3 | 4.3 | 4.3 | 4.3 |
