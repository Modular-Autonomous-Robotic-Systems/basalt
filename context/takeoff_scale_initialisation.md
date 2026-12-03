# Take-off Scale and Gravity Initialisation, a Cross-Run Investigation (2026-11-24)

This file records an investigation of the initial take-off period of the SITL missions, the stationary period, the vertical climb, the spiral climb, the flight and the landing, and of how the gravity and scale period, the coarse initialisation, the delayed marginalisation, the visual inertial local mapper and the drift transform $\mathbf{T}_{mw}$ shape the metric scale and the gravity direction of the estimate. It answers five questions posed on 2026-11-24, which are restated at the start of §6 to §10, and it closes with a survey of the initialisation and scale stabilisation mechanisms of VINS-Mono, ORB-SLAM3, DM-VIO and VI-DSO measured against Basalt's pipeline. Every number comes from `/ws/logs/slam` unless a source is cited. The scripts that produced them are described in §2 and were kept outside the repository.

The file builds on, and does not repeat, `dynamic_marginalisation.md` §14 to §16 (scale loss across take-offs, the visual only coarse phase and the stationary warm start), `takeoff_bias_divergence.md` (the tilt and accelerometer bias trade), `stationary_detection.md` (the start latch on a rocking vehicle) and §10 of `../plans/vio_abs_pose_fix.md` (the mapper's own metric world, the closed form scale step, the earlier gate and the time based fold).

## 1. Scope and data

184 log directories existed on 2026-11-24, of which 162 had ground truth and a detectable take-off and 141 lasted longer than 20 s. Many are replays of one bag under configuration sweeps (70 replays of `telemetry_72` on 2026-11-21, `sweeps/coarse_scale_var_telemetry72` and `sweeps/coarse_scale_var_fine_telemetry72`), so every statistic below is given both over all runs and over one run per distinct flight, the flight being identified by its ceiling and its true vertical speed at 0 s and 2 s after take-off. 56 distinct flights carried the coarse phase.

The runs fall into four code versions, identified from `config.json`.

| Label | Identification | Meaning |
|---|---|---|
| `Z_old` | before 2026-11-14 | the period before delayed marginalisation |
| `A_master` | no `local_mapper_type` key, 2026-11-14 to 2026-11-21 | the committed master branch, NFR mapper carried through the correction log, rows open at the first delayed install, settle based fold, no $\mathbf{T}_{mw}$ |
| `B_VI_pre10` | `local_mapper_type` VI with the `vio_gs_dm_fold_settle_*` keys | the visual inertial mapper following the estimator's corrections, before §10 of `../plans/vio_abs_pose_fix.md` |
| `C_VI_post10` | `local_mapper_type` VI without the fold keys | the working tree, the mapper's own world, rows from the first coarse release, the 5 s fold |

The `C_VI_post10` runs are `2026-11-24_18-15-31`, `2026-11-24_18-26-10` and `2026-11-24_23-01-56`. The last was still being written while it was analysed, up to about 74 s after take-off.

## 2. Method

1. Take-off time $T_0$ is the first ground truth sample 0.5 m above the start, lift-off the first sample 0.05 m above it. Every time below is relative to $T_0$ unless stated.
2. The scale ratio $R[a, b]$ is the net displacement of the output position of `gt_eval.csv` over $[T_0 + a, T_0 + b]$ divided by that of ground truth. A ratio of path lengths was tried first and discarded, because the output jitters after the fold, which inflated the path ratio of `18-26-10` over $[17, 20]$ to 2.16 against a displacement ratio of 0.33.
3. The `sim3` scale and the RMS error over $[T_0 - 1, T_0 + 30]$ come from an Umeyama fit of the output positions to ground truth.
4. The tilt error is the angle between $\mathbf{R}^\top \mathbf{e}_z$ of the estimate and of ground truth, from the quaternions of `gt_eval.csv` in Eigen's $(x, y, z, w)$ order, which does not depend on yaw (`takeoff_bias_divergence.md`).
5. A run fails when $|\ln s_\text{sim3}| > 0.15$ over the first 30 s or when $R[2, 5]$ lies outside $[0.8, 1.25]$.
6. The take-off class is set by the true vertical speed 2 s after take-off, fast above 3.5 m/s, mid between 1.5 and 3.5 m/s, slow below 1.5 m/s. The slow class is the `takeoff_excitation5.plan` take-off at 0.5 m/s, the fast class the square missions climbing at 4 m/s.
7. The coarse job's statistics come from `vio_delayed_marg.csv` rows with `coarse` and `installed` both 1, the scale steps and fold from `vio_gravity_scale.csv` (`swap_event` 5 is a coarse install, 6 a delayed install, 4 the fold), the local map rows from `vio_local_map.csv`, the mapper's scale step from `map_vi_scale.csv` and its cost terms from `map_vi_opt.csv`.
8. The separating power of a scalar is reported as the area under the curve, the probability that a failed flight has a larger value than a good one, 0.5 meaning no separation.

The container had no ROS, `colcon`, `cmake`, Eigen or OpenCV headers on 2026-11-24 evening, so no replay or counterfactual run was possible and every conclusion is observational.

## 3. The take-off classes decide the outcome, the code version does not

| Version | Class | Runs | Flights | Failed runs | $R[-1, 2]$ | $R[2, 5]$ | $R[5, 10]$ | $s_\text{sim3}$ 30 s | RMS 30 s (m) | tilt at 5 s (°) | first release (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `A_master` | fast | 92 | 17 | 19 | 0.89 | 0.98 | 0.97 | 1.02 | 0.48 | 0.40 | 0.32 |
| `A_master` | mid | 22 | 9 | 16 | 0.42 | 0.49 | 0.54 | 1.10 | 5.1 | 0.80 | 0.16 |
| `A_master` | slow | 22 | 20 | 20 | 0.38 | 0.39 | 0.77 | 1.03 | 2.41 | 1.86 | 3.22 |
| `B_VI_pre10` | fast | 3 | 2 | 1 | 0.87 | 0.99 | 0.94 | 1.04 | 0.47 | 0.30 | 0.26 |
| `B_VI_pre10` | slow | 5 | 5 | 3 | 0.27 | 0.84 | 1.21 | 0.92 | 0.77 | 2.74 | 3.50 |
| `C_VI_post10` | fast | 1 | 1 | 1 | 0.82 | 1.37 | 1.00 | 0.95 | 24.1 | 6.82 | 0.46 |
| `C_VI_post10` | slow | 2 | 2 | 2 | 0.23 | 0.14 | 0.68 | 1.54 | 7.23 | 1.13 | 5.66 |

Medians per group. Over one run per flight, master failed 18 of 20 slow flights and 8 of 17 fast flights, with a median $R[2, 5]$ of 0.40 against 0.96. The master baseline that produces a correct map is therefore the fast take-off, and on the slow take-off master fails as often as the working tree. Only one slow flight in the whole store recovered its scale, `2026-11-24_15-26-11` (`B_VI_pre10`), whose window measured 0.88 of the true displacement from lift-off. This extends the finding of `dynamic_marginalisation.md` §14.1, that the flight profile separates the outcomes and the configuration does not, to the 2026-11-14 to 2026-11-24 runs.

## 4. The liftoff mechanism

### 4.1 The window under-measures the climb from lift-off

In every failed slow flight the window's vertical velocity departs from ground truth within half a second of lift-off, before any coarse result is released.

| Time after $T_0$ (s) | `15-26-11` truth, window (m/s) | `18-26-10` truth, window | `18-15-31` truth, window | `17-13-01` truth, window | `17-16-03` (fast) truth, window |
|---|---|---|---|---|---|
| 0.0 | 0.46, 0.42 | 0.49, 0.19 | 0.63, 0.25 | 0.50, 0.05 | 1.44, 1.01 |
| 0.5 | 0.39, 0.38 | 0.44, 0.10 | 0.54, 0.13 | 0.41, 0.06 | 2.04, 1.58 |
| 1.0 | 0.40, 0.39 | 0.45, 0.08 | 0.48, 0.08 | 0.43, 0.05 | 3.25, 2.44 |
| 2.0 | 0.73, 0.65 | 0.57, 0.07 | 0.91, 0.14 | 0.68, 0.11 | 4.14, 3.90 |
| 5.0 | 2.49, 2.23 | 1.80, 0.21 | 2.97, 0.38 | 2.47, 0.34 | 3.97, 3.90 |

The fast take-off also lags at lift-off, by a ratio of about 0.7, but its coarse scale is released after 0.2 to 0.3 s and the released steps correct the lag within 2 s, the cumulative scale of `17-16-03` rising through 1.47, 2.12, 2.46 and 2.85. The slow take-off cannot release, so the lag persists.

### 4.2 What the window sees at lift-off

| Run | Detected per frame on the ground | Tracked on the ground | Flow at lift-off (px) | Tracked at lift-off | Stationary frames on the ground | $R[-1, 2]$ |
|---|---|---|---|---|---|---|
| `15-26-11` (good) | 153 | 291 | 3.9 | 369 | 93 % | 0.87 |
| `18-15-31` | 43 | 118 | 13.5 | 272 | 92 % | 0.22 |
| `18-26-10` | 8 | 6 | 18.3 | 55 | 0 % | 0.29 |
| `17-13-01` | 74 | 94 | 11.3 | 110 | 1 % | 0.23 |
| `16-28-42` | 26 | 24 | 14.3 | 72 | 0 % | 0.29 |

`18-26-10` detected 6 to 8 corners per frame on the ground and tracked 3 to 8, then tracked 10 to 35 features at 18 to 19 px of flow through the first 0.2 m of climb. The spawn heading, 88° in every run with 150 detections and about 290 tracks on the ground, is a textured scene, but `18-15-31` shared that heading and saw a third of the texture, so the spawn position matters as well. Flow of 13 to 19 px at a 0.5 m/s climb against 3 to 4 px in the good run places the ground about four to five times closer to the camera, the inference of the previous session made again from new runs. Across slow flights the first triangulated depth in the first second after lift-off (`vio_triang.csv`, `depth_m_mean` weighted by `added`) was 0.43 to 0.81 m in most failures and 1.46 to 1.64 m in `15-26-11`, `13-31-17` and `16-45-58`, consistent with the depth correlation of `dynamic_marginalisation.md` §14.4.

### 4.3 The start latch closes in three frames by construction

The start latch (`src/vi_estimator/sqrt_keypoint_vio.cpp:535-541`) closes after `vio_stationary_latch_frames` = 3 non stationary frames. The SHOE stage requires `vio_stationary_min_consecutive_frames` = 2 (`:506-510`), so frame 0, whose run length is 1, is never stationary and always uses one of the three misses. Two frames of flow above `vio_stationary_flow_tol` then close the latch for the run. In `18-26-10` the flow means of frames 1 and 2 were 1.70 and 1.52 px against a tolerance of 1.5 px, the means of 3 to 8 features on a texture poor image, and the latch closed at frame 2 with the vehicle on the ground for 4 s. The same three frame closure occurred in `16-28-42` (flow 0.83 to 1.51 px at a tolerance of 0.8) and `17-13-01`. With the latch closed no frame is stationary, `mpDmResetPending` never fires and the coarse window holds the whole ground phase (`stationary_detection.md`, section of 2026-11-24). The slow flights whose latch closed at once since 2026-11-21, `17-13-01`, `00-47-23`, `16-28-42` and `18-26-10`, all had $R[-1, 2]$ between 0.23 and 0.29. The 1.5 px tolerance set on 2026-11-24 addressed rocking, not the structural first frame miss or the noise of a mean over a handful of features.

### 4.4 The coarse accelerometer bias ratchets while the scale is held

The coarse optimisation (`DelayedMargJob::Coarse`, `include/basalt/vi_estimator/delayed_marginalisation.h:474-841`) does not reset the biases to zero in the SITL configuration. In the runs analysed here, `MakeDelayedJob` set the prior of the one accelerometer bias to the newest window state's bias with a standard deviation of `vio_gs_dm_coarse_ba_prior_std` = 0.1 m/s², and likewise the gyroscope bias at 0.002 rad/s (`src/vi_estimator/sqrt_keypoint_vio.cpp:2833-2845` as of 2026-11-24). Note, 2026-11-25. Recommendation 1 of §11 was implemented as Change 9 of `../plans/stationary_warm_start.md`, which centres both priors on the last stationary state's biases, or zero, for the whole coarse phase, and sets the SITL accelerometer deviation to 0.05 m/s². The mechanism described in this section is that of every run before 2026-11-25. `solve` starts both biases at that prior's centre (`delayed_marginalisation.h:681-682`), and `InstallCoarseJob` writes the solved biases into every window state and record (`sqrt_keypoint_vio.cpp:2880-2904`), so the next job's prior is centred at the previous job's result. The comment of `Coarse`, "one gyroscope and accelerometer bias starting at zero" (`delayed_marginalisation.h:470`), holds only when both prior deviations are zero. Note, 2026-11-24. The question that prompted this section assumed the biases were reset to zero after every optimisation, which the code does not do.

The prior therefore bounds each job's change, not the total. With the prior of job $k$ centred at the result of job $k - 1$,

$$r_k = \frac{1}{\sigma_a} (\mathbf{b}_{a,k} - \hat{\mathbf{b}}_{a,k-1}),$$

each install may move the bias by about $\sigma_a$ where the inertial data ask for it, and after $K$ installs the bias may lie $K \sigma_a$ from its warm start, with no residual that remembers the warm start. ORB-SLAM3 centres its accelerometer bias prior at zero in every initialisation (`Optimizer::InertialOptimization`, `bprior.setZero()`, `../../orb_slam3/src/Optimizer.cc`, §10.2), which bounds the total.

The ratchet is visible in every slow failure. In `18-15-31` the coarse accelerometer bias went 0.014, 0.064, 0.123, 0.142, 0.189, 0.284, 0.387, 0.538, 0.900 and 1.137 m/s² between $-1.5$ s and 8 s while the scale stayed held, and in `16-45-58` (master) it went 0.022, 0.246, 0.525, 0.749, 0.817 and 0.896 m/s² while the released scale fell to 0.089. The SITL accelerometer has no bias (`GenerateNoise` false, `imu_noise_parameters.md`), so every one of these values is error.

| Scalar, per coarse flight | Failed, median | Good, median | AUC, all 148 runs | AUC, 56 flights |
|---|---|---|---|---|
| largest coarse accelerometer bias in the first 10 s (m/s²) | 0.354 | 0.171 | 0.93 | 0.79 |
| coarse accelerometer bias at the first release (m/s²) | 0.183 | 0.049 | 0.81 | 0.82 |
| median bias change per held install (m/s²) | 0.0069 | 0.0023 | 0.90 | 0.78 |
| held installs before the first release | 40 | 8 | 0.83 | 0.77 |
| time of the first release (s) | 4.52 | 0.21 | 0.79 | 0.70 |
| window displacement ratio $R[-1, 2]$ | 0.48 | 0.92 | 0.28 | 0.21 |
| ground truth acceleration RMS, 0 to 3 s (m/s²) | 1.04 | 1.74 | 0.25 | 0.32 |
| scale variance at the first release | 0.027 | 0.083 | 0.35 | 0.36 |

The failure chain the statistics support is a weak acceleration, a long held phase, a bias that ratchets through the held installs, and a release onto a wrong scale and bias pair. The scale variance at release does not separate the groups, which is the observation of the previous session that the variance measures precision and not accuracy, now across 56 flights.

### 4.5 The held installs do not themselves drag the window's velocity down

`dynamic_marginalisation.md` §16 item 17 and the previous session both described the held coarse installs as driving the window's velocity down. The window's vertical velocity was decomposed into its change on held install frames and on all other frames over the first 4 s after lift-off. In failed slow flights the summed change was a median of $+0.28$ m/s on install frames and $+0.65$ m/s on other frames against a true gain of about 0.9 m/s, and in good flights $+0.42$ and $+3.45$ m/s. The window fails to follow the climb on every frame, so the lag is produced by the window's own visual inertial solve, which trusts a near, sparse and poorly triangulated first map (§4.2), and the installs carry the lag into the bias rather than causing it. Note, 2026-11-24. This refines, and for the runs examined here does not confirm, the per frame form of §16 item 17, which was drawn from `2026-11-15_18-34-59` and `20-22-22`.

### 4.6 The scale observability argument

Along the vertical, with the window's displacement $\Delta z_\text{vis}(t)$ known up to a scale $s$, the initial velocity $v_0$ unknown and the accelerometer bias $b_z$ unknown, the inertial data constrain

$$s\,\Delta z_\text{vis}(t) = v_0 t + \frac{1}{2} (\bar{a}_z(t) - b_z) t^2,$$

where $\bar{a}_z(t) t^2 / 2$ is the double integral of the measured specific force less gravity. For a constant velocity climb $\bar{a}_z = 0$ and $\Delta z_\text{vis} = c t$, so every $s$ is matched by $v_0 = s c$ and $b_z = 0$, and the scale is unobservable. For a climb with one acceleration step, a constant $b_z$ trades against the step's amplitude over a window of a few seconds, so the scale is observable only through the change of acceleration, which the 0.5 m/s take-off barely provides (RMS 0.8 to 1.0 m/s² over 3 s against 1.7 to 1.9 m/s² in the fast class). This is the confound of `takeoff_bias_divergence.md` restated for the coarse problem. It is why the bias prior's centre, not its width, decides where a slow take-off's released scale lands.

### 4.7 Release instability in a fast take-off, `2026-11-24_23-01-56`

The newest run took off fast with healthy tracking (at least 262 tracks), released its scale at 0.46 s, and still failed, with a tilt error of 9.4° at 3 s and an RMS error of 23 m over 30 s. Its coarse jobs, against those of the fast `17-16-03` and `00-13-06`, were as follows.

| | `23-01-56` | `17-16-03`, `00-13-06` |
|---|---|---|
| cost before the solve, first 3 s | 118 to 1650 | 7 to 110 |
| cost after the solve | 9 to 549 | 1.4 to 84 |
| log scale steps, first 3 s | +0.94, +0.47, +0.57, held, held, held, −0.97, −0.07, +0.72, +0.34, −1.15, −0.55, +1.19, −1.03, −0.16, +1.32 | +0.20, +0.19, +0.26, +0.28, then within ±0.15 |
| release flag | free, free, free, held, held, held, free from 1.45 s | free throughout |
| coarse accelerometer bias (m/s²) | 0.08 to 0.89 | 0.01 to 0.13 |
| coarse gyroscope bias (rad/s) | 0.0011 rising to 0.039 | 0.002 to 0.006 |
| tilt change per job (°) | 0.05 to 0.47 | 0.00 to 0.09 |

The window that each job held was inconsistent with the inertial data by an order of magnitude more than in the healthy fast runs. The first three releases multiplied the scale by 7.3 in 0.33 s where the window's displacement ratio of 0.82 called for about 1.2. The variance then rose above the threshold, three held installs moved the accelerometer bias to 0.57 m/s², the tilt error grew from 0.4° at 1 s to 3.3° at 2 s and 9.4° at 3 s as the horizontal bias and the tilt traded, and the released scale alternated in sign for 1.5 s. The gyroscope bias, under a prior of 0.002 rad/s re-centred at every job, ratcheted to 0.039 rad/s, twenty prior deviations. Two properties of the coarse phase made this possible. The release test has no hysteresis, so a variance hovering at the threshold toggles the scale between free and held from one job to the next. Each release applies the job's full scale with no limit on the step. The first job released with 5 spans, against ORB-SLAM3's 10 keyframes over 2 s (§10.2).

## 5. The five phases and what the period does in each

| Phase | Gravity direction | Scale | What the data show |
|---|---|---|---|
| Stationary | held by the stationary warm start | held | correct when the latch opens, the coarse window holds the ground phase when it closes at once (§4.3) |
| Vertical take-off | free in the coarse job under the 0.75° tilt prior | held until the variance is at most 0.1, then set by each install | fast take-offs release in 0.2 to 0.5 s and converge, slow take-offs hold for 3 to 6 s and ratchet the bias (§4.4) |
| Spiral climb | free, delayed phase | free under the 0.15 random walk, readvanced at each delayed install | in healthy runs the log scale moved at most 2 % after 2 s from the first delayed install (`../plans/vio_abs_pose_fix.md` §10.8) |
| Flight | fixed after the fold | fixed after the fold, drift handled by $\mathbf{T}_{mw}$ | a free scale in hover and constant velocity flight wanders (`16-49-31`, 2.53 to 2.29 in a hover, 2.14 to 0.06 in a descent) |
| Landing | fixed | fixed | constant velocity, no scale information |

## 6. Question 1, keeping gravity and scale free during the sections

The impact of a free scale depends on whether the motion of the section carries scale information, by §4.6. On the ground and in a constant velocity climb, cruise, hover or descent it carries none, and a free scale then follows whatever the other residuals push, the bias in the coarse phase (§4.4), the local map rows in the descent of `16-49-31`, or the random walk alone in the hover. In the accelerating part of the take-off and in the spiral climb it carries information, and a free scale converges, as the fast take-offs show from 0.2 s and the spiral climbs from about 2 s after the first delayed install.

For the vertical take-off the data give three findings.

1. Holding the scale is not neutral while the biases are free. Each held install writes a bias that explains the scale error, so a long hold biases the solution the scale is later released into (§4.4). Over 56 flights, the number of held installs before release separates failures from successes with an AUC of 0.77.
2. Freeing the scale early is correct only when the window is consistent with the inertial data. In the fast take-offs that succeeded the first job's cost was 7 to 21, in `23-01-56` and `00-00-21`, which failed, 118 and above with first steps of +0.94 and +1.02 in log scale (§4.7).
3. A free gravity direction trades with the horizontal accelerometer bias one for one (`takeoff_bias_divergence.md`). The median tilt error at 5 s was 0.40° for fast and 1.86° for slow master take-offs, and 6.8° in `23-01-56`, where the coarse accelerometer bias reached 0.89 m/s². The gravity direction is therefore as good as the accelerometer bias anchor, and the ratchet of §4.4 is the dominant threat to it.

The overall map scale is decided in the first 1 to 1.5 s after lift-off. $R[-1, 2]$ separates failures from successes with an AUC of 0.21, that is 0.79 in favour of a low ratio predicting failure, and in no slow flight that lost its scale in the first 5 s did the period later recover it without the fold locking in an error, `18-26-10` folding at 11.5 s with its window at 0.1 of the true speed.

## 7. Question 2, starting the local map rows at the first coarse release

Master and `B_VI_pre10` opened the rows at the first delayed install, 6 to 10 s after take-off. `C_VI_post10` opens them at the first coarse install that frees the scale, 0.51 s in `23-01-56`, 5.71 s in `18-15-31`, and at the first delayed install, 6.52 s, in `18-26-10`, whose coarse scale never freed.

| Run | Rows open (s) | Curvature of the rows on the log scale, over the rest of the problem | Mapper speed over true speed | Window speed over true speed |
|---|---|---|---|---|
| `15-26-11` | 10.2 | 0.009 to 0.033 | 0.84 to 1.01 | 0.95 to 0.96 |
| `16-49-31` | 10.1 | 0.005 to 0.043 | 0.70 to 0.97 | 0.77 to 1.03 |
| `18-15-31` | 5.7 | $5 \times 10^{-7}$ to $6 \times 10^{-5}$ | 0.80 to 0.84 | 0.12 to 0.13 |
| `18-26-10` | 6.5 | $5 \times 10^{-7}$ to $9 \times 10^{-7}$ | 0.16 to 0.48 | 0.09 to 0.10 |
| `23-01-56` | 0.5 | $2 \times 10^{-6}$ to $6 \times 10^{-3}$ | 0.93 at 3 s falling to 0.09 at 16 s | 0.58 to 1.23 |

The ratio of curvatures is `hess_local_map` over `hess_rest` of `vio_local_map.csv`. Opening the rows earlier had no measurable effect on the window's scale in any of the three runs, because the rows held five to seven orders of magnitude less curvature on the scale than the window's own terms. Where they would have mattered, they would have helped in `18-15-31` and harmed in `18-26-10` and `23-01-56`, whose maps were metrically worse than their windows. Opening at the first coarse release is therefore harmless as weighted today and is not by itself a mechanism for transferring scale. A stronger transfer is useful only once the mapper's own scale is reliable, which §9 shows it was not in two of the three runs.

## 8. Question 3, $\mathbf{T}_{mw}$ and the independence of the window

$\mathbf{T}_{mw}$ does not enter the window's normal equations. In `SqrtKeypointVioEstimator::optimize` the drift rows are linearised against the window poses held constant, solved as a separate $4 \times 4$ system with no column in common with the window (`src/vi_estimator/sqrt_keypoint_vio.cpp:1962-1974`, `:2150-2157`) and applied to `mpTmw` alone (`:2220-2225`). `GetGlobalMapPairs` returns no pair while the period is active (`:3407`), so $\mathbf{T}_{mw}$ is the identity until the fold. Three couplings remain.

1. The window step and the drift step share the Levenberg-Marquardt damping and are accepted or rejected together on the sum of their costs (`:2160-2161`, `:2294-2302`, `:2417`). A drift step that lowers its cost can carry a window step that raises the window's cost, and the converse.
2. The keyframes sent to the mapper are transformed by $\mathbf{T}_{mw}$ (`PublishKeyframe`, `:2505-2514`). `LocalMapperVI::AddKeyframeState` uses the keyframe pose only for the first keyframe and for the relative motion fallback when the inertial chain is broken (`src/vi_estimator/local_mapper_vi.cpp:68-82`), so with an intact chain the transform reaches the mapper only through the first keyframe. In `23-01-56` the mapper held 29 inertial factors for 30 keyframes from 1 s on.
3. The outputs of `measure`, the state, visualisation and controller pose, are transformed (`:1016-1043`, `:1065-1070`). The controller's pose is published, not fed back (`src/controller.cpp:260-332`).

Whether the accumulating error of the latest runs comes from $\mathbf{T}_{mw}$ was checked against the logs. In `23-01-56` `vio_global_map_drift.csv` has no nonzero transform before 16.0 s after take-off, the fold, while the mapper's speed fell from 0.93 to 0.09 of the truth between 3 s and 16 s. $\mathbf{T}_{mw}$ therefore did not cause the mapper's error. After the fold it caused most of the output's error. $\mathbf{T}_{mw}$ has a translation and a yaw and no scale, and it was fitted between a window at 0.88 to 0.93 of the true speed and a map at 0.08 to 0.09, which no rigid transform reconciles. Its translation jumped to 40.7 m in the first 4 s after the fold and moved through 55.9, 36.0, 31.3, 8.1 and 16.6 m as the vehicle flew, and the output's displacement ratio over 4 s windows read 1.61, 0.26, 4.19, 1.32 and 6.22 while the window's own speed ratio stayed between 0.88 and 0.93 until 20 s. Master has neither the independent mapper scale nor $\mathbf{T}_{mw}$ (the `vio_global_map_drift_*` keys are absent from every master configuration), which is why its outputs show neither the discrepancy nor the accumulation.

## 9. Question 4, transferring the local map to the window, and the coarse metrics

### 9.1 The mapper's own scale is not yet reliable

In all three `C_VI_post10` runs the mapper declared and applied scale steps before take-off, at $-2.66$ s, $-1.04$ s and $-2.03$ s, including steps of 0.585 and 0.746 in `18-26-10` and 0.139 in `23-01-56` with the vehicle on the ground, because nearly stationary keyframes produce enough curvature to pass `vio_gs_dm_coarse_scale_var` (the defect noted by the previous session, now seen in every run). After take-off the mapper's log variance fell to $2 \times 10^{-4}$, yet its speed was 0.80 to 0.84 of the truth in `18-15-31`, 0.16 to 0.48 in `18-26-10` and fell steadily from 0.93 to 0.09 in `23-01-56`.

In `23-01-56` the applied scale steps between 3 s and 16 s multiply to about 0.72, steps of 0.988 to 0.994 per cycle with a reported deviation of about 1.4 %, while the speed ratio fell by a factor of about ten. The scale step therefore accounts for only part of the collapse, and the rest occurred in the bundle adjustment or the keyframe seeding, where the visual cost (7,200 to 14,500) outweighs the inertial cost (17 to 104) by two orders of magnitude. The vehicle was in a helical climb with 10 to 25°/s of rotation and about 1.6 m/s of horizontal speed, so the motion was not of constant velocity and the scale was observable in principle. The leading hypothesis is that the mapper inherits the window's ratcheted biases, since every new keyframe's biases are seeded from the estimator's state (`local_mapper_vi.cpp:81`), and the window's accelerometer bias was 0.20 to 0.29 m/s² and its gyroscope bias up to 0.032 rad/s throughout the collapse. A conditional scale variance that holds the biases fixed cannot see that error (`../plans/vio_abs_pose_fix.md` §10.6.4 Step 4). The mapper's biases are not logged, only their cost, so the hypothesis is open, and logging the map's mean bias per cycle is the cheapest test.

### 9.2 Discrepancy between the window and the map

`scale_gap` of `vio_local_map.csv`, the log of the map's distances over the window's, reached $+1.9$ in `18-15-31` (map right, window wrong), $+1.2$ to $+1.6$ in `18-26-10` (both wrong) and $-2.4$ in `23-01-56` (window nearly right, map wrong). With the NFR mapper of master, carried through the correction log, the gap is zero by construction, so the discrepancy is the cost of the independence introduced by §10 of `../plans/vio_abs_pose_fix.md` while the mapper's scale is not reliable.

### 9.3 Transfer options measured against the data

1. Weighting the relative rows by the mapper's information would have corrected `18-15-31` and corrupted `18-26-10` and `23-01-56`. It needs a mapper scale test that a ground phase or an inherited bias cannot pass.
2. A scale prior on the block from the gap, weighted by the mapper's variance, has the same dependence, and the mapper's conditional variance of $2 \times 10^{-4}$ would have made it decisive in the two runs where the map was wrong.
3. $\mathbf{T}_{mw}$ with a scale, a similarity of 5 degrees of freedom, would have absorbed the gap of `23-01-56` instead of a moving 40 m translation, and would leave the window independent. It does not transfer scale to the window.
4. ORB-SLAM3's arrangement, in which tracking uses the map's scale outright, presupposes that the map's inertial initialisation is the authoritative one, with biases anchored at zero (§10.2).

The ordering the data support is to make the mapper's scale trustworthy first (bias anchor, no steps on the ground, a marginal rather than conditional variance), and to transfer it only after a consistency test between the window and the map over several keyframes has passed.

### 9.4 What part of the coarse optimisation leads to failure

1. The re-centred bias priors, which allow the accelerometer and gyroscope biases to ratchet by one prior deviation per install (§4.4, §4.7).
2. Held installs that still write biases and velocities, so that a held scale is explained by bias (§4.4). They carry the window's lag rather than causing it (§4.5).
3. The release test, which is a conditional precision test with no hysteresis, no minimum span count beyond five and no limit on the step (§4.7). The variance at release does not separate good from failed flights (AUC 0.35).
4. The window the job holds, whose shape is already distorted by the first map in a slow take-off (§4.2), and which a single scale cannot correct. The job's cost before the solve flags it, 118 and above in the failures of the fast class against 7 to 21 in the successes.

Warm starting the biases is not itself the leak. Starting at zero would discard the stationary warm start's gyroscope bias and the vertical accelerometer bias, which are observable at rest (`dynamic_marginalisation.md` §16 item 16). The leak is that the prior's centre moves with the warm start. A prior centred at the estimate of the last stationary state, held fixed for the whole coarse phase, keeps the warm start's information and bounds the total.

## 10. Question 5, initialisation and scale stabilisation in other systems

### 10.1 VINS-Mono [1]

VINS-Mono initialises loosely coupled. A vision only structure from motion over its sliding window starts when the newest frame and an earlier one share more than 30 tracked features with more than 20 rotation compensated pixels of parallax, with an arbitrary scale and the first camera as reference (§V-A). The gyroscope bias is solved from the window's rotations against the preintegrated ones (eq. 15), then a linear least squares problem over every frame's velocity, the gravity vector and the scale (eq. 16 to 20), followed by a refinement of gravity on its two dimensional tangent space at known magnitude (§V-B.3). The accelerometer bias is not estimated at all during initialisation, because it is coupled with gravity and hard to observe over a short phase. The paper states that "acceleration excitation is needed to make metric scale observable", so a monocular system "cannot start from a stationary condition". After the alignment the scale is no longer a state, and the tightly coupled window carries metric positions and inverse depths (eq. 21 to 25). Runtime failures, large jumps in pose or in biases, send the system back to initialisation (§VI-G).

### 10.2 ORB-SLAM3 [2, 3]

ORB-SLAM3 tracks and maps purely visually until its first inertial initialisation, so the up to scale trajectory is visually consistent before any inertial parameter is estimated. `LocalMapping::InitializeIMU` (`../../orb_slam3/src/LocalMapping.cc:1185-1330`) waits for 10 keyframes spanning 2 s in the monocular case, starts the biases at zero and the gravity direction at the mean preintegrated velocity change, and solves the inertial only problem of [3] over scale, gravity direction, velocities and both biases with the poses held. Its first call is `InitializeIMU(1e2, 1e10, true)` (`:196`), priors of information $10^2$ on the gyroscope bias and $10^{10}$ on the accelerometer bias, both centred at zero (`Optimizer.cc`, `bprior.setZero()`), which holds the accelerometer bias at zero to about $10^{-5}$ m/s². A scale below 0.1 is rejected (`:1290`). A full inertial bundle adjustment follows. With 5 s of accumulated motion the initialisation is repeated with priors of 1 and $10^5$, a deviation of about 3 mm/s² on the accelerometer bias, and with 15 s with no prior (`:212-237`). A monocular map then refines scale and gravity alone at 25, 35, 45, 55, 65 and 75 s (`:243-251`, `ScaleRefinement`). The map is reset if it moved less than 2 cm while `mTinit` is below 10 s (`:136-145`). Campos et al. [3] justify the accelerometer prior as "If the motion performed does not contain enough information to estimate the bias, the prior will keep its estimation close to zero", discard initialisations whose mean acceleration is below 0.5 % of gravity as unobservable, and report a scale error of 5.29 % after 2.16 s against 22.05 % for VINS-Mono's initialisation over the same trajectories.

### 10.3 DM-VIO and VI-DSO [4, 5]

DM-VIO runs a coarse inertial initialiser on the poses of a visual only odometry, releases the scale when its marginal variance falls below a threshold, and keeps the scale and gravity direction as explicit variables of the main window with delayed marginalisation, so that a prior built at a poor scale can be replaced by one readvanced at the current scale (`dynamic_marginalisation.md` §3.3). VI-DSO's dynamic marginalisation bounds the scale spread inside a prior by an interval $[s/d, s\,d]$ and swaps priors when the scale leaves it (§3.2 of that file). Both release scale from a visually consistent trajectory, as ORB-SLAM3 does.

### 10.4 What Basalt's pipeline is missing

| Mechanism | VINS-Mono | ORB-SLAM3 | DM-VIO | Basalt, working tree |
|---|---|---|---|---|
| Trajectory the scale is fitted to | vision only SfM | vision only map | vision only odometry | the visual inertial window, already distorted (§4.5) |
| Accelerometer bias at initialisation | not estimated, zero | zero centred prior, $\sigma \approx 10^{-5}$ | estimated with a prior | prior re-centred at every job, ratchets (§4.4) |
| Minimum data before the first scale | 30 features, 20 px parallax | 10 keyframes over 2 s, 0.5 % of gravity mean acceleration | variance threshold | 5 spans, variance threshold |
| Hysteresis on the release | one shot | one shot, then scheduled refinements | one shot | none (§4.7) |
| Repeated refinement | none | at 5 s, 15 s and every 10 s to 75 s, priors relaxing | delayed marginalisation | every coarse job, then delayed marginalisation |
| Rejection of implausible results | gravity magnitude, failure detection | scale below 0.1, insufficient motion resets | variance | none beyond the variance |

The missing stabilisation mechanism is the combination of a zero anchored accelerometer bias at the first initialisation, a visually consistent trajectory under the inertial fit, and a one shot release followed by scheduled refinements with relaxing priors. Basalt fits inertia to a window that inertia has already shaped, under a bias prior that moves with its own results, and re-decides the release at every job.

## 11. Recommendations

Ordered by the strength of the evidence and the size of the change. Item 1 was implemented on 2026-11-25 and awaits a flight, the others are neither implemented nor tested. Note, 2026-11-25. This line previously stated that none was implemented.

1. Anchor the coarse bias priors, implemented on 2026-11-25 as Change 9 of `../plans/stationary_warm_start.md` with an accelerometer deviation of 0.05 m/s² and the gyroscope deviation kept at 0.002 rad/s, not yet flown. Centre the accelerometer and gyroscope priors at the last stationary state's estimate, or at zero when no stationary period was seen, and keep the centre fixed for the whole coarse phase, so that the deviation bounds the total. With the SITL accelerometer unbiased, a deviation of 0.02 to 0.05 m/s² in the coarse phase, relaxed at the first delayed install in the manner of ORB-SLAM3's schedule, matches the bias of 0.03 to 0.06 m/s² of the successful runs. This addresses the strongest discriminator found (§4.4).
2. Make the release one shot with hysteresis and a step limit. The step limit, a span limit, an earlier first job and an end of the coarse phase at convergence were implemented on 2026-11-25 as Change 11 of `../plans/stationary_warm_start.md` (§14.9), the hysteresis and the cost bound were not. Once a job frees the scale, keep later jobs free unless their variance exceeds a larger threshold, require a minimum span count or duration comparable to ORB-SLAM3's 2 s, and reject a job whose cost before the solve per span exceeds a bound, since the failures of the fast class started at 118 and above against 7 to 21 (§4.7).
3. Fix the start latch's first frame. Count a frame whose SHOE run length is still building as neither stationary nor a miss, and gate the flow stage on a minimum number of tracked features, since a mean over 3 to 8 features is noise (§4.3).
4. Hold the mapper's scale step on the ground and log the map's biases. Refuse a step while the estimator reports stationarity or while the map's keyframes span less than a minimum displacement, and record the map's mean biases per cycle to test the hypothesis of §9.1.
5. Give $\mathbf{T}_{mw}$ a scale, or keep it inactive while the window and the map disagree in scale, so that a scale gap cannot appear as tens of metres of moving translation in the output (§8).
6. Strengthen the transfer of the map's scale to the window only after items 1 and 4, behind a consistency test over several keyframes (§9.3).
7. Flight side. The slow take-off over a near, sparse scene is the configuration in which no version succeeded. A spawn position facing texture at more than 1 m, or a take-off with a firmer acceleration step followed by a change of acceleration, gives the coarse job information the bias cannot absorb (§4.6).

## 12. Open questions

1. Why the window of `18-15-31` under-measured the climb by a factor of five while 272 features were tracked at lift-off. Its first map's depth (0.54 m) was short but not singular, and the window's own solve was not logged frame by frame in enough detail to separate the first triangulation from the inertial prediction.
2. What collapsed the mapper's scale in `23-01-56` beyond the 0.72 of its applied steps (§9.1).
3. Whether a bias anchored coarse phase alone would have recovered `18-26-10`, whose camera saw 6 features on the ground. A replay is needed, which the container could not run on 2026-11-24.

## 13. Can the local mapper benefit from the estimator's gravity and scale corrections (added 2026-11-24)

The question is whether `LocalMapperVI` should again take the corrections of the gravity and scale log, which `B_VI_pre10` applied through `MapperBase::CatchUpGravityScale` (`src/vi_estimator/mapper_base.cpp:247-255`, called once per cycle at `:336`) and `C_VI_post10` no longer applies. Two measurements answer it, the quality of the corrections themselves against ground truth, and the accuracy of the map under each mode.

### 13.1 How good the corrections are

Every logged scale step with $|\Delta\sigma| > 0.02$ was compared with the step that ground truth called for at that moment, $\ln(v_\text{true} / v_\text{window})$, the true speed over the window's speed averaged over the 0.35 s before the step, at true speeds above 0.5 m/s. A step is right in sign when the two agree in sign, and reduces the error when $|\text{ideal} - \text{step}| < |\text{ideal}|$. The gain is the median ratio of step to ideal among the steps of the right sign. One run per distinct flight was used.

| Correction | Class | Steps | Flights | Right sign | Reduces the error | Gain |
|---|---|---|---|---|---|---|
| coarse, released | fast | 182 | 19 | 0.66 | 0.66 | 0.46 |
| coarse, released | mid | 73 | 6 | 0.64 | 0.63 | 0.52 |
| coarse, released | slow | 251 | 18 | 0.65 | 0.61 | 0.30 |
| delayed install | fast | 44 | 15 | 0.41 | 0.36 | 0.22 |
| delayed install | mid | 419 | 9 | 0.38 | 0.38 | 0.03 |
| delayed install | slow | 239 | 18 | 0.33 | 0.32 | 0.07 |
| free window step | fast | 44 | 5 | 0.64 | 0.64 | 0.26 |
| free window step | mid | 568 | 7 | 0.41 | 0.40 | 0.05 |
| free window step | slow | 456 | 17 | 0.41 | 0.39 | 0.05 |

The coarse corrections point the right way about two times in three and recover a third to a half of the needed step at a time. The delayed and free window steps are no better than chance against the speed error, which is consistent with §6, since in flight they mostly respond to the random walk and the rows rather than to scale information. Summed over the first 3 s after take-off, the coarse steps had the wrong sign in 7 of 20 flights and overshot by a factor of two in the two failed fast flights, $+1.73$ against an ideal of $+0.88$ in `00-00-21` and $+1.62$ against $+0.82$ in `23-01-56`.

The tilt corrections were scored the same way against the true tilt error one frame before and after every step above 0.1°. Coarse installs reduced it in 59 % of 626 steps, delayed installs in 45 % of 137 and free window steps in 52 % of 318, with median changes of the error of 0.04° to 0.4° against median errors of 3° to 10°. The estimator's gravity corrections therefore carry little that the map lacks.

The measure has a caveat. The window's speed error is not only a scale error, since a velocity lag of the window's own solve (§4.5) also appears in it, so a step can be a correct scale correction and still score as not reducing the speed error. The coarse rows, where the window's shape is fitted with the scale, are the least affected.

### 13.2 How good the map is under each mode

Median of the mapper's speed and the window's speed over the true speed, from `vio_local_map.csv`, at true speeds above 1 m/s, with the fraction of samples in which the map was closer to the truth.

| Run | Mode | Class | Interval (s) | Map | Window | Map closer |
|---|---|---|---|---|---|---|
| `00-13-06` | follows | fast | 10 to 20 | 0.85 | 0.97 | 0.00 |
| `00-54-40` | follows | fast | 10 to 20 | 0.81 | 0.94 | 0.00 |
| `00-00-21` | follows | fast | 10 to 20 | 0.89 | 1.02 | 0.00 |
| `16-49-31` | follows | mid | 10 to 20 | 0.85 | 0.97 | 0.16 |
| `16-32-55` | follows | mid | 10 to 20 | 0.81 | 0.99 | 0.00 |
| `15-26-11` | follows | slow | 20 to 40 | 0.97 | 0.96 | 0.77 |
| `16-28-42` | follows | slow | 20 to 40 | 0.06 | 0.07 | 0.03 |
| `00-47-23` | follows | slow | 20 to 40 | 0.17 | 0.21 | 0.14 |
| `18-15-31` | independent | slow | 5 to 10 | 0.83 | 0.12 | 0.99 |
| `18-26-10` | independent | slow | 10 to 20 | 0.34 | 0.09 | 1.00 |
| `23-01-56` | independent | fast | 10 to 20 | 0.10 | 0.94 | 0.00 |

Three findings follow.

1. A mapper that follows the corrections copies the window's scale history and adds no information about scale. In every failed slow flight of that mode the map failed with the window (0.06 against 0.07, 0.17 against 0.21), and in the descent of `16-49-31` the loop through the rows collapsed both (`../plans/vio_abs_pose_fix.md` §10.1).
2. A mapper that follows the corrections still ran 10 to 19 % short of the window in every fast and mid flight (0.81 to 0.89 against 0.94 to 1.02), and was closer to the truth than the window in at most 16 % of samples. The map therefore has a shrink of its own, present in both modes, which the corrections did not cause and do not remove. Together with the collapse of `23-01-56` (§9.1), this places the first defect to fix inside `LocalMapperVI`, in its bundle adjustment, its keyframe seeding or its bias handling, before any question of which corrections to accept.
3. An independent mapper is better than the window exactly when the window fails early (`18-15-31`, `18-26-10`) and worse when the window is right (`23-01-56`). Neither source dominates, so their agreement is more informative than either.

### 13.3 What the mapper can usefully take from the estimator

| Candidate | Evidence | Verdict |
|---|---|---|
| Every gravity and scale correction, as in `B_VI_pre10` | the map becomes a lagged copy of the window, shrunk by a further 10 to 19 %, and fails with it (§13.2 items 1 and 2) | not useful, and it closes the feedback loop of the descent |
| The delayed and free window steps alone | no better than chance against ground truth (§13.1) | not useful |
| The coarse released steps alone | right in sign about 65 %, a third to a half of the needed size, overshooting in the failed fast flights | not reliable enough to apply as given |
| The estimator's gravity corrections | reduce the true tilt error in 45 to 59 % of steps by a fraction of a degree | negligible, the map's own roll and pitch are estimated against a gravity fixed from a first keyframe aligned on the ground |
| The stationary period's biases and gravity direction | at rest the gyroscope bias and the vertical accelerometer bias are observable and the tilt error was 0.07° to 0.25° before lift-off in the runs of §4.7 | useful, as a fixed prior on the map's biases and as its gravity alignment, in place of the per keyframe biases copied from the window (`local_mapper_vi.cpp:81`), which carry the ratchet of §4.4 into the map |
| A one shot similarity seed, in the manner of ORB-SLAM3's `ApplyScaledRotation` | at the fold the window was at 0.95 of the truth in `15-26-11` and 0.93 in `23-01-56`, but at 0.55 in `18-15-31` and 0.09 in `18-26-10` | useful only behind a gate, for example the window and the map agreeing in scale within a few percent over several keyframes, or the coarse cost per span below the bound of §11 item 2 |
| The agreement between window and map as a check | `scale_gap` near zero in the good runs, $+1.9$, $+1.2$ to $+1.6$ and $-2.4$ in the three failures of §9.2 | useful, as the gate for publishing the map's poses, for the one shot seed, and for opening the drift transform of §8 |

The mapper benefits from what the estimator knows before take-off, not from what it corrects after it. The estimator's in-flight corrections are either copies of the window's own error or are too small and too often wrong to improve a map. The stationary biases and gravity are the estimator's most accurate quantities and are exactly what the map lacks when its scale collapses. The scale corrections become worth transferring only once a consistency test between the two estimates can tell which one is right, and the map's own shrink of 10 to 19 % has to be removed first, otherwise any agreement test is biased.

## 14. The first flights with the anchored bias prior, 2026-11-25

Six flights were run on 2026-11-25 with Change 9 of `../plans/stationary_warm_start.md` (the coarse bias prior centred on the last stationary state, accelerometer deviation 0.05 m/s²), the last two also with Change 10, the per block prior record. §14.1 to §14.4 treat the first two, `2026-11-25_16-47-26`, a slow take-off, and `2026-11-25_16-50-53`, a mid take-off by the class of §2 (2.5 m/s at 2 s), which lost their scale with $R[-1, 2]$ = 0.13 and 0.30, §14.5 to §14.7 the other four, and §14.8 compares all six. (Note, 2026-11-25. This paragraph previously described two flights, both as slow take-offs. Four more were flown the same day, and `16-50-53` climbed at 2.5 m/s at 2 s, the mid class.) The question posed was whether the stationary flag had failed to fire, leaving the first frames frozen.

### 14.1 The stationary detector fired and released at lift-off in both runs

In `16-47-26` `is_stationary` was set from frame 1 ($-5.07$ s) to frame 80 ($-0.89$ s) and cleared at frame 81 ($-0.83$ s), with 280 to 300 tracks per frame on the ground and a flow mean of 0.25 to 0.40 px. The flow stage cleared it at 2.03 px against the tolerance of 1.5 px. The SHOE stage would not have cleared it until $+1.42$ s, since its statistic rose only from 1.3 at $-1.20$ s to 4.2 at $-0.89$ s and peaked at 5.8 in the first second of the climb, below the tolerance of 6.6. `ResetPriorToLastState` ran at the next marginalisation, as `vio_marg.csv` shows `frame_poses` falling from 7 to 0 at $-0.78$ s.

In `16-50-53` the flag was set from frame 1 to frame 88 ($-0.73$ s) and cleared at $-0.68$ s, the first frame of the climb, with the SHOE statistic jumping from 3.3 to 51.8. The camera saw 38 to 56 tracks per frame on the ground and 6 at $-0.52$ s and $-0.42$ s under a flow of 20 to 22 px, a near and sparse scene.

The latched flag changed exactly twice in both runs. The stages beneath it did toggle. In `16-50-53` the SHOE stage voted stationary again from 0.06 to 0.86 s of the constant velocity climb and from 25.55 to 30.63 s and 31.24 to 38.27 s of a hover whose median true speed was 0.05 m/s, and the flow stage voted stationary from 25.26 to 33.25 s, so without the start latch a hover would be flagged and given zero motion rows of 5 mm. The latch is load bearing for the whole flight, not only for the ground phase.

### 14.2 The release lags the onset of motion in a gentle spool up

In `16-47-26` the true vertical speed was 0.2 m/s from $-1.04$ s, while frames 77 to 80 ($-1.04$ to $-0.89$ s) were still flagged. With a window of three states, the zero velocity rows of frames 77 and 78 left the window at $-0.99$ and $-0.94$ s and became permanent before the release withdrew the flags. The state kept by the reset had an estimated vertical speed of 0.011 m/s against a true 0.2 to 0.3 m/s, and the window then followed the climb at about 0.6 of the truth on inertial data alone, 0.14 m against 0.23 m of climb by $-0.45$ s. The two runs bound the effect. The release was 0.15 to 0.2 s late in `16-47-26` and on time in `16-50-53`, and both failed, so the lag explains the first offset of about 0.2 m/s but not the later collapse.

### 14.3 The window freezes once vision enters, and the reported prior term runs away

(Note, 2026-11-25. This heading previously said that the marginalisation prior runs away. §14.6 showed the prior consistent and the reported term to be the constant the solver drops.)

After the first triangulation (`16-47-26` at $-0.57$ s, 256 landmarks at a mean depth of 1.19 m, `16-50-53` at $-0.20$ s, 32 landmarks) the estimated height stopped rising. In `16-47-26` it stayed at 0.16 to 0.19 m from $-0.29$ s to 3 s while the truth climbed from 0.34 to 2.0 m, with every horizontal component also frozen, and the window's vertical speed fell to 0.02 to 0.07 m/s. The reprojection error stayed at 1 to 3 px and the coarse scale was held throughout (`coarse_scale_free` 0), so the window described a camera barely moving through a map consistent with that motion.

`vio_solver_iter.csv` splits the cost of the accepted iteration into its terms. Vision stayed at 30 to 600, the IMU at 0.1 to 34 and the two bias random walks below $10^{-4}$, while the marginalisation prior term, which `BundleAdjustmentBase::computeMargPriorError` reports without its constant and which is therefore negative when the states have moved from the prior's linearisation point towards its minimum (`src/vi_estimator/ba_base.cpp:494-514`), fell as follows.

| Time after $T_0$ (s) | `16-47-26` prior | `16-50-53` prior | `15-26-11` (good) prior |
|---|---|---|---|
| $-0.45$ | $-10$ | 0 | $-125$ |
| 0.0 | $-34{,}346$ | $-50$ | $-629$ |
| 0.5 | $-408{,}616$ | $-4{,}979$ | $-985$ |
| 1.0 | $-659{,}731$ | $-128{,}533$ | $-1{,}979$ |
| 2.0 | $-57{,}105$ | $-1{,}405{,}030$ | $-918$ |
| 2.8 | $-881{,}408$ | $-3{,}290{,}220$ | $-5{,}727$ |

The prior term is reported without the constant $\frac{1}{2}|\mathbf{r}|^2$, and `marginalize` stores $\mathbf{r} = \mathbf{res} - \mathbf{J} \boldsymbol{\delta}$, so a term of $-5 \times 10^5$ measures how far the prior's states have moved from their first estimate linearisation points in the prior's information, not an inconsistency. `vio_prior.csv` of `2026-11-25_17-28-24` (§14.6) shows the full prior cost staying at 0.03 to 37 while the reported term fell to $-6 \times 10^4$, almost all of it in the keyframe pose block. (Note, 2026-11-25. This sentence previously read the term as a residual of about $10^3$ standard deviations inside the prior, an inconsistency of the prior itself. The per block record of Change 10 of `../plans/stationary_warm_start.md` showed the prior consistent with the current states and the term to be the dropped constant.) It began before any coarse installation in `16-47-26` (the first after the reset was at 0.17 s, the cost had already reached $-31{,}871$ at $-0.05$ s), so the coarse job does not start it. The same blow-up appears in the failed runs of 2026-11-24 ($-4.6 \times 10^6$ in `18-15-31`, $-4.9 \times 10^6$ in `23-01-56`) and in many runs of 2026-11-21, while the one good slow flight stayed within a few thousand. Over the runs since 2026-11-21 the most negative first iteration cost in $[0, 3]$ s does not separate failed from good flights cleanly, with several good fast flights between $-2 \times 10^5$ and $-7 \times 10^5$, so it is a symptom of an inconsistent window rather than a proven cause. The block that carries it is the keyframe poses, whose positions vision revised by up to 12 cm after they entered the prior (§14.6). (Note, 2026-11-25. This sentence previously left the block open, since the logs then recorded no per block split.)

### 14.4 The anchored bias prior held the bias but not the scale

With the centre fixed, the coarse accelerometer bias of `16-47-26` rose from 0.005 m/s² at 0.17 s to 0.10 at 4.1 s and 0.19 at 5.8 s, against 1.14 m/s² by 8 s in `18-15-31` before the change, and the gyroscope bias stayed at 0.004 to 0.007 rad/s against 0.039 rad/s in `23-01-56`. The data still pushed the bias to 3.7 deviations, because the held scale of a frozen window can only be explained by bias. The scale never freed, and the coarse cost before the solve rose from 33 to 474 over the first 6 s, more than the 118 that flagged the failed fast flights of §4.7. Change 9 removed the ratchet of §4.4 but not the frozen window of §4.5 and §14.3, which the bias anchor was never expected to correct.


### 14.5 A fast take-off with the anchored prior, `2026-11-25_17-05-43`

The third flight of 2026-11-25 climbed at about 4 m/s, reaching 2.45 m/s at $T_0$ and 3.3 to 4.5 m/s within 0.8 s, and then held a near constant vertical speed of 3.8 to 4.4 m/s until about 27 s. The detector set the flag at $-3.20$ s and cleared it at $-0.53$ s, when the flow mean reached 2.5 px against 0.3 to 0.4 px on the ground, with 117 to 140 tracks per frame. The take-off itself succeeded. The window's speed was 0.95 to 1.0 of the truth from 0.6 s, $R[-1, 2]$ = 0.90, $R[2, 5]$ = 0.96 and $R[5, 10]$ = 0.91. The coarse scale was released at 0.59 s, the coarse accelerometer bias stayed between 0.003 and 0.033 m/s², and the prior term of `vio_solver_iter.csv` peaked at $-2.6 \times 10^4$ during the acceleration and decayed to about $-500$ by 5 s. This is the fast class of §3 behaving as before, with the bias now bounded.

The output then lost its scale, $R[10, 15]$ = 0.82, $R[15, 20]$ = 0.26 and $R[20, 30]$ = 0.17, through three separate mechanisms.

1. The coarse phase kept re-deciding a correct scale. From 0.59 s to 10.5 s the coarse job released 57 scale steps at successive keyframes, with a median size of 0.0086 in log scale, the largest $\pm 0.044$ near 9 to 10 s, and 31 changes of sign between consecutive steps, so the cumulative scale moved between 1.70 and 1.81 while the window's speed stayed within 5 % of the truth. The coarse cost before the solve rose from 31 at 0.6 s to 173 at 5.6 s as the job's span lengthened over a constant velocity climb. These are the jumps visible in the scale plot. They are noise in a re-solve that has no hysteresis and no step limit, as §4.7 found for `23-01-56`, and they did not move the window's mean scale.
2. The first delayed install moved a correct scale away. At 10.57 s the delayed install stepped the log scale by $-0.057$, a 5.5 % shrink, with the window's speed at 0.96 to 0.98 of the truth. The window's speed ratio was 0.88 to 0.90 between 11 and 14 s. This matches §13.1, where delayed install steps were no better than chance against ground truth. The period folded at 14.45 s.
3. After the fold the window drifted, and the mapper collapsed. The window's speed ratio fell from 0.90 at 14 s to 0.85 at 17 s, 0.77 at 21 s and 0.75 at 27 s. The flight was a constant velocity climb, in which §4.6 shows the scale to be unobservable, and the window's accelerometer bias, which no prior bounds after the coarse phase, rose from 0.02 m/s² at 10 s to 0.08 m/s² at 13 s and stayed at 0.06 to 0.08 m/s² throughout. The local map rows carried 0.1 % to 1.8 % of the window's curvature on the scale, so they did not drag the window. The mapper's speed fell steadily from 0.94 of the truth at 6 s to 0.86 at 10 s, 0.70 at 15 s, 0.32 at 21 s and 0.10 at 26 s, while its own scale steps of `map_vi_scale.csv` stayed between 0.990 and 1.003, so, as in `23-01-56` (§9.1), the collapse came from the mapper's bundle adjustment or keyframe seeding and not from the scale step. It recovered at 28 to 32 s, when the vehicle decelerated to 1.0 m/s and the motion again carried scale information, with a mapper scale step of 1.22 at 30.3 s.

The output's error from 16 s is $\mathbf{T}_{mw}$ again (§8). It became nonzero after the fold, at 16 s, and was fitted between a window at 0.75 to 0.88 of the truth and a map at 0.10 to 0.70, which no rigid transform reconciles. Its translation grew from 7 m at 16 s to 44 m at 27 s, and the output speed read 1.8 to 13 m/s against a true 4.0 to 5.0 m/s and a window speed of 3.1 to 3.7 m/s.

The three flights of 2026-11-25 therefore separate the defects. A slow take-off fails at the hand-over and the frozen window (§14.2, §14.3). A fast take-off survives it, and then loses accuracy to an unbounded coarse re-decision, a delayed install that moves a correct scale, a window scale and bias that drift in constant velocity flight after the fold, and a mapper whose collapse $\mathbf{T}_{mw}$ copies into the output.


### 14.6 The take-off before the first coarse installation, `2026-11-25_17-14-36` and `17-28-24`

Two further slow take-offs were flown with Change 10 of `../plans/stationary_warm_start.md`, the per block prior record `vio_prior.csv` (present in `17-28-24` only). Both lost their scale, and both did so in the interval between the release of the stationary flag and the first coarse installation.

The IMU is not at fault. The vertical specific force of `vio_imu_frame.csv`, integrated twice under a level attitude from rest, reached a height within 3 cm of the truth at 2 s after $T_0$ in `17-28-24` (1.23 m against 1.26 m) and within 23 cm in the 8 m climb of `17-05-43`. The best time shift between that height and the truth was $-0.11$ to $+0.12$ s with no consistent sign over four runs, and the gyroscope's rate correlated with the rate of the ground truth quaternions at 0.95 to 0.96 with a best lag of 0.00 s in three runs. Velocity ratios of 0.6 to 0.8 read from the ground truth during an acceleration are an artefact of differencing heights quantised to 1 cm.

The stationary reset of `17-28-24` behaved as designed. The flag cleared at $-0.61$ s, `vio_prior.csv` shows the event 3 prior of 18 columns, the gravity and scale block and one state, with a full cost of 0.03, and the window's vertical velocity from $-0.61$ to $-0.49$ s (0.24, 0.38, 0.49 m/s) equals the hand integration of the specific force from rest (0.23, 0.36, 0.47 m/s). Until vision entered the window followed its IMU.

The window then departed from its own IMU. At $-0.44$ s the first triangulation added 230 landmarks at a mean depth of 1.54 m and the height was pulled back by about 4 cm in one frame. From there to the first coarse installation at 0.45 s the window's vertical velocity fell from 0.57 m/s at $-0.17$ s to 0.36 at 0.00 s and 0.16 at 0.45 s, while the integrated IMU read 0.75, 0.70 and about 0.42 m/s and the truth about 1.0, 0.9 and 0.3 m/s. The window's IMU cost stayed at 1 to 34 and the prior's full cost at 3 to 37, so no term objected. The mechanism is in the keyframe poses. `pose_dp_max` of `vio_prior.csv` grew from 0.026 m at $-0.44$ s to 0.117 m at 0.50 s, so vision moved the marginalised keyframes up to 12 cm from where the IMU had placed them, and every marginalisation re-centred the prior on the shortened trajectory. Only three states carry velocity and inertial factors, about 0.15 s, too short for a near constant velocity climb to resist a monocular map that shrinks itself, and the landmarks triangulated after 0.06 s were shallower, 0.74 to 0.95 m against 1.43 to 1.56 m at first, which carries the shrink forward. The gravity and scale block and the prior state's velocity and biases stayed at their linearisation points throughout (`gs_delta` and `state_dv` zero at event 2).

The coarse optimisation, the one mechanism that can restore the scale, could not act during this interval. The reset empties the store's keyframes, and a coarse job starts only once more than five are known (`UpdateDelayedMarg`, `int(mpDm->Keyframes().size()) > 5`), so the first coarse installation came 1.0 to 1.1 s after the release in every run.

| Run | Release (s) | First coarse install (s) | Window over truth, release to first install | First free install (s) | Window over truth, release to first free |
|---|---|---|---|---|---|
| `17-05-43` fast | $-0.59$ | 0.43 | 0.78 | 0.43 | 0.78 |
| `17-28-24` slow | $-0.66$ | 0.45 | 0.24 | 3.17 | 0.29 |
| `17-14-36` slow | $-1.06$ | $-0.05$ | 0.62 | 2.74 | 0.11 |

In the fast take-off the first job freed the scale at once and its steps of $+0.058$, $+0.079$, $+0.057$, $+0.047$, $+0.082$ and $+0.039$ raised the cumulative scale to 1.44 by 1.23 s and to about 1.7 by 5 s, which is the correction of a window that had shrunk to about 0.6 of the truth before the coarse job could run (§14.5 item 1). In the slow take-offs the variance test held the scale for a further 2.3 to 2.8 s while the window kept shrinking. Every take-off therefore loses scale between the release and the first coarse installation, and only the take-offs whose motion frees the scale at once recover. The defect to correct is this interval, the window's freedom to shrink the keyframe trajectory against its IMU while no coarse job can run.


### 14.7 A take-off that started well and then drifted, `2026-11-25_17-33-14`

The fifth flight of 2026-11-25, with the configuration of `17-28-24`, took off at about 4 m/s and held a near constant vertical speed of 3.5 to 4.9 m/s with a yaw rate of about 0.27 rad/s, a helical climb. The specific force departed from gravity by 2.97 m/s² RMS over $[-0.5, 1]$ s and by only 0.17, 0.08, 0.07 and 0.07 m/s² over $[1, 3]$, $[3, 6]$, $[6, 8.5]$ and $[8.5, 10.6]$ s, so the motion carried scale information through the take-off alone (§4.6).

The take-off succeeded. The flag cleared at $-0.43$ s, the first coarse job ran at 0.54 s and freed the scale at once, the window measured 0.70 of the truth from the release to that job, and the released steps of $+0.032$ to $+0.052$ raised the cumulative scale to 1.45 by 1.95 s and to 1.74 by 8 s, which held the window at 0.89 to 1.11 of the true speed from 1.6 to 8.4 s, $R[-1, 2]$ = 0.87 and $R[2, 5]$ = 0.92. As in §14.6, the window had shrunk before the first coarse job and the job rescued it because the take-off freed the scale.

The coarse phase then destroyed the correct scale. It lasted until the store held `vio_gs_dm_delay` = 200 steps counted from the first moving frame (`motion_index` 50), that is until 10.65 s, and its job held every keyframe since the reset up to `kCoarseMaxKeyframes` = 100, so the span grew from 50 keyframes at 7.9 s to 66 at 10.6 s across about 10 s of near constant velocity. The cost before the solve rose with the span, and the released steps alternated in sign with growing amplitude while the variance stayed far below the release threshold of 0.1.

| Time (s) | Spans | Cost before | Cost after | Variance | Released step | Cumulative scale | Coarse $|\mathbf{b}_a|$ (m/s²) |
|---|---|---|---|---|---|---|---|
| 7.86 | 50 | 275 | 235 | 0.0018 | $+0.022$ | 1.740 | 0.028 |
| 8.22 | 52 | 293 | 251 | 0.0018 | $-0.047$ | 1.660 | 0.046 |
| 8.38 | 53 | 280 | 238 | 0.0017 | $+0.049$ | 1.743 | 0.033 |
| 9.07 | 57 | 335 | 287 | 0.0018 | $-0.079$ | 1.596 | 0.068 |
| 9.24 | 58 | 312 | 259 | 0.0016 | $+0.081$ | 1.730 | 0.038 |
| 9.92 | 62 | 361 | 305 | 0.0018 | $-0.115$ | 1.546 | 0.088 |
| 10.26 | 64 | 394 | 341 | 0.0018 | $-0.070$ | 1.478 | 0.109 |
| 10.43 | 65 | 488 | 406 | 0.0022 | $-0.239$ | 1.163 | 0.195 |
| 10.60 | 66 | 1207 | 596 | 0.0080 | $-1.323$ | 0.310 | 0.427 |

The last coarse job multiplied the scale by 0.27 with a tilt step of 0.81° and an accelerometer bias of 0.43 m/s², eight deviations from its anchor of Change 9, and the window's speed fell from 0.96 of the truth at 7.6 s to 0.56 at 10.4 s. The first delayed install at 10.65 s stepped the log scale by $+0.62$ and the random walk and the following installs by $+0.20$, $-0.03$ and $+0.08$, which recovered the cumulative scale only to 0.75, and the period folded at 14.48 s with the window at 0.60 to 0.70 of the true speed. `vio_prior.csv` shows the keyframe poses of the prior displaced up to 1.47 m from their first estimates after the last coarse installation, against 0.3 to 0.6 m before it, while the full prior cost stayed at 2 to 32. The rest of the flight stayed at that scale, $R[5, 10]$ = 0.76, $R[10, 15]$ = 0.29, $R[15, 20]$ = 1.20, $R[20, 25]$ = 0.72 and $R[25, 30]$ = 1.50, the last values reflecting $\mathbf{T}_{mw}$ and the mapper as in §14.5.

The defect is the length of the coarse phase relative to the information in the motion. DM-VIO's coarse initialiser fits one scale, one gravity direction and one bias to the held keyframe positions of the visual inertial window, which over 10 s of near constant velocity accumulate drift that no single scale explains. The cost before the solve grew from 275 to 1207, four times what flagged the failed fast flights of §4.7, the residual was absorbed by the scale and the accelerometer bias, which the constant velocity climb cannot separate (§4.6), and nothing bounded the step or the span. Three facts make this a property of the phase rather than of this flight. The conditional variance fell as the span grew while the fit worsened, so the release test kept the scale free (§4.4, precision and not accuracy). The phase's length is fixed by `vio_gs_dm_delay` in marginalisation steps, 10.6 s here, independently of whether the scale had already converged, which it had by about 2 s. The same alternating steps of 1 to 4 % appeared from 5 to 10.5 s in `17-05-43` (§14.5 item 1), where the span stopped before they grew. The bias anchor of Change 9 held the bias to within 0.03 m/s² until 9.9 s, but a prior of 0.05 m/s² cannot hold against a residual of this size.


### 14.8 The six flights of 2026-11-25 compared

| Run | Class, true $v_z$ at 2 s (m/s) | Tracks on the ground | Release (s) | First coarse install (s) | First free install (s) | $R[-1, 2]$ | $R[2, 5]$ | $R[5, 10]$ | $R[10, 20]$ |
|---|---|---|---|---|---|---|---|---|---|
| `16-47-26` | slow, 0.5 | 295 | $-0.89$ | 0.17 | 7.19 | 0.13 | 0.06 | 0.08 | 0.98 |
| `16-50-53` | mid, 2.5 | 53 | $-0.73$ | 0.34 | 2.40 | 0.30 | 1.13 | 1.09 | 0.60 |
| `17-05-43` | fast, 3.3 | 137 | $-0.59$ | 0.43 | 0.43 | 0.90 | 0.96 | 0.91 | 0.47 |
| `17-14-36` | mid, 1.5 | 107 | $-1.06$ | $-0.05$ | 2.74 | 0.26 | 0.48 | 1.23 | 0.58 |
| `17-28-24` | slow, 0.5 | 297 | $-0.66$ | 0.45 | 3.17 | 0.24 | 0.27 | 1.38 | 0.63 |
| `17-33-14` | fast, 3.3 | 34 | $-0.49$ | 0.54 | 0.54 | 0.87 | 0.92 | 0.76 | 0.54 |

The release is the last frame flagged stationary and the times are relative to $T_0$. Tracks on the ground is the median of `of_frame.csv` over $[-2, -1]$ s.

The table separates three phases, each with its own defect.

1. Between the release and the first coarse installation, about 1 s in every run, the window shrinks the keyframe trajectory against its IMU (§14.6). The stationary detector released within 0.1 to 0.2 s of the motion in every run (§14.1, §14.2), the IMU and its timing are consistent with the truth, and the scene's texture does not decide the outcome, since the best take-offs saw 34 and 137 tracks on the ground and the worst 295 and 297.
2. At the first coarse installation the outcome divides by class. The two fast take-offs freed the scale at the first job and recovered, $R[-1, 2]$ of 0.87 and 0.90. The slow and mid take-offs held the scale for 2.1 to 7.0 s more and lost it, $R[-1, 2]$ of 0.13 to 0.30. The four that held recovered a near correct scale between 5 and 10 s only through the later released steps, $R[5, 10]$ of 1.09 to 1.38, overshooting in two.
3. Over the rest of the coarse phase and after it, every flight lost accuracy, $R[10, 20]$ of 0.47 to 0.98. In the fast flights the coarse job's growing span re-decided a correct scale, with steps alternating in sign and, in `17-33-14`, a final step of $-1.32$ (§14.5, §14.7). After the fold the window drifts in constant velocity flight and $\mathbf{T}_{mw}$ carries the mapper's collapse into the output (§14.5).

The order of the fixes the flights support is therefore the interval before the first coarse installation (§14.6), then a coarse phase that ends, or stops re-deciding, once the scale has converged and that bounds its step and its span (§14.5 item 1, §14.7, §11 item 2), and then the output's transform and the mapper (§8, §9.1).


### 14.9 The coarse phase changes of Change 11

Following §14.6 to §14.8, Change 11 of `../plans/stationary_warm_start.md` added five keys, inert at their defaults, and set them in the SITL configuration as follows.

| Key | SITL | Evidence |
|---|---|---|
| `vio_gs_dm_coarse_min_keyframes` | 3 | the first job ran 1.0 to 1.1 s after the release with six keyframes (§14.6), three bring it to roughly 0.3 to 0.5 s, inside the take-off's acceleration |
| `vio_gs_dm_coarse_max_keyframes` | 30 | the alternating steps of `17-33-14` began to grow past about 42 spans (§14.7) |
| `vio_gs_dm_coarse_step_max` | 0.1 | the fast take-offs' first released steps were $+0.03$ to $+0.08$, the slow take-offs' $-0.73$ to $-1.73$ and $+1.40$ (§14.8) |
| `vio_gs_dm_coarse_converge_step`, `vio_gs_dm_coarse_converge_count` | 0.01, 5 | every released step of `17-05-43` and `17-33-14` was within 0.01 from about 2.4 to 2.6 s, so five in a row end the phase at about 3.0 to 3.2 s instead of 10.6 s |

The step limit applies to the block alone, and the velocities keep the estimated scale, so a slow take-off whose window has shrunk is corrected by a ramp of at most 10 % per job rather than in one step, and a wrong first estimate costs at most 10 %. What the change does not address is listed in the plan. The window can still shrink in the shorter interval before the first job, the release test has no hysteresis, and after the phase the free block still wanders in constant velocity flight.


### 14.10 Validation of the take-off changes, `2026-11-25_18-02-27` and `18-05-52`

Two flights were run on 2026-11-25 with Changes 9, 10 and 11 of `../plans/stationary_warm_start.md` and the SITL values of §14.9 (3, 30, 0.1, 0.01, 5). Both are fast take-offs, 3.7 m/s at 2 s, so the slow class remains untested.

| Quantity | `18-02-27` | `18-05-52` | Before Change 11 |
|---|---|---|---|
| Release to first coarse install (s) | 0.55 | 0.58 | 1.0 to 1.1 (§14.6) |
| First free install (s after $T_0$) | 0.26 | 0.26 | 0.43 to 0.54 in the fast class |
| Largest applied coarse step (log) | 0.087 | 0.024 | 1.32 (`17-33-14`) |
| End of the coarse phase (s) | 4.67, converged | 3.24, converged | 10.6, at the delay |
| Coarse accelerometer bias (m/s²) | 0.004 to 0.022 | 0.004 to 0.015 | up to 0.43 (`17-33-14`) |
| $R[-1, 2]$, $R[2, 5]$, $R[5, 10]$ | 0.88, 0.88, 0.55 | 0.91, 0.96, 0.92 | 0.87, 0.92, 0.76 (`17-33-14`) |

The take-off behaved as designed in both, and the window's own displacement over 4 s intervals stayed at 0.86 to 1.20 of the truth for the rest of each flight. The first delayed install still shrank the scale, by $-0.055$ and $-0.021$ in log scale (§13.1). Two defects remain. In `18-05-52` the stationary flag changed 13 times on the ground, six single frame drops caused by flow means of 1.55 to 2.44 px against the tolerance of 1.5 px, and each drop ran `ResetPriorToLastState` (six event 3 rows of `vio_prior.csv` between $-2.50$ and $-0.42$ s), discarding the ground keyframes each time, since the start latch closes only after three consecutive misses. The take-off survived it, but the flow stage needs the feature count gate and a debounce of §11 item 3. In `18-05-52` `vio_gravity_scale.csv` has no event 4 row although `vio_prior.csv` shows the gravity and scale block leaving the prior at 8.4 s, so the fold's record was not written.

## 15. Drift after the take-off, the local mapper and $\mathbf{T}_{mw}$ (2026-11-25)

The question was when the local mapper's pose information starts to act on the estimator, which poses are sent to the mapper, and whether the error that accumulates after a good take-off comes from $\mathbf{T}_{mw}$. The flights of §14.10 and the earlier `17-05-43` and `17-33-14` were used, with the window's own state from `vio_state.csv`, written before $\mathbf{T}_{mw}$ (`SqrtKeypointVioEstimator::measure`, `AddVioState` on `frame_states`), and the output from `gt_eval.csv`, written by `Controller` from the state that `measure` returns through `ToMapFrame`.

### 15.1 When the mapper acts and what it receives

The mapper acts on the estimator through two channels. The relative pose rows of the local map (`LocalMapRows2`, pairwise, `vio_local_map_pos_std` 0.15 m and `vio_local_map_rot_std_deg` 0.11° normalised by $n^2$) open with `mpLocalMapOpen` at the first coarse installation that frees the scale, 0.32 s after $T_0$ in both flights. They enter `optimize` only, not the marginalisation, and the visual inertial mapper's poses enter them raw, in its own metric world, since `GetLocalMapPoses` carries poses through the correction log only for the NFR mapper. $\mathbf{T}_{mw}$ is fitted beside the window from `GetGlobalMapPairs`, which returns no pair while the period is active, so it starts at the fold, 9.8 s in `18-02-27` and 8.4 s in `18-05-52`, and from then on `ToMapFrame` applies it to the published state, the visualisation, the controller's pose and every keyframe sent to the mapper. `PublishKeyframe` sends the window's newest state and pose as `ToMapFrame` of the window values, with the IMU samples since the previous keyframe, and `LocalMapperVI` uses the pose only for its first keyframe and when the inertial chain is broken (§8 item 2).

### 15.2 The relative pose rows do not drive the window's drift

Over every frame with at least two pairs, the correlation between the window to map scale gap and the change of the window's log displacement ratio over the following second was $+0.21$, $-0.08$, $-0.10$ and $-0.29$ in `18-02-27`, `18-05-52`, `17-33-14` and `17-05-43`, and when the map was more than 10 % shorter than the window the window's ratio rose rather than fell in three of the four flights. With the rows carrying 0.1 % to 2 % of the window's curvature on the scale (§7), no pull of the map's scale on the window is measurable.

### 15.3 The window's own drift is mostly heading

The window's yaw error relative to the start grew from about 0° at 1 s to $+4.6$ to $+5.1$° by 4 s in `18-02-27` and $+3.5$° in `18-05-52`, during the coarse phase and before $\mathbf{T}_{mw}$ existed, and then decayed slowly to $+2.4$ to $+3.2$° by 14 s, while the tilt error stayed at 0.1 to 0.7°. The gyroscope's $z$ bias reached only 0.002 to 0.006 rad/s, 0.6° over the 2 s of the growth, so the bias does not explain it, and its cause is open. Over 4 s intervals of about 17 m of path a heading error of 3° accounts for about 0.9 m of the window's displacement error of 0.9 to 2.4 m per interval.

### 15.4 $\mathbf{T}_{mw}$ doubles the error of the output

Rebuilding the output as $\mathbf{T}_{mw}$ applied to the window's position reproduced `gt_eval.csv` exactly, 0 mismatches above 5 cm in 8,395 frames. The position error over the flight was as follows, the gated variants holding $\mathbf{T}_{mw}$ at its last value whenever the window to map scale gap exceeded the threshold, and the last applying only the yaw of $\mathbf{T}_{mw}$.

| Run | Window, RMS (max) | Output with $\mathbf{T}_{mw}$ | Gated at $|$gap$|$ 0.10 | Gated at 0.05 | Yaw of $\mathbf{T}_{mw}$ only |
|---|---|---|---|---|---|
| `18-02-27` | 2.30 (6.14) | 8.34 (22.65) | 6.52 (12.14) | 6.47 (12.14) | 2.30 (6.14) |
| `18-05-52` | 6.69 (11.43) | 14.32 (35.36) | 13.93 (19.49) | 13.93 (19.86) | 7.67 (12.38) |
| `17-33-14` | 50.37 (63.12) | 66.38 (177.76) | 44.46 (165.79) | 39.01 (72.22) | 50.44 (63.32) |
| `17-05-43` | 13.49 (21.53) | 63.60 (146.77) | 54.13 (95.94) | 54.14 (95.94) | 13.49 (21.53) |

In every flight the output was worse than the window by a factor of 1.3 to 4.7. In `18-02-27` the window came within 0.2 to 0.6 m of the truth from 28 to 44 s while the output stayed 5 to 8 m off, because $\mathbf{T}_{mw}$ had absorbed a translation of 15 m between 10 and 14 s, when the map fell to 0.47 to 0.51 of the true speed against a window at 0.80 to 0.87, and kept most of it. In `18-05-52` its translation grew from 1 m at 10 s to 11 m at 24 s with the map at 0.66 to 0.83 of the truth. Gating on the scale gap removed part of the error and none of it reliably, because the map's error is not only a scale (§9.1, §14.5). The yaw of $\mathbf{T}_{mw}$, $-1$ to $-2$°, did cancel part of the window's heading error, the output's yaw error being $+0.6$ to $+1.2$° against the window's $+2.5$ to $+3.1$° in the same interval, but that improvement is worth centimetres beside the translation.

The drift that accumulates in the output after a good take-off therefore comes from $\mathbf{T}_{mw}$, which carries the local mapper's unreliable world (§9.1, §13.2, §14.5) into the output and into every keyframe sent back to the mapper, and not from the relative pose rows. The window's own residual drift, 2.3 to 6.7 m RMS in the good flights, is mostly a heading error formed during the coarse phase (§15.3). Until the mapper's scale and shape are reliable and a consistency test can tell which of the two estimates is right, the evidence supports keeping $\mathbf{T}_{mw}$ inactive, which `GetGlobalMapPairs` does when `vio_global_map_drift_pos_std` is 0, so that the output is the window.


## 16. Why the visual inertial mapper collapses (2026-11-25)

The local mapper's scale collapse of §9.1, §14.5 and §15 was traced in `2026-11-25_18-02-27`, `18-05-52` and `17-05-43` from `map_vi_scale.csv`, `map_vi_opt.csv`, `vio_local_map.csv` and the code of `LocalMapperVI` (`src/vi_estimator/local_mapper_vi.cpp`).

### 16.1 How the mapper holds its scale

`LocalMapperVI` holds at most `local_mapper_max_local_map_size` = 30 keyframes, each with pose, velocity and biases, joined by inertial factors integrated from the estimator's raw samples. Culling removes a keyframe and merges its two intervals up to `local_mapper_vi_max_imu_span_s` = 3 s, with no marginalisation, so a culled keyframe leaves no information behind. `Optimise` runs five Levenberg-Marquardt iterations with the oldest keyframe's position and yaw held. Before each optimisation `RescaleMap` scales every camera centre about the oldest one, every velocity by $s$ and every inverse distance by $\frac{1}{s}$, which leaves the monocular visual cost unchanged, minimises the inertial cost in closed form over $s$, and applies the step whenever $s > 0$ and the conditional variance of the log scale is at most `vio_gs_dm_coarse_scale_var` = 0.1. Nothing else ties the map's scale to anything. At constant velocity the inertial factors carry no scale information (§4.6), so the scale is held only by what the map's 30 keyframes happen to contain.

### 16.2 The closed form step, a quarter to most of the shrink

Comparing the change of the log scale gap between map and window with the sum of the applied log scale steps over the same interval:

| Run, interval (s) | Change of $\ln$(map / window) | Sum of applied $\ln s$ | Cycles | Median $|\ln s|$ | Median $\sigma$ of $\ln s$ |
|---|---|---|---|---|---|
| `18-02-27`, 1 to 6 | $-0.234$ | $-0.059$ | 26 | 0.0012 | 0.0173 |
| `18-02-27`, 6 to 13 | $-0.408$ | $-0.125$ | 21 | 0.0056 | 0.0163 |
| `18-02-27`, 40 to 50 | $-1.393$ | $-1.146$ | 30 | 0.0027 | 0.1877 |
| `18-05-52`, 6 to 13 | $-0.252$ | $-0.064$ | 22 | 0.0029 | 0.0162 |
| `18-05-52`, 10 to 20 | $-0.172$ | $-0.072$ | 30 | 0.0027 | 0.0166 |
| `17-05-43`, 10 to 20 | $-0.262$ | $-0.078$ | 30 | 0.0023 | 0.0141 |

In steady flight every step was a fifth to a third of its own standard deviation, statistically noise, yet it was applied, and the steps leaned negative and compounded to 25 to 35 % of the shrink. Between 40 and 50 s of `18-02-27` the variance rose to 0.03 to 0.09, still below the gate, and steps of 0.74 and 0.68 were applied with a standard deviation of 0.19, making up 82 % of a collapse to 0.13 of the true speed. In `18-02-27` the step also fired at $-0.11$ s with 0.743 and at 0.05 s with 0.937, a 30 % shrink within 0.3 s of lift-off. The gate uses the conditional variance with the biases held, which §10.6.4 Step 4 of `../plans/vio_abs_pose_fix.md` already noted cannot see a bias error.

### 16.3 The bundle adjustment, the remainder

The rest of the shrink happened inside `Optimise`. Its visual cost grew with the landmark database from about 160 landmarks and 7,500 at 2 s to 2,700 landmarks and 17,000 at 31 s in `18-02-27`, 50 to 100 times the inertial cost of 25 to 330, so the map is shaped by its monocular vision, whose scale is free, and by inertial factors that at constant velocity cannot fix it. The map's speed recovered or overshot whenever the vehicle accelerated, to 2.0 to 5.1 of the truth in the deceleration at 13.7 to 15 s and 33 to 34 s of `18-02-27`, which is the signature of a scale held by nothing but the excitation of the moment. In the steady 6 m/s flight of 26 to 30 s the map and the window speeds of `vio_local_map.csv` both read 0.05 to 0.07, with one pair, because those speeds are averaged over the few keyframes the two share, so `map_speed` is not a reliable measure when `pairs` is small.

### 16.4 The fix

Change 8 of `../plans/local_mapper_vislam.md` gates and limits the closed form step, applying it only when it is at least `local_mapper_vi_scale_min_sigmas` = 2 standard deviations and limiting it to `local_mapper_vi_scale_step_max` = 0.05 in log scale, and adds a prior of `local_mapper_vi_vel_prior_std` = 0.3 m/s tying every keyframe's velocity to the estimator's, rotated into the map's world, in both `Optimise` and the quadratic of `RescaleMap`. On the steps logged, the 2σ gate would have passed 3 of the 193 applied steps of `18-02-27` (0.743 and 0.937 at take-off and 1.033 at 14.7 s), 2 of 409 in `18-05-52` and 19 of 302 in `17-05-43`, most of them the upward recovery of 1.05 to 1.22 at 28 to 31 s that followed the collapse there, which the limit of 0.05 would have slowed. It would have refused every step of 40 to 50 s of `18-02-27`, and the limit would have cut the take-off step of 0.743 to 0.951. The velocity prior replaces, in constant velocity flight, the scale information that the mapper's inertial factors lack and its culling discards, at the cost of making the map's scale follow the window's there. The window's speed stayed within 0.86 to 1.20 of the truth over 4 s intervals in the validated flights (§15.4), against 0.13 to 5.1 for the map. Not yet flown.


### 16.5 How ORB-SLAM3 holds the scale of its local map

Read on 2026-11-25 in `/ws/ros_ws/src/slam/orb_slam3/src/LocalMapping.cc` and `Optimizer.cc`. ORB-SLAM3 neither marginalises nor lets its local inertial bundle adjustment move the scale freely. Four mechanisms combine.

1. The scale is estimated globally and on a schedule. The inertial only initialisation (`InitializeIMU`, §10.2) is followed by two full visual inertial bundle adjustments with relaxing bias priors when the map's motion time `mTinit` passes 5 s and 15 s (`LocalMapping.cc:214-237`), and for a monocular map by `ScaleRefinement` at 25, 35, 45, 55, 65 and 75 s while the map holds at most 200 keyframes (`:243-251`). `ScaleRefinement` (`:1443`) solves an inertial only problem for one scale and gravity direction over the whole keyframe chain and applies it with `ApplyScaledRotation` only when $|s - 1| > 0.002$ (`:1489`). `mTinit` advances only for keyframes whose camera moved more than 5 cm (`:132-136`).
2. The local inertial bundle adjustment (`Optimizer::LocalInertialBA`, `Optimizer.cc:2385`) optimises a temporal window of the newest `Nd` keyframes, 10, or 25 when tracking has many inliers (`:2389-2396`). The keyframe just before the window is fixed in pose, velocity, gyroscope bias and accelerometer bias (`:2437`, `:2573-2588`), and its inertial edge into the window is kept with its information multiplied by $10^{-2}$ and a Huber kernel, "to avoid accumulating error due to fixing variables" (`:2643`). That fixed metric velocity is a hard scale anchor for the window.
3. Every keyframe outside the window that observes one of the window's map points, up to `maxFixKF` = 200 (`:2483`), enters with its pose fixed. Since the map points are shared, the old metric geometry of those fixed poses constrains the window's scale through vision as well.
4. The map is persistent. Keyframes leave only through redundancy culling, which merges the inertial preintegration into the next keyframe (`MergePrevious`) only when the gap stays under 3 s, or 0.5 s before inertial initialisation, never within the last `Nd` keyframes or the newest two (`LocalMapping.cc:1024-1050`).

So in ORB-SLAM3 the local map's scale can change only through the scheduled global steps, and between them it is conditioned on the fixed past. Basalt's `LocalMapperVI`, by contrast, deletes culled keyframes, holds only the oldest keyframe's position and yaw (four directions, scale free), and lets `RescaleMap` and the bundle adjustment move the scale at every cycle. Conditioning on fixed variables is overconfident, which ORB-SLAM3 offsets by down weighting the edge to the fixed keyframe, while marginalisation keeps a consistent but linearised prior. Both preserve the scale information of the departed keyframes.


## 17. Handing the scale from the estimator to an ORB-SLAM3 style local map (2026-11-25)

The question was whether $\mathbf{T}_{mw}$ can start at the first coarse optimisation, whether the coarse phase ends before the mapper's window of 25 keyframes fills, and whether the map should take its scale from the estimator's window until the map is mature, as ORB-SLAM3's map takes its scale from its own inertial initialisation.

### 17.1 The timeline of the validated flights

| Event (s after $T_0$) | `18-02-27` | `18-05-52` |
|---|---|---|
| stationary release | $-0.44$ | $-0.48$ |
| first coarse job that frees the scale | 0.26 | 0.26 |
| mapper holds 10 / 25 keyframes after the release | 1.16 / 3.64 | 1.00 / 3.34 |
| coarse phase converged and ended | 4.67 | 3.24 |
| 10th / 25th mapper keyframe seeded after that end | 7.72 / 12.68 | 5.74 / 10.60 |
| fold, $\mathbf{T}_{mw}$ starts | 9.80 | 8.40 |

The mapper takes a keyframe every 0.33 s, so a window of 25 fills about 3.5 s after the release, before or with the coarse convergence, and holds only keyframes seeded after it 10.6 to 12.7 s after $T_0$. Most keyframes of the first windows were seeded while the coarse jobs were still changing the window's scale by up to 9 % per install (§14.10), so a map that keeps its own world from its first keyframe (`plans/vio_abs_pose_fix.md` §10) holds keyframes of several scales.

### 17.2 Compute against real time

`vio_imu_ingest.csv` gives a wall rate of 55.8 Hz against a stamp rate of 167.5 Hz, so the simulator ran at 0.32 to 0.33 of real time and a keyframe period of 0.33 s of simulated time took about 1.0 s of wall time. The mapper was busy for a median of 554 and 835 ms per cycle (`total` less `queue_wait` of `map_cycle_timing.csv`, p95 1,162 and 1,654 ms), of which the two optimisation passes took 525 and 788 ms. At real time the keyframe period is 330 ms, so the present mapper is 1.7 to 2.5 times too slow at the median and 3.5 to 5 times at p95. Any anchors must therefore fit inside a cheaper optimisation, not be added to the present one.

### 17.3 What other systems do, read on 2026-11-25

VINS-Mono [1] keeps a 4 DoF pose graph of $x$, $y$, $z$ and yaw, "Since our visual-inertial setup renders roll and pitch angles fully observable" (§VIII). Its sequential edges take their value "directly from VIO" (§VIII-A-1, eq. 27), roll and pitch are "obtained directly from monocular VIO" (§VIII-B, eq. 28), the optimisation is over $p$ and $\psi$ only (eq. 29), and scale and gravity are estimated only at initialisation (§V-B). A keyframe joins the graph "when it is marginalized out from the sliding window" (§VII), and a new segment of the graph is created "Once the monocular VIO is successfully initialized" (§VI-G). The map inherits the odometry's scale and never estimates it, and Basalt's own NFR mapping does the same through relative pose and roll pitch factors recovered from the window's marginalisation prior (`dynamic_marginalisation.md` [3]).

ORB-SLAM3 [2] makes the map the scale authority. It runs visual only SLAM for 2 s at 4 Hz keyframes, then an inertial only MAP estimate of the scale, gravity direction, biases and velocities with "the up-to-scale trajectory estimated by visual SLAM ... taken as constant", applies it by scaling poses, velocities and points and rotating to gravity, and follows with a joint visual inertial optimisation (§V-B). Visual inertial BA runs again "5 and 15 seconds after initialization, converging to 1% scale error", after which "the map is mature". For slow motion, a refinement in which "scale and gravity direction are the only parameters to be estimated", with the biases taken from mapping and fixed, runs "every ten seconds, until the map has more than 100 keyframes" (§V-B), in code until 75 s (`LocalMapping.cc:243-251`, `Optimizer.cc:3391`, poses, velocities and biases fixed). The local map optimises "a sliding window of keyframes and their points", covisible keyframes adding observations "keeping their pose fixed" (§V-C), and tracking optimises "only the states of the last two frames ... while map points remain fixed" (§V-C), so tracking takes the map's scale.

OKVIS2 fixes old poses and speed and bias variables to stay real time, which `dynamic_marginalisation.md` §6.6 showed sound only for states already well determined, the bias information of a fixed state at take-off being up to $10^5$ times that of its marginal.

Two families follow. In the first, VINS-Mono, Basalt's NFR mapping and OKVIS2, the map inherits the odometry's scale and gravity and corrects only the four unobservable directions. In the second, ORB-SLAM3, the map initialises and refines scale and gravity itself and the tracker follows it. Both start their map corrections only after the inertial initialisation has converged.

### 17.4 Conclusions for Basalt

1. $\mathbf{T}_{mw}$ cannot usefully start at the first coarse optimisation. Before the coarse phase converges, each installation changes the window's world by a similarity, which a translation and yaw cannot follow (`plans/vio_abs_pose_fix.md` §10), and a map that follows those corrections equals the window by construction, so $\mathbf{T}_{mw}$ would carry no information. The earliest sound start is the coarse convergence, which is where VINS-Mono and ORB-SLAM3 start their map corrections, at their initialisation.
2. The map should take the window's scale and gravity until the coarse phase converges, by applying every correction of the gravity and scale log to the whole map, which `LocalMapperVI::ApplyGravityScaleCorrection` did before `plans/vio_abs_pose_fix.md` §10 removed it. Before the take-off changes of §14 the window's corrections were wrong as often as right (§13.1) and the map that followed them failed with the window (§13.2), which is why it was removed. With the take-off validated (§14.10), the coarse corrections now converge on the window's correct scale, and following them is the role ORB-SLAM3's inertial initialisation plays for its map.
3. The delayed phase after convergence should not continue moving the window's scale. Its installs were no better than chance (§13.1) and the first one shrank a correct scale by 2.1 to 5.7 % in every validated or fast flight (§14.5, §14.10). Folding at convergence ends the window's scale estimation at 3.2 to 4.7 s instead of 8.4 to 9.8 s, and hands the scale to the map, which from then on holds it by conditioning its window on fixed keyframes, as ORB-SLAM3's mature map does.
4. A scheduled scale and gravity refinement of the map, ORB-SLAM3's `ScaleRefinement`, is the map's only mechanism to correct a scale error after maturity, but its value here is unmeasured, the motion of these flights carries little inertial scale information (§16.2), and a map side step must reach the window, as ORB-SLAM3's `UpdateFrameIMU` brings it to tracking, which needs a new correction path into the estimator after the fold. It belongs in a second phase, after flights of the first.
5. Fixing the previous keyframe's velocity and biases before maturity is overconfident (`dynamic_marginalisation.md` §6.6). Before maturity the previous keyframe should be fixed in pose only, its velocity and biases free under their random walk, and fully fixed afterwards, which plays the role of ORB-SLAM3's robust kernel on every inertial edge before its second inertial initialisation (`bRecInit`).


## 18. Comparison of code versions over the existing runs, and the replay harness (2026-11-25)

The container had no ROS, `colcon`, `cmake`, Eigen or OpenCV on 2026-11-25, so no replay of a bag could run and the proposed Change 9 of `../plans/local_mapper_vislam.md` was not built. Two scripts were written for the host instead. `scripts/analysis/run_replay_comparison.sh <bag> <runs> <label>=<install space>[:<config>] ...` replays a bag sequentially through each build on its own `ROS_DOMAIN_ID`, stops each run by SIGINT after the bag's duration plus 40 s, and writes a manifest of the new log directories. `scripts/analysis/compare_variants.py`, which needs only `numpy` and runs in the container, computes per run metrics for every feature and prints the median and interquartile range per group, either from such a manifest or, with `--since`, from every run with ground truth grouped by code version read from `config.json` (`A_master` without `local_mapper_type`, `B_VI_pre10` with the fold settle keys, `C_VI_post10`, `E_wt_coarse_limits` with Change 11's keys, `F_wt_mapper_gate` with Change 8's) and, with `--by-class`, by take-off class. Each run is cut at a ground truth anomaly, a jump faster than 30 m/s or a height more than 1 m below the start, which a crash or a simulator reset produces, and every record is cut at the same time. `/ws/data/telemetry_72` lasts 452 s.

The groups are not like for like. `A_master fast` is mostly replays of one bag, `telemetry_72`, while the others are live flights of different missions, so the table below separates the features rather than ranks the versions. The full table, written on 2026-11-25 to `/ws/logs/slam_compare_existing_table.md` with the per run values in `/ws/logs/slam_compare_existing_runs.csv`, follows.

Median and interquartile range per group, from 135 runs.

| Feature | Metric | A_master fast (n=83) | A_master mid (n=20) | A_master slow (n=8) | B_VI_pre10 fast (n=3) | B_VI_pre10 mid (n=2) | B_VI_pre10 slow (n=5) | C_VI_post10 fast (n=3) | C_VI_post10 mid (n=3) | C_VI_post10 slow (n=5) | E_wt_coarse_limits fast (n=2) | F_wt_mapper_gate mid (n=1) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Run | `t_end` | 146 [146, 146] | 90.2 [89.9, 161] | 50.5 [50.4, 50.8] | 147 [105, 148] | 119 [104, 135] | 51.8 [46.5, 52.1] | 123 [97.2, 137] | 62.9 [60, 93.4] | 48.9 [46.3, 50.6] | 105 [82.6, 128] | 145 |
|  | `truncated` | 0 [0, 0] | 0 [0, 0.25] | 0 [0, 0.25] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0] | 0 [0, 0.5] | 0 [0, 0.5] | 1 [0, 1] | 0 [0, 0] | 1 |
| Take-off detection | `flag_changes_before_T0` | 0 [0, 0] | 2 [2, 2.5] | 4 [2, 4.5] | 2 [2, 2] | 1 [0.5, 1.5] | 2 [0, 2] | 2 [2, 2] | 2 [2, 2] | 2 [2, 2] | 7 [4.5, 9.5] | 2 |
|  | `ground_resets` | 0 [0, 0] | 1 [1, 1.25] | 2 [1, 2.25] | 1 [1, 1] | 0.5 [0.25, 0.75] | 1 [0, 1] | 1 [1, 1] | 1 [1, 1] | 1 [1, 1] | 3.5 [2.25, 4.75] | 1 |
|  | `release_s` | -0.792 [-3.92, -0.729] | -3.34 [-3.39, -0.911] | -1.27 [-1.27, -1.07] | -0.786 [-0.786, -0.748] | -0.951 | -1.11 [-1.15, -1.09] | -0.558 [-0.6, -0.524] | -0.732 [-0.894, -0.66] | -0.927 [-1.04, -0.828] | -0.459 [-0.469, -0.448] | -0.423 |
| Coarse phase | `first_coarse_after_release_s` | 1.78 [1.78, 1.78] | 1.06 [0.979, 1.06] | 1.06 [1.01, 1.07] | 1.05 [1.04, 1.05] | 0.986 [0.979, 0.994] | 0.996 [0.951, 1.02] | 1.02 [1.01, 1.02] | 1.02 [1.01, 1.04] | 1.02 [1.02, 1.06] | 0.566 [0.556, 0.575] | 0.588 |
|  | `first_free_coarse_s` | 0.321 [0.168, 1.25] | 0.292 [-0.042, 2.52] | 4.05 [3.22, 4.58] | 0.264 [0.264, 0.29] | 1.14 [0.677, 1.61] | 3.5 [2.76, 4.48] | 0.459 [0.414, 0.498] | 2.4 [1.41, 2.57] | 5.66 [4.41, 6.42] | 0.263 [0.262, 0.263] | 0.327 |
|  | `coarse_applied_step_max` | 1.11 [0.621, 1.38] | 0 [0, 0.306] | 1.25 [0.493, 1.59] | 0.25 [0.25, 0.633] | 0.741 [0.619, 0.862] | 0.863 [0.528, 1.01] | 1.32 [0.831, 1.32] | 1.4 [0.742, 1.52] | 1.66 [0, 1.73] | 0.0556 [0.0398, 0.0715] | 0.1 |
|  | `coarse_end_s` | 6.62 [6.62, 6.62] | 7.32 [7.09, 9.64] | 9.54 [9.36, 9.62] | 9.76 [9.76, 10.1] | 7.99 [6.98, 8.99] | 9.5 [6.76, 9.73] | 10.6 [10.5, 10.8] | 10.5 [10.4, 10.6] | 10.4 [10, 10.4] | 3.95 [3.6, 4.31] | 10.9 |
|  | `coarse_ba_max` | 0.129 [0.116, 0.206] | 0.367 [0.302, 0.425] | 0.846 [0.44, 1.68] | 0.0423 [0.0423, 0.354] | 0.202 [0.155, 0.248] | 0.31 [0.198, 0.352] | 0.427 [0.39, 0.656] | 0.718 [0.388, 1.12] | 0.379 [0.241, 1.05] | 0.0182 [0.0164, 0.02] | 0.293 |
|  | `coarse_bg_max` | 0.00706 [0.00672, 0.00749] | 0.00882 [0.00738, 0.0104] | 0.0323 [0.00871, 0.0448] | 0.00665 [0.00665, 0.00895] | 0.0117 [0.0108, 0.0126] | 0.0175 [0.0126, 0.024] | 0.0106 [0.00913, 0.0251] | 0.0524 [0.028, 0.0536] | 0.0114 [0.00562, 0.0182] | 0.00733 [0.00732, 0.00734] | 0.00732 |
|  | `coarse_cost0_max` | 488 [467, 641] | 666 [562, 907] | 7375 [2841, 13657] | 382 [382, 498] | 516 [481, 550] | 1568 [743, 4399] | 1207 [857, 1428] | 6094 [3208, 8196] | 5257 [2482, 5592] | 137 [122, 151] | 5492 |
|  | `first_delayed_step` | -0.00991 [-0.0111, 0.00122] | 0.00826 [-0.00931, 0.0115] | -0.028 [-0.086, 0.00791] | -0.0192 [-0.0192, -0.00656] | -0.0154 [-0.0222, -0.00866] | -0.00889 [-0.0444, -0.00223] | -0.00267 [-0.0272, 0.31] | -0.0336 [-0.0453, -0.0187] | 0.000992 [-0.00389, 0.00123] | -0.038 [-0.0465, -0.0295] | -0.0412 |
|  | `period_end_s` | 49.9 [34.5, 66.1] | 63.5 [47.6, 77.9] | 50.7 [48.1, 50.9] | 19.2 [19.2, 41.7] | 83.5 [81.2, 85.8] | 46.5 [36.5, 51.8] | 15.7 [15.6, 15.8] | 15.6 [15.5, 15.6] | 15.1 [11.5, 15.5] | 9.05 [8.7, 9.39] | 15.9 |
| Window scale | `R_win[-1,2]` | 0.895 [0.808, 0.895] | 0.418 [0.375, 0.548] | 0.326 [0.179, 0.421] | 0.865 [0.634, 0.865] | 0.62 [0.478, 0.763] | 0.27 [0.228, 0.383] | 0.82 [0.774, 0.847] | 0.295 [0.277, 0.597] | 0.193 [0.173, 0.244] | 0.893 [0.885, 0.902] | 0.889 |
|  | `R_win[2,5]` | 0.97 [0.966, 0.971] | 0.489 [0.4, 0.695] | 0.216 [0.14, 0.286] | 0.989 [0.984, 1.14] | 1.01 [0.986, 1.03] | 0.837 [0.666, 0.917] | 1.08 [1, 1.21] | 0.957 [0.721, 1.04] | 0.141 [0.128, 0.207] | 0.921 [0.9, 0.942] | 0.98 |
|  | `R_win[5,10]` | 0.973 [0.973, 0.99] | 0.539 [0.43, 0.92] | 0.482 [0.252, 0.765] | 0.937 [0.935, 0.951] | 1.01 [1.01, 1.02] | 1.21 [1.01, 1.38] | 0.958 [0.86, 0.977] | 1.09 [1, 1.16] | 0.154 [0.102, 1.26] | 0.945 [0.934, 0.956] | 0.756 |
|  | `R_win[10,20]` | 0.978 [0.976, 0.987] | 0.784 [0.62, 0.97] | 0.746 [0.347, 0.91] | 0.968 [0.951, 0.999] | 0.795 [0.699, 0.89] | 0.937 [0.926, 1.03] | 0.844 [0.551, 0.855] | 0.959 [0.886, 1.36] | 0.918 [0.683, 1.01] | 0.997 [0.936, 1.06] | 0.818 |
|  | `win_4s_abs_log_ratio_med` | 0.0338 [0.0286, 0.041] | 0.198 [0.0303, 0.53] | 0.644 [0.14, 1.52] | 0.055 [0.0434, 0.0699] | 0.199 [0.118, 0.281] | 0.0804 [0.0739, 0.121] | 0.0755 [0.0738, 0.112] | 0.0958 [0.0931, 0.202] | 0.278 [0.225, 0.652] | 0.108 [0.0947, 0.122] | 0.0823 |
|  | `win_ba_max` | 0.139 [0.116, 0.296] | 0.398 [0.302, 0.439] | 0.846 [0.464, 1.68] | 0.0705 [0.0564, 0.368] | 0.268 [0.256, 0.281] | 0.31 [0.198, 0.352] | 0.427 [0.39, 0.656] | 0.718 [0.453, 1.12] | 0.379 [0.241, 1.11] | 0.0639 [0.0595, 0.0682] | 0.293 |
| Window attitude | `win_yaw_err_5s` | 4.96 [4.95, 5.1] | 4.89 [3.73, 5.13] | 3.58 [2.85, 3.89] | 4.94 [3.84, 5.18] | 5.68 [5.54, 5.81] | 5.32 [3.39, 6.15] | 4.82 [4.04, 5.94] | 8.96 [7.35, 11.6] | 0.965 [0.653, 1.09] | 4.19 [3.9, 4.47] | 2.81 |
|  | `win_yaw_err_15s` | 4.62 [4.6, 4.64] | 4.25 [3.87, 4.33] | 4.54 [4, 7.37] | 2.8 [2.8, 2.85] | 5.02 [4.93, 5.1] | 2.12 [1.73, 4.48] | 3.53 [3.17, 3.92] | 6.4 [4.86, 7.44] | 3.49 [2.49, 4.42] | 2.64 [2.62, 2.65] | 2.84 |
|  | `win_tilt_err_5s` | 0.398 [0.343, 0.422] | 0.69 [0.555, 0.804] | 1.44 [0.939, 7.3] | 0.308 [0.303, 0.741] | 1.16 [0.799, 1.53] | 2.74 [1.62, 6.32] | 0.313 [0.307, 3.57] | 15.2 [7.91, 16.8] | 1.17 [1.09, 1.4] | 0.409 [0.388, 0.43] | 0.113 |
| Window accuracy | `win_err_rms` | 3.88 [3.72, 4.48] | 13.5 [8.15, 36] | 9.69 [8.59, 11.1] | 7.35 [4.59, 9.8] | 7.14 [6.26, 8.01] | 3.86 [2.13, 5.52] | 12.3 [8.63, 31.3] | 12.6 [9.34, 13] | 5.18 [4.05, 11] | 4.77 [3.52, 6.01] | 18.9 |
|  | `win_err_max` | 8.57 [8.25, 11.6] | 38.1 [22.1, 79.8] | 17.2 [12.1, 19.3] | 9.94 [7.83, 16.2] | 22.4 [18.1, 26.7] | 7.23 [5.06, 7.52] | 26.6 [17.5, 44.9] | 21.5 [15.1, 22.4] | 16.1 [7.2, 21.2] | 10.8 [8.47, 13.1] | 22.2 |
| Output accuracy | `R_out[-1,2]` | 0.895 [0.808, 0.895] | 0.418 [0.375, 0.548] | 0.326 [0.179, 0.421] | 0.865 [0.634, 0.865] | 0.62 [0.478, 0.763] | 0.27 [0.228, 0.383] | 0.82 [0.774, 0.847] | 0.295 [0.277, 0.597] | 0.193 [0.173, 0.244] | 0.893 [0.885, 0.902] | 0.889 |
|  | `R_out[2,5]` | 0.97 [0.966, 0.971] | 0.489 [0.4, 0.695] | 0.216 [0.14, 0.286] | 0.989 [0.984, 1.14] | 1.01 [0.986, 1.03] | 0.837 [0.666, 0.917] | 1.08 [1, 1.21] | 0.957 [0.721, 1.04] | 0.141 [0.128, 0.207] | 0.921 [0.9, 0.942] | 0.98 |
|  | `R_out[5,10]` | 0.973 [0.973, 0.99] | 0.539 [0.43, 0.92] | 0.482 [0.252, 0.765] | 0.937 [0.935, 0.951] | 1.01 [1.01, 1.02] | 1.21 [1.01, 1.38] | 0.958 [0.86, 0.977] | 1.09 [1, 1.16] | 0.154 [0.102, 1.26] | 0.737 [0.645, 0.828] | 0.756 |
|  | `R_out[10,20]` | 0.978 [0.976, 0.987] | 0.784 [0.62, 0.97] | 0.746 [0.347, 0.91] | 0.968 [0.951, 0.999] | 0.795 [0.699, 0.89] | 0.937 [0.926, 1.03] | 0.535 [0.284, 0.545] | 0.584 [0.526, 0.592] | 0.806 [0.574, 1.02] | 0.934 [0.797, 1.07] | 0.871 |
|  | `sim3_scale_30s` | 1.02 [1.01, 1.02] | 1.1 [1.02, 1.37] | 1.22 [0.764, 1.79] | 1.04 [1.01, 1.06] | 1.03 [1.02, 1.05] | 0.922 [0.917, 0.938] | 1.38 [1.2, 1.48] | 1.16 [1.04, 1.43] | 0.953 [0.818, 2.31] | 1.23 [1.23, 1.23] | 1.15 |
|  | `sim3_rms_30s` | 0.472 [0.451, 0.662] | 5.1 [1.39, 7.51] | 2.87 [1.17, 4.32] | 0.474 [0.471, 0.535] | 3.26 [2.1, 4.43] | 0.767 [0.746, 1.09] | 17.1 [12.8, 20.3] | 10.8 [9.19, 14.5] | 4.14 [1.82, 5.37] | 3.75 [3.32, 4.19] | 1.27 |
|  | `out_err_rms` | 3.88 [3.72, 4.48] | 13.5 [8.15, 36] | 9.69 [8.59, 11.1] | 7.35 [4.59, 9.8] | 7.85 [7.33, 8.37] | 3.86 [2.13, 5.52] | 31.5 [29.3, 48.8] | 11.8 [10.9, 37.6] | 5.2 [2.79, 13.7] | 44.4 [26.3, 62.4] | 12.3 |
|  | `out_err_max` | 8.57 [8.25, 11.6] | 38.1 [22.1, 79.8] | 17.2 [12.1, 19.3] | 9.94 [7.83, 16.2] | 22.4 [18.1, 26.7] | 7.23 [5.06, 7.52] | 61.8 [56.1, 120] | 23.6 [23.1, 85.2] | 17 [7.2, 21.2] | 135 [79.1, 192] | 16.6 |
|  | `out_err_end` | 2.47 [1.31, 4.15] | 7.19 [3.89, 12.5] | 0.928 [0.421, 3.3] | 5.42 [4.82, 14] | 6.13 [3.78, 8.47] | 3.78 [0.749, 6.4] | 18.9 [14.6, 92.4] | 3.55 [3.54, 67.2] | 6.51 [6.45, 9.89] | 123 [68.4, 178] | 8.69 |
|  | `out_over_win_rms` | 1 [1, 1] | 1 [1, 1] | 1 [1, 1] | 1 [1, 1] | 1.13 [1.07, 1.2] | 1 [1, 1] | 2.56 [1.94, 4.03] | 1.64 [1.29, 3.18] | 1 [0.689, 1] | 7.35 [5.49, 9.22] | 0.653 |
| Local mapper | `map_over_gt_med` | 0.947 [0.938, 0.957] | 0.939 [0.81, 0.958] | 0.252 [0.0797, 0.574] | 0.811 | 0.847 [0.807, 0.887] | 0.83 [0.776, 0.871] | 0.754 [0.603, 0.78] | 0.72 [0.705, 0.791] | 0.748 [0.696, 0.986] | 0.872 [0.859, 0.886] | 0.876 |
|  | `map_abs_log_ratio_med` | 0.276 [0.233, 0.319] | 0.227 [0.0916, 0.382] | 1.42 [0.857, 2.74] | 0.512 | 0.205 [0.175, 0.235] | 0.309 [0.268, 0.367] | 0.356 [0.346, 0.574] | 0.375 [0.262, 0.381] | 0.599 [0.387, 0.826] | 0.187 [0.177, 0.197] | 0.16 |
|  | `gap_abs_med` | 0.00336 [0.00278, 0.00428] | 0.00378 [0.00272, 0.014] | 0.0175 [0.0113, 0.0289] | 0.0295 | 0.131 [0.109, 0.153] | 0.219 [0.129, 0.241] | 0.225 [0.157, 0.587] | 0.509 [0.408, 0.555] | 0.36 [0.236, 0.642] | 1.36 [0.755, 1.97] | 0.0168 |
|  | `gap_within_0.05` | 0.981 [0.973, 0.984] | 0.954 [0.857, 0.997] | 0.734 [0.626, 0.897] | 0.543 | 0.303 [0.294, 0.313] | 0.264 [0.181, 0.395] | 0.0516 [0.042, 0.192] | 0.0444 [0.0244, 0.111] | 0.123 [0.00199, 0.25] | 0.258 [0.244, 0.271] | 0.679 |
| Tmw | `tmw_start_s` | – | – | – | – | 79 | – | 15.7 [15.7, 15.9] | 15.7 [15.5, 15.7] | 15.3 [14.3, 15.6] | 9.1 [8.75, 9.45] | 16 |
|  | `tmw_trans_max` | – | – | – | – | 11 | – | 58.7 [49.2, 139] | 45.5 [34.6, 88.1] | 7.18 [6.97, 40.5] | 130 [73.5, 187] | 13.8 |
|  | `tmw_trans_end` | – | – | – | – | 8.65 | – | 12.6 [11.9, 109] | 16.3 [12, 64.6] | 6.92 [6.41, 13.4] | 121 [67, 175] | 13.8 |
| Compute | `sim_over_real` | 0.333 [0.333, 0.333] | 0.333 [0.333, 0.333] | 0.333 [0.333, 0.333] | 0.333 [0.328, 0.333] | 0.325 [0.324, 0.325] | 0.328 [0.328, 0.329] | 0.324 [0.324, 0.324] | 0.325 [0.324, 0.325] | 0.327 [0.325, 0.328] | 0.326 [0.325, 0.326] | 0.325 |
|  | `vio_measure_ms_med` | 16.1 [15.2, 16.7] | 19.7 [15, 26.7] | 11.6 [9.11, 12.6] | 24.3 [20.7, 29.5] | 27.7 [24.9, 30.5] | 10.8 [8.4, 11.2] | 33.8 [28.4, 36.8] | 25 [22, 31.8] | 11.6 [11.4, 13] | 23.5 [20.2, 26.8] | 22.7 |
|  | `vio_measure_ms_p95` | 34.7 [32.4, 37] | 40.3 [25.4, 68.3] | 22.3 [17.8, 27.3] | 1136 [603, 1379] | 123 [122, 123] | 46.1 [45.4, 49.8] | 106 [98.5, 112] | 92.9 [88.1, 109] | 57.2 [56, 59.3] | 98.1 [90.2, 106] | 97.3 |
|  | `map_busy_ms_med` | 286 [271, 295] | 284 [176, 327] | 74 [70.1, 101] | 1083 [1007, 1116] | 882 [767, 997] | 503 [402, 585] | 928 [855, 955] | 774 [717, 838] | 611 [573, 691] | 695 [624, 765] | 1057 |
|  | `map_busy_ms_p95` | 487 [472, 515] | 508 [375, 716] | 217 [155, 272] | 1646 [1541, 1661] | 2008 [1938, 2079] | 986 [977, 1010] | 1566 [1440, 1588] | 1421 [1340, 1643] | 862 [829, 1022] | 1408 [1285, 1531] | 1767 |
|  | `map_rt_load_med` | 1.83 [1.74, 1.89] | 1.82 [1.13, 2.09] | 0.475 [0.443, 0.641] | 6.68 [4.83, 6.83] | 2.69 [2.37, 3.02] | 1.55 [1.26, 1.79] | 2.81 [2.6, 2.89] | 2.41 [2.22, 2.58] | 1.89 [1.78, 2.66] | 2.13 [1.92, 2.34] | 3.17 |
| Prior | `prior_full_cost_max` | – | – | – | – | – | – | 3301 | – | 9838 | 670 [368, 971] | 300 |
|  | `prior_pose_dp_max` | – | – | – | – | – | – | 9.33 | – | 3.79 | 15.2 [9.8, 20.6] | 3.1 |


What the table shows, by feature.

1. Take-off. Change 11 brought the first coarse job to 0.57 to 0.59 s after the release from 1.0 to 1.8 s, the largest applied coarse step to 0.06 to 0.1 from 1.1 to 1.7, the end of the coarse phase to 3.6 to 4.3 s from 6.6 to 10.6 s in the fast class, and the coarse accelerometer bias to 0.016 to 0.020 m/s² from 0.13 to 0.85.
2. Window. The fast take-offs reach $R_\text{win}$ of 0.89 and 0.92 over $[-1, 2]$ and $[2, 5]$ s in every version, and the slow class fails in every version that flew it. The window's error over the flight was 3.9 m RMS in master's fast replays and 4.8 m in the fast flights of Change 11. The yaw error at 15 s was 2.6 to 4.6°.
3. Output and $\mathbf{T}_{mw}$. Master has no $\mathbf{T}_{mw}$ and its output is its window. Every working tree version with $\mathbf{T}_{mw}$ multiplied the output's error, a median of 1.6 to 7.4 times the window's, with translations of 46 to 130 m, except the one flight of Change 8, where the output's error was 0.65 of the window's and $\mathbf{T}_{mw}$ stayed under 14 m.
4. Mapper. Master's NFR mapper follows the window, its map to window gap below 0.05 for 95 to 98 % of the samples. The visual inertial mapper without Change 8 stayed within 0.05 for 4 to 26 %, with Change 8 for 68 %.
5. Compute. The simulator ran at 0.32 to 0.33 of real time in every run. The VIO's `measure` took a median of 12 to 34 ms per frame. The mapper's busy time was a median of 286 ms in master and 611 to 1,057 ms in the visual inertial versions, 1.8 and 1.9 to 3.2 times the real time keyframe period of 330 ms.

The replay comparison of master, the working tree and Change 9 ran on 2026-11-25 (`../plans/local_mapper_vislam.md`, Change 9, "Replay comparison of 2026-11-25 and defects found"), and the ablation of the two level architecture that followed, 477 replays on seven bags, is recorded in `vislam_ablation_study.md`. Note, 2026-11-26. This sentence first stated that the comparison remained to be run on the host.


## References

[1] T. Qin, P. Li, S. Shen, "VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator", IEEE Transactions on Robotics 34(4), 2018, arXiv:1708.03852. Sections V and VI read on 2026-11-24 at https://ar5iv.labs.arxiv.org/html/1708.03852.

[2] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, J. D. Tardós, "ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM", IEEE Transactions on Robotics 37(6), 2021. Source read on 2026-11-24 at `/ws/ros_ws/src/slam/orb_slam3/src/LocalMapping.cc` and `Optimizer.cc`.

[3] C. Campos, J. M. M. Montiel, J. D. Tardós, "Inertial-Only Optimization for Visual-Inertial Initialization", IEEE ICRA 2020, arXiv:2003.05766. Read in full on 2026-11-24 at https://ar5iv.labs.arxiv.org/html/2003.05766.

[4] L. von Stumberg, D. Cremers, "DM-VIO: Delayed Marginalization Visual-Inertial Odometry", IEEE Robotics and Automation Letters, 2022, arXiv:2201.04114, as read in `dynamic_marginalisation.md` [2].

[5] L. von Stumberg, V. Usenko, D. Cremers, "Direct Sparse Visual-Inertial Odometry using Dynamic Marginalization", IEEE ICRA 2018, arXiv:1804.05625, as read in `dynamic_marginalisation.md` [1].

References of §17, numbered within that section. [1] is reference [1] above, VINS-Mono, with §V-B, §VI-G, §VII and §VIII to eq. 29 read on 2026-11-25 at https://ar5iv.labs.arxiv.org/html/1708.03852. [2] is reference [2] above, ORB-SLAM3, with §II-B, §V-B, §V-C and §V-D read on 2026-11-25 at https://ar5iv.labs.arxiv.org/html/2007.11898, and the source as cited in §16.5.
