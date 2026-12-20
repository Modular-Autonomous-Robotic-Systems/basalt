# SLAM Drone Configuration Tuning, Ablation of the Front End, the VIO and the Local Mapper (2026-12-03)

This file records an ablation of the hyperparameters of `data/sitl_config_vo.json`, the configuration of the two level visual inertial SLAM that flies on the SITL drone. Its purpose is to find the configuration that gives the lowest and most reliable pose error across four distinct recorded flights, and to show for every single hyperparameter whether changing it helps. The sweep changed one key at a time, replayed each change four times on each of four flights through `basalt_slam_test_recorded.launch.py`, and compared the results with the incumbent configuration. A combination round then adopted the changes that helped, one key at a time, until none of the remaining candidates improved on the incumbent.

The result is that the configuration of `data/sitl_config_vo.json` was already close to a local optimum for the optical flow front end and the VIO window. Two changes helped, switching `vio_marg_lost_landmarks` from true to false in the VIO window and shortening `local_mapper_max_span_s` from 3.3 to 2.0 in the local mapper. Together they lower the mean position error by about 17 percent, lower the local map's shape error by about 39 percent and lower the mapper's 95th percentile busy time by 21 to 35 percent. The two changes are applied in `data/sitl_config_vo.json`. Note, 2026-12-20. This sentence previously named a separate file, `data/sitl_config_vo_tuned.json`, and stated that `data/sitl_config_vo.json` was left unchanged, which held on 2026-12-03 until the user asked for the changes to be made in the code base, after which the separate file was removed.

## 1. Summary of the outcome

The recommended configuration differs from the baseline in exactly two keys.

| Key | Baseline | Recommended | Group |
|---|---|---|---|
| `config.vio_marg_lost_landmarks` | true | false | VIO window |
| `config.local_mapper_max_span_s` | 3.3 | 2.0 | Local mapper |

Its results against the baseline on each flight are listed below. Every number is the mean over four replays, and the replays of a flight agree to within the noise described in section 4.

| Metric | T11 baseline | T11 tuned | T141 baseline | T141 tuned | T140 baseline | T140 tuned | T137 baseline | T137 tuned |
|---|---|---|---|---|---|---|---|---|
| ATE (m) | 9.96 | 8.48 | 3.83 | 4.34 | 6.55 | 3.77 | 5.88 | 4.51 |
| Largest position error (m) | 22.3 | 13.5 | 7.1 | 7.4 | 10.7 | 7.5 | 9.2 | 7.6 |
| Landing error (m) | 7.30 | 10.64 | 4.51 | 3.36 | 5.12 | 3.48 | 3.36 | 1.61 |
| Drift over 100 m of path (percent) | 2.72 | 1.94 | 1.53 | 1.32 | 2.74 | 1.52 | 3.17 | 3.26 |
| Path scale error | 0.026 | 0.015 | 0.009 | 0.003 | 0.026 | 0.005 | 0.024 | 0.025 |
| Local map shape error (m) | 0.686 | 0.342 | 0.180 | 0.124 | 0.370 | 0.227 | 0.395 | 0.258 |
| Local map scale error | 0.051 | 0.031 | 0.042 | 0.032 | 0.042 | 0.031 | 0.061 | 0.060 |
| Mapper busy time, 95th percentile (ms) | 51 | 39 | 56 | 44 | 62 | 40 | 49 | 38 |

The tuned figure for T140 is the cell of the final configuration, in which no replay lost a frame. The cell of the first change alone, `vio_marg_lost_landmarks` false, had one replay of four that lost a single frame and finished at 6.8 m, so a deployment of either configuration can meet that outcome on that flight. The tuned configuration is better on three of the four flights in ATE and on every flight in the local map's shape error and the mapper's busy time. It is worse on T141 by 13 percent in ATE and on T11 by 3.3 m in landing error. The mean ratio of its ATE to the baseline's is 0.83. A reader should treat the T141 and T11 landing results as a cost of the change that the four flights could not remove, since the pipeline is sensitive to small perturbations as section 4 shows.

## 2. The four flights

The four bags are the newest recording of each of the four take-off excitation plans of `/ws/takeoff_excitation3.plan` to `/ws/takeoff_excitation6.plan`. The assignment was made by decoding `/ap/goal_lla` from each bag and matching its waypoints in the local north and east frame to those of each plan, which agreed to within 1 m. All other bags of `/ws/data` were deleted on 2026-12-03 at the user's request, and `telemetry_136`, the older flight of plan 5, was among them.

| Bag | Plan | Navigation commands in the plan | Images | Wall time of the bag (s) | Simulated time (s) | Path length (m) |
|---|---|---|---|---|---|---|
| `telemetry_137` (T137) | 3 | 4 | 3,088 | 484 | 161 | 823 |
| `telemetry_140` (T140) | 4 | 6 | 5,399 | 839 | 278 | 2,203 |
| `telemetry_141` (T141) | 5 | 6 | 7,473 | 1,162 | 387 | 1,207 |
| `telemetry_11` (T11) | 6 | 17 | 9,637 | 1,496 | 498 | 5,129 |

The bag named `telemetry_11` is the newest recording, made at 18:26 on 2026-11-30, after `telemetry_141`, so ordering the bags by their number would have kept the wrong one. Every flight arms, takes off, flies its waypoints, returns to the origin and disarms. The incomplete flights `telemetry_138` (a 30 s landing) and `telemetry_139` (a return to launch after 175 s) were excluded.

## 3. Method

The replay uses `basalt_slam_test_recorded.launch.py`, which `djinn start basalt-replay` also calls. It starts the SLAM node and the controller, the ffmpeg decoder and `ros2 bag play`, with simulated time taken from the recorded `/clock`. The sweep passed the arguments of `djinn start basalt-replay` with `compressed_input_topic:=/unused_in_this_replay/compressed`, so that only the raw recording reaches Basalt. A scratch install of the working tree at `/ws/scratch/tuning/install` was used, with two changes that exist only in the scratch copy. The log directory is read from the environment variable `BASALT_LOG_ROOT`, so parallel replays do not share a directory, and the `gdb` prefix of `basalt_slam.launch.py` was removed, which earlier campaigns measured at about 1.7 GB per replay. The bag starts 40 to 90 s after the launch, using `/ws/scratch/ablation/recorded_delayed.launch.py`, so that the node is ready before the first frame. The delay was 40 s for the baseline, 60 s for round 1 and 90 s for the last reruns.

The sweep followed the procedure of the figure below.

```mermaid
flowchart TD
    A[Baseline, data/sitl_config_vo.json, 4 replays on each of 4 flights] --> B[Round 1, 53 single key changes from the baseline, 4 replays on each flight]
    B --> C[Rerun every run that started late]
    C --> D[Rank, assign verdicts against the baseline]
    D --> E[Adopt the first improvement, vio_marg_lost_landmarks false]
    E --> F[Step 2, five candidates one key at a time on the new incumbent]
    F --> G[Adopt local_mapper_max_span_s 2.0]
    G --> H[Step 3, three candidates one key at a time on the new incumbent]
    H --> I[No candidate improves, the incumbent is the recommended configuration]
```

Each replay is scored from the logs of `of_frame.csv`, `gt_eval.csv`, `map_kf_pose.csv` and `map_cycle_timing.csv` by `/ws/scratch/tuning/tune_metrics.py`. The estimated position $\mathbf{p}_t$ at frame $t$ is first carried into the truth's world by the yaw rotation and translation that make the first frame coincide with its truth, and $\mathbf{g}_t$ is the true position. With $e_t = |\mathbf{p}_t - \mathbf{g}_t|$ over $N$ frames, the metrics are as follows.

The absolute trajectory error is

$$\text{ATE} = \sqrt{\frac{1}{N} \sum_{t} e_t^2}.$$

The landing error is $e_N$, the error of the last frame, and the largest position error is $\max_t e_t$. The drift over 100 m is taken over consecutive frame pairs $(i_k, i_{k+1})$ whose true path length is at least 100 m, as

$$\delta = \frac{100}{K} \sum_{k} \frac{\left| |\mathbf{p}_{i_{k+1}} - \mathbf{p}_{i_k}| - |\mathbf{g}_{i_{k+1}} - \mathbf{g}_{i_k}| \right|}{100 \text{ m}} \text{ percent}.$$

The path scale error is $\left| \ln \, \frac{L_p}{L_g} \right|$ with $L_p$ and $L_g$ the estimated and true path lengths. The local map metrics use the active keyframes of every mapper cycle. The shape error is the root mean square of their position errors after removing the mean error of the cycle, and the scale error is the mean over cycles of $\left| \ln \, \frac{L_p}{L_g} \right|$ along the keyframes. The busy time of a cycle is its total time minus its queue wait.

The tables are ranked by the mean over the four flights of the ratio of a variant's ATE to the incumbent's, written $\rho$ in the tables as Mean ratio, with ties broken by the largest of the four ratios, written Worst ratio. A lower ratio ranks higher. The local mapper variants do not change the published pose, so their tables are ranked by the Map composite, the mean over the four flights of $\frac{1}{2} \left( \frac{\text{shape}}{\text{shape}_\text{inc}} + \frac{\text{scale}}{\text{scale}_\text{inc}} \right)$, and carry the ratio of the busy time as Busy ratio.

The verdict against the incumbent follows these rules, which were fixed before the results were read.

1. A change is better when the mean ratio is at most 0.95, the worst ratio is at most 1.15 and at least 99 percent of the frames were delivered.
2. A change is worse when the mean ratio is at least 1.05, the worst ratio exceeds 1.25, fewer than 98 percent of the frames were delivered, or the node crashed.
3. Any other change is neutral.
4. For a local mapper variant, a change is worse when the pose ratio is at least 1.05, the map composite is at least 1.05 or the busy ratio is at least 1.25. It is better when the map composite is at most 0.95, its worst flight is at most 1.15 and the busy ratio is at most 1.15, and better and cheaper when the busy ratio is at most 0.85 with a map composite of at most 1.02. Any other local mapper change is neutral.

In the pose tables each cell reads as the mean ATE in metres over the four replays, with the worst replay in brackets, then the landing error in metres, then the drift over 100 m in percent. In the mapper tables each cell reads as the local map shape error in metres, the local map scale error, and the 95th percentile of the busy time in milliseconds. A cell marked with n below four had fewer than four usable replays.

## 4. Facts about the harness

These facts hold for any later replay study in this container and were each measured during the sweep.

1. The container had ROS Humble, `colcon`, `cmake` and 32 logical CPUs on 16 physical cores of an AMD Ryzen 9 9950X, in which logical CPU $k$ shares a core with $k + 16$. Bags replay at their recorded pace, which is three times slower than the simulated time, so a replay gives the node three times the real time budget on a core.
2. Sixteen replays at once, each pinned to one physical core as the pair $k$ and $k + 16$, delivered every frame of the baseline. A first layout of 24 lanes put two replays on eight of the cores, and 41 of its first 92 finished runs lost frames or started late, which made the comparisons meaningless, so the first 1.7 hours were discarded and only the runs that were lossless and on time were kept. Sixteen lanes is therefore the capacity of this host.
3. A replay that delivers every frame and starts on time is bit identical across repeats. Three of the four baseline flights gave identical metrics to every printed digit in all four replays, and the logs of T137 were byte identical. This means the four replays of a cell repeat one outcome when nothing perturbs them, so the four runs measure the sensitivity to starts and dropped frames and not random noise.
4. The pipeline is sensitive to small perturbations. Two of the four baseline replays of T140 started 1.3 s of simulated time late and lost 18 frames, and their ATE differed by 0.2 m with a landing error of 2.5 m against 5.3 m. The inert variant `V_OUT5` had one replay of T137 with one extra leading frame, and its ATE was 5.16 m against 5.88 m for the other three. A difference of about 12 percent on a single flight is therefore inside this sensitivity, and the verdict rules look at the mean over four flights and at the worst flight so that one such shift cannot decide a verdict.
5. A run whose first frame is more than 0.3 s later than the earliest start seen for its bag was excluded and rerun. Thirteen of the first 555 runs of the dedicated layout started late, and every cell has four usable runs except where the tables mark n.
6. A heavy configuration drops frames on its own core and becomes unreliable. `OF_GRID15` delivered 98.2 percent of the frames, and its ATE on T140 ranged from 7.2 m to 132.6 m between replays. That loss is a result of the configuration and was kept in the tables.
7. FastDDS leaves `fastrtps*` segments in `/dev/shm` when a replay is signalled, 2.8 GB of 4.2 GB within the first two hours. `/ws/scratch/tuning/shm_clean.py` removes only segments that no process has mapped or open and that are older than 15 minutes, and ran every 30 minutes.
8. A crashed node leaves the launch running until the bag ends. The signature is `process has died` for `basalt_slam_node` with an exit code other than $-2$, since $-2$ is the ordinary end of a job. `/ws/scratch/tuning/watchdog.py` stops a job as soon as its node dies with such a code, which saved the 26 minutes a crashed job on T11 would have idled.
9. The sweep recorded 1,054 replays in total, in the baseline, round 1, its reruns and the two combination steps, and took about 15 hours of wall time for round 1 on the dedicated lanes and about 4 hours for the reruns and the two combination steps.

## 5. Round 1, every key changed alone

The baseline is the configuration of `data/sitl_config_vo.json` as of 2026-12-02. Its four flights give a mean ATE of 9.96, 3.83, 6.55 and 5.88 m on T11, T141, T140 and T137. Each of the 53 variants changes one key of the baseline. The tables list the window and front end variants first and the local mapper variants second.

### 5.1 Optical flow front end and the VIO window

The verdict is against the baseline.

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Mean ratio | Worst ratio | Frames | Rationale | Verdict against the baseline |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | V_MR01 | `vio_kf_marg_feature_ratio` 0.2 to 0.1 | 11.57 (11.6) / 12.6 / 3.0 | 2.80 (2.8) / 3.0 / 1.4 | 5.83 (5.8) / 3.1 / 2.4 | 2.08 (2.1) / 2.2 / 2.0 | 0.784 | 1.161 | 100.0 % | Keeps keyframes with fewer remaining features before marginalising them. | neutral |
| 2 | V_NOMARGLOST | `vio_marg_lost_landmarks` true to false | 8.48 (8.5) / 10.6 / 1.9 | 4.34 (4.3) / 3.4 / 1.3 | 4.51 (6.8) / 3.9 / 1.8 | 4.51 (4.5) / 1.6 / 3.3 | 0.860 | 1.134 | 100.0 % | Drops lost landmarks instead of marginalising them, loses their information. | better |
| 3 | V_KF10 | `vio_max_kfs` 7 to 10 | 9.02 (9.0) / 9.2 / 2.4 | 4.51 (4.5) / 4.7 / 2.4 | 3.39 (3.4) / 2.8 / 1.8 | 5.92 (8.1) / 6.4 / 2.9 | 0.902 | 1.178 | 100.0 % | More keyframes, longer visual memory against drift. | neutral |
| 4 | V_OUT5 | `vio_outlier_threshold` 3.0 to 5.0 | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.70 (5.9) / 3.6 / 3.1 | 0.992 | 1.000 | 100.0 % | Looser outlier gate on reprojection error. | neutral |
| 5 | V_NOLM | `vio_use_lm` true to false | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.000 | 1.000 | 100.0 % | Gauss Newton instead of Levenberg Marquardt in the window. | neutral |
| 6 | V_OUT2 | `vio_outlier_threshold` 3.0 to 2.0 | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.000 | 1.000 | 100.0 % | Stricter outlier gate on reprojection error. | neutral |
| 7 | V_FIL2 | `vio_filter_iteration` 4 to 2 | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.000 | 1.000 | 100.0 % | Fewer outlier filtering passes, cheaper. | neutral |
| 8 | V_KFT09 | `vio_new_kf_keypoints_thresh` 0.8 to 0.9 | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.000 | 1.000 | 100.0 % | More keyframes, a new one as soon as the overlap drops a little. | neutral |
| 9 | BASE | none, this is the incumbent | 9.96 (10.0) / 7.3 / 2.7 | 3.83 (3.8) / 4.5 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.000 | 1.000 | 100.0 % | The incumbent every change is compared with. | incumbent |
| 10 | V_KFT07 | `vio_new_kf_keypoints_thresh` 0.8 to 0.7 | 9.97 (10.0) / 7.3 / 2.7 | 3.84 (3.8) / 4.4 / 1.5 | 6.55 (6.6) / 5.1 / 2.7 | 5.88 (5.9) / 3.4 / 3.2 | 1.001 | 1.002 | 99.9 % | Fewer keyframes, a new one only after more tracked points are lost. | neutral |
| 11 | OF_REC002 | `optical_flow_max_recovered_dist2` 0.04 to 0.02 | 9.67 (9.9) / 8.1 / 2.2 | 7.86 (7.9) / 3.3 / 4.6 | 3.87 (3.9) / 4.6 / 1.5 | 2.87 (2.9) / 2.0 / 2.2 | 1.025 | 2.052 | 100.0 % | Stricter forward backward consistency, rejects more drifting tracks. | worse |
| 12 | V_PAR20 | `vio_min_triangulation_parallax_deg` 0.9 to 2.0 | 11.30 (11.3) / 7.0 / 2.6 | 3.81 (3.8) / 1.5 / 1.6 | 7.02 (8.4) / 5.2 / 2.8 | 6.02 (6.4) / 6.5 / 2.9 | 1.056 | 1.134 | 100.0 % | Requires more parallax, fewer and better conditioned landmarks. | worse |
| 13 | V_GP03 | `vio_gravity_prior_std_deg` 0.75 to 0.3 | 9.27 (9.4) / 8.7 / 2.6 | 6.00 (6.0) / 4.5 / 2.4 | 6.16 (6.3) / 5.2 / 2.5 | 5.06 (5.1) / 2.9 / 3.0 | 1.074 | 1.567 | 100.0 % | Tighter gravity direction prior. | worse |
| 14 | V_GP20 | `vio_gravity_prior_std_deg` 0.75 to 2.0 | 9.96 (10.0) / 7.3 / 2.7 | 5.35 (5.4) / 3.4 / 3.1 | 6.57 (6.6) / 8.3 / 2.8 | 5.45 (5.5) / 4.3 / 2.9 | 1.082 | 1.397 | 100.0 % | Looser gravity direction prior. | worse |
| 15 | V_PAR05 | `vio_min_triangulation_parallax_deg` 0.9 to 0.5 | 7.18 (7.2) / 4.3 / 2.2 | 7.11 (7.1) / 3.9 / 4.9 | 5.36 (5.4) / 5.2 / 2.0 | 5.52 (5.5) / 3.8 / 3.1 | 1.083 | 1.856 | 100.0 % | Accepts smaller parallax, more landmarks at slant range. | worse |
| 16 | OF_GRID40 | `optical_flow_detection_grid_size` 25 to 40 | 13.50 (14.2) / 12.2 / 3.0 | 5.11 (5.1) / 4.2 / 2.5 | 4.32 (4.7) / 2.8 / 1.8 | 5.95 (5.9) / 5.9 / 2.7 | 1.090 | 1.354 | 100.0 % | Sparser grid, fewer and better spread tracks, lower front end cost. | worse |
| 17 | V_HUB20 | `vio_obs_huber_thresh` 1.0 to 2.0 | 8.80 (10.7) / 9.8 / 2.5 | 5.19 (5.2) / 4.0 / 1.5 | 8.47 (8.6) / 7.9 / 2.8 | 5.09 (5.1) / 3.8 / 2.7 | 1.099 | 1.355 | 100.0 % | Wider Huber threshold, a weaker robust loss. | worse |
| 18 | V_IT5 | `vio_max_iterations` 7 to 5 | 11.21 (11.2) / 19.2 / 3.1 | 4.65 (4.6) / 2.0 / 1.5 | 7.68 (7.7) / 7.8 / 3.3 | 5.42 (5.4) / 5.0 / 3.1 | 1.108 | 1.213 | 100.0 % | Fewer optimiser iterations per frame, cheaper. | worse |
| 19 | V_IT10 | `vio_max_iterations` 7 to 10 | 8.95 (8.9) / 6.5 / 2.4 | 8.45 (8.4) / 3.8 / 5.7 | 6.19 (6.2) / 2.4 / 2.6 | 3.03 (5.0) / 2.4 / 2.3 | 1.141 | 2.205 | 100.0 % | More optimiser iterations per frame, better converged. | worse |
| 20 | V_OBS10 | `vio_obs_std_dev` 0.5 to 1.0 | 16.85 (16.9) / 16.1 / 3.4 | 6.12 (6.1) / 2.4 / 3.6 | 5.77 (5.8) / 8.3 / 1.9 | 5.31 (5.3) / 4.3 / 3.2 | 1.268 | 1.691 | 100.0 % | Trusts the visual observations less, favouring the IMU. | worse |
| 21 | V_KF5 | `vio_max_kfs` 7 to 5 | 10.77 (10.8) / 5.9 / 2.9 | 9.78 (9.8) / 2.5 / 6.5 | 3.96 (4.0) / 2.3 / 1.9 | 5.06 (5.1) / 3.9 / 3.0 | 1.275 | 2.554 | 100.0 % | Fewer keyframes, cheaper window with a shorter visual memory. | worse |
| 22 | OF_LV2 | `optical_flow_levels` 3 to 2 | 20.37 (20.4) / 29.1 / 4.6 | 4.55 (4.5) / 3.1 / 3.1 | 8.53 (8.5) / 6.0 / 2.4 | 3.69 (3.7) / 4.5 / 2.1 | 1.290 | 2.044 | 100.0 % | Two pyramid levels cut the capture range to 14 px, tests whether the take-off flow needs 3 levels. | worse |
| 23 | OF_IT3 | `optical_flow_max_iterations` 5 to 3 | 14.91 (14.9) / 11.8 / 3.5 | 6.89 (6.9) / 3.0 / 4.2 | 5.57 (5.6) / 4.1 / 2.3 | 6.01 (6.0) / 4.5 / 3.2 | 1.292 | 1.797 | 100.0 % | Fewer Gauss Newton iterations per track, cheaper but less converged. | worse |
| 24 | V_MFK3 | `vio_min_frames_after_kf` 1 to 3 | 10.39 (10.4) / 6.9 / 2.3 | 9.96 (10.0) / 2.0 / 6.4 | 5.08 (5.1) / 5.1 / 1.8 | 5.18 (5.3) / 4.4 / 2.9 | 1.325 | 2.599 | 100.0 % | Keyframes at least 3 frames apart, a wider baseline between keyframes. | worse |
| 25 | OF_PAT52 | `optical_flow_pattern` 51 to 52 | 15.96 (16.0) / 6.1 / 3.0 | 5.13 (5.1) / 7.7 / 1.3 | 7.93 (7.9) / 10.4 / 2.3 | 6.76 (6.8) / 6.4 / 2.6 | 1.325 | 1.602 | 100.0 % | Larger 52 point patch, more robust to blur and low texture, slower. | worse |
| 26 | V_TRI01 | `vio_min_triangulation_dist` 0.2 to 0.1 | 9.21 (9.2) / 6.6 / 2.3 | 9.23 (9.2) / 1.9 / 5.7 | 6.88 (6.9) / 3.2 / 2.2 | 5.56 (5.6) / 4.7 / 3.0 | 1.332 | 2.409 | 100.0 % | Triangulates landmarks at a shorter baseline, earlier but noisier depth. | worse |
| 27 | OF_LV4 | `optical_flow_levels` 3 to 4 | 13.67 (13.7) / 10.0 / 3.2 | 7.94 (10.5) / 3.2 / 4.5 | 6.37 (6.4) / 5.2 / 2.3 | 5.46 (5.5) / 4.1 / 2.8 | 1.336 | 2.072 | 100.0 % | Four pyramid levels widen the capture range to 56 px for the fast take-off. | worse |
| 28 | OF_IT10 | `optical_flow_max_iterations` 5 to 10 | 10.44 (10.5) / 13.3 / 3.1 | 10.20 (10.2) / 4.8 / 7.3 | 8.90 (8.9) / 7.5 / 2.7 | 2.10 (2.1) / 1.0 / 2.0 | 1.356 | 2.662 | 100.0 % | More Gauss Newton iterations per track, better convergence on large flow. | worse |
| 29 | V_MR04 | `vio_kf_marg_feature_ratio` 0.2 to 0.4 | 11.14 (11.1) / 14.0 / 2.7 | 10.37 (10.4) / 3.6 / 6.8 | 8.99 (9.0) / 12.4 / 2.1 | 4.82 (4.8) / 2.0 / 3.1 | 1.505 | 2.707 | 99.9 % | Marginalises keyframes earlier, a leaner window. | worse |
| 30 | V_TRI05 | `vio_min_triangulation_dist` 0.2 to 0.5 | 10.21 (10.2) / 5.5 / 2.8 | 12.68 (12.7) / 1.6 / 8.3 | 9.57 (9.6) / 5.5 / 3.6 | 2.53 (2.5) / 3.1 / 2.2 | 1.556 | 3.310 | 100.0 % | Longer triangulation baseline, better depth at altitude. | worse |
| 31 | OF_REC010 | `optical_flow_max_recovered_dist2` 0.04 to 0.1 | 11.00 (11.0) / 8.1 / 2.8 | 10.70 (10.7) / 1.8 / 7.6 | 16.89 (16.9) / 11.2 / 5.2 | 4.59 (4.6) / 4.7 / 2.5 | 1.814 | 2.793 | 100.0 % | Looser forward backward consistency, keeps more tracks on low texture ground. | worse |
| 32 | V_OBS025 | `vio_obs_std_dev` 0.5 to 0.25 | 17.30 (17.3) / 17.1 / 3.7 | 9.35 (9.3) / 5.4 / 6.2 | 17.10 (17.1) / 4.9 / 5.7 | 4.45 (4.4) / 3.9 / 2.9 | 1.886 | 2.610 | 100.0 % | Trusts the visual observations more relative to the inertial ones. | worse |
| 33 | OF_GRID15 | `optical_flow_detection_grid_size` 25 to 15 | 11.11 (12.2) / 5.6 / 2.7 | 9.10 (10.3) / 2.7 / 5.9 | 40.01 (132.6) / 68.3 / 7.0 | 5.52 (5.5) / 3.9 / 3.1 | 2.633 | 6.105 | 98.2 % | Denser detection grid gives more tracks per frame for a cluttered aerial scene, at a higher tracking cost. | worse |
| 34 | OF_PAT24 | `optical_flow_pattern` 51 to 24 | 83.91 (83.9) / 110.8 / 6.7 | 8.84 (8.8) / 4.9 / 6.0 | 33.51 (33.5) / 42.0 / 3.7 | 5.64 (5.6) / 5.9 / 3.0 | 4.200 | 8.421 | 100.0 % | Smaller 24 point patch, cheaper tracking with less context per feature. | worse |
| 35 | V_ST5 | `vio_max_states` 3 to 5 | crash | crash | crash | crash | none | none | none | Two more recent frames in the window. | crashes (16 of 16 runs) |
| 36 | OF_MSF2F | `optical_flow_type` frame_to_frame to multiscale_frame_to_frame | crash | crash | none | crash | none | none | none | Multiscale frame to frame tracker, coarse to fine tracking of every feature. | crashes (10 of 10 runs) |
| 37 | V_ST4 | `vio_max_states` 3 to 4 | crash | crash | crash | crash | none | none | none | One more recent frame in the window, more inertial constraint. | crashes (16 of 16 runs) |

The reading of the table follows.

1. Only `vio_marg_lost_landmarks` set to false meets the rule for better, with a mean ratio of 0.860 and a worst flight of 1.134. It stops the window from marginalising the landmarks that tracking has lost, which keeps their information out of the prior and lowered the ATE on T11, T140 and T137, and raised it on T141 by 13 percent.
2. `vio_kf_marg_feature_ratio` of 0.1 has the lowest mean ratio, 0.784, but one flight is 16.1 percent worse than the baseline, so it is neutral under the rule. `vio_max_kfs` of 10 has a mean ratio of 0.902 with one flight 17.8 percent worse. Both were tested again on top of the adopted change in section 6, and neither held.
3. Every change of the optical flow front end is worse than the baseline. The baseline grid of 25 pixels, recovery distance of 0.04, pattern 51, five iterations and three levels is therefore at a local optimum on these flights. The strongest effects are a smaller pattern, 24 points, which gave 4.2 times the baseline's ATE, a grid of 15 pixels, which dropped frames, and a recovery distance of 0.1, which accepted tracks with a larger backward tracking error.
4. The keys `vio_use_lm`, `vio_outlier_threshold` and `vio_filter_iteration` are not read anywhere in the working tree outside `src/utils/vio_config.cpp` and `include/basalt/utils/vio_config.h`, so their variants reproduce the baseline. The one visible difference of `V_OUT5` is the extra leading frame of fact 4. The key `vio_new_kf_keypoints_thresh` is read in `src/vi_estimator/sqrt_keypoint_vio.cpp`, and its value of 0.9 gave the same result as 0.8 on all four flights.
5. The three crashes are listed in section 7.

### 5.2 The local mapper

The local mapper in its `VI` form does not feed its result back to the window in this configuration, so every local mapper variant gives the baseline's pose to within the start sensitivity of fact 4. The one visible difference is a 3 percent higher ATE of `L_SPAN5` on T140. The effect of these keys is therefore read from the local map's shape and scale error and from the mapper's busy time. The verdict is against the baseline.

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Map composite | Busy ratio | Rationale | Verdict against the baseline |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | L_SPAN2 | `local_mapper_max_span_s` 3.3 to 2.0 | 0.39 / 0.039 / 38 | 0.13 / 0.034 / 40 | 0.24 / 0.041 / 38 | 0.25 / 0.064 / 37 | 0.771 | 0.70 | Shorter time span of the local map. | better |
| 2 | L_OPT2 | `local_mapper_opt_iterations` 4 to 2 | 0.58 / 0.038 / 46 | 0.17 / 0.031 / 50 | 0.37 / 0.041 / 47 | 0.40 / 0.057 / 43 | 0.900 | 0.86 | Fewer local bundle adjustment iterations per cycle. | better |
| 3 | L_LM250 | `local_mapper_vi_max_landmarks` 150 to 250 | 0.65 / 0.045 / 56 | 0.18 / 0.043 / 60 | 0.38 / 0.040 / 56 | 0.40 / 0.062 / 53 | 0.985 | 1.04 | Caps the inertial local BA at 250 landmarks, more visual constraint. | neutral |
| 4 | L_LM100 | `local_mapper_vi_max_landmarks` 150 to 100 | 0.71 / 0.053 / 46 | 0.18 / 0.041 / 52 | 0.37 / 0.040 / 49 | 0.39 / 0.056 / 45 | 0.986 | 0.89 | Caps the inertial local BA at 100 landmarks, cheaper. | neutral |
| 5 | L_NB5 | `local_mapper_match_neighbours` 10 to 5 | 0.69 / 0.049 / 40 | 0.19 / 0.041 / 41 | 0.37 / 0.042 / 40 | 0.40 / 0.059 / 37 | 0.995 | 0.73 | Matches against fewer neighbouring keyframes. | better (cheaper) |
| 6 | L_KFI05 | `local_mapper_kf_max_interval_s` 0.3 to 0.5 | 0.69 / 0.050 / 51 | 0.18 / 0.043 / 55 | 0.37 / 0.040 / 53 | 0.40 / 0.061 / 47 | 0.997 | 0.94 | Mapper keyframes at most 0.5 s apart, sparser map. | neutral |
| 7 | L_KFI02 | `local_mapper_kf_max_interval_s` 0.3 to 0.2 | 0.68 / 0.050 / 51 | 0.18 / 0.042 / 53 | 0.37 / 0.042 / 53 | 0.39 / 0.061 / 48 | 0.997 | 0.95 | Mapper keyframes at most 0.2 s apart, denser map. | neutral |
| 8 | BASE | none, this is the incumbent | 0.69 / 0.051 / 51 | 0.18 / 0.042 / 56 | 0.37 / 0.042 / 62 | 0.40 / 0.061 / 49 | 1.000 | 1.00 | The incumbent every change is compared with. | incumbent |
| 9 | L_SF025 | `local_mapper_vi_scale_fuse_w` 0.5 to 0.25 | 0.69 / 0.052 / 50 | 0.18 / 0.041 / 54 | 0.37 / 0.042 / 53 | 0.39 / 0.061 / 48 | 1.002 | 0.94 | Weaker fusion of the mapper's scale into the window. | neutral |
| 10 | L_ACT5 | `local_mapper_vi_active_s` 3.0 to 5.0 | 0.68 / 0.050 / 51 | 0.18 / 0.042 / 54 | 0.37 / 0.042 / 52 | 0.40 / 0.061 / 47 | 1.002 | 0.94 | Longer active period of the inertial local BA. | neutral |
| 11 | L_SF075 | `local_mapper_vi_scale_fuse_w` 0.5 to 0.75 | 0.68 / 0.051 / 52 | 0.18 / 0.043 / 54 | 0.37 / 0.041 / 52 | 0.40 / 0.061 / 47 | 1.002 | 0.95 | Stronger fusion of the mapper's scale into the window. | neutral |
| 12 | L_NB15 | `local_mapper_match_neighbours` 10 to 15 | 0.69 / 0.051 / 52 | 0.18 / 0.041 / 56 | 0.39 / 0.042 / 55 | 0.39 / 0.059 / 47 | 1.002 | 0.97 | Matches against more neighbouring keyframes. | neutral |
| 13 | L_MAP50 | `local_mapper_max_local_map_size` 80 to 50 | 0.70 / 0.052 / 50 | 0.18 / 0.042 / 54 | 0.37 / 0.041 / 53 | 0.40 / 0.062 / 48 | 1.003 | 0.95 | Smaller local map, cheaper and more local. | neutral |
| 14 | L_MAP120 | `local_mapper_max_local_map_size` 80 to 120 | 0.70 / 0.052 / 52 | 0.18 / 0.043 / 53 | 0.37 / 0.041 / 54 | 0.40 / 0.061 / 47 | 1.010 | 0.94 | Larger local map, more covisibility. | neutral |
| 15 | L_NFR | `local_mapper_type` VI to NFR | 0.66 / 0.036 / 90 | 0.19 / 0.032 / 74 | 0.43 / 0.047 / 88 | 0.51 / 0.069 / 73 | 1.028 | 1.50 | Non linear factor recovery mapper in place of the visual inertial one. | worse |
| 16 | L_ACT2 | `local_mapper_vi_active_s` 3.0 to 2.0 | 0.97 / 0.108 / 48 | 0.14 / 0.038 / 53 | 0.34 / 0.049 / 53 | 0.32 / 0.059 / 48 | 1.138 | 0.93 | Shorter active period of the inertial local BA. | worse |
| 17 | L_SPAN5 | `local_mapper_max_span_s` 3.3 to 5.0 | 1.84 / 0.122 / 73 | 0.19 / 0.037 / 82 | 0.46 / 0.048 / 84 | 0.48 / 0.066 / 63 | 1.462 | 1.38 | Longer time span of the local map. | worse |
| 18 | L_OPT8 | `local_mapper_opt_iterations` 4 to 8 | 0.99 / 0.073 / 61 | 0.35 / 0.117 / 65 | 0.55 / 0.057 / 63 | 0.52 / 0.062 / 58 | 1.594 | 1.14 | More local bundle adjustment iterations per cycle. | worse |

The reading of the table follows.

1. A shorter time span of the local map, `local_mapper_max_span_s` of 2.0, gave the best map, a composite of 0.771 with 30 percent less busy time. A longer span of 5.0 is the opposite, a composite of 1.462 and 38 percent more busy time.
2. Fewer iterations of the local bundle adjustment, `local_mapper_opt_iterations` of 2, improved the composite to 0.900 and the busy time by 14 percent, and more iterations, 8, raised the composite to 1.594 at 14 percent more busy time.
3. Matching against five neighbours instead of ten lowered the busy time by 27 percent at equal accuracy.
4. The non-linear factor recovery mapper `local_mapper_type` of `NFR` costs 50 percent more busy time than the visual inertial mapper and does not improve the map.
5. The remaining keys had no measurable effect on these four flights, which means `local_mapper_max_local_map_size`, `local_mapper_vi_scale_fuse_w`, `local_mapper_kf_max_interval_s` and `local_mapper_vi_max_landmarks` are not binding in this configuration.

## 6. Round 2, adopting changes one key at a time

Round 1 compared every key with the baseline alone, so it does not show whether the improvements add up. Round 2 adopted the first improvement and tested the next candidates on top of it, one key at a time, each time against the newest incumbent. The verdict of a row is therefore against the incumbent named in the table, which is the last change adopted.

### 6.1 Step 2, on top of `vio_marg_lost_landmarks` false

The incumbent is `V_NOMARGLOST`, which has mean ATE of 8.48, 4.34, 4.51 and 4.51 m. Its T140 mean of 4.51 m includes one replay that lost a single frame and finished at 6.75 m, and the other three give 3.77 m.

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Mean ratio | Worst ratio | Frames | Rationale | Verdict against the lost landmark incumbent |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | V_NOMARGLOST | `vio_marg_lost_landmarks` true to false | 8.48 (8.5) / 10.6 / 1.9 | 4.34 (4.3) / 3.4 / 1.3 | 4.51 (6.8) / 3.9 / 1.8 | 4.51 (4.5) / 1.6 / 3.3 | 1.000 | 1.000 | 100.0 % | Drops lost landmarks instead of marginalising them, loses their information. | incumbent |
| 2 | S2_MR01 | `vio_kf_marg_feature_ratio` 0.2 to 0.1 | 14.06 (14.1) / 27.1 / 2.7 | 2.51 (2.5) / 1.4 / 0.9 | 5.17 (5.2) / 5.2 / 1.8 | 3.58 (3.6) / 4.4 / 2.7 | 1.044 | 1.658 | 100.0 % | Keeps keyframes with fewer remaining features before marginalising them, on top of the adopted lost landmark marginalisation off. | worse |
| 3 | S2_KF10 | `vio_max_kfs` 7 to 10 | 8.75 (8.7) / 11.0 / 1.8 | 6.90 (7.1) / 1.7 / 4.2 | 5.92 (6.3) / 4.0 / 2.3 | 6.38 (7.2) / 6.1 / 3.2 | 1.337 | 1.589 | 99.9 % | More keyframes for a longer visual memory, on top of the adopted lost landmark marginalisation off. | worse |

Neither window key held on top of the adopted change. A feature ratio of 0.1 raised the ATE on T11 from 8.48 m to 14.06 m, and 10 keyframes raised the mean ratio to 1.337.

The mapper candidates of this step were tested against the same incumbent and are judged on the map.

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Map composite | Busy ratio | Rationale | Verdict against the lost landmark incumbent |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | S2_SPAN2 | `local_mapper_max_span_s` 3.3 to 2.0 | 0.34 / 0.031 / 39 | 0.12 / 0.032 / 44 | 0.23 / 0.031 / 40 | 0.26 / 0.060 / 38 | 0.753 | 0.78 | A shorter time span of the local map, which cut the map's shape error and busy time in round 1. | better |
| 2 | S2_OPT2 | `local_mapper_opt_iterations` 4 to 2 | 0.46 / 0.029 / 49 | 0.17 / 0.030 / 50 | 0.33 / 0.030 / 46 | 0.41 / 0.060 / 41 | 0.878 | 0.90 | Fewer local bundle adjustment iterations, cheaper with a lower map error in round 1. | better |
| 3 | S2_NB5 | `local_mapper_match_neighbours` 10 to 5 | 0.56 / 0.040 / 40 | 0.18 / 0.039 / 45 | 0.36 / 0.034 / 40 | 0.41 / 0.055 / 36 | 0.978 | 0.78 | Matches against fewer neighbouring keyframes, 27 percent cheaper in round 1 at equal accuracy. | better (cheaper) |
| 4 | V_NOMARGLOST | `vio_marg_lost_landmarks` true to false | 0.58 / 0.042 / 52 | 0.18 / 0.042 / 54 | 0.36 / 0.034 / 52 | 0.40 / 0.057 / 47 | 1.000 | 1.00 | Drops lost landmarks instead of marginalising them, loses their information. | incumbent |

All three improved the map or its cost, and the shortest span improved it most. Their pose ratios of 0.95 to 0.96 come from the incumbent's one replay on T140 that lost a frame, since a mapper key does not change the pose, and not from the mapper.

### 6.2 Step 3, on top of `local_mapper_max_span_s` 2.0

The incumbent is `S2_SPAN2`. The candidates were the two remaining mapper keys and an intermediate feature ratio.

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Map composite | Busy ratio | Rationale | Verdict against the span incumbent |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | S3_OPT2 | `local_mapper_opt_iterations` 4 to 2 | 0.30 / 0.030 / 35 | 0.11 / 0.029 / 41 | 0.22 / 0.031 / 35 | 0.26 / 0.061 / 35 | 0.951 | 0.90 | Fewer local bundle adjustment iterations, on top of the adopted shorter map span. | neutral |
| 2 | S2_SPAN2 | `local_mapper_max_span_s` 3.3 to 2.0 | 0.34 / 0.031 / 39 | 0.12 / 0.032 / 44 | 0.23 / 0.031 / 40 | 0.26 / 0.060 / 38 | 1.000 | 1.00 | A shorter time span of the local map, which cut the map's shape error and busy time in round 1. | incumbent |
| 3 | S3_NB5 | `local_mapper_match_neighbours` 10 to 5 | 0.35 / 0.031 / 32 | 0.13 / 0.034 / 39 | 0.23 / 0.032 / 35 | 0.26 / 0.060 / 34 | 1.010 | 0.87 | Matches against fewer neighbouring keyframes, on top of the adopted shorter map span. | neutral |

| Rank | ID | Hyperparameter change | T11 (plan 6) | T141 (plan 5) | T140 (plan 4) | T137 (plan 3) | Mean ratio | Worst ratio | Frames | Rationale | Verdict against the span incumbent |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | S2_SPAN2 | `local_mapper_max_span_s` 3.3 to 2.0 | 8.48 (8.5) / 10.6 / 1.9 | 4.34 (4.3) / 3.4 / 1.3 | 3.77 (3.8) / 3.5 / 1.5 | 4.51 (4.5) / 1.6 / 3.3 | 1.000 | 1.000 | 100.0 % | A shorter time span of the local map, which cut the map's shape error and busy time in round 1. | incumbent |
| 2 | S3_MR015 | `vio_kf_marg_feature_ratio` 0.2 to 0.15 | 14.70 (14.7) / 10.9 / 3.8 | 10.34 (10.3) / 2.7 / 6.8 | 7.85 (7.9) / 5.8 / 2.9 | 3.60 (3.9) / 3.2 / 2.6 | 1.749 | 2.381 | 99.9 % | An intermediate keyframe marginalisation feature ratio between the baseline 0.2 and the 0.1 that was strong alone in round 1 and weak on top of the adopted changes. | worse |

Neither mapper key crossed the threshold of the rule. Fewer iterations lowered the map composite to 0.951 and the busy time by 10 percent, which is a gain just inside the noise, and five neighbours lowered the busy time by 13 percent. They are listed in section 8 as optional cost savings. An intermediate feature ratio of 0.15 was much worse, a mean ratio of 1.749, which confirms that the window's keyframe marginalisation is too sensitive to this ratio to tune with four flights.

## 7. Defects found and left standing

1. Every `vio_max_states` above 3 aborts the node. Both 4 and 5 failed in all 16 of 16 replays, at the first time the window is full, with `Assertion (aom.abs_order_map.count(lm.host_kf_id.frame_id) > 0) failed` in `LandmarkBlockAbsDynamic::allocateLandmark` at `include/basalt/linearization/landmark_block_abs_dynamic.hpp:69` and the exit code $-6$. A longer window therefore cannot be tuned until that assertion is understood. It was not fixed here, since the task was to tune the configuration.
2. The multiscale tracker, `optical_flow_type` of `multiscale_frame_to_frame`, aborts at once on this single camera rig with `std::out_of_range`, `vector::_M_range_check: __n (which is 1) >= this->size() (which is 1)`, in all 16 replays. It evidently reads a second camera, which the calibration does not have.
3. The keys `vio_use_lm`, `vio_outlier_threshold` and `vio_filter_iteration` are configuration entries that nothing reads, so editing them changes nothing.
4. The local mapper keys of section 5.2 that had no effect are inert on these flights, which does not mean they are inert on every flight.

## 8. Recommended configuration

The recommended configuration is the baseline with `config.vio_marg_lost_landmarks` set to false and `config.local_mapper_max_span_s` set to 2.0, which is now the content of `data/sitl_config_vo.json`. The baseline of every table above is the file as it stood on 2026-12-02, before these two lines changed. Its numbers are in section 1. Two further changes lower the mapper's cost without a measurable loss, and they are left out because they did not meet the rule, `local_mapper_opt_iterations` of 2 and `local_mapper_match_neighbours` of 5. A deployment that needs them can add them without touching the window.

The remaining limits of this study are the following.

1. Four flights is a small set, and the result on T141 and the landing error of T11 went the wrong way. A fifth and sixth flight on other plans would show whether the two changes generalise.
2. All replays ran at three times the real time budget on one physical core. A heavy configuration that fails here, for example a grid of 15 pixels, fails on a device with a slower core with more certainty, and a configuration that passes here has not been proven in real time on such a device.
3. The ATE of 4 to 10 m over paths of 0.8 to 5 km is dominated by the drift that the window accumulates, which none of the keys tested here removes. A larger gain needs a change of the estimator and not of its hyperparameters, and the aborted window sizes of section 7 are the first place to look.
4. The tooling is in `/ws/scratch/tuning`. `make_variants.py` and `make_round.py` write the configurations, `/ws/scratch/ablation/run_matrix.py` runs them on pinned lanes, `tune_metrics.py` scores a run, `compile_table.py` and `make_report_tables.py` build the tables, and the per run values are in the `metrics.json` of each `out_*` directory.
