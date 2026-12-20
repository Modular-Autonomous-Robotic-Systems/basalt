# Ablation Study of the Two Level VISLAM Architecture

Status, 2026-11-27. Experiments complete, decisions in §6, §9, §11.4 and §12.5, implementation plans in §10, §11.6 and §12.7, awaiting review. Note, 2026-11-28. The change lists of §10, §11.6, §12.7, §13.7 and §14.7 are consolidated and implemented by `plans/vio_vislam_architecture.md`, whose Changes F1 to F15 map onto them in its §4.3 and supersede them, and which leaves out Changes 12, 22 and 23 and the key form of Changes 13, 25, 26 and 27. The recommended VIO window is §6.1 and the recommended two level system §9.1, every change tested is compared in §6.4, the pooled candidates in §6.5 and the composition of every variant in §7. The experiments ran on scratch builds outside the repository, and nothing in this plan has been applied to the working tree. Results are recorded in `../context/vislam_ablation_study.md`, and this file holds the experimental design, the code of every candidate and the decision it leads to. Note, 2026-11-27. This line named the decisions of §6 and §9 and the plan of §10 only, before the third ablation of §11 selected the bounded visual inertial mapper for SITL. Note, 2026-11-27 evening. This line named §11 as the last decision before the fourth ablation of §12 added the map levels, the global map and the device profiles.

## 1. Motivation

The target is a two level visual inertial SLAM system for an edge device, a VIO window at frame rate and a local mapper over a larger window of keyframes, running in parallel and in real time. The investigations of `../context/takeoff_scale_initialisation.md` §14 to §18 and the replay comparison of `local_mapper_vislam.md` Change 9 left five requirements unmet or unmeasured.

1. The local map and the VIO window must hold scale and gravity, neither shrinking nor tilting.
2. The local mapper must run in real time beside the VIO.
3. The VIO must run in real time.
4. The VIO scale must converge in both fast and slow take-offs.
5. The architecture must be chosen from literature and grounded in a measured comparison.

Single flights could not separate these effects, since every flight differs in its take-off, its mission and the code that flew it. Replays of recorded bags are deterministic, so a matrix of candidate fixes over a fixed set of bags isolates each effect.

## 2. Experimental design

### 2.1 Bags

Four bags recorded on 2026-11-25, chosen to span the take-off classes of `../context/takeoff_scale_initialisation.md` §14.8, where the class is the true vertical speed 2 s after the take-off $T_0$.

| Bag | Flight | Class, $v_z$ at 2 s (m/s) | Bag length (s) |
|---|---|---|---|
| `/ws/data/telemetry_118` | `2026-11-25_18-02-27` | fast, 3.7 | 192 |
| `/ws/data/telemetry_113` | `2026-11-25_17-14-36` | mid, 1.5 | 225 |
| `/ws/data/telemetry_114` | `2026-11-25_17-28-24` | slow, 0.5 | 170 |
| `/ws/data/telemetry_110` | `2026-11-25_16-47-26` | slow, 0.5 | 172 |

The bags were recorded with the simulator at 0.33 of real time, so 192 s of bag hold about 60 s of flight, and a replay feeds the estimator at the recorded pace. Note, 2026-11-25. `local_mapper_vislam.md` Change 9 named `telemetry_118` the bag of flight `18-05-52`. Its start time, 18:02:27, shows it is the bag of `18-02-27`, and `telemetry_119` is that of `18-05-52`.

### 2.2 Harness

`/ws/scratch/ablation/run_matrix.py` replays a matrix of (variant, install space, configuration, bag) jobs on parallel lanes, each pinned with `taskset` to its own set of cores, 3 lanes of 10 cores on the 32 core host. Each job runs in its own process group and its own `ROS_DOMAIN_ID`, is stopped by SIGINT after the bag's length plus 40 s, and writes its logs under its own `BASALT_LOG_ROOT`, so that a job can neither stop nor overwrite a live stack. `/ws/scratch/ablation/make_configs.py` writes one configuration per variant from `data/sitl_config_vo.json` with the variant's overrides. `/ws/scratch/ablation/compare.py` is `scripts/analysis/compare_variants.py` extended with the metrics of §2.3, grouped by variant or by variant and bag (`--by-bag`).

The lanes share memory bandwidth, so compute times measured on parallel lanes are comparable between variants of one round and are upper bounds of a lone replay. Accuracy metrics of a slow or mid take-off differ between replays of one variant on one bag, because the replay drops frames in the ROS transport by an amount that depends on the host's load and, with asynchronous coarse jobs or the local map rows on, because the scheduler times the coarse installations and the mapper's poses (`../context/vislam_ablation_study.md` §1, §10, §15), so the final comparison pools every replay of a variant across rounds and counts its failures. Note, 2026-11-26. This paragraph first stated that accuracy metrics are identical across repeated replays, from the agreement of two replays of the fast `telemetry_118`, and that each job therefore needs one replay, which rounds 3 to 12 refuted.

### 2.3 Metrics, by requirement

| Requirement | Metric | Source |
|---|---|---|
| 1, map scale | `map_4s_ratio_med`, `map_4s_abs_log_ratio_med` and `_max`, the map's displacement over the truth on 4 s intervals of its newest keyframe, and `map_sim3_scale` | `map_kf_pose.csv` (new) |
| 1, map gravity | `map_tilt_err_med` and `_max`, the angle between the map's and the truth's up vector in the body | `map_kf_pose.csv` |
| 1, window | `win_tilt_err_med` and `_max`, `win_yaw_err_absmax`, `win_4s_abs_log_ratio_med`, `R_win` | `vio_state.csv` |
| 2, mapper real time | `map_busy_ms_med` and `_p95`, `map_rt_load_p95` (busy time over the 300 ms keyframe period), `map_busy_over_300ms_frac` | `map_cycle_timing.csv` |
| 3, VIO real time | `vio_measure_ms_p95`, `vio_rt_load_p95` (over the 54 ms frame period), `vio_over_period_frac`, `vio_converged_frac`, `vio_iterations_med` | `vio_timing.csv`, `vio_solver_summary.csv` |
| 4, convergence | `R_win[-1,2]`, `R_win[2,5]`, `R_win[5,10]`, `first_coarse_after_release_s`, `coarse_end_s` | `vio_state.csv`, `vio_delayed_marg.csv` |
| output | `out_err_rms`, `out_err_max`, `sim3_scale_30s`, `out_over_win_rms`, `tmw_trans_max` | `gt_eval.csv`, `vio_global_map_drift.csv` |

## 3. Candidates

### 3.1 From the literature

Two families of two level systems exist (`../context/takeoff_scale_initialisation.md` §17.3).

1. The map inherits the odometry's scale and gravity and corrects only the four unobservable directions. VINS-Mono [1] keeps a 4 DoF pose graph of keyframes as they leave its window and publishes the odometry corrected by the graph's drift in $x$, $y$, $z$ and yaw. OKVIS2 [2] keeps only the newest states variable in its real time estimator and fixes older ones, widening the window with pose graph edges from marginalised observations. Basalt's own NFR mapping [3] builds relative pose and roll pitch factors from the window's marginalisation prior. ICE-BA [4] runs a local BA over the sliding window and a global BA over all keyframes in parallel, with a relative marginalisation that keeps the two consistent.
2. The map owns scale and gravity. ORB-SLAM3 [5] estimates them in an inertial initialisation of the map, refines them at 5 and 15 s and on a schedule for monocular maps, and its local inertial BA conditions a window of 10 or 25 keyframes on a fixed previous keyframe and fixed covisible keyframes.

### 3.2 Variants of round 1

The settings of every variant of every round are listed in §7 and the mathematics of each change in `../context/vislam_ablation_study.md` §17. Every variant is a configuration of one scratch build, `/ws/scratch/ablation/abl`, except `master`, which is the build of `master` from the comparison of 2026-11-25 with its own configuration. `base` is the working tree's SITL configuration.

| Variant | Family | Overrides of `base` |
|---|---|---|
| `master` | 1, NFR mapper, no $\mathbf{T}_{mw}$, no local map rows | the `master` build |
| `base` | working tree, VI mapper with Change 8, rows and $\mathbf{T}_{mw}$ on, delayed phase | none |
| `tmwoff` | output is the window | `vio_global_map_drift_pos_std` 0 |
| `decoupled` | the map does not act on the window | as `tmwoff`, and `vio_local_map_pos_std` 0 |
| `noc8` | VI mapper without Change 8 | Change 8's three keys 0 |
| `nfr`, `nfr_tmwoff` | 1, NFR mapper with the working tree's estimator | `local_mapper_type` NFR, and $\mathbf{T}_{mw}$ off |
| `fold_tmwoff` | the period folds at the coarse convergence | `vio_gs_fold_at_convergence`, $\mathbf{T}_{mw}$ off |
| `liba_follow_fold`, `liba_follow_fold_tmwoff` | 2, ORB-SLAM3 local inertial BA, the map following the window until the fold | §4 items 1 to 4 and the keys of Change 9's prototype |
| `liba_own_fold_tmwoff` | 2, the same map keeping its own metric world | as above without `local_mapper_vi_follow_corrections` |
| `base_thr4` | compute, the mapper limited to 4 threads | `local_mapper_max_threads` 4 |

## 4. Code of the scratch build

The scratch build starts from Change 9's prototype (`local_mapper_vislam.md`, "Prototype used for the replay comparison of 2026-11-25") and adds the following, each behind a key whose default reproduces the working tree.

1. `vio_gs_fold_at_convergence`, default false, keys the prototype's fold after the readvance that follows a converged coarse phase, in `SqrtKeypointVioEstimator::UpdateDelayedMarg`.

```cpp
        mpGsFoldAfterReplace =
            coarseConverged && config.vio_gs_fold_at_convergence;
```

2. `local_mapper_vi_follow_corrections`, default false, separates following the estimator's corrections from the local inertial BA. A following map seeds every new keyframe from the estimator's motion since the newest keyframe held, brought to the map's epoch, and does not replace the seed by its own inertial prediction. This fixes defect 2 of Change 9's comparison. The prototype seeded from its own metric inertial prediction, so its map never shrank with the window before the first coarse installation, and it then applied the window's recovery corrections on top, a cumulative scale of 1.88 by 2.3 s after $T_0$ in replay `2026-11-25_19-51-58`, which matches its map's speed of 1.6 to 1.85 times the window's.

```cpp
    if (mpFollow && carry) {
        T_w_i = carry->Apply(T_w_i);
        T_vio = T_w_i;
        vel_w_i = carry->mScale * (carry->mQ * vel_w_i);
    }
    ...
    Interval& interval = mpIntervals[t_ns];
    interval.mStartTNs = latest;
    interval.mvSamples = std::move(vSamples);
    Integrate(t_ns);
    // A map that follows the estimator's corrections takes the estimator's
    // motion, so its scale is the estimator's.
    if (mpFollow) return;
```

3. A following map's poses are stored in the epoch at which the mapper published them, so `SqrtKeypointVioEstimator::GetLocalMapPoses` carries them to the latest epoch as it does for the NFR mapper.

```cpp
    const bool carry = this->mGsCorrectionLog &&
                       (config.local_mapper_type == LocalMapperType::NFR ||
                        config.local_mapper_vi_follow_corrections);
```

4. `LocalMapperVI::LocalInertialBa` solves only the free columns of $\mathbf{H}$ and $\mathbf{b}$, rather than zeroing the rows of the fixed states in the dense system of the whole map. The result is the same and the solve scales with the window.

```cpp
        const int nf = int(vFree.size());
        MatX Hf(nf, nf);
        VecX bf(nf);
        for (int i = 0; i < nf; i++) {
            bf[i] = b[vFree[i]];
            for (int j = 0; j < nf; j++) Hf(i, j) = H(vFree[i], vFree[j]);
        }
        Hf.diagonal() += (Hf.diagonal() * lambda).cwiseMax(mpLambdaMin);
        const VecX incF = -Hf.ldlt().solve(bf);
        VecX inc = VecX::Zero(b.size());
        for (int i = 0; i < nf; i++) inc[vFree[i]] = incF[i];
```

5. `local_mapper_max_threads`, default 0 for no limit, runs the mapping thread inside a `tbb::task_arena` of that many threads, so that the mapper's parallel loops cannot take the cores of the VIO.

```cpp
    mpLocalMappingThread = std::thread([this] {
        if (mpMaxThreads > 0) {
            tbb::task_arena arena(mpMaxThreads);
            arena.execute([this] { MapLocally(); });
        } else {
            MapLocally();
        }
    });
```

6. Logs. `map_kf_pose.csv` records every keyframe pose of the map after each cycle's optimisation with the map's epoch, written by `MapperBase::MapLocally` through a new `Logger::AddMapKfPose`, so that the map's scale and tilt are measured against the truth directly rather than through the speeds of `vio_local_map.csv`. `AggregateStats::CommitRow` also flushes when a second has passed since its last flush, which fixes defect 5 of Change 9's comparison, the rows lost from rarely written records at SIGINT.

```cpp
        const auto now = std::chrono::steady_clock::now();
        if (mpRowsWrittenToFile % kFlushPeriod == 0 ||
            now - mpLastFlush > std::chrono::seconds(1)) {
            mpStream.flush();
            mpLastFlush = now;
        }
```

7. Build `abl2` adds the tolerances that round 1 found never met (`../context/vislam_ablation_study.md` §2 items 3 and 6). `vio_converge_step`, default $10^{-4}$, and `vio_converge_rel_cost`, default 0, end the estimator's iterations when the step's largest component falls below the first or the cost's decrease below the second times the cost. `local_mapper_vi_liba_iterations`, default 0 for ORB-SLAM3's 10 or 4, and `local_mapper_vi_liba_converge_step`, default $10^{-4}$, do the same for the local inertial BA.

```cpp
                    if ((f_diff > 0 && f_diff < Scalar(1e-6)) ||
                        step_norminf < Scalar(config.vio_converge_step) ||
                        (f_diff > 0 &&
                         f_diff < Scalar(config.vio_converge_rel_cost) *
                                      std::abs(after_error_total))) {
```

8. Build `abl3` adds `vio_gs_dm_coarse_rest_vel_std`, default 0 for none, a zero velocity prior on the keyframe at which the stationary detector last held the body at rest, in the coarse problem of `DelayedMargJob::Coarse` (`../context/vislam_ablation_study.md` §3). `ResetPriorToLastState` records that state as `mpDmRestTNs`, `MakeDelayedJob` passes it with the weight $\frac{1}{\sigma^2}$ to the job, and the linearisation of `Coarse` adds the prior on the keyframe's metric velocity $\mathbf{u}$ when the keyframe is a node of the chain. The rest state is not a keyframe, and `DelayedMargKfChain::Add` drops every inertial measurement until the first keyframe, so the reset also registers the rest state as a keyframe of the store, without which the prior never found its node in the first smoke replay.

```cpp
    mpDm->Reset(boundary, nextIndex);
    // The rest state starts the coarse chain, so that its known zero velocity
    // can enter the coarse problem.
    if (config.vio_gs_dm_coarse_rest_vel_std > 0) mpDm->AddKeyframe(stateId);
```

```cpp
            if (mRestVelW > 0) {
                const auto itRest = nodeIdx.find(mRestTNs);
                if (itRest != nodeIdx.end()) {
                    const int c = 3 * itRest->second;
                    const dm::Vec3<Scalar> rv = u0.template segment<3>(c) +
                                                du.template segment<3>(c);
                    cost += Scalar(0.5) * mRestVelW * rv.squaredNorm();
                    if (H) {
                        for (int k = 0; k < 3; k++)
                            vTriplets.emplace_back(9 + c + k, 9 + c + k,
                                                   mRestVelW);
                        b->template segment<3>(9 + c) += mRestVelW * rv;
                    }
                }
            }
```

9. Build `abl4` turns the constant `kCoarsePositionStd` of `DelayedMargJob`, the standard deviation of a held keyframe position in the coarse problem, 2 cm, into the member `mCoarsePositionStd` set from `vio_gs_dm_coarse_position_std`, default 0.02. In the slow take-off of `t110` the rest anchor held its node for the first 5 s and the scale stayed held, its log variance 1.5 to 84 against the gate of 0.1, because the window had already shrunk each span's displacement to about 1 cm, below the 2.8 cm of the two held positions' noise. The shrink thereby removes the information that would correct it.

```cpp
        job->mCoarsePositionStd = Scalar(config.vio_gs_dm_coarse_position_std);
```

## 5. Rounds

The results of each round and the facts they established are recorded in `../context/vislam_ablation_study.md`, and the logs of round $n$ are under `/ws/logs/slam_ablation/r<n>/`.

| Round | Build | Question | Jobs | Outcome |
|---|---|---|---|---|
| 1 | `abl` | which coupling, mapper and output family | 48 | output must be the window, Change 8 necessary for the present mapper, the fixed ORB-SLAM3 map most accurate but not real time, the NFR mapper cheapest |
| 2 | `abl2` | real time tolerances, decoupling | 48 | VIO tolerance $10^{-3}$ and the capped local inertial BA make both levels real time, decoupled replays deterministic |
| 3 | `abl3` | rest velocity anchor at 0.05 m/s | 66 | take-off lifted, later phases broken where the rest state moves |
| 4 | `abl4` | wider anchors, held position deviation, chain length | 49 | wide anchors do not lift the take-off, 5 mm deviation overconfident, `t108` a stress bag |
| 5 | `abl4` | longer window, shorter detector window | 42 | `vio_max_states` above 3 aborts the estimator, the detector window does not set the release |
| 6 | `abl4` | the finalists with the rows on, two repetitions on seven bags | 49 | every finalist failed `t108` or `t111` in some replay |
| 7 | `abl4` | synchronous coarse jobs | 28 | every failure removed within the round |
| 8 | `abl4` | the visual side of the take-off | 21 | a triangulation baseline of 0.2 lifts the slow take-off, a long coarse phase still fails `t108` |
| 9 | `abl4` | the local inertial BA on the synchronous estimator | 14 | no better map than the NFR mapper's at twice the cost |
| 10, 10b | `abl4` | combinations, bounding the coarse phase | 28, 21 | the easier convergence test rescues `t108` |
| 11, 12 | `abl4` | repetitions across rounds | 14, 28 | frames dropped under load make every replay load dependent, the rows on fail in some replays |
| 13 | `abl4` | the recommendation, four replays per bag | 21 | one replay of 28 above 5 m |

Bags added after §2.1. `/ws/data/telemetry_106` (flight `2026-11-24_18-15-31`, slow, 168 s of bag), `/ws/data/telemetry_111` (`2026-11-25_16-50-53`, mid, 208 s) and `/ws/data/telemetry_108` (`2026-11-24_23-01-56`, fast, 4.9 m/s at 2 s, 239 s).

## 6. Decision

The comparison of all candidates is `../context/vislam_ablation_study.md` §16, from 477 replays over thirteen rounds, and the table is reproduced in §6.5 below.

### 6.1 The architecture

The recommended system is of the first family of §3.1, a map that inherits the window's scale and gravity, which is the design of VINS-Mono [1] and of Basalt's own NFR mapping [3]. It has two levels that run in parallel on separate threads, and information flows in one direction only, from the window to the map. The window estimates scale and gravity during the take-off, folds them into its state once they have converged, and publishes the pose. The map receives the window's keyframes, its marginalisation packets and its gravity and scale corrections, and refines a larger window of keyframes without ever acting on the estimator. The mathematics of every component is in `../context/vislam_ablation_study.md` §17, whose subsection numbers the table below cites.

| Level | Component | Setting | Key and value | Why, with the evidence of §6.4 |
|---|---|---|---|---|
| 1, VIO window | published pose | the window's own pose, no correction by the map | `vio_global_map_drift_pos_std` 0 | 17.2 item 1, change 1 of §6.4 |
| 1 | coupling to the map | none, the window never sees the mapper's poses | `vio_local_map_pos_std` 0 | 17.2 item 2, change 2 |
| 1 | coarse gravity and scale jobs | run in the VIO thread and installed at the marginalisation that started them | `vio_gs_dm_async` false | 17.4 item 1, change 19 |
| 1 | end of the coarse phase | three consecutive installations that released the scale with a step of at most 0.02 | `vio_gs_dm_coarse_converge_step` 0.02, `vio_gs_dm_coarse_converge_count` 3 | 17.4 item 2, change 23 |
| 1 | end of the gravity and scale period | folded at the coarse convergence, after one readvance at the final block, with no delayed phase | `vio_gs_fold_at_convergence` true | 17.4 item 3, change 6 |
| 1 | landmark triangulation | a new landmark needs a baseline of 0.2 in the window's units | `vio_min_triangulation_dist` 0.2 | 17.6 item 1, change 20 |
| 1 | solver termination | the Levenberg-Marquardt loop ends when the step's largest component falls below $10^{-3}$ | `vio_converge_step` $10^{-3}$ | 17.5, change 16 |
| 2, local mapper | optimisation | the NFR mapper, bundle adjustment with the relative pose and roll pitch factors recovered from the window's marginalisation | `local_mapper_type` NFR | 17.3 item 2, change 4 |
| 2 | gravity and scale | follows every correction of the window's correction log through `LocalMapper::ApplyGravityScaleCorrection` | none, existing behaviour | 17.3 item 2 |

Every other setting is that of the working tree's `data/sitl_config_vo.json`. Two properties follow from this design and are what the comparison rewarded. First, the window's accuracy is a property of the estimator alone, since no mapper timing can enter it, and every candidate in which the map's world acted on the output or the window either worsened the output (`../context/vislam_ablation_study.md` §2 item 1) or made it depend on the mapper's timing (§14, §15). Second, the map's scale and gravity are the window's, carried by the relative translations and roll pitch factors of the marginalisation and kept consistent through the take-off by the correction log, so the map needs no scale estimator of its own and stays inside its real time budget.

### 6.2 What it achieves against the requirements

| Requirement | Recommended (`Bs_tri02_cc`, 28 replays) | Working tree | Master |
|---|---|---|---|
| 1, map scale error and tilt p95, mean | 0.072, 1.4° | 0.19, 3.3° | not logged |
| 1, window scale error (mean) and tilt p95 (worst) | 0.066, 2.3° | 0.15, 2.4° | 1.18, 12.4° |
| 2, mapper busy p95 at worst against 300 ms | 122 ms | 826 ms | 401 ms |
| 3, VIO `measure` p95 at worst against 54 ms | 11 ms | 41.6 ms | 23.9 ms |
| 4, error RMS on slow, mid and fast bags | 1.45, 2.10, 2.58 m | 3.94, 4.07, 9.91 m | 49, 28, 24 m |
| replays over 5 m | 1 of 28 | 2 of 7 | 6 of 7 |

### 6.3 Changes to bring it into the working tree

Configuration only, in `data/sitl_config_vo.json`.

| Key | Working tree | Recommended |
|---|---|---|
| `vio_global_map_drift_pos_std` | 0.15 | 0 |
| `vio_local_map_pos_std` | 0.15 | 0 |
| `vio_gs_dm_async` | true | false |
| `vio_gs_dm_coarse_converge_step` | 0.01 | 0.02 |
| `vio_gs_dm_coarse_converge_count` | 5 | 3 |
| `vio_min_triangulation_dist` | 0.05 | 0.2 |
| `local_mapper_type` | VI | NFR |

Code, two keys of the scratch build, each inert at its default.

1. `vio_gs_fold_at_convergence`, default false, §4 item 1 with the estimator change of Change 9's prototype (`local_mapper_vislam.md`), in `SqrtKeypointVioEstimator::UpdateDelayedMarg` and `marginalize`, and the members `mpGsFoldAfterReplace` and `mpGsFoldPending` of `sqrt_keypoint_vio.h`.
2. `vio_converge_step`, default $10^{-4}$, §4 item 7, in `SqrtKeypointVioEstimator::optimize`. The relative cost criterion `vio_converge_rel_cost` of the scratch build is not to be ported, since the estimator's total cost is near zero once the prior's dropped constant is counted (`../context/vislam_ablation_study.md` §2 item 6 and the analysis of round 2).

Diagnostics worth porting, §4 item 6, the time based flush of `AggregateStats::CommitRow`, which fixes defect 5 of Change 9's comparison, and `map_kf_pose.csv`, which measures the map against the truth.

Backwards compatibility. Both keys default to the working tree's behaviour, and every configuration source must carry them (`vio_config_json.md`, missing keys are fatal). The configuration changes alter only the SITL file. The visual inertial mapper, Change 8 and Change 9 stay available behind `local_mapper_type` VI, unused by the recommendation.

### 6.4 Every change tested, with its controlled comparison and verdict

Each row is one change of `../context/vislam_ablation_study.md` §17, compared between two variants that differ in that change alone wherever the matrix of §7 holds such a pair, and between pooled candidates of §6.5 (named K1 to K11 there) otherwise. Errors are the output's position error RMS in metres, per bag in the order the bags are named. Slow and mid take-offs differ between replays of one variant by the load dependent loss of frames of §2.2, so a single bag's difference between two single replays is weaker evidence than a pooled one, and the verdict rests on the pooled comparison where one exists.

| # | Change, key and values tested | §17 | Controlled comparison | Measured effect | Verdict |
|---|---|---|---|---|---|
| 1 | output correction $\mathbf{T}_{mw}$ off, `vio_global_map_drift_pos_std` 0.15 to 0 | 17.2 item 1 | `liba_follow_fold` against `liba_follow_fold_tmwoff`, round 1, bags `t110`, `t113`, `t114`, `t118` | 23.7, 47.5, 16.2, 13.2 m with it, 10.4, 1.65, 0.607, 1.07 m without, and the working tree a mean of 3.56 m with it against 3.74 m without | adopted, off |
| 2 | local map rows off, `vio_local_map_pos_std` 0.15 to 0 | 17.2 item 2 | K6 against K7 and K9 against K10, pooled, and `F1_sync` across rounds 7 and 11 | mixed. On the base estimator the rows were better, a mean of 1.97 against 2.13 m, 14 % against 19 % of replays over 5 m and a worst replay of 11.6 against 21.1 m. With changes 20 and 23 they gave the lower mean, 1.69 against 1.96 m, but 10 % against 4 % of replays over 5 m and a worst replay of 34.7 against 5.31 m, and a third repetition of `F1_sync` failed two bags that round 7 had held, at 10.8 and 11.6 m, since the mapper's timing enters the window | adopted, off, for robustness and so that the window does not depend on the mapper's timing |
| 3 | Change 8 of `local_mapper_vislam.md` on the VI mapper, its three keys 0 in `noc8` | 17.3 item 1 | `base` against `noc8`, round 1 | without it the map's 4 s scale error rose to 0.38 on `t114` and `t118` against 0.08 to 0.22, and the output to 5.8 and 6.9 m on `t113` and `t118` against 4.08 and 2.68 m | necessary for the VI mapper, which change 4 replaces |
| 4 | NFR mapper in place of the VI mapper, `local_mapper_type` VI to NFR | 17.3 item 2 | `tmwoff` against `nfr_tmwoff`, round 1, and K2 against K10, pooled | map 4 s scale error 0.055 to 0.11 against 0.08 to 0.22 in round 1, and 0.072 against 0.187 pooled, mapper busy p95 at worst 122 against 826 ms | adopted |
| 5 | ORB-SLAM3 local inertial BA following the window, in place of the NFR mapper | 17.3 item 3 | K8 against K6, both with the rows on, and K11 against K10, both decoupled, pooled | map 4 s scale error 0.087 against 0.081 and 0.094 against 0.072, map tilt p95 at worst 2.75 against 3.64° and 4.35 against 2.28°, mapper busy p95 at worst 322 against 128 ms and 305 against 122 ms, and 333 ms for `F3_A_rt` in round 6 | rejected, no better map at more than twice the cost and over the 300 ms budget |
| 6 | fold at the coarse convergence, `vio_gs_fold_at_convergence` false to true | 17.4 item 3 | `tmwoff` against `fold_tmwoff`, round 1 | 9.93, 1.84, 1.39, 1.79 m without it, 9.97, 1.87, 1.37, 1.33 m with it, the fast take-off improved by 0.46 m and the others unchanged within 0.05 m | adopted |
| 7 | local inertial BA keeping its own metric world, `local_mapper_vi_follow_corrections` false | 17.3 item 3.1 | `A_dec_rt` against `Aown_dec_rt`, round 2 | on the failed take-off of `t110` the own world map reached a tilt p95 of 42.7° and a 4 s scale error of 2.17 against 2.3° and 0.12 | rejected, the map must follow the window until the fold |
| 8 | free column solve of the local inertial BA | 17.3 item 3.2 | no pair, every LIBA variant has it | by (I3) of §17.1 the same step as the zeroed rows of Change 9's prototype, solved at the size of the window | kept with the LIBA mapper, not ported since change 5 rejects that mapper |
| 9 | real time settings of the local inertial BA, 4 iterations, step tolerance $10^{-3}$, 27 keyframes, 4 threads | 17.3 item 3.3 | `A_dec` against `A_dec_rtmap`, round 2 | busy median 164 to 312 ms down to 36 to 74 ms, map 4 s scale error 0.04 to 0.12, window identical, busy p95 still 101 to 538 ms | necessary for the LIBA mapper, insufficient for its budget |
| 10 | mapper limited to 4 threads, `local_mapper_max_threads` 0 to 4 | 17.3 item 3.4 | `base` against `base_thr4`, round 1 | VIO `measure` p95 10.7 to 40.3 ms against 11.4 to 40.2 ms, mapper busy median 153 to 261 ms against 189 to 366 ms, 20 to 80 % slower | rejected, no gain for the VIO and a slower mapper |
| 11 | rest velocity anchor at 0.05 m/s, `vio_gs_dm_coarse_rest_vel_std` 0 to 0.05 | 17.4 item 4 | `B` against `B_rest`, round 3 | $R_\text{win}[-1, 2]$ of the slow and mid bags rose from 0.22 to 0.28 to 0.55 to 0.80, except `t110`, but `t113` failed at 28.2 m against 2.56 m and `t118` at 7.46 m against 1.30 m, since the rest state moved at 0.12 to 0.32 m/s on half the bags | rejected |
| 12 | rest velocity anchor at 0.2 and 0.4 m/s | 17.4 item 4 | `B_r02` and `B_r04`, round 4, against `B` of round 3 | $R_\text{win}[-1, 2]$ of 0.22 to 0.41, no lift of the take-off, and `t108` at 23.8 and 46.0 m | rejected, wide enough to be right is too wide to inform |
| 13 | coarse step limit 0.1 to 0.2, `vio_gs_dm_coarse_step_max` | 17.4 item 7 | `B_rest` against `B_rest_s2`, round 3 | best take-off ratios of any variant, $R_\text{win}[-1, 2]$ of 0.96 to 1.45, and one of two replays of `t110` at 10.7 m | rejected, not robust |
| 14 | coarse held position deviation 2 cm to 5 mm, `vio_gs_dm_coarse_position_std` | 17.4 item 5 | `B_r02` against `B_r02_p005`, round 4 | `t111` and `t113` at 22.8 and 20.1 m against 1.66 and 3.02 m, and `B_p005` failed `t108`, `t111` and `t113` at 48.2, 26.1 and 16.5 m | rejected, overconfident |
| 15 | coarse chain of 30 to 60 keyframes, `vio_gs_dm_coarse_max_keyframes` | 17.4 item 6 | `B_r02` against `B_r02_k60`, round 4 | `t108` 23.8 to 4.24 m, `t110` 3.98 to 11.0 m, the rest within 0.3 m | not adopted, mixed |
| 16 | VIO step tolerance $10^{-4}$ to $10^{-3}$, `vio_converge_step` | 17.5 | `A_dec` against `A_dec_rt`, round 2, and `base` against `base_rtvio` | converged frames 14 % to 70 %, median iterations 8 to 3, `measure` p95 17 to 30 ms down to 5 to 10 ms, mean error 3.61 to 1.97 m on the decoupled pair and 3.56 to 3.87 m on the working tree | adopted, for real time |
| 17 | relative cost tolerance, `vio_converge_rel_cost` | 17.5 | not run, 0 in every variant | the estimator's total cost is near zero once the prior's dropped constant is counted, so the test is ill posed | not ported |
| 18 | window of 6 or 8 full states, `vio_max_states` 3 to 6 or 8 | 17.7 item 1 | `B_ms6`, `B_ms8`, round 5 | every replay aborted at `LandmarkBlockAbsDynamic::allocateLandmark` about 7 s into the bag | rejected, open defect 2 of §6.6 |
| 19 | synchronous coarse jobs, `vio_gs_dm_async` true to false | 17.4 item 1 | K5 against K7, pooled, and round 6 against round 7 | mid and fast errors 12.8 and 13.1 m down to 1.95 and 1.68 m, mean 8.37 to 2.13 m, and within round 7 no replay of 28 above 3.4 m against failures of 19 to 48 m for every finalist of round 6 | adopted |
| 20 | triangulation baseline 0.05 to 0.2, `vio_min_triangulation_dist` | 17.6 item 1 | `B_sync` against `Bs_tri02`, round 8, and `Bs_cc` against `Bs_tri02_cc`, round 10b | $R_\text{win}[-1, 2]$ of slow and mid bags 0.14 to 0.28 up to 0.24 to 0.67, error lower on six of seven bags, `t108` failed at 15.6 m without change 23 and 4.39 m with it | adopted, with change 23 |
| 21 | triangulation baseline 0.3 | 17.6 item 1 | `Bs_tri03`, round 10, against `Bs_tri02` | 1.04 to 1.69 m on six bags, `t108` at 11.4 m | not adopted, `t108` |
| 22 | triangulation parallax 0.9° to 2°, `vio_min_triangulation_parallax_deg` | 17.6 item 2 | `B_sync` against `Bs_par2`, round 8 | `t111` and `t113` failed at 31.8 and 15.5 m, the window starved of landmarks | rejected |
| 23 | easier coarse convergence test, $\varepsilon$ 0.01 to 0.02 and $K$ 5 to 3 | 17.4 item 2 | `Bs_tri02` against `Bs_tri02_cc`, round 10b, and K7 against K10, pooled | `t108` folded at 4.0 s and recovered, 15.6 to 4.39 m, and `t118` folded too early, 1.47 to 2.32 m; with change 20 pooled, slow error 2.56 to 1.45 m and replays over 5 m 19 % to 4 % | adopted, with change 20 |
| 24 | observation deviation 0.5 to 1.0 px, `vio_obs_std_dev` | 17.6 item 3 | `B_sync` against `Bs_obs1`, round 8, and `Bs_tri02` against `Bs_tri02_obs1`, round 10 | `t108` at 18.4 m against 1.95 m, and with change 20 `t110` at 5.65 m against 2.82 m | not adopted |
| 25 | coarse delay 200 to 100, `vio_gs_dm_delay` | 17.4 item 8 | `Bs_tri02` against `Bs_tri02_d100`, round 10b | five bags worse, `t113` 2.06 to 8.51 m and `t114` 0.531 to 2.68 m, `t108` 15.6 to 2.84 m | rejected, moves the coarse phase into the delayed phase without ending the period |
| 26 | stationary detector window 0.5 to 0.25 s, `vio_stationary_window_s` | 17.7 item 2 | `B` against `B_sw025`, round 5 | identical on `t110` and `t114`, the flag clearing where the SHOE statistic and the flow both crossed their tolerances | no effect |

### 6.5 The comparison of the pooled candidates

Eleven candidates were pooled across the rounds that ran them, so that the load dependent loss of frames of §2.2 counts against every candidate alike. Their composition is given first, with the change numbers of §6.4, and their metrics follow by requirement. A metric over bags is the mean, or the worst, of the per bag medians, and the failure columns count single replays. K3 and K4 ran only on the four bags of round 1, without `t106`, `t108` and `t111`. The tables are produced by `/ws/scratch/ablation/final_table.py` and written to `/ws/logs/slam_ablation/final_table.md`.

| Candidate | Variant | Mapper | $\mathbf{T}_{mw}$ | Rows | Coarse jobs | Fold at convergence | Convergence $\varepsilon$, $K$ | VIO $\epsilon_\text{step}$ | Baseline | Replays, bags |
|---|---|---|---|---|---|---|---|---|---|---|
| K1 | `master` | NFR, the build of `master` | off | off | – | – | – | $10^{-4}$ | 0.05 | 7, 7 |
| K2 | `base`, the working tree | VI with Change 8 | on | on | async | no | 0.01, 5 | $10^{-4}$ | 0.05 | 7, 7 |
| K3 | `tmwoff` | VI with Change 8 | off | on | async | no | 0.01, 5 | $10^{-4}$ | 0.05 | 4, 4 |
| K4 | `liba_follow_fold_tmwoff` | LIBA following, prototype settings | off | on | async | yes | 0.01, 5 | $10^{-4}$ | 0.05 | 4, 4 |
| K5 | `B` | NFR | off | off | async | yes | 0.01, 5 | $10^{-3}$ | 0.05 | 19, 7 |
| K6 | `F1_sync` | NFR | off | on | sync | yes | 0.01, 5 | $10^{-3}$ | 0.05 | 21, 7 |
| K7 | `B_sync` | NFR | off | off | sync | yes | 0.01, 5 | $10^{-3}$ | 0.05 | 21, 7 |
| K8 | `A_rt_sync` | LIBA following, real time | off | on | sync | yes | 0.01, 5 | $10^{-3}$ | 0.05 | 7, 7 |
| K9 | `F1s_tri02_cc` | NFR | off | on | sync | yes | 0.02, 3 | $10^{-3}$ | 0.2 | 21, 7 |
| K10 | `Bs_tri02_cc`, recommended | NFR | off | off | sync | yes | 0.02, 3 | $10^{-3}$ | 0.2 | 28, 7 |
| K11 | `As_dec_tri02_cc` | LIBA following, real time | off | off | sync | yes | 0.02, 3 | $10^{-3}$ | 0.2 | 7, 7 |

Read along a column, each step from K2 to K10 switches one group of changes. K2 to K3 is change 1, K3 to K5 changes 2, 4, 6 and 16, K5 to K7 change 19, and K7 to K10 changes 20 and 23. K6, K8, K9 and K11 are the siblings of K7 and K10 with the rows on (change 2) or the LIBA mapper (change 5).

Requirement 1, scale and gravity of the window and the map.

| Candidate | $R_\text{win}[-1, 2]$ slow and mid, min | $R_\text{win}[-1, 2]$ fast, min | $R_\text{win}[2, 5]$ slow and mid, min | window 4 s scale error, mean | window tilt p95 (°), max | map 4 s scale error, mean | map 4 s scale error, max | map tilt p95 (°), mean | map tilt p95 (°), max |
|---|---|---|---|---|---|---|---|---|---|
| K1 | 0.132 | 0.29 | 0.1 | 1.18 | 12.4 | – | – | – | – |
| K2 | 0.129 | 0.25 | 0.0902 | 0.147 | 2.39 | 0.187 | 0.393 | 3.33 | 4 |
| K3 | 0.135 | 0.873 | 0.0763 | 0.527 | 1.64 | 0.345 | 0.987 | 5.25 | 12 |
| K4 | 0.135 | 0.879 | 0.0763 | 0.611 | 1.54 | 0.209 | 0.316 | 2.22 | 3.76 |
| K5 | 0.146 | 0.241 | 0.0992 | 0.256 | 2.79 | 0.265 | 0.979 | 2.42 | 4.04 |
| K6 | 0.135 | 0.23 | 0.111 | 0.0794 | 2.12 | 0.0806 | 0.178 | 1.8 | 3.64 |
| K7 | 0.135 | 0.263 | 0.115 | 0.0888 | 2.17 | 0.0886 | 0.182 | 1.79 | 3.84 |
| K8 | 0.135 | 0.27 | 0.115 | 0.0901 | 2.09 | 0.0865 | 0.191 | 1.81 | 2.75 |
| K9 | 0.17 | 0.746 | 0.233 | 0.063 | 2.44 | 0.0762 | 0.114 | 1.42 | 2.11 |
| K10 | 0.163 | 0.767 | 0.193 | 0.0655 | 2.27 | 0.0716 | 0.113 | 1.42 | 2.28 |
| K11 | 0.152 | 0.591 | 0.292 | 0.111 | 6.08 | 0.0936 | 0.209 | 2.31 | 4.35 |

Requirements 2 and 3, real time of the mapper and the VIO.

| Candidate | mapper busy median (ms), mean | mapper busy p95 (ms), max | mapper cycles over 300 ms, mean fraction | VIO `measure` p95 (ms), max | VIO frames over 54 ms, mean fraction | VIO converged fraction, mean |
|---|---|---|---|---|---|---|
| K1 | 68.3 | 401 | 0.0362 | 23.9 | 0.000128 | 0.677 |
| K2 | 215 | 826 | 0.303 | 41.6 | 0.00709 | 0.335 |
| K3 | 219 | 796 | 0.279 | 38.9 | 0.00607 | 0.346 |
| K4 | 235 | 646 | 0.321 | 31 | 0.00978 | 0.285 |
| K5 | 58.4 | 126 | 0 | 8.41 | 0 | 0.818 |
| K6 | 55.9 | 128 | 0 | 10.5 | 0 | 0.797 |
| K7 | 57.7 | 123 | 0 | 11.4 | 0 | 0.804 |
| K8 | 48.3 | 322 | 0.0236 | 11.6 | 0 | 0.799 |
| K9 | 55 | 116 | 0 | 11.4 | 0 | 0.784 |
| K10 | 56.5 | 122 | 0 | 11 | 0 | 0.79 |
| K11 | 46.9 | 305 | 0.0129 | 11 | 0 | 0.807 |

Requirement 4 and the output, take-off and accuracy.

| Candidate | first free coarse job (s) slow and mid, max | error RMS slow (m), mean | error RMS mid (m), mean | error RMS fast (m), mean | error RMS all bags (m), mean | replays over 5 m, fraction | error RMS, worst replay (m) | error RMS all bags (m), worst | error max (m), worst | sim3 scale over 30 s, mean |
|---|---|---|---|---|---|---|---|---|---|---|
| K1 | 5.48 | 49.2 | 28.2 | 23.8 | 36 | 0.86 | 132 | 132 | 603 | 4.97 |
| K2 | 5.43 | 3.94 | 4.07 | 9.91 | 5.68 | 0.29 | 17.1 | 17.1 | 31.1 | 1.14 |
| K3 | 3.16 | 5.66 | 1.84 | 1.79 | 3.74 | 0.25 | 9.93 | 9.93 | 16.3 | 2.64 |
| K4 | 2.59 | 5.48 | 1.65 | 1.07 | 3.42 | 0.25 | 10.4 | 10.4 | 17.2 | 3.4 |
| K5 | 5.08 | 2.28 | 12.8 | 13.1 | 8.37 | 0.21 | 24.8 | 24.8 | 39.9 | 1.41 |
| K6 | 4.67 | 2.31 | 1.76 | 1.66 | 1.97 | 0.14 | 11.6 | 3.32 | 13.3 | 1.03 |
| K7 | 4.67 | 2.56 | 1.95 | 1.68 | 2.13 | 0.19 | 21.1 | 3.38 | 9.76 | 1.05 |
| K8 | 4.67 | 2.66 | 1.69 | 1.97 | 2.19 | 0.00 | 3.66 | 3.66 | 8.65 | 1.06 |
| K9 | 4.84 | 1.35 | 1.67 | 2.22 | 1.69 | 0.10 | 34.7 | 2.63 | 6.09 | 0.998 |
| K10 | 5.19 | 1.45 | 2.1 | 2.58 | 1.96 | 0.04 | 5.31 | 3.18 | 7.85 | 0.987 |
| K11 | 4.33 | 1.76 | 8.11 | 1.93 | 3.63 | 0.14 | 14 | 14 | 22.5 | 1.03 |

K8 ran in one round only, so its failure rate of 0 rests on 7 replays against 28 for K10. Note, 2026-11-26. This section previously held one table with the candidates as columns named by their variants and requirements as rows. It was transposed and split, and K3 and K4 of `final_table.md` added, so that each candidate's composition can be read beside its metrics.

### 6.6 Open defects and what remains

1. The slow take-off still loses most of its scale over the first 2 s, $R_\text{win}[-1, 2]$ of 0.15 to 0.3 on the slow bags, and recovers by about 5 s. The cause is the visual shrink of `takeoff_scale_initialisation.md` §14.6, which the baseline of 0.2 reduces but does not remove.
2. `vio_max_states` above 3 aborts the estimator at `LandmarkBlockAbsDynamic::allocateLandmark` (§8 item 1 of the context file).
3. Replays drop frames in the ROS transport by an amount that depends on the host's load (§15), so a single replay of a slow take-off is not evidence, and the harness pools rounds.
4. Outstanding, flights of the recommended configuration in SITL at real time, a measurement of both levels on the target edge device, and the porting of §6.3 with the unit tests of Change 11 of `stationary_warm_start.md` rerun.

## 7. Composition of every variant

Every variant run, generated from `/ws/scratch/ablation/make_configs.py` and the `runs.csv` of each round, so that each name maps to the exact settings it ran with. Columns not listed take the values of `data/sitl_config_vo.json`. The rows column is `vio_local_map_pos_std` above 0, the $\mathbf{T}_{mw}$ column `vio_global_map_drift_pos_std` above 0, which fits only with the VI or LIBA mapper (`doc/VIO.md` §3.2.10), and "real time" is the LIBA setting of change 9 of §6.4.

| Variant | Mapper | $\mathbf{T}_{mw}$ | Rows | Fold | Coarse jobs | Converge $\varepsilon$, $K$ | VIO $\epsilon_\text{step}$ | Baseline | Other | Rounds |
|---|---|---|---|---|---|---|---|---|---|---|
| `master` | NFR, the build of `master` | off | off | – | – | – | $10^{-4}$ | 0.05 | its own configuration | 1, 6 |
| `base` | VI, Change 8 | on | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1, 6 |
| `tmwoff` | VI, Change 8 | off | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `decoupled` | VI, Change 8 | off | off | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `noc8` | VI, no Change 8 | on | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `nfr` | NFR | on, inert with NFR | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `nfr_tmwoff` | NFR | off | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `liba_follow_fold` | LIBA, follows | on | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `liba_follow_fold_tmwoff` | LIBA, follows | off | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `liba_own_fold_tmwoff` | LIBA, own world | off | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `base_thr4` | VI, Change 8 | on | on | no | async | 0.01, 5 | $10^{-4}$ | 0.05 | 4 mapper threads | 1 |
| `fold_tmwoff` | VI, Change 8 | off | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 1 |
| `A` | LIBA, follows | off | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 2 |
| `A_dec_rt` | LIBA, follows, real time | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 2 |
| `B_nfr_dec_rt` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 2 |
| `A_dec` | LIBA, follows | off | off | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 2 |
| `A_dec_rtmap` | LIBA, follows, real time | off | off | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 2 |
| `A_rt` | LIBA, follows, real time | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 2 |
| `Aown_dec_rt` | LIBA, own world, real time | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 2 |
| `B_nfr_fold` | NFR | off | on | yes | async | 0.01, 5 | $10^{-4}$ | 0.05 | – | 2 |
| `base_rtvio` | VI, Change 8 | on | on | no | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 2 |
| `B` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 3, 5, 6 |
| `B_rest` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s | 3 |
| `B_rest_s2` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s, coarse step 0.2 | 3 |
| `B_rest_rows` | NFR | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s | 3 |
| `A_rt_rest` | LIBA, follows, real time | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s | 3 |
| `A_dec_rt_rest` | LIBA, follows, real time | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s | 3 |
| `B_p005` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | held position 0.005 m | 4 |
| `B_r02` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s | 4 |
| `B_r04` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.4 m/s | 4 |
| `B_r02_p005` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s, held position 0.005 m | 4 |
| `B_r02_k60` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s, chain 60 | 4 |
| `B_r02_rows` | NFR | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s | 4 |
| `A_rt_r02` | LIBA, follows, real time | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s | 4 |
| `B_ms6` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | 6 states | 5 |
| `B_ms8` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | 8 states | 5 |
| `B_sw025` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | detector 0.25 s | 5 |
| `B_rest_ms6` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s, 6 states | 5 |
| `B_rest_ms8` | NFR | off | off | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.05 m/s, 8 states | 5 |
| `F1_B_rows` | NFR | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 6 |
| `F3_A_rt` | LIBA, follows, real time | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | – | 6 |
| `F4_B_r02_rows` | NFR | off | on | yes | async | 0.01, 5 | $10^{-3}$ | 0.05 | rest anchor 0.2 m/s | 6 |
| `B_sync` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | – | 7, 12 |
| `F1_sync` | NFR | off | on | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | – | 7, 11 |
| `Bs_tri02` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.2 | – | 8 |
| `Bs_par2` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | parallax 2.0° | 8 |
| `Bs_obs1` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | obs 1.0 px | 8 |
| `A_rt_sync` | LIBA, follows, real time | off | on | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | – | 9 |
| `A_dec_rt_sync` | LIBA, follows, real time | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.05 | – | 9 |
| `Bs_tri03` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.3 | – | 10 |
| `Bs_tri02_obs1` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.2 | obs 1.0 px | 10 |
| `F1s_tri02` | NFR | off | on | yes | sync | 0.01, 5 | $10^{-3}$ | 0.2 | – | 10 |
| `As_tri02` | LIBA, follows, real time | off | on | yes | sync | 0.01, 5 | $10^{-3}$ | 0.2 | – | 10 |
| `Bs_cc` | NFR | off | off | yes | sync | 0.02, 3 | $10^{-3}$ | 0.05 | – | 10b |
| `Bs_tri02_cc` | NFR | off | off | yes | sync | 0.02, 3 | $10^{-3}$ | 0.2 | – | 10b, 12, 13 |
| `Bs_tri02_d100` | NFR | off | off | yes | sync | 0.01, 5 | $10^{-3}$ | 0.2 | delay 100 | 10b |
| `F1s_tri02_cc` | NFR | off | on | yes | sync | 0.02, 3 | $10^{-3}$ | 0.2 | – | 11, 12 |
| `As_dec_tri02_cc` | LIBA, follows, real time | off | off | yes | sync | 0.02, 3 | $10^{-3}$ | 0.2 | – | 13 |

### 7.1 Selected architectures of the first ablation

The first ablation chose the window, and with it the system of §6.1, the NFR mapper decoupled from the window. The strongest visual inertial alternative was the local inertial BA with its rows on. Both are drawn here from the pooled comparison of §6.5. Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the NFR mapper, `Bs_tri02_cc` (K10), selected. The window estimates gravity and scale in its synchronous coarse jobs, folds them into its state once three installations in a row have moved the scale by at most 0.02, and publishes its own pose. The NFR mapper follows each of the window's gravity and scale corrections, recovers relative pose and roll pitch factors from the window's marginalisation packets and adjusts at most 30 keyframes, but never acts on the window. Over 28 replays on seven bags it reached an output RMS of 1.96 m on average and 3.18 m on the worst bag, with one replay above 5 m, a map 4 s scale error of 0.072 and a map tilt p95 of 1.42°, a mapper busy p95 of at most 122 ms against the 300 ms keyframe period and a window `measure` p95 of at most 11 ms against the 54 ms frame period.

```text
     LEVEL 1, VIO WINDOW, every frame                            LEVEL 2, NFR MAPPER, every keyframe    
     ================================                            ===================================    
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+
| Stationary detector. Zero motion terms |
| on the ground, a rest prior at the     |
| release.                               |
+----------------------------------------+
                    v
+----------------------------------------+
| Triangulate new landmarks with a       |
| baseline of at least 0.2.              |
+----------------------------------------+
                    v
+----------------------------------------+
| Window LM over 3 states, stopped when  |
| the largest step is below 1e-3.        |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| Apply every gravity and scale          |
| each marginalisation, synchronous in   |                    | correction of the window to the map.   |
| the VIO thread, installed at once.     |                    |                                        |
| Converged after 3 installs with steps  |                    |                                        |
| of at most 0.02.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ keyframe, packet   +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its            |
|                                        |                    | marginalisation packet. Detect 1,800   |
|                                        |                    | ORB corners.                           |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Match against 100 bag of words         |
                    |                                         | candidates and 5 temporal neighbours.  |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Recover relative pose and roll pitch   |
                    |                                         | factors from the packet.               |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+                    +----------------------------------------+
| OUTPUT. The window's own pose. No rows |                    | NFR bundle adjustment over at most 30  |
| and no T_mw.                           |                    | keyframes. The map never acts on the   |
|                                        |                    | window.                                |
+----------------------------------------+                    +----------------------------------------+
```

VIO with the local inertial BA, `A_rt_sync` (K8), not selected. The window is that of `B_sync`, with the older convergence test (0.01 and 5) and the baseline of 0.05, and the map's refined keyframe poses enter it as relative pose rows from the first free coarse job. The mapper is ORB-SLAM3's local inertial BA with its real time settings, following the window's corrections. Over 7 replays it reached 2.19 m on average and 3.66 m at worst with no replay above 5 m, a map scale error of 0.087 and a tilt p95 of 1.81°, with a busy p95 of 322 ms, above the 300 ms budget. Change 5 of §6.4 rejected it as no better a map at more than twice the cost.

```text
     LEVEL 1, VIO WINDOW, every frame                            LEVEL 2, LIBA MAPPER, every keyframe   
     ================================                            ====================================   
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+
| Stationary detector. Zero motion terms |
| on the ground, a rest prior at the     |
| release.                               |
+----------------------------------------+
                    v
+----------------------------------------+
| Triangulate new landmarks with a       |
| baseline of at least 0.05.             |
+----------------------------------------+
                    v
+----------------------------------------+
| Window LM over 3 states, stopped when  |
| the largest step is below 1e-3.        |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| Apply every gravity and scale          |
| each marginalisation, synchronous in   |                    | correction of the window to the map.   |
| the VIO thread, installed at once.     |                    |                                        |
| Converged after 5 installs with steps  |                    |                                        |
| of at most 0.01.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ keyframe           +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe. Detect 1,800 ORB  |
|                                        |                    | corners, match 100 bag of words        |
|                                        |                    | candidates and 5 neighbours.           |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Local inertial BA, ORB-SLAM3 window of |
                    |                                         | 10 or 25 keyframes, outer keyframes    |
                    |                                         | fixed, 4 iterations, step 1e-3, 4      |
                    |                                         | threads.                               |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses.    |
| enter the window LM as relative pose   |                    |                                        |
| rows at 0.15 m, opened at the first    |                    |                                        |
| free coarse job.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. The window's own pose. No      |
| T_mw.                                  |
+----------------------------------------+
```

## 8. Second ablation, the level two mapper and the coupling between the levels

### 8.1 Motivation

The first ablation (§1 to §7) fixed the window. Its recommended estimator, `Bs_tri02_cc`, gives a real time, scale and gravity corrected localisation with synchronous coarse jobs and a fold at the coarse convergence after one readvance. It left the second level open. The NFR mapper won only as a decoupled map that never acts on the window, and the first ablation did not test whether a map can feed the window once the window's scale and gravity are fixed. The target architecture is now two levels, a VIO window that feeds a mapper which is a local mapper without loop closure and optimises the whole map when a loop closes, so that the mapper absorbs the two upper levels that were previously planned. The second ablation therefore decides three things.

1. What the mapper is, among the NFR mapper, the working tree's visual inertial mapper and three ORB-SLAM3 style local inertial bundle adjustments that differ in how they treat the keyframes outside their inertial window.
2. How the mapper accepts the window's corrections, that is whether it follows the gravity and scale corrections of the coarse phase, keeps its own world, or starts only after the fold.
3. How the window accepts the mapper, that is whether it uses the relative pose rows, a transform $\mathbf{T}_{mw}$ of its outputs in one of three forms, or nothing, and from which point of the take-off.

The requirements are those of §1, a map that holds scale and gravity and does not drift away from the truth over the flight, a mapper inside its 300 ms keyframe budget, a VIO inside its 54 ms frame budget, and an output no worse than the window's own.

### 8.2 Literature

1. The map follows the odometry. VINS-Mono [1] keeps a 4 DoF pose graph whose sequential edges are the odometry's relative poses, so the graph shares the odometry's scale and tilt, and corrects the output by a yaw and translation drift that changes only at loop closures (`../context/vislam_ablation_study.md` §19.2). Basalt's NFR mapping [3] recovers relative pose and roll pitch factors from the window's marginalisation prior, $\mathbf{H}_i = (\{\mathbf{J}_r \mathbf{\Sigma}_o \mathbf{J}_r^\top\}_i)^{-1}$, and bundle adjusts them with the map's own observations.
2. The map owns its inertial window. ORB-SLAM3 [5] optimises the newest 10 or 25 keyframes with inertial factors and fixes the previous keyframe and the covisible keyframes, and its visual local BA, used before inertial initialisation, optimises covisible keyframes as pose only states.
3. The map keeps a small inertial window and a pose graph of older keyframes. OKVIS2 [2] keeps the newest states with speed and biases variable, fixes older ones, and turns marginalised common observations of older frames into relative pose edges $c = \frac{1}{2} \mathbf{e}_p^\top \mathbf{W}_p \mathbf{e}_p$ with $\mathbf{W}_p$ the Schur complement of the observations (its §V-D1), reviving them into observations at loop closure. Strasdat et al.'s double window optimisation [6] is the same structure for visual SLAM, an inner window of frames and points bundle adjusted for local metric accuracy, connected to an outer window of soft frame to frame constraints, both optimised together in constant time (its abstract and §1), and it notes that relative bundle adjustment does not enforce metric consistency within its window. ICE-BA [4] runs a local and a global BA in parallel and keeps them consistent with a relative marginalisation.

4. The map has no privileged frame and adapts the region it optimises. Sibley et al.'s adaptive relative bundle adjustment [7] stores every pose relative to a parent and every landmark relative to a base frame, and in each step runs a breadth first search from the most recent frame that adds to an active region every frame whose average reprojection error has changed by more than a threshold $\delta$, stopping when no explored frame has changed by more (its §III, $\delta$ = 0.05 px in its results). Frames that observe active landmarks but are not active form a static region whose measurements enter the optimisation without being solved for. The active region settles at 4 to 5 frames in open loop and grows only at loop closure, independent of the loop's size, which gives constant time even at loop closure.

The six mappers below are one representative of each design, with Basalt's own NFR recovery standing in for OKVIS2's edge creation, since it already exists and recovers its factors from the window's marginalisation of the inertial data.

### 8.3 The changes tested, their type and their expected impact

Every change is a key of the scratch build `/ws/scratch/ablation/abl5`, which is `abl4` with the code of §8.4, and every default reproduces `abl4`. The estimator in every variant is `Bs_tri02_cc`.

| # | Dimension | Level | Key and values | Type | Expected impact | Grounding |
|---|---|---|---|---|---|---|
| M1 | mapper | NFR mapper | `local_mapper_type` NFR | configuration | inherits the window's scale and gravity through its factors, cheap, cannot add scale information | [3], `../context/vislam_ablation_study.md` §18 |
| M2 | mapper | working tree's visual inertial mapper, Change 8 | `local_mapper_type` VI | configuration | own metric world, independent scale through `RescaleMap`, slow (busy p95 826 ms in the first ablation) | `local_mapper_vislam.md` Change 5, Change 8 |
| M3 | mapper | ORB-SLAM3 local inertial BA, outer keyframes fixed | `local_mapper_vi_local_inertial_ba` true, `local_mapper_vi_liba_outer` 0 | configuration of `abl4` | window of 10 or 25 inertial keyframes conditioned on fixed keyframes, bounded cost, no drift correction of old keyframes | [5] |
| M4 | mapper | inertial window, outer keyframes free and visual only | `local_mapper_vi_liba_outer` 1 | code, §8.4 item 3 | outer keyframes refined by vision only with the oldest pose as gauge, more accurate old poses or scale drift in the outer part | [5] visual local BA |
| M5 | mapper | M4 with relative pose and roll pitch factors on the outer keyframes recovered from the window's marginalisation | `local_mapper_vi_liba_outer` 2 | code, §8.4 items 3 and 4 | outer part held to the window's inertial relative motion and gravity, the double window of [6] and OKVIS2 [2] | [2], [3], [6] |
| M6 | mapper | inertial window with the adaptive region of Sibley et al. [7] over the outer keyframes, which are free visual only poses while active and fixed otherwise | `local_mapper_vi_liba_outer` 3, `local_mapper_rba_delta_px` 0.05 (M6) or 0.25 (M6b) | code, §8.4 item 6 | a solve that grows only where the estimate changed, cheaper than M4 and less rigid than M3 | [7] |
| F | mapper's world | follows the window's gravity and scale corrections (`fol`) or keeps its own (`own`) | `local_mapper_vi_follow_corrections` | configuration | following keeps the map consistent with the window through the coarse phase, its own world can diverge on a failed take-off (`Aown`, 42.7° in round 2) | §4 item 2 |
| S | mapper start | from the release (`fol`, `own`) or only after the fold (`S1`) | `local_mapper_start_after_fold` | code, §8.4 item 1 | a map started after the fold never sees a scale or gravity correction, at the price of losing the take-off keyframes | the user's hypothesis that the window sets the map's scale and gravity first |
| C0 | window's use of the map | none, decoupled | `vio_local_map_pos_std` 0, `vio_global_map_drift_pos_std` 0 | configuration | the window is a property of the estimator alone | first ablation |
| C1 | | relative pose rows only | `vio_local_map_pos_std` 0.15 | configuration | can transfer the map's scale and tilt, carries the mapper's timing into the window | `doc/VIO.md` §3.2.9 |
| C2 | | rows and $\mathbf{T}_{mw}$ fitted to all shared keyframes in every solve | `vio_global_map_drift_mode` 2 | code, §8.4 item 2 | the average transform, which turned a scale mismatch into a translation $(k - 1) \bar{\mathbf{p}}$ in the first ablation | `../context/vislam_ablation_study.md` §19.1 |
| C3 | | rows and $\mathbf{T}_{mw}$ anchored to the newest refined keyframe, VINS-Mono's closed form, recomputed only when the mapper publishes | `vio_global_map_drift_mode` 3 | code, §8.4 item 2 | the drift of [1], a step correction from one keyframe | [1] |
| C4 | | rows and $\mathbf{T}_{mw}$ fitted to the newest shared keyframe in every solve | `vio_global_map_drift_mode` 1 | code, §8.4 item 2 | the error of the latest keyframe is minimised in every frame | `plans/vio_abs_pose_fix.md` mode 1 |
| T3 | | $\mathbf{T}_{mw}$ anchored as C3, no rows | `vio_global_map_drift_mode` 3, rows 0 | configuration | VINS-Mono's scheme exactly, the window never sees the map | [1] |
| A0 | window's acceptance start | at the first coarse job that frees the scale | `vio_local_map_open_at` 0 | configuration of `abl4` | the map reaches the window during the coarse phase | `doc/VIO.md` §3.2.9 |
| A1 | | at the fold | `vio_local_map_open_at` 1 | code, §8.4 item 2 | the window sets the map's scale and gravity during the coarse phase, the map feeds the window afterwards | the user's hypothesis |
| A2 | | at the fold, keyframes created after the fold only | `vio_local_map_open_at` 2 | code, §8.4 item 2 | no map keyframe seeded before the fold reaches the window | |
| R | what the mapper receives | the window's own poses for keyframes and marginalisation packets, $\mathbf{T}_{mw}$ applied to the outputs only (`_raw`), against the working tree's keyframes multiplied by $\mathbf{T}_{mw}$ | `vio_global_map_drift_raw_kf` | code, §8.4 item 7 | removes the loop through which a change of $\mathbf{T}_{mw}$ enters the map as motion and the map's response enters $\mathbf{T}_{mw}$ | [1], where the pose graph keeps the odometry's own poses |

The $\mathbf{T}_{mw}$ of C2 to C4 and T3 runs with any mapper, where the working tree runs it with the visual inertial mapper only.

### 8.4 Code of the scratch builds `abl5` to `abl8`

`abl5` is `abl4` with four additions, each behind a key whose default reproduces `abl4`, and `abl6` to `abl8` add items 6 and 7 and the fix of defect D1 described in item 7. The keys are declared in `include/basalt/utils/vio_config.h`, defaulted in `VioConfig::VioConfig` and serialised in `src/utils/vio_config.cpp`.

```cpp
    int vio_global_map_drift_mode;       // 0
    int vio_local_map_open_at;           // 0
    bool local_mapper_start_after_fold;  // false
    int local_mapper_vi_liba_outer;      // 0
```

1. The mapper's start. `Keyframe` gains `mGsActive`, set by `SqrtKeypointVioEstimator` when it publishes a keyframe, and `MapperBase::IngestKeyframe` drops every keyframe published while the gravity and scale period was active when `local_mapper_start_after_fold` is set. The first keyframe after the fold then starts a new inertial chain in `LocalMapperVI::AcceptKeyframe`, and marginalisation packets naming dropped keyframes lose those factors in the existing pruning.

```cpp
    if (config.local_mapper_start_after_fold && kf->mGsActive) return;
```

2. The window's acceptance and the transform. `vio_local_map_open_at` 1 or 2 removes the two places in `UpdateDelayedMarg` that open the gate at the first free coarse job and the first delayed install, so that the gate opens only where `marginalize` finds the period ended, which also records the fold time `mpFoldTNs`. With 2, `GetLocalMapPoses` skips every mapper keyframe older than the fold. `vio_global_map_drift_mode` 1 and 2 select the existing fits to the newest shared keyframe (`GlobalMapPoseDriftRows`) and to all shared keyframes (`GlobalMapPoseDriftRows2`) for any mapper, where mode 0 keeps the working tree's `vio_global_map_drift_all` and its restriction to the visual inertial mapper. Mode 3 is VINS-Mono's drift. The estimator stores the window pose and epoch of every keyframe it publishes in `mvpPublishedKfPoses`, before the transform is applied, and when it drains a batch of mapper poses outside the period it anchors the transform to the newest keyframe of the batch with `AnchorTmw`, carrying both poses to the latest epoch, and fits nothing in `optimize`.

```cpp
    const Sophus::SO3d Rd =
        Sophus::SO3d::rotZ(yawOf(Tm.so3()) - yawOf(Tv.so3()));
    mpTmw = Sophus::SE3d(Rd, Tm.translation() - Rd * Tv.translation());
    mpTmwActive = true;
```

This is $\psi = \text{yaw}(\mathbf{R}^\ast_k) - \text{yaw}(\mathbf{R}^\text{vio}_k)$ and $\mathbf{t} = \mathbf{p}^\ast_k - \mathbf{R}_z(\psi) \mathbf{p}^\text{vio}_k$, `PoseGraph::optimize4DoF` of [1] with the mapper's refined keyframe in place of the loop closing keyframe.

3. The outer keyframes of the local inertial BA. With `local_mapper_vi_liba_outer` 1 or 2, `LocalMapperVI::LocalInertialBa` fixes only the velocity and biases of every keyframe outside its inertial window and the full pose of the oldest keyframe, which holds the gauge, and passes every landmark of the map to the linearisation rather than those of the window. The inertial factors still join window keyframes only, with the previous keyframe's factor into the window at a hundredth of its information, so the outer keyframes are visual only poses.

```cpp
        if (mpLibaOuter > 0) {
            // Visual only poses, the oldest one holding the gauge.
            const int k0 = t_ns == vIds.front() ? 0 : POSE_SIZE;
            for (int i = k0; i < int(POSE_VEL_BIAS_SIZE); i++)
                vFixed.push_back(idx.first + i);
            continue;
        }
```

4. The recovered factors of mapper 5. With `local_mapper_vi_liba_outer` 2 the controller wires the estimator's `out_marg_queue` to `LocalMapperVI`, whose `IngestAuxiliaryInputs` brings each packet to the map's epoch with the similarity of `LocalMapper::TransformMargDataBySim3`, marginalises the velocities and biases of the packet's prior with `NfrMapper::processMargData` of a helper `NfrMapper`, and recovers the relative pose and roll pitch factors with `NfrMapper::extractNonlinearFactors`, keeping those whose keyframes the map holds. `ApplyGravityScaleCorrection` scales and rotates them as `LocalMapper` does and `RemoveKeyframeState` drops them with their keyframe. `OuterFactors` adds to $\mathbf{H}$, $\mathbf{b}$ and the cost every factor whose keyframes are all outside the inertial window, so that a keyframe's inertial information is replaced by its recovered factors once its inertial factors have left the window, and their model decrease $-(\mathbf{b}_f^\top \boldsymbol{\delta} + \frac{1}{2} \boldsymbol{\delta}^\top \mathbf{H}_f \boldsymbol{\delta})$ joins the Levenberg-Marquardt acceptance. The number of such factors is logged in the `reintegrated` column of `map_vi_opt.csv`.

```cpp
        const Sophus::Vector6d r = relPoseError(
            f.T_i_j, frame_states.at(f.t_i_ns).getState().T_w_i,
            frame_states.at(f.t_j_ns).getState().T_w_i, H ? &Ji : nullptr,
            H ? &Jj : nullptr);
        cost += 0.5 * r.dot(f.cov_inv * r);
```

With the relative pose factor $\mathbf{r}^\text{rel}_{ij} = \text{Log}(\tilde{\mathbf{T}}_{ij}^{-1} \mathbf{T}_i^{-1} \mathbf{T}_j)$ and the roll pitch factor $\mathbf{r}^\text{rp}_i$ of `../context/vislam_ablation_study.md` §17.3 item 2, the objective of mapper 5 over the inertial window $\mathcal{W}$, the outer keyframes $\mathcal{O}$ and the landmarks $\mathcal{L}$ is

$$E = E_\text{vis}(\mathcal{W} \cup \mathcal{O}, \mathcal{L}) + E_\text{imu}(\mathcal{W}) + \frac{1}{2} \sum_{(i, j) \subset \mathcal{O}} \mathbf{r}^{\text{rel}\top}_{ij} \mathbf{\Lambda}_{ij} \mathbf{r}^\text{rel}_{ij} + \frac{1}{2} \sum_{i \in \mathcal{O}} \mathbf{r}^{\text{rp}\top}_i \mathbf{\Lambda}_i \mathbf{r}^\text{rp}_i,$$

where $\mathbf{\Lambda}$ is the information recovered from the window's marginal prior. Mapper 4 is the same without the last two sums, and mapper 3 holds $\mathcal{O}$ fixed.

5. Analysis. `/ws/scratch/ablation/compare2.py` adds to `compare.py` the map's drift, measured on the keyframes of `map_kf_pose.csv` in the final epoch. `map_ate4` is the RMS position error of each keyframe's last map pose after the yaw and translation alignment that minimises it, `win_kf_ate4` the same for the window's estimate of the same keyframes from `vio_state.csv`, `map_rpe10_med` the median relative error of displacements over about 10 s, and `map_drift_pct` the error of the newest keyframe at the end of the flight over the distance flown after the fold, when the newest keyframes of the first 10 s after the fold alone set the alignment, which is the drift of the map a loop closure would have to remove. `/ws/scratch/ablation/make_configs2.py` writes the variants named `<mapper>_<world>_<correction>_<acceptance>` and `summarise2.py` tabulates them.

6. The adaptive region, build `abl7`. With `local_mapper_vi_liba_outer` 3, `LocalMapperVI::LocalInertialBa` walks from the keyframe just older than the inertial window towards the oldest, and makes a keyframe an active visual only pose while its mean reprojection error, from `FrameMeanReprojection`, has changed by more than `local_mapper_rba_delta_px` since the end of the previous cycle, stopping at the first keyframe that has not. Keyframes not yet seen count as changed. The landmarks of the window and of the active keyframes are optimised, and every other keyframe that observes them is static, fixed with its observations kept, which is the static region of [7]. The oldest keyframe holds the gauge. The mean errors of every keyframe are stored after the solve, and the number of active keyframes is logged in the `reintegrated` column of `map_vi_opt.csv`. Basalt's landmarks are already stored relative to a host keyframe, and with the gauge on the oldest keyframe and an active region that is a contiguous set of the newest keyframes, holding the inactive keyframes' absolute poses equals holding their relative poses, so the relative parameterisation of [7] needs no further change in open loop.

```cpp
            const bool changed =
                itOld == mvpRbaLastErr.end() ||
                (itNow != errNow.end() &&
                 std::abs(itNow->second - itOld->second) > mpRbaDeltaPx);
            if (!changed) break;
            active.insert(*it);
```

7. Raw keyframes, build `abl8`. With `vio_global_map_drift_raw_kf` the estimator publishes each keyframe's pose and state to the mapper without `ToMapFrame` and leaves its marginalisation packets in its own world, so that $\mathbf{T}_{mw}$ multiplies the state and visualisation outputs only, as VINS-Mono's `vio_callback` applies its drift only to the odometry it republishes. Without the key, `abl6` and later carry each packet into the map's world by $\mathbf{T}_{mw}$, since `LocalMapper::IngestMargData` overwrites the poses of the keyframes it holds with the packet's, which in `abl5` mixed the window's world into a map held in the map's world.

```cpp
    const bool rawKf = config.vio_global_map_drift_raw_kf;
    const Sophus::SE3d T_kf =
        it_state->second.getState().T_w_i.template cast<double>();
    kf->pose =
        PoseStateWithLin<double>(last_state_t_ns, rawKf ? T_kf : ToMapFrame(T_kf));
```

8. The harness. `/ws/scratch/ablation/recorded_delayed.launch.py` starts the bag 40 s after launch instead of 10 s (`ABL_BAG_DELAY_S`), the install spaces run `basalt_slam_node` without `gdb`, and `run_matrix.py` takes `--per`, `--cpu0` and `ABL_LAUNCH`, so that rounds 16 onwards run eight lanes of four cores that share none (`../context/vislam_ablation_study.md` §23).

### 8.5 Rounds

| Round | Build | Question | Replays | Validity |
|---|---|---|---|---|
| 14 | `abl5` | which mapper, decoupled, following, own world or started after the fold | 60 | 25 started late, timing of the last third contaminated by the lanes of rounds 15a and 15b |
| 15a | `abl6` | the NFR mapper with every window correction and acceptance start | 72 | 50 of 57 started late, discarded |
| 15b | `abl6` | mappers 3 and 5 with every window correction and acceptance start | 140 | 11 started late, accuracy of the rest valid, timing not comparable, mapper 5 starved the front end |
| 16 | `abl7` | the clean rerun of rounds 14 and 15a with mapper 6, eight lanes of four cores | 145 | all on time |
| 17 | `abl8` | $\mathbf{T}_{mw}$ with raw keyframes, the window of 10 keyframes, rows at the fold for the adaptive and late started mappers | 128 | replays started after 20:28 lost frames to leaked shared memory (D8) and are not used |
| 18 | `abl8` | the finalists, three repetitions on four lanes of four whole physical cores | 72 | replays started before the cleanup at 21:17 not used |
| 19 | `abl8` | repetitions lost to D8, rows at the fold for mappers 5 and 6 with the window of 10 | 16 | |

## 9. Decision of the second ablation

The comparison of every architecture is `../context/vislam_ablation_study.md` §25.1, from the valid replays of rounds 14 to 19 on `t110`, `t113`, `t114` and `t118`, and the mechanisms behind each failure are its §24.

### 9.1 The architecture

The recommended system keeps the first ablation's family, a map that inherits the window's scale and gravity, and is the two level system the target calls for, a VIO window and a mapper that is local without loop closure and becomes the global optimiser at loop closure.

| Level | Component | Setting | Key and value | Evidence |
|---|---|---|---|---|
| 1, VIO window | estimator | `Bs_tri02_cc` of §6, unchanged | §6.3 | §6 |
| 1 | keyframes and packets sent to the mapper | the window's own poses, no output transform applied | `vio_global_map_drift_raw_kf` true | D5, context §24 item 1 |
| 1 | use of the map | relative pose rows from the fold | `vio_local_map_pos_std` 0.15, `vio_local_map_open_at` 1 | row D against A and C, context §25.2 items 3 and 5 |
| 1 | output transform | none until loop closure, then VINS-Mono's drift anchored to the loop's keyframe | `vio_global_map_drift_pos_std` 0 until then | rows E to I and O, P, context §25.2 items 3 and 4 |
| 2, mapper | optimisation | the NFR mapper | `local_mapper_type` NFR | rows A to I against J to V, context §25.2 item 1 |
| 2 | world | follows the window's gravity and scale corrections from the release | as today | row A against B, context §25.2 item 2 |

The reasons, in order of weight.

1. Only the NFR mapper is real time on four physical cores. Its busy p95 was 111 to 116 ms against the 300 ms keyframe budget, and the window beside it kept a `measure` p95 of 7.4 to 9.0 ms. Every ORB-SLAM3 style mapper, the local inertial BA, its visual only and NFR factor variants and the adaptive relative BA, needed 600 to 2,400 ms on the fast bags, and in six of its nine variants pushed the window's `measure` p95 to or above its 54 ms frame period, because its cost follows the 1,500 to 1,600 landmarks its window observes in fast flight.
2. The maps were equally accurate. Every mapper that follows the window or starts after the fold, decoupled or with rows only, built a map within 0.84 to 1.02 m of 4 DoF aligned ATE, and the ORB-SLAM3 family's drift, 6.4 to 10.8 % against 8.8 to 12.0 % for the NFR mapper, did not reach the output in any coupling, since its own scale makes $\mathbf{T}_{mw}$ harmful and its rows carry nothing the window lacks once the window has folded.
3. The NFR mapper is the global optimiser the two level target needs. Basalt's NFR mapping [3] is built for a global map of relative pose and roll pitch factors with loop closures, so the level two mapper becomes the global mapper by adding loop closure, without a third level. Its map shares the window's scale and gravity by construction, which is VINS-Mono's condition for a four degree of freedom drift transform [1], so the transform can be introduced at loop closure as VINS-Mono does, anchored to the loop's keyframe, with the window's own poses published to the mapper.
4. Rows from the fold are the one coupling with a measured benefit, 1.90 against 2.02 m of output error RMS and a map drift of 9.4 against 12.0 %, with no failure. Opening them in the coarse phase cost 0.17 m with the NFR mapper and 0.56 m with the local inertial BA, which supports the hypothesis of §8.1 that the window sets the map's scale and gravity during the coarse phase and the map feeds the window only after the fold. The benefit is small, 4 replays against 28, and comes from `t113`, 1.60 against 2.07 m, the other bags being equal.
5. The mapper follows rather than starts after the fold. The two were equivalent within the replays' spread, and the take-off keyframes, which a map started after the fold discards, are the keyframes a later loop closure over the take-off area would need.

### 9.2 Changes to bring it into the working tree

1. Configuration, in `data/sitl_config_vo.json`, beyond §6.3. `local_mapper_type` NFR as in §6.3, `vio_local_map_pos_std` 0.15 with the gate at the fold, `vio_global_map_drift_pos_std` 0.
2. Code of the scratch builds, each inert at its default. `vio_local_map_open_at` (§8.4 item 2), `vio_global_map_drift_raw_kf` (§8.4 item 7), and `vio_global_map_drift_mode` 3 with `AnchorTmw` (§8.4 item 2), the last for use at loop closure only. `local_mapper_start_after_fold`, the outer modes of `LocalMapperVI` and the adaptive region are not to be ported, since the recommendation uses neither.
3. Fixes that must precede any use of $\mathbf{T}_{mw}$ with the NFR mapper, D6 and D1 of §9.3.

### 9.3 Defects found

| # | Defect | Effect | Where | Status |
|---|---|---|---|---|
| D1 | marginalisation packets carry the window's world while keyframes carry $\mathbf{T}_{mw}$ | the NFR map mixes two worlds, since `LocalMapper::IngestMargData` overwrites held poses from the packet | `SqrtKeypointVioEstimator::marginalize` | fixed in `abl6`, and avoided by raw keyframes (D5) |
| D2 | the replay's bag starts on a fixed timer of 10 s | replays joined their bag up to 36 s late and initialised in flight, 50 of 57 in round 15a | `basalt_slam_test_recorded.launch.py` | harness fixed with a delay of 40 s, late replays excluded |
| D3 | the coarse job's deadline is wall time | under load coarse jobs install nothing and the take-off depends on the mapper's cost | `DelayedMargJob::Coarse` | open |
| D4 | an unbounded mapper shares the window's cores | the window's `measure` p95 reaches 54 to 156 ms and the front end can lose frames | every ORB-SLAM3 style mapper | open, the mapper needs a time budget |
| D5 | keyframes are published multiplied by $\mathbf{T}_{mw}$ | a loop of gain close to one through the map, drifts of 15 to 478 % | `SqrtKeypointVioEstimator` keyframe publication | fixed behind `vio_global_map_drift_raw_kf` |
| D6 | the NFR map's damping is carried across cycles with a floor of $10^{-32}$, and on `t110` the window's prior has no position information | the NFR map collapsed at touchdown in 3 of 148 replays, and $\mathbf{T}_{mw}$ then carried it into the output, 13.1 m | `NfrMapper::optimize`, `mapper_lm_lambda_min`, and the prior after the delayed phase | open, the prior's loss of position has a hypothesis only |
| D8 | FastDDS leaves its shared memory segments when a replay is signalled | 16.3 GB in `/dev/shm`, swapping, 5 to 10 % of frames lost | harness | harness fixed by clearing stale segments |

D7 is not used, since the paired lanes it named were not shown to cause loss (`../context/vislam_ablation_study.md` §23 item 7).

### 9.4 Options rejected, with the evidence

| Option | Reason | Context file §25.1 rows |
|---|---|---|
| ORB-SLAM3 local inertial BA in any form | not real time on four cores, its map no better at the output, $\mathbf{T}_{mw}$ harmful against its own scale | K to P |
| inertial window with free visual only outer keyframes, with or without recovered NFR factors | as above, and the slowest, 1.4 to 2.4 s | Q, R, S |
| adaptive relative BA | the lowest drift of any mapper, but its inertial window keeps it at 1.8 s on fast bags | T, U, V |
| a mapper that keeps its own world | diverges, 200 to 483 m of ATE | L |
| the working tree's visual inertial mapper | map of 1.63 m and 18 % drift, busy p95 1.2 s | J |
| $\mathbf{T}_{mw}$ without loop closure | no gain with the NFR mapper (1.94 to 2.13 m), the only route by which a map failure reaches the output (13.1 m), harmful with any map of its own scale | E to I, O, P |
| rows from the coarse phase | 0.17 to 0.56 m worse than from the fold | C against D |

### 9.5 What remains

1. Fix D6, by flooring the NFR map's damping well above $10^{-32}$ or resetting it in each cycle, by adding a gauge prior on the oldest keyframe, and by finding why the delayed phase leaves the window's prior without position information.
2. Fix D3, by bounding the coarse job by iterations rather than wall time, and D4, by giving any mapper a time budget per cycle on the target device.
3. Loop closure in the NFR mapper and VINS-Mono's anchored drift on the window's outputs, tested on a bag with a revisit, which none of the four bags of this ablation has.
4. If a map more accurate than the window is needed, the adaptive relative BA (rows T and U) with its inertial window's landmarks bounded is the candidate, since it drifted least and its cost is that of the inertial window.
5. Flights in SITL at real time and a measurement on the edge device, which the replays at a third of real time on a desktop CPU only bound.

### 9.6 Selected architectures of the second ablation

The second ablation kept the window of §6 and chose the mapper and the coupling of §9.1. Both families are drawn from the pooled comparison of `../context/vislam_ablation_study.md` §25.1. Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the NFR mapper, `M1_fol_C1_A1` (row D) with raw keyframes, selected. The window publishes its own poses and packets to the mapper, opens the relative pose rows only at the fold, and applies no transform to its output until a loop closure. The NFR mapper follows the window's corrections from the release. Row D reached an output RMS of 1.90 m on average and 3.64 m on the worst bag with no replay above 5 m, a map 4 DoF ATE of 0.90 m and a drift of 9.4 % of the distance flown on average and 29.5 % on the worst bag, against 2.02 m and 12.0 % for the decoupled `REF` (row A), whose busy p95 on four whole physical cores was 111 ms beside a window `measure` p95 of 8.4 ms. Raw keyframes come from D5 of §9.3, which they remove.

```text
     LEVEL 1, VIO WINDOW, every frame                            LEVEL 2, NFR MAPPER, every keyframe    
     ================================                            ===================================    
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+
| Stationary detector. Zero motion terms |
| on the ground, a rest prior at the     |
| release.                               |
+----------------------------------------+
                    v
+----------------------------------------+
| Triangulate new landmarks with a       |
| baseline of at least 0.2.              |
+----------------------------------------+
                    v
+----------------------------------------+
| Window LM over 3 states, stopped when  |
| the largest step is below 1e-3.        |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| Apply every gravity and scale          |
| each marginalisation, synchronous in   |                    | correction of the window to the map.   |
| the VIO thread, installed at once.     |                    |                                        |
| Converged after 3 installs with steps  |                    |                                        |
| of at most 0.02.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its packet.    |
| Publish the window's own pose and      |                    | Detect 1,800 ORB corners, match 100    |
| packet, untouched by any T_mw.         |                    | bag of words candidates and 5          |
|                                        |                    | neighbours.                            |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Recover relative pose and roll pitch   |
                    |                                         | factors, NFR bundle adjustment over at |
                    |                                         | most 30 keyframes.                     |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses.    |
| enter the window LM as relative pose   |                    |                                        |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. The window's own pose. T_mw    |
| only at a future loop closure,         |
| anchored as in VINS-Mono.              |
+----------------------------------------+
```

VIO with the local inertial BA, `M3_fol_C1_A1` (row N), not selected. The mapper is ORB-SLAM3's local inertial BA with its outer keyframes fixed and its window of 10 or 25 keyframes, following the window's corrections, with rows into the window from the fold. It reached 1.82 m on average and 2.83 m at worst, a map ATE of 0.91 m and a drift of 7.3 % on average and 12.3 % at worst, the least drift of any mapper coupled to the window by rows. Its cost was not measured on whole cores, and its decoupled sibling `M3_fol_C0_A0` (row K) had a busy p95 of 894 ms and pushed the window's `measure` p95 to 54.1 ms on shared lanes, so §9.1 item 1 rejected the family for real time.

```text
     LEVEL 1, VIO WINDOW, every frame                            LEVEL 2, LIBA MAPPER, every keyframe   
     ================================                            ====================================   
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+
| Stationary detector. Zero motion terms |
| on the ground, a rest prior at the     |
| release.                               |
+----------------------------------------+
                    v
+----------------------------------------+
| Triangulate new landmarks with a       |
| baseline of at least 0.2.              |
+----------------------------------------+
                    v
+----------------------------------------+
| Window LM over 3 states, stopped when  |
| the largest step is below 1e-3.        |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| Apply every gravity and scale          |
| each marginalisation, synchronous in   |                    | correction of the window to the map.   |
| the VIO thread, installed at once.     |                    |                                        |
| Converged after 3 installs with steps  |                    |                                        |
| of at most 0.02.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ keyframe           +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe. Detect 1,800 ORB  |
|                                        |                    | corners, match 100 bag of words        |
|                                        |                    | candidates and 5 neighbours.           |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Local inertial BA, window of 10 or 25  |
                    |                                         | keyframes, outer keyframes fixed, map  |
                    |                                         | of at most 40 keyframes, 4 iterations, |
                    |                                         | step 1e-3.                             |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses.    |
| enter the window LM as relative pose   |                    |                                        |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. The window's own pose. No      |
| T_mw.                                  |
+----------------------------------------+
```

## 10. Implementation plan, the VIO window with the NFR local mapper

Status, 2026-11-26. Plan, awaiting review. Nothing in this section is implemented.

### 10.1 Motivation and scope

The two ablations of §1 to §9 settled the architecture. The window is the estimator of §6, and the second level is the NFR mapper, following the window's gravity and scale corrections, accepting nothing from the window before the fold, feeding the window through the relative pose rows afterwards, and correcting the outputs through $\mathbf{T}_{mw}$ only when the mapper's world has drifted from the window's (§9.1). This section turns that decision into the working tree with as few changes on top of `master` (`cfc9de1`) as the decision allows, and cleans up what the ablations leave behind.

Four requirements shape it.

1. The VIO window is the estimator measured in §6 and §9, `Bs_tri02_cc`, whose fold at the coarse convergence and solver tolerance exist so far only in the scratch builds under `/ws/scratch/ablation`.
2. The local mapper is the NFR mapper as the working tree implements it today, `LocalMapper` on `MapperBase` (`include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `src/vi_estimator/local_mapper.cpp`), a mapper built on the window's keyframes and the factors recovered from the window's marginalisation, which Basalt's NFR mapping [3] defines.
3. The relative pose rows and $\mathbf{T}_{mw}$ stay, with new acceptance criteria. The window accepts the mapper's poses only after the fold and only while the mapper's world agrees with its own within a rejection bound, and it refits $\mathbf{T}_{mw}$ only when that disagreement grows beyond a threshold.
4. The visual inertial mapper `LocalMapperVI` and the `MapperBase` interface stay compiled and usable, selected by no configuration, so that later work on either mapper starts from code that builds and runs.

Everything the ablations tested and rejected, the visual only and recovered factor variants of the ORB-SLAM3 local inertial BA, the adaptive relative BA, the rest anchor and the scratch logging, stays in the scratch builds `abl4` to `abl8` and is not ported (§10.10). The local inertial BA with fixed outer keyframes and the mapper's start after the fold are ported by §11.6 on top of this plan. Note, 2026-11-27. This paragraph listed the local inertial BA and the start after the fold among the parts not ported, before the third ablation of §11 measured them real time on one core and selected them.

### 10.2 Starting point, what the working tree changes on top of `master`

The working tree holds about 1,200 inserted and 1,600 deleted lines in 29 tracked files under `include/`, `src/`, `test/`, `data/` and `CMakeLists.txt`, and four new files, `mapper_base.h`, `mapper_base.cpp`, `local_mapper_vi.h` and `local_mapper_vi.cpp`. The table gives each part its disposition in the final tree.

| Part | On `master` | Working tree | Final |
|---|---|---|---|
| Gravity and scale period with delayed marginalisation, the stationary warm start | yes | the coarse limits `vio_gs_dm_coarse_min_keyframes`, `_max_keyframes`, `_step_max`, the convergence test `_converge_step` and `_converge_count`, the bias prior centred at the last rest state, the duration counted from the first delayed install, the settle fold `vio_gs_dm_fold_settle_*` removed | kept as it is, since every replay of §6 and §9 ran it, and extended by Change 1 |
| Solver tolerance of the window | the constant $10^{-4}$ | the same | a key, Change 2 |
| Relative pose rows from the mapper (`vio_local_map_pos_std`, `LocalMapRows`, `LocalMapRows2`) | yes, commit `07caf82` | gate opened at the first free coarse job | gate at the fold and the rejection bound, Changes 3 and 6 |
| Output transform $\mathbf{T}_{mw}$ (`vio_global_map_drift_*`, `GlobalMapPoseDriftRows`, `GlobalMapPoseDriftRows2`, `ToMapFrame`) | no | fitted in every solve, visual inertial mapper only, two fit modes, applied to the keyframes sent to the mapper | one fit mode, any mapper, raw keyframes, refit on a threshold, Changes 4 to 6 |
| `MapperBase` with `LocalMapper` (NFR) and `NfrMapper` derived from it | `LocalMapper` and `NfrMapper` monolithic | refactored on `MapperBase` | kept, with the step bound of Change 7 |
| `LocalMapperVI` with Change 8 of `local_mapper_vislam.md` | no | yes, selected by every configuration | kept, selected by none, Change 8 |
| Inertial payload of `Keyframe` (`mState`, `mPrevKfTNs`, `mvImuSamples`), `local_mapper_kf_max_interval_s`, $local_mapper_scale_settle_*$ | no | yes | kept, since `LocalMapperVI` needs the payload and `MapperBase` the settle rule |
| Logs of the window and mappers | partly | extended | kept, with two columns given meaning in Change 6 |

The final tree therefore differs from `master` by the working tree's tested estimator and mapper machinery, by the eight changes below, and by nothing else.

### 10.3 Design

The window and the mapper run on separate threads and exchange three things, as today.

1. The window publishes every keyframe, its state and inertial samples, and every marginalisation packet to the mapper. Change 4 makes both carry the window's own poses, never multiplied by $\mathbf{T}_{mw}$.
2. The window publishes every gravity and scale correction to its correction log, and the mapper applies each one to its keyframes, landmarks and factors at the start of its cycle (`MapperBase::CatchUpGravityScale`, `LocalMapper::ApplyGravityScaleCorrection`), so that the map shares the window's scale and gravity by construction, which is the property that makes a four degree of freedom $\mathbf{T}_{mw}$ valid (`../context/vislam_ablation_study.md` §19.2, §24 item 2).
3. The mapper returns its refined keyframe poses with their epoch through `QueuePoseUpdates`. The window accepts them under the criteria of §10.4.4 and uses them in two ways, as relative pose rows in its solve and as the reference of the $\mathbf{T}_{mw}$ fit.

The acceptance has three gates, each grounded in a measured failure. The time gate, rows and transform only after the fold, removes the cost of rows opened in the coarse phase (§9.1 item 4). The rejection gate drops the mapper's poses while the map disagrees with the window by more than $\tau_\text{rej}$, which keeps a collapsed NFR map (D6) out of the window and the output, where it put 13.1 m in row I of the context file's §25.1. The refit gate holds $\mathbf{T}_{mw}$ constant while the map agrees with the window within $\tau_\text{fit}$, which turns the per solve fit of the working tree into the step correction of VINS-Mono [1], a correction that changes only when the map has moved.

### 10.4 Mathematical model

#### 10.4.1 Notation and identities

$\mathbf{T}_k = (\mathbf{R}_k, \mathbf{p}_k)$ is the window's pose of keyframe $k$, $\mathbf{T}^\ast_k$ the mapper's pose of the same keyframe carried to the window's latest epoch by the correction log, $\mathcal{K}$ the set of keyframes held by both, $N = |\mathcal{K}|$, and $\mathbf{T}_{mw} = (\mathbf{R}_z(\psi), \mathbf{t})$ the output transform. $\text{se3\_logd}$ is the decoupled logarithm of `include/basalt/utils/ba_utils.h`.

(I1) Relative poses are invariant to a common left transform. For any $\mathbf{A}$, $(\mathbf{A} \mathbf{T}_i)^{-1} (\mathbf{A} \mathbf{T}_j) = \mathbf{T}_i^{-1} \mathbf{A}^{-1} \mathbf{A} \mathbf{T}_j = \mathbf{T}_i^{-1} \mathbf{T}_j$.

(I2) The least squares translation of a fit of translation and yaw to positions with a scale ratio $k$ is $\mathbf{t} = (k - 1) \mathbf{R}_z \bar{\mathbf{p}} + \mathbf{c}$ (`../context/vislam_ablation_study.md` §19.1).

#### 10.4.2 The fold at the coarse convergence

Each coarse installation that releases the scale with a log scale step $|\sigma_\text{new} - \sigma_0| \leq \varepsilon$ advances a counter, any other resets it (`../context/vislam_ablation_study.md` §17.4 item 2),

$$c_k = \begin{cases} c_{k-1} + 1 & \text{if the scale was released and } |\sigma_\text{new} - \sigma_0| \leq \varepsilon, \\ 0 & \text{otherwise.} \end{cases}$$

With $K$ = `vio_gs_dm_coarse_converge_count` $> 0$, the coarse phase ends at the first marginalisation with $c_k \geq K$. Today that starts the delayed phase, which folds `vio_gs_duration_s` after its first install. Change 1 instead starts one forced readvance of the delayed store at the final block, and the marginalisation that installs it folds the period. Writing the square root prior as $|\mathbf{J}_x \boldsymbol{\delta}_x + \mathbf{J}_\text{gs} \boldsymbol{\delta}_\text{gs} + \mathbf{r}|^2$, the fold conditions it on $\boldsymbol{\delta}_\text{gs} = \mathbf{0}$, which deletes $\mathbf{J}_\text{gs}$ (`FoldGravityScale`). A coarse phase that ends at the delay, a take-off that never converged, still runs the delayed phase and folds on the clock.

#### 10.4.3 The window's stopping test

After an accepted step $\boldsymbol{\delta}$ with cost decrease $\Delta E$ the window's Levenberg-Marquardt loop ends when either

$$0 < \Delta E < 10^{-6},$$

$$\max_i |\delta_i| < \epsilon_\text{step},$$

holds, with $\epsilon_\text{step}$ = `vio_converge_step`, $10^{-3}$ for SITL and $10^{-4}$, the constant of `master`, elsewhere (`../context/vislam_ablation_study.md` §17.5).

#### 10.4.4 Acceptance of the mapper's poses

The time gate is the predicate $g_t$, true once the gravity and scale period has ended, and the window uses no mapper pose before it.

The agreement of the map with the window under the current transform is the largest translation of the drift pose error over the shared keyframes, `driftPoseError` of `include/basalt/utils/ba_utils.h` without its Jacobian,

$$\mathbf{e}_k = \text{se3\_logd}(\mathbf{T}^{\ast -1}_k \mathbf{T}_{mw} \mathbf{T}_k),$$

$$e = \max_{k \in \mathcal{K}} |\mathbf{e}_{k, 1:3}|,$$

evaluated after each solve, once the window's poses are final, and used at the next frame. The rotational part is not used, because it contains roll and pitch, which $\mathbf{T}_{mw}$ cannot change and which reached 17° on `t110` in healthy maps whose $e$ stayed below 0.41 m.

The rejection gate $g_r$ and the refit flag $f$ follow from $e$ with the thresholds $\tau_\text{rej}$ = `vio_global_map_drift_reject_m` and $\tau_\text{fit}$ = `vio_global_map_drift_refit_m`, either 0 for off,

$$g_r = \lnot (\tau_\text{rej} > 0 \land e > \tau_\text{rej}),$$

$$f^+ = \begin{cases} \text{false} & \text{if } \lnot g_r, \\ \text{true} & \text{if } \tau_\text{fit} = 0, \\ \text{true} & \text{if } e > \tau_\text{fit}, \\ \text{false} & \text{if } e < \frac{\tau_\text{fit}}{4}, \\ f & \text{otherwise.} \end{cases}$$

The rows enter the window's solve when $g_t \land g_r$, and the transform's fit when $g_t \land g_r \land f$. The hysteresis between $\tau_\text{fit}$ and $\frac{\tau_\text{fit}}{4}$ keeps the fit from toggling at the threshold. With $\tau_\text{fit} = 0$ and $\tau_\text{rej} = 0$ the criteria reduce to the working tree's fit in every solve, which is the default.

The thresholds come from the round 16 and 18 replays of the NFR mapper with rows and $\mathbf{T}_{mw}$ on all shared keyframes (`M1_fol_C2_A1`). In healthy maps $e$ had a median of 0.02 to 0.20 m, a 95th percentile of at most 0.30 m and a maximum of at most 0.41 m on every bag, and in the three collapses of D6 it reached 25 m to $4 \times 10^6$ m. $\tau_\text{fit}$ = 0.5 m therefore refits only when the map has moved beyond its healthy spread, and $\tau_\text{rej}$ = 5 m rejects every collapse with a factor of 10 to spare over the healthy maximum.

#### 10.4.5 The relative pose rows

Unchanged from `master` and `doc/VIO.md` §3.2.9. For each pair $(i, j)$ of the $N$ accepted keyframes, with $\hat{\mathbf{T}}_{ij} = \mathbf{T}^{\ast -1}_i \mathbf{T}^\ast_j$,

$$\mathbf{r}_{ij} = \text{se3\_logd}(\hat{\mathbf{T}}_{ij} \, \mathbf{T}_j^{-1} \mathbf{T}_i(s)),$$

with both variances $\sigma_p^2$ and $\sigma_R^2$ multiplied by $N^2$, so that the pairwise cost is $\frac{1}{2 \sigma_p^2} \frac{1}{N} \sum_k |\mathbf{d}_k - \bar{\mathbf{d}}|^2$ in the disagreements $\mathbf{d}_k$ of the keyframe positions. By (I1) the rows are unchanged when $\mathbf{T}_{mw}$ multiplies every mapper pose, so the transform never enters them.

#### 10.4.6 The transform fit

Unchanged from the working tree's `GlobalMapPoseDriftRows2` (`doc/VIO.md` §3.2.10). The fit minimises over $(\mathbf{t}, \psi)$, beside the window's system and with the window's poses of the linearisation held constant,

$$E_{mw} = \frac{1}{2} \sum_{k \in \mathcal{K}} \mathbf{e}_k^\top \mathbf{\Lambda} \mathbf{e}_k,$$

with $\mathbf{\Lambda}$ the information of standard deviations $\sigma_p$ = `vio_global_map_drift_pos_std` and $\sigma_R$ = `vio_global_map_drift_rot_std_deg` each multiplied by $\sqrt{N}$, and its step is solved as the $4 \times 4$ block of §3.2.10 with the window's damping. When $f$ is false the block is not formed and $\mathbf{T}_{mw}$ keeps its value. The NFR map shares the window's scale, $k \approx 1$ in (I2), so the fit has no scale disagreement to turn into a translation.

#### 10.4.7 The window's own poses to the mapper

The working tree publishes $\mathbf{T}_{mw} \mathbf{T}_k$ to the mapper. The NFR mapper stores the published pose as the keyframe's initial pose, and a following mapper seeds a new keyframe $n$ from the change of the published poses since its newest keyframe $l$, $\mathbf{T}^\ast_n = \mathbf{T}^\ast_l (\mathbf{T}_{mw, l} \mathbf{T}_l)^{-1} \mathbf{T}_{mw, n} \mathbf{T}_n$. Expanding the inverse,

$$\mathbf{T}^\ast_n = \mathbf{T}^\ast_l \mathbf{T}_l^{-1} \mathbf{T}_{mw, l}^{-1} \mathbf{T}_{mw, n} \mathbf{T}_n,$$

so every change $\mathbf{T}_{mw, l}^{-1} \mathbf{T}_{mw, n}$ of the transform between two keyframes enters the map as motion, and the next fit of the transform to that map answers it, the loop D5 (`../context/vislam_ablation_study.md` §24 item 1). With the window's own poses published the seed is

$$\mathbf{T}^\ast_n = \mathbf{T}^\ast_l \mathbf{T}_l^{-1} \mathbf{T}_n,$$

which holds no term of the transform. The map then lives in the window's world plus its own refinements, and $\mathbf{T}_{mw}$ measures exactly those refinements, as VINS-Mono's drift measures its pose graph's corrections of the odometry [1]. The marginalisation packets already carry the window's own poses, so with Change 4 packets and keyframes agree and the fix of D1 that `abl6` needed is unnecessary.

#### 10.4.8 The NFR mapper's step bound

`NfrMapper::optimize` damps its normal equations by $\text{diag}(\mathbf{H}) \lambda$, floored at `mapper_lm_lambda_min`, and accepts any step that lowers its cost, with $\lambda \leftarrow \max(\lambda_\text{min}, \frac{\lambda}{3})$ after each accepted step. With $\lambda_\text{min} = 10^{-32}$ and a weakly constrained gauge, one accepted step moved all keyframes by $9 \times 10^4$ m on `t110`, and on `t113` steps of 55 to 442 preceded both collapses. Change 7 rejects a step whose largest pose increment exceeds $\delta_\text{max}$ = `mapper_max_step`, as a failed step is rejected,

$$|\boldsymbol{\delta}|_\infty > \delta_\text{max} \implies \lambda \leftarrow \min(\lambda_\text{max}, \nu \lambda), \nu \leftarrow 2 \nu,$$

and solves again. In the round 18 reference the accepted steps had a 99.9th percentile of 0.17 to 4.9 and a maximum of 0.2 to 69 outside the last 6 s of each flight, so $\delta_\text{max}$ = 10 leaves every step below the 99.9th percentile untouched and rejects the steps of every collapse.

### 10.5 Changes

#### Change 1. Fold at the coarse convergence, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. The recommended estimator folds the period after one readvance once the coarse phase converges (§6.1 item 2, change 6 of §6.4). The working tree ends the coarse phase there but folds only on the clock.

Code. Two members beside `mpDmForceReplace` in `sqrt_keypoint_vio.h`.

```cpp
    // A converged coarse phase is followed by one readvance at the final
    // block, whose installation folds the period.
    bool mpGsFoldAfterReplace = false;
    bool mpGsFoldPending = false;
```

In `SqrtKeypointVioEstimator::UpdateDelayedMarg`, where the coarse phase ends.

```cpp
    if (mpDmCoarse && (mpDm->NextIndex() >= coarseEnd || coarseConverged) &&
        !mpDmFuture.valid()) {
        mpDmCoarse = false;
        mpDmForceReplace = true;
        mpGsFoldAfterReplace = coarseConverged;
    }
```

In the `install` lambda of the same function, in the branch of a delayed job.

```cpp
        } else {
            catchup = InstallDelayedJob(*job);
            maxPosInc = job->mMaxPosInc;
            installed = 1;
            mpGsSwapEvent = 6;
            if (mpGsDelayedStartNs < 0) mpGsDelayedStartNs = last_state_t_ns;
            if (mpGsFoldAfterReplace) mpGsFoldPending = true;
            LogPrior(5);
        }
```

In `SqrtKeypointVioEstimator::marginalize`. The fold cannot run inside `UpdateDelayedMarg`, since `FoldGravityScale` destroys the store that function uses.

```cpp
    if (mpGsActive) {
        LogGravityScale(mpGsSwapEvent);
        const bool elapsed =
            mpGsDelayedStartNs >= 0 &&
            last_state_t_ns - mpGsDelayedStartNs >=
                int64_t(config.vio_gs_duration_s * 1e9);
        if (elapsed || mpGsFoldPending) FoldGravityScale();
    }
```

Rationale. This is the estimator change of Change 9's prototype in `local_mapper_vislam.md`, `abl4`'s code less its key. The readvance relinearises every step of the store at the final block, so the prior the fold strips of the block is consistent with the final scale and gravity (§4 item 1). It is a direct change of the meaning of `vio_gs_dm_coarse_converge_count`, convergence now folding the period, rather than a new key, since only `data/sitl_config_vo.json` sets the count above 0, which is the plan of Change 9.

Backwards compatibility. Every configuration but SITL sets `vio_gs_dm_coarse_converge_count` 0, so `coarseConverged` is false and nothing changes there. `test_vio`'s delayed marginalisation tests do not set the count.

#### Change 2. The window's step tolerance, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. The tolerance of $10^{-3}$ brought the window's `measure` p95 from 17 to 30 ms to 5 to 10 ms and its converged frames from 14 to 70 % (change 16 of §6.4).

Code. The key, declared beside the other solver keys of `VioConfig`.

```cpp
    // Largest component of an accepted step below which the estimator's
    // Levenberg-Marquardt iterations end.
    double vio_converge_step;
```

```cpp
  vio_converge_step = 1e-4;
```

```cpp
  ar(CEREAL_NVP(config.vio_converge_step));
```

In `SqrtKeypointVioEstimator::optimize`, the stopping test after an accepted step.

```cpp
                    if ((f_diff > 0 && f_diff < Scalar(1e-6)) ||
                        step_norminf < Scalar(config.vio_converge_step)) {
```

Rationale. A key rather than a new constant, since the tolerance was measured on SITL only and the EuRoC, TUM-VI and KITTI configurations must keep `master`'s $10^{-4}$. The relative cost test of the scratch build (`vio_converge_rel_cost`) is not ported (change 17 of §6.4).

Backwards compatibility. The default reproduces `master`, and every configuration file gains the key with $10^{-4}$, SITL with $10^{-3}$ (Change 8).

#### Change 3. The time gate at the fold, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. Rows opened in the coarse phase cost 0.17 to 0.56 m against rows opened at the fold (§9.1 item 4), and the window should set the map's scale and gravity before the map feeds the window.

Code. In the `install` lambda of `SqrtKeypointVioEstimator::UpdateDelayedMarg`, the two lines that open the gate are deleted, `if (job->mCoarseScaleFree) mpLocalMapOpen = true;` in the coarse branch and `mpLocalMapOpen = true;` in the delayed branch. The gate then opens only in `marginalize`, once the period has ended.

```cpp
    if (!mpGsActive) mpLocalMapOpen = true;
```

Rationale. A direct change of the working tree's gate, which `master` did not have in this form, and which only `data/sitl_config_vo.json` exercises with its rows on. No commented out copy is kept, since the gate at the first free coarse job was an experiment of the working tree, measured and rejected (`../context/vislam_ablation_study.md` §25.2 item 5).

Backwards compatibility. With `vio_gs_enable` false, as in every configuration that is not SITL, `mpGsActive` is false from the first frame and the gate opens there, as before. With the rows and $\mathbf{T}_{mw}$ off, the gate changes nothing.

#### Change 4. The window's own poses to the mapper, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. A keyframe published as $\mathbf{T}_{mw} \mathbf{T}_k$ closes a loop through the map (§10.4.7, D5).

Code. In the function that publishes a keyframe to `mpKFOutputQueue`, the pose and the state are published without `ToMapFrame`.

```cpp
    Keyframe::Ptr kf(new Keyframe);
    kf->timestamp = last_state_t_ns;
    // The mapper holds the estimator's own poses, and the output transform
    // multiplies the outputs only, so that the transform is fitted to a map
    // it does not itself move.
    kf->pose = PoseStateWithLin<double>(
        last_state_t_ns,
        it_state->second.getState().T_w_i.template cast<double>());
    kf->opt_flow_res = it_flow->second;
    if (this->mGsCorrectionLog) {
        kf->mGsEpoch = this->mGsCorrectionLog->LatestEpoch();
    }
    kf->mState = it_state->second.getState().template cast<double>();
```

The state output, the visualisation output and the pose returned by `ProcessFrame` keep `ToMapFrame` (`sqrt_keypoint_vio.cpp`, the calls at the state and visualisation outputs).

Rationale. VINS-Mono's pose graph keeps the odometry's own poses and applies its drift to the republished odometry only (`pose_graph_node.cpp`, `vio_callback`, `../context/vislam_ablation_study.md` §19.2). In `abl8` this restored the map's drift from 15 to 308 % to 6.5 to 7.8 % with the local inertial BA, and left the NFR mapper unchanged, 1.94 against 2.03 m (row F against E of §25.1). The marginalisation packets already carry the window's own poses, so keyframes and packets agree and D1 cannot arise.

Backwards compatibility. While $\mathbf{T}_{mw}$ is the identity, which it is in every configuration with `vio_global_map_drift_pos_std` 0, the published poses are bit identical. Only SITL changes. `LocalMapperVI` seeds from relative motion, so by §10.4.7 it receives the same increments as before whenever the transform is constant.

#### Change 5. One transform fit for any mapper, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`, `src/utils/logger.cpp`

Need. The transform must work with the NFR mapper, which `GetGlobalMapPairs` excludes today, and only the fit to all shared keyframes was recommended (row E of §25.1, the mode of `vio_global_map_drift_all` true).

Code. `vio_global_map_drift_all` is removed from `VioConfig`, its default and its serialisation, and from every configuration file (Change 8). `GlobalMapPoseDriftRows` (the newest keyframe only) is removed from the header and the source, and the three call sites keep only the call of `GlobalMapPoseDriftRows2`, for example in the linearisation of `optimize`.

```cpp
            Eigen::aligned_vector<DriftPair> vDriftPairs;
            GetGlobalMapPairs(aom, vDriftPairs);
            Eigen::MatrixXd driftJ;
            Eigen::VectorXd driftR;
            GlobalMapPoseDriftRows2(vDriftPairs, mpTmw, driftJ, driftR);
```

`GetGlobalMapPairs` loses its restriction to `LocalMapperType::VI` and gains the measurement argument of Change 6.

Rationale. Removing a mode the ablation rejected (row G's per solve newest keyframe fit, C4 of §8.3) is the smallest change that also removes code `master` never had. The restriction to the visual inertial mapper existed because the NFR map was thought to share the window's world exactly, and the data show it shares the scale and gravity and departs by its own refinements, which $\mathbf{T}_{mw}$ is meant to measure.

Backwards compatibility. Every configuration but SITL has `vio_global_map_drift_pos_std` 0, so no pair is ever formed and nothing changes. SITL had `vio_global_map_drift_all` true, so its fit is the same function. The `all` column of `vio_global_map_drift.csv` takes the refit flag of Change 6 (`AddVioGlobalMapDrift`, whose `bool all` argument is renamed `refit`), and `scripts/analysis/compare_variants.py` and `/ws/scratch/ablation/compare.py` read only its translation and yaw columns.

#### Change 6. Acceptance of the mapper's poses and the refit gate, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`, `test/src/test_vio.cpp`

Need. Requirement 3 of §10.1, with the model of §10.4.4.

Code. Two keys.

```cpp
    // Largest translation disagreement, in metres, of the shared keyframes
    // under the current output transform above which the transform is fitted
    // again, until it falls below a quarter of it, 0 fits in every solve.
    double vio_global_map_drift_refit_m;
    // Disagreement above which the mapper's poses are rejected, for the
    // relative rows and the fit alike, 0 never rejects.
    double vio_global_map_drift_reject_m;
```

```cpp
  vio_global_map_drift_refit_m = 0;
  vio_global_map_drift_reject_m = 0;
```

```cpp
  ar(CEREAL_NVP(config.vio_global_map_drift_refit_m));
  ar(CEREAL_NVP(config.vio_global_map_drift_reject_m));
```

The state machine of §10.4.4 as a small struct in `sqrt_keypoint_vio.h`, at namespace scope beside `DriftPair`, so that `test_vio` can test it without an estimator.

```cpp
// Whether the estimator accepts the mapper's poses and fits the output
// transform again, from the largest translation disagreement of the shared
// keyframes under the current transform.
struct MapAcceptance {
    double mRefitM = 0;
    double mRejectM = 0;
    bool mRefit = true;
    bool mRejected = false;

    void Update(double maxTrans, bool havePairs) {
        mRejected = havePairs && mRejectM > 0 && maxTrans > mRejectM;
        if (mRejected || !havePairs) {
            mRefit = mRefitM <= 0 && !mRejected;
            return;
        }
        if (mRefitM <= 0 || maxTrans > mRefitM) {
            mRefit = true;
        } else if (maxTrans < 0.25 * mRefitM) {
            mRefit = false;
        }
    }
};
```

A member of the estimator, set from the keys in the constructor.

```cpp
    MapAcceptance mpMapAcceptance;
```

```cpp
    mpMapAcceptance.mRefitM = config.vio_global_map_drift_refit_m;
    mpMapAcceptance.mRejectM = config.vio_global_map_drift_reject_m;
    mpMapAcceptance.mRefit = config.vio_global_map_drift_refit_m <= 0;
```

`GetLocalMapPoses` returns nothing while the mapper's poses are rejected, unless the caller measures.

```cpp
    if (!mpLocalMapOpen || (!measure && mpMapAcceptance.mRejected) ||
        (requireRows && (config.vio_local_map_pos_std <= 0 ||
                         config.vio_local_map_rot_std_deg <= 0)))
        return;
```

`GetGlobalMapPairs` forms pairs for the fit only while the refit flag is set, and for the measurement whenever the transform or the rejection is configured.

```cpp
template <class Scalar_>
void SqrtKeypointVioEstimator<Scalar_>::GetGlobalMapPairs(
    const AbsOrderMap& aom, Eigen::aligned_vector<DriftPair>& vPairs,
    bool measure) const {
    vPairs.clear();
    const bool fit = config.vio_global_map_drift_pos_std > 0 &&
                     config.vio_global_map_drift_rot_std_deg > 0;
    if (mpGsActive) return;
    if (measure ? !(fit || config.vio_global_map_drift_reject_m > 0)
                : !(fit && mpMapAcceptance.mRefit &&
                    !mpMapAcceptance.mRejected))
        return;

    std::vector<int64_t> vIds;
    Eigen::aligned_vector<Sophus::SE3d> vPoses;
    GetLocalMapPoses(aom, vIds, vPoses, false, measure);
    vPairs.reserve(vIds.size());
    for (size_t k = 0; k < vIds.size(); ++k) {
        vPairs.push_back(
            {getPoseStateWithLin(vIds[k]).getPose().template cast<double>(),
             vPoses[k]});
    }
}
```

At the end of `optimize`, where the working tree already evaluates the drift rows for its log, the measurement updates the gates for the next frame.

```cpp
        {
            Eigen::aligned_vector<DriftPair> vPairs;
            GetGlobalMapPairs(aom, vPairs, true);
            double maxTrans = 0;
            for (const DriftPair& p : vPairs) {
                maxTrans = std::max(
                    maxTrans, driftPoseError<double>(mpTmw, p.mTwk, p.mTmk)
                                  .head<3>()
                                  .norm());
            }
            mpMapAcceptance.Update(maxTrans, !vPairs.empty());
            mpDriftPairs = int(vPairs.size());
            mpDriftMaxTrans = maxTrans;
            mpDriftMaxRot = 0;
            mpDriftCost = 0;
            // The weighted rows exist only when the fit is configured, since a
            // standard deviation of 0 has no information.
            if (config.vio_global_map_drift_pos_std > 0 &&
                config.vio_global_map_drift_rot_std_deg > 0) {
                Eigen::MatrixXd J;
                Eigen::VectorXd r;
                double unusedTrans = 0;
                GlobalMapPoseDriftRows2(vPairs, mpTmw, J, r, &unusedTrans,
                                        &mpDriftMaxRot);
                mpDriftCost = 0.5 * r.squaredNorm();
            }
        }
```

This replaces the working tree's block, which formed the pairs, evaluated `GlobalMapPoseDriftRows2` or `GlobalMapPoseDriftRows` and set the same four members, so `vio_global_map_drift.csv` keeps its columns and meaning.

The declarations in `sqrt_keypoint_vio.h` gain the defaulted argument.

```cpp
    // The mapper's poses of the window's keyframes, carried to the latest
    // epoch, or none while the gate is closed, while the mapper's poses are
    // rejected unless measure is set, or while the local map rows are off
    // unless requireRows is false.
    void GetLocalMapPoses(const AbsOrderMap& aom, std::vector<int64_t>& vIds,
                          Eigen::aligned_vector<Sophus::SE3d>& vPoses,
                          bool requireRows = true, bool measure = false) const;
    // Pairs of window and mapper poses for the output transform, for its fit
    // while the refit flag is set, or for the measurement of the agreement
    // when measure is set.
    void GetGlobalMapPairs(const AbsOrderMap& aom,
                           Eigen::aligned_vector<DriftPair>& vPairs,
                           bool measure = false) const;
```

`AddVioPoseUpdate` takes `mpMapAcceptance.mRejected ? 1 : 0` in its `rejected` argument, which the working tree passes as 0, and `AddVioGlobalMapDrift` takes `mpMapAcceptance.mRefit` in place of `config.vio_global_map_drift_all`.

The unit test in `test/src/test_vio.cpp`.

```cpp
TEST(VioTestSuite, MapAcceptanceTest) {
    basalt::MapAcceptance a;
    a.mRefitM = 0.5;
    a.mRejectM = 5.0;
    a.mRefit = false;
    a.Update(0.2, true);
    EXPECT_FALSE(a.mRefit);
    a.Update(0.6, true);
    EXPECT_TRUE(a.mRefit);
    a.Update(0.3, true);
    EXPECT_TRUE(a.mRefit);
    a.Update(0.1, true);
    EXPECT_FALSE(a.mRefit);
    a.Update(6.0, true);
    EXPECT_TRUE(a.mRejected);
    EXPECT_FALSE(a.mRefit);
    a.Update(0.2, true);
    EXPECT_FALSE(a.mRejected);

    basalt::MapAcceptance always;
    always.Update(0.1, true);
    EXPECT_TRUE(always.mRefit);
    EXPECT_FALSE(always.mRejected);
}
```

Rationale. The measurement reuses `driftPoseError`, the function the fit itself minimises, so the gate and the fit agree on what disagreement means. It is unweighted, so the thresholds are in metres and independent of $\sigma_p$. Rejecting the rows with the transform protects the window as well as the output from a collapsed map, since a collapsed map's relative poses are as wrong as its absolute ones. The measurement of frame $t$ gates frame $t + 1$, one frame of latency against a mapper that publishes every 300 ms. The rejection bound must be lifted for a correction that a loop closure makes on purpose, which §10.10 leaves to the loop closure's own change.

Backwards compatibility. With both keys 0, `mRefit` stays true and `mRejected` false, so the fit runs in every solve as in the working tree, and every configuration but SITL sets them 0 and has the transform off. `GetLocalMapPoses` and `GetGlobalMapPairs` gain a defaulted `bool measure = false` argument, and their only callers are `LocalMapRows`, `LocalMapRows2`, `LocalMapGaps`, the linearisation of `optimize`, its step evaluation and the block at its end.

#### Change 7. The NFR mapper's step bound, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `src/vi_estimator/nfr_mapper.cpp`

Need. D6, the NFR map's collapse at touchdown (§10.4.8).

Code. The key beside `mapper_lm_lambda_max`.

```cpp
    // Largest component of a pose increment the mapper's Levenberg-Marquardt
    // step may apply, metres or radians, 0 for no bound.
    double mapper_max_step;
```

```cpp
  mapper_max_step = 0;
```

```cpp
  ar(CEREAL_NVP(config.mapper_max_step));
```

In the Levenberg-Marquardt branch of `NfrMapper::optimize`, after the increment is solved.

```cpp
                const Eigen::VectorXd inc = lopt.accum.solve(&Hdiag_lambda);
                const bool tooLong = config.mapper_max_step > 0 &&
                                     inc.array().abs().maxCoeff() >
                                         config.mapper_max_step;
                if (!inc.allFinite() || tooLong) {
                    lambda = std::min(max_lambda, lambda_vee * lambda);
                    lambda_vee *= 2;
                    max_iter--;
                    inner++;
                    continue;
                }
```

Rationale. The collapse is a step that lowers the cost towards a degenerate map, landmarks at infinity and a visual error near zero, which no test of the cost can reject. A bound on the step is a trust region on the map's motion in one cycle, the smallest guard that changes nothing for any step of a healthy map (§10.4.8). Raising `mapper_lm_lambda_min` instead was considered and not chosen, since the collapse of `t110` happened at a damping of $5 \times 10^{-5}$, so a floor would have to be high enough to slow every healthy cycle.

Backwards compatibility. The default 0 leaves `NfrMapper::optimize` unchanged for the offline mapper (`src/mapper.cpp`, `src/mapper_sim.cpp`) and every configuration but SITL. Its callers are `LocalMapper::OptimiseMap` and the offline mappers.

#### Change 8. Configuration, `data/*.json`, `data/iccv21/basalt_batch_config.toml`

Need. Missing keys are fatal (`context/vio_config_json.md`), and the recommended configuration must be the SITL file's.

Code. Every one of the eight configuration sources (`euroc_config.json`, `euroc_config_no_factors.json`, `euroc_config_no_weights.json`, `euroc_config_vo.json`, `kitti_config.json`, `sitl_config_vo.json`, `tumvi_512_config.json`, `iccv21/basalt_batch_config.toml`) loses `vio_global_map_drift_all` and gains the four keys.

| Key | SITL | Every other source |
|---|---|---|
| `vio_converge_step` | 0.001 | 0.0001 |
| `vio_global_map_drift_refit_m` | 0.5 | 0.0 |
| `vio_global_map_drift_reject_m` | 5.0 | 0.0 |
| `mapper_max_step` | 10.0 | 0.0 |

Values that change in sources already present.

| Key | Source | Working tree | Final | Reason |
|---|---|---|---|---|
| `local_mapper_type` | all eight | VI | NFR, and VI on SITL by §11.6 Change 14 | §9.1, and `master`'s only mapper. Note, 2026-11-27. This row set NFR on SITL too, before the third ablation of §11 |
| `vio_gs_dm_async` | SITL | true | false | §6.3 |
| `vio_gs_dm_coarse_converge_step`, `_count` | SITL | 0.01, 5 | 0.02, 3 | §6.3 |
| `vio_min_triangulation_dist` | SITL | 0.05 | 0.2 | §6.3 |
| `vio_local_map_pos_std` | SITL | 0.15 | 0.15 | kept, the rows of §9.1 |
| `vio_global_map_drift_pos_std` | SITL | 0.15 | 0.15 | kept, gated by Change 6 |
| `local_mapper_kf_max_interval_s` | all but SITL | 0.3 | 0.0 | `master` published window keyframes only |

Rationale. Selecting the NFR mapper in every source restores `master`'s mapper on EuRoC, TUM-VI and KITTI, where the working tree had switched them to the visual inertial mapper untested. `local_mapper_kf_max_interval_s` publishes a frame to the mapper every 0.3 s even when it is not a window keyframe, and such a frame has no recovered factor in the NFR map, since packets name window keyframes only, so the sources other than SITL return to `master`'s behaviour. SITL keeps 0.3, the value of every replay of §9, and §10.10 records the open question.

Backwards compatibility. The EuRoC, TUM-VI and KITTI sources then reproduce `master` except where the working tree's tested estimator changes them with keys that are inert at their values there (the coarse limits at 6, 100 and 0, the convergence count 0, the rows and the transform off).

#### Change 9. Documentation, `doc/VIO.md`, `doc/LocalMapper.md`, `context/vio_config_json.md`, `plans/vio_abs_pose_fix.md`, `plans/local_mapper_vislam.md`

Need. The documents describe the behaviour the changes replace, and a reader working from them must find the current behaviour and the decision it replaced (`/ws/skills/correcting-superseded-claims.md`).

Edits, each written in place with a dated note naming what the text said before.

1. `doc/VIO.md` §3.2.9, the gate opens when the gravity and scale period ends, not at the first free coarse job or first delayed install, and the mapper's poses are rejected while their disagreement exceeds `vio_global_map_drift_reject_m`.
2. `doc/VIO.md` §3.2.10, the transform is fitted to all shared keyframes for any mapper, only while the refit flag of §10.4.4 is set, and the keyframes published to the mapper carry the window's own poses, with the state and visualisation outputs alone multiplied by $\mathbf{T}_{mw}$. The description of `GlobalMapPoseDriftRows` and of `vio_global_map_drift_all` is removed with them.
3. `doc/VIO.md` §3.3.4 and §3.3.5, a coarse phase that ends by convergence folds the period after one readvance, and §3.3.5's end of the period names both ways.
4. `doc/VIO.md` §3.2, the stopping test reads `vio_converge_step`.
5. `doc/LocalMapper.md` §13.2, the NFR mapper is the configured mapper in every source, `LocalMapperVI` is retained and selected by none, and `NfrMapper::optimize` bounds its step by `mapper_max_step`.
6. `context/vio_config_json.md`, the four keys added and `vio_global_map_drift_all` removed, with their values per source.
7. `plans/vio_abs_pose_fix.md`, the decisions that published keyframes carry $\mathbf{T}_{mw}$, that the newest keyframe mode exists and that the fit runs with the visual inertial mapper only, each corrected in place with a note naming this plan's Changes 4 to 6.
8. `plans/local_mapper_vislam.md`, Change 9's estimator change marked implemented as this plan's Change 1, and the visual inertial mapper's status recorded as retained and unselected.

Backwards compatibility. Documentation only.

### 10.6 Cleanup

1. Removed with Change 5, `vio_global_map_drift_all` and `GlobalMapPoseDriftRows`.
2. In `src/vi_estimator/local_mapper.cpp`, `LocalMapper::OptimiseMap`, the commented call `// filterOutliers(mpFilterOutlierThreshold, 4);` and the comment above it, whose replacement with `mpFilterMinObs` is long settled, and `// mpLogger->PrintMapFilter();`.
3. The commented `mpLogger->Print*` calls of `mapper_base.cpp` came from `master`'s `local_mapper.cpp` with the refactor and are left as they are, since removing them would add changes on top of `master` that serve no decision.
4. Untracked files at the repository's root, which are not part of the code and which only the user can judge, listed for the user to delete or keep, are `:wq`, `;`, `\`, `changes`, `diff`, `commit.md`, `commit.msg`, `commits.md`, `changelog_20261114174004.log`, `changelog_20261114174007.log`, `culling.log`, `culling_time.log`, `log/`, `test.md`, `test_tbb.cpp`, `worktree_summary.md`, `feedback.md` to `feedback4.md`, `prompt.md` to `prompt9.md`, `BUG.md`, `local_mapper_optimisation.md`, `requirements.txt`, `visualisation_test.webm`, `1904.06504v3.pdf`, `mazuran14rss.pdf`, `mazuran15ijrr.pdf`, `.gemini/`. `scripts/analysis/compare_variants.py` and `run_replay_comparison.sh` are analysis tools of this work and are kept.
5. Nothing of the scratch builds is ported beyond Changes 1, 2, 4, 6 and 7, so the keys `local_mapper_vi_local_inertial_ba`, `local_mapper_vi_follow_corrections`, `local_mapper_vi_liba_*`, `local_mapper_max_threads`, `vio_local_map_open_at`, `local_mapper_start_after_fold`, `local_mapper_vi_liba_outer`, `local_mapper_rba_delta_px`, `vio_global_map_drift_mode`, `vio_global_map_drift_raw_kf`, `vio_gs_fold_at_convergence`, `vio_gs_dm_coarse_rest_vel_std`, `vio_gs_dm_coarse_position_std` and `vio_converge_rel_cost` never reach the working tree.

### 10.7 The visual inertial mapper, retained and compatible

`LocalMapperVI` stays compiled, tested by the build and selectable by `local_mapper_type` VI, with no configuration selecting it. Both mappers stay interchangeable through four contracts, which no change of this plan breaks.

1. `MapperBase`, the shared front end (keyframe ingestion, matching, track building, culling, the gravity and scale catch up, publication), with the virtual steps `AcceptKeyframe`, `AddKeyframeState`, `IngestAuxiliaryInputs`, `IsCullable`, `RemoveKeyframeState`, `OptimiseMap`, `ApplyGravityScaleCorrection` and `PublishesPoses`.
2. `Keyframe`, which carries both mappers' inputs, the pose and epoch for the NFR mapper and the state and inertial samples for the visual inertial mapper. Change 4 changes only which world the pose is in, the window's, for both.
3. `QueuePoseUpdates`, the mapper's return path with its epoch, and `GetLocalMapPoses`, which carries the NFR mapper's poses to the latest epoch and compares the visual inertial mapper's own metric world through the scale $s$.
4. `Controller::initialize`, which builds either mapper and wires the marginalisation queue for the NFR mapper only.

The ORB-SLAM3 local inertial BA, its outer keyframe modes and the adaptive relative BA, which would extend `LocalMapperVI` (§8.4 items 3, 4 and 6), are preserved in `/ws/scratch/ablation/abl8/src/slam/ext/basalt/src/vi_estimator/local_mapper_vi.cpp` for later work, together with the window size, landmark and real time findings that any such extension must meet (`../context/vislam_ablation_study.md` §24 items 5 and 6, §25.3).

### 10.8 Blast radius

| Symbol | Change | Callers and readers |
|---|---|---|
| `SqrtKeypointVioEstimator::UpdateDelayedMarg`, `marginalize` | 1, 3 | the estimator only, `test_vio` delayed marginalisation tests |
| `SqrtKeypointVioEstimator::optimize` stopping test | 2 | every configuration through `vio_converge_step` |
| keyframe publication to `mpKFOutputQueue` | 4 | `MapperBase::IngestKeyframe`, `LocalMapper::AddKeyframeState`, `LocalMapperVI::AddKeyframeState` |
| `GetLocalMapPoses`, `GetGlobalMapPairs` | 5, 6 | `LocalMapRows`, `LocalMapRows2`, `LocalMapGaps`, `optimize` |
| `GlobalMapPoseDriftRows` | 5, removed | the three call sites in `optimize` |
| `VioConfig` | 2, 5, 6, 7 | every configuration source, `vio_config.cpp` serialisation, `test_vio` and `test_nfr` configurations |
| `Logger::AddVioGlobalMapDrift`, `AddVioPoseUpdate` | 5, 6 | `vio_global_map_drift.csv`, `vio_pose_update.csv`, `scripts/analysis/compare_variants.py` |
| `NfrMapper::optimize` | 7 | `LocalMapper::OptimiseMap`, `src/mapper.cpp`, `src/mapper_sim.cpp`, `test_nfr` |

### 10.9 Implementation order and validation

1. Changes 2, 5, 6 and 7 in `vio_config.h` and `vio_config.cpp` with Change 8 in every configuration source, so that every build and test loads a complete configuration.
2. Changes 1, 3, 4, 5 and 6 in the estimator, then Change 7 in `NfrMapper`, then the cleanup of §10.6 items 1 and 2, then Change 9 once the code is final.
3. In the container, the syntax check of `/ws/skills/cpp-syntax-check-tooling.md` on `sqrt_keypoint_vio.cpp`, `nfr_mapper.cpp`, `local_mapper.cpp`, `vio_config.cpp` and `logger.cpp`, the build of the standalone library with `BASALT_BUILD_TESTS` and `ninja test_vio test_nfr`, with `MapAcceptanceTest`, `DriftPoseTest` and the delayed marginalisation tests passing.
4. The `slam` package into a separate install space and replays of `t110`, `t113`, `t114` and `t118`, three repetitions each, with `/ws/scratch/ablation/run_matrix.py`, `ABL_LAUNCH=/ws/scratch/ablation/recorded_delayed.launch.py`, four lanes of whole physical cores (`--lane-cpus "0-3,16-19;4-7,20-23;8-11,24-27;12-15,28-31"`), and stale `fastrtps*` segments cleared between rounds (`../context/vislam_ablation_study.md` §23).
5. Acceptance, against the reference of round 18 (row A of §25.1). An output error RMS of at most 2.1 m on average over the bags and no replay over 5 m, a mapper busy p95 below 150 ms and a window `measure` p95 below 15 ms on the worst bag, every replay receiving all its frames, `vio_pose_update.csv` showing `rejected` 1 only in the last seconds of a flight whose NFR map collapses, `vio_global_map_drift.csv` showing the refit flag set on few frames and a transform below 1 m, and `mapper_solver_iter.csv` showing no accepted step above 10.
6. A replay of an EuRoC sequence with `data/euroc_config.json` against `master`'s binary. EuRoC runs with `vio_gs_enable` false, the rows and the transform off and `local_mapper_kf_max_interval_s` 0, so its trajectory is expected to agree with `master`'s to the solver's tolerance, and any difference is a finding to trace before the change is committed.

### 10.10 Deliberately not done

1. Loop closure. The transform's refit gate and rejection bound are designed for the open loop flights of the ablation. A loop closure moves the map by more than $\tau_\text{rej}$ on purpose, and its change must lift the rejection for that correction and anchor $\mathbf{T}_{mw}$ to the loop's keyframe, as VINS-Mono does, for which `AnchorTmw` of §8.4 item 2 is the starting point.
2. The root cause of D6 on `t110`, the window's prior without position information after the delayed phase, which the step bound contains but does not remove.
3. D3, the coarse job's wall clock deadline, and D4, a time budget for the mapper. The NFR mapper's busy p95 of 116 ms leaves a margin of 2.6 on four physical cores, and no coarse job timed out on isolated lanes.
4. `local_mapper_kf_max_interval_s` on SITL. Frames published for the interval carry no recovered factor in the NFR map, and a replay with 0 has not been run, so SITL keeps the measured 0.3.
5. The ORB-SLAM3 style mappers and the adaptive relative BA (§10.7).

## 11. Third ablation and implementation plan, a real time visual inertial local mapper

Status, 2026-11-27. Experiments complete, plan awaiting review. Nothing in this section is implemented. The results are recorded in `../context/vislam_ablation_study.md` §27.

### 11.1 Motivation

The second level of §9.1 is the NFR mapper, chosen because it was the only mapper that met a real time budget on four physical cores. The target system is different in two respects. The local mapper is to run on a single core of the edge device at every keyframe, and it is to be the foundation of a global map, a refined 3D map over the last 1 to 5 s of flight that gives the window a scale anchor and that a loop closure can later correct as a whole. A visual inertial local map serves both better than the NFR map, whose factors are only a compression of the window's own marginal and so cannot add information the window lacks (§9.1, `../context/vislam_ablation_study.md` §18). This section asks three questions on a single core at sensor rate. Can a local inertial bundle adjustment be bounded to real time without losing its map? How long should the local map be? Does the map anchor the window's scale?

### 11.2 Literature, the techniques that bound a visual inertial adjustment in time

1. ORB-SLAM3 [5] frees only the newest keyframes, 10 in its small window and 25 in its large one, fixes the covisible keyframes outside the window so that they add observations but no unknowns, abandons the adjustment when the tracker requests a keyframe (`mbAbortBA`), and runs its larger inertial optimisations rarely, the scale refinement every 10 s until 75 s after initialisation. Its paper reports a local BA of 121 ms mean per keyframe in monocular inertial mode on an Intel i7-7700, and a scale error of 5 % after 2 s converging to 1 % after 15 s. The source reading of `../context/vislam_ablation_study.md` §26 found that its real time output never waits for the adjustment.
2. OKVIS2 [2] keeps as variables the states of the last $\Delta T$ = 2 s, at least 12, five keyframes and three recent frames, turns the observations of keyframes that leave the window into pose graph edges, runs 10 iterations, and in its real time mode cuts the iterations to the time left, which it reports affects accuracy only minimally. Its real time graph took 33.2 ms on an 8 core i7-11700K.
3. Good Graph [8] bounds a visual local BA by a time budget turned into a keyframe count through a measured cost model of the device, and selects the subgraph that maximises the log determinant of the reduced camera system, a submodular criterion with a greedy guarantee of $1 - \frac{1}{e}$.
4. Strasdat's double window [6] optimises an inner window by bundle adjustment and an outer window by a pose graph, and Sibley's adaptive relative BA [7] frees only the keyframes whose reprojection changed by more than $\delta$, so the active region adapts to the motion.
5. Basalt's NFR [3] and Mazuran's nonlinear factor recovery recover relative pose and roll pitch factors from a marginal, which carry the window's information to keyframes outside it. ICE-BA [4] solves local and global BA incrementally with relative marginalisation, which reconciles marginalisation priors with loop closures. Its full text was not retrievable on 2026-11-27 (HTTP 403), so it is cited for its published claims only.

Every system bounds the free window in keyframes or seconds, fixes or compresses what lies outside it, and bounds or abandons iterations. None bounds the landmarks, yet §24 item 6 of the context and §27.2 item 5 found that the landmarks linearised set the cost. Good Graph's selection of the best conditioned subgraph is the principled form of a landmark budget, and its cheapest proxy is to keep the landmarks with the most observations.

### 11.3 Design of the ablation

The harness is new (`../context/vislam_ablation_study.md` §27.1). The bags are converted to EuRoC folders and replayed through `basalt_slam` at sensor rate, three times faster than the ROS replays of §1 to §9, with the window on one physical core and the mapper thread alone on another, its TBB arena limited to one thread. The segment of each of the four square trajectory bags runs from rest through the take-off and the climb to 150 m to halfway along the first edge.

The candidates are built on the scratch code of `abl8` (§8.4) with four levers, each with a default that reproduces `abl8`.

| Lever | Key | Values tested | Source |
|---|---|---|---|
| Local matching against temporal neighbours only | `mapper_num_frames_to_match` | 100 (as committed), 0 | §27.2 item 1 of the context |
| Span of the local map in seconds | `local_mapper_max_span_s` | 0 (off), 1, 2, 3, 4, 5 | the 1 to 5 s requirement, OKVIS2's $\Delta T$ [2] |
| Inertial window in keyframes | `local_mapper_vi_inner_kfs` | 5, 10, all | ORB-SLAM3 [5] |
| Landmark budget | `local_mapper_vi_max_landmarks` | 0 (off), 150, 300, 600 | Good Graph [8] |
| Abandon the adjustment when a keyframe is queued | `local_mapper_abort_on_queue` | false, true | ORB-SLAM3's `mbAbortBA` [5] |
| Outer keyframes | `local_mapper_vi_liba_outer` | 0 fixed, 2 free with NFR factors, 3 adaptive region | [5], [3], [7] |
| Scale step in the local map | `local_mapper_vi_liba_rescale` | false, true | `RescaleMap`, `local_mapper_vislam.md` Change 5 |
| Rows into the window from the fold | `vio_local_map_pos_std`, `vio_local_map_open_at` | 0, 0.15 at the fold | §9.1 |

Four experiments ran 112 replays. Experiment 1 screened the committed NFR mapper, the NFR mapper with neighbour matching, and three bounded visual inertial mappers. Experiment 2 isolated the failure of the double window with NFR factors, swept the span, and tested the scale step and the rows. Experiment 3 swept the landmark budget and the inertial window with rows on, and measured the bounded NFR mapper. Experiment 4 repeated the finalist and swept its span.

### 11.4 Results and decision

The full table is `../context/vislam_ablation_study.md` §27.3. The finalist and the strongest NFR alternative are compared below, with each cell the mean over the four bags and then the worst bag.

| | `FINAL`, visual inertial | `NFR_N_S3`, bounded NFR | `REF`, NFR as committed |
|---|---|---|---|
| Map ATE, 4 DoF (m) | 2.83 / 3.49 | 3.16 / 3.86 | 3.29 / 4.03 |
| Window keyframe ATE (m) | 2.72 / 3.23 | 3.32 / 4.06 | 3.43 / 4.25 |
| Map drift (% of distance) | 6.9 / 8.4 | 7.9 / 9.0 | 7.8 / 8.9 |
| Mapper busy p95 on one core (ms) | 81 / 86 | 119 to 129 / 135 to 164 | 1,935 / 2,867 |
| Optimisation p95 (ms) | 10 / 10.5 | 50 to 60 / 67 to 86 | 184 / 216 |
| Largest keyframe batch | 1 | 1 to 2 | 11 |
| Window `measure` p95 (ms) | 26 / 28 | 26 / 27 | 27 / 28 |
| Output RMS (m) | 21.9 / 31.3 | 21.9 / 31.3 | 21.9 / 31.3 |

The decision follows from the comparison.

1. The second level becomes `LocalMapperVI` with ORB-SLAM3's local inertial BA, an inertial window of 10 keyframes, fixed outer keyframes, a map of 3 s, a budget of 150 landmarks, 4 iterations abandoned when a keyframe is queued, local matching against the temporal neighbours only (ten on the desktop and the Pi 5 and Orin Nano Super and five on the Pi 4B by §12.7 Changes 16 and 20, with 600 corners per keyframe), following the window's corrections and starting at the fold, with rows into the window from the fold. It is real time on one core with a margin of about 3.5 against the 300 ms keyframe spacing, and builds a better map than either NFR mapper. Note, 2026-11-27 evening. This item named the five neighbours of the existing code before the review asked for ten and the fourth ablation measured the device budgets.
2. The local map spans about 3 s. One and two seconds give the window too little parallax to improve on (3.39 and 3.29 m), and four and five seconds add outer keyframes already displaced by the window's drift (3.24 and 3.45 m) at a higher cost.
3. The double window with recovered NFR factors on free outer keyframes is rejected for the local mapper, since it broke the map in every variant (§27.2 item 4 of the context), and the adaptive region of Sibley et al. is rejected as adding nothing over fixed outer keyframes on a 3 s map (2.85 against 2.84 m).
4. The scale step in the local map is rejected (§27.2 item 3 of the context). The window's take-off scale error, 7 to 10 % on three of the four bags, sets the output error of every configuration, and anchoring it needs a horizon of tens of seconds. That belongs to the global level, where an inertial only refinement of scale and gravity over all keyframes, as in ORB-SLAM3 [5], is the candidate.
5. The NFR mapper of §10 stays available and is the fallback. Bounded by the same matching and span it is real time on one core, so §10.5 Change 7 and the acceptance gate of Change 6 remain valid for it.

### 11.5 Mathematical model

#### 11.5.1 Notation

The map holds keyframes $\mathcal{K}$ in time order with timestamps $t_k$, each with the state $\mathbf{x}_k = (\mathbf{T}_{w i_k}, \mathbf{v}_k, \mathbf{b}^g_k, \mathbf{b}^a_k)$ of `PoseVelBiasStateWithLin`, and landmarks $\mathcal{L}$, each with $n_l$ observations $\mathbf{z}_{lk}$. The newest keyframe is $k_n$. The inertial factor $\mathbf{r}^I_{k}$ joins keyframe $k$ to its successor, integrated from the samples of `Interval` as in `doc/LocalMapper.md`. The visual residual $\mathbf{r}_{lk}$ is the reprojection error of `BundleAdjustmentBase`, weighted by $\sigma$ = `mapper_obs_std_dev` with the Huber function $\rho$ of threshold `mapper_obs_huber_thresh`.

#### 11.5.2 The span bound

After the redundancy and capacity rules of `MapperBase::SelectKeyframesToCull`, the oldest keyframes are culled while the map spans more than $S$ = `local_mapper_max_span_s` and holds more than `local_mapper_min_local_map_size` keyframes,

$$
\mathcal{K} \leftarrow \{ k \in \mathcal{K} \mid t_{k_n} - t_k \le S \}.
$$

Culling the oldest keyframe never splits an inertial chain, so `LocalMapperVI::IsCullable` holds for it, and its landmarks are rehosted by the existing `RehostLandmark`.

#### 11.5.3 The local inertial adjustment

The inertial window $\mathcal{W}$ is the newest $N$ keyframes, with $N = \min(N_\text{in}, |\mathcal{K}| - 2)$ and $N_\text{in}$ = `local_mapper_vi_inner_kfs`. The keyframe just before it is $k_p$, and every other keyframe is fixed. The adjustment minimises

$$
E = \sum_{l \in \mathcal{B}} \sum_{k} \rho\left(\frac{|\mathbf{r}_{lk}|^2}{\sigma^2}\right) + \sum_{k, k + 1 \in \mathcal{W}} |\mathbf{r}^I_k|^2_{\boldsymbol{\Sigma}_k} + |\mathbf{r}^I_{k_p}|^2_{100 \boldsymbol{\Sigma}_{k_p}},
$$

over the states of $\mathcal{W}$, the pose of $k_p$ until the correction log has been quiet for three cycles, and the inverse distances of $\mathcal{B}$. The last term is ORB-SLAM3's weak inertial link into the window, integrated with a hundred times the noise covariance. The sum over $k$ runs over every keyframe that observes $l$, fixed ones included, so fixed keyframes add observations but no unknowns, as in [5].

#### 11.5.4 The landmark budget

The candidate set $\mathcal{L}_\mathcal{W}$ holds the landmarks observed by or hosted in a keyframe of $\mathcal{W}$. With the budget $L$ = `local_mapper_vi_max_landmarks`, the adjustment keeps

$$
\mathcal{B} = \underset{\mathcal{B} \subseteq \mathcal{L}_\mathcal{W}, |\mathcal{B}| = \min(L, |\mathcal{L}_\mathcal{W}|)}{\arg\max} \sum_{l \in \mathcal{B}} n_l,
$$

which `std::nth_element` finds in linear time. A landmark of $n_l$ observations adds $n_l$ residual rows to the reduced camera system, so the observation count is the cheapest proxy of the information gain that Good Graph [8] maximises through the log determinant. The excluded landmarks are neither linearised nor moved in that cycle.

#### 11.5.5 The cost model and the real time condition

With $I$ iterations, one linearisation per iteration, and the per landmark QR of `ABS_QR`, the optimisation costs

$$
t_\text{opt} \approx I \left(a \sum_{l \in \mathcal{B}} n_l + b (15 N)^3\right),
$$

where $a$ is the cost of one observation's linearisation and QR and $b$ that of the dense solve. With $N$ = 10 the solve has 150 unknowns and costs about $\frac{150^3}{3} \approx 1.1 \times 10^6$ floating point operations, well under a millisecond, so the landmark term dominates, as the measured 2.5, 7.7, 17 and 53 ms at 4, 6.5, 9.5 and 15 keyframes and 10 ms at 150 landmarks show. The cycle is real time when its busy time stays below the keyframe spacing,

$$
t_\text{detect} + t_\text{match} + t_\text{opt} < t_{k_n} - t_{k_n - 1},
$$

and the abort makes the right side a deadline. When a keyframe is queued after the first iteration, the adjustment stops and the next cycle starts from the current estimate, so a backlog never grows beyond one keyframe.

#### 11.5.6 Local matching

`MapperBase::MatchLocal` verifies every pair of a new keyframe and a retrieved keyframe whose bag of words score exceeds `mapper_frames_to_match_threshold`, among the `mapper_num_frames_to_match` best, together with the five temporal neighbours. With `mapper_num_frames_to_match` 0 only the neighbours remain, so the matching costs at most $5$ verifications per new keyframe. Retrieval is place recognition, which belongs to the loop closure of the global level, and it will query the same database there at its own rate.

### 11.6 Changes

The changes build on §10, which is implemented first. Each key defaults to the behaviour of the tree after §10, so that no configuration other than SITL changes.

#### Change 10. The mapper thread's TBB arena, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. The mapper must be bounded to the cores the device grants it, since TBB otherwise spreads its loops over every core and takes the window's.

```cpp
// vio_config.h, after local_mapper_scale_settle_count
    // Threads of the mapper's TBB arena, 0 for the global pool.
    int local_mapper_max_threads;

// vio_config.cpp, defaults and serialisation
  local_mapper_max_threads = 0;
  ar(CEREAL_NVP(config.local_mapper_max_threads));

// mapper_base.h, public members after mpLocalMappingThread
    int mpMaxThreads = 0;

// mapper_base.cpp, constructor
    mpMaxThreads = config.local_mapper_max_threads;

// mapper_base.cpp, MapperBase::Initialise, replacing
// mpLocalMappingThread = std::thread(&MapperBase<Scalar_>::MapLocally, this);
    mpLocalMappingThread = std::thread([this] {
        if (mpMaxThreads > 0) {
            tbb::task_arena arena(mpMaxThreads);
            arena.execute([this] { MapLocally(); });
        } else {
            MapLocally();
        }
    });
```

`#include <tbb/task_arena.h>` joins the includes of `mapper_base.cpp`. Backwards compatibility. With 0 the thread runs `MapLocally` exactly as before. Pinning the thread to a core is left to the deployment, since the scratch `ABL_MAPPER_CPU` hook was a measurement device only.

#### Change 11. The span bound, `src/vi_estimator/mapper_base.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. The cost of either mapper grows with its keyframes (§27.2 item 5 of the context), and the requirement fixes the local map's length in seconds, which a keyframe count does not, since keyframes arrive every 0.16 s before the scale settles and every 0.3 s after.

```cpp
// vio_config.h
    // Largest span in seconds of the local map, 0 for no bound.
    double local_mapper_max_span_s;

// vio_config.cpp
  local_mapper_max_span_s = 0;
  ar(CEREAL_NVP(config.local_mapper_max_span_s));

// mapper_base.cpp, MapperBase::SelectKeyframesToCull, after the capacity
// loop and before the observer count histogram
    if (config.local_mapper_max_span_s > 0) {
        for (size_t i = 0;
             i < ordered.size() &&
             NumKeyframes() - keyframesToCull.size() > mpMinLocalMapSize;
             ++i) {
            if (std::find(keyframesToCull.begin(), keyframesToCull.end(),
                          ordered[i]) != keyframesToCull.end())
                continue;
            if (double(ordered.back() - ordered[i]) * 1e-9 <=
                config.local_mapper_max_span_s)
                break;
            keyframesToCull.push_back(ordered[i]);
            capacityRuleFired = true;
        }
    }
```

The culled keyframes go through `CullRedundantKeyframes` like any other, so their landmarks are rehosted, their database entries removed and `RemoveKeyframeState` called. `capacity_rule` of `map_cull_select.csv` is set when the span culls. Backwards compatibility. With 0 the selection is unchanged for both mappers. The rule is in `MapperBase` so that the NFR mapper can use it too (`NFR_N_S3`).

#### Change 12. The mapper's start at the fold, `include/basalt/utils/imu_types.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. A map whose keyframes come from the gravity and scale period is in a world that the fold rotates and scales, and following the corrections or starting after the fold were equivalent (§25.2 item 2 of the context). The finalist starts after the fold, and its 3 s span would cull the period's keyframes within 3 s anyway.

```cpp
// vio_config.h
    // Whether the mapper ignores keyframes of the gravity and scale period.
    bool local_mapper_start_after_fold;

// vio_config.cpp
  local_mapper_start_after_fold = false;
  ar(CEREAL_NVP(config.local_mapper_start_after_fold));

// imu_types.h, struct Keyframe, after mGsEpoch
    // Whether the estimator's gravity and scale period was active.
    bool mGsActive = false;

// sqrt_keypoint_vio.cpp, keyframe publication, after
// kf->mPrevKfTNs = mpLastPublishedKfTNs;
    kf->mGsActive = mpGsActive;

// mapper_base.cpp, MapperBase::IngestKeyframe, after
// if (HasKeyframe(t_ns)) return;
    if (config.local_mapper_start_after_fold && kf->mGsActive) return;
```

The field goes into `struct Keyframe`, whose `mGsEpoch` is the second of the two in `imu_types.h`, the first belonging to `MargData`. `mpGsActive` is the window's flag of the gravity and scale period, cleared by `FoldGravityScale`, so the first keyframe the mapper ingests is the first published after the fold. Backwards compatibility. With false every keyframe is ingested as before, and the new field is read nowhere else. `Keyframe` is serialised by no cereal function (`imu_types.h` serialises `RelPoseFactor` and `RollPitchFactor` only), so the field changes no stored format.

#### Change 13. The local inertial adjustment in `LocalMapperVI`, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. This is the finalist's optimisation (§11.5.3 and §11.5.4). It is selected by a key, so the working tree's `Optimise` and `RescaleMap` path of `local_mapper_vislam.md` Change 8 stays for comparison, as §10.7 requires. Only the fixed outer keyframe mode is ported. The free outer modes, the NFR helper and the marginalisation queue of `abl8` stay in `/ws/scratch/ablation/abl8` (§11.4 item 3).

Configuration keys, all in `vio_config.h` after `local_mapper_vi_vel_prior_std`, with their defaults in `vio_config.cpp` and one `ar(CEREAL_NVP(config.<key>))` each.

```cpp
    // ORB-SLAM3's local inertial adjustment in place of the rescale and the
    // two optimisation passes.
    bool local_mapper_vi_local_inertial_ba;          // false
    // Whether the map applies the estimator's gravity and scale corrections
    // and takes its keyframes in the estimator's world.
    bool local_mapper_vi_follow_corrections;         // false
    // Keyframes of the inertial window, the newest ones.
    int local_mapper_vi_inner_kfs;                   // 10
    // Largest number of landmarks the adjustment linearises, 0 for all.
    int local_mapper_vi_max_landmarks;               // 0
    // Iterations of the adjustment, and its step tolerance.
    int local_mapper_vi_liba_iterations;             // 10
    double local_mapper_vi_liba_converge_step;       // 1e-4
    // Whether the adjustment stops after an iteration once a keyframe waits.
    bool local_mapper_vi_abort_on_queue;             // false
```

Header, `LocalMapperVI`.

```cpp
public:
    void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& correction) override;

private:
    bool mpLocalInertialBa = false;
    bool mpFollow = false;
    // Epoch of the previous cycle and the cycles since it last changed.
    int64_t mpPrevEpoch = -1;
    int mpStableCycles = 0;
    // Tracked landmarks of the newest keyframe above which the adjustment
    // starts with ORB-SLAM3's small damping.
    static constexpr int kLargeTracked = 75;
    void LocalInertialBa();
```

Constructor additions.

```cpp
    mpLocalInertialBa = config.local_mapper_vi_local_inertial_ba;
    mpFollow = config.local_mapper_vi_follow_corrections;
```

`AddKeyframeState`, which takes the carry it ignores today. The keyframe is brought to the map's epoch when the map follows, and its inertial prediction is skipped, since a map that follows takes the window's motion and so its scale.

```cpp
void LocalMapperVI::AddKeyframeState(
    const Keyframe& kf, const GravityScaleCorrectionLog::Entry* carry) {
    const int64_t t_ns = kf.timestamp;
    const int64_t latest =
        frame_states.empty() ? -1 : frame_states.rbegin()->first;

    Sophus::SE3d T_vio = kf.pose.getPose();
    Vec3 vel_w_i = kf.mState.vel_w_i;
    if (mpFollow && carry) {
        T_vio = carry->Apply(T_vio);
        vel_w_i = carry->mScale * (carry->mQ * vel_w_i);
    }
    Sophus::SE3d T_w_i = T_vio;
    if (latest >= 0) {
        const Sophus::SE3d T_l = frame_states.at(latest).getState().T_w_i;
        T_w_i = T_l * mpLatestVioPose.inverse() * T_vio;
        vel_w_i = T_l.so3() * mpLatestVioPose.so3().inverse() * vel_w_i;
    }
    mpLatestVioPose = T_vio;
    // ... unchanged from here to Integrate(t_ns) ...
    Integrate(t_ns);
    if (mpFollow) return;
    // ... unchanged inertial prediction ...
}
```

With `mpFollow` false and no carry, `T_vio` equals `kf.pose.getPose()` and the function computes exactly what it computes today.

`ApplyGravityScaleCorrection`, which `MapperBase::CatchUpGravityScale` calls for every correction of the log.

```cpp
void LocalMapperVI::ApplyGravityScaleCorrection(
    const GravityScaleCorrectionLog::Entry& c) {
    if (!mpFollow) return;
    for (auto& [t_ns, state] : frame_states) {
        PoseVelBiasState<double> x = state.getState();
        x.T_w_i = c.Apply(x.T_w_i);
        x.vel_w_i = c.mScale * (c.mQ * x.vel_w_i);
        state = PoseVelBiasStateWithLin<double>(
            t_ns, x.T_w_i, x.vel_w_i, x.bias_gyro, x.bias_accel, false);
    }
    for (auto& [t_ns, v] : mvpVioVel) v = c.mScale * (c.mQ * v);
    mpLatestVioPose = c.Apply(mpLatestVioPose);
    for (const auto& kv : lmdb.getLandmarks())
        lmdb.getLandmark(kv.first).inv_dist /= c.mScale;
}
```

The inverse distances scale by $\frac{1}{s}$ because a landmark at distance $d$ from its host moves to $s d$ when every position is scaled by $s$ about the world origin and the host's bearing is rotated with it.

`OptimiseMap`, with the new branch first.

```cpp
void LocalMapperVI::OptimiseMap(double& optimise1Seconds,
                                double& filterOutliersSeconds,
                                double& optimise2Seconds) {
    if (mpLocalInertialBa) {
        mpStableCycles = mpMapGsEpoch == mpPrevEpoch ? mpStableCycles + 1 : 0;
        mpPrevEpoch = mpMapGsEpoch;
        auto t0 = std::chrono::high_resolution_clock::now();
        ReintegrateStale();
        LocalInertialBa();
        auto t1 = std::chrono::high_resolution_clock::now();
        optimise1Seconds = std::chrono::duration<double>(t1 - t0).count();
        filterOutliers(mpFilterOutlierThreshold, mpFilterMinObs);
        filterOutliersSeconds = std::chrono::duration<double>(
            std::chrono::high_resolution_clock::now() - t1).count();
        optimise2Seconds = 0;
        return;
    }
    // ... unchanged ...
}
```

`LocalInertialBa`, the fixed outer keyframe mode of `abl8` with the budget and the abort.

```cpp
// ORB-SLAM3's LocalInertialBA. The newest local_mapper_vi_inner_kfs
// keyframes are optimised with the landmarks they observe, at most
// local_mapper_vi_max_landmarks of them, those with the most observations.
// Every other keyframe is fixed, the previous one in pose only until the
// correction log has been quiet for three cycles, and its inertial factor
// into the window enters with a hundredth of its information.
void LocalMapperVI::LocalInertialBa() {
    if (frame_states.size() < 3) return;
    const AbsOrderMap aom = StateOrder();
    std::vector<int64_t> vIds;
    for (const auto& kv : frame_states) vIds.push_back(kv.first);

    const ObservedByFrameMap& seen = lmdb.GetObservedByFrame();
    const auto itNewest = seen.find(vIds.back());
    const int tracked =
        itNewest == seen.end() ? 0 : int(itNewest->second.size());
    const bool large = tracked > kLargeTracked;
    const int nd = std::min<int>(int(vIds.size()) - 2,
                                 config.local_mapper_vi_inner_kfs);
    if (nd < 1) return;
    const std::set<int64_t> window(vIds.end() - nd, vIds.end());
    const int64_t prev = *(vIds.end() - nd - 1);
    const int64_t first = *window.begin();
    const bool mature = mpPrevEpoch > 0 && mpStableCycles >= 3;

    std::unordered_set<KeypointId> local;
    for (const int64_t t : window) {
        const auto it = seen.find(t);
        if (it != seen.end())
            local.insert(it->second.begin(), it->second.end());
    }
    for (const auto& [id, lm] : lmdb.getLandmarks())
        if (window.count(lm.host_kf_id.frame_id)) local.insert(id);
    if (config.local_mapper_vi_max_landmarks > 0 &&
        int(local.size()) > config.local_mapper_vi_max_landmarks) {
        std::vector<std::pair<size_t, KeypointId>> vScored;
        vScored.reserve(local.size());
        for (const KeypointId id : local)
            vScored.emplace_back(lmdb.getLandmark(id).obs.size(), id);
        const size_t keep = config.local_mapper_vi_max_landmarks;
        std::nth_element(vScored.begin(), vScored.begin() + keep,
                         vScored.end(), [](const auto& a, const auto& b) {
                             return a.first > b.first;
                         });
        local.clear();
        for (size_t i = 0; i < keep; i++) local.insert(vScored[i].second);
    }
    const std::set<FrameId> noFrames;

    ImuLinData<double> ild = {mpG, mpGyroBiasSqrtWeight,
                              mpAccelBiasSqrtWeight, {}};
    for (const auto& kv : mImuMeas) {
        const int64_t end = kv.first + kv.second.get_dt_ns();
        if (window.count(kv.first) && window.count(end))
            ild.imu_meas[kv.first] = &kv.second;
    }
    std::optional<IntegratedImuMeasurement<double>> weak;
    const auto itPrev = mImuMeas.find(prev);
    const auto itIv = mpIntervals.find(first);
    if (itPrev != mImuMeas.end() && itIv != mpIntervals.end() &&
        itIv->second.mStartTNs == prev) {
        const PoseVelBiasState<double>& s = frame_states.at(prev).getState();
        weak.emplace(prev, s.bias_gyro, s.bias_accel);
        const Vec3 a = 100.0 * mpAccelCov, g = 100.0 * mpGyroCov;
        for (const ImuData<double>& d : itIv->second.mvSamples)
            weak->integrate(d, a, g);
        ild.imu_meas[prev] = &*weak;
    }

    std::vector<char> vFixed(aom.total_size, 0);
    for (const auto& [t_ns, idx] : aom.abs_order_map) {
        if (window.count(t_ns)) continue;
        const int k =
            (t_ns == prev && !mature) ? POSE_SIZE : POSE_VEL_BIAS_SIZE;
        for (int i = 0; i < k; i++) vFixed[idx.first + i] = 1;
    }
    std::vector<int> vFree;
    for (int c = 0; c < int(aom.total_size); c++)
        if (!vFixed[c]) vFree.push_back(c);

    LinearizationBase<double, POSE_SIZE>::Options lqrOptions;
    lqrOptions.lb_options.huber_parameter = huber_thresh;
    lqrOptions.lb_options.obs_std_dev = obs_std_dev;
    lqrOptions.linearization_type = LinearizationType::ABS_QR;
    std::unique_ptr<LinearizationBase<double, POSE_SIZE>> lqr =
        LinearizationBase<double, POSE_SIZE>::create(
            this, aom, lqrOptions, nullptr, &ild, &noFrames, &local);

    double lambda = large ? 1e-2 : 1.0;
    double lambdaVee = 2;
    double err = lqr->linearizeProblem();
    const double errorBefore = err;
    int iterations = 0, rejected = 0;
    bool terminated = false, aborted = false;
    for (; iterations < config.local_mapper_vi_liba_iterations && !terminated;
         iterations++) {
        if (config.local_mapper_vi_abort_on_queue && iterations > 0 &&
            mpKFInputQueue && !mpKFInputQueue->empty()) {
            aborted = true;
            break;
        }
        lqr->performQR();
        MatX H;
        VecX b;
        lqr->get_dense_H_b(H, b);
        const int nf = int(vFree.size());
        MatX Hf(nf, nf);
        VecX bf(nf);
        for (int i = 0; i < nf; i++) {
            bf[i] = b[vFree[i]];
            for (int j = 0; j < nf; j++) Hf(i, j) = H(vFree[i], vFree[j]);
        }
        Hf.diagonal() += (Hf.diagonal() * lambda).cwiseMax(mpLambdaMin);
        const VecX incF = -Hf.ldlt().solve(bf);
        VecX inc = VecX::Zero(b.size());
        for (int i = 0; i < nf; i++) inc[vFree[i]] = incF[i];
        if (!inc.array().isFinite().all()) {
            lambda *= lambdaVee;
            lambdaVee *= 2;
            terminated = lambda > mpLambdaMax;
            continue;
        }
        backup();
        const double lDiff = lqr->backSubstitute(inc);
        for (auto& [t_ns, state] : frame_states)
            state.applyInc(inc.segment<POSE_VEL_BIAS_SIZE>(
                aom.abs_order_map.at(t_ns).first));
        const double errNew = lqr->linearizeProblem();
        const double fDiff = err - errNew;
        if (lDiff > 0 && fDiff > 0) {
            lambda *= std::max(1.0 / 3,
                               1 - std::pow(2 * fDiff / lDiff - 1, 3));
            lambda = std::max(mpLambdaMin, lambda);
            lambdaVee = 2;
            err = errNew;
            terminated =
                fDiff < 1e-6 || inc.array().abs().maxCoeff() <
                                    config.local_mapper_vi_liba_converge_step;
        } else {
            restore();
            err = lqr->linearizeProblem();
            ++rejected;
            lambda *= lambdaVee;
            lambdaVee *= 2;
            terminated = lambda > mpLambdaMax;
        }
    }
    mpLogger->AddMapViOpt(LatestKeyframeTNs(), 2, iterations, rejected,
                          errorBefore, err, double(tracked), double(nd), 0,
                          lambda, int(frame_states.size()),
                          int(ild.imu_meas.size()), int(local.size()),
                          aborted ? 1 : 0, mature ? 1.0 : 0.0);
}
```

`map_vi_opt.csv` rows of `opt_pass` 2 come from this adjustment. In them `visual` holds the total cost after the adjustment, `imu` the landmarks tracked by the newest keyframe, `bg` the inertial window's size, `landmarks` the landmarks linearised, `reintegrated` 1 when the adjustment was abandoned and `vel_prior` 1 once the previous keyframe is fixed in full. The scratch build logged the outer keyframe count in `ba` and the large window flag in `reintegrated`, which this change replaces.

`PublishesPoses`, since the map that follows is in the window's metric world from its first keyframe.

```cpp
bool LocalMapperVI::PublishesPoses() const {
    return mpLocalInertialBa || mpScaleInitialised;
}
```

Includes added to `local_mapper_vi.cpp`, `<optional>` and `<unordered_set>`. Backwards compatibility. With `local_mapper_vi_local_inertial_ba` and `local_mapper_vi_follow_corrections` false, `OptimiseMap`, `AddKeyframeState`, `ApplyGravityScaleCorrection` and `PublishesPoses` behave as today, and the remaining keys are read only by `LocalInertialBa`. The defaults of the iterations and the step tolerance are ORB-SLAM3's small window values of the scratch build (`abl8` with `local_mapper_vi_liba_iterations` 0 and fewer than 75 tracked landmarks). The scratch build's reduction to 4 iterations when the newest keyframe tracks more than 75 landmarks is not ported, since the key sets the iterations explicitly and SITL sets 4.

#### Change 14. Configuration, every source of §10.5 Change 8

Need. Missing keys are fatal (`../context/vio_config_json.md`), so every source carries the ten keys of Changes 10 to 13. Only SITL selects the new mapper.

| Key | SITL (`data/sitl_config_vo.json`) | Every other source |
|---|---|---|
| `local_mapper_type` | VI | NFR, as §10.5 Change 8 |
| `local_mapper_max_threads` | 1 | 0 |
| `local_mapper_max_span_s` | 3.0 | 0 |
| `local_mapper_start_after_fold` | true | false |
| `local_mapper_vi_local_inertial_ba` | true | false |
| `local_mapper_vi_follow_corrections` | true | false |
| `local_mapper_vi_inner_kfs` | 10 | 10 |
| `local_mapper_vi_max_landmarks` | 150 | 0 |
| `local_mapper_vi_liba_iterations` | 4 | 10 |
| `local_mapper_vi_liba_converge_step` | 0.001 | 0.0001 |
| `local_mapper_vi_abort_on_queue` | true | false |
| `mapper_num_frames_to_match` | 0 | unchanged |
| `mapper_obs_std_dev`, `mapper_obs_huber_thresh` | 1.0, 2.4477 | unchanged |
| `local_mapper_max_local_map_size` | 40 | unchanged |
| `local_mapper_vi_scale_min_sigmas`, `_scale_step_max`, `_vel_prior_std` | 0, 0, 0 | unchanged |
| `vio_global_map_drift_pos_std` | 0.15 with the gate of §10.5 Change 6, by §12.7 Change 19. Note, 2026-11-27 evening. This row set 0, the transform off, before the review asked to keep $\mathbf{T}_{mw}$ with its gate | unchanged |

The SITL values are those of `M3_S1_C0_A0` with the levers of `FINAL` (`/ws/scratch/vislam_rt/cfg/FINAL.json`). The rows stay on at `vio_local_map_pos_std` 0.15 with the gate at the fold of §10.5 Change 3. The transform $\mathbf{T}_{mw}$ is on for SITL with the gate of §10.5 Change 6, as §12.7 Change 19 sets after the fourth ablation measured it harmless and the review kept it for the loop closure. Note, 2026-11-27 evening. This sentence first set the transform off for SITL, because the finalist had been measured without it. The rejection bound of §10.5 Change 6 stays at 5 m and measures the visual inertial map as it measures the NFR map. Note, 2026-11-27. §10.5 Change 8 selected the NFR mapper for SITL, which this change supersedes for SITL only, after the third ablation measured the bounded visual inertial mapper on one core.

#### Change 15. Documentation, `doc/LocalMapper.md`, `doc/VIO.md`, `context/vio_config_json.md`

`doc/LocalMapper.md` gains a section on the local inertial adjustment with the model of §11.5, the span bound and the start at the fold, and its configuration table the ten keys. `doc/VIO.md` §3.3.5 notes that SITL runs the visual inertial mapper with the rows on and the transform off. `context/vio_config_json.md` lists the ten keys with their SITL values.

### 11.7 Blast radius

| Symbol | Change | Callers and readers |
|---|---|---|
| `MapperBase::Initialise` | 10 | `LocalMapper`, `LocalMapperVI`, through `Controller::initialize` |
| `MapperBase::SelectKeyframesToCull` | 11 | `MapperBase::CullRedundantKeyframes`, both mappers, `map_cull_select.csv` |
| `MapperBase::IngestKeyframe`, `Keyframe::mGsActive` | 12 | `MapperBase::MapLocally`, both mappers, the keyframe publication of `SqrtKeypointVioEstimator` |
| `LocalMapperVI::OptimiseMap`, `AddKeyframeState`, `ApplyGravityScaleCorrection`, `PublishesPoses` | 13 | `MapperBase::MapLocally`, `MapperBase::CatchUpGravityScale`, the window's `GetLocalMapPoses` through `QueuePoseUpdates` |
| `Logger::AddMapViOpt` | 13 | `map_vi_opt.csv`, no analysis script reads `opt_pass` 2 rows |
| `VioConfig` | 10 to 14 | every configuration source, `vio_config.cpp` serialisation, the configurations of `test_vio` and `test_nfr` |

`NfrMapper` (`src/mapper.cpp`, `src/mapper_sim.cpp`) derives from `MapperBase` but never starts its thread nor culls, so Changes 10 to 12 do not reach it.

### 11.8 Implementation order and validation

1. §10 first, validated as §10.9 describes. The code of Changes 10 to 13 was applied on 2026-11-27 to a scratch copy of the working tree's `include/` and `src/` (`/ws/scratch/vislam_rt/plancheck`, before §10), and `mapper_base.cpp`, `local_mapper_vi.cpp`, `sqrt_keypoint_vio.cpp`, `vio_config.cpp` and `controller.cpp` passed `-fsyntax-only` with the flags of the standalone build, so the snippets are complete against today's interfaces.
2. Changes 10 to 12 in `MapperBase` with their keys, then Change 13, then Change 14 in every configuration source, then Change 15.
3. In the container, the toolchain of `../context/vislam_ablation_study.md` §27.1 item 1, a build of the standalone library with `BASALT_BUILD_TESTS`, and `test_vio`, `test_nfr` passing.
4. The replays of §11.3 with `/ws/scratch/vislam_rt/tools/run.py` on a build of the working tree, `basalt_slam` with the three driver edits of §27.1 item 2 applied to a scratch copy only, four bags with two repetitions, compared with `/ws/scratch/vislam_rt/tools/table.py` against `runs/s4`.
5. Acceptance. A mapper busy p95 below 100 ms on every bag with the mapper on one core, a largest batch of one keyframe, a map ATE within 0.2 m of `FINAL` on average (2.83 m), a window keyframe ATE within 0.2 m of `FINAL` (2.72 m), every frame delivered, and no `opt_pass` 2 row with a cost after the adjustment above its cost before.
6. The ROS replays of §10.9 item 4 on `t110`, `t113`, `t114` and `t118` with the SITL configuration, to confirm that the visual inertial mapper does not change the spiral bags' output against §10's NFR result by more than the 0.2 m spread of §25.

### 11.9 Deliberately not done

1. The window's scale anchor. A local map of 1 to 5 s cannot observe the window's take-off scale error on these flights (§11.4 item 4). The anchor belongs to the global level as an inertial only refinement of scale and gravity over a horizon that holds the take-off and the turns, and it is the next design question.
2. The double window with recovered NFR factors and the adaptive region, preserved in `/ws/scratch/ablation/abl8`. The cause of the factor conflict of §27.2 item 4 was not isolated, and it must be found before NFR factors carry the local map into the global map.
3. Good Graph's log determinant selection [8] in place of the observation count. The count was enough at 150 landmarks, and the selection would add a Cholesky update per candidate.
4. A device specific cost model. The budgets were measured on one Zen 5 core at about 5 GHz, and an edge device's core is slower, so the busy p95 of 81 ms must be measured on the device and the budget scaled until it holds, the method of Good Graph [8].
5. Loop closure and the global map. The local map's keyframes leave it after 3 s, and the global level must receive them, with their landmarks and the bag of words entries that `MatchLocal` no longer queries, before `RemoveKeyframeState` discards them.

### 11.10 Selected architectures of the third ablation

The third ablation bounded both mappers to one core at sensor rate on the half edge segments of the square bags and chose the visual inertial mapper of §11.4. Both are drawn from `../context/vislam_ablation_study.md` §27.3, where each cell is the mean over the four bags and then the worst bag. Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the bounded local inertial BA, `FINAL`, selected. The mapper drops the keyframes of the gravity and scale period and starts at the fold, matches each new keyframe against its five temporal neighbours only, keeps 3 s of map, and adjusts the newest 10 keyframes and the 150 landmarks with the most observations in 4 iterations that a queued keyframe aborts, the older keyframes of the map held fixed. Its poses reach the window as rows from the fold. It built a map of 2.83 m and 3.49 m of 4 DoF ATE and moved the window's keyframes to 2.72 m and 3.23 m, with a busy p95 of 81 ms and 86 ms and one keyframe per cycle. The output, 21.9 m and 31.3 m, is set by the window's take-off scale error and was the same for every mapper.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, LIBA MAPPER, every keyframe, ONE CORE
     ================================                         ==============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Drop the keyframes published before    |
| terms, baseline 0.2, synchronous       |                    | the fold. Apply the corrections that   |
| coarse jobs converged at 3 installs of |                    | follow.                                |
| at most 0.02, LM over 3 states stopped |                    |                                        |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The mapper and the gate of the rows    |                                        |
| start here.                            |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ keyframe           +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe. Detect 1,800 ORB  |
|                                        |                    | corners. Match the 5 temporal          |
|                                        |                    | neighbours only, no bag of words.      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull the oldest keyframes while the    |
                    |                                         | map spans more than 3 s.               |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Local inertial BA over the newest 10   |
                    |                                         | keyframes, the older 2 to 3 fixed, the |
                    |                                         | 150 landmarks with the most            |
                    |                                         | observations, 4 iterations, aborted    |
                    |                                         | when a keyframe is queued.             |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses.    |
| enter the window LM as relative pose   |                    |                                        |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. The window's own pose. No      |
| T_mw.                                  |
+----------------------------------------+
```

VIO with the bounded NFR mapper, `NFR_N_S3`, the fallback. The same matching and span bound make the NFR mapper real time on one core, decoupled from the window as in §6. It built a map of 3.16 m and 3.86 m with a busy p95 of 119 to 129 ms and 135 to 164 ms over its two runs, against 1,935 ms and 2,867 ms for the committed NFR mapper `REF`, whose bag of words matching was the cost.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, NFR MAPPER, every keyframe, ONE CORE
     ================================                         =============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Apply every gravity and scale          |
| terms, baseline 0.2, synchronous       |                    | correction of the window to the map.   |
| coarse jobs converged at 3 installs of |                    |                                        |
| at most 0.02, LM over 3 states stopped |                    |                                        |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ keyframe, packet   +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its packet.    |
|                                        |                    | Detect 1,800 ORB corners. Match the 5  |
|                                        |                    | temporal neighbours only, no bag of    |
|                                        |                    | words.                                 |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull the oldest keyframes while the    |
                    |                                         | map spans more than 3 s.               |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+                    +----------------------------------------+
| OUTPUT. The window's own pose. No rows |                    | Recover the NFR factors, bundle adjust |
| and no T_mw.                           |                    | every keyframe of the 3 s map. The map |
|                                        |                    | never acts on the window.              |
+----------------------------------------+                    +----------------------------------------+
```

## 12. Fourth ablation and the final architecture, map levels, edge devices and the take-off

Status, 2026-11-27. Experiments complete, plan awaiting review. Nothing in this section is implemented. The results are recorded in `../context/vislam_ablation_study.md` §28. §13 extends the architecture of §12.5 with the archive of the take-off keyframes.

### 12.1 Motivation

The review of §11 asked for seven things. The local mapper should hold every keyframe from the take-off until its own coarse scale and gravity optimisation is complete, then run one larger visual inertial adjustment over them before it feeds the window, and the NFR mapper should do the same with its keyframes' preintegrated samples. Both mappers should match against their ten most recent keyframes. The NFR mapper should keep an active window whose poses move and a longer constant window that anchors the scale, optionally with a scale and tilt correction of the active part. $\mathbf{T}_{mw}$ should stay, refitted only when the disagreement passes a threshold. The system will run on a Raspberry Pi 4B or 5 and a Jetson Orin Nano Super, so the size of the constant window must be chosen per device. Behind both mappers a global map should keep every keyframe that leaves the local map, so that a loop closure can later run the same machinery over the whole map, and the visualiser and the logs should show the active, constant and global levels apart.

### 12.2 Grounding

1. ORB-SLAM3 [5] initialises its inertial parameters by an inertial only maximum a posteriori estimate over the up to scale trajectory of a visual only BA of 2 s, refines it with full visual inertial BA, and refines scale and gravity again every 10 s until 75 s. Its inertial only step therefore runs on poses already smoothed by a visual adjustment and spaced at 4 Hz, and its paper reports a scale error of 5 % after 2 s converging to 1 % after 15 s.
2. A regression on regressors that carry noise is biased toward zero, the errors in variables or attenuation bias, so an inertial only fit that holds noisy poses fixed underestimates the scale unless the poses' noise enters its covariance or the poses are smoothed first.
3. OKVIS2 [2] keeps a real time graph of the last $\Delta T$ = 2 s, at least 12 states, and turns the observations of the keyframes that leave it into pose graph edges, which a loop closure turns back into landmarks and observations for an asynchronous optimisation of the whole graph. This is the pattern of the global level below.
4. Geekbench 6 single core scores put the Raspberry Pi 5 at 774 and the Raspberry Pi 4 at 340 (Raspberry Pi's average over one hundred runs) [9], the Jetson Orin Nano Super developer kit at about 780 to 810 (user submitted runs) [10], and the Ryzen 9 9950X of the measurements at 3,359 [11], ratios of 4.3, 10 and 4.2.

### 12.3 Design of the experiments

The harness is that of §11.3 with three additions (context §28.1). Longer segments to 20 s past the halfway point of the first edge include the first corner. `ABL_MAPPER_DILATE` emulates a core $k$ times slower by making the mapper thread sleep $(k - 1)$ times the time of each of its stages and of each optimisation iteration, with $k$ = 4.3 for the Pi 5 and the Orin Nano Super and $k$ = 10 for the Pi 4B. The logs carry each keyframe's level and the counts of each level per cycle. The scratch tree gained the mechanisms the review asked for, each behind a key.

| Experiment | Question | Configurations | Replays |
|---|---|---|---|
| 5 and 5b | take-off accumulation with a coarse fit for both mappers, the NFR active and constant windows with and without the scale and tilt correction, the $\mathbf{T}_{mw}$ gate, ten matching neighbours | 17 on the longer segments, desktop | 68 |
| 6 | the constant window's size for both mappers at three core speeds | 6 sizes, $k$ = 1, 4.3, 10 | 72 |
| 7 | the front end budget that makes the mapper real time on each device | 5 front end settings, $k$ = 1, 4.3, 10 | 60 |

### 12.4 Results

The tables are in context §28.3. Seven findings decide the architecture.

1. The take-off coarse fit is not reliable on these flights. With the poses' noise added to its covariance (context §28.2 item 2) it applied a scale of 0.82, 0.93, 1.06 and 0.57 in the visual inertial mapper and 0.94, 0.83, 0.98 and 0.64 in the NFR mapper against the 1.02, 0.93, 1.11 and 1.10 each bag needed, right on one bag of four, while reporting a standard deviation of 0.02 to 0.04. Its gate never passed and every start was forced at 30 s.
2. The large adjustment after the fit stalls the mapper, 4.6 to 7.1 s over about 100 keyframes with 300 landmarks and 3 iterations, and 53 to 64 s with 1,000 landmarks and 10 iterations, and the maps after it were worse, 11 to 22 m against 2.9 to 4.0 m.
3. The NFR mapper's active window with a constant window behind it neither saved time nor improved the map at equal length (396 against 205 ms, 3.56 against 3.37 m), and the scale and tilt correction of the active part changed nothing beyond 0.2 m.
4. A longer constant window worsens the map on the desktop, 3.19, 4.35 and 5.89 m at 3, 6 and 12 s for the visual inertial mapper, because constant keyframes keep the window's drift of the seconds before.
5. The $\mathbf{T}_{mw}$ gate at 0.5 m refits on 53 to 73 % of frames once the window drifts, with transforms of up to 9.6 m, and changes no map by more than 0.2 m.
6. On the edge devices the mapper's front end sets the budget. With 1,800 ORB corners and ten neighbours no mapper is real time at $k$ = 4.3. With 600 corners the visual inertial mapper is real time with ten neighbours at 0.3 s spacing on the Pi 5 and Orin Nano Super (busy p95 181 ms) and with five neighbours at 0.5 s spacing on the Pi 4B (281 ms), and its map is no worse than with 1,800 corners (2.80 against 3.19 m on the desktop). The NFR mapper keeps batches of 3 to 4 at $k$ = 4.3, since it takes every keyframe the window publishes.
7. The window diverges at the first corner of the square, 85 to 100 m of output RMS over the longer segments for every mapper, and its own cost of 24 to 28 ms on one desktop core would exceed the 54 ms frame period on the edge devices.

### 12.5 The final architecture, with the reason for each choice

The system has two estimation levels and a store, all fed by the window.

| Level | What it holds | What moves | Real time role | Evidence |
|---|---|---|---|---|
| Window `SqrtKeypointVioEstimator` | 7 keyframes and the newest frames | everything, every frame | the output pose | §6, §10 |
| Local map, active keyframes | the newest 10 keyframes of the local map, their states and the landmarks they observe, at most 150 | poses, velocities, biases, landmarks | refined map and rows into the window, every keyframe | §11.4, finding 6 |
| Local map, constant keyframes | the keyframes of the local map older than the active ones, within 3 s | nothing | observations that tie the active keyframes to the recent past | finding 4, §11.4 item 2 |
| Global map `GlobalMap` | every keyframe and landmark that has left the local map, with its last pose, its observations and its mapper's factors | nothing until a loop closure | none in real time, the full map for loop closure and later scale refinement | the review, OKVIS2 [2] |

1. The window is the estimator of §6 and §10, unchanged. Its divergence at the first corner and its budget on the edge devices are the next problems, and neither is a mapper question (§12.9).
2. The second level is `LocalMapperVI` with the bounded local inertial BA of §11.6. It met every device's budget with the front end of item 7 and built the better map on the desktop, while the NFR mapper is not real time on the Pi 4B and only borderline on the Pi 5. The NFR mapper stays the fallback through `local_mapper_type` and receives the same map levels and global map.
3. The local map spans 3 s with 10 active keyframes, which leaves 2 to 3 constant keyframes at 0.3 s spacing, on every device. The review proposed sizing the constant window to what each device affords. The data show that the constant window should be as short as the active window allows and that the history belongs to the global map, since every longer constant window worsened the map (finding 4). On the Pi 4B the 0.5 s spacing gives a 4 s span for the same 10 keyframes.
4. Every keyframe from the take-off enters the global map, not the local map. The review asked the local mapper to hold them until its own coarse optimisation completes. That optimisation was wrong on three bags of four (finding 1), and holding the map open stalled the mapper for seconds (finding 2). The window keeps the scale and gravity of its own coarse phase, the local mapper starts at the fold as in §11, and the take-off keyframes, which the local mapper never holds, reach the global map through §13.7 Change 22, which writes the window's poses of them in the folded world at the first keyframe after the fold, where a future scale refinement can use them (§12.9 item 2). Note, 2026-11-28. This sentence previously said that the take-off keyframes reach the global map as soon as they leave the local map, which the code of Changes 12 and 17 never did, since Change 12 drops them before they enter it (§12.10), and the fifth ablation (§13) measured and selected the archive instead.
5. Local matching uses the ten most recent keyframes on the desktop and the Pi 5 and Orin Nano Super, as the review asked, and five on the Pi 4B. With 600 corners ten neighbours cost 25 ms on the desktop and 26 ms of matching at $k$ = 4.3, which fit, and on the Pi 4B ten neighbours took 45 to 66 ms of matching and batches of 6, which do not.
6. The mapper detects 600 ORB corners per keyframe on every device. It is the single largest saving (finding 6), and the landmark budget of 150 makes the extra corners useless to the adjustment. A loop closure's bag of words will see a third of the descriptors per keyframe, which §12.9 item 4 records.
7. $\mathbf{T}_{mw}$ stays with the gate of §10.5 Change 6, refit above $\tau_\text{fit}$ = 0.5 m with release below $\frac{\tau_\text{fit}}{4}$ and rejection above $\tau_\text{rej}$ = 5 m, applied to the outputs only with raw keyframes to the mapper. It is harmless (finding 5), and it is the mechanism a loop closure needs to move the outputs to the corrected map, which is why it is kept although it gains nothing open loop. This supersedes §11.6 Change 14, which set it off for SITL.
8. The NFR mapper's active window, its scale and tilt correction and both mappers' coarse fit are not ported (findings 1 to 3). Their scratch code and the pose noise term that a fixed pose inertial fit needs are preserved for the global level (§12.9).

### 12.6 Mathematical model of the map levels

#### 12.6.1 Levels

At the end of each cycle the local map's keyframes $\mathcal{K}$ split into the active set $\mathcal{W}$ of §11.5.3, the newest $\min(N_\text{in}, |\mathcal{K}| - 2)$ keyframes, and the constant set $\mathcal{C} = \mathcal{K} \setminus \mathcal{W}$. A landmark $l$ is active when a keyframe of $\mathcal{W}$ observes it and constant otherwise. The global map $\mathcal{G}$ holds every keyframe culled from $\mathcal{K}$ with the pose it had when culled, and every landmark hosted by a culled keyframe with its world position at that moment,

$$
\mathbf{p}_l = \mathbf{T}_{w i_h} \mathbf{T}_{i c} \pi^{-1}(\mathbf{u}_l, d_l),
$$

where $h$ is the landmark's host keyframe, $\mathbf{T}_{i c}$ the camera's extrinsic calibration, $\mathbf{u}_l$ its stereographic direction, $d_l$ its inverse distance and $\pi^{-1}$ the homogeneous unprojection of `BundleAdjustmentBase::get_current_points`. A landmark rehosted after its host is culled stays in the local map and is written to $\mathcal{G}$ again when its new host leaves, so $\mathcal{G}$ holds its last position.

#### 12.6.2 Real time condition per device

A mapper is real time on a device of slowdown $k$ when its busy time per cycle, measured on the desktop core as $t_\text{busy}$, satisfies

$$
k \, t_\text{busy,p95} < \Delta t_\text{kf},
$$

with $\Delta t_\text{kf}$ the keyframe spacing after the scale has settled. With 600 corners and ten neighbours $t_\text{busy,p95}$ = 43 ms gives $4.3 \times 43 = 185$ ms below 300 ms, which the dilated replay confirmed at 181 ms, and $10 \times 43 = 430$ ms above 300 ms, which is why the Pi 4B needs the 0.5 s spacing and five neighbours ($10 \times 27 = 270$ ms, measured 281 ms).

### 12.7 Changes

The changes build on §10 and §11.6 Changes 10 to 15, which are implemented first.

#### Change 16. The matching window, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. `MapperBase::mpLocalMatchNeighbours` is the constant 5 (`mapper_base.h:129`), and the review and the device profiles need it set per configuration.

```cpp
// vio_config.h, after local_mapper_max_span_s
    // Temporal neighbours every new keyframe is matched against.
    int local_mapper_match_neighbours;

// vio_config.cpp
  local_mapper_match_neighbours = 5;
  ar(CEREAL_NVP(config.local_mapper_match_neighbours));

// mapper_base.cpp, constructor, after mpMaxThreads
    mpLocalMatchNeighbours = size_t(config.local_mapper_match_neighbours);
```

Backwards compatibility. The default 5 is the member's current value, so `MatchLocal` is unchanged for both mappers unless a configuration sets the key.

#### Change 17. The map levels and the global map, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`, `include/basalt/vi_estimator/local_mapper.h`, `src/vi_estimator/local_mapper.cpp`

Need. The levels must be known to the logger and the visualiser, and the keyframes that leave the local map must be kept for a loop closure.

Types and members, in `mapper_base.h` before `class MapperBase`, which also includes `<basalt/imu/preintegration.h>` and `<mutex>`.

```cpp
// A keyframe that left the local map, its last pose and epoch, and its
// observations by landmark.
struct GlobalKeyframe {
    Sophus::SE3d mTwi;
    int64_t mEpoch = 0;
    std::map<KeypointId, Eigen::Vector2d> mvObs;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// The keyframes and landmarks that left the local map, and the mapper
// specific factors between its keyframes, kept for a full map optimisation.
struct GlobalMap {
    Eigen::aligned_map<int64_t, GlobalKeyframe> mvKeyframes;
    Eigen::aligned_unordered_map<KeypointId, Eigen::Vector3d> mvPoints;
    Eigen::aligned_vector<RelPoseFactor> mvRelPoseFactors;
    Eigen::aligned_vector<RollPitchFactor> mvRollPitchFactors;
    Eigen::aligned_map<int64_t, IntegratedImuMeasurement<double>> mvImuMeas;
};
```

In `class MapperBase`.

```cpp
public:
    // Keyframes the next optimisation frees, every keyframe by default.
    virtual std::set<int64_t> ActiveKeyframeSet() const;
    // A copy of the global map, safe to call from any thread.
    GlobalMap GlobalMapSnapshot() const;

protected:
    // Writes a keyframe that leaves the local map, with the landmarks it
    // hosts, to the global map.
    void ArchiveKeyframe(int64_t t_ns);
    // Adds the mapper's own factors of a keyframe that leaves the map.
    virtual void ArchiveFactors(int64_t /*t_ns*/, GlobalMap& /*global*/) const {}

    GlobalMap mpGlobalMap;
    mutable std::mutex mpMtxGlobalMap;
```

In `mapper_base.cpp`.

```cpp
template <class Scalar_>
std::set<int64_t> MapperBase<Scalar_>::ActiveKeyframeSet() const {
    const std::vector<int64_t> vIds = KeyframeIds();
    return std::set<int64_t>(vIds.begin(), vIds.end());
}

template <class Scalar_>
GlobalMap MapperBase<Scalar_>::GlobalMapSnapshot() const {
    std::lock_guard<std::mutex> lock(mpMtxGlobalMap);
    return mpGlobalMap;
}

template <class Scalar_>
void MapperBase<Scalar_>::ArchiveKeyframe(int64_t t_ns) {
    GlobalKeyframe g;
    g.mTwi = KeyframePose(t_ns);
    g.mEpoch = mpMapGsEpoch;
    Eigen::aligned_unordered_map<KeypointId, Eigen::Vector3d> vPoints;
    for (const auto& [id, lm] : Ba().lmdb.getLandmarks()) {
        for (const auto& [tcid, uv] : lm.obs)
            if (tcid.frame_id == t_ns) g.mvObs[id] = uv;
        if (lm.host_kf_id.frame_id != t_ns) continue;
        const Sophus::SE3d T_w_c =
            g.mTwi * Ba().calib.T_i_c[lm.host_kf_id.cam_id];
        Eigen::Vector4d p = StereographicParam<double>::unproject(lm.direction);
        p[3] = lm.inv_dist;
        const Eigen::Vector4d pw = T_w_c.matrix() * p;
        vPoints[id] = pw.head<3>() / pw[3];
    }
    std::lock_guard<std::mutex> lock(mpMtxGlobalMap);
    mpGlobalMap.mvKeyframes[t_ns] = std::move(g);
    for (auto& [id, p] : vPoints) mpGlobalMap.mvPoints[id] = p;
    ArchiveFactors(t_ns, mpGlobalMap);
    mpLogger->AddMapKfPose(LatestKeyframeTNs(), t_ns,
                           mpGlobalMap.mvKeyframes.at(t_ns).mTwi, mpMapGsEpoch,
                           kMapGlobal);
}
```

`MapperBase::CullRedundantKeyframes` calls `ArchiveKeyframe(culled)` for every keyframe of `keyframesToCull` before its rehost loop (`// ─── Step 1 — rehost landmarks hosted by culled KF`), so the landmarks are archived with the culled host's pose before they move. The levels are logged in `MapLocally` right after `OptimiseMap`.

```cpp
        {
            const std::set<int64_t> active = ActiveKeyframeSet();
            for (const auto& [t, p] : KeyframePoses())
                mpLogger->AddMapKfPose(cycleTNs, t, p.getPose(), mpMapGsEpoch,
                                       active.count(t) ? kMapActive
                                                       : kMapConstant);
            const ObservedByFrameMap& seen = Ba().lmdb.GetObservedByFrame();
            std::set<KeypointId> lmActive;
            for (const int64_t t : active) {
                const auto it = seen.find(t);
                if (it != seen.end())
                    lmActive.insert(it->second.begin(), it->second.end());
            }
            size_t nGlobal = 0;
            {
                std::lock_guard<std::mutex> lock(mpMtxGlobalMap);
                nGlobal = mpGlobalMap.mvKeyframes.size();
            }
            mpLogger->AddMapLevels(
                cycleTNs, int(active.size()),
                int(NumKeyframes() - active.size()), int(nGlobal),
                int(lmActive.size()),
                int(Ba().lmdb.numLandmarks() - lmActive.size()));
        }
```

`LocalMapperVI` overrides `ActiveKeyframeSet` with the window of `LocalInertialBa` when the adjustment is selected, and `ArchiveFactors` with the inertial measurement that starts at the culled keyframe.

```cpp
std::set<int64_t> LocalMapperVI::ActiveKeyframeSet() const {
    if (!mpLocalInertialBa) return MapperBase<double>::ActiveKeyframeSet();
    std::set<int64_t> active;
    const int n = std::min<int>(int(frame_states.size()) - 2,
                                config.local_mapper_vi_inner_kfs);
    auto it = frame_states.rbegin();
    for (int k = 0; k < n; ++k, ++it) active.insert(it->first);
    return active;
}

void LocalMapperVI::ArchiveFactors(int64_t t_ns, GlobalMap& global) const {
    const auto it = mImuMeas.find(t_ns);
    if (it != mImuMeas.end()) global.mvImuMeas.emplace(t_ns, it->second);
}
```

`LocalMapper` overrides `ArchiveFactors` with its relative pose and roll pitch factors that involve the culled keyframe, which `RemoveKeyframeState` erases next.

```cpp
void LocalMapper::ArchiveFactors(int64_t t_ns, GlobalMap& global) const {
    for (const RelPoseFactor& f : rel_pose_factors)
        if (f.t_i_ns == t_ns || f.t_j_ns == t_ns)
            global.mvRelPoseFactors.push_back(f);
    for (const RollPitchFactor& f : roll_pitch_factors)
        if (f.t_ns == t_ns) global.mvRollPitchFactors.push_back(f);
}
```

A relative pose factor between two keyframes that both leave is archived twice, once with each, which a later consumer removes by its pair of timestamps.

Logger, `include/basalt/utils/logger.h` and `src/utils/logger.cpp`. The working tree has no record of the map's keyframe poses, which the scratch builds added in `abl5` for the analysis of §23 to §28, so this change adds it with the level, and the record of the level counts. `logger.h` includes `<sophus/se3.hpp>` for the pose argument.

```cpp
// logger.h, after PrintMapViScale
    void AddMapKfPose(int64_t tNs, int64_t kfTNs, const Sophus::SE3d& T,
                      int64_t epoch, int level = -1);
    void AddMapLevels(int64_t tNs, int activeKfs, int constantKfs,
                      int globalKfs, int activeLms, int constantLms);

// logger.cpp, in the constructor before Register("map_publish", ...)
    Register("map_kf_pose", "[Local Mapper][kf-pose]",
             {{"t_ns", "ns"}, {"kf_t_ns", "ns"}, {"p_0", "f"}, {"p_1", "f"},
              {"p_2", "f"}, {"q_0", "f"}, {"q_1", "f"}, {"q_2", "f"},
              {"q_3", "f"}, {"epoch", "count"}, {"level", "count"}});
    Register("map_levels", "[Local Mapper][levels]",
             {{"t_ns", "ns"}, {"active_kfs", "count"}, {"constant_kfs", "count"},
              {"global_kfs", "count"}, {"active_lms", "count"},
              {"constant_lms", "count"}});

// logger.cpp, before Logger::AddMapPublish
void Logger::AddMapLevels(int64_t tNs, int activeKfs, int constantKfs,
                          int globalKfs, int activeLms, int constantLms) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("map_levels");
    s.add_int("t_ns", tNs);
    s.add("active_kfs", double(activeKfs));
    s.add("constant_kfs", double(constantKfs));
    s.add("global_kfs", double(globalKfs));
    s.add("active_lms", double(activeLms));
    s.add("constant_lms", double(constantLms));
    s.CommitRow();
}

void Logger::AddMapKfPose(int64_t tNs, int64_t kfTNs, const Sophus::SE3d& T,
                          int64_t epoch, int level) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("map_kf_pose");
    s.add_int("t_ns", tNs);
    s.add_int("kf_t_ns", kfTNs);
    const Eigen::Vector3d p = T.translation();
    const Eigen::Quaterniond q = T.unit_quaternion();
    s.add("p_0", p.x());
    s.add("p_1", p.y());
    s.add("p_2", p.z());
    s.add("q_0", q.x());
    s.add("q_1", q.y());
    s.add("q_2", q.z());
    s.add("q_3", q.w());
    s.add("epoch", double(epoch));
    s.add("level", double(level));
    s.CommitRow();
}
``` The level constants, in `include/basalt/visualisation/utils.h` beside the colours of Change 18, are `enum MapLevel : int { kMapGlobal = 0, kMapConstant = 1, kMapActive = 2 };`.

Backwards compatibility. Culling, optimisation and the map's contents are unchanged. The global map grows by one keyframe of a few hundred observations per culled keyframe, about 250 bytes per observation and 30 bytes per point, so a 10 minute flight at 3 culled keyframes per second adds about 1,800 keyframes and a few tens of megabytes, which a later change can bound by writing it to disk. The `level` column defaults to $-1$ for callers that do not pass it.

#### Change 18. Visualisation of the levels, `include/basalt/visualisation/utils.h`, `src/vi_estimator/mapper_base.cpp`, `src/visualisation/visualiser.cpp`

Need. The visualiser draws every local map keyframe and point in one colour (`visualiser.cpp:334` to `345`, `local_map_point_color` and `local_map_kf_color`), and the review asked for the whole map with the levels apart.

`utils.h`. The two local map colours are replaced, since the request changes what they mean.

```cpp
const uint8_t map_active_kf_color[3]{255, 191, 0};       // amber
const uint8_t map_active_point_color[3]{255, 128, 0};    // orange
const uint8_t map_constant_kf_color[3]{0, 128, 255};     // azure
const uint8_t map_constant_point_color[3]{0, 90, 200};   // blue
const uint8_t map_global_kf_color[3]{140, 140, 140};     // grey
const uint8_t map_global_point_color[3]{185, 185, 185};  // light grey

struct LocalMapperVisualizationData {
    typedef std::shared_ptr<LocalMapperVisualizationData> Ptr;
    int64_t t_ns;
    // Every keyframe and landmark of the local map, as before.
    Eigen::aligned_vector<Sophus::SE3d> keyframes;
    Eigen::aligned_vector<Eigen::Vector3d> points;
    std::vector<int> point_ids;
    // The same split by level, and the global map.
    Eigen::aligned_vector<Sophus::SE3d> active_keyframes, constant_keyframes,
        global_keyframes;
    Eigen::aligned_vector<Eigen::Vector3d> active_points, constant_points,
        global_points;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
```

`MapperBase::MapLocally`, in the block that fills `vis_data` when `out_vis_queue` is set, after the existing keyframes and points.

```cpp
            const std::set<int64_t> active = ActiveKeyframeSet();
            for (const int64_t t : KeyframeIds())
                (active.count(t) ? vis_data->active_keyframes
                                 : vis_data->constant_keyframes)
                    .emplace_back(KeyframePose(t));
            const ObservedByFrameMap& seen = Ba().lmdb.GetObservedByFrame();
            std::set<KeypointId> lmActive;
            for (const int64_t t : active) {
                const auto it = seen.find(t);
                if (it != seen.end())
                    lmActive.insert(it->second.begin(), it->second.end());
            }
            for (const auto& [id, lm] : Ba().lmdb.getLandmarks()) {
                const Sophus::SE3d T_w_c =
                    KeyframePose(lm.host_kf_id.frame_id) *
                    Ba().calib.T_i_c[lm.host_kf_id.cam_id];
                Eigen::Vector4d p =
                    StereographicParam<double>::unproject(lm.direction);
                p[3] = lm.inv_dist;
                const Eigen::Vector4d pw = T_w_c.matrix() * p;
                (lmActive.count(id) ? vis_data->active_points
                                    : vis_data->constant_points)
                    .emplace_back(pw.head<3>() / pw[3]);
            }
            {
                std::lock_guard<std::mutex> lock(mpMtxGlobalMap);
                for (const auto& [t, g] : mpGlobalMap.mvKeyframes)
                    vis_data->global_keyframes.push_back(g.mTwi);
                for (const auto& [id, p] : mpGlobalMap.mvPoints)
                    vis_data->global_points.push_back(p);
            }
```

`SlamVisualiser::DrawScene`, replacing section 4.

```cpp
    // ── 4. Map levels: global grey, constant blue, active orange ───────
    if (lm) {
        auto drawKfs = [&](const Eigen::aligned_vector<Sophus::SE3d>& vKfs,
                           const uint8_t* color) {
            for (const auto& kf : vKfs)
                for (size_t i = 0; i < mpCalib.T_i_c.size(); i++)
                    render_camera((kf * mpCalib.T_i_c[i]).matrix(), 2.0f,
                                  color, 0.1f);
        };
        if (*mpShowLocalMapPoints) {
            glPointSize(1);
            glColor3ubv(map_global_point_color);
            pangolin::glDrawPoints(lm->global_points);
            glPointSize(2);
            glColor3ubv(map_constant_point_color);
            pangolin::glDrawPoints(lm->constant_points);
            glColor3ubv(map_active_point_color);
            pangolin::glDrawPoints(lm->active_points);
        }
        if (*mpShowLocalMapKfs) {
            drawKfs(lm->global_keyframes, map_global_kf_color);
            drawKfs(lm->constant_keyframes, map_constant_kf_color);
            drawKfs(lm->active_keyframes, map_active_kf_color);
        }
    }
```

The global level is drawn first and smallest so that the local levels stay on top. Backwards compatibility. `keyframes` and `points` keep their contents, so the statistics panel (`visualiser.cpp:501` to `503`) is unchanged, and the snapshot is assembled only when `out_vis_queue` is set, so a run without the GUI pays nothing. The copy of the global map grows with the flight, and a later change can send only its additions.

#### Change 19. The $\mathbf{T}_{mw}$ gate on SITL, `data/sitl_config_vo.json`

Need. Item 7 of §12.5. §10.5 Change 6 implements the gate and §10.5 Change 8 its SITL thresholds. §11.6 Change 14 set `vio_global_map_drift_pos_std` 0 for SITL, which this change replaces with the measured configuration of `E5_VI_TMW`.

| Key | SITL |
|---|---|
| `vio_global_map_drift_pos_std`, `vio_global_map_drift_rot_std_deg` | 0.15, 0.11 |
| `vio_global_map_drift_refit_m`, `vio_global_map_drift_reject_m` | 0.5, 5.0 |

Backwards compatibility. SITL only. The transform reaches the outputs only, since §10.5 Change 4 publishes the window's own poses to the mapper.

#### Change 20. Device profiles, `data/sitl_config_vo.json`, new `data/sitl_config_vo_pi5.json` and `data/sitl_config_vo_pi4.json`

Need. Item 3, 5 and 6 of §12.5. The desktop and the Orin Nano Super share one profile, since their measured budgets are equal within the factor of 4.2 to 4.3.

| Key | Desktop, `sitl_config_vo.json` | Pi 5 and Orin Nano Super, `sitl_config_vo_pi5.json` | Pi 4B, `sitl_config_vo_pi4.json` |
|---|---|---|---|
| `mapper_detection_num_points` | 600 | 600 | 600 |
| `local_mapper_match_neighbours` | 10 | 10 | 5 |
| `local_mapper_vi_kf_min_interval_s` | 0.3 | 0.3 | 0.5 |
| `local_mapper_max_span_s` | 3.0 | 3.0 | 4.0 |
| `local_mapper_vi_inner_kfs` | 10 | 10 | 10 |
| `local_mapper_vi_max_landmarks` | 150 | 150 | 150 |
| `local_mapper_max_threads` | 1 | 1 | 1 |
| measured busy p95, worst bag (ms) | 44 | 192 | 289 |
| keyframe spacing (ms) | 300 | 300 | 500 |

The two new files are copies of `sitl_config_vo.json` with the rows of their column, so the profiles differ in these keys only. Backwards compatibility. New files, and `sitl_config_vo.json` changes only in `mapper_detection_num_points` (1,800 to 600) and `local_mapper_match_neighbours`. The window's budget on the devices is not covered by these profiles (§12.9 item 1).

#### Change 21. Documentation, `doc/LocalMapper.md`, `doc/VIO.md`, `context/vio_config_json.md`

`doc/LocalMapper.md` gains a section on the three map levels, the global map and its contents, and the device profiles with the real time condition of §12.6.2. `doc/VIO.md` notes that $\mathbf{T}_{mw}$ is on for SITL with the gate. `context/vio_config_json.md` lists `local_mapper_match_neighbours` and the two new configuration files.

### 12.8 Blast radius and validation

| Symbol | Change | Callers and readers |
|---|---|---|
| `MapperBase::mpLocalMatchNeighbours` | 16 | `MapperBase::MatchLocal`, both mappers |
| `MapperBase::CullRedundantKeyframes`, `ArchiveKeyframe`, `ActiveKeyframeSet`, `GlobalMapSnapshot` | 17 | both mappers, `MapLocally`, the visualiser |
| `Logger::AddMapKfPose`, `AddMapLevels` | 17 | `map_kf_pose.csv`, `map_levels.csv`, `/ws/scratch/ablation/compare2.py`, which reads `map_kf_pose.csv` by column name |
| `LocalMapperVisualizationData`, `SlamVisualiser::DrawScene` | 18 | `MapperBase::MapLocally`, `src/basalt_slam.cpp`, the ROS node's visualiser thread |
| SITL configuration | 19, 20 | the replays and flights that load it |

Validation follows §11.8, with three additions. The code of Changes 16 to 18 was applied on 2026-11-27 to the scratch copy of §11.8 item 1, and `mapper_base.cpp`, `logger.cpp`, `local_mapper_vi.cpp`, `local_mapper.cpp`, `nfr_mapper.cpp`, `controller.cpp` and `visualiser.cpp` passed `-fsyntax-only`, which found the two needs written into Change 17, the `Sophus` include of `logger.h` and the pose record the working tree lacks. The replays of `/ws/scratch/vislam_rt/tools/run.py` at `ABL_MAPPER_DILATE` 1, 4.3 and 10 with each profile must reproduce context §28.3's Experiment 7 rows within 0.2 m of map ATE and keep the largest batch at one keyframe. `map_levels.csv` must show 10 active keyframes once the map holds 12, and `global_kfs` growing by the culled keyframes. A run of `basalt_slam --show-gui 1` on a EuRoC folder converted by `/ws/scratch/vislam_rt/tools/bag2euroc.py` must show the three colours, which needs a display and cannot run in the container.

### 12.9 Deliberately not done

1. The window on the edge devices and in the turn. The window was not dilated, and its 24 to 28 ms on one desktop core would be about 105 to 120 ms on the Pi 5 against a 54 ms frame period, so a replay on the device, a lower frame rate or the window's TBB threads on the device's other cores must be measured first. Its divergence at the first corner of the square, at 14 m/s, is the largest error in every long replay.
2. Scale refinement over the global map. The take-off coarse fit of the review was implemented in the scratch tree (`include/basalt/vi_estimator/coarse_inertial.h`, `local_mapper_vi_init`, `local_mapper_nfr_init`) and was wrong on three bags of four. Before it returns, at the global level and on its keyframes, it needs the poses' noise in its covariance (`local_mapper_init_pose_std` 0.02 m and `local_mapper_init_rot_std_deg` 0.2, without which it failed outright), poses smoothed by a visual inertial adjustment as ORB-SLAM3 does [5], a test of the trajectory's acceleration rather than of the scale's variance alone, and an adjustment bounded in time, since the unbounded one stalled the mapper for up to 64 s.
3. The NFR mapper's active and constant windows and the scale and tilt correction of its active part, preserved in the scratch `NfrMapper::ActiveKeyframes` and `CorrectActiveScaleTilt`. They saved no time because the active keyframes' landmarks bring all their observations, so a future version must also bound those landmarks, as the visual inertial mapper's budget does.
4. Loop closure. The global map of Change 17 holds what it needs, keyframes, observations, points and each mapper's factors, but the bag of words query of `MatchLocal` is off on SITL (§11.6 Change 14), and 600 corners give it a third of the descriptors of 1,800, which the loop closure's recall must be measured against.
5. A bound on the global map's memory and on its copy to the visualiser.

### 12.10 Selected architectures of the fourth ablation

The fourth ablation added the map levels and the global map, the $\mathbf{T}_{mw}$ gate and the device profiles, and chose the architecture of §12.5. Both mappers are drawn with the levels of Change 17, whose colours are those of Change 18. The cells are from `../context/vislam_ablation_study.md` §28.3, the mean over the four bags and then the worst bag. Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the bounded local inertial BA and the global map, `E7_VI_P600` with the gate of `E5_VI_TMW`, selected. The window publishes its own poses, and its outputs carry $\mathbf{T}_{mw}$ fitted to the mapper's poses through the gate. The mapper is that of `FINAL` with 600 ORB corners and its ten newest keyframes as matching neighbours. Its 10 active keyframes are solved, the 2 to 3 older keyframes of its 3 s map are constant, and every keyframe it culls enters the global map with its points, observations and factors. On the desktop it built a map of 2.80 m and 4.38 m with a busy p95 of 43 ms and 44 ms, and at the Pi 5 and Orin Nano Super's slowdown of 4.3 a map of 3.32 m and 4.58 m with 181 ms and 192 ms against the 300 ms spacing. The Pi 4B profile, `E7_VI_N5P600I05` with five neighbours, 0.5 s spacing and a 4 s span, kept 281 ms and 289 ms against 500 ms at a slowdown of 10. On the long segments the gate refitted on 73 % of frames and changed the map by 0.2 m at most (3.98 m without it, 4.16 m with it).

The chart draws the code of §12.7, in which the visual inertial mapper drops every keyframe published before the fold in `MapperBase::IngestKeyframe` (Change 12) and Change 17 archives only the keyframes that `CullRedundantKeyframes` removes, so its take-off keyframes reach neither level, while the NFR mapper, which follows the window from the release, archives them once they are culled. The fifth ablation compared holding those keyframes in the local map, with and without adjustment and with a blended scale, against archiving the window's poses of them at the fold, and §13.7 Change 22 adds the archive, which §13.10 draws. Note, 2026-11-28. This paragraph previously left the gap open with two candidate remedies for the review, archiving the dropped keyframes in `IngestKeyframe` or starting the mapper at the release and holding its adjustment until the fold, and §13.5 selected the first after measuring both.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, LIBA MAPPER, every keyframe, ONE CORE
     ================================                         ==============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ take-off keyframes +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Drop every keyframe published before   |
| terms, baseline 0.2, synchronous       |                    | the fold. As planned, the take-off     |
| coarse jobs converged at 3 installs of |                    | keyframes reach neither the local nor  |
| at most 0.02, LM over 3 states stopped |                    | the global map.                        |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The mapper and the gate of the rows    |                                        |
| start here.                            |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe. Detect 600 ORB    |
| Publish the window's own pose,         |                    | corners. Match the 10 newest keyframes |
| untouched by T_mw.                     |                    | (5 on the Pi 4B).                      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s (4 s on the Pi 4B). Each |
                    |                                         | culled keyframe, its points,           |
                    |                                         | observations and factors go to the     |
                    |                                         | GLOBAL MAP (level 0, grey), optimised  |
                    |                                         | only at a future loop closure.         |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), the newest 10 |
                    |                                         | keyframes and at most 150 landmarks,   |
                    |                                         | solved by the local inertial BA, 4     |
                    |                                         | iterations, aborted on a queued        |
                    |                                         | keyframe.                              |
                    |                                         | CONSTANT (level 1, azure), the 2 to 3  |
                    |                                         | older keyframes of the 3 s map, fixed. |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

VIO with the NFR mapper and the global map, the fallback of §12.5 item 2. The NFR mapper of `E6_NFR_S3` keeps every keyframe of its 3 s map active, so it has no constant level, and archives its culled keyframes with their NFR factors to the global map. With 1,800 corners and ten neighbours it built a map of 2.83 m and 3.36 m with a busy p95 of 198 ms and 253 ms on the desktop, and 4,900 ms and 5,560 ms at a slowdown of 4.3. With 600 corners and five neighbours, `E7_NFR_N5P600`, its busy p95 fell to 55 ms and 67 ms on the desktop and 264 ms and 301 ms at 4.3, with batches of 3 to 4 keyframes since it takes every keyframe the window publishes, and 2,495 ms at 10. It is therefore real time on the desktop only. The chart draws it with the 600 corners and ten neighbours of §12.5 items 5 and 6, a combination that was not replayed.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, NFR MAPPER, every keyframe, ONE CORE
     ================================                         =============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Apply every gravity and scale          |
| terms, baseline 0.2, synchronous       |                    | correction of the window to the map.   |
| coarse jobs converged at 3 installs of |                    |                                        |
| at most 0.02, LM over 3 states stopped |                    |                                        |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe, pack +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its packet.    |
| Publish the window's own pose and      |                    | Detect 600 ORB corners. Match the 10   |
| packet.                                |                    | newest keyframes.                      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s. Each culled keyframe,   |
                    |                                         | its points, observations and NFR       |
                    |                                         | factors go to the GLOBAL MAP (level 0, |
                    |                                         | grey).                                 |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), every         |
                    |                                         | keyframe of the 3 s map, bundle        |
                    |                                         | adjusted with the recovered NFR        |
                    |                                         | factors. No constant level.            |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

## 13. Fifth ablation and the final architecture, the take-off keyframes of the local mapper

Status, 2026-11-28. Experiments complete, plan awaiting review. Nothing in this section is implemented. The results are recorded in `../context/vislam_ablation_study.md` §29, and the experiment identifiers are decoded in its Appendix A.4 (Experiment 8). §14 supersedes the selection of §13.5 item 4 and §13.10 for SITL, since on a 3 s active window the take-off keyframes no longer harm the map and the blended scale of §13.6.2 is the best handling of them. Note, 2026-11-28. This status line named §13.10 as the selected architecture before the sixth ablation.

### 13.1 Motivation

The visual inertial mapper of §11 and §12 starts at the fold, so it never sees a keyframe of the take-off, and §12.10 found that with the code of §12.7 those keyframes reach neither the local nor the global map, against §12.5 item 4. The review asked why the keyframes were dropped, whether holding them in the local inertial BA hurts, and whether either of two alternatives keeps them without harm. The first collects every keyframe from the release without adjusting it and starts the adjustment at the fold. The second adjusts from the release without feeding the window, and drives the map's scale by combining the map's own scale with the window's corrections.

### 13.2 Why the keyframes were dropped

The drop was inherited and never measured on the square bags (context §29.2 item 1). The second ablation compared the two starts in clean pairs and found them equivalent within the spread, the start at the fold slightly better (§25.2 item 2 of the context). The third ablation built every visual inertial candidate from the configuration `M3_S1_C0_A0`, which starts at the fold, and Change 12 justified the start afterwards by that equivalence and by the 3 s span. The NFR mapper of the third and fourth ablations followed from the release throughout, so only the visual inertial mapper dropped the take-off keyframes, and Experiment 5's accumulation variants held them only together with a coarse fit and a large adjustment that failed for reasons of their own (§12.4 findings 1 and 2).

### 13.3 Design of the experiment

Experiment 8 runs the selected mapper of §12, `E7_VI_P600`, and the NFR mapper of Experiment 7 with ten neighbours, on the half edge segments of the four square bags, two repetitions at $k$ = 1 and one at $k$ = 4.3, 120 replays on the scratch tree rebuilt for Ubuntu 22.04 (context §29.1 item 1). Every variant opens its rows at the fold, so the window is identical across variants up to the fold. Each identifier differs from `E8_VI_DROP` in the one change named, and Appendix A.4 of the context lists every setting.

| ID | Question | Change from `E8_VI_DROP` |
|---|---|---|
| `E8_VI_DROP` | the selected mapper of §12 | none, keyframes before the fold are dropped |
| `E8_VI_FOL` | does the local inertial BA of the take-off keyframes hurt | the map starts at the release and follows every correction |
| `E8_VI_HOLD`, `E8_VI_HOLDALL` | the first alternative | the map starts at the release, no adjustment before the fold, culling on or held |
| `E8_VI_FUSE05`, `E8_VI_FUSE1`, `E8_VI_OWN` | the second alternative | the map starts at the release and adjusts, its scale blended with the window's at the weight $w$ = 0.5, 1 or 0 of §13.6 |
| `E8_VI_DROPARCH` | the remedy of the gap of §12.10 | the dropped keyframes' window poses are written to the global map at the fold |
| `E8_NFR_REL`, `E8_NFR_DROP` | the same question for the NFR mapper | the NFR mapper from the release, or from the fold |

### 13.4 Results

The full table is context §29.3. Each cell is the mean over the four bags of each bag's median and then the worst bag, at $k$ = 1 unless stated. The map ATE after the fold is taken over the keyframes every variant holds and the take-off ATE over the keyframes published before the fold, each aligned on its own (context §29.1 item 2).

| ID | Map ATE after the fold (m) | Take-off ATE (m) | Map drift (%) | Busy p95 (ms) | Largest batch at $k$ = 4.3 |
|---|---|---|---|---|---|
| `E8_VI_DROP` | 2.83 / 4.21 | – | 6.89 / 9.56 | 45 / 47 | 1 / 1 |
| `E8_VI_DROPARCH` | 2.87 / 4.32 | 0.42 / 0.86 | 6.90 / 9.62 | 44 / 46 | 1 / 1 |
| `E8_VI_FOL` | 3.43 / 6.51 | 0.97 / 1.87 | 7.46 / 13.00 | 60 / 86 | 8 / 17 |
| `E8_VI_HOLD` | 3.54 / 6.54 | 0.42 / 0.86 | 7.24 / 12.54 | 62 / 85 | 8 / 17 |
| `E8_VI_HOLDALL` | 3.53 / 6.54 | 0.42 / 0.86 | 7.20 / 12.55 | 59 / 76 | 9 / 20 |
| `E8_VI_OWN` | 2.98 / 4.58 | 0.69 / 1.50 | 6.48 / 8.97 | 59 / 79 | 7 / 15 |
| `E8_VI_FUSE05` | 3.63 / 7.20 | 0.44 / 0.95 | 8.33 / 15.78 | 58 / 83 | 8 / 16 |
| `E8_VI_FUSE1` | 3.71 / 7.54 | 0.45 / 1.00 | 8.49 / 16.58 | 60 / 83 | 8 / 20 |
| `E8_NFR_DROP` | 2.96 / 3.62 | – | 7.19 / 8.31 | 70 / 79 | 8 / 11 |
| `E8_NFR_REL` | 3.01 / 4.19 | 0.43 / 0.75 | 7.33 / 8.46 | 71 / 80 | 12 / 17 |

### 13.5 Decision, with the reason for each choice

1. The local inertial BA must not hold the take-off keyframes. Holding them made the map after the fold 0.6 m worse on average and 2.3 m worse on `t107`, made the take-off keyframes themselves worse than the window's own poses (0.97 against 0.42 m), and cost 15 ms of busy p95 on the desktop and the real time budget of the Pi 5 and Orin Nano Super, where the batches reached 17 keyframes. The take-off keyframes arrive at the window's rate, about one per 0.16 s, because the keyframe spacing applies only once the scale has settled.
2. The first alternative, collecting without adjusting until the fold, is rejected. It kept the take-off keyframes at the window's accuracy but left the map after the fold as poor as adjusting them (3.53 to 3.54 m) and the batches at $k$ = 4.3 as large (17 to 20), so the harm comes from the take-off structure the map still holds at the fold, built in a world the window rescales by a factor of 1.1 to 2.6 before the fold, and from the front end's work on every take-off keyframe, not from the adjustment (context §29.4 item 2).
3. The second alternative, blending the scale, is rejected. The weights 0.5 and 1 were worse than following (3.63 and 3.71 m against 3.43 m). The weight 0, which keeps the map's own scale and takes only the window's rotation, was the best map that holds the take-off keyframes and the lowest drift of the experiment, which shows that the window's coarse scale corrections are what damage the take-off structure, but it remained 0.15 m worse than dropping, its take-off keyframes worse than the window's (0.69 m), and its batches at $k$ = 4.3 up to 15 (context §29.4 item 3).
4. The visual inertial mapper keeps starting at the fold, and the window's poses of the keyframes it drops are written to the global map at the fold, Change 22. `E8_VI_DROPARCH` equals dropping after the fold within the 0.2 m spread of replays with rows, keeps its cost and its single keyframe batches on every device, and adds the 46 to 66 take-off keyframes to the global map at 0.42 m, the most accurate take-off poses measured. This corrects §12.5 item 4, which stated the outcome without a mechanism that produced it.
5. The NFR mapper keeps following from the release. Its two starts gave equal maps after the fold (3.01 and 2.96 m), and following already sends its take-off keyframes to the global map through its culling, at 0.43 m.
6. Every other choice of §12.5 stands, and §13.10 states the complete architecture.

### 13.6 Mathematical model

#### 13.6.1 The archive of the take-off keyframes

The correction log holds, for every epoch $e$, the similarity $\mathbf{S}_e = (\mathbf{Q}_e, s_e)$ that carries the window's world of epoch 0 to that of epoch $e$, and `GravityScaleCorrectionLog::Between` returns the similarity from epoch $a$ to epoch $b$,

$$\mathbf{S}_{a \to b} = (\mathbf{Q}_b \mathbf{Q}_a^{-1}, \frac{s_b}{s_a}).$$

`Entry::Apply` acts on a pose $\mathbf{T} = (\mathbf{R}, \mathbf{t})$ as

$$\mathbf{S} \cdot \mathbf{T} = (\mathbf{Q} \mathbf{R}, s \, \mathbf{Q} \mathbf{t}).$$

A keyframe $j$ published before the fold carries the window's pose $\mathbf{T}_j$ at the epoch $e_j$ of its publication. At the first keyframe after the fold, whose latest epoch $L$ no later correction changes, the global map receives

$$\mathbf{T}^\mathcal{G}_j = \mathbf{S}_{e_j \to L} \cdot \mathbf{T}_j,$$

which is the pose the window itself would give the keyframe in its folded world, so the take-off keyframes and the keyframes the local map later culls share one world.

#### 13.6.2 The scale blend that was rejected

The second alternative applied, at each correction of log scale step $\Delta$, the step $\delta = w (\Delta - g)$ to a map whose log scale over the window's was $g$. Its derivation is context §29.2 item 2, and it is recorded here so that the rejected design is not proposed again without its measurement.

### 13.7 Changes

The changes build on §10, §11.6 and §12.7, which are implemented first.

#### Change 22. The archive of the take-off keyframes, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. Item 4 of §13.5. With `local_mapper_start_after_fold`, Change 12 returns from `MapperBase::IngestKeyframe` for every keyframe published during the gravity and scale period, and Change 17 archives only the keyframes that `CullRedundantKeyframes` removes, so the take-off keyframes reach no level. This change keeps the window's pose and epoch of each dropped keyframe and writes them to the global map, carried by §13.6.1, when the first keyframe after the fold arrives.

Configuration key, in `vio_config.h` after `local_mapper_match_neighbours`, with its default in `vio_config.cpp` and one serialisation line.

```cpp
    // Whether the keyframes dropped before the fold enter the global map
    // with the estimator's pose once the fold is reached.
    bool local_mapper_archive_takeoff;
```

```cpp
  local_mapper_archive_takeoff = false;
  ar(CEREAL_NVP(config.local_mapper_archive_takeoff));
```

In `class MapperBase`, beside `ArchiveKeyframe` of Change 17.

```cpp
    // Writes the keyframes held back before the fold to the global map, each
    // carried to the latest correction epoch.
    void ArchiveTakeoffKeyframes(int64_t tNs);
    // The estimator's pose and correction epoch of every keyframe published
    // before the fold, while the map does not hold them.
    std::map<int64_t, std::pair<Sophus::SE3d, int64_t>> mvpTakeoffKfs;
```

In `MapperBase::IngestKeyframe`, the line of Change 12 is replaced.

```cpp
    if (config.local_mapper_start_after_fold && kf->mGsActive) {
        if (config.local_mapper_archive_takeoff)
            mvpTakeoffKfs[t_ns] = {kf->pose.getPose(), kf->mGsEpoch};
        return;
    }
    if (!mvpTakeoffKfs.empty()) ArchiveTakeoffKeyframes(t_ns);
```

In `src/vi_estimator/mapper_base.cpp`, before `MapperBase::ArchiveKeyframe`.

```cpp
template <class Scalar_>
void MapperBase<Scalar_>::ArchiveTakeoffKeyframes(int64_t tNs) {
    const int64_t latest = mpGsLog ? mpGsLog->LatestEpoch() : mpMapGsEpoch;
    std::lock_guard<std::mutex> lock(mpMtxGlobalMap);
    for (const auto& [t, poseEpoch] : mvpTakeoffKfs) {
        GlobalKeyframe g;
        g.mTwi = mpGsLog ? mpGsLog->Between(poseEpoch.second, latest)
                               .Apply(poseEpoch.first)
                         : poseEpoch.first;
        g.mEpoch = latest;
        mpLogger->AddMapKfPose(tNs, t, g.mTwi, latest, kMapGlobal);
        mpGlobalMap.mvKeyframes[t] = std::move(g);
    }
    mvpTakeoffKfs.clear();
}
```

The archived keyframe has no observations and no points, since the mapper's detection never runs on a dropped keyframe, and its inertial samples are not archived (§13.9). Backwards compatibility. With the key false the replaced line behaves exactly as Change 12's, and with `local_mapper_start_after_fold` false the new branch is never reached. The NFR mapper follows from the release in every configuration and never fills `mvpTakeoffKfs`. `GlobalMapSnapshot` and the visualiser of Change 18 already draw every keyframe of `mvKeyframes`, so the take-off keyframes appear in grey with no change there.

#### Change 23. Configuration, every source of §10.5 Change 8, and the profiles of Change 20

`local_mapper_archive_takeoff` false in every configuration source, since a missing key is fatal (`../context/vio_config_json.md`), the three SITL profiles included, since §14.7 Change 28 starts the visual inertial mapper at the release so that it drops no keyframe. Backwards compatibility. No configuration changes behaviour, and the archive stays available to any configuration that starts at the fold. Note, 2026-11-28. This change previously set the key true in `data/sitl_config_vo.json`, `data/sitl_config_vo_pi5.json` and `data/sitl_config_vo_pi4.json`, which the sixth ablation superseded.

#### Change 24. Documentation, `doc/LocalMapper.md`, `context/vio_config_json.md`

The section on the map levels of Change 21 gains the archive of the take-off keyframes with the carry of §13.6.1, and `context/vio_config_json.md` lists the key.

#### Corrections to §12

§12.5 item 4 and the gap paragraph of §12.10 are corrected in place to name Change 22 as the mechanism that sends the take-off keyframes to the global map.

### 13.8 Blast radius and validation

| Symbol | Change | Callers and readers |
|---|---|---|
| `MapperBase::IngestKeyframe` | 22 | `MapperBase::MapLocally`, both mappers |
| `MapperBase::mpGlobalMap`, `GlobalMapSnapshot` | 22 | the visualiser of Change 18, a future loop closure |
| `map_kf_pose.csv` level 0 rows | 22 | `/ws/scratch/ablation/compare2.py` (which scores the final epoch only), `/ws/scratch/vislam_rt/tools/takeoff.py` |
| `VioConfig` | 22, 23 | every configuration source, `vio_config.cpp` serialisation |

The code of Change 22 was applied on 2026-11-28 to the scratch copy of §11.8 item 1, `/ws/scratch/vislam_rt/plancheck`, on top of Changes 10 to 13 and 16 to 18, and `mapper_base.cpp`, `local_mapper_vi.cpp` and `local_mapper.cpp` passed `-fsyntax-only` with the flags of the Ubuntu 22.04 standalone build. The same mechanism ran in the scratch tree as `E8_VI_DROPARCH`. After implementation, the replays of `/ws/scratch/vislam_rt/tools/run.py` with each profile must reproduce `E8_VI_DROPARCH` of context §29.3 within 0.2 m of map ATE after the fold and 0.05 m of take-off ATE, keep the largest batch at one keyframe at $k$ = 1 and 4.3, and write as many level 0 rows of `map_kf_pose.csv` at the first keyframe after the fold as the bag has take-off keyframes (46 to 66).

### 13.9 Deliberately not done

1. ORB descriptors of the take-off keyframes. A loop closure that must recognise the take-off area needs them, and detection on 46 to 66 keyframes at once at the fold, or one per idle cycle, was not measured on the edge devices.
2. The take-off keyframes' inertial samples. The scale refinement over the global map of §12.9 item 2 would need the preintegrated measurements between them, which the dropped keyframes carry in `mvImuSamples` and which this change does not archive.
3. The map's own scale in the local inertial BA. `E8_VI_OWN` had the lowest drift of the experiment, which suggests that a map following only the window's rotation could also help after the fold, where no corrections arrive. Its effect without take-off keyframes was not run.
4. The window on the edge devices and in the turn, §12.9 item 1, which this experiment did not touch.

### 13.10 The selected architecture

The final system keeps the window of §6 and §10 and the visual inertial local mapper of §11 and §12, with the take-off keyframes archived by Change 22. The table lists every component with the change that implements it and the identifier that measured it. The keys of the device profiles are those of Change 20.

| Level | Component | Setting | Change | Measured by |
|---|---|---|---|---|
| 1, window | estimator | `Bs_tri02_cc`, synchronous coarse jobs, convergence at 0.02 and 3, baseline 0.2 | §6.3 | `Bs_tri02_cc` (K10) |
| 1 | gravity and scale | fold at the coarse convergence, step tolerance $10^{-3}$, time gate at the fold | 1, 2, 3 | `Bs_tri02_cc` |
| 1 | publication to the mapper | the window's own poses and packets | 4 | `M1_fol_C2_A1_raw` (row F) |
| 1 | use of the map | relative pose rows at 0.15 m from the fold, acceptance gate | 6 | `M1_fol_C1_A1` (row D), `FINAL` |
| 1 | output | $\mathbf{T}_{mw}$ fitted to the mapper's poses, refit above 0.5 m, reject above 5 m | 5, 6, 19 | `E5_VI_TMW` |
| 2, local mapper | thread | one TBB thread on its own core | 10 | every experiment of Appendix A.4 |
| 2 | start | at the fold, the take-off keyframes held back | 12 | `E8_VI_DROP` |
| 2 | take-off keyframes | archived to the global map at the fold with the window's pose | 22 | `E8_VI_DROPARCH` |
| 2 | front end | 600 ORB corners, the 10 newest keyframes as neighbours (5 on the Pi 4B), keyframe spacing 0.3 s (0.5 s on the Pi 4B) | 16, 20 | `E7_VI_P600`, `E7_VI_N5P600I05` |
| 2 | local map | 3 s (4 s on the Pi 4B), active level the newest 10 keyframes, constant level the 2 to 3 older ones | 11, 17 | `FINAL`, `E6_VI_S3` |
| 2 | adjustment | ORB-SLAM3's local inertial BA, outer keyframes fixed, 150 landmarks, 4 iterations aborted on a queued keyframe, following the window's corrections | 13 | `FINAL` |
| 0, global map | store | every culled keyframe with its points, observations and factors, and the take-off keyframes, optimised only at a future loop closure | 17, 22 | `E8_VI_DROPARCH` |
| all | visualisation and logs | levels coloured amber, azure and grey, `map_kf_pose.csv` with levels, `map_levels.csv` | 17, 18 | `E5_VI` |

Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the bounded local inertial BA, the global map and the take-off archive, `E8_VI_DROPARCH`, selected. The window publishes its own poses and opens the rows at the fold. The mapper holds back every keyframe published before the fold with the window's pose and epoch, and at the first keyframe after the fold writes them to the global map in the folded world. It then runs the mapper of §12.10, 600 corners, ten neighbours, a 3 s map with 10 active and 2 to 3 constant keyframes, and the bounded local inertial BA, and it archives every keyframe it culls. On the desktop it built a map of 2.87 m and 4.32 m after the fold with a busy p95 of 44 ms and 46 ms, at $k$ = 4.3 a map of 3.32 m and 4.85 m with 184 ms and 195 ms and one keyframe per cycle, and its global map held the take-off keyframes at 0.42 m and 0.86 m.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, LIBA MAPPER, every keyframe, ONE CORE
     ================================                         ==============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ take-off keyframes +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Hold back every keyframe published     |
| terms, baseline 0.2, synchronous       |                    | before the fold with the window's pose |
| coarse jobs converged at 3 installs of |                    | and its correction epoch. Nothing is   |
| at most 0.02, LM over 3 states stopped |                    | detected, matched or adjusted.         |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The mapper and the gate of the rows    |                                        |
| start here.                            |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| First keyframe after the fold. Carry   |
| Publish the window's own pose,         |                    | every held take-off keyframe to the    |
| untouched by T_mw.                     |                    | latest epoch and write it to the       |
|                                        |                    | GLOBAL MAP (level 0, grey), pose only. |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Ingest the keyframe. Detect 600 ORB    |
                    |                                         | corners. Match the 10 newest keyframes |
                    |                                         | (5 on the Pi 4B).                      |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s (4 s on the Pi 4B). Each |
                    |                                         | culled keyframe, its points,           |
                    |                                         | observations and factors go to the     |
                    |                                         | GLOBAL MAP.                            |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), the newest 10 |
                    |                                         | keyframes and at most 150 landmarks,   |
                    |                                         | solved by the local inertial BA, 4     |
                    |                                         | iterations, aborted on a queued        |
                    |                                         | keyframe.                              |
                    |                                         | CONSTANT (level 1, azure), the 2 to 3  |
                    |                                         | older keyframes of the 3 s map, fixed. |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

VIO with the NFR mapper and the global map, the fallback, `E8_NFR_REL` with the levels of Change 17. The NFR mapper ingests every keyframe from the release and applies each of the window's corrections, so its take-off keyframes leave the 3 s map by its culling and enter the global map with their NFR factors. On the desktop it built a map of 3.01 m and 4.19 m after the fold with a busy p95 of 71 ms and 80 ms and archived its take-off keyframes at 0.43 m and 0.75 m. At $k$ = 4.3 it batched 12 to 17 keyframes, so it remains real time on the desktop only.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, NFR MAPPER, every keyframe, ONE CORE
     ================================                         =============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Ingest every keyframe from the         |
| terms, baseline 0.2, synchronous       |                    | release, the take-off ones included.   |
| coarse jobs converged at 3 installs of |                    | Apply every gravity and scale          |
| at most 0.02, LM over 3 states stopped |                    | correction of the window to the map.   |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe, pack +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its packet.    |
| Publish the window's own pose and      |                    | Detect 600 ORB corners. Match the 10   |
| packet.                                |                    | newest keyframes.                      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s. Each culled keyframe,   |
                    |                                         | take-off ones included, goes to the    |
                    |                                         | GLOBAL MAP (level 0, grey) with its    |
                    |                                         | points, observations and NFR factors.  |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), every         |
                    |                                         | keyframe of the 3 s map, bundle        |
                    |                                         | adjusted with the recovered NFR        |
                    |                                         | factors. No constant level.            |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

## 14. Sixth ablation and the final architecture, the active window, the constant history and the take-off keyframes

Status, 2026-11-28. Experiments complete, plan awaiting review. Nothing in this section is implemented. The results are recorded in `../context/vislam_ablation_study.md` §30, and the identifiers are decoded in its Appendix A.4 (Experiments 9 and 10). This section supersedes §13.5 item 4 and §13.10 as the selected architecture.

### 14.1 Motivation

The local map of §11 to §13 spans 3 s but frees only its newest 10 keyframes, 7 to 8 in practice since two stay fixed, so a part of the 3 s is constant and nothing older is used. The review asked for the whole 3 s to be active, for constant keyframes taken from a longer history in the covisible neighbourhood of the active ones, as ORB-SLAM3 fixes them, so that a longer history anchors the scale of the local map in real time, and for the size of that constant history to be measured. It then asked which handling of the take-off keyframes is best on that map, keeping them unadjusted and adding them to the global map, blending the map's own scale with the window's corrections at several weights, or including them in the first visual inertial adjustment after the fold while detection and matching keep building their structure.

### 14.2 Grounding

1. ORB-SLAM3's local inertial BA frees its newest keyframes and adds as fixed vertices up to `maxFixKF` = 200 further keyframes that observe its local points (`Optimizer.cc:2484`, context §26 item 2), so its constant keyframes are covisible by construction.
2. The local inertial BA of Change 13 already fixes covisible keyframes in the same way, since its linearisation takes every observation of the selected landmarks from every keyframe of the map (context §30.1 item 3). The size of its constant window is therefore the history held beyond the active window, and Experiment 6 had measured a longer one with 10 active keyframes, finding it worse (context §28.3 item 10).
3. The fifth ablation found that holding the take-off keyframes harmed the map through the take-off structure held at the fold (context §29.4 item 2), on a map with two fixed keyframes, so a map with only one fixed keyframe may behave differently.

### 14.3 Design of the experiments

Experiment 9 compares the map of §13 with a 3 s active window followed by covisible constant histories of 0.3 to 12 s, and three levers at 6 s. Experiment 10 runs the take-off candidates on the 3 s active window with 0.3 s of history, `E9_A3_H0`, and adds the keyframe spacing before the fold to the three most promising. Every identifier differs from its base in the change named, and Appendix A.4 of the context lists every setting.

| ID | Base | Change |
|---|---|---|
| `E9_BASE` | `E8_VI_DROPARCH` | none, 10 newest keyframes free in a 3 s map |
| `E9_A3_H0`, `E9_A3_H3`, `E9_A3_H6`, `E9_A3_H12` | `E9_BASE` | every keyframe of the last 3 s free, spans of 3.3, 6, 9 and 15 s |
| `E9_A3_H6_N20`, `E9_A3_H6_L300`, `E9_A3_H6_IN1` | `E9_A3_H6` | 20 matching neighbours, 300 landmarks, the link into the window at full information |
| `E10_DROPARCH` | `E9_A3_H0` | none, take-off keyframes archived at the fold |
| `E10_HOLD` | `E9_A3_H0` | from the release, no adjustment before the fold |
| `E10_W0` to `E10_W1` | `E9_A3_H0` | from the release, the scale blended at $w$ = 0, 0.25, 0.5, 0.75, 1 |
| `E10_FOLDBA`, `E10_FOLDBA_BIG` | `E9_A3_H0` | from the release, everything held until the fold, then one adjustment over it with 300 landmarks and 4 iterations, or 600 and 10 |
| `E10_HOLD_SP`, `E10_W0_SP`, `E10_W05_SP` | the same without `_SP` | the keyframe spacing applied before the fold |

### 14.4 Results

The full tables are context §30.2. Each cell is the mean over the four bags of each bag's median and then the worst bag.

| ID | Map ATE after the fold, $k$ = 1 (m) | Map ATE after the fold, $k$ = 4.3 (m) | Window ATE after the fold, $k$ = 1 (m) | Map drift, $k$ = 1 (%) | Busy p95, $k$ = 1 (ms) | Largest batch, $k$ = 4.3 |
|---|---|---|---|---|---|---|
| `E9_BASE` | 2.87 / 4.28 | 3.31 / 4.78 | 2.88 / 3.61 | 6.95 / 9.63 | 44 / 46 | 1 / 1 |
| `E9_A3_H0` | 2.77 / 3.69 | 3.56 / 4.35 | 2.87 / 3.39 | 6.29 / 9.24 | 46 / 49 | 1 / 1 |
| `E9_A3_H3` | 3.15 / 4.24 | 3.31 / 4.38 | 2.84 / 3.65 | 7.00 / 8.31 | 64 / 67 | 1 / 1 |
| `E9_A3_H6` | 3.54 / 4.56 | 3.49 / 5.43 | 3.02 / 3.84 | 7.53 / 8.88 | 96 / 117 | 2 / 2 |
| `E9_A3_H12` | 3.45 / 4.22 | 3.19 / 4.46 | 2.96 / 3.53 | 7.35 / 8.63 | 189 / 215 | 4 / 6 |
| `E9_A3_H6_IN1` | 4.70 / 8.13 | 4.07 / 5.71 | 3.26 / 4.65 | 9.16 / 12.55 | 109 / 121 | 1 / 2 |

| ID | Map ATE after the fold, $k$ = 1 (m) | Map ATE after the fold, $k$ = 4.3 (m) | Take-off ATE (m) | Window ATE after the fold, $k$ = 1 (m) | Map drift, $k$ = 1 (%) | Busy p95, $k$ = 1 (ms) | Largest batch, $k$ = 4.3 |
|---|---|---|---|---|---|---|---|
| `E10_DROPARCH` | 2.73 / 3.69 | 3.67 / 4.69 | 0.42 / 0.86 | 2.84 / 3.42 | 6.32 / 9.20 | 47 / 49 | 1 / 1 |
| `E10_HOLD` | 2.96 / 4.27 | 3.18 / 4.20 | 0.41 / 0.85 | 2.99 / 3.52 | 5.80 / 9.15 | 60 / 80 | 8 / 17 |
| `E10_FOLDBA` | 2.99 / 4.28 | 3.26 / 4.47 | 0.41 / 0.85 | 3.07 / 3.52 | 5.99 / 9.16 | 61 / 83 | 8 / 18 |
| `E10_FOLDBA_BIG` | 3.11 / 5.09 | 3.30 / 5.14 | 0.38 / 0.82 | 3.02 / 3.82 | 6.27 / 9.92 | 62 / 89 | 9 / 21 |
| `E10_W0` | 2.77 / 3.54 | 2.89 / 3.59 | 0.77 / 1.69 | 2.86 / 3.28 | 6.23 / 8.55 | 63 / 86 | 8 / 19 |
| `E10_W025` | 2.86 / 3.74 | 3.12 / 3.85 | 0.42 / 0.81 | 3.00 / 3.34 | 6.31 / 8.87 | 62 / 81 | 7 / 17 |
| `E10_W05` | 2.84 / 3.80 | 2.92 / 4.01 | 0.41 / 0.87 | 2.99 / 3.38 | 6.19 / 8.84 | 62 / 89 | 9 / 22 |
| `E10_W075` | 2.89 / 3.78 | 2.95 / 3.99 | 0.42 / 0.91 | 3.08 / 3.38 | 6.23 / 8.88 | 64 / 86 | 9 / 21 |
| `E10_W1` | 2.94 / 3.79 | 2.97 / 3.88 | 0.43 / 0.94 | 3.13 / 3.40 | 6.26 / 8.82 | 64 / 90 | 9 / 19 |
| `E10_HOLD_SP` | 2.79 / 4.05 | 3.59 / 4.39 | 0.41 / 0.83 | 2.88 / 3.41 | 5.68 / 8.26 | 48 / 54 | 2 / 2 |
| `E10_W0_SP` | 2.61 / 3.58 | 3.36 / 4.45 | 0.72 / 1.50 | 2.86 / 3.17 | 5.63 / 7.25 | 47 / 54 | 2 / 3 |
| `E10_W05_SP` | 2.57 / 3.69 | 3.22 / 3.89 | 0.45 / 0.98 | 2.79 / 3.15 | 5.69 / 7.11 | 48 / 51 | 2 / 3 |

### 14.5 Decision, with the reason for each choice

1. The whole 3 s of the local map is active, with the one previous keyframe constant. `E9_A3_H0` equals the map of §13 on average within the 0.2 m spread of replays with rows and is better on the worst bag at both core speeds, as the review asked, at 2 to 6 ms more busy time.
2. No longer constant history is added, on any device. The covisible constant keyframes did not change the map's 4 s scale error (0.06 to 0.07 in every variant) nor the window's error after the fold, and they worsened the map by 0.4 to 0.8 m while the busy time grew to 189 ms at 12 s, where the Pi 5 overruns 31 % of its cycles. Covisibility saturates at about 9 s, and fixed keyframes carry the scale and error of the cycles that last moved them rather than an independent anchor (context §30.3 item 2). Wider matching, more landmarks and a full information inertial link did not help (item 3 there). Scale anchoring from a longer history therefore remains a question for the global map, with the scale refinement of §12.9 item 2.
3. The mapper starts at the release and keeps the take-off keyframes, so §13.5 item 4 is superseded for SITL. On the 3 s active window the take-off structure is no longer held constant at the fold, and every variant that keeps it was within 0.25 m of archiving on the desktop and better at $k$ = 4.3 (context §30.3 item 4). Keeping them also gives the global map their observations and points, since detection and matching run on them before the fold, where the archive of Change 22 holds poses only.
4. The scale is blended at $w$ = 0.5. Of the three alternatives the blend was the best, the unadjusted map (`E10_HOLD`) and the adjustment at the fold (`E10_FOLDBA`, `E10_FOLDBA_BIG`) both trailing it, the adjustment at the fold being worse than no adjustment. Among the weights, 0 built the best map but left the take-off keyframes at 0.77 m against 0.41 to 0.45 m, and 0.25 to 1 were within 0.1 m of each other, so 0.5 keeps the best take-off poses at a map within the spread of the best, and it was the best of all once spaced.
5. The keyframe spacing applies before the fold. Without it the take-off keyframes arrive every 0.16 s and every variant that keeps them batched 7 to 22 keyframes at $k$ = 4.3, and with it the batches fell to 2 to 3 and the desktop busy p95 from about 62 ms to 48 ms, at the same take-off accuracy and with half the take-off keyframes.
6. `E10_W05_SP` is the selected configuration. It built the best map after the fold of the six ablations on the desktop, 2.57 m and 3.69 m, and 3.22 m and 3.89 m at $k$ = 4.3 against 3.67 m and 4.69 m for archiving, with the best window after the fold and the lowest drift, and the global map receives its 23 to 33 take-off keyframes at 0.45 m with their observations.

### 14.6 Mathematical model

#### 14.6.1 The active and constant keyframes

With the map's keyframes $\mathcal{K}$ in time order, the newest $k_n$ and the active horizon $A$ = `local_mapper_vi_active_s`, the active set is

$$\mathcal{W} = \{ k \in \mathcal{K} \mid t_{k_n} - t_k \le A \},$$

reduced by its oldest keyframes until at least one keyframe of $\mathcal{K}$ stays outside it. The constant keyframes that enter the adjustment are those outside $\mathcal{W}$ that observe a selected landmark,

$$\mathcal{C} = \{ k \in \mathcal{K} \setminus \mathcal{W} \mid \exists \, l \in \mathcal{B}, \, \mathbf{z}_{lk} \text{ exists} \},$$

with $\mathcal{B}$ the landmark budget of §11.5.4, so the size of $\mathcal{C}$ is set by the span of $\mathcal{K}$ beyond $A$. With a span of 3.3 s and $A$ = 3 s, $\mathcal{C}$ is the previous keyframe, joined to $\mathcal{W}$ by the weak inertial factor of §11.5.3.

#### 14.6.2 The scale blend

At each correction of log scale step $\Delta$, with $g$ the log of the map's summed displacements between consecutive keyframes over the window's (`ScaleGap`), the map is scaled by

$$\delta = w (\Delta - g),$$

which moves its log scale from $g$ to $w \Delta + (1 - w) g$ relative to the window's world before the correction (derivation in context §29.2 item 2), and is rotated by the correction in full. The window's poses kept by the map, `mvpVioPose` and `mpLatestVioPose`, take the whole correction, since they are the window's estimate and seed each new keyframe's motion.

### 14.7 Changes

The changes build on §10 to §13, which are implemented first.

#### Change 25. The active window in seconds, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

Need. Item 1 of §14.5. The adjustment of Change 13 frees `min(|K| - 2, local_mapper_vi_inner_kfs)` keyframes, and the level logging of Change 17 repeats the same count, so both now call one method.

Configuration keys, all three of Changes 25 to 27 in `vio_config.h` after `local_mapper_vi_inner_kfs`, with their defaults and serialisation in `vio_config.cpp`.

```cpp
    int local_mapper_vi_inner_kfs;
    // Seconds of the newest keyframes the local inertial adjustment frees,
    // with at least one keyframe fixed. Zero frees local_mapper_vi_inner_kfs.
    double local_mapper_vi_active_s;
    // Weight of the estimator's corrected scale against the map's own when the
    // map follows a correction. Below zero the map applies it in full.
    double local_mapper_vi_scale_fuse_w;
    // Whether the keyframe spacing applies before the scale has settled.
    bool local_mapper_vi_space_before_fold;
```

```cpp
  local_mapper_vi_active_s = 0.0;
  local_mapper_vi_scale_fuse_w = -1.0;
  local_mapper_vi_space_before_fold = false;
```

```cpp
  ar(CEREAL_NVP(config.local_mapper_vi_active_s));
  ar(CEREAL_NVP(config.local_mapper_vi_scale_fuse_w));
  ar(CEREAL_NVP(config.local_mapper_vi_space_before_fold));
```

In `class LocalMapperVI`, the override of Change 17 is declared beside `ApplyGravityScaleCorrection`, and the private members follow `mvpVioVel`, the pose map and `ScaleGap` serving Change 26.

```cpp
    void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& correction) override;
    std::set<int64_t> ActiveKeyframeSet() const override;
```

```cpp
    Eigen::aligned_map<int64_t, Vec3> mvpVioVel;
    // The estimator's pose of every keyframe held, kept in its current world.
    Eigen::aligned_map<int64_t, Sophus::SE3d> mvpVioPose;
    // Number of newest keyframes the inertial adjustment frees.
    int ActiveCount() const;
    // Log of the map's summed displacement between consecutive keyframes over
    // the estimator's, zero below 5 cm of estimator displacement.
    double ScaleGap() const;
```

In `LocalMapperVI::LocalInertialBa`, the count of Change 13 is replaced.

```cpp
    const int nd = std::min<int>(int(vIds.size()) - 2,
                                 config.local_mapper_vi_inner_kfs);
```

becomes

```cpp
    const int nd = ActiveCount();
```

In `src/vi_estimator/local_mapper_vi.cpp`, before `LocalMapperVI::ApplyGravityScaleCorrection`, the count, the override of Change 17 rewritten on it, and the scale gap.

```cpp
int LocalMapperVI::ActiveCount() const {
    const int n = int(frame_states.size());
    if (n == 0) return 0;
    if (config.local_mapper_vi_active_s <= 0)
        return std::min(n - 2, config.local_mapper_vi_inner_kfs);
    const int64_t tNewest = frame_states.rbegin()->first;
    const int64_t horizon = int64_t(config.local_mapper_vi_active_s * 1e9);
    int k = 0;
    for (auto it = frame_states.rbegin();
         it != frame_states.rend() && tNewest - it->first <= horizon; ++it)
        ++k;
    return std::min(k, n - 1);
}

std::set<int64_t> LocalMapperVI::ActiveKeyframeSet() const {
    if (!mpLocalInertialBa) return MapperBase<double>::ActiveKeyframeSet();
    std::set<int64_t> active;
    const int n = ActiveCount();
    auto it = frame_states.rbegin();
    for (int k = 0; k < n; ++k, ++it) active.insert(it->first);
    return active;
}

double LocalMapperVI::ScaleGap() const {
    double lm = 0, lv = 0;
    const Sophus::SE3d* prevM = nullptr;
    const Sophus::SE3d* prevV = nullptr;
    for (const auto& [t_ns, state] : frame_states) {
        const auto itV = mvpVioPose.find(t_ns);
        if (itV == mvpVioPose.end()) continue;
        const Sophus::SE3d& Tm = state.getState().T_w_i;
        if (prevM) {
            lm += (Tm.translation() - prevM->translation()).norm();
            lv += (itV->second.translation() - prevV->translation()).norm();
        }
        prevM = &Tm;
        prevV = &itV->second;
    }
    return (lv > 0.05 && lm > 0) ? std::log(lm / lv) : 0.0;
}
```

Backwards compatibility. With `local_mapper_vi_active_s` 0, `ActiveCount` returns `min(|K| - 2, local_mapper_vi_inner_kfs)`, the count of Change 13 and Change 17, so every configuration that does not set the key frees the same keyframes.

#### Change 26. The scale blend, `src/vi_estimator/local_mapper_vi.cpp`

Need. Item 4 of §14.5 and §14.6.2. `AddKeyframeState` and `RemoveKeyframeState` keep the window's pose of each keyframe held.

```cpp
    mvpVioVel[t_ns] = vel_w_i;
    mvpVioPose[t_ns] = T_vio;
```

```cpp
void LocalMapperVI::RemoveKeyframeState(int64_t t_ns) {
    mvpVioVel.erase(t_ns);
    mvpVioPose.erase(t_ns);
```

The head of `ApplyGravityScaleCorrection` of Change 13 becomes the following, the rest of its body applying `c` as before, and its update of `mpLatestVioPose` takes the whole correction.

```cpp
void LocalMapperVI::ApplyGravityScaleCorrection(
    const GravityScaleCorrectionLog::Entry& correction) {
    if (!mpFollow) return;
    // The map takes the correction's rotation in full and, with a weight, moves
    // its scale to the weighted mean of its own and the estimator's corrected
    // one, the estimator's poses taking the whole correction.
    GravityScaleCorrectionLog::Entry c = correction;
    const double w = config.local_mapper_vi_scale_fuse_w;
    if (w >= 0)
        c.mScale = std::exp(w * (std::log(correction.mScale) - ScaleGap()));
    for (auto& [t_ns, T] : mvpVioPose) T = correction.Apply(T);
```

```cpp
    mpLatestVioPose = correction.Apply(mpLatestVioPose);
```

Backwards compatibility. With `local_mapper_vi_scale_fuse_w` below zero, `c` is the correction itself and `mpLatestVioPose` receives the same similarity as before, so the map follows each correction exactly as Change 13 does. `mvpVioPose` is read only by `ScaleGap`.

#### Change 27. The keyframe spacing before the fold, `src/vi_estimator/local_mapper_vi.cpp`

Need. Item 5 of §14.5. In `LocalMapperVI::AcceptKeyframe` the spacing test also holds before the scale has settled when the key is set.

```cpp
    if (latest >= 0 &&
        (mpScaleSettled || config.local_mapper_vi_space_before_fold) &&
        mpKfMinIntervalS > 0 &&
```

Backwards compatibility. With the key false the test is that of `local_mapper_vislam.md` Change 5.

#### Change 28. Configuration, every source of §10.5 Change 8, and the profiles of Change 20

The three keys at their defaults in every configuration source. The SITL profiles change as follows, the Pi 4B column scaled from its 0.5 s spacing and 4 s span of Change 20 and not replayed.

| Key | Desktop | Pi 5 and Orin Nano Super | Pi 4B |
|---|---|---|---|
| `local_mapper_start_after_fold` | false | false | false |
| `local_mapper_vi_active_s` | 3.0 | 3.0 | 4.0 |
| `local_mapper_max_span_s` | 3.3 | 3.3 | 4.5 |
| `local_mapper_vi_scale_fuse_w` | 0.5 | 0.5 | 0.5 |
| `local_mapper_vi_space_before_fold` | true | true | true |
| `local_mapper_archive_takeoff` | false | false | false |

Backwards compatibility. Only the three SITL profiles change. `local_mapper_archive_takeoff` false supersedes Change 23 there, since with the start at the release no keyframe is dropped, and Change 22 stays as inert code for a configuration that starts at the fold.

#### Change 29. Documentation, `doc/LocalMapper.md`, `context/vio_config_json.md`

`doc/LocalMapper.md` describes the active window in seconds, the covisible constant keyframes and the scale blend with §14.6, and `context/vio_config_json.md` lists the three keys.

### 14.8 Blast radius and validation

| Symbol | Change | Callers and readers |
|---|---|---|
| `LocalMapperVI::ActiveCount`, `ActiveKeyframeSet` | 25 | `LocalInertialBa`, the level logging of `MapLocally`, the visualiser of Change 18 |
| `LocalMapperVI::ApplyGravityScaleCorrection`, `ScaleGap`, `mvpVioPose` | 26 | `MapperBase::CatchUpGravityScale` |
| `LocalMapperVI::AcceptKeyframe` | 27 | `MapperBase::IngestKeyframe` |
| `VioConfig` | 25 to 28 | every configuration source, `vio_config.cpp` serialisation |

The code of Changes 25 to 27 was applied on 2026-11-28 with a script (`/ws/scratch/vislam_rt/plan14/apply.py`, whose snippets are the code above) to the scratch copy of §11.8 item 1, on top of Changes 10 to 13, 16 to 18 and 22, and `local_mapper_vi.cpp`, `local_mapper.cpp` and `mapper_base.cpp` passed `-fsyntax-only` with the flags of the Ubuntu 22.04 build. The check also added the `ActiveKeyframeSet` override of Change 17, which the copy had lacked. After implementation, the replays of `/ws/scratch/vislam_rt/tools/run.py` with each profile must reproduce `E10_W05_SP` of context §30.2 within 0.2 m of map ATE after the fold, keep the largest batch at 3 keyframes or fewer at $k$ = 4.3, and show in `map_levels.csv` one constant keyframe once the map holds more than 3 s.

### 14.9 Deliberately not done

1. The Pi 4B profile at $k$ = 10, whose active window and span were scaled rather than replayed.
2. A batch of one keyframe at $k$ = 4.3. The selected configuration batches 2 to 3 keyframes in the take-off, where its busy p95 of 193 ms is below the 300 ms spacing but the front end of a take-off keyframe still costs more than its arrival interval in some cycles.
3. Scale anchoring from a longer history at the global level, where the take-off keyframes and their observations now arrive, with the refinement of §12.9 item 2.
4. The weights and spacing on the long segments with the first corner, where the window diverges (§12.9 item 1).

### 14.10 The selected architecture

The final system keeps the window of §6 and §10 and the visual inertial local mapper of §11 and §12, with the active window, the scale blend and the spacing of this section. The table lists every component with the change that implements it and the identifier that measured it.

| Level | Component | Setting | Change | Measured by |
|---|---|---|---|---|
| 1, window | estimator | `Bs_tri02_cc`, synchronous coarse jobs, convergence at 0.02 and 3, baseline 0.2 | §6.3 | `Bs_tri02_cc` (K10) |
| 1 | gravity and scale | fold at the coarse convergence, step tolerance $10^{-3}$, time gate at the fold | 1, 2, 3 | `Bs_tri02_cc` |
| 1 | publication to the mapper | the window's own poses and packets | 4 | `M1_fol_C2_A1_raw` (row F) |
| 1 | use of the map | relative pose rows at 0.15 m from the fold, acceptance gate | 6 | `M1_fol_C1_A1` (row D), `FINAL` |
| 1 | output | $\mathbf{T}_{mw}$ fitted to the mapper's poses, refit above 0.5 m, reject above 5 m | 5, 6, 19 | `E5_VI_TMW` |
| 2, local mapper | thread | one TBB thread on its own core | 10 | every experiment of Appendix A.4 |
| 2 | start | at the release, following the window's corrections, rows into the window only from the fold | 12, 13, 28 | `E10_W05_SP` |
| 2 | take-off keyframes | adjusted from the release, the scale blended at $w$ = 0.5, archived to the global map when culled | 26 | `E10_W05_SP` |
| 2 | front end | 600 ORB corners, the 10 newest keyframes as neighbours (5 on the Pi 4B), keyframe spacing 0.3 s (0.5 s on the Pi 4B) before and after the fold | 16, 20, 27 | `E7_VI_P600`, `E10_W05_SP` |
| 2 | local map | 3.3 s (4.5 s on the Pi 4B), active level every keyframe of the last 3 s (4 s), constant level the one previous keyframe | 11, 17, 25 | `E9_A3_H0` |
| 2 | adjustment | ORB-SLAM3's local inertial BA, 150 landmarks, 4 iterations aborted on a queued keyframe, the weak inertial link into the window | 13 | `FINAL`, `E9_A3_H6_IN1` |
| 0, global map | store | every culled keyframe with its points, observations and factors, the take-off keyframes included, optimised only at a future loop closure | 17 | `E10_W05_SP` |
| all | visualisation and logs | levels coloured amber, azure and grey, `map_kf_pose.csv` with levels, `map_levels.csv` | 17, 18 | `E5_VI` |

Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A, which gives every setting each one ran with.

VIO with the local inertial BA on a 3 s active window and the blended scale, `E10_W05_SP`, selected. The mapper ingests every keyframe from the release at 0.3 s spacing, detects and matches it, and adjusts the whole of its last 3 s with the previous keyframe fixed, before and after the fold. At each of the window's corrections it takes the rotation in full and moves its own scale halfway to the window's corrected scale. The window opens the rows at the fold, and every keyframe culled from the 3.3 s map, the take-off ones included, enters the global map with its points and observations. On the desktop it built a map of 2.57 m and 3.69 m after the fold with a busy p95 of 48 ms and 51 ms, at $k$ = 4.3 a map of 3.22 m and 3.89 m with 193 ms and 217 ms and batches of 2 to 3 keyframes, and its take-off keyframes reached the global map at 0.45 m and 0.98 m.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, LIBA MAPPER, every keyframe, ONE CORE
     ================================                         ==============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ keyframes          +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Ingest every keyframe from the         |
| terms, baseline 0.2, synchronous       |                    | release, take-off ones included, at    |
| coarse jobs converged at 3 installs of |                    | 0.3 s spacing before and after the     |
| at most 0.02, LM over 3 states stopped |                    | fold. Detect 600 ORB corners and match |
| at 1e-3.                               |                    | the 10 newest keyframes.               |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| At each correction, take its rotation  |
| each marginalisation, synchronous in   |                    | in full and move the map's scale       |
| the VIO thread, installed at once.     |                    | halfway to the window's corrected      |
| Converged after 3 installs with steps  |                    | scale, delta = 0.5 (Delta - g).        |
| of at most 0.02.                       |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Cull past 3.3 s. Each culled keyframe, |
| Publish the window's own pose,         |                    | take-off ones included, goes to the    |
| untouched by T_mw.                     |                    | GLOBAL MAP (level 0, grey) with its    |
|                                        |                    | points, observations and factors.      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), every         |
                    |                                         | keyframe of the last 3 s and at most   |
                    |                                         | 150 landmarks, solved by the local     |
                    |                                         | inertial BA, 4 iterations, aborted on  |
                    |                                         | a queued keyframe, before and after    |
                    |                                         | the fold.                              |
                    |                                         | CONSTANT (level 1, azure), the one     |
                    |                                         | previous keyframe, fixed, joined by    |
                    |                                         | ORB-SLAM3's weak inertial link.        |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

VIO with the NFR mapper and the global map, the fallback, unchanged from §13.10, `E8_NFR_REL` with the levels of Change 17. It follows the window from the release, archives its take-off keyframes through its culling at 0.43 m, and remains real time on the desktop only.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, NFR MAPPER, every keyframe, ONE CORE
     ================================                         =============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Ingest every keyframe from the         |
| terms, baseline 0.2, synchronous       |                    | release, the take-off ones included.   |
| coarse jobs converged at 3 installs of |                    | Apply every gravity and scale          |
| at most 0.02, LM over 3 states stopped |                    | correction of the window to the map.   |
| at 1e-3.                               |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence.        |                                        |
| Gravity and scale enter the state, no  |                                        |
| delayed phase follows.                 |                                        |
| The gate of the rows opens here.       |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe, pack +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe and its packet.    |
| Publish the window's own pose and      |                    | Detect 600 ORB corners. Match the 10   |
| packet.                                |                    | newest keyframes.                      |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s. Each culled keyframe,   |
                    |                                         | take-off ones included, goes to the    |
                    |                                         | GLOBAL MAP (level 0, grey) with its    |
                    |                                         | points, observations and NFR factors.  |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, amber), every         |
                    |                                         | keyframe of the 3 s map, bundle        |
                    |                                         | adjusted with the recovered NFR        |
                    |                                         | factors. No constant level.            |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+ relative poses     +----------------------------------------+
| Following frames. The published poses  |<-------------------| Publish the refined keyframe poses and |
| enter the window LM as relative pose   |                    | log every keyframe with its level.     |
| rows at 0.15 m from the fold.          |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v
+----------------------------------------+
| T_mw fitted to the mapper's poses,     |
| applied to the outputs only. Refit     |
| above 0.5 m until below 0.125 m,       |
| reject the map above 5 m.              |
+----------------------------------------+
                    v
+----------------------------------------+
| OUTPUT. T_mw times the window's pose.  |
+----------------------------------------+
```

## 15. Seventh ablation, the scale and pose drift of the local mapper and its anchoring in a longer history

Status, 2026-11-29. Experiments complete. Changes 30 to 33 are carried, with the NFR fallback's coupling of §15.6 item 8 and the unit tests of the two free functions they factor out, into `vio_vislam_architecture.md` as Changes F16 to F19, the final implementation plan, which supersedes the change list of this section and is implemented in the working tree as of 2026-11-29. Note, 2026-11-29. This line previously read that the plan awaited review, and then that nothing was implemented yet. The results are recorded in `../context/vislam_ablation_study.md` §32, the identifiers are decoded in its Appendix A.5 (Experiment 11), and the survey behind the design is `../context/excitation_anchored_local_map.md`. This section supersedes the output transform of §14.10 for SITL.

### 15.1 Motivation

Three SITL flights flown on 2026-11-28 with the configuration of §14.10, applied to the working tree by `vio_vislam_architecture.md`, showed an oscillating published pose. The flights climb to 150 m to 240 m and cruise at about 10 m/s over 800 m to 1,200 m, longer and faster than the square bags of every earlier ablation. The published pose had 342 to 588 jumps above 0.2 m per flight and an ATE of 13.5 m to 34.4 m, while the window that produced it had 2 jumps at most and an ATE of 3.0 m to 13.5 m (context `excitation_anchored_local_map.md` §1). The cause is the output transform $\mathbf{T}_{mw}$, which the acceptance gate of Change 6 refits against the visual inertial mapper's poses whenever they disagree with the window's by more than 0.5 m. The mapper's world drifts away from the window's, by 17 m to 53 m at the end of these flights, because it places each keyframe by the window's relative motion onto its own newest keyframe and holds its gauge on its own previous keyframe (`LocalMapperVI::AddKeyframeState`), and its adjustment loses the scale wherever the excitation is low, a mean absolute log scale error of 0.130 against 0.034 for the window over the 6 s segments with less than 0.7 m/s² of acceleration.

The goal set for the local mapper is the most accurate last few keyframes and poses, for decisions taken on the current map, and a global map without drift, for planning, in real time on the devices of §12. The review asked for seven architectures to be compared, each with and without the output transform, and for further candidates from the literature.

### 15.2 Grounding

1. Scale is unobservable for a monocular visual inertial system under a constant local acceleration, constant velocity included, and a sensor that measures scale removes that direction (Yang and Huang [12] §7.2). The SITL camera is monocular (`data/sitl_calib.json` holds one `T_imu_cam`), so the scale of the local map can be informed only where the vehicle accelerates.
2. A relative pose factor across a stretch of constant velocity carries the scale of whatever produced its translation, the window's here, and no scale of its own, so an anchor joined to the active window by such a factor imposes the window's scale rather than the anchor's (context `excitation_anchored_local_map.md` §5 item 1).
3. Informative segments are selected by the information they hold about the parameters of interest and are coupled through those parameters, not through relative poses, in Schneider et al.'s visual inertial self calibration [13, 14], where disconnected segments of about 4 s share only the calibration states.
4. DM-VIO [15] and VI-DSO [16] keep scale and gravity direction as explicit variables, and DM-VIO delays marginalisation by 100 keyframes so that its prior keeps at least 93 inertial factors, which gave a scale error of 0.6 % on EuRoC.
5. ORB-SLAM3 refines only scale and gravity direction over every keyframe, positions and biases held, every 10 s until 75 s after its initialisation [5], and keeps old keyframes fixed rather than marginalising them.
6. Strasdat et al.'s double window [6] joins an inner bundle adjustment with an outer window of soft pose to pose constraints, which they found better than holding the outer window fixed.
7. The earlier ablations of this plan found that fixed older keyframes carry the error of the cycles that last moved them (context §28.3 item 10, §30.3 item 2), that free outer keyframes held by the window's recovered relative pose factors broke the map (context §27.2 item 4), and that a one dimensional scale fit over the 3 s map was ill posed on a climb at constant velocity (context §27.2 item 3).

### 15.3 Literature survey and the candidates it adds

| Source | Idea | Candidate | Identifier |
|---|---|---|---|
| VINS-Mono [1] | a 4 degree of freedom drift applied to the outputs only at a loop closure | output transform off until a loop closure | `E11_T0` |
| VINS-Mono [1], the gauge of a pose graph kept in the odometry's world | the map's placement follows the odometry, its shape its own | the map's yaw and translation aligned to the window after each cycle | `E11_GA_*` |
| Strasdat et al. [6], soft outer window | outer keyframes free, held by pose to pose constraints | excited segments as free anchors bridged by the window's relative motion | `E11_AR_*` |
| Strasdat et al. [6], fixed outer window, the variant they found inferior | outer keyframes fixed | the same anchors held fixed | `E11_AF_T0` |
| Schneider et al. [13, 14] | segments ranked by their information | anchors ranked by their acceleration energy instead of their age | `E11_AI_T0` |
| DM-VIO [15], VI-DSO [16] | scale and gravity as explicit variables over a long horizon | a scale, and a gravity tilt, shared by the anchors and the active window | `E11_AS_*`, `E11_AST_*` |
| ORB-SLAM3 [5] | scale and gravity refined over every keyframe, positions held | the same refinement over the last 60 s of culled keyframes and the map | `E11_GSR_T0` |
| ORB-SLAM3 [5] with Schneider et al. [13] | the refinement over informative segments only | the refinement over the excited segments of the last 60 s | `E11_GSRE_T0` |
| ORB-SLAM3 [5], the scale of the latest segment | the scale refined over the newest keyframes only | the refinement over the map alone, with anchors | `E11_AL_*`, `E11_ALT_*` |
| Kimera [17] and every fixed lag smoother | old states marginalised into a prior | culled keyframes marginalised into a prior on their successor | `E11_MG_*` |
| VI-DSO [16] with a fixed lag smoother | the prior together with an explicit scale | the marginalisation with the latest segment's refinement | `E11_MGS_T0` |
| Yang and Huang [12] | no scale information at constant acceleration | the map's scale held to the window's while the excitation is low | `E11_SP_*` |
| combination | the two cheapest mechanisms | the gauge alignment with the scale prior | `E11_GASP_T0` |
| Basalt's non-linear factor recovery [3] | the window's marginal turned into relative pose and roll pitch factors | the recovered factors in the local inertial BA, in place of the gauge or with it | `E11_NF_*`, `E11_MGNF_*`, `E11_MGNFGA_NR` |

### 15.4 Design of the experiments

Experiment 11 replays four whole flights of 160 s to 290 s, `telemetry_121` to `telemetry_124`, from the ground through the take-off, the climb, the cruise and the landing, so each covers the onset of the oscillation and a long stretch after it (context §32.1 item 1). Every mechanism is a scratch switch of one binary, and all switches off reproduce the final change set of `vio_vislam_architecture.md`. A suffix `_T1` runs with the output transform and its gate as §14.10 has them, `_T0` without the transform, `_NR` also without the relative pose rows, `_RG1` and `_RG5` with a gate of the rows on their own disagreement at 1 m and 5 m, and `_K43` at a mapper core slowed by $k$ = 4.3. Appendix A.5 of the context lists every setting.

| ID | Architecture | Round |
|---|---|---|
| `E11_BASE`, `E11_T0` | 1 and 2 of the review, the selected architecture with and without the output transform | 1 |
| `E11_GA_T1`, `E11_GA_T0` | 3, the map's yaw and translation aligned to the window after each cycle | 1 |
| `E11_AR_T1`, `E11_AR_T0` | 4, up to three excited segments of six culled keyframes kept as free anchors with their inertial factors and frozen relative geometry, the newest of each bridged to the first active keyframe by the window's relative motion | 1 |
| `E11_AS_*`, `E11_AST_*` | 5, the anchors with a scale, and a gravity tilt, refined over the anchors and the map together | 1 |
| `E11_AL_*`, `E11_ALT_*` | 6, the anchors with a scale, and a tilt, refined over the map's keyframes only | 1 |
| `E11_SP_T1`, `E11_SP_T0` | 7, a prior of 0.02 in log on the map's keyframe to keyframe distances against the window's while the active keyframes accelerate less than 0.7 m/s² | 1 |
| `E11_MG_T1`, `E11_MG_T0` | 8, each culled keyframe marginalised into a prior on its successor, which the adjustment frees, and still archived to the global map | 1 |
| `E11_AF_T0`, `E11_AI_T0`, `E11_GSR_T0`, `E11_GSRE_T0`, `E11_MGS_T0`, `E11_GASP_T0` | the candidates of §15.3 | 1 |
| `E11_T0_NR`, `E11_T0_RG1`, `E11_T0_RG5`, `E11_GA_RG1`, `E11_MG_RG1` | the protection of the window without the transform | 2 |
| `E11_MGGA_T0`, `E11_MGGA_RG1`, `E11_MGGA_RG5`, `E11_MGGA_T1`, `E11_MGGA_NR` | the marginalisation with the gauge, under each protection | 2 |
| `E11_NF_T1`, `E11_NF_NR`, `E11_MGNF_T1`, `E11_MGNF_NR`, `E11_MGNFGA_NR` | the window's recovered NFR factors in the adjustment, alone, with the marginalisation, and with the marginalisation and the gauge | 2 |
| `E11_NFRM_T1`, `E11_NFRM_T0`, `E11_NFRM_RG5`, `E11_NFRM_NR` | the NFR mapper of the fallback profile under each coupling | 2 |
| `E11_BASE_K43`, `E11_MG_RG1_K43`, `E11_MGGA_RG1_K43`, `E11_MGGA_RG5_K43`, `E11_MGGA_NR_K43`, `E11_MGNF_NR_K43`, `E11_MGNFGA_NR_K43` | the edge core | 2 |

The identifiers read as `E11_` followed by the mechanisms and a suffix for the output transform, the rows and the core.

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

The first round ran each identifier once per flight, the second twice, with `E11_BASE`, `E11_MG_T0` and `E11_GA_T0` repeated, 284 replays in all. The metrics are those of context §32.1 item 4, of which the local shape (the active keyframes' errors less their mean), the newest keyframe and the global drift per 100 m answer the goal of §15.1 most directly.

### 15.5 Results

The full ranked tables are context §32.3. Each cell is the mean over the four flights of each flight's median, then the worst flight, and the rank is the mean rank over the output ATE, the output jumps, the local map ATE, the newest keyframe, the local shape, the local scale error and the global drift, each taken as the mean and the worst flight, among the 43 desktop experiments, with the 7 edge experiments ranked among themselves.

| Rank | ID | Mean rank | Output ATE (m) | Output jumps | Local map ATE (m) | Local shape (m) | Local scale error | Global drift per 100 m | Busy p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `E11_MGGA_NR` | 3.79 | 5.29 / 8.07 | 4 / 17 | 5.33 / 8.08 | 0.395 / 0.410 | 0.049 / 0.058 | 0.045 / 0.053 | 52 / 54 |
| 2 | `E11_MGNFGA_NR` | 5.29 | 5.29 / 8.07 | 4 / 17 | 5.34 / 8.08 | 0.410 / 0.447 | 0.052 / 0.067 | 0.045 / 0.052 | 47 / 50 |
| 3 | `E11_NFRM_NR` | 5.93 | 5.29 / 8.07 | 4 / 17 | 5.32 / 8.15 | 0.420 / 0.445 | 0.056 / 0.070 | 0.045 / 0.051 | 71 / 80 |
| 4 | `E11_NF_NR` | 7.57 | 5.29 / 8.07 | 4 / 17 | 7.91 / 10.06 | 0.401 / 0.444 | 0.052 / 0.067 | 0.046 / 0.053 | 45 / 48 |
| 5 | `E11_MGNF_NR` | 8.43 | 5.29 / 8.07 | 4 / 17 | 8.23 / 11.55 | 0.402 / 0.458 | 0.052 / 0.067 | 0.045 / 0.050 | 46 / 49 |
| 6 | `E11_NFRM_RG5` | 8.79 | 5.42 / 8.55 | 4 / 17 | 5.47 / 8.63 | 0.418 / 0.437 | 0.057 / 0.069 | 0.052 / 0.063 | 76 / 94 |
| 7 | `E11_MG_RG1` | 9.50 | 5.66 / 8.00 | 4 / 17 | 7.60 / 12.14 | 0.460 / 0.524 | 0.051 / 0.058 | 0.046 / 0.062 | 53 / 58 |
| 8 | `E11_MGGA_RG5` | 10.29 | 6.27 / 10.30 | 11 / 20 | 6.30 / 10.28 | 0.418 / 0.426 | 0.051 / 0.059 | 0.049 / 0.055 | 52 / 53 |
| 9 | `E11_MGGA_T0` | 10.46 | 6.11 / 8.51 | 10 / 17 | 6.14 / 8.54 | 0.428 / 0.506 | 0.052 / 0.062 | 0.053 / 0.067 | 52 / 58 |
| 10 | `E11_MGGA_RG1` | 12.86 | 7.17 / 10.99 | 14 / 28 | 7.25 / 11.02 | 0.408 / 0.448 | 0.052 / 0.067 | 0.053 / 0.072 | 50 / 53 |
| 11 | `E11_MGGA_T1` | 13.00 | 20.23 / 55.04 | 227 / 318 | 5.78 / 9.80 | 0.393 / 0.431 | 0.049 / 0.059 | 0.046 / 0.054 | 51 / 53 |
| 12 | `E11_GA_RG1` | 13.79 | 5.45 / 7.82 | 30 / 60 | 5.55 / 7.91 | 0.811 / 1.50 | 0.083 / 0.127 | 0.048 / 0.061 | 51 / 53 |
| 13 | `E11_MGNF_T1` | 14.36 | 8.10 / 12.07 | 69 / 140 | 8.19 / 12.13 | 0.414 / 0.451 | 0.055 / 0.068 | 0.047 / 0.055 | 47 / 49 |
| 14 | `E11_MG_T0` | 14.71 | 6.98 / 13.06 | 4 / 17 | 9.04 / 18.73 | 0.494 / 0.603 | 0.057 / 0.074 | 0.051 / 0.086 | 51 / 54 |
| 15 | `E11_NFRM_T1` | 14.93 | 5.67 / 9.21 | 302 / 613 | 5.94 / 9.58 | 0.425 / 0.431 | 0.057 / 0.068 | 0.057 / 0.070 | 70 / 79 |
| 16 | `E11_NFRM_T0` | 16.25 | 7.65 / 15.79 | 4 / 17 | 7.76 / 15.99 | 0.523 / 0.624 | 0.061 / 0.067 | 0.068 / 0.117 | 71 / 77 |
| 17 | `E11_NF_T1` | 16.64 | 9.16 / 13.61 | 67 / 110 | 9.24 / 13.71 | 0.426 / 0.458 | 0.056 / 0.068 | 0.052 / 0.065 | 46 / 50 |
| 18 | `E11_T0_NR` | 17.21 | 5.29 / 8.07 | 4 / 17 | 25.91 / 42.97 | 0.699 / 0.987 | 0.071 / 0.080 | 0.066 / 0.097 | 52 / 56 |
| 19 | `E11_GSRE_T0` | 18.14 | 8.19 / 17.48 | 4 / 17 | 13.48 / 35.24 | 0.518 / 0.772 | 0.065 / 0.098 | 0.057 / 0.102 | 56 / 62 |
| 20 | `E11_GA_T1` | 19.64 | 52.61 / 99.91 | 284 / 415 | 5.64 / 8.12 | 0.765 / 1.17 | 0.083 / 0.112 | 0.047 / 0.058 | 53 / 55 |
| 21 | `E11_MGS_T0` | 19.64 | 8.28 / 20.41 | 4 / 17 | 13.80 / 36.77 | 0.651 / 1.25 | 0.062 / 0.080 | 0.058 / 0.096 | 51 / 56 |
| 22 | `E11_T0_RG1` | 20.57 | 5.43 / 7.89 | 4 / 17 | 36.78 / 92.86 | 0.720 / 1.07 | 0.078 / 0.102 | 0.073 / 0.104 | 52 / 54 |
| 23 | `E11_MG_T1` | 22.21 | 9.50 / 21.05 | 286 / 491 | 9.58 / 21.33 | 0.520 / 0.715 | 0.059 / 0.083 | 0.055 / 0.099 | 51 / 55 |
| 24 | `E11_GSR_T0` | 22.71 | 10.82 / 23.79 | 4 / 17 | 22.10 / 41.07 | 0.762 / 1.05 | 0.088 / 0.134 | 0.086 / 0.139 | 74 / 79 |
| 25 | `E11_GA_T0` | 23.36 | 9.55 / 15.01 | 12 / 24 | 9.62 / 14.90 | 1.06 / 2.20 | 0.097 / 0.155 | 0.070 / 0.090 | 52 / 55 |
| 26 | `E11_T0_RG5` | 24.07 | 7.67 / 13.76 | 4 / 17 | 35.97 / 78.86 | 0.875 / 1.42 | 0.089 / 0.114 | 0.085 / 0.122 | 51 / 56 |
| 27 | `E11_ALT_T1` | 26.86 | 14.63 / 20.48 | 301 / 357 | 36.09 / 65.79 | 0.782 / 0.974 | 0.086 / 0.111 | 0.076 / 0.107 | 59 / 67 |
| 28 | `E11_AI_T0` | 26.96 | 14.85 / 27.46 | 5 / 17 | 34.15 / 59.21 | 1.06 / 1.75 | 0.112 / 0.155 | 0.114 / 0.188 | 60 / 68 |
| 29 | `E11_AR_T1` | 28.86 | 15.17 / 16.56 | 328 / 392 | 33.10 / 63.27 | 0.923 / 1.58 | 0.094 / 0.126 | 0.093 / 0.147 | 56 / 60 |
| 30 | `E11_BASE` | 29.07 | 14.16 / 17.66 | 278 / 380 | 37.50 / 86.18 | 0.902 / 1.62 | 0.087 / 0.120 | 0.084 / 0.132 | 52 / 57 |
| 31 | `E11_AL_T1` | 30.07 | 20.32 / 37.59 | 525 / 672 | 30.58 / 71.45 | 0.924 / 1.50 | 0.088 / 0.119 | 0.088 / 0.128 | 57 / 60 |
| 32 | `E11_SP_T1` | 30.57 | 15.06 / 18.75 | 348 / 388 | 35.71 / 77.36 | 1.04 / 2.13 | 0.091 / 0.127 | 0.095 / 0.165 | 51 / 54 |
| 33 | `E11_ALT_T0` | 31.82 | 20.99 / 49.06 | 6 / 17 | 53.29 / 111.49 | 1.59 / 3.73 | 0.140 / 0.241 | 0.147 / 0.319 | 59 / 64 |
| 34 | `E11_AS_T0` | 31.93 | 27.76 / 50.18 | 7 / 18 | 46.71 / 70.90 | 1.99 / 3.13 | 0.204 / 0.275 | 0.218 / 0.284 | 56 / 59 |
| 35 | `E11_AS_T1` | 33.00 | 14.50 / 19.12 | 247 / 410 | 50.72 / 76.30 | 1.76 / 2.77 | 0.176 / 0.249 | 0.182 / 0.235 | 58 / 63 |
| 36 | `E11_AST_T1` | 33.14 | 14.87 / 20.60 | 194 / 337 | 53.27 / 93.09 | 1.63 / 2.25 | 0.154 / 0.170 | 0.155 / 0.181 | 56 / 61 |
| 37 | `E11_AL_T0` | 33.71 | 21.71 / 69.32 | 16 / 48 | 47.06 / 146.20 | 1.72 / 4.85 | 0.123 / 0.270 | 0.135 / 0.333 | 56 / 59 |
| 38 | `E11_AST_T0` | 35.93 | 37.36 / 100.62 | 15 / 34 | 73.80 / 167.69 | 2.67 / 6.03 | 0.238 / 0.490 | 0.239 / 0.484 | 58 / 60 |
| 39 | `E11_AF_T0` | 37.43 | 151.25 / 553.17 | 69 / 256 | 163.24 / 534.40 | 9.19 / 33.41 | 0.225 / 0.512 | 0.335 / 0.978 | 53 / 57 |
| 40 | `E11_GASP_T0` | 38.93 | 329.38 / 1290.49 | 150 / 565 | 304.25 / 1189.57 | 19.76 / 76.82 | 0.208 / 0.568 | 0.346 / 1.17 | 50 / 52 |
| 41 | `E11_AR_T0` | 40.07 | 529.40 / 2077.95 | 152 / 593 | 545.57 / 2100.27 | 22.57 / 87.61 | 0.242 / 0.640 | 0.722 / 2.59 | 59 / 67 |
| 42 | `E11_SP_T0` | 41.21 | 1009.10 / 4013.89 | 186 / 728 | 897.34 / 3526.65 | 36.38 / 143.44 | 0.280 / 0.887 | 1.35 / 5.17 | 50 / 57 |
| 43 | `E11_T0` | 42.29 | 1126.86 / 4476.68 | 215 / 842 | 1083.93 / 4270.20 | 37.17 / 146.53 | 0.309 / 0.971 | 1.57 / 6.05 | 52 / 58 |

| Rank | ID | Mean rank | Output ATE (m) | Output jumps | Local map ATE (m) | Local shape (m) | Local scale error | Global drift per 100 m | Busy p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| 1 at $k$ = 4.3 | `E11_MGGA_NR_K43` | 1.86 | 5.29 / 8.07 | 4 / 17 | 5.33 / 8.08 | 0.394 / 0.407 | 0.049 / 0.058 | 0.045 / 0.053 | 214 / 224 |
| 2 at $k$ = 4.3 | `E11_MGNFGA_NR_K43` | 2.71 | 5.29 / 8.07 | 4 / 17 | 5.34 / 8.08 | 0.409 / 0.447 | 0.052 / 0.067 | 0.045 / 0.052 | 201 / 213 |
| 3 at $k$ = 4.3 | `E11_MGNF_NR_K43` | 3.50 | 5.29 / 8.07 | 4 / 17 | 8.21 / 11.53 | 0.401 / 0.457 | 0.052 / 0.067 | 0.045 / 0.050 | 198 / 214 |
| 4 at $k$ = 4.3 | `E11_MGGA_RG1_K43` | 3.93 | 6.52 / 10.39 | 18 / 37 | 6.55 / 10.40 | 0.408 / 0.428 | 0.052 / 0.061 | 0.050 / 0.058 | 223 / 245 |
| 5 at $k$ = 4.3 | `E11_MG_RG1_K43` | 4.29 | 6.00 / 8.21 | 4 / 17 | 7.76 / 13.62 | 0.452 / 0.472 | 0.052 / 0.057 | 0.046 / 0.066 | 224 / 235 |
| 6 at $k$ = 4.3 | `E11_MGGA_RG5_K43` | 4.71 | 6.81 / 10.28 | 11 / 23 | 6.89 / 10.51 | 0.415 / 0.434 | 0.053 / 0.066 | 0.053 / 0.076 | 221 / 240 |
| 7 at $k$ = 4.3 | `E11_BASE_K43` | 7.00 | 13.66 / 16.91 | 366 / 545 | 38.52 / 92.96 | 0.862 / 1.48 | 0.087 / 0.120 | 0.085 / 0.132 | 220 / 235 |

### 15.6 Decision, with the reason for each choice

1. The output transform is not applied open loop, so the outputs are the window's own poses, and $\mathbf{T}_{mw}$ stays in the code for a loop closure. With it every architecture had 67 to 525 output jumps per flight, the winner included (`E11_MGGA_T1`, 20.23 m against 5.29 m), because its yaw, fitted to one or two nearby keyframe pairs, swung by up to 164° on one flight and turns the output about a world origin up to 324 m away (context §32.2 item 2). This supersedes item 5 of the table of §14.10 for SITL.
2. The relative pose rows are turned off. On these flights the window alone published 5.29 m and 8.07 m, the best output of the ablation, and every architecture with rows lay between 5.43 m and 7.67 m (context §32.2 item 3). Without the transform the gate of Change 6 no longer rejects a drifting map, and every architecture whose map drifts then diverged on the 290 s flight, by 0.55 km to 4.5 km, so rows without a gate of their own are unsafe (context §32.2 item 1). The gate on the rows' own disagreement measured at 5 m (`E11_MGGA_RG5`) is the protection to add if a later configuration turns the rows back on.
3. Each keyframe culled from the local map is marginalised into a prior on its successor, which the local inertial BA then frees with its full inertial link into the active window, instead of fixing it behind ORB-SLAM3's weak link. This is the mechanism that anchors the map's scale in the long history the review asked for. It alone lowered the local scale error, from 0.087 to 0.049, and the local shape, from 0.90 m to 0.40 m, on every flight and at both core speeds, because the prior carries the inertial chain of every culled keyframe, the continuity of velocity that keeps the window's scale where the excitation is low. The culled keyframe still enters the global map with its points, observations and inertial factor.
4. After each cycle the map's yaw and translation are aligned to the window's poses of its keyframes. This is the mechanism that removes the map's pose drift, the local map ATE falling from 37.5 m to within 0.1 m of the window's error and the global drift from 8.4 % to 4.5 % per 100 m, while the alignment, a move along the null space of the map's cost, leaves its shape and scale unchanged.
5. The gauge is aligned to the window rather than held by the window's recovered NFR factors, and the marginalisation is kept rather than those factors. The factors gave the map the same scale and shape as the marginalisation (local scale error 0.052, shape 0.40 m, `E11_NF_NR`), but relative pose and roll pitch factors are invariant to the four gauge directions, so the map's placement still drifted (7.91 m against 5.33 m), and only with the gauge did they reach the winner (`E11_MGNFGA_NR`, rank 2, 5.34 m). They need the window to publish its marginalisation packets and the mapper to recover factors from each, which the marginalisation does not, for no measurable gain (context §32.2 item 10).
6. The excited anchors are not adopted, with or without a shared or latest scale and tilt. They were no better than the baseline on scale (0.086 to 0.242 against 0.087), the shared scale walked to 0.37 to 0.71 on two flights, and without the transform they diverged (context §32.2 items 6 and 7). A bridge across a stretch of constant velocity carries the window's scale and none of its own, so the anchor at its far end cannot correct the active window, and an inertial refinement of the scale is overconfident wherever its data hold no excitation. The scale prior at low excitation changed nothing measurable (context §32.2 item 8). The refinement over the excited segments only (`E11_GSRE_T0`) was stable but worse than the marginalisation and costs 4 ms more.
7. The architecture `E11_MGGA_NR` is selected. It ranks first of the 43 desktop configurations, mean rank 3.79 against 5.29 for the next, and is best or within 0.03 m and 0.003 of the best on every metric of §15.5 and is real time on the Raspberry Pi 5 and the Jetson Orin Nano Super, a busy p95 of 214 ms and 224 ms at $k$ = 4.3 with 0.1 % of the cycles over 300 ms, at the same accuracy as on the desktop. The remaining error, 2.8 m to 8.1 m by flight, is the window's take-off scale error and drift, which the maps now share exactly and which a scale refinement over the global map or a loop closure must remove.
8. The NFR fallback keeps its mapper and takes the same coupling, the rows and the output transform off in `sitl_config_vo_nfr.json`. As configured in §14.10 it oscillated too, 302 jumps per flight (`E11_NFRM_T1`), with the rows unguarded one replay reached 23.4 m (`E11_NFRM_T0`), and with both off it ranked third (`E11_NFRM_NR`, local map 5.32 m and 8.15 m, global drift 4.5 % per 100 m, busy p95 71 ms and 80 ms). It needs no gauge alignment, since it seeds each keyframe at the window's own pose (context §32.2 item 11).

### 15.7 Mathematical model

#### 15.7.1 The marginalisation of a culled keyframe

Let $c$ be the oldest keyframe of the local map when it is culled and $n$ its successor, with states $\mathbf{x}_c$ and $\mathbf{x}_n$ of pose, velocity and both biases. The factors of the local map that involve $c$ are its prior $\mathbf{r}_p(\mathbf{x}_c)$, left by the marginalisation of the keyframe before it, and the inertial factor $\mathbf{r}_{cn}(\mathbf{x}_c, \mathbf{x}_n)$, the whitened preintegration residual of `IntegratedImuMeasurement::residual` with the two bias random walk residuals. The difference of two states is the 15 vector

$$\mathbf{x} \boxminus \bar{\mathbf{x}} = \left(\mathbf{p} - \bar{\mathbf{p}},\ \log(\mathbf{R} \, \bar{\mathbf{R}}^\top),\ \mathbf{v} - \bar{\mathbf{v}},\ \mathbf{b}_g - \bar{\mathbf{b}}_g,\ \mathbf{b}_a - \bar{\mathbf{b}}_a\right),$$

which is the inverse of `PoseVelBiasState::applyInc`, a translation added and a rotation multiplied on the left. Stacking $\mathbf{r} = (\mathbf{r}_p, \mathbf{r}_{cn})$ and its Jacobian $\mathbf{J}$ with respect to the increments of $\mathbf{x}_c$ and $\mathbf{x}_n$ at their current values gives

$$\mathbf{H} = \mathbf{J}^\top \mathbf{J},$$

$$\mathbf{b} = \mathbf{J}^\top \mathbf{r},$$

partitioned into the blocks of $c$ and $n$. The Schur complement of the block of $c$ is the information that the culled keyframe leaves on its successor,

$$\mathbf{H}_p = \mathbf{H}_{nn} - \mathbf{H}_{nc} \, \mathbf{H}_{cc}^{-1} \, \mathbf{H}_{cn},$$

$$\mathbf{b}_p = \mathbf{b}_n - \mathbf{H}_{nc} \, \mathbf{H}_{cc}^{-1} \, \mathbf{b}_c.$$

With the Cholesky factor $\mathbf{H}_p = \mathbf{U}^\top \mathbf{U}$ and $\mathbf{r}_0 = \mathbf{U}^{-\top} \mathbf{b}_p$, the prior on $n$ is the residual

$$\mathbf{r}_p(\mathbf{x}_n) = \mathbf{U} \, (\mathbf{x}_n \boxminus \bar{\mathbf{x}}_n) + \mathbf{r}_0,$$

whose gradient and information at $\bar{\mathbf{x}}_n$ are $\mathbf{U}^\top \mathbf{r}_0 = \mathbf{b}_p$ and $\mathbf{U}^\top \mathbf{U} = \mathbf{H}_p$, so it reproduces the marginal exactly at the linearisation point. The first keyframe has no prior, and it is given one of 1 mm in position, $10^{-4}$ rad in rotation, 0.5 m/s in velocity, $10^{-3}$ rad/s in gyroscope bias and 0.05 m/s² in accelerometer bias, which fixes the gauge that the fixed keyframe fixed before. When the inertial chain is broken, so that no factor joins $c$ to $n$, the prior is dropped and the next culled keyframe seeds a new one. The visual observations of $c$ are not marginalised, as in ORB-SLAM3's inertial only priors, so the prior holds no landmark and stays a dense block of 15 columns.

#### 15.7.2 The gauge aligned to the window

With $\mathbf{p}_k$ the map's position of keyframe $k$ and $\mathbf{q}_k$ the window's, kept in `mvpVioPose` in the window's current world, and their centroids $\bar{\mathbf{p}}$ and $\bar{\mathbf{q}}$, the yaw that best aligns the centred horizontal positions is

$$\psi = \operatorname{atan2}\left(\sum_k (a_{k,x} b_{k,y} - a_{k,y} b_{k,x}),\ \sum_k (a_{k,x} b_{k,x} + a_{k,y} b_{k,y})\right),$$

with $\mathbf{a}_k = \mathbf{p}_k - \bar{\mathbf{p}}$ and $\mathbf{b}_k = \mathbf{q}_k - \bar{\mathbf{q}}$, the closed form of the two dimensional Procrustes problem. Every pose, velocity and prior linearisation point of the map moves by

$$\mathbf{p} \mapsto \mathbf{R}_z(\psi) \, (\mathbf{p} - \bar{\mathbf{p}}) + \bar{\mathbf{q}},$$

$$\mathbf{R} \mapsto \mathbf{R}_z(\psi) \, \mathbf{R},$$

$$\mathbf{v} \mapsto \mathbf{R}_z(\psi) \, \mathbf{v}.$$

A rotation about gravity and a translation lie in the null space of the visual and inertial factors, which see only relative poses and the direction of gravity, so the move changes no residual of the map, and the landmarks, held relative to their host keyframes, move with them. The prior of §15.7.1 is moved with its linearisation point, and its information, expressed in the increments of a translation and a left rotation, is invariant to a rotation about gravity to first order. Note, 2026-11-29. The yaw of this section, fitted to the centred horizontal positions, is undefined when the keyframes share one horizontal point, and a full SITL run turned the local map about $z$ by up to 169.5° between cycles during the take-off and a hover, a defect the position metrics of context §32 could not see. The final implementation, `vio_vislam_architecture.md` §3.5.10 and Change F17, fits the yaw to the keyframes' orientations, $\psi = \operatorname{atan2}(M_{10} - M_{01}, M_{00} + M_{11})$ with $\mathbf{M} = \sum_k \mathbf{R}_k \mathbf{R}^{\ast\top}_k$, which left every metric of §15.5 within 0.02 m and bounded the yaw step between cycles to 0.2° (context §32.2 item 12).

### 15.8 Changes

#### Change 30. The marginalisation of culled keyframes, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

The header gains the prior and its helpers in the private section, after `mpStableCycles` (`include/basalt/vi_estimator/local_mapper_vi.h:82`), with the 15 vector aliases at file scope in the header's namespace `basalt::lmvi`.

```cpp
namespace lmvi {
using Vec15 = Eigen::Matrix<double, 15, 1>;
using Mat15 = Eigen::Matrix<double, 15, 15>;
}  // namespace lmvi
```

```cpp
    // Prior on the oldest keyframe left by the marginalisation of the
    // keyframes culled before it, valid while their inertial chain is unbroken.
    struct Prior {
        bool mValid = false;
        int64_t mTNs = -1;
        PoseVelBiasState<double> mX0;
        lmvi::Mat15 mU;
        lmvi::Vec15 mR0;
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
    Prior mpPrior;

    // The increment that carries x0 to x.
    static lmvi::Vec15 BoxMinus(const PoseVelBiasState<double>& x,
                                const PoseVelBiasState<double>& x0);
    // Whitened inertial residual between a and b with the bias random walk.
    VecX ImuResidual(const IntegratedImuMeasurement<double>& m,
                     const PoseVelBiasState<double>& a,
                     const PoseVelBiasState<double>& b) const;
    // Marginalises the oldest keyframe, about to be culled, into a prior on
    // its successor.
    void MarginaliseOldest(int64_t t_ns);
```

`RemoveKeyframeState` (`src/vi_estimator/local_mapper_vi.cpp:118`) marginalises before it erases anything, so the culled keyframe's inertial factor is still held.

```cpp
void LocalMapperVI::RemoveKeyframeState(int64_t t_ns) {
    MarginaliseOldest(t_ns);
    mvpVioPose.erase(t_ns);
```

The marginalisation, after `ReintegrateStale` in the same file. The Jacobian is taken by forward differences, 30 evaluations of a 30 row residual per culled keyframe, as measured.

```cpp
lmvi::Vec15 LocalMapperVI::BoxMinus(const PoseVelBiasState<double>& x,
                                    const PoseVelBiasState<double>& x0) {
    lmvi::Vec15 d;
    d.head<3>() = x.T_w_i.translation() - x0.T_w_i.translation();
    d.segment<3>(3) = (x.T_w_i.so3() * x0.T_w_i.so3().inverse()).log();
    d.segment<3>(6) = x.vel_w_i - x0.vel_w_i;
    d.segment<3>(9) = x.bias_gyro - x0.bias_gyro;
    d.segment<3>(12) = x.bias_accel - x0.bias_accel;
    return d;
}

LocalMapperVI::VecX LocalMapperVI::ImuResidual(
    const IntegratedImuMeasurement<double>& m,
    const PoseVelBiasState<double>& a,
    const PoseVelBiasState<double>& b) const {
    const PoseVelState<double> s0(a.t_ns, a.T_w_i, a.vel_w_i);
    const PoseVelState<double> s1(b.t_ns, b.T_w_i, b.vel_w_i);
    const double dt = m.get_dt_ns() * 1e-9;
    VecX r(15);
    r.head<9>() = m.get_sqrt_cov_inv() *
                  m.residual(s0, mpG, s1, a.bias_gyro, a.bias_accel);
    r.segment<3>(9) = (b.bias_gyro - a.bias_gyro)
                          .cwiseProduct(mpGyroBiasSqrtWeight) /
                      std::sqrt(dt);
    r.segment<3>(12) = (b.bias_accel - a.bias_accel)
                           .cwiseProduct(mpAccelBiasSqrtWeight) /
                       std::sqrt(dt);
    return r;
}

void LocalMapperVI::MarginaliseOldest(int64_t t_ns) {
    if (frame_states.empty() || frame_states.begin()->first != t_ns) return;
    const auto itC = frame_states.begin();
    const auto itN = std::next(itC);
    if (itN == frame_states.end()) return;
    const auto itM = mImuMeas.find(t_ns);
    if (itM == mImuMeas.end() ||
        t_ns + itM->second.get_dt_ns() != itN->first) {
        mpPrior.mValid = false;
        return;
    }
    const PoseVelBiasState<double>& xc = itC->second.getState();
    const PoseVelBiasState<double>& xn = itN->second.getState();

    // The culled keyframe's own prior, or the one that fixes the gauge.
    PoseVelBiasState<double> x0 = xc;
    lmvi::Mat15 U;
    lmvi::Vec15 r0 = lmvi::Vec15::Zero();
    if (mpPrior.mValid && mpPrior.mTNs == t_ns) {
        x0 = mpPrior.mX0;
        U = mpPrior.mU;
        r0 = mpPrior.mR0;
    } else {
        lmvi::Vec15 sigma;
        sigma << 1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4, 0.5, 0.5, 0.5, 1e-3,
            1e-3, 1e-3, 0.05, 0.05, 0.05;
        U = sigma.cwiseInverse().asDiagonal();
    }
    const IntegratedImuMeasurement<double>& meas = itM->second;
    auto residual = [&](const PoseVelBiasState<double>& a,
                        const PoseVelBiasState<double>& b) {
        VecX r(30);
        r.head<15>() = U * BoxMinus(a, x0) + r0;
        r.tail<15>() = ImuResidual(meas, a, b);
        return r;
    };
    const VecX r = residual(xc, xn);
    MatX J(30, 30);
    for (int c = 0; c < 30; ++c) {
        PoseVelBiasState<double> a = xc, b = xn;
        lmvi::Vec15 inc = lmvi::Vec15::Zero();
        inc[c % 15] = kNumericStep;
        (c < 15 ? a : b).applyInc(inc);
        J.col(c) = (residual(a, b) - r) / kNumericStep;
    }
    const MatX H = J.transpose() * J;
    const VecX g = J.transpose() * r;
    MatX Hcc = H.topLeftCorner(15, 15);
    Hcc.diagonal().array() += 1e-9;
    const MatX HncHccInv =
        H.bottomLeftCorner(15, 15) * Hcc.ldlt().solve(MatX::Identity(15, 15));
    MatX Hp = H.bottomRightCorner(15, 15) -
              HncHccInv * H.topRightCorner(15, 15);
    Hp = 0.5 * (Hp + Hp.transpose());
    Hp.diagonal().array() += 1e-9;
    const VecX bp = g.tail(15) - HncHccInv * g.head(15);
    const Eigen::LLT<MatX> llt(Hp);
    if (llt.info() != Eigen::Success) {
        mpPrior.mValid = false;
        return;
    }
    mpPrior.mU = llt.matrixU();
    mpPrior.mR0 =
        mpPrior.mU.transpose().triangularView<Eigen::Lower>().solve(bp);
    mpPrior.mX0 = xn;
    mpPrior.mTNs = itN->first;
    mpPrior.mValid = true;
}
```

`kNumericStep` joins the constants of the header (`include/basalt/vi_estimator/local_mapper_vi.h:88`).

```cpp
    static constexpr double kNumericStep = 1e-6;
```

In `LocalInertialBa`, the previous keyframe that carries the prior is joined to the active window by its inertial factor at full information instead of the weak link (`src/vi_estimator/local_mapper_vi.cpp:333`), and is free rather than fixed (`:348`).

```cpp
    const bool priorOnPrev = mpPrior.mValid && mpPrior.mTNs == prev;
    std::optional<IntegratedImuMeasurement<double>> weak;
    const auto itPrev = mImuMeas.find(prev);
    const auto itIv = mpIntervals.find(first);
    const bool linked = itPrev != mImuMeas.end() &&
                        itIv != mpIntervals.end() &&
                        itIv->second.mStartTNs == prev;
    if (linked && priorOnPrev) {
        ild.imu_meas[prev] = &itPrev->second;
    } else if (linked) {
        const PoseVelBiasState<double>& s = frame_states.at(prev).getState();
        weak.emplace(prev, s.bias_gyro, s.bias_accel);
        const Vec3 a = kPrevLinkScale * mpAccelCov;
        const Vec3 g = kPrevLinkScale * mpGyroCov;
        for (const ImuData<double>& d : itIv->second.mvSamples)
            weak->integrate(d, a, g);
        ild.imu_meas[prev] = &*weak;
    }

    std::vector<char> vFixed(aom.total_size, 0);
    for (const auto& [t_ns, idx] : aom.abs_order_map) {
        if (window.count(t_ns) || (priorOnPrev && t_ns == prev)) continue;
```

The prior enters the cost, the dense system and the model decrease of every iteration, beside the linearisation (`:368`, `:380`, `:401`).

```cpp
    const int prevCol = aom.abs_order_map.at(prev).first;
    auto priorResidual = [&](const PoseVelBiasState<double>& x) {
        return lmvi::Vec15(mpPrior.mU * BoxMinus(x, mpPrior.mX0) +
                           mpPrior.mR0);
    };
    auto priorError = [&]() {
        return priorOnPrev ? 0.5 * priorResidual(
                                       frame_states.at(prev).getState())
                                       .squaredNorm()
                           : 0.0;
    };
    double err = lqr->linearizeProblem() + priorError();
```

```cpp
        lqr->get_dense_H_b(H, b);
        lmvi::Mat15 Jp;
        lmvi::Vec15 rp;
        if (priorOnPrev) {
            const PoseVelBiasState<double> x = frame_states.at(prev).getState();
            rp = priorResidual(x);
            for (int d = 0; d < 15; ++d) {
                PoseVelBiasState<double> xd = x;
                lmvi::Vec15 inc = lmvi::Vec15::Zero();
                inc[d] = kNumericStep;
                xd.applyInc(inc);
                Jp.col(d) = (priorResidual(xd) - rp) / kNumericStep;
            }
            H.block<15, 15>(prevCol, prevCol) += Jp.transpose() * Jp;
            b.segment<15>(prevCol) += Jp.transpose() * rp;
        }
```

```cpp
        double lDiff = lqr->backSubstitute(inc);
        if (priorOnPrev) {
            const lmvi::Vec15 dr = Jp * inc.segment<15>(prevCol);
            lDiff -= dr.dot(rp + 0.5 * dr);
        }
        for (auto& [t_ns, state] : frame_states)
            state.applyInc(inc.segment<POSE_VEL_BIAS_SIZE>(
                aom.abs_order_map.at(t_ns).first));
        const double errNew = lqr->linearizeProblem() + priorError();
```

The rejected step's recomputation of `err` adds `priorError()` in the same way.

Rationale. The fixed previous keyframe with a hundredth of the inertial information passed the map nothing of its history but one pose, so its scale was re-estimated every cycle from 3 s that hold no excitation at cruise. The prior passes the whole inertial chain in 15 columns, so the adjustment's cost is unchanged (52 ms against 52 ms of busy p95) and the scale is that of the history. Backwards compatibility. The NFR mapper is untouched. The global map receives the culled keyframe exactly as before, since `ArchiveKeyframe` runs before `RemoveKeyframeState`. The first cycles, before any keyframe is culled, behave as before.

#### Change 31. The gauge aligned to the window, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

The header declares the alignment beside `LocalInertialBa` (`include/basalt/vi_estimator/local_mapper_vi.h:97`).

```cpp
    // Moves the map by the yaw and translation that best align its keyframes'
    // positions to the estimator's, leaving its shape and scale unchanged.
    void AlignGauge();
```

`OptimiseMap` aligns after the adjustment (`src/vi_estimator/local_mapper_vi.cpp:187`).

```cpp
    ReintegrateStale();
    LocalInertialBa();
    AlignGauge();
```

```cpp
void LocalMapperVI::AlignGauge() {
    std::vector<Vec3> vMap, vVio;
    for (const auto& [t_ns, state] : frame_states) {
        const auto itV = mvpVioPose.find(t_ns);
        if (itV == mvpVioPose.end()) continue;
        vMap.push_back(state.getState().T_w_i.translation());
        vVio.push_back(itV->second.translation());
    }
    if (vMap.size() < 2) return;
    Vec3 cMap = Vec3::Zero(), cVio = Vec3::Zero();
    for (size_t k = 0; k < vMap.size(); ++k) {
        cMap += vMap[k];
        cVio += vVio[k];
    }
    cMap /= double(vMap.size());
    cVio /= double(vVio.size());
    double sinSum = 0, cosSum = 0;
    for (size_t k = 0; k < vMap.size(); ++k) {
        const Vec3 a = vMap[k] - cMap, b = vVio[k] - cVio;
        sinSum += a.x() * b.y() - a.y() * b.x();
        cosSum += a.x() * b.x() + a.y() * b.y();
    }
    const Sophus::SO3d Rz = Sophus::SO3d::rotZ(std::atan2(sinSum, cosSum));
    auto move = [&](PoseVelBiasState<double>& x) {
        x.T_w_i = Sophus::SE3d(Rz * x.T_w_i.so3(),
                               Rz * (x.T_w_i.translation() - cMap) + cVio);
        x.vel_w_i = Rz * x.vel_w_i;
    };
    for (auto& [t_ns, state] : frame_states) {
        PoseVelBiasState<double> x = state.getState();
        move(x);
        state = PoseVelBiasStateWithLin<double>(
            t_ns, x.T_w_i, x.vel_w_i, x.bias_gyro, x.bias_accel, false);
    }
    if (mpPrior.mValid) move(mpPrior.mX0);
}
```

Rationale. The map places new keyframes by the window's relative motion and fixed its gauge on its own estimate, so its placement integrated every error of its adjustment. Aligning it to the window keeps its placement on the window's, which its consumers, the global map, the visualiser and a future loop closure, compare against, at the cost of one pass over the 11 keyframes of the map. Backwards compatibility. The relative pose rows compare relative poses and are indifferent to the move. The global map takes the aligned pose of each keyframe at its archive.

#### Change 32. Configuration, `data/sitl_config_vo.json`, `data/sitl_config_vo_pi4.json`, `data/sitl_config_vo_nfr.json`

The three SITL profiles turn the rows and the output transform off, lines 42 and 45 of each.

```json
        "config.vio_local_map_pos_std": 0.0,
        "config.vio_global_map_drift_pos_std": 0.0,
```

Rationale. §15.6 items 1, 2 and 8. The code of the rows, the transform and its gate stays for a loop closure. Backwards compatibility. Every other source keeps its values. The window still publishes keyframes to the mapper and receives its poses, which it no longer uses while both keys are 0.

#### Change 33. Documentation, `doc/LocalMapper.md`, `context/vio_config_json.md`

`doc/LocalMapper.md` gains a subsection after §13.9 describing the marginalisation of §15.7.1 and the gauge of §15.7.2, and `context/vio_config_json.md` records the SITL values of the two keys of Change 32 with this section as their reason.

### 15.9 Blast radius and validation

| Symbol | Change | Consumers |
|---|---|---|
| `LocalMapperVI::RemoveKeyframeState`, `MarginaliseOldest` | 30 | `MapperBase::CullRedundantKeyframes` |
| `LocalMapperVI::LocalInertialBa` | 30 | `LocalMapperVI::OptimiseMap` |
| `LocalMapperVI::AlignGauge` | 31 | `LocalMapperVI::OptimiseMap` |
| `vio_local_map_pos_std`, `vio_global_map_drift_pos_std` in the SITL profiles | 32 | `SqrtKeypointVioEstimator::GetLocalMapPoses`, `GetGlobalMapPairs` |

Validation. The 252 replays of context §32 ran the harness that Changes 30 and 31 transcribe, with the switches removed. The code of Changes 30 and 31 was then applied to a copy of the working tree's `local_mapper_vi.h` and `local_mapper_vi.cpp`, passed a syntax check, and was built on the scratch branch `abl7_plan` of `/ws/scratch/vislam_rt/final/basalt`, where `E11_PLAN`, that build with the configuration of Change 32, reproduced `E11_MGGA_NR` on every flight within 0.01 m of output and local map ATE (4.03, 2.82, 6.26 and 8.07 m of output). Outstanding are `test_vio` and `test_nfr` on the change, a replay of the transcribed code at $k$ = 4.3 (its branch lacks the slowdown, so the edge figures of §15.5 rest on the harness), the square bags of §14, and a run on the Raspberry Pi 4B profile, whose $k$ = 10 was not measured.

### 15.10 Deliberately not done

1. The excited anchors, the shared and latest scale and tilt refinements and the scale prior at low excitation (§15.6 item 6).
2. The window's recovered NFR factors in the adjustment, equal to the marginalisation with the gauge but needing the window's marginalisation packets (§15.6 item 5).
3. The row gate on the rows' own disagreement, needed only if the rows are turned back on, measured at 5 m in `E11_MGGA_RG5`.
4. Marginalising the culled keyframe's visual observations, which would turn the 15 column prior into one over every covisible keyframe at the cost of the dense block the adjustment now avoids.
5. The window's take-off scale error, which sets the remaining error of both maps and belongs to a scale refinement of the global map or a loop closure.

### 15.11 The selected architecture

The final system keeps the window of §6 and §10 and the local mapper of §14.10, with the changes of this section. The table lists the components that differ from §14.10.

| Level | Component | Setting | Change | Measured by |
|---|---|---|---|---|
| 1, window | use of the map | no relative pose rows | 32 | `E11_MGGA_NR`, `E11_T0_NR` |
| 1 | output | the window's own poses, $\mathbf{T}_{mw}$ kept for a loop closure | 32 | `E11_MGGA_NR`, `E11_MGGA_T1` |
| 2, local mapper | constant level | the previous keyframe free under the prior left by the marginalisation of every culled keyframe, joined to the active window at full inertial information | 30 | `E11_MG_*`, `E11_MGGA_*` |
| 2 | gauge | the map's yaw and translation aligned to the window after each cycle | 31 | `E11_GA_*`, `E11_MGGA_*` |

VIO with the local inertial BA, the marginalised history and the gauge anchored to the window, `E11_MGGA_NR`, selected. The window publishes its own pose and every keyframe. The mapper adjusts every keyframe of its last 3 s and the previous keyframe under the prior of every keyframe culled before it, aligns the result to the window's poses, and archives each culled keyframe to the global map after marginalising it. On the four flights it published 5.29 m and 8.07 m with 4 to 17 jumps, kept a local map of 5.33 m and 8.08 m with a shape of 0.40 m and a scale error of 0.049, and a global map drifting 4.5 % and 5.3 % per 100 m, with a busy p95 of 52 ms on the desktop and 214 ms and 224 ms at $k$ = 4.3.

```text
     LEVEL 1, VIO WINDOW, every frame                         LEVEL 2, LIBA MAPPER, every keyframe, ONE CORE
     ================================                         ==============================================
+----------------------------------------+
| Frame and IMU samples. Optical flow    |
| tracks the keypoints and the IMU is    |
| preintegrated between frames.          |
+----------------------------------------+
                    v
+----------------------------------------+ keyframes          +----------------------------------------+
| Window of Bs_tri02_cc. Stationary      |------------------->| Ingest every keyframe from the         |
| terms, baseline 0.2, synchronous       |                    | release at 0.3 s spacing. Detect 600   |
| coarse jobs converged at 3 installs of |                    | ORB corners and match the 10 newest    |
| at most 0.02, LM over 3 states stopped |                    | keyframes.                             |
| at 1e-3. No relative pose rows.        |                    |                                        |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             v
+----------------------------------------+ g, s corrections   +----------------------------------------+
| Coarse gravity and scale job after     |------------------->| At each correction, take its rotation  |
| each marginalisation, synchronous,     |                    | in full and move the map's scale       |
| installed at once. Fold at the coarse  |                    | halfway to the window's corrected      |
| convergence.                           |                    | scale.                                 |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Cull past 3.3 s. MARGINALISE each      |
| Publish the window's own pose and      |                    | culled keyframe with its prior and     |
| keyframe poses.                        |                    | inertial factor into a PRIOR on its    |
|                                        |                    | successor, then archive it to the      |
|                                        |                    | GLOBAL MAP (level 0, green) with its   |
|                                        |                    | points, observations and factor.       |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, red), every keyframe  |
                    |                                         | of the last 3 s and at most 150        |
                    |                                         | landmarks, with the PREVIOUS keyframe  |
                    |                                         | (level 1, dark red) FREE under the     |
                    |                                         | prior and joined at full inertial      |
                    |                                         | information. Local inertial BA, 4      |
                    |                                         | iterations, aborted on a queued        |
                    |                                         | keyframe.                              |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                       window poses      +----------------------------------------+
                    |                     ------------------->| GAUGE. Rotate the map about gravity    |
                    |                                         | and translate it onto the window's     |
                    |                                         | poses of its keyframes. Shape and      |
                    |                                         | scale unchanged.                       |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+                    +----------------------------------------+
| OUTPUT. The window's own pose. T_mw is |                    | LOCAL MAP for decisions, GLOBAL MAP    |
| kept for a loop closure only.          |                    | for planning, both in the window's     |
|                                        |                    | world. Log every keyframe and level.   |
+----------------------------------------+                    +----------------------------------------+
```

## References

[1] T. Qin, P. Li and S. Shen, VINS-Mono, a robust and versatile monocular visual-inertial state estimator, IEEE Transactions on Robotics 34(4), 2018. https://arxiv.org/abs/1708.03852

[2] S. Leutenegger, OKVIS2, realtime scalable visual-inertial SLAM with loop closure, arXiv:2202.09199, 2022. https://arxiv.org/abs/2202.09199

[3] V. Usenko, N. Demmel, D. Schubert, J. Stückler and D. Cremers, Visual-inertial mapping with non-linear factor recovery, IEEE Robotics and Automation Letters 5(2), 2020.

[4] H. Liu, M. Chen, G. Zhang, H. Bao and Y. Bao, ICE-BA, incremental, consistent and efficient bundle adjustment for visual-inertial SLAM, CVPR 2018. https://openaccess.thecvf.com/content_cvpr_2018/html/Liu_ICE-BA_Incremental_Consistent_CVPR_2018_paper.html

[5] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel and J. D. Tardós, ORB-SLAM3, an accurate open-source library for visual, visual-inertial and multi-map SLAM, IEEE Transactions on Robotics 37(6), 2021. Code read at `../../orb_slam3/src/Optimizer.cc` and `LocalMapping.cc`.

[6] H. Strasdat, A. J. Davison, J. M. M. Montiel and K. Konolige, Double window optimisation for constant time visual SLAM, ICCV 2011. https://www.doc.ic.ac.uk/~ajd/Publications/strasdat_etal_iccv2011.pdf

[7] G. Sibley, C. Mei, I. Reid and P. Newman, Adaptive relative bundle adjustment, Robotics: Science and Systems 2009. https://www.robots.ox.ac.uk/~lav/Papers/sibley_etal_rss2009/sibley_etal_rss2009.pdf

[8] Y. Zhao, J. S. Smith and P. A. Vela, Good graph to optimize, cost-effective, budget-aware bundle adjustment in visual SLAM, arXiv:2008.10123, 2020. https://arxiv.org/abs/2008.10123

[9] Raspberry Pi Ltd, Benchmarking Raspberry Pi 5, 2024. https://www.raspberrypi.com/news/benchmarking-raspberry-pi-5/

[10] Geekbench 6 browser, NVIDIA Jetson Orin Nano Developer Kit, single core results of 778 to 809, 2024 to 2025. https://browser.geekbench.com/v6/cpu/13369516

[11] HotHardware, Ryzen 9 9950X single thread score in a leaked Geekbench 6.3 result, 3,359 at 5.7 GHz, 2024. https://hothardware.com/news/ryzen-9-9950x-achieves-insanely-high-single-thread-score-at-6ghz-in-leaked

[12] Y. Yang and G. Huang, Observability analysis of aided INS with heterogeneous features of points, lines and planes, arXiv:1805.05876, §7. https://arxiv.org/abs/1805.05876

[13] T. Schneider, M. Li, M. Burri, J. Nieto, R. Siegwart and I. Gilitschenski, Visual-inertial self-calibration on informative motion segments, ICRA 2017, arXiv:1708.02382. https://arxiv.org/abs/1708.02382

[14] T. Schneider, M. Li, C. Cadena, J. Nieto and R. Siegwart, Observability-aware self-calibration of visual and inertial sensors for ego-motion estimation, IEEE Sensors Journal, arXiv:1901.07242. https://arxiv.org/abs/1901.07242

[15] L. von Stumberg and D. Cremers, DM-VIO, delayed marginalization visual-inertial odometry, IEEE Robotics and Automation Letters 7, 2022, arXiv:2201.04114. https://arxiv.org/abs/2201.04114

[16] L. von Stumberg, V. Usenko and D. Cremers, Direct sparse visual-inertial odometry using dynamic marginalization, ICRA 2018, arXiv:1804.05625. https://arxiv.org/abs/1804.05625

[17] A. Rosinol, M. Abate, Y. Chang and L. Carlone, Kimera, an open-source library for real-time metric-semantic localization and mapping, ICRA 2020, arXiv:1910.02490. https://arxiv.org/abs/1910.02490
