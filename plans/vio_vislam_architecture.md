# The Final VIO and Local VISLAM Architectures

Status, 2026-11-29. Changes F1 to F15 are implemented in the working tree, applied as the patch `git diff base final` of the scratch copy, which was built, unit tested and replayed (§4.9), so the working tree's files are byte identical to that copy's. Changes F16 to F19, the outcome of the seventh ablation, were built, unit tested and replayed on the scratch branch `final2` (§4.9) and applied to the working tree on 2026-11-29, whose `local_mapper_vi.h`, `local_mapper_vi.cpp`, `test_vio.cpp` and three SITL profiles are byte identical to that branch's and to its validated configurations. The host build with `-Werror`, the unit tests and the replays on the host are outstanding (§4.9). Note, 2026-11-29. This line previously stated that the plan was complete at F15, before the seventh ablation found the output transform's oscillation and the visual inertial map's drift on long flights.

## 1. Introduction

### 1.1 The problem

The target is a two level visual inertial SLAM system for a multirotor whose computer is a Raspberry Pi 4B, a Raspberry Pi 5 or a Jetson Orin Nano Super. The first level is the VIO window of `SqrtKeypointVioEstimator`, which runs at the camera's frame rate and publishes the pose. The second level is a local mapper on its own thread, which refines a longer window of keyframes and their landmarks, feeds its refined poses back to the window and passes every keyframe it releases to a global map that a later loop closure can optimise. Five requirements were set before the first experiment (`vislam_ablation.md` §1).

1. The local map and the VIO window must hold scale and gravity, neither shrinking nor tilting.
2. The local mapper must run in real time beside the VIO, on one core of the edge device.
3. The VIO must run in real time.
4. The VIO scale must converge in both fast and slow take-offs.
5. The architecture must be chosen from the literature and grounded in a measured comparison.

The working tree at the start of this plan holds the machinery of the earlier plans `stationary_warm_start.md`, `local_mapper_vislam.md` and `vio_abs_pose_fix.md`, namely the gravity and scale period with delayed marginalisation, the relative pose rows from the mapper into the window, the output transform $\mathbf{T}_{mw}$, the `MapperBase` abstraction with the NFR mapper `LocalMapper` and the visual inertial mapper `LocalMapperVI`, and their logs. None of the decisions of the six ablations that followed is in it.

### 1.2 The ablation record

Seven ablations decided the architecture, on 2,074 replays of recorded SITL flights. Their design, candidate code and decisions are `vislam_ablation.md` §1 to §15, and their results, mechanisms and the index of every experiment identifier are `../context/vislam_ablation_study.md` §1 to §32 and Appendix A. The seventh replayed four whole flights of 160 s to 290 s, `telemetry_121` to `124`, from the ground through a cruise of 800 m to 1,200 m to the landing, on the same harness. Note, 2026-11-29. This paragraph previously counted six ablations and 1,790 replays. The first two ablations replayed ROS bags of spiral and climb flights through the `slam` package (`/ws/scratch/ablation`, logs under `/ws/logs/slam_ablation`). The last four replayed the four square trajectory bags `t40`, `t107`, `t115` and `t120` through `basalt_slam` at sensor rate with the mapper alone on one core, and emulated the edge devices by dilating the mapper thread's time by $k$ = 4.3 for the Pi 5 and the Orin Nano Super and $k$ = 10 for the Pi 4B (`/ws/scratch/vislam_rt`, context §27.1 and §28.1).

Each ablation selected one architecture, which the next ablation took as its base. The table gives each selection with the measurement that decided it. A cell with two values is the mean over the bags and then the worst bag.

| Ablation | Question | Replays | Selected | Deciding measurement | Record |
|---|---|---|---|---|---|
| 1 | which window, coupling and output | 477 | the window `Bs_tri02_cc`, synchronous coarse jobs, fold at the coarse convergence (0.02, 3), triangulation baseline 0.2, step tolerance $10^{-3}$, output from the window | output error RMS 1.96 m over seven bags, 1 of 28 replays above 5 m against 2 of 7 for the working tree, VIO `measure` p95 11 ms | plan §6, context §16 to §17 |
| 2 | which second level mapper, and how the levels exchange information | 633 | the NFR mapper following the window's corrections, relative pose rows from the fold, raw keyframes to the mapper | output RMS 1.90 against 2.02 m without rows, map drift 9.4 against 12.0 %, the only mapper real time on four cores (busy p95 111 to 116 ms) | plan §9, context §23 to §25 |
| 3 | can a visual inertial mapper be real time on one core | 112 | `LocalMapperVI` with ORB-SLAM3's local inertial BA, 3 s map, 10 inertial keyframes, 150 landmarks, 4 abortable iterations, neighbour matching | map ATE 2.83 / 3.49 m against 3.16 / 3.86 m for the bounded NFR mapper, busy p95 81 / 86 ms | plan §11, context §27 |
| 4 | map levels, the take-off, $\mathbf{T}_{mw}$ and the edge devices | 200 | three map levels and a global map, 600 ORB corners, 10 neighbours, the $\mathbf{T}_{mw}$ gate, device profiles | at $k$ = 4.3 busy p95 181 / 192 ms against the 300 ms spacing, map 3.32 / 4.58 m | plan §12, context §28 |
| 5 | the take-off keyframes of the local mapper | 120 | start at the fold and archive the take-off poses to the global map | map after the fold 2.87 / 4.32 m against 3.43 / 6.51 m when the take-off keyframes were held | plan §13, context §29 |
| 6 | the active window, a covisible constant history, and the take-off keyframes again | 248 | every keyframe of the last 3 s active, one fixed, start at the release, scale blended at $w$ = 0.5, spacing before the fold (`E10_W05_SP`) | map after the fold 2.57 / 3.69 m on the desktop and 3.22 / 3.89 m at $k$ = 4.3 against 2.73 / 3.69 m and 3.67 / 4.69 m for the archive, take-off keyframes at 0.45 m with their observations | plan §14, context §30 |
| 7 | the scale and pose drift of the local mapper and the output oscillation on long flights | 284 | culled keyframes marginalised into a prior on their successor, the map's gauge aligned to the window after each cycle, rows and $\mathbf{T}_{mw}$ off in every SITL profile (`E11_MGGA_NR`), the NFR fallback with the same coupling (`E11_NFRM_NR`) | first of 43 configurations by mean rank, output 5.29 / 8.07 m with 4 / 17 jumps against 14.16 / 17.66 m and 278 / 380, local map 5.33 / 8.08 m against 37.50 / 86.18 m, local scale error 0.049 against 0.087, global drift 4.5 against 8.4 % per 100 m, busy p95 214 / 224 ms at $k$ = 4.3 | plan §15, context §32 |

The second ablation's 633 replays include the late starts and the replays that lost frames to leaked shared memory, which §8.5 of the ablation plan excludes from its comparisons.

### 1.3 The final choice

The final system has one window and two interchangeable second levels.

1. VIO with the local visual inertial SLAM, the selected architecture. The window is `Bs_tri02_cc` with its gravity and scale period folded at the coarse convergence. The second level is `LocalMapperVI`, which follows every gravity and scale correction of the window from the release, blends its own scale with the window's at $w$ = 0.5, keeps a map of 3.3 s whose last 3 s are solved by ORB-SLAM3's local inertial bundle adjustment on one core, marginalises each keyframe it culls into a prior on its successor, which the adjustment frees, aligns its yaw and translation to the window's poses after each cycle, and archives every keyframe it culls, the take-off keyframes included, with their points and observations, to a global map. The window publishes its own pose, and the relative pose rows and $\mathbf{T}_{mw}$ stay in the code for a loop closure, off in every SITL profile. It is real time on the desktop, the Pi 5 and the Orin Nano Super, and a profile scaled for the Pi 4B is provided. Note, 2026-11-29. This item previously had the map's poses enter the window as rows from the fold and the outputs carry $\mathbf{T}_{mw}$ under its gate, which the seventh ablation found to oscillate and to diverge on long flights (§3.4.5), and fixed the previous keyframe instead of marginalising into it.
2. VIO with the NFR mapper, the fallback. The window is the same, and the second level is the NFR mapper `LocalMapper`, which inherits the window's scale and gravity through the factors it recovers from the window's marginalisation, with the same front end, span, levels, global map and coupling, rows and $\mathbf{T}_{mw}$ off, and a bound on its solver's step against the collapse the second ablation found. It seeds each keyframe at the window's own pose, so it needs no gauge alignment. It is real time on the desktop only. Note, 2026-11-29. Its profile previously kept the rows and $\mathbf{T}_{mw}$ on, with which it oscillated as the visual inertial mapper did (§3.4.5).

The two share every component but the mapper's optimisation, so one configuration key, `local_mapper_type`, selects between them, and two configuration files carry their measured settings.

### 1.4 Structure of this document

§2 surveys the literature from which every candidate of the ablations was drawn. §3 draws the two systems and derives each component, with the statistics that put it into the architecture, and closes with a review of every concern the ablations raised. §4 is the implementation, every snippet with its file and the lines of the working tree it replaces, the configuration, the documentation, the blast radius, and the validation that was run on the scratch copy.

## 2. Literature survey

### 2.1 The window and its gravity and scale initialisation

Basalt's VIO [3] is a fixed lag smoother over a window of keyframes and recent frames, with landmarks parametrised by inverse distance on their host keyframe, preintegrated inertial factors after Forster et al. [12], and marginalisation into a square root prior. A monocular inertial window cannot observe metric scale or the direction of gravity until the vehicle accelerates, so the working tree initialises both in a gravity and scale period modelled on DM-VIO's delayed marginalisation [13]. A coarse inertial only problem over the keyframe chain estimates tilt, scale, biases and velocities while the visual window runs up to scale, and a delayed store of marginalisation steps lets the period readvance its prior at a better linearisation point before scale and gravity are folded into the window's state. ORB-SLAM3 [5] initialises its inertial parameters by an inertial only maximum a posteriori problem over the up to scale trajectory of a visual BA of 2 s, refines it by a full visual inertial BA, and refines scale and gravity again every 10 s up to 75 s, and reports a scale error of 5 % after 2 s that converges to 1 % after 15 s.

These sources fixed the shape of the first ablation's window candidates, the coarse inertial problem with a convergence test (context §17.4), the fold after a readvance at the final block, and the timing of the coarse jobs. None of them states when a coarse phase has converged on a slow climb, which the first ablation measured (§3.3.1).

### 2.2 Maps that inherit the odometry

VINS-Mono [1] keeps a four degree of freedom pose graph whose sequential edges are the odometry's relative poses, so the graph shares the odometry's scale and tilt, and corrects its outputs by a yaw and translation drift that changes only at a loop closure. Its pose graph stores the odometry's own poses, and the drift is applied to the republished odometry only (`pose_graph_node.cpp`, `vio_callback`, context §19.2). Basalt's visual inertial mapping with non-linear factor recovery [3] recovers relative pose and roll pitch factors from the window's marginalisation prior, whose information is that of the marginal projected onto each factor, and bundle adjusts them with the map's own observations. The recovery follows Mazuran et al.'s nonlinear factor recovery [14], which approximates a dense marginal by a sparse set of nonlinear factors whose information minimises the Kullback-Leibler divergence to it. A map of this family shares the window's scale and gravity by construction, is cheap, and cannot add scale information that the window lacks.

### 2.3 Maps that own an inertial window

ORB-SLAM3's local inertial BA [5] frees the newest 10 keyframes, or 25 when the tracker sees many map points, in pose, velocity and both biases, fixes their predecessor and adds as fixed vertices up to `maxFixKF` = 200 further keyframes that observe the local points (`Optimizer.cc:2484`, context §26), joins the predecessor to the window by an inertial factor of reduced weight, and abandons the adjustment when the tracker requests a keyframe (`mbAbortBA`). Its paper reports 121 ms per keyframe on average in monocular inertial mode on an Intel i7-7700, and its real time output never waits for the adjustment (context §26). OKVIS2 [2] keeps as variables the states of the last $\Delta T$ = 2 s, at least 12, turns the observations of keyframes that leave the window into relative pose edges weighted by the Schur complement of those observations, revives them into observations at a loop closure, and in its real time mode cuts its 10 iterations to the time left, which it reports affects accuracy only minimally.

### 2.4 Double windows and adaptive regions

Strasdat et al.'s double window optimisation [6] bundle adjusts an inner window of frames and points for local metric accuracy and joins it to an outer window of soft frame to frame constraints, both optimised together in constant time. Sibley et al.'s adaptive relative bundle adjustment [7] stores every pose relative to a parent and grows the active region from the newest frame through every frame whose reprojection error changed by more than a threshold, so the region settles at 4 to 5 frames in open loop. ICE-BA [4] runs a local and a global BA in parallel and keeps them consistent through a relative marginalisation, and is cited for its published claims only, since its full text was not retrievable on 2026-11-27.

### 2.5 Bounding an adjustment in time

Good Graph [8] turns a time budget into a keyframe count through a measured cost model of the device and selects the subgraph that maximises the log determinant of the reduced camera system, a submodular criterion with a greedy guarantee of $1 - \frac{1}{e}$. Every system above bounds its free window in keyframes or seconds, fixes or compresses what lies outside it, and bounds or abandons its iterations. None bounds the landmarks, although the ablations found that the landmarks linearised set the cost of the adjustment (context §24 item 6, §27.2 item 5), so the observation count, the cheapest proxy of Good Graph's information gain, became the landmark budget of §3.5.6.

### 2.6 The edge devices

Geekbench 6 single core scores put the Raspberry Pi 5 at 774 and the Raspberry Pi 4 at 340, averaged over one hundred runs by Raspberry Pi [9], the Jetson Orin Nano Super developer kit at 778 to 809 in user submitted runs [10], and the Ryzen 9 9950X of the measurements at 3,359 [11]. Their ratios, 4.3, 9.9 and 4.2, are the slowdowns $k$ with which the last three ablations dilated the mapper thread.

### 2.7 From the literature to the candidates

| Design | Source | Candidate in the ablations | Outcome |
|---|---|---|---|
| map inheriting the window through recovered factors | [3], [14] | NFR mapper `LocalMapper` | selected in ablation 2, kept as the fallback |
| odometry poses in the graph, drift on the outputs only | [1] | raw keyframes to the mapper and $\mathbf{T}_{mw}$ on the outputs | selected in ablation 2, gated in ablation 4 |
| local inertial BA with fixed covisible keyframes, abort on a new keyframe | [5] | `LocalMapperVI` with `LocalInertialBa` | selected in ablation 3 |
| inertial window of a time span | [2] | span bound of 3 s and an active window of 3 s | ablations 3 and 6 |
| marginalised observations as relative pose edges, double window | [2], [6] | free outer keyframes held by recovered NFR factors | rejected in ablation 3, the map broke |
| adaptive relative region | [7] | `local_mapper_vi_liba_outer` 3 | rejected in ablations 2 and 3, no better than fixed outer keyframes |
| time budget, best conditioned subgraph | [8] | the landmark budget by observation count, device profiles | selected in ablations 3 and 4 |
| inertial only scale and gravity refinement over a long horizon | [5] | the take-off coarse fit of both mappers | rejected in ablation 4, wrong on three bags of four, left to the global level |
| delayed marginalisation and a coarse inertial phase | [13] | the gravity and scale period with its convergence test and fold | selected in ablation 1 |

### 2.8 Scale observability and the history of a local map

Yang and Huang show that for an aided INS with a monocular camera a constant local acceleration adds one unobservable direction, whose nonzeros lie on the scale sensitive states, and that a sensor measuring scale removes it [15], so a local map's scale is informed only where the vehicle accelerates. Schneider et al. select the most informative segments of a visual inertial session by the entropy of the calibration parameters' marginal and couple disconnected segments only through those parameters, not through relative poses [16]. DM-VIO [13] and VI-DSO [17] keep scale and gravity as explicit variables and delay or switch their marginalisation priors so that the priors keep the inertial information of a long horizon, and fixed lag smoothers such as Kimera's [18] marginalise old states into a Gaussian prior rather than fixing them. VINS-Mono keeps its pose graph in the odometry's world and moves it only at a loop closure [1].

| Design | Source | Candidate in the seventh ablation | Outcome |
|---|---|---|---|
| old states marginalised into a prior | [18] | culled keyframes marginalised into a prior on their successor | selected |
| the graph's placement held to the odometry | [1] | the map's yaw and translation aligned to the window | selected |
| the drift applied to the outputs only at a loop closure | [1] | $\mathbf{T}_{mw}$ and the rows off until a loop closure | selected |
| informative segments coupled through a shared parameter | [15], [16] | excited segments as anchors joined by relative pose factors, with a shared or a latest scale and tilt | rejected, no better than the baseline on scale |
| scale and gravity as explicit variables over a long horizon | [5], [13], [17] | inertial scale and tilt refinements over 60 s of history | rejected, overconfident without excitation |
| a soft or a fixed outer window | [6] | the anchors free or fixed | rejected |
| relative pose and roll pitch factors recovered from the window | [3] | the factors in the local inertial BA in place of the gauge | equal on scale and shape, not on placement |

## 3. Proposed architecture

### 3.1 The two systems

The system has three levels, numbered as the logs number them. Level 1 is the window, every frame. Level 2 is the local map, every keyframe, whose keyframes are active, solved by its optimisation, or constant, held fixed in it. Level 0 is the global map, every keyframe culled from the local map, kept for a loop closure. The window and the mapper run on separate threads and exchange four things.

1. The window publishes every keyframe with its own pose, state and inertial samples, and, for the NFR mapper, every marginalisation packet.
2. The window appends every gravity and scale correction to its correction log, which the mapper applies at the start of each cycle.
3. The mapper returns its keyframe poses with their correction epoch, which the window carries to its latest epoch. The relative pose rows and the fit of $\mathbf{T}_{mw}$ that use them are off in every SITL profile (§3.4.5) and stay for a loop closure.
4. The window publishes its own pose as the output.

Note, 2026-11-29. Items 3 and 4 previously had the rows enter the window's solve from the fold and the output carry $\mathbf{T}_{mw}$, which §3.4.5 supersedes for SITL.

Each chart draws the two threads side by side, the window on the left at every frame and the mapper on the right at every keyframe. A vertical arrow is the order of the steps within a thread, a bare vertical line a thread that continues past the other thread's steps, and a horizontal arrow the data that cross from one thread to the other, labelled above it. Identifiers are those of `../context/vislam_ablation_study.md` Appendix A.

VIO with the local visual inertial SLAM, measured as `E11_MGGA_NR` on the four long flights of the seventh ablation and as `E10_W05_SP` on the square bags of the sixth, selected. On the long flights it published the window's 5.29 m and 8.07 m of output ATE with 4 to 17 jumps per flight, kept a local map of 5.33 m and 8.08 m with a shape of 0.40 m and a scale error of 0.049, and a global map drifting 4.5 % and 5.3 % per 100 m, with a busy p95 of 52 ms on the desktop and 214 ms and 224 ms at $k$ = 4.3. On the square bags the mapper of the sixth ablation built a map of 2.57 m and 3.69 m of 4 DoF ATE after the fold.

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
| terms, baseline 0.2, LM over 3 states  |                    | release, take-off ones included, at    |
| stopped at a step of 1e-3. No relative |                    | 0.3 s spacing. Detect 600 ORB corners, |
| pose rows from the map.                |                    | match the 10 newest keyframes, no bag  |
|                                        |                    | of words.                              |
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
| Fold at the coarse convergence after   |                                        |
| one readvance. Gravity and scale enter |                                        |
| the state, no delayed phase follows.   |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe       +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Cull past 3.3 s. MARGINALISE each      |
| Publish the window's own pose.         |                    | culled keyframe, with its prior and    |
|                                        |                    | inertial factor, into a PRIOR on its   |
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
| OUTPUT. The window's own pose. T_mw    |                    | LOCAL MAP for decisions, GLOBAL MAP    |
| and the rows are kept in the code for  |                    | for planning, both in the window's     |
| a loop closure.                        |                    | world. Log every keyframe and level.   |
+----------------------------------------+                    +----------------------------------------+
```

VIO with the NFR mapper, the fallback, measured as `E11_NFRM_NR` on the long flights and as `E8_NFR_REL` on the square bags. The window is the same, the mapper follows every correction in full, has no constant level, and bounds its solver's step. It seeds each keyframe at the window's own pose, so it needs no gauge alignment. On the long flights it published the window's 5.29 m and 8.07 m, kept a local map of 5.32 m and 8.15 m with a shape of 0.42 m and a scale error of 0.056, and a global map drifting 4.5 % and 5.1 % per 100 m, with a busy p95 of 71 ms and 80 ms. At $k$ = 4.3 it batched 12 to 17 keyframes on the square bags, so it is real time on the desktop only.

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
| Window of Bs_tri02_cc. Coarse jobs     |------------------->| Ingest every keyframe from the         |
| synchronous, converged at 3 installs   |                    | release, the take-off ones included.   |
| of at most 0.02, LM stopped at a step  |                    | Apply every gravity and scale          |
| of 1e-3. No relative pose rows.        |                    | correction of the window in full.      |
+----------------------------------------+                    +----------------------------------------+
                    v                                                             |
+----------------------------------------+                                        |
| Fold at the coarse convergence after   |                                        |
| one readvance.                         |                                        |
+----------------------------------------+                                        |
                    v                                                             v
+----------------------------------------+ raw keyframe, pack +----------------------------------------+
| Marginalise the oldest keyframe.       |------------------->| Ingest the keyframe at the window's    |
| Publish the window's own pose and      |                    | pose and its packet. Detect 600 ORB    |
| packet.                                |                    | corners, match the 10 newest           |
|                                        |                    | keyframes, no bag of words.            |
+----------------------------------------+                    +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | Cull past 3 s. Each culled keyframe    |
                    |                                         | goes to the GLOBAL MAP (level 0,       |
                    |                                         | green) with its points, observations   |
                    |                                         | and NFR factors.                       |
                    |                                         +----------------------------------------+
                    |                                                             v
                    |                                         +----------------------------------------+
                    |                                         | ACTIVE (level 2, red), every           |
                    |                                         | keyframe of the 3 s map, bundle        |
                    |                                         | adjusted with the recovered NFR        |
                    |                                         | factors, a step above 10 rejected.     |
                    |                                         +----------------------------------------+
                    v                                                             v
+----------------------------------------+                    +----------------------------------------+
| OUTPUT. The window's own pose. T_mw    |                    | LOCAL MAP and GLOBAL MAP in the        |
| and the rows are kept in the code for  |                    | window's world. Log every keyframe and |
| a loop closure.                        |                    | its level.                             |
+----------------------------------------+                    +----------------------------------------+
```

Note, 2026-11-29. Both charts previously drew the rows from the fold and the output through $\mathbf{T}_{mw}$ under its gate, and the visual inertial mapper's previous keyframe fixed behind the weak link without a gauge alignment, as measured in the sixth ablation.

### 3.2 Notation and identities

$\mathbf{T}_k = (\mathbf{R}_k, \mathbf{p}_k)$ is the window's pose of keyframe $k$ in its current world, $\mathbf{v}_k$ its velocity, and $\mathbf{T}^\ast_k$ the mapper's pose of the same keyframe. The correction log holds for every epoch $e$ the similarity $\mathbf{S}_e = (\mathbf{Q}_e, s_e)$ that carries the window's world of epoch 0 to that of epoch $e$, with $\mathbf{Q}_e$ a rotation and $s_e$ a scale. $\mathcal{K}$ is the set of keyframes the window and the mapper share and $N = |\mathcal{K}|$. $\text{se3\_logd}$ is the decoupled logarithm of `include/basalt/utils/ba_utils.h`, which returns the translation difference and the rotation logarithm. The identities used below are these.

(I1) Relative poses are invariant to a common left transform. For any $\mathbf{A}$, $(\mathbf{A} \mathbf{T}_i)^{-1} (\mathbf{A} \mathbf{T}_j) = \mathbf{T}_i^{-1} \mathbf{A}^{-1} \mathbf{A} \mathbf{T}_j = \mathbf{T}_i^{-1} \mathbf{T}_j$.

(I2) The similarity between two epochs. `GravityScaleCorrectionLog::Between(a, b)` returns $\mathbf{S}_{a \to b} = (\mathbf{Q}_b \mathbf{Q}_a^{-1}, \frac{s_b}{s_a})$, and `Entry::Apply` acts on a pose as $\mathbf{S} \cdot (\mathbf{R}, \mathbf{t}) = (\mathbf{Q} \mathbf{R}, s \, \mathbf{Q} \mathbf{t})$ and on a velocity as $s \, \mathbf{Q} \mathbf{v}$ (`include/basalt/utils/imu_types.h`).

(I3) Fixing coordinates of a linear system. Splitting the unknowns into a free set $F$ and a fixed set $X$ held at a zero increment, the minimiser of $\frac{1}{2} \boldsymbol{\delta}^\top \mathbf{H} \boldsymbol{\delta} + \mathbf{b}^\top \boldsymbol{\delta}$ subject to $\boldsymbol{\delta}_X = \mathbf{0}$ is $\boldsymbol{\delta}_F = -\mathbf{H}_{FF}^{-1} \mathbf{b}_F$, since substituting $\boldsymbol{\delta}_X = \mathbf{0}$ removes every term in $\mathbf{H}_{FX}$, $\mathbf{H}_{XX}$ and $\mathbf{b}_X$ (context §17.1 (I3)).

(I4) A similarity leaves the visual cost unchanged. A landmark with bearing $\mathbf{u}$ and inverse distance $d$ in its host camera $\mathbf{T}_{wc}$ sits at $\mathbf{p} = \mathbf{T}_{wc} \frac{\mathbf{u}}{d}$. Applying $\mathbf{S}$ to every pose and dividing $d$ by $s$ moves it to $s \, \mathbf{Q} \mathbf{p}$, so every camera sees every landmark at the same bearing and every reprojection residual is unchanged.

### 3.3 Level 1, the window

#### 3.3.1 Synchronous coarse jobs, the convergence test and the triangulation baseline

These are values of existing keys of the working tree, which the first ablation measured. A coarse job solves the inertial only problem of the gravity and scale period over the keyframe chain (context §17.4). Synchronously it runs in the VIO thread and is installed at the marginalisation that started it, rather than one frame later at a time set by the scheduler. A counter $c$ counts the consecutive installations that released the scale with a small step,

$$c_k = \begin{cases} c_{k-1} + 1 & \text{if the scale was released and } |\sigma_\text{new} - \sigma_0| \leq \varepsilon, \\ 0 & \text{otherwise,} \end{cases}$$

and the coarse phase ends once $c_k \geq K$, with $\varepsilon$ = `vio_gs_dm_coarse_converge_step` = 0.02 and $K$ = `vio_gs_dm_coarse_converge_count` = 3. A new landmark is triangulated only from a camera translation of at least $b_\text{min}$ = `vio_min_triangulation_dist` = 0.2 in the window's units, which removes the shallow early depths that shrink a slow climb's scale.

Statistics. Synchronous jobs brought the pooled mid and fast errors from 12.8 and 13.1 m to 1.95 and 1.68 m, and within round 7 no replay of 28 exceeded 3.4 m against failures of 19 to 48 m for every asynchronous finalist (change 19 of `vislam_ablation.md` §6.4). A coarse job took a median of 3 ms and at most 18 ms, inside the 54 ms frame period. The baseline of 0.2 raised the slow and mid take-off ratio $R_\text{win}[-1, 2]$ from 0.14 to 0.28 up to 0.24 to 0.67 and lowered the error on six of seven bags, and the easier convergence test rescued the fast bag `t108` from 15.6 to 4.39 m, the pair giving a slow error of 1.45 against 2.56 m and 4 % of replays above 5 m against 19 % (changes 20 and 23 there).

#### 3.3.2 The fold at the coarse convergence

Writing the window's square root prior as $|\mathbf{J}_x \boldsymbol{\delta}_x + \mathbf{J}_\text{gs} \boldsymbol{\delta}_\text{gs} + \mathbf{r}|^2$ in the increments of the window's states $\boldsymbol{\delta}_x$ and of the gravity and scale block $\boldsymbol{\delta}_\text{gs}$, the fold conditions the prior on $\boldsymbol{\delta}_\text{gs} = \mathbf{0}$, which deletes $\mathbf{J}_\text{gs}$ (`FoldGravityScale`), after which scale and gravity are constants of the window. In the working tree a converged coarse phase starts a delayed phase, in which the block is free in the window and the period folds `vio_gs_duration_s` after its first install. The final window instead forces one readvance of the delayed store at the final block, which relinearises every stored step at the final scale and gravity, and folds the period at the marginalisation that installs that readvance, so the prior from which the block is removed is consistent with its final value. A coarse phase that ends at the delay without converging still runs the delayed phase and folds on the clock.

Statistics. On the fast take-off the fold improved the output by 0.46 m, 1.79 to 1.33 m, and left the other bags within 0.05 m (change 6 of `vislam_ablation.md` §6.4). It also sets the time at which the window stops changing its world, which every later coupling uses as its gate.

#### 3.3.3 The solver's step tolerance

After an accepted step $\boldsymbol{\delta}$ with cost decrease $\Delta E$ the window's Levenberg-Marquardt loop ends when either

$$0 < \Delta E < 10^{-6},$$

$$\max_i |\delta_i| < \epsilon_\text{step},$$

holds, with $\epsilon_\text{step}$ = `vio_converge_step`, $10^{-3}$ for SITL and $10^{-4}$, the constant of `master`, elsewhere. The working tree's constant let steps of 2 to $5 \times 10^{-4}$ creep on every frame up to the iteration cap.

Statistics. The tolerance of $10^{-3}$ raised the converged frames from 14 % to 70 %, cut the median iterations from 8 to 3 and the window's `measure` p95 from 17 to 30 ms to 5 to 10 ms, and lowered the decoupled mean error from 3.61 to 1.97 m (change 16 of `vislam_ablation.md` §6.4). The relative cost test of the scratch builds is not ported, because the window's total cost is near zero once the prior's dropped constant is counted (change 17 there).

### 3.4 The coupling between the levels

#### 3.4.1 The window's own poses to the mapper

The working tree publishes $\mathbf{T}_{mw} \mathbf{T}_k$ to the mapper. A mapper that seeds a new keyframe $n$ from the change of the published poses since its newest keyframe $l$ computes $\mathbf{T}^\ast_n = \mathbf{T}^\ast_l (\mathbf{T}_{mw, l} \mathbf{T}_l)^{-1} \mathbf{T}_{mw, n} \mathbf{T}_n$. Expanding the inverse,

$$\mathbf{T}^\ast_n = \mathbf{T}^\ast_l \mathbf{T}_l^{-1} \mathbf{T}_{mw, l}^{-1} \mathbf{T}_{mw, n} \mathbf{T}_n,$$

so every change $\mathbf{T}_{mw, l}^{-1} \mathbf{T}_{mw, n}$ of the transform between two keyframes enters the map as motion, and the next fit of the transform to that map answers it, a loop of gain close to one (D5 of `vislam_ablation.md` §9.3). With the window's own poses published the seed is

$$\mathbf{T}^\ast_n = \mathbf{T}^\ast_l \mathbf{T}_l^{-1} \mathbf{T}_n,$$

which holds no term of the transform, as VINS-Mono keeps the odometry's own poses in its pose graph [1]. The marginalisation packets already carry the window's own poses, so keyframes and packets agree and the defect D1 of the same table cannot arise.

Statistics. With the local inertial BA the raw keyframes restored the map's drift from 15 to 308 % to 6.5 to 7.8 %, and left the NFR mapper unchanged, 1.94 against 2.03 m (rows F and E of context §25.1).

#### 3.4.2 The mapper's poses carried to the window's latest epoch

The mapper returns each pose with the epoch $e$ of the correction log at which it was computed. The window carries it to its latest epoch $L$ by (I2),

$$\mathbf{T}^\ast_{k, L} = \mathbf{S}_{e \to L} \cdot \mathbf{T}^\ast_k,$$

before it enters a row or the fit. The working tree carries only the NFR mapper's poses, because its visual inertial mapper kept its own metric world and was compared through the scale $s$ of the block. The final `LocalMapperVI` follows every correction (§3.5.4), so its poses are in the window's world of epoch $e$ exactly as the NFR mapper's are, and the carry applies to both. Without it a pose computed before a correction would be compared with the window's poses after it, an error of $\frac{s_L}{s_e}$ in scale and $\mathbf{Q}_L \mathbf{Q}_e^{-1}$ in rotation on every row published across a correction. This change was found in the final review, since the scratch tree carried a following mapper's poses through its key `local_mapper_vi_follow_corrections`, which the plans of the ablations never ported.

#### 3.4.3 Relative pose rows from the fold

For each pair $(i, j)$ of the $N$ accepted keyframes, with $\hat{\mathbf{T}}_{ij} = \mathbf{T}^{\ast -1}_i \mathbf{T}^\ast_j$, the window's objective gains

$$\mathbf{r}_{ij} = \text{se3\_logd}(\hat{\mathbf{T}}_{ij} \, \mathbf{T}_j^{-1} \mathbf{T}_i),$$

with both variances $\sigma_p^2$ = $0.15^2$ m² and $\sigma_R^2$ = $(0.11°)^2$ multiplied by $N^2$ (`doc/VIO.md` §3.2.9). By (I1) the rows are unchanged when one transform multiplies every mapper pose, so $\mathbf{T}_{mw}$ never enters them. The gate opens once the gravity and scale period has ended, and the two places at which the working tree opened it earlier, the first coarse job that released the scale and the first delayed install, are removed.

Statistics. Rows from the fold gave an output RMS of 1.90 against 2.02 m and a map drift of 9.4 against 12.0 % with the NFR mapper, and opening them in the coarse phase cost 0.17 m with the NFR mapper and 0.56 m with the local inertial BA (`vislam_ablation.md` §9.1 item 4). With the selected visual inertial mapper the rows moved the window's keyframes from 3.09 to 2.72 m (context §27.4 item 2). On the long flights of the seventh ablation they did not improve the window and, unguarded, let a drifting map pull it apart, so every SITL profile turns them off (§3.4.5). Note, 2026-11-29. The rows were previously on in every SITL profile.

#### 3.4.4 The output transform and its acceptance gate

The transform $\mathbf{T}_{mw} = (\mathbf{R}_z(\psi), \mathbf{t})$ is fitted to every shared keyframe beside the window's system, with the window's poses of the linearisation held constant, by minimising

$$E_{mw} = \frac{1}{2} \sum_{k \in \mathcal{K}} \mathbf{e}_k^\top \mathbf{\Lambda} \mathbf{e}_k,$$

$$\mathbf{e}_k = \text{se3\_logd}(\mathbf{T}^{\ast -1}_k \mathbf{T}_{mw} \mathbf{T}_k),$$

with $\mathbf{\Lambda}$ the information of $\sigma_p$ = 0.15 m and $\sigma_R$ = 0.11°, each multiplied by $\sqrt{N}$ (`doc/VIO.md` §3.2.10). The working tree's second fit, to the newest keyframe only, and its restriction of the fit to the visual inertial mapper are removed. The disagreement after each solve is the largest unweighted translation residual,

$$e = \max_{k \in \mathcal{K}} |\mathbf{e}_{k, 1:3}|,$$

and it gates the next solve. With the refit bound $\tau_\text{fit}$ = `vio_global_map_drift_refit_m` and the rejection bound $\tau_\text{rej}$ = `vio_global_map_drift_reject_m`, either 0 for off, the rejection flag and the refit flag are

$$g_r = (\tau_\text{rej} > 0) \wedge (e > \tau_\text{rej}),$$

$$f^+ = \begin{cases} f & \text{if } \tau_\text{fit} = 0 \text{ or } g_r, \\ \text{true} & \text{if } e > \tau_\text{fit}, \\ \text{false} & \text{if } e < \frac{\tau_\text{fit}}{4}, \\ f & \text{otherwise,} \end{cases}$$

with $f$ true at the start. The fit runs while $\lnot g_r \wedge (\tau_\text{fit} = 0 \vee f)$, and the rows enter the window while $\lnot g_r$. With both bounds 0 the transform is fitted in every solve, as in the working tree. The rotational part of $\mathbf{e}_k$ is not used, since it holds roll and pitch, which $\mathbf{T}_{mw}$ cannot change.

Statistics. In the healthy NFR maps of rounds 16 and 18, $e$ had a median of 0.02 to 0.20 m, a 95th percentile of at most 0.30 m and a maximum of at most 0.41 m, and in the three collapses of D6 it reached 25 m to $4 \times 10^6$ m, so 0.5 m refits only beyond the healthy spread and 5 m rejects every collapse with a factor of 10 to spare (`vislam_ablation.md` §10.4.4). On the square bags the gate refitted on 53 to 73 % of frames once the window drifted, with transforms of up to 9.6 m, and changed no map by more than 0.2 m (context §28.3). The transform gains nothing open loop. It is kept because it is the mechanism that will move the outputs onto a map corrected by a loop closure, and the gate keeps a collapsed map out of the outputs and the window. `E10_W05_SP` and `E8_NFR_REL` ran with the transform off. On the long flights the transform made the output oscillate, so every SITL profile turns it off and it waits for a loop closure (§3.4.5). Note, 2026-11-29. This paragraph previously concluded that the final configuration combines the selected mappers with the gate as measured on `E5_VI_TMW`.

#### 3.4.5 The coupling on long flights

The seventh ablation replayed four whole SITL flights of 160 s to 290 s that climb to 150 m to 240 m and cruise at about 10 m/s over 800 m to 1,200 m, longer and faster than the square bags of every earlier ablation (`vislam_ablation.md` §15, context §32). On them the coupling of §3.4.3 and §3.4.4 failed in two ways, and the final SITL profiles turn both the rows and the output transform off (Change F18).

The output transform cannot be fitted open loop. A yaw and translation fitted to the $N$ = 1 or 2 nearby keyframes the window and the mapper share is ill conditioned in yaw, since the horizontal spread of those keyframes is a few metres. The transform rotates the output about the world origin, so a yaw error $\delta\psi$ moves an output at distance $d$ from the origin by

$$|\delta \mathbf{p}| \approx d \, |\delta\psi|,$$

which at $d$ = 324 m and the measured swings of the yaw, from −124° to 40° on one flight, is hundreds of metres. With the transform on, every architecture of the ablation published 67 to 525 jumps above 0.2 m per flight, against 4 to 30 for the window alone. The selected architecture of §1.3 published 278 per flight and an output ATE of 14.16 m against the window's 6.09 m (context §32.2 item 2).

The 5 m rejection of §3.4.4 is the only guard of the rows, and it exists only while the transform is fitted, because `GetGlobalMapPairs` returns before `MapAcceptance::Update` when `vio_global_map_drift_pos_std` is 0. With the transform off and the rows on, a mapper whose world drifts pulled the window apart on the 290 s flight, to 0.55 km to 4.5 km of ATE (context §32.2 item 1). On these flights the rows did not improve the window either, which alone published 5.29 m and 8.07 m against 5.43 m to 7.67 m for every guarded variant with rows (context §32.2 item 3).

Statistics. With the rows and the transform off, the visual inertial architecture of §3.5.9 and §3.5.10 published the window's 5.29 m and 8.07 m with its own 4 to 17 jumps, and the NFR fallback the same (context §32.3, `E11_MGGA_NR` and `E11_NFRM_NR`). The code of the rows, the transform and its gate stays for a loop closure, which will fit the transform to a corrected map rather than to a drifting one, and a configuration that turns the rows on again needs a gate on their own disagreement, measured at 5 m (`E11_MGGA_RG5`, §4.10 item 3).

### 3.5 Level 2, the visual inertial local mapper

#### 3.5.1 One thread on one core

The mapping thread runs its TBB loops inside a `tbb::task_arena` of `local_mapper_max_threads` = 1 threads, so it never takes the window's cores. Every replay of the last four ablations ran so, with the mapper thread pinned alone to one core, and pinning is left to the deployment.

#### 3.5.2 The span of the local map

After the redundancy and capacity rules of `MapperBase::SelectKeyframesToCull`, the oldest keyframes are culled while the map spans more than $S$ = `local_mapper_max_span_s` and holds more than `local_mapper_min_local_map_size` keyframes,

$$\mathcal{K} \leftarrow \{ k \in \mathcal{K} \mid t_{k_n} - t_k \le S \},$$

with $k_n$ the newest keyframe. Culling the oldest keyframe never splits an inertial chain, so `LocalMapperVI::IsCullable` holds for it.

Statistics. The map is best at about 3 s. One and two seconds gave the window too little parallax to improve on, 3.39 and 3.29 m of map ATE, and four and five seconds added keyframes already displaced by the window's drift, 3.24 and 3.45 m, against 2.83 m at 3 s (context §27.4 item 3). The final span of 3.3 s is the 3 s active window of §3.5.5 and its one constant keyframe.

#### 3.5.3 The front end

Every keyframe the mapper takes is matched against its `local_mapper_match_neighbours` = 10 most recent keyframes only, with the bag of words retrieval off (`mapper_num_frames_to_match` 0), and carries `mapper_detection_num_points` = 600 ORB corners. With $n_\text{nb}$ neighbours the matching costs at most $n_\text{nb}$ verifications per new keyframe.

Statistics. The committed NFR mapper spent 1.9 to 2.9 s per cycle, most of it in bag of words matching, against 119 to 164 ms with neighbour matching (context §27.4 item 1). On the edge devices the front end sets the budget. With 1,800 corners and ten neighbours no mapper was real time at $k$ = 4.3, and with 600 corners the visual inertial mapper was, at a busy p95 of 181 ms, with a map no worse than with 1,800 corners, 2.80 against 3.19 m on the desktop (context §28.3). The landmark budget of 150 makes the extra corners useless to the adjustment.

#### 3.5.4 Following the window's corrections

The map lives in the window's world. A new keyframe is brought to the map's epoch by (I2) and seeded from the window's motion since the newest keyframe held, with $\mathbf{T}_l$ the window's pose of that keyframe in its current world,

$$\mathbf{T}^\ast_n = \mathbf{T}^\ast_l \mathbf{T}_l^{-1} (\mathbf{S}_{e_n \to e_m} \cdot \mathbf{T}_n),$$

with $e_n$ the keyframe's epoch and $e_m$ the map's. The map takes no inertial prediction of its own, so its scale between corrections is the window's. A map that kept its own metric world diverged on a failed take-off to a tilt p95 of 42.7° and a 4 s scale error of 2.17 (change 7 of `vislam_ablation.md` §6.4), and the working tree's closed form rescale `RescaleMap` is ill posed over a map of 1 to 5 s (context §27.2 item 3), so both, with the velocity prior that served them, are removed.

#### 3.5.5 The active and constant keyframes

With the active horizon $A$ = `local_mapper_vi_active_s` = 3 s, the active set is

$$\mathcal{W} = \{ k \in \mathcal{K} \mid t_{k_n} - t_k \le A \},$$

reduced by its oldest keyframes until at least one keyframe of $\mathcal{K}$ stays outside it. The constant keyframes that enter the adjustment are those outside $\mathcal{W}$ that observe a selected landmark,

$$\mathcal{C} = \{ k \in \mathcal{K} \setminus \mathcal{W} \mid \exists \, l \in \mathcal{B}, \, \mathbf{z}_{lk} \text{ exists} \},$$

with $\mathcal{B}$ the landmark budget of §3.5.6, which is ORB-SLAM3's set of fixed covisible keyframes [5], because the linearisation takes every observation of the selected landmarks from every keyframe of the map (context §30.1 item 3). With a span of 3.3 s and $A$ = 3 s, $\mathcal{C}$ is the previous keyframe $k_p$, which is free under the prior of §3.5.9 whenever one is valid and fixed otherwise. Note, 2026-11-29. $k_p$ was previously always fixed.

Statistics. Freeing every keyframe of the last 3 s gave 2.77 and 3.69 m against 2.87 and 4.28 m for the newest 10 keyframes on the desktop, and 3.56 and 4.35 m against 3.31 and 4.78 m at $k$ = 4.3, equal on average within the 0.2 m spread of replays with rows and better on the worst bag, at 2 to 6 ms more busy time. A covisible constant history of 3, 6 and 12 s behind it was genuinely covisible, 7.5 to 14.8 keyframes sharing 433 to 564 observations, yet the map's 4 s scale error stayed at 0.06 to 0.07, the map worsened to 3.15, 3.54 and 3.45 m, and at 12 s 31 % of the cycles at $k$ = 4.3 exceeded 300 ms (context §30.3 items 1 and 2). Covisibility saturates at about 9 s, and fixed keyframes carry the scale and error of the cycles that last moved them rather than an independent anchor, so the history belongs to the global map.

#### 3.5.6 The local inertial adjustment and its landmark budget

The adjustment minimises

$$E = \sum_{l \in \mathcal{B}} \sum_{k} \rho\left(\frac{|\mathbf{r}_{lk}|^2}{\sigma^2}\right) + \sum_{k, k + 1 \in \mathcal{W}} |\mathbf{r}^I_k|^2_{\boldsymbol{\Sigma}_k} + |\mathbf{r}^I_{k_p}|^2_{100 \boldsymbol{\Sigma}_{k_p}},$$

over the poses, velocities and biases of $\mathcal{W}$, the pose of $k_p$ until the correction log has been quiet for three cycles, and the inverse distances of $\mathcal{B}$. Here $\mathbf{r}_{lk}$ is the reprojection residual with $\sigma$ = `mapper_obs_std_dev` = 1 px and the Huber function $\rho$ of threshold `mapper_obs_huber_thresh` = 2.4477, ORB-SLAM3's level 0 values, $\mathbf{r}^I_k$ the preintegrated inertial residual [12] from keyframe $k$ to its successor, and the last term ORB-SLAM3's weak link into the window, integrated with a hundred times the noise covariance, which applies only while no prior of §3.5.9 is valid. With a prior the last term is the inertial factor at full information and the objective gains the prior's residual. Note, 2026-11-29. The weak link previously applied in every cycle. The sum over $k$ runs over every keyframe that observes $l$, fixed ones included, which adds observations but no unknowns. By (I3) each Levenberg-Marquardt step solves the free columns only,

$$(\mathbf{H}_{FF} + \lambda \, \text{diag}(\mathbf{H}_{FF})) \boldsymbol{\delta}_F = -\mathbf{b}_F,$$

at the size of the active window rather than of the map, starting from $\lambda = 10^{-2}$ when the newest keyframe tracks more than 75 landmarks and $\lambda = 1$ otherwise, as ORB-SLAM3 does. The candidate landmarks $\mathcal{L}_\mathcal{W}$ are those observed by or hosted in a keyframe of $\mathcal{W}$, and with $L$ = `local_mapper_vi_max_landmarks` = 150 the adjustment keeps

$$\mathcal{B} = \operatorname{arg\,max}_{\mathcal{B} \subseteq \mathcal{L}_\mathcal{W}, |\mathcal{B}| = \min(L, |\mathcal{L}_\mathcal{W}|)} \sum_{l \in \mathcal{B}} n_l,$$

with $n_l$ the observations of landmark $l$, found in linear time by `std::nth_element`. A landmark of $n_l$ observations adds $n_l$ residual rows to the reduced camera system, so the count is the cheapest proxy of the information gain that Good Graph maximises [8]. The adjustment runs `local_mapper_opt_iterations` = 4 iterations, ends when the largest step component falls below $10^{-3}$, and stops after any iteration at which a keyframe waits in the queue.

Cost model. With $I$ iterations and the per landmark QR of `ABS_QR`, the optimisation costs about

$$t_\text{opt} \approx I \left(a \sum_{l \in \mathcal{B}} n_l + b (15 N)^3\right),$$

with $a$ the cost of one observation's linearisation and QR, $b$ that of the dense solve and $N = |\mathcal{W}|$. With $N$ = 10 the solve has 150 unknowns and about $\frac{150^3}{3} \approx 1.1 \times 10^6$ floating point operations, under a millisecond, so the landmark term dominates, as the measured 2.5, 7.7, 17 and 53 ms at 4, 6.5, 9.5 and 15 keyframes and 10 ms at 150 landmarks show (`vislam_ablation.md` §11.5.5).

Statistics. Bounded so, the adjustment took an optimisation p95 of 10 ms on the desktop and the mapper a busy p95 of 81 to 86 ms with one keyframe per cycle, against 1,935 ms for the committed NFR mapper, and built a map of 2.83 m against 3.16 m for the bounded NFR mapper (context §27.3). The weak link matters. At full information the fixed keyframe's velocity and biases constrained the whole active window and worsened the 6 s map from 3.54 to 4.70 m (context §30.3 item 3). The double window with recovered NFR factors on free outer keyframes broke the map in every variant, and the adaptive region added nothing over fixed outer keyframes, 2.85 against 2.84 m (context §27.4 item 4).

#### 3.5.7 The scale blend

At each correction of log scale step $\Delta = \ln s_c$, with $g$ the map's log scale over the window's just before it, measured as the log of the ratio of the map's to the window's summed displacements between consecutive keyframes held (`ScaleGap`, zero below 5 cm of window displacement),

$$g = \ln \frac{\sum_k |\mathbf{p}^\ast_{k + 1} - \mathbf{p}^\ast_k|}{\sum_k |\mathbf{p}_{k + 1} - \mathbf{p}_k|},$$

the map holds two estimates of the true scale relative to the window's world before the correction, its own, $g$, which its inertial factors have moved it to, and the window's corrected one, $\Delta$. The blended log scale with the window's weight $w$ is

$$\ell = w \Delta + (1 - w) g,$$

and the map is scaled by its difference from its present log scale $g$,

$$\delta = \ell - g = w (\Delta - g),$$

so $w$ = 0 leaves the map at its own scale, $w$ = 1 applies the correction in full, and $w$ = 0.5 halves the disagreement (context §29.2 item 2). The map applies $(\mathbf{Q}_c, e^\delta)$ by (I2) to every state and divides every inverse distance by $e^\delta$, which by (I4) leaves its visual cost unchanged. The rotation is applied in full, so the map keeps the window's gravity. The window's poses that the map keeps for seeding and for $g$ take the whole correction, since they are the window's estimate.

Statistics. Before the fold the window rescales its own world by a factor of 1.12 to 2.62 over 30 to 65 corrections (context §29.2 item 3). On the 3 s active window, of the three ways to keep the take-off keyframes, the blend was best. Collecting them unadjusted gave 2.96 m, one adjustment over them at the fold 2.99 and 3.11 m, worse than none, and the blend 2.77 to 2.94 m across the weights. The weight 0 built the best map, 2.77 and 3.54 m, but left the take-off keyframes at 0.77 m against 0.41 to 0.45 m for every weight from 0.25 to 1, and 0.5 kept the best take-off poses at a map within the spread of the best (context §30.3 item 5). On the earlier map with two constant keyframes the same blend had been worse than dropping the take-off keyframes, 3.63 against 2.83 m, because the take-off structure was then held constant at the fold (context §29.4), which the 3 s active window removes.

#### 3.5.8 The keyframe spacing from the release

A keyframe closer than $\Delta t_\text{kf}$ = `local_mapper_vi_kf_min_interval_s` = 0.3 s to the newest keyframe held is skipped, and its inertial samples join the interval of the next keyframe kept. The working tree applied the spacing only once the window's scale had settled, which suited a map that started at the fold. A map that starts at the release receives the take-off keyframes at the window's rate of about one per 0.16 s, so the spacing now applies from the first keyframe.

Statistics. Without spacing every variant that kept the take-off keyframes batched 7 to 22 keyframes at $k$ = 4.3, and with it the batches fell to 2 to 3, the desktop busy p95 from about 62 to 48 ms and the take-off keyframes from 46 to 23 on average, at the same take-off accuracy, and the map after the fold improved from 2.84 to 2.57 m (`E10_W05` against `E10_W05_SP`, context §30.3 items 6 and 7).

#### 3.5.9 The marginalisation of culled keyframes

A monocular visual inertial problem holds no information about scale under a constant local acceleration, constant velocity included [15]. The window keeps its scale through such a stretch by the continuity of its landmarks' depths, but the mapper re-solved its 3 s with the previous keyframe fixed at its own estimate behind the weak link of §3.5.6, so over a cruise its adjustment moved the scale along a direction its data did not constrain. Over the 6 s segments of the long flights with less than 0.7 m/s² of acceleration its mean absolute log scale error was 0.130 against 0.034 for the window (`../context/excitation_anchored_local_map.md` §3). The culled keyframe is therefore marginalised into a prior on its successor, which the adjustment then frees, as a fixed lag smoother keeps its history [19].

Let $c$ be the oldest keyframe when it is culled and $n$ its successor, with states $\mathbf{x}_c$ and $\mathbf{x}_n$ of pose, velocity and both biases. The factors that involve $c$ are its prior $\mathbf{r}_p(\mathbf{x}_c)$, left by the marginalisation of the keyframe before it, and the inertial factor $\mathbf{r}_{cn}(\mathbf{x}_c, \mathbf{x}_n)$, the whitened preintegration residual [12] with the two bias random walk residuals. The difference of two states is the 15 vector

$$\mathbf{x} \boxminus \bar{\mathbf{x}} = \left(\mathbf{p} - \bar{\mathbf{p}},\ \log(\mathbf{R} \, \bar{\mathbf{R}}^\top),\ \mathbf{v} - \bar{\mathbf{v}},\ \mathbf{b}_g - \bar{\mathbf{b}}_g,\ \mathbf{b}_a - \bar{\mathbf{b}}_a\right),$$

the inverse of `PoseVelBiasState::applyInc`, which adds a translation and multiplies a rotation on the left. Stacking $\mathbf{r} = (\mathbf{r}_p, \mathbf{r}_{cn})$ with its Jacobian $\mathbf{J}$ with respect to the increments of $\mathbf{x}_c$ and $\mathbf{x}_n$ at their current values gives

$$\mathbf{H} = \mathbf{J}^\top \mathbf{J},$$

$$\mathbf{b} = \mathbf{J}^\top \mathbf{r},$$

partitioned into the blocks of $c$ and $n$. The Schur complement of the block of $c$ is the information the culled keyframe leaves on its successor,

$$\mathbf{H}_p = \mathbf{H}_{nn} - \mathbf{H}_{nc} \, \mathbf{H}_{cc}^{-1} \, \mathbf{H}_{cn},$$

$$\mathbf{b}_p = \mathbf{b}_n - \mathbf{H}_{nc} \, \mathbf{H}_{cc}^{-1} \, \mathbf{b}_c.$$

With the Cholesky factor $\mathbf{H}_p = \mathbf{U}^\top \mathbf{U}$ and $\mathbf{r}_0 = \mathbf{U}^{-\top} \mathbf{b}_p$, the prior on $n$ is the residual

$$\mathbf{r}_p(\mathbf{x}_n) = \mathbf{U} \, (\mathbf{x}_n \boxminus \bar{\mathbf{x}}_n) + \mathbf{r}_0,$$

whose gradient and information at $\bar{\mathbf{x}}_n$ are $\mathbf{U}^\top \mathbf{r}_0 = \mathbf{b}_p$ and $\mathbf{U}^\top \mathbf{U} = \mathbf{H}_p$, so it reproduces the marginal at its linearisation point. The first keyframe culled has no prior and is given one of 1 mm in position, $10^{-4}$ rad in rotation, 0.5 m/s in velocity, $10^{-3}$ rad/s in gyroscope bias and 0.05 m/s² in accelerometer bias, which fixes the gauge the fixed keyframe fixed before. When no inertial factor joins $c$ to $n$ the prior is dropped and the next culled keyframe seeds a new one. The visual observations of $c$ are not marginalised, as in ORB-SLAM3's inertial only priors [5], so the prior stays a dense block of 15 columns.

In the adjustment of §3.5.6 the previous keyframe $k_p$ that carries the prior is free, joined to the active window by its inertial factor at full information, and its objective gains $|\mathbf{r}_p(\mathbf{x}_{k_p})|^2$, so the weak link and the fixed pose apply only while no prior is valid.

Statistics. Every marginalising variant lowered the local scale error from 0.087 to between 0.049 and 0.062 and the local shape, the active keyframes' error less its mean, from 0.90 m to between 0.39 m and 0.65 m, on every flight and at both core speeds, at the same busy time (context §32.2 item 4). The prior was valid on 98 % of the cycles. Excited segments kept as anchors and joined by relative pose factors, the proposal the review asked to test, were no better than the baseline on scale (0.086 to 0.242), since a factor across a stretch of constant velocity carries the window's scale and none of its own, and inertial refinements of a scale shared with them, or of the newest segment's, walked to 0.37 to 0.71 wherever their data held no excitation (context §32.2 items 6 and 7). The window's recovered NFR factors in the adjustment matched the marginalisation on scale and shape (0.052, 0.40 m) and need the window's marginalisation packets, so they were not adopted (context §32.2 item 10).

#### 3.5.10 The gauge aligned to the window

The mapper seeds each keyframe from the window's relative motion onto its own newest keyframe (§3.5.4) and fixed its gauge, the yaw about gravity and the three directions of position that no factor of a monocular visual inertial map constrains, on its own estimate. No term related its world to the window's, so its placement integrated every error of its adjustment, 17 m to 53 m by the end of the long flights (`../context/excitation_anchored_local_map.md` §1). With $\mathbf{T}^\ast_k = (\mathbf{R}^\ast_k, \mathbf{p}^\ast_k)$ the map's pose of keyframe $k$, $\mathbf{T}_k = (\mathbf{R}_k, \mathbf{p}_k)$ the window's, kept in `mvpVioPose` in the window's current world, and $\bar{\mathbf{p}}^\ast$ and $\bar{\mathbf{p}}$ their centroids, the rotation about gravity $\mathbf{R}_z(\psi)$ that best carries the map's orientations onto the window's minimises $\sum_k |\mathbf{R}_z(\psi) \, \mathbf{R}^\ast_k - \mathbf{R}_k|^2$, and so maximises $\text{tr}(\mathbf{R}_z(\psi)^\top \mathbf{M})$ with

$$\mathbf{M} = \sum_k \mathbf{R}_k \, \mathbf{R}^{\ast\top}_k.$$

Writing $\mathbf{R}_z(\psi)$ with $\cos\psi$ and $\sin\psi$ gives $\text{tr}(\mathbf{R}_z(\psi)^\top \mathbf{M}) = \cos\psi \, (M_{00} + M_{11}) + \sin\psi \, (M_{10} - M_{01}) + M_{22}$, whose maximum is at

$$\psi = \operatorname{atan2}(M_{10} - M_{01},\ M_{00} + M_{11}).$$

The yaw is taken from the orientations because they stay defined however close together the keyframes are, whereas the yaw of a fit to the horizontal positions is undefined when the keyframes share one horizontal point, as in a vertical climb or a hover. Note, 2026-11-29. This paragraph previously fitted the yaw to the centred horizontal positions by the two dimensional Procrustes closed form, $\psi = \operatorname{atan2}(\sum_k (a_{k,x} b_{k,y} - a_{k,y} b_{k,x}), \sum_k (a_{k,x} b_{k,x} + a_{k,y} b_{k,y}))$, which a full SITL run of 2026-11-29 showed turning the local map about $z$ by up to 169.5° between cycles during the take-off and a hover, where the keyframes spread less than 0.3 m horizontally, a defect the ablation's position metrics could not see (§4.9).

After each adjustment every pose, velocity and prior linearisation point of the map moves by

$$\mathbf{p} \mapsto \mathbf{R}_z(\psi) \, (\mathbf{p} - \bar{\mathbf{p}}^\ast) + \bar{\mathbf{p}},$$

$$\mathbf{R} \mapsto \mathbf{R}_z(\psi) \, \mathbf{R},$$

$$\mathbf{v} \mapsto \mathbf{R}_z(\psi) \, \mathbf{v}.$$

A rotation about gravity and a translation lie in the null space of the visual and inertial factors, which see only relative poses and the direction of gravity, so by (I1) the move changes no residual of the map and the landmarks, held relative to their host keyframes, move with them. This is the soft form of VINS-Mono's practice of keeping its pose graph in the odometry's world [1]. The window's recovered NFR factors cannot replace it, since relative pose and roll pitch factors are invariant to the same four directions.

Statistics. The gauge brought the local map ATE from 37.5 m to within 0.1 m of the window's error in every gauged variant and the global drift from 8.4 % to between 4.5 % and 7.0 % per 100 m, while the shape and scale stayed those of the map it moved (context §32.2 item 5). With the window's NFR factors in place of the gauge the map's scale and shape were those of the marginalisation but its placement drifted, 7.91 m against 5.33 m (context §32.2 item 10). Together with the marginalisation, `E11_MGGA_NR` ranked first of 43 desktop configurations, publishing 5.29 m and 8.07 m with 4 to 17 jumps, a local map of 5.33 m and 8.08 m with a shape of 0.40 m and a scale error of 0.049, and a global map drifting 4.5 % and 5.3 % per 100 m, at a busy p95 of 52 ms on the desktop and 214 ms and 224 ms at $k$ = 4.3 (context §32.3).

### 3.6 Level 2, the NFR mapper fallback

The NFR mapper [3] holds no inertial residual. From each marginalisation packet it recovers relative pose factors and roll pitch factors, with $\tilde{\mathbf{T}}_{ij}$ and $\tilde{\mathbf{R}}_i$ the window's values at marginalisation,

$$\mathbf{r}^\text{rel}_{ij} = \text{Log}(\tilde{\mathbf{T}}_{ij}^{-1} \mathbf{T}^{\ast -1}_i \mathbf{T}^\ast_j),$$

$$\mathbf{r}^\text{rp}_i = \left[ \tilde{\mathbf{R}}_i \mathbf{R}^{\ast\top}_i (-\mathbf{e}_z) \right]_{xy},$$

with $\mathbf{e}_z$ the third unit vector, and bundle adjusts them with its reprojection residuals over every keyframe of its 3 s map. It applies every correction in full. Its solver damps the normal equations by $\text{diag}(\mathbf{H}) \lambda$, floored at `mapper_lm_lambda_min`, and accepts any step that lowers the cost. With a floor of $10^{-32}$ and a weakly constrained gauge, one accepted step moved all keyframes by $9 \times 10^4$ m on `t110`, and steps of 55 to 442 preceded both collapses on `t113` (D6 of `vislam_ablation.md` §9.3). The final solver rejects a step whose largest component exceeds $\delta_\text{max}$ = `mapper_max_step` = 10 as it rejects a failed step,

$$|\boldsymbol{\delta}|_\infty > \delta_\text{max} \Rightarrow \lambda \leftarrow \min(\lambda_\text{max}, \nu \lambda), \nu \leftarrow 2 \nu,$$

and solves again. The accepted steps of the healthy reference maps had a 99.9th percentile of 0.17 to 4.9 and a maximum of 0.2 to 69 outside the last 6 s of each flight, so the bound leaves every step below the 99.9th percentile untouched (`vislam_ablation.md` §10.4.8). Raising the damping floor instead would slow every healthy cycle, since the collapse of `t110` happened at a damping of $5 \times 10^{-5}$. The fallback keeps the working tree's observation weights, $\sigma$ = 0.25 px and a Huber threshold of 1.5, with which it was measured.

Statistics. Following from the release and starting at the fold gave equal maps, 3.01 and 2.96 m after the fold, and following archives the take-off keyframes at 0.43 m (context §29.4 item 5). At $k$ = 4.3 the NFR mapper batched 12 to 17 keyframes, since it takes every keyframe the window publishes, so it is real time on the desktop only. On the long flights it oscillated with the rows and $\mathbf{T}_{mw}$ on as configured, 302 jumps per flight (`E11_NFRM_T1`), and with both off it published the window's 5.29 m and 8.07 m and kept a local map of 5.32 m and 8.15 m, a shape of 0.42 m, a scale error of 0.056 and a global drift of 4.5 % per 100 m at a busy p95 of 71 ms and 80 ms (`E11_NFRM_NR`, context §32.2 item 11). It seeds each keyframe at the window's own pose, so its placement follows the window without the gauge of §3.5.10.

### 3.7 Level 0, the global map, and the levels in the logs and the visualiser

At the end of each cycle the local map's keyframes split into the active set $\mathcal{W}$ and the constant set $\mathcal{K} \setminus \mathcal{W}$, and a landmark is active when a keyframe of $\mathcal{W}$ observes it. The NFR mapper's active set is every keyframe. The global map $\mathcal{G}$ receives every keyframe culled from $\mathcal{K}$ with the pose and epoch it had when culled, its observations, the mapper's own factors that involve it, the inertial factor that starts at it for `LocalMapperVI` and the relative pose and roll pitch factors for the NFR mapper, and every landmark it hosts with its world position at that moment,

$$\mathbf{p}_l = \mathbf{T}_{w i_h} \mathbf{T}_{i c} \pi^{-1}(\mathbf{u}_l, d_l),$$

where $h$ is the host keyframe, $\mathbf{T}_{i c}$ the camera's extrinsic calibration, $\mathbf{u}_l$ the stereographic direction, $d_l$ the inverse distance and $\pi^{-1}$ the homogeneous unprojection of `BundleAdjustmentBase::get_current_points`. The keyframes are archived before their landmarks are rehosted, and a rehosted landmark is written again when its new host leaves, so $\mathcal{G}$ holds its last position. Nothing in $\mathcal{G}$ moves until a loop closure. A 10 minute flight at 3 culled keyframes per second adds about 1,800 keyframes of a few hundred observations each, a few tens of megabytes.

The logs gain `map_kf_pose.csv`, every keyframe's pose with its epoch and level at every cycle and at its archive, and `map_levels.csv`, the counts of each level. The visualiser draws the global level green, the constant level dark red, and the active level red on top, distinct from the window's blue and the global green, the points of every level at the local map's point size of 2, so the global map reads as one layer with the local map. The window's own landmarks keep their blue at the same size.

Statistics. Every keyframe culled from `E10_W05_SP`'s map reached the global map, 147 to 164 keyframes over the half edge segments, the 23 to 33 take-off keyframes at 0.45 m with their observations, where the archive of the fifth ablation held poses only (context §30.1 item 4).

### 3.8 The device profiles and the real time condition

A mapper is real time on a device of slowdown $k$ when its busy time per cycle, measured on the desktop core as $t_\text{busy}$, satisfies

$$k \, t_\text{busy,p95} < \Delta t_\text{kf},$$

with $\Delta t_\text{kf}$ the keyframe spacing. The selected configuration's 48 ms on the desktop gives $4.3 \times 48 = 206$ ms below 300 ms, which the dilated replays confirmed at 193 ms. On the Pi 4B, $10 \times 48 = 480$ ms exceeds 300 ms, so its profile matches five neighbours and a spacing of 0.5 s, with which the fourth ablation's mapper kept 281 ms against 500 ms at $k$ = 10, and scales the active window to 4 s and the span to 4.5 s to keep the same number of keyframes.

| Key | Desktop, Pi 5, Orin Nano Super (`sitl_config_vo.json`) | Pi 4B (`sitl_config_vo_pi4.json`) | NFR fallback, desktop (`sitl_config_vo_nfr.json`) |
|---|---|---|---|
| `local_mapper_type` | VI | VI | NFR |
| `local_mapper_match_neighbours` | 10 | 5 | 10 |
| `local_mapper_vi_kf_min_interval_s` | 0.3 | 0.5 | 0.3, unread |
| `local_mapper_vi_active_s` | 3.0 | 4.0 | 3.0, unread |
| `local_mapper_max_span_s` | 3.3 | 4.5 | 3.0 |
| measured busy p95 on the worst bag | 51 ms at $k$ = 1 and 217 ms at $k$ = 4.3 on the square bags, 54 ms and 224 ms on the long flights | not replayed, 289 ms at $k$ = 10 for the fourth ablation's mapper | 80 ms at $k$ = 1 on both |
| `vio_local_map_pos_std`, `vio_global_map_drift_pos_std` | 0.0, 0.0 | 0.0, 0.0 | 0.0, 0.0 |

The Pi 5 and the Orin Nano Super share the desktop's file, because the fourth and sixth ablations measured them with the desktop's settings at their slowdown. The Pi 4B profile was scaled from the fourth ablation and was not replayed with the active window and the blend.

### 3.9 Review of the concerns raised in the ablations

Every defect, open question and failure the six ablations recorded is listed with the way the final architecture answers it.

| Concern | Where recorded | Answer in the final architecture |
|---|---|---|
| D1, packets in the window's world and keyframes in the map's | plan §9.3 | raw keyframes, §3.4.1, so both carry the window's world |
| D2, replays joining their bag late | plan §9.3 | harness only, fixed by the delayed launch |
| D3, the coarse job's deadline is wall time | plan §9.3 | open. Synchronous jobs took at most 18 ms, and no job timed out on isolated lanes, so the deadline did not bind in any measured run |
| D4, an unbounded mapper starving the window | plan §9.3 | one thread arena (§3.5.1), the landmark budget, the abort and the span bound the mapper's cost |
| D5, the loop through $\mathbf{T}_{mw}$ and the map | plan §9.3 | raw keyframes, §3.4.1 |
| D6, the NFR map's collapse at touchdown | plan §9.3 | the step bound, §3.6, and the rejection gate, §3.4.4, which keeps a collapsed map out of the window and the outputs. The root cause on `t110`, a prior without position information after the delayed phase, is open |
| D8, leaked shared memory | plan §9.3 | harness only |
| `vio_max_states` above 3 aborts the estimator | plan §6.6 item 2 | open, the window keeps 3 states |
| the slow take-off loses most of its scale over the first 2 s | plan §6.6 item 1 | reduced by the baseline of 0.2, not removed, and left to the global level |
| the window's take-off scale error of 7 to 10 % sets the output error | context §27.4 item 5 | no 1 to 5 s mapper observes it, and no covisible constant history anchored it (§3.5.5), so it belongs to a scale refinement over the global map, which now holds the take-off keyframes with their observations and inertial factors |
| the take-off coarse fit of the mappers | plan §12.4 item 1 | not ported, wrong on three bags of four, and its pose noise term is recorded for the global level (plan §12.9 item 2) |
| the take-off keyframes reached neither level | plan §12.10 | the mapper starts at the release and archives them through its culling, §3.5.7 and §3.7 |
| the take-off keyframes damaged the map when held | context §29.4 | only on a map with a constant take-off structure at the fold, which the 3 s active window removes, §3.5.5 |
| the take-off keyframes batched up to 22 on the edge | context §30.3 item 6 | spacing from the release, §3.5.8 |
| a following visual inertial mapper's poses compared across a correction | found in this review | carried to the latest epoch for both mappers, §3.4.2 |
| the selected configurations ran with $\mathbf{T}_{mw}$ off | context §29.1, §30.1 | on the long flights the transform made the output oscillate, so it is off in every SITL profile, §3.4.5. Note, 2026-11-29. The answer previously relied on the gate measured harmless on `E5_VI_TMW` |
| the output oscillated by 278 to 588 jumps per flight on the long SITL flights | context §32.2 item 2 | $\mathbf{T}_{mw}$ off until a loop closure, §3.4.5 |
| turning $\mathbf{T}_{mw}$ off also removed the only rejection of drifting rows | context §32.2 item 1 | the rows off in every SITL profile, and a gate on their own disagreement at 5 m for any configuration that turns them on, §4.10 |
| the visual inertial map lost its scale where the excitation was low and its world drifted from the window's | context §32.2 items 4 and 5 | the marginalisation of §3.5.9 and the gauge of §3.5.10 |
| excited segments as anchors of the local map | plan §15 | rejected, §3.5.9 |
| the marginalisation and the gauge were measured on four long flights only | context §32.4 item 9 | open, the square bags and the Pi 4B profile are to be replayed |
| the window was never dilated, 24 to 28 ms on one desktop core against a 54 ms frame period | plan §12.9 item 1 | open, needs a run on the device, a lower frame rate or the window's TBB threads on the device's other cores |
| the window diverges at the square's first corner, 85 to 100 m of output RMS | plan §12.4 item 7 | open, a window problem and not a mapper problem |
| the global map's memory and its copy to the visualiser grow with the flight | plan §12.9 item 5 | open, a few tens of megabytes per 10 minutes, bounded later by writing it to disk and sending additions only |
| bag of words retrieval off and a third of the descriptors for a loop closure | plan §12.9 item 4 | open, for the loop closure's change |
| the batch at $k$ = 4.3 is 2 to 3 keyframes, not 1 | context §30.3 item 7 | accepted, the busy p95 of 193 ms stays below the 300 ms spacing |
| the Pi 4B profile was not replayed | plan §14.9 item 1 | open, the profile is provided scaled |

## 4. Implementation plan

### 4.1 Starting point

The working tree on `master` (`cfc9de1`) holds about 9,000 inserted and 2,400 deleted lines in 43 tracked files and the untracked files `include/basalt/vi_estimator/mapper_base.h`, `local_mapper_vi.h`, `src/vi_estimator/mapper_base.cpp` and `local_mapper_vi.cpp`. Their parts that the final architecture keeps unchanged are the gravity and scale period with delayed marginalisation and the stationary warm start, the relative pose rows (`LocalMapRows`, `LocalMapRows2`), the output transform (`GlobalMapPoseDriftRows2`, `ToMapFrame`), the `MapperBase` refactor with `LocalMapper` and `NfrMapper`, the keyframe payload of the visual inertial mapper (`Keyframe::mState`, `mPrevKfTNs`, `mvImuSamples`), the settle rule of `MapperBase`, and the logs. A search of the tree on 2026-11-28 found none of the ablations' keys or members in it (`vio_converge_step`, `mpGsFoldPending`, `local_mapper_max_span_s`, `ArchiveKeyframe` and the rest), so every change below is new.

Every line number below is a line of the working tree as it stood on 2026-11-28 before any change of this plan, counted in the file as a whole, so the changes of one file are best applied from its end towards its start, or by matching the quoted text, which is unique in each file.

### 4.2 Cleanup policy

The review asked for a code base that implements the final choices only, on top of the current abstractions, with as few changes as possible. Three rules follow.

1. Code that exists only in the working tree and that the ablations measured and rejected is removed outright, not commented out, since it has never been on `master` and the user has asked for its removal. This is the working tree's visual inertial optimisation of `local_mapper_vislam.md` Changes 5 and 8, `LocalMapperVI::Optimise`, `RescaleMap`, `VelPriorCost` and the velocity prior, their keys `local_mapper_vi_scale_min_sigmas`, `local_mapper_vi_scale_step_max` and `local_mapper_vi_vel_prior_std`, the log record `map_vi_scale`, the newest keyframe fit `GlobalMapPoseDriftRows` and its key `vio_global_map_drift_all`, and the gate openings of the coarse phase. Their code remains in `plans/local_mapper_vislam.md`, `plans/vio_abs_pose_fix.md` and the scratch trees `/ws/scratch/ablation/abl8` and `/ws/scratch/vislam_rt/basalt`.
2. A behaviour the final architecture always wants is written as code, not behind a key. The selected mapper always follows the window's corrections, always aborts on a queued keyframe, always spaces its keyframes and always solves the local inertial BA, so the scratch keys `local_mapper_vi_local_inertial_ba`, `local_mapper_vi_follow_corrections`, `local_mapper_abort_on_queue` and `local_mapper_vi_space_before_fold` are not ported. Change 1 of the ablations, the fold at convergence, changes the meaning of `vio_gs_dm_coarse_converge_count` directly, as `vislam_ablation.md` §10.5 Change 1 planned, since only SITL sets it above 0.
3. A value that differs between devices or between the two mappers, or that `master` fixes differently for the EuRoC, TUM-VI and KITTI configurations, is a key with a default that reproduces the working tree's behaviour for every configuration that does not set it.

Not ported, as the ablations rejected them or the final architecture no longer needs them, are the start at the fold and its keyframe flag (`local_mapper_start_after_fold`, `Keyframe::mGsActive`, ablation Change 12), the take-off archive (`local_mapper_archive_takeoff`, Change 22), the keyframe count of the inertial window (`local_mapper_vi_inner_kfs`), the hold, the adjustment at the fold, the coarse take-off fits, the NFR active window and its scale and tilt correction, the outer keyframe modes and the adaptive region, the full information link, $\mathbf{T}_{mw}$ anchored at the newest keyframe (`vio_global_map_drift_mode`), the rest velocity anchor, the held position deviation, the relative cost tolerance, the harness hooks `ABL_MAPPER_DILATE`, `ABL_MAPPER_CPU`, `ABL_LOG_DIR` and `ABL_GT_RAW`, and the scratch logs `map_scale_fuse.csv` and `map_const_covis.csv`. Of the seventh ablation the harness switches `ABL7_*`, the excited anchors, the inertial scale and tilt refinements, the scale prior at low excitation, the row gate `ABL7_ROWGATE`, the window's NFR factors in `LocalMapperVI`, its marginalisation packet queue, the cycle level `ABL_MAPPER_DILATE` and the log `abl7.csv` are not ported, and the marginalisation and the gauge are written as code, since the selected mapper always wants them.

### 4.3 The changes and the ablation changes they implement

| Change | What | Files | Ablation changes |
|---|---|---|---|
| F1 | configuration keys | `vio_config.h`, `vio_config.cpp` | 2, 5, 6, 7, 10, 11, 16, 25, 26 |
| F2 | fold at the coarse convergence | `sqrt_keypoint_vio.h`, `sqrt_keypoint_vio.cpp` | 1 |
| F3 | the window's step tolerance | `sqrt_keypoint_vio.cpp` | 2 |
| F4 | rows only from the fold | `sqrt_keypoint_vio.cpp` | 3 |
| F5 | the window's own poses to the mapper | `sqrt_keypoint_vio.cpp` | 4 |
| F6 | one transform fit for any mapper and its acceptance gate | `sqrt_keypoint_vio.h`, `sqrt_keypoint_vio.cpp`, `logger.h`, `logger.cpp`, `test_vio.cpp` | 5, 6, 19 |
| F7 | both mappers' poses carried to the latest epoch | `sqrt_keypoint_vio.cpp` | new, found in this review |
| F8 | the NFR mapper's step bound | `nfr_mapper.cpp` | 7 |
| F9 | the mapper's thread arena and matching neighbours | `mapper_base.h`, `mapper_base.cpp` | 10, 16 |
| F10 | the span bound | `mapper_base.cpp` | 11 |
| F11 | the map levels, the global map and their logs | `mapper_base.h`, `mapper_base.cpp`, `local_mapper.h`, `local_mapper.cpp`, `logger.h`, `logger.cpp`, `utils.h` | 17 |
| F12 | the visualisation of the levels | `utils.h`, `mapper_base.cpp`, `visualiser.cpp` | 18 |
| F13 | `LocalMapperVI` as the local inertial BA | `local_mapper_vi.h`, `local_mapper_vi.cpp`, `logger.h`, `logger.cpp`, `mapper_base.h` | 13, 25, 26, 27 |
| F14 | configuration files | `data/` | 8, 14, 19, 20, 23, 28 |
| F15 | documentation | `doc/`, `context/`, `plans/` | 9, 15, 21, 24, 29 |
| F16 | the marginalisation of culled keyframes and its unit test | `local_mapper_vi.h`, `local_mapper_vi.cpp`, `test_vio.cpp` | 30 |
| F17 | the gauge aligned to the window and its unit test | `local_mapper_vi.h`, `local_mapper_vi.cpp`, `test_vio.cpp` | 31 |
| F18 | the rows and $\mathbf{T}_{mw}$ off in the SITL profiles | `data/sitl_config_vo*.json` | 32 |
| F19 | documentation of F16 to F18 | `doc/`, `context/`, `plans/` | 33 |

### 4.4 The window

#### Change F1. Configuration keys, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`

Need. Ten keys are added and four removed. Each is declared in `struct VioConfig`, defaulted in `VioConfig::VioConfig` and serialised in `serialize`, since a key missing from a configuration file is fatal (`../context/vio_config_json.md`).

| Key | Default | Read by | Change |
|---|---|---|---|
| `vio_converge_step` | $10^{-4}$, the constant of `master` | `SqrtKeypointVioEstimator::optimize` | F3 |
| `vio_global_map_drift_refit_m` | 0, refit in every solve | `MapAcceptance` | F6 |
| `vio_global_map_drift_reject_m` | 0, never reject | `MapAcceptance` | F6 |
| `mapper_max_step` | 0, no bound | `NfrMapper::optimize` | F8 |
| `local_mapper_max_threads` | 0, the global TBB pool | `MapperBase::Initialise` | F9 |
| `local_mapper_max_span_s` | 0, no bound | `MapperBase::SelectKeyframesToCull` | F10 |
| `local_mapper_match_neighbours` | 5, the constant of the working tree | `MapperBase::MatchLocal` | F9 |
| `local_mapper_vi_active_s` | 3.0 | `LocalMapperVI::ActiveCount` | F13 |
| `local_mapper_vi_max_landmarks` | 150 | `LocalMapperVI::LocalInertialBa` | F13 |
| `local_mapper_vi_scale_fuse_w` | 0.5 | `LocalMapperVI::ApplyGravityScaleCorrection` | F13 |
| `vio_global_map_drift_all` | removed | | F6 |
| `local_mapper_vi_scale_min_sigmas`, `local_mapper_vi_scale_step_max`, `local_mapper_vi_vel_prior_std` | removed | | F13 |

The three keys of `LocalMapperVI` default to the selected values, since the working tree's behaviour of that mapper is removed by F13 and no configuration but SITL selects it.

In `vio_config.h`, after line 72, `int vio_max_iterations;`.

```cpp
    // Largest component of an accepted step below which the estimator's
    // Levenberg-Marquardt iterations end.
    double vio_converge_step;
```

Lines 125 to 127, the comment and declaration of `vio_global_map_drift_all`, are replaced by the following.

```cpp
    // Largest translation disagreement, in metres, of the shared keyframes
    // under the current output transform above which the transform is fitted
    // again, until it falls below a quarter of it, 0 fits in every solve.
    double vio_global_map_drift_refit_m;
    // Disagreement above which the mapper's poses are rejected, for the
    // relative rows and the fit alike, 0 never rejects.
    double vio_global_map_drift_reject_m;
```

After line 228, `double mapper_lm_lambda_max;`.

```cpp
    // Largest component of a pose increment the mapper's Levenberg-Marquardt
    // step may apply, metres or radians, 0 for no bound.
    double mapper_max_step;
```

After line 237, `double local_mapper_filter_outlier_threshold;`.

```cpp
    // Threads of the mapper's TBB arena, 0 for the global pool.
    int local_mapper_max_threads;
    // Largest span in seconds of the local map, 0 for no bound.
    double local_mapper_max_span_s;
    // Temporal neighbours every new keyframe is matched against.
    int local_mapper_match_neighbours;
```

Lines 261 to 268, the comments and declarations of `local_mapper_vi_scale_min_sigmas`, `local_mapper_vi_scale_step_max` and `local_mapper_vi_vel_prior_std`, are replaced by the following.

```cpp
    // Seconds of the newest keyframes the visual inertial mapper's
    // adjustment frees, at least one keyframe staying fixed.
    double local_mapper_vi_active_s;
    // Largest number of landmarks the adjustment linearises, those with the
    // most observations, 0 for all.
    int local_mapper_vi_max_landmarks;
    // Weight of the estimator's corrected scale against the map's own when
    // the map follows a gravity and scale correction, 1 applying the
    // correction in full and 0 keeping the map's scale.
    double local_mapper_vi_scale_fuse_w;
```

In `vio_config.cpp`, after line 74, `vio_max_iterations = 7;`.

```cpp
  vio_converge_step = 1e-4;
```

Line 97, `vio_global_map_drift_all = true;`, is replaced by the following.

```cpp
  vio_global_map_drift_refit_m = 0.0;
  vio_global_map_drift_reject_m = 0.0;
```

After line 152, `mapper_lm_lambda_max = 1e2;`.

```cpp
  mapper_max_step = 0.0;
```

After line 161, `local_mapper_filter_outlier_threshold = 3.0;`.

```cpp
  local_mapper_max_threads = 0;
  local_mapper_max_span_s = 0.0;
  local_mapper_match_neighbours = 5;
```

Lines 169 to 171, the defaults of the three removed keys, are replaced by the following.

```cpp
  local_mapper_vi_active_s = 3.0;
  local_mapper_vi_max_landmarks = 150;
  local_mapper_vi_scale_fuse_w = 0.5;
```

In `serialize`, after line 262, `ar(CEREAL_NVP(config.vio_max_iterations));`.

```cpp
  ar(CEREAL_NVP(config.vio_converge_step));
```

Line 292, the serialisation of `vio_global_map_drift_all`, is replaced by the following.

```cpp
  ar(CEREAL_NVP(config.vio_global_map_drift_refit_m));
  ar(CEREAL_NVP(config.vio_global_map_drift_reject_m));
```

After line 346, `ar(CEREAL_NVP(config.mapper_lm_lambda_max));`.

```cpp
  ar(CEREAL_NVP(config.mapper_max_step));
```

After line 355, `ar(CEREAL_NVP(config.local_mapper_filter_outlier_threshold));`.

```cpp
  ar(CEREAL_NVP(config.local_mapper_max_threads));
  ar(CEREAL_NVP(config.local_mapper_max_span_s));
  ar(CEREAL_NVP(config.local_mapper_match_neighbours));
```

Lines 363 to 365, the serialisation of the three removed keys, are replaced by the following.

```cpp
  ar(CEREAL_NVP(config.local_mapper_vi_active_s));
  ar(CEREAL_NVP(config.local_mapper_vi_max_landmarks));
  ar(CEREAL_NVP(config.local_mapper_vi_scale_fuse_w));
```

Rationale. The keys of the ablations' `local_mapper_vi_liba_iterations` and `local_mapper_vi_liba_converge_step` are not added. The existing `local_mapper_opt_iterations` already sets the visual inertial mapper's iterations in the working tree (`local_mapper_vi.cpp:194`), so it carries the 4 iterations of the selected configuration on SITL and keeps the NFR mapper's 5 elsewhere, and the step tolerance of $10^{-3}$ is a constant of the adjustment (F13). Backwards compatibility. Every default reproduces the working tree for the window, the NFR mapper and the offline mappers. `scripts/analysis/compare_variants.py:286` reads `local_mapper_vi_vel_prior_std` only when a configuration holds it, so it keeps working on old and new logs.

#### Change F2. The fold at the coarse convergence, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. §3.3.2. The working tree ends the coarse phase at convergence and then folds only on the clock.

In `sqrt_keypoint_vio.h`, after line 385, `bool mpDmForceReplace = false;`.

```cpp
    // A converged coarse phase is followed by one readvance at the final
    // block, whose installation folds the period.
    bool mpGsFoldAfterReplace = false;
    bool mpGsFoldPending = false;
```

In `SqrtKeypointVioEstimator::UpdateDelayedMarg`, after line 3147, `mpDmForceReplace = true;`, where the coarse phase ends.

```cpp
        mpGsFoldAfterReplace = coarseConverged;
```

In the `install` lambda of the same function, in the branch of a delayed job, after line 3116, `if (mpGsDelayedStartNs < 0) mpGsDelayedStartNs = last_state_t_ns;`.

```cpp
            if (mpGsFoldAfterReplace) mpGsFoldPending = true;
```

In `SqrtKeypointVioEstimator::marginalize`, line 1838, `if (elapsed) FoldGravityScale();`, becomes the following. The fold cannot run inside `UpdateDelayedMarg`, since `FoldGravityScale` destroys the store that function uses.

```cpp
        if (elapsed || mpGsFoldPending) FoldGravityScale();
```

Rationale. This is the estimator change of `local_mapper_vislam.md` Change 9's prototype, measured in every replay of the six ablations as `vio_gs_fold_at_convergence` true, less its key. Backwards compatibility. Every configuration but SITL sets `vio_gs_dm_coarse_converge_count` 0, so `coarseConverged` is false and nothing changes there. The delayed marginalisation tests of `test_vio` do not set the count.

#### Change F3. The window's step tolerance, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. §3.3.3. In `SqrtKeypointVioEstimator::optimize`, line 2490, the stopping test after an accepted step reads the key of F1.

```cpp
                    if ((f_diff > 0 && f_diff < Scalar(1e-6)) ||
                        step_norminf < Scalar(config.vio_converge_step)) {
```

Backwards compatibility. The default $10^{-4}$ is the working tree's constant, and every configuration file but SITL's carries it (F14).

#### Change F4. Rows only from the fold, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. §3.4.3. In the `install` lambda of `SqrtKeypointVioEstimator::UpdateDelayedMarg`, two lines are deleted, line 3102, `if (job->mCoarseScaleFree) mpLocalMapOpen = true;`, in the coarse branch, and line 3115, `mpLocalMapOpen = true;`, in the delayed branch. The gate then opens only at line 1840 of `marginalize`, unchanged.

```cpp
    if (!mpGsActive) mpLocalMapOpen = true;
```

Rationale. The coarse phase gate was an experiment of the working tree, measured and rejected (context §25.2 item 5), so no copy is kept. Backwards compatibility. With `vio_gs_enable` false, as in every configuration but SITL, `mpGsActive` is false from the first frame and the gate opens there as before. With the rows and $\mathbf{T}_{mw}$ off, the gate changes nothing.

#### Change F5. The window's own poses to the mapper, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. §3.4.1. In `SqrtKeypointVioEstimator::PublishKeyframe`, lines 2603 to 2607, the comment and the pose, become the following.

```cpp
    // Rebuilt rather than copied so linearized stays false, which
    // NfrMapper::optimize asserts before applying an increment. The mapper
    // holds the estimator's own poses and the output transform multiplies the
    // outputs only, so that the transform is fitted to a map it does not move.
    kf->pose = PoseStateWithLin<double>(
        last_state_t_ns,
        it_state->second.getState().T_w_i.template cast<double>());
```

Lines 2612 and 2613, the state, become the following.

```cpp
    kf->mState = it_state->second.getState().template cast<double>();
```

The state output, the visualisation output and the pose returned by `ProcessFrame` keep `ToMapFrame` (lines 1020, 1034, 1039, 1043 and 1066). Backwards compatibility. While $\mathbf{T}_{mw}$ is the identity, as in every configuration with `vio_global_map_drift_pos_std` 0, the published poses are bit identical.

#### Change F6. One transform fit for any mapper and its acceptance gate, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`, `test/src/test_vio.cpp`

Need. §3.4.4. The working tree fits either all shared keyframes or the newest one, with the visual inertial mapper only, in every solve.

The gate as a struct at namespace scope, so that `test_vio` can test it without an estimator. In `sqrt_keypoint_vio.h`, after line 58, the blank line that follows `struct DriftPair`.

```cpp
// Whether the estimator fits the output transform and accepts the mapper's
// poses, from the largest translation disagreement of the shared keyframes
// under the current transform. The fit runs while the disagreement has
// exceeded the refit bound and not yet fallen below a quarter of it, and the
// mapper's poses are rejected while it exceeds the rejection bound. A bound
// of 0 disables its rule.
struct MapAcceptance {
    double mRefitM = 0;
    double mRejectM = 0;
    bool mRefit = true;
    bool mRejected = false;

    void Update(double maxTrans) {
        mRejected = mRejectM > 0 && maxTrans > mRejectM;
        if (mRefitM <= 0 || mRejected) return;
        if (maxTrans > mRefitM)
            mRefit = true;
        else if (maxTrans < 0.25 * mRefitM)
            mRefit = false;
    }
    bool Fits() const { return !mRejected && (mRefitM <= 0 || mRefit); }
};

```

The member, after line 507, `double mpDriftCost = 0, mpDriftMaxTrans = 0, mpDriftMaxRot = 0;`.

```cpp
    MapAcceptance mpMapAcceptance;
```

Lines 188 and 189, the end of the comment of `GetLocalMapPoses`, become the following.

```cpp
    // the gate is closed, or, unless requireRows is false, while the local
    // map rows are off or the mapper's poses are rejected.
```

Lines 222 to 232, the end of the comment and the declaration of `GetGlobalMapPairs`, the declaration and comment of `GlobalMapPoseDriftRows`, and the comment of `GlobalMapPoseDriftRows2`, become the following.

```cpp
    // its gate is closed, or, unless measure is set, while the acceptance
    // holds the transform or rejects the mapper's poses.
    void GetGlobalMapPairs(const AbsOrderMap& aom,
                           Eigen::aligned_vector<DriftPair>& vPairs,
                           bool measure = false) const;
    // Rows of the pose error of every shared keyframe carried by Tmw, with
    // columns for the translation and yaw of Tmw only, each weighted by the
    // inverse of their number.
```

In `sqrt_keypoint_vio.cpp`, the constructor sets the bounds, after line 82, `mpZeroVelocityWeight = Scalar(config.vio_zero_velocity_weight);`.

```cpp
    mpMapAcceptance.mRefitM = config.vio_global_map_drift_refit_m;
    mpMapAcceptance.mRejectM = config.vio_global_map_drift_reject_m;
```

In the linearisation of `optimize`, lines 2068 to 2071 become one call.

```cpp
            GlobalMapPoseDriftRows2(vDriftPairs, mpTmw, driftJ, driftR);
```

In its step evaluation, lines 2396 to 2401 become one call.

```cpp
                    GlobalMapPoseDriftRows2(vDriftPairs, mpTmw, driftJNew,
                                            driftRNew);
```

At the end of `optimize`, lines 2534 to 2548, the block that evaluates the fit for the log, become the following, which measures the disagreement whatever the gate and updates it for the next solve.

```cpp
        {
            Eigen::aligned_vector<DriftPair> vPairs;
            GetGlobalMapPairs(aom, vPairs, true);
            Eigen::MatrixXd J;
            Eigen::VectorXd r;
            mpDriftMaxTrans = mpDriftMaxRot = 0;
            GlobalMapPoseDriftRows2(vPairs, mpTmw, J, r, &mpDriftMaxTrans,
                                    &mpDriftMaxRot);
            mpDriftPairs = int(r.rows() / POSE_SIZE);
            mpDriftCost = 0.5 * r.squaredNorm();
            // The disagreement of this solve gates the next one.
            if (!vPairs.empty()) mpMapAcceptance.Update(mpDriftMaxTrans);
        }
```

`GetLocalMapPoses`, lines 3353 to 3356, the rows refused while the mapper's poses are rejected.

```cpp
    if (!mpLocalMapOpen ||
        (requireRows && (mpMapAcceptance.mRejected ||
                         config.vio_local_map_pos_std <= 0 ||
                         config.vio_local_map_rot_std_deg <= 0)))
        return;
```

`GetGlobalMapPairs`, lines 3518 to 3525, the signature and the gate, the restriction to `LocalMapperType::VI` removed.

```cpp
template <class Scalar_>
void SqrtKeypointVioEstimator<Scalar_>::GetGlobalMapPairs(
    const AbsOrderMap& aom, Eigen::aligned_vector<DriftPair>& vPairs,
    bool measure) const {
    vPairs.clear();
    if (mpGsActive || config.vio_global_map_drift_pos_std <= 0 ||
        config.vio_global_map_drift_rot_std_deg <= 0 ||
        (!measure && !mpMapAcceptance.Fits()))
        return;
```

Lines 3538 to 3548, the definition of `GlobalMapPoseDriftRows` with the blank line after it, are deleted.

The logs. In `measure`, line 985 passes the rejection to `vio_pose_update.csv`, whose `rejected` column the working tree fills with 0, and line 998 the fit flag to `vio_global_map_drift.csv`.

```cpp
    mpLogger->AddVioPoseUpdate(
        opt_flow_meas->t_ns, poseUpdatePending, mpLocalMapPairs,
        mpMapAcceptance.mRejected ? 1 : 0,
```

```cpp
    mpLogger->AddVioGlobalMapDrift(
        opt_flow_meas->t_ns, mpDriftPairs, mpMapAcceptance.Fits(),
```

In `logger.h`, line 245, and in `logger.cpp`, line 967, the argument `bool all` of `AddVioGlobalMapDrift` is renamed `bool refit`, and in `logger.cpp` line 975, `s.add("all", all ? 1.0 : 0.0);`, becomes `s.add("refit", refit ? 1.0 : 0.0);` and line 403 registers the column `{"refit", "count"}` in place of `{"all", "count"}`.

The unit test. In `test_vio.cpp`, after line 9, `#include <basalt/vi_estimator/marg_helper.h>`.

```cpp
#include <basalt/vi_estimator/sqrt_keypoint_vio.h>
```

After line 1054, the final `#endif`, so that the test builds with either instantiation.

```cpp

TEST(VioTestSuite, MapAcceptanceTest) {
  basalt::MapAcceptance a;
  a.mRefitM = 0.5;
  a.mRejectM = 5.0;
  EXPECT_TRUE(a.Fits());
  a.Update(0.2);
  EXPECT_TRUE(a.Fits());
  a.Update(0.1);
  EXPECT_FALSE(a.Fits());
  a.Update(0.4);
  EXPECT_FALSE(a.Fits());
  a.Update(0.6);
  EXPECT_TRUE(a.Fits());
  a.Update(6.0);
  EXPECT_TRUE(a.mRejected);
  EXPECT_FALSE(a.Fits());
  a.Update(0.3);
  EXPECT_FALSE(a.mRejected);
  EXPECT_TRUE(a.Fits());

  basalt::MapAcceptance always;
  always.Update(100.0);
  EXPECT_FALSE(always.mRejected);
  EXPECT_TRUE(always.Fits());
}
```

Rationale. The measurement is the unweighted largest translation residual that `GlobalMapPoseDriftRows2` already returns, the function the fit itself minimises, so the gate and the fit agree on what disagreement means and the bounds are in metres. The refit flag starts true and holds through a rejection, as the scratch code measured on `E5_VI_TMW` did. The measurement of solve $t$ gates solve $t + 1$, one frame of latency against a mapper that publishes every 300 ms. `GetGlobalMapPairs` asks `GetLocalMapPoses` for its poses with `requireRows` false, so a rejected map is still measured and its rejection lifts once it agrees again. `GlobalMapPoseDriftRows2` keeps its name, since renaming it would add changes that serve no decision. Backwards compatibility. With both bounds 0, `Fits` is always true and `mRejected` always false, so the fit runs in every solve as the working tree's `vio_global_map_drift_all` true did, which every configuration source set. Every configuration but SITL has `vio_global_map_drift_pos_std` 0, so no pair is formed and nothing changes. The column `all` of `vio_global_map_drift.csv` becomes `refit`. `scripts/analysis/compare_variants.py` and `/ws/scratch/ablation/compare.py` read only its translation and yaw columns, and `/ws/scratch/vislam_rt/tools/metrics.py:68` reads either name since 2026-11-28.

#### Change F7. Both mappers' poses carried to the latest epoch, `src/vi_estimator/sqrt_keypoint_vio.cpp`

Need. §3.4.2. In `GetLocalMapPoses`, lines 3361 to 3365, the comment and the restriction of the carry to the NFR mapper, become the following.

```cpp
    // Both mappers follow the estimator's corrections, so their poses are
    // carried to the latest epoch.
    const bool carry = this->mGsCorrectionLog != nullptr;
```

Rationale. After F13 both mappers live in the window's world at the epoch they publish. Backwards compatibility. The NFR mapper's poses were carried before and are carried now. Without a correction log, as in every configuration with `vio_gs_enable` false, `carry` is false as before. The carry of `LocalMapGaps`, which compares the shared keyframes through the scale of the block, is unchanged, since it reads the carried poses of this function.

### 4.5 The mappers

#### Change F8. The NFR mapper's step bound, `src/vi_estimator/nfr_mapper.cpp`

Need. §3.6. In the Levenberg-Marquardt branch of `NfrMapper::optimize`, line 327, `if (!inc.allFinite()) {`, becomes the following.

```cpp
                // A step longer than the bound is rejected as a failed one,
                // a trust region on the map's motion in one solve.
                const bool tooLong = config.mapper_max_step > 0 &&
                                     inc.array().abs().maxCoeff() >
                                         config.mapper_max_step;
                if (!inc.allFinite() || tooLong) {
```

Backwards compatibility. The default 0 leaves `NfrMapper::optimize` unchanged for the offline mappers `src/mapper.cpp` and `src/mapper_sim.cpp` and every configuration but SITL.

#### Change F9. The thread arena and the matching neighbours, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`

Need. §3.5.1 and §3.5.3. `MapperBase::mpLocalMatchNeighbours` is the constant 5 (`mapper_base.h:129`), and TBB spreads the mapper's loops over every core.

In `mapper_base.h`, after line 148, `std::thread mpLocalMappingThread;`.

```cpp
    int mpMaxThreads = 0;
```

In `mapper_base.cpp`, after line 6, `#include <tbb/parallel_for.h>`.

```cpp
#include <tbb/task_arena.h>
```

In the constructor, after line 31, `mpScaleSettleCount = config.local_mapper_scale_settle_count;`.

```cpp
    mpMaxThreads = config.local_mapper_max_threads;
    mpLocalMatchNeighbours = size_t(config.local_mapper_match_neighbours);
```

In `MapperBase::Initialise`, line 225, `mpLocalMappingThread = std::thread(&MapperBase<Scalar_>::MapLocally, this);`, becomes the following.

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

Backwards compatibility. With `local_mapper_max_threads` 0 the thread runs `MapLocally` as before, and the default of `local_mapper_match_neighbours` is the member's current value. Pinning the thread to a core is left to the deployment.

#### Change F10. The span bound, `src/vi_estimator/mapper_base.cpp`

Need. §3.5.2. In `MapperBase::SelectKeyframesToCull`, after line 1010, the blank line that follows the capacity loop and precedes the observer count histogram.

```cpp
    // Criterion 3, time span. The oldest keyframes leave the map while it
    // spans more than local_mapper_max_span_s.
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

The culled keyframes go through `CullRedundantKeyframes` like any other, so their landmarks are rehosted and archived (F11), their database entries removed and `RemoveKeyframeState` called, and `capacity_rule` of `map_cull_select.csv` is set when the span culls. Backwards compatibility. With 0 the selection is unchanged for both mappers. `NfrMapper` (`src/mapper.cpp`, `src/mapper_sim.cpp`) never starts the thread nor culls, so neither F9 nor F10 reaches it.

#### Change F11. The map levels, the global map and their logs, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `include/basalt/vi_estimator/local_mapper.h`, `src/vi_estimator/local_mapper.cpp`, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`, `include/basalt/visualisation/utils.h`

Need. §3.7.

In `mapper_base.h`, after line 6, `#include <functional>`, the line `#include <map>`, after line 7, `#include <memory>`, the line `#include <mutex>`, and after line 11, `#include "basalt/hash_bow/hash_bow.h"`, the line `#include "basalt/imu/preintegration.h"`. After line 21, the blank line that follows `namespace basalt {`.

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

After line 92, `virtual bool PublishesPoses() const { return true; }`.

```cpp
    // Keyframes the next optimisation frees, every keyframe by default.
    virtual std::set<int64_t> ActiveKeyframeSet() const;
    // A copy of the global map, safe to call from any thread.
    GlobalMap GlobalMapSnapshot() const;
```

After line 150, `protected:`.

```cpp
    // Writes a keyframe that leaves the local map, with the landmarks it
    // hosts, to the global map.
    void ArchiveKeyframe(int64_t t_ns);
    // Adds the mapper's own factors of a keyframe that leaves the map.
    virtual void ArchiveFactors(int64_t /*t_ns*/,
                                GlobalMap& /*global*/) const {}
    GlobalMap mpGlobalMap;
    mutable std::mutex mpMtxGlobalMap;

```

In `mapper_base.cpp`, `MapperBase::MapLocally`, after line 409, `OptimiseMap(optimize1Seconds, filterOutliersSeconds, optimize2Seconds);`, every keyframe is logged with its level and the counts of the levels.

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

In `MapperBase::CullRedundantKeyframes`, after line 1236, the closing brace of the early return, and before line 1237, `// ─── Step 1 — rehost landmarks hosted by culled KF`.

```cpp
    // The global map takes each culled keyframe with the landmarks it hosts
    // before they are rehosted.
    for (const int64_t culled : keyframesToCull) ArchiveKeyframe(culled);

```

Before line 1336, `template class MapperBase<double>;`.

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

`LocalMapper` adds its relative pose and roll pitch factors that involve the culled keyframe, which `RemoveKeyframeState` erases next. In `local_mapper.h`, after line 33, the declaration of `ApplyGravityScaleCorrection`.

```cpp
    void ArchiveFactors(int64_t t_ns, GlobalMap& global) const override;
```

In `local_mapper.cpp`, before line 239, `}  // namespace basalt`.

```cpp
void LocalMapper::ArchiveFactors(int64_t t_ns, GlobalMap& global) const {
    for (const RelPoseFactor& f : rel_pose_factors)
        if (f.t_i_ns == t_ns || f.t_j_ns == t_ns)
            global.mvRelPoseFactors.push_back(f);
    for (const RollPitchFactor& f : roll_pitch_factors)
        if (f.t_ns == t_ns) global.mvRollPitchFactors.push_back(f);
}

```

A relative pose factor between two keyframes that both leave is archived twice, once with each, which a later consumer removes by its pair of timestamps. `LocalMapperVI` adds the inertial factor that starts at the culled keyframe (F13).

In `logger.h`, after line 4, the blank line that follows `#include <basalt/utils/time_utils.hpp>`, for the pose argument.

```cpp
#include <sophus/se3.hpp>

```

Lines 434 to 436, the declarations of `AddMapViScale` and `PrintMapViScale`, become the declarations of the two records.

```cpp
    void AddMapKfPose(int64_t tNs, int64_t kfTNs, const Sophus::SE3d& T,
                      int64_t epoch, int level);
    void AddMapLevels(int64_t tNs, int activeKfs, int constantKfs,
                      int globalKfs, int activeLms, int constantLms);
```

In `logger.cpp`, lines 615 to 617, the registration of `map_vi_scale`, become the registrations of the two records.

```cpp
    Register("map_kf_pose", "[Local Mapper][kf-pose]",
             {{"t_ns", "ns"}, {"kf_t_ns", "ns"}, {"p_0", "f"}, {"p_1", "f"},
              {"p_2", "f"}, {"q_0", "f"}, {"q_1", "f"}, {"q_2", "f"},
              {"q_3", "f"}, {"epoch", "count"}, {"level", "count"}});

    Register("map_levels", "[Local Mapper][levels]",
             {{"t_ns", "ns"}, {"active_kfs", "count"}, {"constant_kfs", "count"},
              {"global_kfs", "count"}, {"active_lms", "count"},
              {"constant_lms", "count"}});
```

Lines 1649 to 1661, `Logger::AddMapViScale` and `Logger::PrintMapViScale`, become the two writers.

```cpp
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
```

In `include/basalt/visualisation/utils.h`, the level constants are declared beside the colours of F12, so that the logger's callers and the visualiser share them (the end of the snippet of F12).

Rationale. The archive runs before the rehost loop, so a landmark is written with the pose of the host it had while that host was in the map. The global map is a member of `MapperBase` behind its own mutex, so a future loop closure on another thread reads it through `GlobalMapSnapshot`. `map_vi_scale` is removed with `RescaleMap`, its only writer (F13). Backwards compatibility. Culling, optimisation and the contents of the local map are unchanged. The global map costs a few tens of megabytes per 10 minutes of flight (§3.7). `ActiveKeyframeSet` returns every keyframe for the NFR mapper, so its levels log every keyframe as active.

#### Change F12. The visualisation of the levels, `include/basalt/visualisation/utils.h`, `src/vi_estimator/mapper_base.cpp`, `src/visualisation/visualiser.cpp`

Need. §3.7. The visualiser draws every local map keyframe and point in one colour (`visualiser.cpp:333` to `345`).

In `utils.h`, after line 25, the blank line that follows `std::vector<int> point_ids;`.

```cpp
    // The same keyframes and landmarks split by level, and the global map.
    Eigen::aligned_vector<Sophus::SE3d> active_keyframes, constant_keyframes,
        global_keyframes;
    Eigen::aligned_vector<Eigen::Vector3d> active_points, constant_points,
        global_points;

```

Lines 45 and 46, `local_map_point_color` and `local_map_kf_color`, are replaced by the six colours of the levels and the level constants of F11.

```cpp
const uint8_t map_active_kf_color[3]{255, 0, 0};         // red
const uint8_t map_active_point_color[3]{255, 40, 40};    // red
const uint8_t map_constant_kf_color[3]{180, 0, 0};       // dark red
const uint8_t map_constant_point_color[3]{200, 20, 20};  // dark red
const uint8_t map_global_kf_color[3]{0, 180, 0};         // green
const uint8_t map_global_point_color[3]{0, 160, 0};      // green

// Level of a map keyframe in the logs, the keyframes the local map's
// optimisation frees, those it holds fixed, and those that left it.
enum MapLevel : int { kMapGlobal = 0, kMapConstant = 1, kMapActive = 2 };
```

In `MapperBase::MapLocally`, after line 423, `vis_data->keyframes.emplace_back(KeyframePose(t));`, in the block that runs only when `out_vis_queue` is set.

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

In `SlamVisualiser::DrawScene`, lines 333 to 345, section 4, become the following.

```cpp
    // ── 4. Map levels: global green, constant and active red ──────────
    if (lm) {
        auto drawKfs = [&](const Eigen::aligned_vector<Sophus::SE3d>& vKfs,
                           const uint8_t* color) {
            for (const auto& kf : vKfs)
                for (size_t i = 0; i < mpCalib.T_i_c.size(); i++)
                    render_camera((kf * mpCalib.T_i_c[i]).matrix(), 2.0f,
                                  color, 0.1f);
        };
        if (*mpShowLocalMapPoints) {
            glPointSize(2);
            glColor3ubv(map_global_point_color);
            pangolin::glDrawPoints(lm->global_points);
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

Rationale. The levels are drawn from the global level to the active one, all points at the size of 2 that the local map used, so the active level stays on top. Backwards compatibility. `keyframes` and `points` keep their contents, so the statistics panel (`visualiser.cpp:501` to `503`) is unchanged, and a run without the GUI assembles no snapshot. `local_map_point_color` and `local_map_kf_color` have no other reader.

#### Change F13. `LocalMapperVI` as ORB-SLAM3's local inertial BA, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`, `include/basalt/vi_estimator/mapper_base.h`

Need. §3.5.4 to §3.5.8. The working tree's visual inertial mapper keeps its own world, rescales it in closed form, adds a velocity prior and optimises every keyframe twice per cycle, which the ablations rejected. Its replacement follows the window's corrections, blends its scale, solves the active window by the local inertial BA with the landmark budget and the abort, and spaces its keyframes from the release.

The header is replaced by the following, its full content. Against the working tree it adds `<set>`, the overrides of `ApplyGravityScaleCorrection`, `ActiveKeyframeSet` and `ArchiveFactors`, the members `mvpVioPose`, `mpPrevEpoch`, `mpStableCycles` and the three constants, and the methods `ActiveCount`, `ScaleGap` and `LocalInertialBa`, and removes `PublishesPoses`, `mpLambdaInitial`, `mpScaleVarMax`, `mpScaleInitialised`, `mpScaleMinSigmas`, `mpScaleStepMax`, `mpVelPriorStd`, `mvpVioVel`, `VelPriorCost`, `RescaleMap` and `Optimise`.

```cpp
#pragma once

#include <basalt/imu/preintegration.h>
#include <basalt/vi_estimator/mapper_base.h>
#include <basalt/vi_estimator/sqrt_ba_base.h>

#include <map>
#include <memory>
#include <set>
#include <vector>

namespace basalt {

// Local mapper whose keyframes hold pose, velocity and biases, joined in time
// order by inertial factors integrated from the samples of each interval, and
// optimised by ORB-SLAM3's local inertial bundle adjustment over its newest
// keyframes. The map follows the estimator's gravity and scale corrections.
class LocalMapperVI : public SqrtBundleAdjustmentBase<double>,
                      public MapperBase<double> {
public:
    using Scalar = double;
    using Ptr = std::shared_ptr<LocalMapperVI>;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;

    LocalMapperVI(const Calibration<double>& calib, const VioConfig& config,
                  const Logger::Ptr& logger = nullptr);
    ~LocalMapperVI() override;

    BundleAdjustmentBase<double>& Ba() override { return *this; }
    const BundleAdjustmentBase<double>& Ba() const override { return *this; }

    bool AcceptKeyframe(const Keyframe& kf) override;
    void AddKeyframeState(
        const Keyframe& kf,
        const GravityScaleCorrectionLog::Entry* carry) override;
    bool IsCullable(int64_t t_ns,
                    const std::set<int64_t>& alive) const override;
    void RemoveKeyframeState(int64_t t_ns) override;
    void OptimiseMap(double& optimise1Seconds, double& filterOutliersSeconds,
                     double& optimise2Seconds) override;
    void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& correction) override;
    std::set<int64_t> ActiveKeyframeSet() const override;

    // Inertial factors keyed by the timestamp of their first keyframe.
    Eigen::aligned_map<int64_t, IntegratedImuMeasurement<double>> mImuMeas;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    // Samples of the interval ending at a keyframe, the keyframe it starts
    // at, and the gyroscope bias it was integrated with.
    struct Interval {
        int64_t mStartTNs;
        std::vector<ImuData<double>> mvSamples;
        Vec3 mBgLin;
    };
    // Keyed by the keyframe that ends the interval.
    std::map<int64_t, Interval> mpIntervals;

    // Samples of the keyframes skipped since the last accepted one, in
    // order, and the timestamp of the last keyframe seen, accepted or not.
    std::vector<ImuData<double>> mvpPendingSamples;
    int64_t mpLastSeenTNs = -1;
    bool mpPendingBroken = false;

    Vec3 mpG;
    Vec3 mpGyroBiasSqrtWeight, mpAccelBiasSqrtWeight;
    Vec3 mpAccelCov, mpGyroCov;
    double mpMaxImuSpanS;
    double mpKfMinIntervalS;
    double mpReintegrateBgThresh;
    double mpLambdaMin, mpLambdaMax;
    // The estimator's pose of the newest keyframe held and of every keyframe
    // held, kept in the estimator's current world.
    Sophus::SE3d mpLatestVioPose;
    Eigen::aligned_map<int64_t, Sophus::SE3d> mvpVioPose;
    // Epoch of the previous cycle and the cycles since it last changed.
    int64_t mpPrevEpoch = -1;
    int mpStableCycles = 0;
    // Tracked landmarks of the newest keyframe above which the adjustment
    // starts with ORB-SLAM3's small damping, the step below which it ends,
    // and the factor on the noise of the inertial link into the window.
    static constexpr int kLargeTracked = 75;
    static constexpr double kConvergeStep = 1e-3;
    static constexpr double kPrevLinkScale = 100.0;

    AbsOrderMap StateOrder() const;
    // Number of newest keyframes the inertial adjustment frees.
    int ActiveCount() const;
    // Log of the map's summed displacement between consecutive keyframes over
    // the estimator's, zero below 5 cm of estimator displacement.
    double ScaleGap() const;
    // ORB-SLAM3's local inertial bundle adjustment over the active keyframes.
    void LocalInertialBa();

    // Integrates the interval ending at endTNs at its first keyframe's
    // current biases into mImuMeas.
    void Integrate(int64_t endTNs);
    // Integrates again every interval whose first keyframe's gyroscope bias
    // moved beyond the threshold, and returns how many.
    int ReintegrateStale();
    void ArchiveFactors(int64_t t_ns, GlobalMap& global) const override;
};

}  // namespace basalt
```

The source is replaced by the following, its full content. `AcceptKeyframe` loses the condition `mpScaleSettled` of its spacing test (working tree line 54). `AddKeyframeState` takes the carry it ignored (lines 66 to 115), keeps the window's pose of every keyframe, and no longer replaces the seed by the map's inertial prediction (lines 107 to 114). `RemoveKeyframeState` erases `mvpVioPose` in place of `mvpVioVel` (line 127). `IsCullable`, `Integrate`, `ReintegrateStale` and `StateOrder` are unchanged. `OptimiseMap` (lines 187 to 211) runs the local inertial BA once and filters outliers. `Optimise`, `VelPriorCost`, `RescaleMap` and `PublishesPoses` (lines 213 to 348 and 361 to 422) are removed, and `ActiveCount`, `ActiveKeyframeSet`, `ScaleGap`, `ApplyGravityScaleCorrection`, `ArchiveFactors` and `LocalInertialBa` are added.

```cpp
#include "basalt/vi_estimator/local_mapper_vi.h"

#include <basalt/hash_bow/hash_bow.h>
#include <basalt/linearization/linearization_base.hpp>
#include <basalt/vi_estimator/sc_ba_base.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <unordered_set>

namespace basalt {

LocalMapperVI::LocalMapperVI(const Calibration<double>& calib,
                             const VioConfig& config,
                             const Logger::Ptr& logger)
    : MapperBase<double>(config, logger) {
    this->calib = calib;
    obs_std_dev = config.mapper_obs_std_dev;
    huber_thresh = config.mapper_obs_huber_thresh;
    hash_bow_database =
        std::make_shared<HashBowStl<256>>(config.mapper_bow_num_bits);
    lmdb.EnableCovisibilityTracking(true);

    mpG = constants::g;
    mpGyroBiasSqrtWeight = calib.gyro_bias_std.array().inverse();
    mpAccelBiasSqrtWeight = calib.accel_bias_std.array().inverse();
    mpAccelCov = calib.dicrete_time_accel_noise_std().array().square();
    mpGyroCov = calib.dicrete_time_gyro_noise_std().array().square();
    mpMaxImuSpanS = config.local_mapper_vi_max_imu_span_s;
    mpKfMinIntervalS = config.local_mapper_vi_kf_min_interval_s;
    mpReintegrateBgThresh = config.local_mapper_vi_reintegrate_bg_thresh;
    mpLambdaMin = config.vio_lm_lambda_min;
    mpLambdaMax = config.vio_lm_lambda_max;
}

LocalMapperVI::~LocalMapperVI() { Stop(); }

bool LocalMapperVI::AcceptKeyframe(const Keyframe& kf) {
    // A keyframe whose predecessor is not the last one seen leaves a gap in
    // the inertial stream, so the samples held so far cannot be joined to it.
    if (mpLastSeenTNs >= 0 && kf.mPrevKfTNs != mpLastSeenTNs)
        mpPendingBroken = true;
    mpLastSeenTNs = kf.timestamp;

    const int64_t latest =
        frame_states.empty() ? -1 : frame_states.rbegin()->first;
    if (latest >= 0 && mpKfMinIntervalS > 0 &&
        double(kf.timestamp - latest) * 1e-9 < mpKfMinIntervalS) {
        // Skipped for spacing. Its samples belong to the interval that ends
        // at the next accepted keyframe, so they are held, not dropped.
        mvpPendingSamples.insert(mvpPendingSamples.end(),
                                 kf.mvImuSamples.begin(),
                                 kf.mvImuSamples.end());
        return false;
    }
    return true;
}

void LocalMapperVI::AddKeyframeState(
    const Keyframe& kf, const GravityScaleCorrectionLog::Entry* carry) {
    const int64_t t_ns = kf.timestamp;
    const int64_t latest =
        frame_states.empty() ? -1 : frame_states.rbegin()->first;

    // The keyframe is brought to the map's epoch. The first keyframe takes
    // the estimator's pose and a later one the estimator's motion since the
    // newest keyframe held, so the map's scale is the estimator's.
    Sophus::SE3d T_vio = kf.pose.getPose();
    Vec3 vel_w_i = kf.mState.vel_w_i;
    if (carry) {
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
    mvpVioPose[t_ns] = T_vio;
    frame_states[t_ns] = PoseVelBiasStateWithLin<double>(
        t_ns, T_w_i, vel_w_i, kf.mState.bias_gyro, kf.mState.bias_accel,
        false);

    // The interval of this keyframe is the samples held for the keyframes
    // skipped since the last accepted one followed by its own.
    std::vector<ImuData<double>> vSamples;
    vSamples.swap(mvpPendingSamples);
    const bool broken = mpPendingBroken;
    mpPendingBroken = false;
    vSamples.insert(vSamples.end(), kf.mvImuSamples.begin(),
                    kf.mvImuSamples.end());

    // An inertial factor needs the newest held keyframe as predecessor and
    // the samples of the whole interval, else a new chain starts here.
    if (broken || latest < 0 || vSamples.empty() ||
        vSamples.front().t_ns <= latest || vSamples.back().t_ns != t_ns)
        return;

    Interval& interval = mpIntervals[t_ns];
    interval.mStartTNs = latest;
    interval.mvSamples = std::move(vSamples);
    Integrate(t_ns);
}

bool LocalMapperVI::IsCullable(int64_t t_ns,
                               const std::set<int64_t>& alive) const {
    const auto itNext = alive.upper_bound(t_ns);
    const auto itThis = alive.find(t_ns);
    if (itThis == alive.begin() || itNext == alive.end()) return true;
    const int64_t prev = *std::prev(itThis);
    return double(*itNext - prev) * 1e-9 <= mpMaxImuSpanS;
}

void LocalMapperVI::RemoveKeyframeState(int64_t t_ns) {
    mvpVioPose.erase(t_ns);
    const auto itIn = mpIntervals.find(t_ns);
    const auto itOut =
        std::find_if(mpIntervals.begin(), mpIntervals.end(),
                     [t_ns](const auto& kv) {
                         return kv.second.mStartTNs == t_ns;
                     });
    mImuMeas.erase(t_ns);

    if (itIn != mpIntervals.end() && itOut != mpIntervals.end()) {
        // The two intervals are merged, after ORB-SLAM3's MergePrevious.
        Interval& out = itOut->second;
        std::vector<ImuData<double>> vMerged = itIn->second.mvSamples;
        vMerged.insert(vMerged.end(), out.mvSamples.begin(),
                       out.mvSamples.end());
        out.mStartTNs = itIn->second.mStartTNs;
        out.mvSamples = std::move(vMerged);
        const int64_t endTNs = itOut->first;
        mpIntervals.erase(itIn);
        frame_states.erase(t_ns);
        Integrate(endTNs);
        return;
    }

    if (itIn != mpIntervals.end()) {
        mImuMeas.erase(itIn->second.mStartTNs);
        mpIntervals.erase(itIn);
    }
    if (itOut != mpIntervals.end()) mpIntervals.erase(itOut);
    frame_states.erase(t_ns);
}

void LocalMapperVI::Integrate(int64_t endTNs) {
    Interval& interval = mpIntervals.at(endTNs);
    const PoseVelBiasState<double>& start =
        frame_states.at(interval.mStartTNs).getState();

    IntegratedImuMeasurement<double> meas(interval.mStartTNs, start.bias_gyro,
                                          start.bias_accel);
    for (const ImuData<double>& sample : interval.mvSamples)
        meas.integrate(sample, mpAccelCov, mpGyroCov);

    interval.mBgLin = start.bias_gyro;
    mImuMeas.erase(interval.mStartTNs);
    mImuMeas.emplace(interval.mStartTNs, meas);
}

int LocalMapperVI::ReintegrateStale() {
    int numReintegrated = 0;
    for (const auto& [endTNs, interval] : mpIntervals) {
        const Vec3& bg =
            frame_states.at(interval.mStartTNs).getState().bias_gyro;
        if ((bg - interval.mBgLin).norm() > mpReintegrateBgThresh) {
            Integrate(endTNs);
            ++numReintegrated;
        }
    }
    return numReintegrated;
}

void LocalMapperVI::OptimiseMap(double& optimise1Seconds,
                                double& filterOutliersSeconds,
                                double& optimise2Seconds) {
    mpStableCycles = mpMapGsEpoch == mpPrevEpoch ? mpStableCycles + 1 : 0;
    mpPrevEpoch = mpMapGsEpoch;

    auto tStep = std::chrono::high_resolution_clock::now();
    ReintegrateStale();
    LocalInertialBa();
    auto tEnd = std::chrono::high_resolution_clock::now();
    optimise1Seconds = std::chrono::duration<double>(tEnd - tStep).count();

    tStep = std::chrono::high_resolution_clock::now();
    const size_t nLmBeforeFilter = lmdb.numLandmarks();
    filterOutliers(mpFilterOutlierThreshold, mpFilterMinObs);
    mpLogger->AddMapFilter(LatestKeyframeTNs(), int(nLmBeforeFilter),
                           int(lmdb.numLandmarks()), mpFilterMinObs,
                           mpFilterOutlierThreshold);
    tEnd = std::chrono::high_resolution_clock::now();
    filterOutliersSeconds = std::chrono::duration<double>(tEnd - tStep).count();
    optimise2Seconds = 0;
}

AbsOrderMap LocalMapperVI::StateOrder() const {
    AbsOrderMap aom;
    for (const auto& kv : frame_states) {
        aom.abs_order_map[kv.first] =
            std::make_pair(int(aom.total_size), POSE_VEL_BIAS_SIZE);
        aom.total_size += POSE_VEL_BIAS_SIZE;
        aom.items++;
    }
    return aom;
}

int LocalMapperVI::ActiveCount() const {
    const int n = int(frame_states.size());
    if (n == 0) return 0;
    const int64_t tNewest = frame_states.rbegin()->first;
    const int64_t horizon = int64_t(config.local_mapper_vi_active_s * 1e9);
    int k = 0;
    for (auto it = frame_states.rbegin();
         it != frame_states.rend() && tNewest - it->first <= horizon; ++it)
        ++k;
    return std::min(k, n - 1);
}

std::set<int64_t> LocalMapperVI::ActiveKeyframeSet() const {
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

// The map takes the correction's rotation in full and moves its log scale to
// the weighted mean of its own and the estimator's corrected one. The
// estimator's poses kept by the map take the whole correction.
void LocalMapperVI::ApplyGravityScaleCorrection(
    const GravityScaleCorrectionLog::Entry& correction) {
    GravityScaleCorrectionLog::Entry c = correction;
    c.mScale = std::exp(config.local_mapper_vi_scale_fuse_w *
                        (std::log(correction.mScale) - ScaleGap()));
    for (auto& [t_ns, T] : mvpVioPose) T = correction.Apply(T);
    mpLatestVioPose = correction.Apply(mpLatestVioPose);
    for (auto& [t_ns, state] : frame_states) {
        PoseVelBiasState<double> x = state.getState();
        x.T_w_i = c.Apply(x.T_w_i);
        x.vel_w_i = c.mScale * (c.mQ * x.vel_w_i);
        state = PoseVelBiasStateWithLin<double>(
            t_ns, x.T_w_i, x.vel_w_i, x.bias_gyro, x.bias_accel, false);
    }
    for (const auto& kv : lmdb.getLandmarks())
        lmdb.getLandmark(kv.first).inv_dist /= c.mScale;
}

void LocalMapperVI::ArchiveFactors(int64_t t_ns, GlobalMap& global) const {
    const auto it = mImuMeas.find(t_ns);
    if (it != mImuMeas.end()) global.mvImuMeas.emplace(t_ns, it->second);
}

// ORB-SLAM3's LocalInertialBA. The active keyframes are optimised with the
// landmarks they observe or host, at most local_mapper_vi_max_landmarks of
// them, those with the most observations. Every other keyframe is fixed, the
// previous one in pose only until the correction log has been quiet for three
// cycles, and its inertial factor into the window enters with a hundredth of
// its information. The adjustment stops after an iteration once a keyframe
// waits in the queue.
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
    const int nd = ActiveCount();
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
        const Vec3 a = kPrevLinkScale * mpAccelCov;
        const Vec3 g = kPrevLinkScale * mpGyroCov;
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
    for (; iterations < mpOptIterations && !terminated; iterations++) {
        if (iterations > 0 && mpKFInputQueue && !mpKFInputQueue->empty()) {
            aborted = true;
            break;
        }
        lqr->performQR();
        MatX H;
        VecX b;
        lqr->get_dense_H_b(H, b);
        // Only the free columns are solved, the fixed ones keep a zero step.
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
            terminated = fDiff < 1e-6 ||
                         inc.array().abs().maxCoeff() < kConvergeStep;
        } else {
            restore();
            err = lqr->linearizeProblem();
            ++rejected;
            lambda *= lambdaVee;
            lambdaVee *= 2;
            terminated = lambda > mpLambdaMax;
        }
    }
    mpLogger->AddMapViOpt(LatestKeyframeTNs(), iterations, rejected,
                          errorBefore, err, lambda, tracked, nd,
                          int(frame_states.size()), int(ild.imu_meas.size()),
                          int(local.size()), aborted, mature);
}

}  // namespace basalt
```

The log of the adjustment is redefined, since its columns named the working tree's two passes. In `logger.h`, lines 426 to 429, the declaration of `AddMapViOpt`, become the following.

```cpp
    void AddMapViOpt(int64_t tNs, int iterations, int rejected,
                     double errorBefore, double errorAfter, double lambda,
                     int tracked, int activeKfs, int keyframes, int imuFactors,
                     int landmarks, bool aborted, bool mature);
```

In `logger.cpp`, lines 603 to 609, the registration of `map_vi_opt`, become the following.

```cpp
    Register("map_vi_opt", "[Local Mapper][vi-opt]",
             {{"t_ns", "ns"}, {"iterations", "count"}, {"rejected", "count"},
              {"error_before", "f"}, {"error_after", "f"}, {"lambda", "f"},
              {"tracked", "count"}, {"active_kfs", "count"},
              {"keyframes", "count"}, {"imu_factors", "count"},
              {"landmarks", "count"}, {"aborted", "count"},
              {"mature", "count"}});
```

Lines 1607 to 1630, `Logger::AddMapViOpt`, become the following.

```cpp
void Logger::AddMapViOpt(int64_t tNs, int iterations, int rejected,
                         double errorBefore, double errorAfter, double lambda,
                         int tracked, int activeKfs, int keyframes,
                         int imuFactors, int landmarks, bool aborted,
                         bool mature) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("map_vi_opt");
    s.add_int("t_ns", tNs);
    s.add("iterations", double(iterations));
    s.add("rejected", double(rejected));
    s.add("error_before", errorBefore);
    s.add("error_after", errorAfter);
    s.add("lambda", lambda);
    s.add("tracked", double(tracked));
    s.add("active_kfs", double(activeKfs));
    s.add("keyframes", double(keyframes));
    s.add("imu_factors", double(imuFactors));
    s.add("landmarks", double(landmarks));
    s.add("aborted", aborted ? 1.0 : 0.0);
    s.add("mature", mature ? 1.0 : 0.0);
    s.CommitRow();
}
```

In `mapper_base.h`, lines 155 and 156, the comment of `mpScaleSettled`, become the following, since the spacing no longer waits for the settled scale.

```cpp
    // Whether the estimator's scale has settled, after which keyframes are
    // culled for redundancy.
```

Rationale. The code is the scratch code that ran `E10_W05_SP`, `LocalInertialBa` with `local_mapper_vi_liba_outer` 0, the active window of `local_mapper_vi_active_s`, the follow and the blend of `ApplyGravityScaleCorrection`, and the spacing of `local_mapper_vi_space_before_fold`, with the branches of every rejected key removed and the scratch logs and dilation dropped. Three details are kept exactly as measured. The previous keyframe is fixed in pose only until the correction log has been quiet for three cycles (`mature`), since the window's corrections still move the map's world, and in full afterwards. The damping starts at $10^{-2}$ when the newest keyframe tracks more than 75 landmarks, ORB-SLAM3's large window flag. The weak link integrates the interval into the window with a hundred times the noise covariance. The mapper always publishes its poses, since it lives in the window's world from its first keyframe, so `PublishesPoses` falls back to `MapperBase`'s true, and the window's gate decides when they are used. `map_vi_opt.csv` rows carry the iterations, rejected steps, the cost before and after, the final damping, the tracked landmarks of the newest keyframe, the active keyframes, the map's keyframes, the inertial factors and landmarks linearised, whether the adjustment was abandoned and whether the previous keyframe was fixed in full. `/ws/scratch/vislam_rt/tools/metrics.py` counts only the record's rows. Backwards compatibility. `LocalMapperVI` exists only in the working tree and is selected by SITL alone after F14, so no configuration of `master` reaches it. Its interface to `Controller::initialize` (the constructor and `MapperBase`) is unchanged.

#### Change F16. The marginalisation of culled keyframes, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

Need. The previous keyframe of the local inertial BA was fixed at the mapper's own estimate behind ORB-SLAM3's weak link, so the map passed nothing of its history to its adjustment but one pose, and over a cruise without excitation the adjustment re-estimated the scale from 3 s that hold no information about it (§3.5.9). The culled keyframe is marginalised into a prior on its successor instead.

The header gains the file scope aliases and the two free functions of the mathematics of §3.5.9 and §3.5.10 in the namespace `basalt::lmvi`, `boxMinus` and `gaugeAlignment`, the latter fitting the yaw to the keyframes' orientations, before the class (`include/basalt/vi_estimator/local_mapper_vi.h:12`), so that both can be unit tested without a mapper.

```cpp
namespace lmvi {
using Vec3 = Eigen::Vector3d;
using Vec15 = Eigen::Matrix<double, 15, 1>;
using Mat15 = Eigen::Matrix<double, 15, 15>;

// The increment that carries x0 to x, the inverse of
// PoseVelBiasState::applyInc.
inline Vec15 boxMinus(const PoseVelBiasState<double>& x,
                      const PoseVelBiasState<double>& x0) {
    Vec15 d;
    d.head<3>() = x.T_w_i.translation() - x0.T_w_i.translation();
    d.segment<3>(3) = (x.T_w_i.so3() * x0.T_w_i.so3().inverse()).log();
    d.segment<3>(6) = x.vel_w_i - x0.vel_w_i;
    d.segment<3>(9) = x.bias_gyro - x0.bias_gyro;
    d.segment<3>(12) = x.bias_accel - x0.bias_accel;
    return d;
}

// The rotation about gravity Rz and the centroids ca and cb of the positions
// with which p -> Rz (p - ca) + cb best carries the poses a onto the poses b.
// The yaw is fitted to the orientations, which stay defined however close
// together the positions are.
inline Sophus::SO3d gaugeAlignment(const Eigen::aligned_vector<Sophus::SE3d>& a,
                                   const Eigen::aligned_vector<Sophus::SE3d>& b,
                                   Vec3& ca, Vec3& cb) {
    ca = Vec3::Zero();
    cb = Vec3::Zero();
    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    for (size_t k = 0; k < a.size(); ++k) {
        ca += a[k].translation();
        cb += b[k].translation();
        M += b[k].so3().matrix() * a[k].so3().matrix().transpose();
    }
    ca /= double(a.size());
    cb /= double(b.size());
    return Sophus::SO3d::rotZ(
        std::atan2(M(1, 0) - M(0, 1), M(0, 0) + M(1, 1)));
}
}  // namespace lmvi
```

The class gains the prior and its methods in its private section, after `mpStableCycles` (`include/basalt/vi_estimator/local_mapper_vi.h:82`), and the step of the forward differences beside its constants (`:88`).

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

    // Whitened inertial residual between a and b with the bias random walk.
    VecX ImuResidual(const IntegratedImuMeasurement<double>& m,
                     const PoseVelBiasState<double>& a,
                     const PoseVelBiasState<double>& b) const;
    // Marginalises the oldest keyframe, about to be culled, into a prior on
    // its successor.
    void MarginaliseOldest(int64_t t_ns);
```

```cpp
    static constexpr double kNumericStep = 1e-6;
```

`RemoveKeyframeState` (`src/vi_estimator/local_mapper_vi.cpp:118`) marginalises before it erases anything, so the culled keyframe's inertial factor is still held. `CullRedundantKeyframes` archives the keyframe to the global map before it calls `RemoveKeyframeState`, so the global map is unchanged.

```cpp
void LocalMapperVI::RemoveKeyframeState(int64_t t_ns) {
    MarginaliseOldest(t_ns);
    mvpVioPose.erase(t_ns);
```

The marginalisation, after `ReintegrateStale` in the same file. The Jacobian is taken by forward differences, 30 evaluations of a 30 row residual per culled keyframe, which is what the ablation measured.

```cpp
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
        r.head<15>() = U * lmvi::boxMinus(a, x0) + r0;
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
        return lmvi::Vec15(mpPrior.mU * lmvi::boxMinus(x, mpPrior.mX0) +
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

```cpp
            restore();
            err = lqr->linearizeProblem() + priorError();
```

Rationale. The prior passes the whole inertial chain of the culled keyframes in 15 columns, so the adjustment's size and cost are unchanged (busy p95 52 ms against 52 ms) and the map's scale is that of its history. The numeric Jacobian of the prior is $\mathbf{U}$ up to the rotation's left Jacobian, kept numeric as measured rather than approximated. Backwards compatibility. `LocalMapperVI` is selected only by the two visual inertial SITL profiles. The first cycles, before any keyframe is culled, behave as before, and the NFR mapper is untouched.

#### Change F17. The gauge aligned to the window, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

Need. The map seeds each keyframe from the window's relative motion onto its own newest keyframe and fixed its gauge on its own estimate, so its placement integrated every error of its adjustment, 17 m to 53 m by the end of the long flights (§3.5.10).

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
    Eigen::aligned_vector<Sophus::SE3d> vMap, vVio;
    for (const auto& [t_ns, state] : frame_states) {
        const auto itV = mvpVioPose.find(t_ns);
        if (itV == mvpVioPose.end()) continue;
        vMap.push_back(state.getState().T_w_i);
        vVio.push_back(itV->second);
    }
    if (vMap.size() < 2) return;
    Vec3 cMap, cVio;
    const Sophus::SO3d Rz = lmvi::gaugeAlignment(vMap, vVio, cMap, cVio);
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

Rationale. The move lies in the null space of the map's cost (§3.5.10), so it changes no residual, and it keeps the map's placement on the window's, which the global map, the visualiser and a future loop closure compare against, at the cost of one pass over the 11 keyframes of the map. Its yaw is fitted to the keyframes' orientations, which are defined in a vertical climb and a hover, where the positions of the map's keyframes share one horizontal point. Note, 2026-11-29. The yaw was first fitted to the horizontal positions by `lmvi::yawAlignment`, which turned the map about $z$ by up to 169.5° between cycles in those phases (§4.9 item 6), and `LocalMapperYawAlignmentTest` is replaced by `LocalMapperGaugeAlignmentTest`, which also covers keyframes at one horizontal point. Backwards compatibility. The relative pose rows of the window compare relative poses and are indifferent to the move. The global map takes the aligned pose of each keyframe at its archive.

The test of the two free functions joins `test/src/test_vio.cpp` after `MapAcceptanceTest`, with `#include <basalt/vi_estimator/local_mapper_vi.h>` among its includes.

```cpp
TEST(VioTestSuite, LocalMapperBoxMinusTest) {
  basalt::PoseVelBiasState<double> x0;
  x0.T_w_i = Sophus::SE3d(Sophus::SO3d::exp(Eigen::Vector3d(0.1, -0.2, 0.3)),
                          Eigen::Vector3d(1, 2, 3));
  x0.vel_w_i = Eigen::Vector3d(0.5, -0.5, 0.1);
  x0.bias_gyro = Eigen::Vector3d(1e-3, 2e-3, -1e-3);
  x0.bias_accel = Eigen::Vector3d(0.01, -0.02, 0.03);
  basalt::lmvi::Vec15 inc;
  inc << 0.3, -0.1, 0.2, 0.01, -0.02, 0.03, 0.1, 0.2, -0.3, 1e-4, -2e-4,
      3e-4, 1e-3, 2e-3, -3e-3;
  basalt::PoseVelBiasState<double> x = x0;
  x.applyInc(inc);
  EXPECT_TRUE(basalt::lmvi::boxMinus(x, x0).isApprox(inc, 1e-9));
  EXPECT_TRUE(basalt::lmvi::boxMinus(x0, x0).isZero(1e-12));
}

TEST(VioTestSuite, LocalMapperGaugeAlignmentTest) {
  const Sophus::SO3d Rz = Sophus::SO3d::rotZ(0.7);
  const Eigen::Vector3d t(5, -3, 2);
  // A spread trajectory and a vertical climb whose positions share one
  // horizontal point, where a fit to the positions has no defined yaw.
  for (const double spread : {1.0, 0.0}) {
    Eigen::aligned_vector<Sophus::SE3d> a, b;
    for (int k = 0; k < 6; ++k) {
      const Sophus::SE3d T(
          Sophus::SO3d::exp(Eigen::Vector3d(0.05 * k, -0.03 * k, 0.2 * k)),
          Eigen::Vector3d(spread * std::cos(k), spread * 2 * std::sin(0.5 * k),
                          0.5 * k));
      a.push_back(T);
      b.push_back(Sophus::SE3d(Rz, t) * T);
    }
    Eigen::Vector3d ca, cb;
    const Sophus::SO3d R = basalt::lmvi::gaugeAlignment(a, b, ca, cb);
    EXPECT_NEAR((R.inverse() * Rz).log().norm(), 0, 1e-9);
    for (size_t k = 0; k < a.size(); ++k)
      EXPECT_TRUE((R * (a[k].translation() - ca) + cb)
                      .isApprox(b[k].translation(), 1e-9));
  }
}
```

Backwards compatibility of the test. It adds two tests and changes none.

### 4.6 Configuration

#### Change F14. Configuration files, `data/*.json`, `data/iccv21/basalt_batch_config.toml`

Need. Missing keys are fatal, and the two architectures need their measured settings. The files are edited in place, a key added after the key named in its anchor so that the files keep the order of `serialize`.

Every one of the eight sources loses `vio_global_map_drift_all`, `local_mapper_vi_scale_min_sigmas`, `local_mapper_vi_scale_step_max` and `local_mapper_vi_vel_prior_std`, and gains the ten keys of F1, `vio_converge_step` after `vio_max_iterations`, `vio_global_map_drift_refit_m` and `vio_global_map_drift_reject_m` in place of `vio_global_map_drift_all`, `mapper_max_step` after `mapper_lm_lambda_max`, the three mapper keys after `local_mapper_filter_outlier_threshold`, and the three keys of `LocalMapperVI` in place of the removed three at the end.

| Key | EuRoC, TUM-VI, KITTI and the batch configuration (seven sources) | `sitl_config_vo.json` |
|---|---|---|
| `vio_converge_step` | 0.0001 | 0.001 |
| `vio_global_map_drift_refit_m` | 0.0 | 0.5 |
| `vio_global_map_drift_reject_m` | 0.0 | 5.0 |
| `mapper_max_step` | 0.0 | 10.0 |
| `local_mapper_max_threads` | 0 | 1 |
| `local_mapper_max_span_s` | 0.0 | 3.3 |
| `local_mapper_match_neighbours` | 5 | 10 |
| `local_mapper_vi_active_s` | 3.0 | 3.0 |
| `local_mapper_vi_max_landmarks` | 150 | 150 |
| `local_mapper_vi_scale_fuse_w` | 0.5 | 0.5 |
| `local_mapper_type` | VI to NFR | VI |
| `local_mapper_kf_max_interval_s` | 0.3 to 0.0 | 0.3 |

Values that change in `sitl_config_vo.json` beyond the new keys.

| Key | Working tree | Final | Reason |
|---|---|---|---|
| `vio_gs_dm_async` | true | false | §3.3.1 |
| `vio_gs_dm_coarse_converge_step` | 0.01 | 0.02 | §3.3.1 |
| `vio_gs_dm_coarse_converge_count` | 5 | 3 | §3.3.1 |
| `vio_min_triangulation_dist` | 0.05 | 0.2 | §3.3.1 |
| `mapper_obs_std_dev` | 0.25 | 1.0 | ORB-SLAM3's level 0 weight, §3.5.6 |
| `mapper_obs_huber_thresh` | 1.5 | 2.4477 | the same, $\sqrt{5.991}$ |
| `mapper_detection_num_points` | 1800 | 600 | §3.5.3 |
| `mapper_num_frames_to_match` | 100 | 0 | §3.5.3 |
| `local_mapper_max_local_map_size` | 30 | 80 | the span bounds the map, the capacity never fires |
| `local_mapper_opt_iterations` | 5 | 4 | §3.5.6 |

`vio_local_map_pos_std` 0.15, `vio_global_map_drift_pos_std` 0.15 and `local_mapper_vi_kf_min_interval_s` 0.3 keep their working tree values. Note, 2026-11-29. Change F18 sets the first two to 0 in the three SITL files.

Two new files are copies of the final `sitl_config_vo.json` that differ in the keys listed. `sitl_config_vo_pi4.json` is the Pi 4B profile of §3.8, `local_mapper_match_neighbours` 5, `local_mapper_vi_kf_min_interval_s` 0.5, `local_mapper_max_span_s` 4.5 and `local_mapper_vi_active_s` 4.0. `sitl_config_vo_nfr.json` is the NFR fallback, `local_mapper_type` NFR, `local_mapper_max_span_s` 3.0, `mapper_obs_std_dev` 0.25, `mapper_obs_huber_thresh` 1.5, `local_mapper_max_local_map_size` 30 and `local_mapper_opt_iterations` 5, the values of `E8_NFR_REL`. The Pi 5 and the Orin Nano Super use `sitl_config_vo.json`, whose values the fourth and sixth ablations measured at their slowdown, so the `sitl_config_vo_pi5.json` of the ablations' Change 20 is not created.

The edit was made by a script on the scratch copy, `/ws/scratch/vislam_rt/final/patches/p5_data.py`, which takes the repository root as its argument and can be run on the working tree as it is. Against `E10_W05_SP` and `E8_NFR_REL` the final SITL files differ only in keys the scratch tree had and the final tree turns into code or drops, and in the intended $\mathbf{T}_{mw}$ gate and step bound.

Rationale. Selecting the NFR mapper in every source but SITL restores `master`'s mapper on EuRoC, TUM-VI and KITTI, where the working tree had switched them to its visual inertial mapper untested, and `local_mapper_kf_max_interval_s` 0 restores `master`'s publication of window keyframes only, since a frame published for the interval has no recovered factor in the NFR map. Backwards compatibility. The seven sources then reproduce `master` except where the working tree's estimator machinery is inert at their values (the coarse limits at 6, 100 and 0, the convergence count 0, the rows and the transform off). The step tolerance $10^{-4}$, the bounds 0, the step bound 0, the thread count 0, the span 0 and the five neighbours reproduce the working tree's behaviour exactly.

#### Change F18. The rows and the output transform off, `data/sitl_config_vo.json`, `data/sitl_config_vo_pi4.json`, `data/sitl_config_vo_nfr.json`

Need. §3.4.5. The three SITL profiles turn the relative pose rows and the output transform off, lines 42 and 45 of each.

```json
        "config.vio_local_map_pos_std": 0.0,
        "config.vio_global_map_drift_pos_std": 0.0,
```

Rationale. With both 0, `GetLocalMapPoses` returns no row and `GetGlobalMapPairs` no pair, so the window's solve and its outputs are those of the window alone, which on the long flights published 5.29 m and 8.07 m against 14.16 m and 17.66 m with the transform and its gate (§3.4.5). The keys `vio_global_map_drift_refit_m` and `vio_global_map_drift_reject_m` keep their values and are inert. Backwards compatibility. No code changes. The EuRoC, TUM-VI, KITTI and batch sources already set both keys to 0, and the window still publishes its keyframes to the mapper and takes its poses, which it no longer uses.

### 4.7 Documentation

#### Change F15. Documentation, `doc/VIO.md`, `doc/LocalMapper.md`, `context/vio_config_json.md`, `context/README.md`, `plans/vio_abs_pose_fix.md`, `plans/local_mapper_vislam.md`, `plans/vislam_ablation.md`

Each edit is written in place with a dated note naming what the text said before (`/ws/skills/correcting-superseded-claims.md`), after the code is final, from the tree as built.

1. `doc/VIO.md` §3.2, the stopping test reads `vio_converge_step`. §3.2.9, the gate opens when the gravity and scale period ends, and the rows are refused while the mapper's poses are rejected. §3.2.10, the transform is fitted to all shared keyframes for any mapper while the gate of §3.4.4 allows it, the mapper's poses of both mappers are carried to the latest epoch, the keyframes published to the mapper carry the window's own poses and only the outputs carry $\mathbf{T}_{mw}$, and the newest keyframe fit and `vio_global_map_drift_all` are gone. §3.3.4 and §3.3.5, a coarse phase that ends by convergence folds the period after one readvance.
2. `doc/LocalMapper.md` §13, `LocalMapperVI` is ORB-SLAM3's local inertial BA with the model of §3.5, the span bound, the active and constant levels, the scale blend, the spacing from the release, the global map of §3.7, the device profiles and the real time condition of §3.8, and the NFR mapper is the configured mapper of every source but SITL, with its step bound. §13.4 and §13.5, which describe the dense keyframes until the scale settles and the mapper's own world, are corrected.
3. `context/vio_config_json.md`, the ten keys added and the four removed, with their values per source, and the two new SITL files.
4. `context/README.md`, the row of `vislam_ablation_study.md` names this plan as the implementation.
5. `plans/vio_abs_pose_fix.md`, the decisions that published keyframes carry $\mathbf{T}_{mw}$, that a newest keyframe mode exists and that the fit runs with the visual inertial mapper only, each corrected in place with a note naming F5 and F6.
6. `plans/local_mapper_vislam.md`, Change 9's estimator change marked implemented as F2, and Changes 5 and 8 recorded as superseded by F13.
7. `plans/vislam_ablation.md`, the status lines of §10 to §14 name this plan as the implementation that supersedes their change lists.

Backwards compatibility. Documentation only.

#### Change F19. Documentation, `doc/LocalMapper.md`, `doc/VIO.md`, `context/vio_config_json.md`, `context/README.md`, `plans/vislam_ablation.md`

Each edit is written in place with a dated note naming what the text said before, after the code is final, from the tree as built.

1. `doc/LocalMapper.md` §13 gains §13.10, the marginalisation of culled keyframes of §3.5.9 and the gauge of §3.5.10, and its description of the constant level and of the weak link is corrected to apply only while no prior is valid.
2. `doc/VIO.md` §3.2.9 and §3.2.10 record that the SITL profiles turn the rows and the transform off, with §3.4.5 as the reason.
3. `context/vio_config_json.md` records the SITL values of `vio_local_map_pos_std` and `vio_global_map_drift_pos_std`.
4. `context/README.md`, the row of `vislam_ablation_study.md` names this plan as the implementation of the seventh ablation.
5. `plans/vislam_ablation.md`, the status line of §15 names this plan's F16 to F19 as the implementation that supersedes its Changes 30 to 33.

Backwards compatibility. Documentation only.

### 4.8 Blast radius

| Symbol | Change | Callers and readers |
|---|---|---|
| `VioConfig` | F1, F14 | every configuration source, `serialize`, the configurations of `test_vio` and `test_nfr`, `scripts/analysis/compare_variants.py` |
| `SqrtKeypointVioEstimator::UpdateDelayedMarg`, `marginalize` | F2, F4 | the estimator only, the delayed marginalisation tests of `test_vio` |
| `SqrtKeypointVioEstimator::optimize` stopping test | F3 | every configuration through `vio_converge_step` |
| `SqrtKeypointVioEstimator::PublishKeyframe` | F5 | `MapperBase::IngestKeyframe`, `LocalMapper::AddKeyframeState`, `LocalMapperVI::AddKeyframeState` |
| `GetLocalMapPoses`, `GetGlobalMapPairs`, `MapAcceptance` | F6, F7 | `LocalMapRows`, `LocalMapRows2`, `LocalMapGaps`, `optimize`, `test_vio` |
| `GlobalMapPoseDriftRows` | F6, removed | the three call sites of `optimize` |
| `Logger::AddVioGlobalMapDrift`, `AddVioPoseUpdate` | F6 | `vio_global_map_drift.csv`, `vio_pose_update.csv`, `scripts/analysis/compare_variants.py`, `/ws/scratch/vislam_rt/tools/metrics.py` |
| `NfrMapper::optimize` | F8 | `LocalMapper::OptimiseMap`, `src/mapper.cpp`, `src/mapper_sim.cpp`, `test_nfr` |
| `MapperBase::Initialise`, `mpLocalMatchNeighbours` | F9 | both mappers through `Controller::initialize`, `MapperBase::MatchLocal` |
| `MapperBase::SelectKeyframesToCull` | F10 | `CullRedundantKeyframes`, both mappers, `map_cull_select.csv` |
| `MapperBase::CullRedundantKeyframes`, `ArchiveKeyframe`, `ActiveKeyframeSet`, `GlobalMapSnapshot`, `ArchiveFactors` | F11 | both mappers, `MapLocally`, the visualiser, a future loop closure |
| `Logger::AddMapKfPose`, `AddMapLevels`, `AddMapViOpt`, the removed `AddMapViScale` | F11, F13 | `map_kf_pose.csv`, `map_levels.csv`, `map_vi_opt.csv`, `/ws/scratch/ablation/compare2.py` and `/ws/scratch/vislam_rt/tools/*.py`, which read the first two by column name and count the rows of the third |
| `LocalMapperVisualizationData`, `SlamVisualiser::DrawScene`, the colours of `utils.h` | F12 | `MapperBase::MapLocally`, `src/basalt_slam.cpp`, the ROS node's visualiser thread |
| `LocalMapperVI` | F13 | `Controller::initialize` through `local_mapper_type` VI, which only the SITL files select |
| `LocalMapperVI::RemoveKeyframeState`, `MarginaliseOldest`, `LocalInertialBa` | F16 | `MapperBase::CullRedundantKeyframes`, `LocalMapperVI::OptimiseMap` |
| `LocalMapperVI::AlignGauge`, `lmvi::boxMinus`, `lmvi::gaugeAlignment` | F16, F17 | `LocalMapperVI::OptimiseMap`, `test_vio` |
| `vio_local_map_pos_std`, `vio_global_map_drift_pos_std` in the SITL files | F18 | `SqrtKeypointVioEstimator::GetLocalMapPoses`, `GetGlobalMapPairs` |

### 4.9 Implementation order and validation

The order is F1 and F14 first, so that every build and test loads a complete configuration, then F2 to F7 in the estimator, F8 in `NfrMapper`, F9 to F12 in `MapperBase` and the logger, F13, and F15 last, from the tree as built. On the working tree that holds F1 to F15, F18 comes first, then F16 and F17 in `LocalMapperVI` and `test_vio`, and F19 last.

What was run on 2026-11-28 on a scratch copy of the working tree, `/ws/scratch/vislam_rt/final/basalt`, whose git history holds the working tree (`base`), the change set (`final`) and the harness edits (`harness`), so that `git diff base final` is exactly this plan's code.

1. Build. The standalone library, `basalt_slam`, `test_vio` and `test_nfr` built with `cmake -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBASALT_BUILD_TESTS=ON` and `ninja -j8` on Ubuntu 22.04 with GCC 11.4, with no new warning in a touched file. The harness copy differs from the plan only in `src/basalt_slam.cpp` and `include/basalt/io/dataset_io_euroc.h` (the log directory and raw ground truth of context §27.1), the mapper thread's pin to a core (`ABL_MAPPER_CPU`), `-Werror` dropped from `BASALT_CXX_FLAGS`, and the tests of `basalt-headers` left out of the build, since the container lacks Google benchmark.
2. Unit tests. All 17 tests of `test_vio`, `MapAcceptanceTest` and the delayed marginalisation tests among them, and all 6 of `test_nfr` passed.
3. Replays. The half edge segments of the four square bags, two repetitions each, at $k$ = 1, on seven lanes with the mapper thread alone on one core (`/ws/scratch/vislam_rt/final/runs/m1` and `m3`), each architecture with $\mathbf{T}_{mw}$ on, as configured, and off, as measured in the ablations. Every replay exited cleanly. Cells are the mean over the bags of each bag's median and then the worst bag, as in context §30.2.

| Run | Replays | Map ATE after the fold (m) | Take-off ATE (m) | Window ATE after the fold (m) | Map drift (%) | Busy p95 (ms) | Largest batch | Output RMS (m) |
|---|---|---|---|---|---|---|---|---|
| `E10_W05_SP`, ablation reference | 8 | 2.57 / 3.69 | 0.45 / 0.98 | 2.79 / 3.15 | 5.69 / 7.11 | 48 / 51 | 1 / 1 | 22.09 / 31.75 |
| `sitl_config_vo.json` with $\mathbf{T}_{mw}$ off | 8 | 2.58 / 3.67 | 0.45 / 0.98 | 2.79 / 3.18 | 5.64 / 7.18 | 49 / 54 | 1 / 1 | 22.07 / 31.72 |
| `sitl_config_vo.json` as configured | 8 | 2.58 / 3.67 | 0.45 / 0.98 | 2.75 / 3.21 | 5.74 / 7.12 | 48 / 51 | 1 / 1 | 22.47 / 33.53 |
| `E8_NFR_REL`, ablation reference | 8 | 3.01 / 4.19 | 0.43 / 0.75 | 2.97 / 3.80 | 7.33 / 8.46 | 71 / 80 | 1 / 1 | 21.89 / 32.38 |
| `sitl_config_vo_nfr.json` with $\mathbf{T}_{mw}$ off | 16 | 3.38 / 4.49, pooled | 0.43 / 0.75 | 3.47 / 4.89, first 8 | 8.04 / 9.71, first 8 | 73 / 84 | 1 / 1 | 22.14 / 32.51, first 8 |
| `sitl_config_vo_nfr.json` as configured | 8 | 3.22 / 4.33 | 0.43 / 0.75 | 3.26 / 4.51 | 7.32 / 8.45 | 75 / 85 | 1 / 1 | 21.96 / 32.13 |

Three findings follow.

1. The visual inertial architecture reproduces `E10_W05_SP`. With the transform off every bag's map after the fold is within 0.05 m of the reference replay by replay (`t107` 3.63 and 3.72 against 3.67 and 3.70 m, `t115` 2.68 and 2.67 against 2.69 and 2.67, `t120` 2.59 and 2.56 against 2.54 and 2.62, `t40` 1.40 and 1.37 against 1.37 and 1.32), and the take-off keyframes, the global keyframes (147 and 164) and the busy time are those of the reference. The removal of every scratch branch, the constants that replace its keys and F7 therefore change nothing measurable.
2. The $\mathbf{T}_{mw}$ gate leaves the map unchanged, as the fourth ablation found, and changes the output by the transform it fits, 22.47 against 22.07 m on average, better on `t40` (4.84 against 5.58 m) and worse on `t120` (33.53 against 31.72 m). Open loop the transform carries the map's departure from the window's world into the output, which on these segments is a wash, and it remains in the configuration for the loop closure, as the review decided (§3.4.4). Setting `vio_global_map_drift_pos_std` 0 in the SITL files turns it off without any code change.
3. The NFR fallback's replays are not reproducible to 0.2 m. A rerun of the reference build itself today on the same bags gave `t115` 5.88 and 3.88 m and `t40` 1.59 and 1.90 m, against 3.64 and 3.45 m and 1.51 and 1.47 m in the sixth ablation's record, because with the rows on the mapper's cycle times enter the window's solve (context §17.2 item 2) and the NFR map reacts to them more than the visual inertial map does. The final build's replays lie in the same range, pooled 3.38 m against 3.06 m for the reference's four replays per bag, and turning the step bound of F8 off did not move them closer (3.59 m, `t120` up to 7.19 m), so no code change is implicated and the difference is within the spread. It is the reason the fallback needs more repetitions on the host than this validation could give.

What was run on 2026-11-29 for F16 to F18, on the scratch branch `final2` of the same copy, which is the working tree (`work`, the change set of F1 to F15 with the harness edits listed in item 1) plus exactly the code of F16 and F17 and the two tests, built with the configurations `final/cfg/FINAL_VI.json` and `FINAL_NFR.json`, the working tree's `sitl_config_vo.json` and `sitl_config_vo_nfr.json` with F18 applied.

4. Unit tests. All 19 tests of `test_vio`, the 17 above and `LocalMapperBoxMinusTest` and `LocalMapperGaugeAlignmentTest`, passed. Note, 2026-11-29. The second test was first `LocalMapperYawAlignmentTest`, of the position fit that the yaw defect below replaced.
5. Replays. The four long flights of the seventh ablation, two repetitions each, at $k$ = 1, against the harness measurements of the same architectures. Every replay exited cleanly.

| Run | Replays | Output ATE (m) | Output jumps | Local map ATE (m) | Local shape (m) | Local scale error | Global drift per 100 m | Busy p95 (ms) |
|---|---|---|---|---|---|---|---|---|
| `E11_MGGA_NR`, ablation harness | 8 | 5.29 / 8.07 | 4 / 17 | 5.33 / 8.08 | 0.395 / 0.410 | 0.049 / 0.058 | 0.045 / 0.053 | 52 / 54 |
| `E11_FINAL_VI`, F16 to F18 | 8 | 5.29 / 8.07 | 4 / 17 | 5.33 / 8.08 | 0.394 / 0.410 | 0.049 / 0.058 | 0.046 / 0.053 | 46 / 48 |
| `E11_NFRM_NR`, ablation harness | 8 | 5.29 / 8.07 | 4 / 17 | 5.32 / 8.15 | 0.420 / 0.445 | 0.056 / 0.070 | 0.045 / 0.051 | 71 / 80 |
| `E11_FINAL_NFR`, F18 | 8 | 5.29 / 8.07 | 4 / 17 | 5.32 / 8.16 | 0.419 / 0.450 | 0.055 / 0.071 | 0.045 / 0.051 | 70 / 78 |

Both final profiles reproduce their ablation measurements within 0.01 m of local map ATE on every flight.

6. The yaw of the gauge. A full SITL run of 2026-11-29 (`/ws/logs/slam/2026-11-29_14-18-25`, bag `telemetry_125`) showed the local map turning about $z$, by up to 169.5° between cycles and by more than 20° in 57 of 487 cycles, during the take-off and a hover, where the map's keyframes spread less than 0.3 m horizontally and the yaw of the position fit is undefined. The replays above had the same defect (`t121` 44 cycles above 20°, at most 152°), which no metric of position measures. With the yaw fitted to the orientations, the largest change of the map's yaw between cycles fell to 0.1° to 0.2° on all five flights and its offset from the window's heading to at most 0.5°, at the same accuracy, two replays per flight.

| Run | Replays | Output ATE (m) | Local map ATE (m) | Local shape (m) | Local scale error | Global drift per 100 m | Largest yaw step between cycles | Cycles with a yaw step above 5° |
|---|---|---|---|---|---|---|---|---|
| `E11_FINAL_VI`, yaw from positions | 8 | 5.29 / 8.07 | 5.33 / 8.08 | 0.394 / 0.410 | 0.049 / 0.058 | 0.046 / 0.053 | 126° to 152° | 117 to 159 |
| `E11_FINAL_VI_OR`, yaw from orientations | 8 | 5.29 / 8.07 | 5.33 / 8.08 | 0.392 / 0.414 | 0.049 / 0.058 | 0.045 / 0.053 | 0.1° to 0.2° | 0 |
| `E11_FINAL_VI_OR` on `telemetry_125` | 2 | 4.48 | 4.46 | 0.409 | 0.059 | 0.046 | 0.1° | 0 |

The metrics script of the ablation, `/ws/scratch/vislam_rt/abl7/m7.py`, now also reports the largest yaw step of the local map between cycles and the number of steps above 5°. The visual inertial build's lower busy time is that of a build without the ablation's switches and its per cycle log, a difference not isolated further.

Outstanding after implementation, on the host or the devices.

1. The build of the `slam` package with `-Werror`, and `colcon test` of Basalt's unit tests.
2. The replays above on the working tree's build, against this plan's tables, and the dilated replays at $k$ = 4.3 of `sitl_config_vo.json` with F16 to F18, which the final branch could not run since the dilation hook is not ported, against `E11_MGGA_NR_K43` (busy p95 214 ms and 224 ms, 0.1 % of the cycles above 300 ms, batches of at most 2).
3. Eight or more repetitions per bag of the NFR fallback, to settle finding 3.
4. A replay of an EuRoC sequence with `data/euroc_config.json` against `master`'s binary, which runs with `vio_gs_enable` false, the rows and the transform off and the NFR mapper, and is expected to agree with `master` to the solver's tolerance.
5. A run of `basalt_slam --show-gui 1` with a display, to see the three colours of the levels.
6. A replay of the Pi 4B profile at $k$ = 10, and measurements of both levels on the devices.
7. The square bags of the sixth ablation with F16 to F18, against the §4.9 table, since the marginalisation and the gauge were measured on the long flights only.

### 4.10 Deliberately not done

1. Loop closure. The global map holds what it needs, keyframes, observations, points and each mapper's factors, and the rejection bound must be lifted for a correction that a loop closure makes on purpose, with $\mathbf{T}_{mw}$ then anchored to the loop's keyframe as VINS-Mono does [1], and its keys `vio_global_map_drift_pos_std` and `vio_local_map_pos_std` turned on again in the SITL profiles.
2. Scale refinement over the global map, which needs the pose noise term, smoothed poses and a time bound of `vislam_ablation.md` §12.9 item 2.
3. The window on the edge devices and in the turn (§3.9).
4. D3 and the root cause of D6 (§3.9).
5. A bound on the global map's memory and on its copy to the visualiser.
6. A rename of `GlobalMapPoseDriftRows2`, which would add changes that serve no decision.
7. The excited segments as anchors, the inertial scale and tilt refinements and the scale prior at low excitation, rejected by the seventh ablation (§3.5.9).
8. A gate of the relative pose rows on their own disagreement, `ABL7_ROWGATE` at 5 m in the ablation, needed only by a configuration that turns the rows on again without $\mathbf{T}_{mw}$ (§3.4.5).
9. The window's recovered NFR factors in `LocalMapperVI`, equal to the marginalisation on scale and shape but needing the window's marginalisation packets (§3.5.9).
10. Marginalising the culled keyframe's visual observations, which would turn the 15 column prior into a block over every covisible keyframe.

## References

[1] T. Qin, P. Li and S. Shen, VINS-Mono, a robust and versatile monocular visual-inertial state estimator, IEEE Transactions on Robotics 34(4), 2018. https://arxiv.org/abs/1708.03852

[2] S. Leutenegger, OKVIS2, realtime scalable visual-inertial SLAM with loop closure, arXiv:2202.09199, 2022. https://arxiv.org/abs/2202.09199

[3] V. Usenko, N. Demmel, D. Schubert, J. Stückler and D. Cremers, Visual-inertial mapping with non-linear factor recovery, IEEE Robotics and Automation Letters 5(2), 2020. https://arxiv.org/abs/1904.06504

[4] H. Liu, M. Chen, G. Zhang, H. Bao and Y. Bao, ICE-BA, incremental, consistent and efficient bundle adjustment for visual-inertial SLAM, CVPR 2018. Cited for its published claims only.

[5] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel and J. D. Tardós, ORB-SLAM3, an accurate open-source library for visual, visual-inertial and multi-map SLAM, IEEE Transactions on Robotics 37(6), 2021. Code read at `../../orb_slam3/src/Optimizer.cc` and `LocalMapping.cc`.

[6] H. Strasdat, A. J. Davison, J. M. M. Montiel and K. Konolige, Double window optimisation for constant time visual SLAM, ICCV 2011.

[7] G. Sibley, C. Mei, I. Reid and P. Newman, Adaptive relative bundle adjustment, Robotics, Science and Systems 2009.

[8] Y. Zhao, J. S. Smith and P. A. Vela, Good graph to optimize, cost-effective, budget-aware bundle adjustment in visual SLAM, arXiv:2008.10123, 2020. https://arxiv.org/abs/2008.10123

[9] Raspberry Pi Ltd, Benchmarking Raspberry Pi 5, 2024. https://www.raspberrypi.com/news/benchmarking-raspberry-pi-5/

[10] Geekbench 6 browser, NVIDIA Jetson Orin Nano Developer Kit, single core results of 778 to 809, 2024 to 2025. https://browser.geekbench.com/v6/cpu/13369516

[11] HotHardware, Ryzen 9 9950X single thread score in a leaked Geekbench 6.3 result, 3,359 at 5.7 GHz, 2024.

[12] C. Forster, L. Carlone, F. Dellaert and D. Scaramuzza, On-manifold preintegration for real-time visual-inertial odometry, IEEE Transactions on Robotics 33(1), 2017. https://arxiv.org/abs/1512.02363

[13] L. von Stumberg and D. Cremers, DM-VIO, delayed marginalization visual-inertial odometry, IEEE Robotics and Automation Letters 7(2), 2022. https://arxiv.org/abs/2201.04114

[14] M. Mazuran, W. Burgard and G. D. Tipaldi, Nonlinear factor recovery for long-term SLAM, The International Journal of Robotics Research 35(1-3), 2016.

[15] Y. Yang and G. Huang, Observability analysis of aided INS with heterogeneous features of points, lines and planes, arXiv:1805.05876, §7. https://arxiv.org/abs/1805.05876

[16] T. Schneider, M. Li, M. Burri, J. Nieto, R. Siegwart and I. Gilitschenski, Visual-inertial self-calibration on informative motion segments, ICRA 2017, arXiv:1708.02382. https://arxiv.org/abs/1708.02382

[17] L. von Stumberg, V. Usenko and D. Cremers, Direct sparse visual-inertial odometry using dynamic marginalization, ICRA 2018, arXiv:1804.05625. https://arxiv.org/abs/1804.05625

[18] A. Rosinol, M. Abate, Y. Chang and L. Carlone, Kimera, an open-source library for real-time metric-semantic localization and mapping, ICRA 2020, arXiv:1910.02490. https://arxiv.org/abs/1910.02490
