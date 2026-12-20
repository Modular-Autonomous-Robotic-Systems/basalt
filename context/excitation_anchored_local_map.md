# Excitation anchored local map, gauge anchoring and the scale of the VI mapper (2026-11-28)

This file records a literature survey and a validation, against three SITL runs, of a proposal for `LocalMapperVI`. The proposal keeps the segments of the trajectory whose accelerations are large as anchors of the local map and joins them to an active window of the last few keyframes by relative pose factors over the stretches of constant velocity between them. The file also explains what anchoring the gauge of the mapper to the window's poses means, which the T_mw analysis of the same day raised. Nothing here was implemented.

## 1. The three runs and what they showed

The runs are `/ws/logs/slam/2026-11-28_16-54-53`, `2026-11-28_17-05-05` and `2026-11-28_17-13-36`, all with `data/sitl_config_vo.json` as applied from `plans/vio_vislam_architecture.md` (VI mapper, `vio_global_map_drift_refit_m` 0.5, `vio_global_map_drift_reject_m` 5). The camera is monocular, since `calibration.json` holds one `T_imu_cam`, so metric scale comes from the IMU alone. The flights climb to 150 m to 240 m and cruise at about 10 m/s over 800 m to 1,200 m, faster and longer than the square bags of the ablations.

`vio_state.csv` holds the window's own pose and `gt_eval.csv` the published pose, $\mathbf{T}_{mw}$ times the window's pose (`ToMapFrame`, `src/vi_estimator/sqrt_keypoint_vio.cpp:1023` and `:1069`). The findings, from scripts kept only in the session scratchpad, follow.

1. The published pose oscillates and the window does not. The 99th percentile of the frame to frame second difference of position was 0.41, 0.98 and 0.93 m for the published pose against 0.05, 0.07 and 0.06 m for the window, and 342 of 342, 586 of 588 and 460 of 462 jumps above 0.2 m fell on a frame where $\mathbf{T}_{mw}$ moved. The published ATE was 13.5, 34.4 and 31.4 m against 3.0, 4.8 and 13.5 m for the window.
2. The VI mapper's world drifts from the window's. Its keyframes ended 17.5, 47.0 and 53.3 m from the window's estimates of the same keyframes, its ATE against the truth was 13.6, 34.8 and 46.4 m against 3.0, 4.8 and 12.8 m for the window at the same keyframes, and the final $|\mathbf{t}_{mw}|$ of the first run, 17.53 m, equals its final gap.
3. The gate is a latch with hysteresis. `MapAcceptance::Update` (`include/basalt/vi_estimator/sqrt_keypoint_vio.h:69-77`) opens above 0.5 m, closes only below 0.125 m and rejects above 5 m. $\mathbf{T}_{mw}$ never moved while the gate was closed. Open episodes lasted a median of 260 and 91 frames and at most 829 to 974 frames in the first two runs, since the drifting mapper keeps the disagreement above 0.125 m. With one shared keyframe the fit is exact, so in the third run the gate opened and closed at the keyframe period of about 0.3 s for 30 cycles at 59 s to 66 s, each moving $\mathbf{T}_{mw}$ by about 0.45 m. Of the $\mathbf{T}_{mw}$ steps above 0.2 m, 173 of 177, 280 of 288 and 220 of 246 fell on a frame where the number of shared keyframes changed. Rejection latched in the third run from 76.8 s to the end, which froze $\mathbf{T}_{mw}$ near 28 m and switched the local map rows off, because a frozen transform cannot reduce a disagreement that the mapper's drift keeps increasing.
4. The local map holds 11 keyframes over 3.1 s in every run, 10 active and 1 constant (`map_levels.csv`), as `plans/vio_vislam_architecture.md:370` derives for a span of 3.3 s with every keyframe of the last 3 s active.

## 2. The gauge of the mapper and what anchoring it to the window means

A monocular visual inertial problem has four directions that no measurement constrains, the three of global position and the yaw about gravity, since gravity fixes roll and pitch and the accelerometer fixes scale [1, 2]. A solver removes them by a gauge choice, for example by fixing one keyframe, and every choice yields the same shape of map placed differently in the world.

`LocalMapperVI` fixes its gauge by holding the keyframe before the active window at the mapper's own estimate, and it places each new keyframe by composing the window's relative motion onto the mapper's newest keyframe (`src/vi_estimator/local_mapper_vi.cpp:77-80`),

$$\mathbf{T}_{w i}^{\text{map}} = \mathbf{T}_{w l}^{\text{map}} \, (\mathbf{T}_{w l}^{\text{vio}})^{-1} \, \mathbf{T}_{w i}^{\text{vio}},$$

where $l$ is the newest keyframe the map holds. No term relates the mapper's world to the window's, so every error of scale or shape that the adjustment makes moves the whole of the mapper's world, and the error integrates along the flight. This is the gap of §1 item 2.

Anchoring the gauge to the window would apply, after each local inertial BA, the single yaw and translation $\mathbf{S}$ that best aligns the active keyframes with the window's estimates of them,

$$\mathbf{S} = \operatorname{arg\,min}_{\mathbf{S} \in \mathbb{R}^3 \times SO(2)} \sum_{k} |\text{trans}(\mathbf{S} \, \mathbf{T}_{w k}^{\text{map}}) - \text{trans}(\mathbf{T}_{w k}^{\text{vio}})|^2,$$

and would replace every pose, velocity and landmark of the map by its image under $\mathbf{S}$. Because $\mathbf{S}$ lies in the null space of the mapper's cost, the adjustment's cost and the map's internal shape and scale do not change. Only the placement does, and the mapper's world then follows the window's instead of integrating its own drift. This is the soft version of VINS-Mono's practice of keeping the pose graph in the odometry's world and moving it only at a loop closure [3].

Anchoring is needed only by a consumer of the mapper's absolute poses. The local map rows of the window are relative (`LocalMapRows2`), so they are indifferent to a common offset, but $\mathbf{T}_{mw}$, the global map's placement and the visualiser use absolute poses. With $\mathbf{T}_{mw}$ off until a loop closure, which a loop closure re-anchors anyway, anchoring is optional. Anchoring does not repair the mapper's scale error of §3, which is internal to the map.

## 3. Where the mapper's error comes from, the excitation evidence

Over 6 s segments the acceleration was estimated from the truth by a quadratic fit over 1.2 s, and the scale of each segment was taken as the ratio of the estimated to the true chord. Over 67 segments of the three runs the following holds.

1. Excitation is plentiful. In the third run the acceleration exceeded 0.5 m/s² for 54 % and 1 m/s² for 33 % of the flight. Sustained excitation, above 1 m/s² for at least 1.5 s, came in 7, 11 and 8 segments totalling 45, 49 and 39 s, separated by a median of 2.6, 3.4 and 9.3 s and at most 4.0, 21.4 and 22.1 s.
2. The window keeps its scale through low excitation and the mapper does not. In the 14 segments with a mean acceleration below 0.7 m/s² the mean absolute log scale error was 0.034 for the window and 0.130 for the mapper, against 0.065 and 0.099 in the 53 segments above it. In the cruise of the third run at 60 s to 78 s, with 0.35 to 0.5 m/s², the mapper's ratio fell to 0.68 to 0.78 while the window's stayed at 0.86 to 1.01.
3. Neither error correlates with the mean acceleration overall (0.18 for the window, −0.02 for the mapper), so excitation alone does not predict the error, but the mapper loses scale relative to the window where excitation is low.

Since new keyframes enter at the window's relative motion, and so at its scale, the mapper's loss of scale where excitation is low is made by its own adjustment. Context [`vislam_ablation_study.md`](vislam_ablation_study.md) §27.2 item 3 found the same mechanism for `RescaleMap`, whose one dimensional scale fit over the 3 s map gave scales of 0.2 to 0.85 on a climb at nearly constant velocity, with a small variance that came from the curvature of the inertial cost rather than from information about the scale.

## 4. Literature

1. Degenerate motions. Yang et al. [4] §7.2 show that for an aided INS with a monocular camera a constant local acceleration adds one unobservable direction whose nonzeros lie on the scale sensitive states, so the scale is unobservable, and that a sensor measuring scale removes it. Pure translation (§7.1) makes the whole global rotation unobservable. Constant velocity is the case of zero acceleration, so a constant velocity stretch carries no information about scale. Huai et al. [5] observe that a keyframe based sliding window filter is resilient to standstill and hovering because its keyframes do not change during degenerate motion. A 2026 preprint [6] reports scale errors of 9.2 % on a straight line, 6.4 % on a circle and 4.8 % on a figure eight in a controlled monocular VIO experiment and ties scale to an excitation index $\sigma(\omega_z) \, \sigma(a_y)$, though its reported path lengths are inconsistent and its evidence is weak.
2. Informative segments. Schneider et al. [7, 8] select the most informative segments of about 40 keyframes (about 4 s) by the differential entropy of the calibration parameters' marginal covariance computed from the segment's own constraints, keep the best $N$ per parameter group in a database, and solve them in one batch. Temporally adjacent segments are merged, the rest form partitions that share no inertial constraint and no landmark, each with one keyframe fixed for its own gauge, and the partitions are coupled only through the shared calibration states. With 8.7 segments they matched the batch calibration at about a tenth of the cost of the prior method. This is the closest prior art to the proposal, with the difference that the segments are coupled through a shared parameter and not through relative pose factors.
3. Retaining inertial information over a longer horizon. DM-VIO [9] optimises scale and gravity direction as explicit variables of the main system (§III-B) and delays marginalisation by $d$ = 100 keyframes while bundle adjusting $N_f$ = 8 (§III-D, §III-E), so the prior it hands back keeps at least 93 inertial factors. It replaces the marginalisation prior when the scale moves away from its first estimate (§III-F). It reports a scale error of 0.6 % on EuRoC (Table I).
4. Outer windows of soft constraints. Strasdat et al.'s double window optimisation [10] joins an inner window of full bundle adjustment with an outer window of pose to pose soft constraints and minimises both in one cost, and holding the outer window fixed instead was reported inferior. Strasdat et al. [11] showed that a monocular map drifts in scale and must be corrected in Sim(3). Sibley et al.'s relative bundle adjustment and ORB-SLAM3's fixed covisible keyframes are recorded in [`vislam_ablation_study.md`](vislam_ablation_study.md) §27 and §30.
5. Relative pose factors from marginalisation. Basalt's non-linear factor recovery [12] and OKVIS2's relative pose edges [13] turn marginalised information into relative pose factors whose information is that of the marginal.

## 5. Assessment of the proposal

The proposal rests on a sound premise, confirmed by [4] and by §3, that scale information comes only from accelerated motion and that the mapper loses scale over stretches without it. Its coupling mechanism is the weak point.

1. A relative pose factor across a constant velocity stretch carries no scale information of its own, by [4] §7.2. Its translation is the window's displacement over the stretch, whose length is metric only as far as the window's scale is, so the factor transmits the window's scale between the anchor and the active window rather than the anchor's. The anchor then constrains the active window only through that factor, because covisibility ends at about 9 s ([`vislam_ablation_study.md`](vislam_ablation_study.md) §30.3 item 2) and so no landmark joins an anchor tens of metres back to the current keyframes. If the factor is weighted at the window's marginal information it imposes the window's scale with that confidence, and if the window is right this is no better than keeping the window's scale directly.
2. The ablations already tried both halves. Fixed older keyframes made the map worse because they carry the scale and error of the cycles that last moved them (§28.3 item 10 and §30.3 item 2 of the ablation study), and free outer keyframes held by recovered relative pose and roll pitch factors raised the map's ATE from 3.1 to 21.0 m because the factors conflicted with the inertially refined keyframes (§27.2 item 4). An anchor joined by relative pose factors is the combination of the two.
3. The literature couples informative segments through a shared parameter. Schneider et al. [7, 8] link disconnected informative segments only through the calibration states, and DM-VIO [9] keeps scale as an explicit variable fed by the inertial factors of a long delayed window. The analogue here is a scale variable shared by the mapper's keyframes, informed by the inertial factors of the excited segments and held by a prior where there is no excitation, with a random walk to allow for the slow drift of a monocular map [11]. This is the scale refinement over the global map that [`vislam_ablation_study.md`](vislam_ablation_study.md) §27.4 item 5 and `plans/vio_vislam_architecture.md` §5 left open.
4. The cheapest remedy follows from §3. The window keeps its scale through low excitation and the mapper loses it, so the mapper should not re-estimate scale where it has no information. Two candidate mechanisms are a prior on the map's scale relative to the window's, expressed through the window's relative motions, applied while the excitation of the active window is below a threshold, and gating the mapper's inertial factors by excitation. Both cost almost nothing per cycle, unlike anchors, which add keyframes to every adjustment.

## 6. Candidate experiment

A replay ablation on these three flights, with the same metrics as §30 of the ablation study plus the mapper's segment scale error of §3, would compare the following variants, each with $\mathbf{T}_{mw}$ off (`vio_global_map_drift_pos_std` 0).

1. The selected architecture, `E10_W05_SP`.
2. The same with the gauge anchored to the window after each adjustment (§2), which should leave the scale error unchanged and remove the gap.
3. The proposal, excited segments of about 4 s kept as anchors joined by relative pose factors recovered from the window's marginalisation.
4. A scale prior to the window applied while the active window's excitation is low (§5 item 4).
5. A shared scale variable over the excited segments with a random walk prior (§5 item 3).

The excitation measure must be computable from the window's own state, for example the standard deviation of the estimated acceleration over the active window, since the truth is not available on the vehicle.

Addition of 2026-11-28 evening. The experiment ran as the seventh ablation, Experiment 11 of [`vislam_ablation_study.md`](vislam_ablation_study.md) §32 and `../plans/vislam_ablation.md` §15, on these and a fourth flight (`telemetry_121` to `124`), 284 replays with the review's seven architectures each with and without $\mathbf{T}_{mw}$, the window's recovered NFR factors in place of the gauge, and six candidates of the literature. The excitation measure used was the mean of the keyframe to keyframe acceleration of the map's own velocities. The anchors of §5 items 1 and 3 and the scale prior of §5 item 4 did not improve the map's scale, as §5 item 1 predicted, and the scale refinements walked wherever their data held no excitation. The selected architecture marginalises each culled keyframe into a prior on its successor, which anchors the map's scale in its whole inertial history (local scale error 0.049 against 0.087), anchors the gauge to the window as §2 describes (local map ATE 5.33 m against 37.50 m), and turns the relative pose rows and $\mathbf{T}_{mw}$ off on the outputs. §2's claim that gauge anchoring is optional without $\mathbf{T}_{mw}$ holds for the window, whose rows are relative, but the global map's drift fell from 8.4 % to 4.5 % per 100 m with it, so it is needed for the global map. The window's recovered NFR factors, being relative, cannot replace it, since they fixed the map's scale and shape (0.052, 0.40 m) but left its placement drifting (7.91 m). Turning $\mathbf{T}_{mw}$ off with the rows on also removed the only rejection of a drifting map's rows, which made the window diverge on the 290 s flight (§32.2 item 1 there).

## References

[1] A. Martinelli, Closed-form solution of visual-inertial structure from motion, IJCV 106, 2014.

[2] Y. Yang, P. Geneva, K. Eckenhoff, G. Huang, Online self-calibration for visual-inertial navigation, arXiv:2201.09170. https://arxiv.org/abs/2201.09170

[3] T. Qin, P. Li, S. Shen, VINS-Mono, a robust and versatile monocular visual-inertial state estimator, IEEE T-RO 34(4), 2018 (context `vislam_ablation_study.md` §19.2).

[4] Y. Yang, G. Huang, Observability analysis of aided INS with heterogeneous features of points, lines and planes, arXiv:1805.05876, §7. https://arxiv.org/abs/1805.05876

[5] J. Huai, Y. Lin, Y. Zhuang, C. Toth, D. Chen, Observability analysis and keyframe-based filtering for visual inertial odometry with full self-calibration, arXiv:2201.04989. https://arxiv.org/abs/2201.04989

[6] H. Hailu, B. Gebregziabher, Motion as a sensing modality for metric scale in monocular visual-inertial odometry, arXiv:2603.26740, 2026. https://arxiv.org/abs/2603.26740

[7] T. Schneider, M. Li, M. Burri, J. Nieto, R. Siegwart, I. Gilitschenski, Visual-inertial self-calibration on informative motion segments, ICRA 2017, arXiv:1708.02382. https://arxiv.org/abs/1708.02382

[8] T. Schneider, M. Li, C. Cadena, J. Nieto, R. Siegwart, Observability-aware self-calibration of visual and inertial sensors for ego-motion estimation, IEEE Sensors Journal, arXiv:1901.07242. https://arxiv.org/abs/1901.07242

[9] L. von Stumberg, D. Cremers, DM-VIO, delayed marginalization visual-inertial odometry, IEEE RA-L 7, 2022, arXiv:2201.04114. https://arxiv.org/abs/2201.04114

[10] H. Strasdat, A. J. Davison, J. M. M. Montiel, K. Konolige, Double window optimisation for constant time visual SLAM, ICCV 2011. https://www.doc.ic.ac.uk/~ajd/Publications/strasdat_etal_iccv2011.pdf

[11] H. Strasdat, J. M. M. Montiel, A. J. Davison, Scale drift-aware large scale monocular SLAM, RSS 2010. https://www.roboticsproceedings.org/rss06/p10.html

[12] V. Usenko, N. Demmel, D. Schubert, J. Stückler, D. Cremers, Visual-inertial mapping with non-linear factor recovery, IEEE RA-L 5, 2020.

[13] S. Leutenegger, OKVIS2, realtime scalable visual-inertial SLAM with loop closure, arXiv:2202.09199, 2022. https://arxiv.org/abs/2202.09199
