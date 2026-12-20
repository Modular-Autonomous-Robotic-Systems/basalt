# Visual Inertial Local Mapping

Status, 2026-11-23. Implemented in the working tree. Note, 2026-11-28. Changes 5 and 8 of this plan, the optimisation, `RescaleMap` and the velocity prior of `LocalMapperVI`, are superseded by `plans/vio_vislam_architecture.md` Change F13, which makes `LocalMapperVI` ORB-SLAM3's local inertial BA, and the estimator change of Change 9 is implemented as its Change F2. Syntax checks, a linked unit test of `LocalMapperVI` and an equivalence test of the `MapperBase` move ran in the container (§4.9). The host build and the bag replays are outstanding.

Note, 2026-11-24, fourth revision. The three changes of §4.6 were added after the first replays showed the mapper running at 1102 ms per cycle against a 167 ms keyframe budget, and the estimator stalling on the mapper's queue. §2.6 records the throughput model they follow from.

## 1. Introduction

The target is a three level SLAM system, a VIO window at frame rate, a local mapper over a larger window of keyframes, and a global mapper at loop closure. This plan builds the middle level as a visual inertial bundle adjustment.

The present `class LocalMapper` (`include/basalt/vi_estimator/local_mapper.h:19`) derives from `class NfrMapper` and `ScBundleAdjustmentBase<double>`. Its optimisation, `NfrMapper::optimize` (`src/vi_estimator/nfr_mapper.cpp:254`), holds keyframe poses only, and its metric information comes from relative pose and roll pitch factors recovered from the estimator's marginalisation packets. It therefore cannot refine scale, gravity or biases, and the relative poses it returns to the window carry the window's own scale history (`context/vio_localmapper_correction_loop.md` item 12).

The proposed `class LocalMapperVI` holds pose, velocity and both biases for every keyframe, and joins consecutive keyframes by an inertial factor integrated from the raw samples of their interval. Over a window of up to `local_mapper_max_local_map_size` keyframes, 30 by default, inertial factors observe scale and the direction of gravity directly. This is the local inertial bundle adjustment of ORB-SLAM3 [1], which also holds the start of its window fixed rather than marginalising it. `LocalMapperVI` becomes the default mapper, and `LocalMapper` stays available as `local_mapper_type` `NFR`.

## 2. Problem formulation

### 2.1 VISLAM formulation

#### 2.1.1 Variables

The notation is that of `doc/VIO.md`. The body frame is the IMU. Keyframe $k = 1, \dots, N$, in ascending time, has the state

$$\mathbf{x}_k = (\mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_{g,k}, \mathbf{b}_{a,k}),$$

where $\mathbf{R}_k$ and $\mathbf{p}_k$ form $\mathbf{T}_{w,i_k}$, $\mathbf{v}_k$ is the world velocity, and $\mathbf{b}_{g,k}$ and $\mathbf{b}_{a,k}$ are the gyroscope and accelerometer biases. Its increment follows `PoseVelBiasState::applyInc` (`thirdparty/basalt-headers/include/basalt/imu/imu_types.h:221-225`),

$$\boldsymbol{\delta}_k = [\delta\mathbf{p}_k; \delta\boldsymbol{\varphi}_k; \delta\mathbf{v}_k; \delta\mathbf{b}_{g,k}; \delta\mathbf{b}_{a,k}] \in \mathbb{R}^{15},$$

with $\mathbf{R}_k \leftarrow \text{Exp}(\delta\boldsymbol{\varphi}_k) \mathbf{R}_k$, a rotation increment expressed in the world frame. Landmarks are hosted in a keyframe camera with a stereographic bearing and an inverse distance (`doc/VIO.md` §2.2.3). Gravity is the constant $\mathbf{g} = [0, 0, -9.81]^\top$ (`include/basalt/utils/imu_types.h:63-66`).

#### 2.1.2 Objective

The mapper minimises

$$F = \sum_{\ell} \sum_{t \in \mathcal{O}(\ell)} \rho_H\big(|\mathbf{r}_{\ell t}|\big) + \sum_{(i,j) \in \mathcal{I}} \frac{1}{2} |\mathbf{L}_{ij} \mathbf{r}^{I}_{ij}|^2 + \sum_{(i,j) \in \mathcal{I}} \frac{1}{2} |\mathbf{r}^{B}_{ij}|^2,$$

where $\mathcal{O}(\ell)$ is the set of keyframe cameras observing landmark $\ell$, $\rho_H$ is the Huber loss of the reprojection residual $\mathbf{r}_{\ell t}$, $\mathcal{I}$ is the set of consecutive keyframe pairs joined by an inertial factor, $\mathbf{r}^{I}_{ij}$ is the inertial residual with $\mathbf{L}_{ij}$ the square root of its inverse covariance, and $\mathbf{r}^{B}_{ij}$ is the bias random walk residual. There is no prior. Four coordinates of the oldest keyframe are held instead (§2.2).

#### 2.1.3 Order map

`AbsOrderMap` assigns each keyframe its first column and size (`context/vio_opt.md` §4). The mapper lists keyframes in ascending time, so keyframe $k$ occupies columns $15(k-1)$ to $15k - 1$ and the dense dimension is $n = 15N$, which is 450 at $N = 30$.

| Columns of keyframe $k$ | Coordinates |
|---|---|
| $15(k-1)$ to $15(k-1) + 2$ | $\delta\mathbf{p}_k$ |
| $15(k-1) + 3$ to $15(k-1) + 5$ | $\delta\boldsymbol{\varphi}_k$, yaw at $15(k-1) + 5$ |
| $15(k-1) + 6$ to $15(k-1) + 8$ | $\delta\mathbf{v}_k$ |
| $15(k-1) + 9$ to $15(k-1) + 11$ | $\delta\mathbf{b}_{g,k}$ |
| $15(k-1) + 12$ to $15(k-1) + 14$ | $\delta\mathbf{b}_{a,k}$ |

#### 2.1.4 Matrix structure

`LinearizationAbsQR` eliminates every landmark by QR inside each iteration (`context/vio_opt.md` §7.3), so the reduced system holds keyframe columns only. For $N = 5$ the square root Jacobian has the row pattern below, `#` a dense block and `.` a zero.

```
                          x1  x2  x3  x4  x5
inertial (1,2)    r^I   [ #   #   .   .   . ]
inertial (2,3)    r^I   [ .   #   #   .   . ]
inertial (3,4)    r^I   [ .   .   #   #   . ]
inertial (4,5)    r^I   [ .   .   .   #   # ]
bias walk (i,j)   r^B   [ pattern of the inertial rows, bias columns only ]
landmark l, Q2^T J      [ #   .   #   #   . ]   (pose columns of the observers of l)
```

The Hessian is block tridiagonal from the inertial chain and filled between covisible keyframes by the reduced visual rows.

```
        x1   x2   x3   x4   x5
  x1 [  #    #    v    v    .  ]
  x2 [  #    #    #    v    v  ]
  x3 [  v    #    #    #    v  ]
  x4 [  v    v    #    #    #  ]
  x5 [  .    v    v    #    #  ]
```

The band comes from the inertial factors and `v` from visual fill in. Velocity and bias columns receive inertial information only.

#### 2.1.5 Gauge, and why scale and gravity are refined without a dedicated variable

A direction of the state space along which no residual changes is a gauge direction, and it must be fixed for the normal equations to be solvable. The identities used below are these.

(I1) $\text{Exp}(\mathbf{x}) \approx \mathbf{I} + [\mathbf{x}]_\times$ to first order (`doc/VIO.md` §3.1.2).

(I2) For a rotation $\mathbf{Q}$, $(\mathbf{Q} \mathbf{R})^\top \mathbf{Q} \mathbf{a} = \mathbf{R}^\top \mathbf{a}$, since $\mathbf{Q}^\top \mathbf{Q} = \mathbf{I}$.

(I3) For a rotation $\mathbf{Q}$ about the axis of $\mathbf{g}$, $\mathbf{Q} \mathbf{g} = \mathbf{g}$.

Step 1, the visual residual. It depends on states only through the relative pose $\mathbf{T}_{w,i_t}^{-1} \mathbf{T}_{w,i_h}$ (`doc/VIO.md` §2.2.4). A common world transformation $\mathbf{T} \leftarrow \mathbf{G} \mathbf{T}$ cancels from it for any rigid $\mathbf{G}$, and a common scaling of positions cancels when inverse distances are divided by the same factor. Vision alone therefore leaves seven gauge directions.

Step 2, the inertial residual. Its position and velocity parts contain $\mathbf{R}_i^\top(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t - \frac{1}{2} \mathbf{g} \Delta t^2)$ and $\mathbf{R}_i^\top(\mathbf{v}_j - \mathbf{v}_i - \mathbf{g} \Delta t)$ (§2.3.2). A world translation adds the same vector to $\mathbf{p}_i$ and $\mathbf{p}_j$ and cancels. A world rotation $\mathbf{Q}$ maps $\mathbf{R}_i \leftarrow \mathbf{Q} \mathbf{R}_i$ and every difference $\mathbf{a} \leftarrow \mathbf{Q} \mathbf{a}$, so by (I2) the residual is unchanged only if the gravity term also transforms, which by (I3) holds exactly when $\mathbf{Q}$ is about the axis of $\mathbf{g}$. A tilt changes $\mathbf{R}_i^\top \mathbf{g}$ and a scaling changes the position and velocity differences without changing $\mathbf{g} \Delta t$, so neither leaves the residual unchanged.

Step 3. The joint gauge is the intersection, three translations and the rotation about gravity, four directions. Scale and the direction of gravity relative to the map are outside it, so they are estimated by the positions, velocities and roll and pitch of every keyframe, provided the motion excites them.

Step 4, fixation. The mapper zeroes the rows and columns of $\delta\mathbf{p}_1$ and the yaw coordinate of $\delta\boldsymbol{\varphi}_1$ in $\mathbf{H}$, sets their diagonal to one and their entries of $\mathbf{b}$ to zero, so the solved step leaves them at zero. This is the masking the estimator applies to a held block (`src/vi_estimator/sqrt_keypoint_vio.cpp:2063-2072`). By (I1) the world frame yaw coordinate is the third component of $\delta\boldsymbol{\varphi}_1$, column $5$ of the keyframe.

The first revision of this plan carried an explicit gravity and scale block as the estimator does in its initialisation period. That block exists in the estimator because its marginalisation prior freezes scale at its linearisation point (`context/dynamic_marginalisation.md` §1.3). With no prior, a block would add three gauge directions of its own (`doc/VIO.md` §3.3.3) and no information, because a Gauss Newton step already solves for the common scaling of all states jointly.

### 2.2 Marginalisation

The mapper does not marginalise. When the window exceeds `local_mapper_max_local_map_size`, the existing capacity rule of `SelectKeyframesToCull` removes the oldest keyframe (`src/vi_estimator/local_mapper.cpp:974-985`), its landmarks are rehosted or deleted by the existing culling path, and its outgoing inertial factor is discarded. The fixation of §2.1.5 then applies to the new oldest keyframe at its current estimate. This drops the departing keyframe's information, as ORB-SLAM3's local bundle adjustment does by holding its oldest keyframes fixed [1]. It keeps the mapper free of first estimate Jacobians and of a prior that freezes scale, which is why no square root marginalisation code is needed in the mapper.

A redundant keyframe inside the window is culled by the existing redundancy rule, and the two inertial intervals around it are merged into one (§2.3.2, Step 2), so no inertial information is lost by that cull. A cull is refused when the merged interval would exceed `local_mapper_vi_max_imu_span_s`, 3 s by default, after ORB-SLAM3 (`../../orb_slam3/src/LocalMapping.cc:1034-1036`).

### 2.3 Residuals

#### 2.3.1 Visual residual

As in `doc/VIO.md` §2.2.4, for landmark $\ell$ hosted in camera $c_h$ of keyframe $h$ and observed at pixel $\mathbf{z}$ in camera $c_t$ of keyframe $t$,

$$\mathbf{r}_{\ell t} = \pi_{c_t}\big(\mathbf{T}_{i,c_t}^{-1}\, \mathbf{T}_{w,i_t}^{-1} \mathbf{T}_{w,i_h}\, \mathbf{T}_{i,c_h}\, \mathbf{p}_\ell\big) - \mathbf{z},$$

with $\mathbf{p}_\ell$ the homogeneous landmark in its host camera, $\pi_{c_t}$ the camera model and $\mathbf{T}_{i,c}$ the camera extrinsic. The Huber threshold is `mapper_obs_huber_thresh` and the pixel standard deviation `mapper_obs_std_dev`, the mapper's existing values (`src/vi_estimator/nfr_mapper.cpp:56-57`).

#### 2.3.2 Keyframe to keyframe inertial residual

The factor between keyframes $i$ and $j$ is an `IntegratedImuMeasurement` (`thirdparty/basalt-headers/include/basalt/imu/preintegration.h:50`) started at $t_i$ at the bias point $(\bar{\mathbf{b}}_g, \bar{\mathbf{b}}_a)$, the biases of keyframe $i$ when it was integrated, and fed every calibrated sample of $(t_i, t_j]$. Its delta state is $(\Delta\mathbf{R}, \Delta\mathbf{v}, \Delta\mathbf{p})$ over $\Delta t = t_j - t_i$. With $\mathbf{d}_g = \mathbf{J}_{\Delta|b_g}(\mathbf{b}_{g,i} - \bar{\mathbf{b}}_g)$ and $\mathbf{d}_a = \mathbf{J}_{\Delta|b_a}(\mathbf{b}_{a,i} - \bar{\mathbf{b}}_a)$, split into parts $p$, $R$ and $v$, the residual of `doc/VIO.md` §3.1.1 is

$$\mathbf{r}_p = \mathbf{R}_i^\top\Big(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t - \frac{1}{2} \mathbf{g} \Delta t^2\Big) - \big(\Delta\mathbf{p} + \mathbf{d}_g^p + \mathbf{d}_a^p\big),$$

$$\mathbf{r}_R = \text{Log}\big(\text{Exp}(\mathbf{d}_g^R)\,\Delta\mathbf{R}\,\mathbf{R}_j^{-1} \mathbf{R}_i\big),$$

$$\mathbf{r}_v = \mathbf{R}_i^\top\big(\mathbf{v}_j - \mathbf{v}_i - \mathbf{g} \Delta t\big) - \big(\Delta\mathbf{v} + \mathbf{d}_g^v + \mathbf{d}_a^v\big),$$

and $\mathbf{r}^I_{ij} = [\mathbf{r}_p; \mathbf{r}_R; \mathbf{r}_v]$, whitened by $\mathbf{L}_{ij}$ = `get_sqrt_cov_inv()`.

Step 1, integration from samples. `IntegratedImuMeasurement::integrate` (`preintegration.h:163-186`) maps the delta state, covariance and bias Jacobians after one sample to those after the next, using the sample's timestamp relative to the start time. Feeding it the samples of $(t_i, t_j]$ in order therefore gives one and the same result however the sequence was gathered. The estimator records exactly the samples it integrates, including the copy stretched to the frame time (`src/vi_estimator/sqrt_keypoint_vio.cpp:459-468`), so the last sample of an interval carries $t_j$ and $\Delta t = t_j - t_i$ exactly. That equality is what lets `ImuBlock` find both keyframes in the order map (`include/basalt/linearization/imu_block.hpp:40-41`).

Step 2, merging two intervals. When keyframe $i$ between $h$ and $j$ is culled, the samples of $(t_h, t_i]$ and $(t_i, t_j]$ are concatenated and integrated from $t_h$ at the biases of $h$. By Step 1 this equals integrating the raw stream of $(t_h, t_j]$, which is ORB-SLAM3's `Preintegrated::MergePrevious` (`../../orb_slam3/src/ImuTypes.cc:237-261`).

Step 3, the bias point. The bias corrections $\mathbf{d}_g$ and $\mathbf{d}_a$ are first order, and the rotation part of $\mathbf{J}_{\Delta|b_g}$ grows with $\Delta t$, so a keyframe interval tolerates a smaller bias change than a frame interval. At the start of every cycle each factor whose start keyframe's gyroscope bias has moved by more than `local_mapper_vi_reintegrate_bg_thresh` from its integration point is integrated again from its samples. ORB-SLAM3 uses 0.01 rad/s (`../../orb_slam3/src/Optimizer.cc:3215-3219`). No first estimate Jacobians constrain this, because nothing in the mapper is frozen.

#### 2.3.3 Bias random walk residual

With the calibration's per axis standard deviations $\boldsymbol{\sigma}_{b_g}$ and $\boldsymbol{\sigma}_{b_a}$ (`doc/VIO.md` §3.1.1),

$$\mathbf{r}^B_{g,ij} = \frac{1}{\sqrt{\Delta t}}\,\text{diag}(\boldsymbol{\sigma}_{b_g})^{-1}(\mathbf{b}_{g,i} - \mathbf{b}_{g,j}),$$

$$\mathbf{r}^B_{a,ij} = \frac{1}{\sqrt{\Delta t}}\,\text{diag}(\boldsymbol{\sigma}_{b_a})^{-1}(\mathbf{b}_{a,i} - \mathbf{b}_{a,j}).$$

A merged factor uses the merged interval, which is exact for the bias chain. Step 1, the increments over $(t_h, t_i]$ and $(t_i, t_j]$ are independent with per axis variances $\sigma^2 \Delta t_{hi}$ and $\sigma^2 \Delta t_{ij}$. Step 2, the variance of their sum is $\sigma^2 (\Delta t_{hi} + \Delta t_{ij})$, the sum of the variances of independent Gaussians. Step 3, the whitening weight of $\mathbf{b}_j - \mathbf{b}_h$ is therefore $\sigma^{-1}/\sqrt{\Delta t_{hj}}$, the weight the merged factor receives.

### 2.4 Jacobians

The visual and inertial Jacobians are those the estimator already uses, so `LinearizationAbsQR`, `LandmarkBlockAbsDynamic` and `ImuBlock` are reused unchanged. Their derivations are in `doc/VIO.md` §2.2.5 and §3.1.2, and their results are restated here. For the relative pose increment $\boldsymbol{\xi}$ of host $h$ and target $t$,

$$\frac{\partial\boldsymbol{\xi}}{\partial[\delta\mathbf{p}_h; \delta\boldsymbol{\varphi}_h]} = \text{Adj}\big(\mathbf{T}_{i,c_t}^{-1}\,\mathbf{T}_{ti,hi}\big) \begin{bmatrix} \mathbf{R}_h^\top & \mathbf{0} \\ \mathbf{0} & \mathbf{R}_h^\top \end{bmatrix},$$

$$\frac{\partial\boldsymbol{\xi}}{\partial[\delta\mathbf{p}_t; \delta\boldsymbol{\varphi}_t]} = -\text{Adj}\big(\mathbf{T}_{i,c_t}^{-1}\big) \begin{bmatrix} \mathbf{R}_t^\top & \mathbf{0} \\ \mathbf{0} & \mathbf{R}_t^\top \end{bmatrix},$$

with $\mathbf{T}_{ti,hi} = \mathbf{T}_{w,i_t}^{-1} \mathbf{T}_{w,i_h}$, chained with the camera projection Jacobian of `linearizePoint`. For the inertial residual,

$$\frac{\partial\mathbf{r}_p}{\partial\delta\mathbf{p}_j} = \mathbf{R}_i^\top,$$

$$\frac{\partial\mathbf{r}_v}{\partial\delta\mathbf{v}_j} = \mathbf{R}_i^\top,$$

$$\frac{\partial\mathbf{r}_R}{\partial\mathbf{b}_{g,i}} = \mathbf{J}_l^{-1}(\mathbf{r}_R)\,\mathbf{J}^R_{\Delta|b_g},$$

$$\frac{\partial\mathbf{r}^I}{\partial\mathbf{b}_{a,i}} = -\mathbf{J}_{\Delta|b_a},$$

and the remaining blocks of the $9 \times 30$ Jacobian as listed in `doc/VIO.md` §3.1.2 and evaluated by `IntegratedImuMeasurement::residual`. The bias walk rows have $\pm\text{diag}(\boldsymbol{\sigma}_b)^{-1}/\sqrt{\Delta t}$ on the bias columns of $i$ and $j$ (`ImuBlock::LinearizeBiasRandomWalk`, `imu_block.hpp:198`). The held columns of §2.1.5 are removed after the dense system is formed, so no Jacobian changes.

### 2.5 Gravity and scale corrections from the estimator

During its initialisation period the estimator re-centres its world after every optimisation, scaling positions and velocities by $s_c$ and rotating the world by a tilt $\mathbf{Q}$, and appends $(\mathbf{Q}, s_c)$ to `GravityScaleCorrectionLog` (`doc/VIO.md` §3.3.5). The log is appended only by `RecentreGravityScale` (`src/vi_estimator/sqrt_keypoint_vio.cpp:2361`) and a coarse installation (`:2760`), both only while the period is active, and it exists only when `vio_gs_enable` is set, which today only `data/sitl_config_vo.json` does.

The NFR mapper applies these corrections, through the existing code moved unchanged into `MapperBase`, and the visual inertial mapper does not, since 2026-11-24, keeping its own metric world (`plans/vio_abs_pose_fix.md` §10). Note, 2026-11-24. This paragraph previously stated that every mapper applies them. The flight `2026-11-24_16-49-31` showed that a visual inertial map that follows the estimator's scale returns that scale to the estimator through the relative rows and drove it from 2.14 to 0.06 in a constant velocity descent. `CatchUpGravityScale` maps the whole map by each new epoch's similarity, `IngestKeyframe` carries an incoming keyframe to the map's epoch, `LocalMapper::IngestMargData` carries a packet, and the poses returned to the estimator carry the map's epoch, through which `GetLocalMapPoses` carries them to the latest (`src/vi_estimator/sqrt_keypoint_vio.cpp:3112-3122`).

The reasons for keeping the transfer, settled in review, are these.

1. The corrections occur only during the initialisation period, when the mapper's own first keyframes arrive in the estimator's still uncorrected world. Applying them initialises the local map in the corrected metric, gravity aligned world, whereas the visual inertial mapper alone would have to recover the scale from its own inertial factors, which a vertical take off excites weakly (`context/takeoff_bias_divergence.md`). After the period the log is never appended again, so the transfer has no further effect.
2. Applying a correction to the whole map keeps consecutive keyframes consistent. Without it, keyframes published after a correction would sit in a rescaled, tilted world relative to the earlier ones, a seam that the mapper's optimisation would have to remove from poor initial values.
3. `LocalMapper` has no inertial residual and cannot reconcile relative pose factors from packets of different epochs, so it requires the transfer.

The cost accepted with it is this. For `LocalMapperVI` a similarity is not a change of variables, since its inertial residuals are invariant to neither scale nor tilt (§2.1.5, Step 2). A wrong correction during the period, such as a coarse installation later undone, is therefore written into the map, and the mapper's inertial factors then pull its states back toward their own evidence over the following cycles. `ApplyGravityScaleCorrection` of `LocalMapperVI` maps every state, velocity included, and divides inverse distances by the scale, as `LocalMapper` does for its poses.

### 2.6 Throughput

The mapper must accept keyframes at the rate the estimator produces them. Measured on the live run `2026-11-24_00-00-21`, the interval between keyframes the mapper ingested had mean 0.167 s and standard deviation 0.009 s, and the interval between keyframes the estimator published had mean 0.215 s and standard deviation 0.134 s, with median 0.168 s and maximum 1.542 s, the spread coming from hover segments and from the forced publication of §4.3. The estimator therefore produces about six keyframes per second, one every 2.2 frames at 14 Hz, which is a budget of 167 ms per keyframe.

Three properties of the cycle decide whether that budget is met.

1. The optimisation is one cost per cycle, not per keyframe, since it solves the whole window however many keyframes entered. Measured at 30 keyframes and 2651 landmarks it is 1040 ms for the two passes together.
2. The front end is a cost per new keyframe, namely detection, local matching, track building, landmark setup and culling, measured together at about 60 ms.
3. The cost of the optimisation grows with the window, because every landmark block stores all $15N$ pose columns densely (`include/basalt/linearization/landmark_block_abs_dynamic.hpp:52-55`). Measured medians were 108 ms at 15 keyframes with 574 landmarks and 1121 ms at 30 keyframes with 2651 landmarks.

With a batch of $B$ keyframes per cycle the cost per keyframe is therefore

$$c(B) = 60 + \frac{1040}{B}\ \text{ms},$$

which is 1100 ms at $B = 1$ and 164 ms at $B = 10$. Batching alone meets the budget only by letting the batch, and so the latency of a correction, grow to over a second. Decimating the input to a spacing $\tau$ multiplies the budget per accepted keyframe by $\tau / 0.167$, and the batch settles at the fixed point of $B = (\tau^{-1})(0.06 B + 1.04)$, whose slope $0.06/\tau$ is below one for $\tau > 0.06$ s, so the loop is self correcting. At $\tau = 0.3$ s the fixed point is $B = 4.3$ with a cycle of 1.30 s.

Decimation also lengthens the map. At 0.167 s spacing 30 keyframes span 5.0 s, against about 1.2 s of keyframes in the estimator's window, so the window the mapper pays for is barely longer in time than the one it is meant to improve. At 0.3 s spacing it spans 9 s, and the inertial intervals stay at a tenth of the `local_mapper_vi_max_imu_span_s` cap of 3 s.

The redundancy criterion cannot do this thinning. On the same run `map_cull_select.csv` has `selected` and `capacity_rule` both 1 at the median, so every removal was the capacity rule taking the oldest keyframe, and the observer histogram shows 1141 landmarks with two observers against 418 with three, so almost no keyframe has nine tenths of its landmarks held by three others. The tracks this front end produces are too short for ORB-SLAM3's rule, which is why spacing is enforced at the input instead.

## 3. Architecture

### 3.1 Current architecture

`Controller::initialize` (`src/controller.cpp:145-240`) wires the components below. The caller's thread runs `Controller::TrackMonocular` and, with `useProducerConsumerArchitecture` false, the estimator inside it. The optical flow thread, the mapping thread running `LocalMapper::MapLocally`, the pose processing thread when the producer consumer architecture is on, and the visualiser thread when the GUI is enabled run alongside.

```
 camera ──GrabImage──► OF input_queue ──► [Optical flow thread] ──► vision_data_queue ─┐
 IMU ─────GrabIMU────► imu_data_queue ─────────────────────────────────────────────────┤
                                                                                        ▼
                                                [VIO, caller thread] SqrtKeypointVioEstimator
                                                  ProcessFrame → measure → optimize_and_marg
                      ┌───────────────────────────┼────────────────────────┬──────────────────┐
                      ▼                           ▼                        ▼                  ▼
       out_marg_queue = local_map_input_queue_  mpKFOutputQueue =        out_state_queue   out_vis_queue
       MargData, capacity 10                    local_map_kf_queue_
                      │                         Keyframe, capacity 100
                      ▼                           ▼
              [Mapping thread] LocalMapper::MapLocally   (NfrMapper : ScBundleAdjustmentBase<double>)
                CatchUpGravityScale ◄── GravityScaleCorrectionLog (written by the VIO)
                IngestKeyframe (pose), IngestMargData (NFR factors)
                detect_keypoints, match_stereo, MatchLocal, build_tracks, setup_opt
                CullRedundantKeyframes, optimize, filterOutliers, optimize
                      │                           │
                      ▼                           ▼
          QueuePoseUpdates → mvpLocalMapPoses   out_vis_queue (GUI)
          → relative pose residuals in the VIO's optimize
```

| Item | Where |
|---|---|
| Keyframe | `include/basalt/utils/imu_types.h:493-502`, timestamp, pose, optical flow, epoch |
| Publication | `SqrtKeypointVioEstimator::PublishKeyframe`, `src/vi_estimator/sqrt_keypoint_vio.cpp:2394-2419` |
| Per frame preintegration | `:403-468`, discarded at marginalisation |
| Mapper chain | `LocalMapper : NfrMapper : ScBundleAdjustmentBase<double>` |
| Mapper consumers | `Controller`, `src/basalt_slam.cpp:252-270`, `src/visualisation/visualiser.cpp:26,57` |
| `NfrMapper` consumers | `src/mapper.cpp`, `src/mapper_sim.cpp`, `src/mapper_sim_naive.cpp`, offline |

### 3.2 Proposed architecture

```
BundleAdjustmentBase<double>                    MapperBase<double>   (new)
  ├─ ScBundleAdjustmentBase<double>               front end, track building, landmark setup,
  │    └─ NfrMapper ───────────── also ◄───────── culling, lifecycle and the MapLocally loop,
  │         └─ LocalMapper   (NFR steps)          with six virtual steps; reaches the map
  └─ SqrtBundleAdjustmentBase<double>             through Ba()
       ├─ SqrtKeypointVioEstimator (unchanged)          ▲
       └─ LocalMapperVI  (VI steps) ──── also ──────────┘
```

`MapperBase` derives from nothing. It reaches keyframes, landmarks and calibration through one pure virtual accessor, `Ba()`, which each mapper implements as `return *this`, so there is no diamond. Keyframe lookups search both `frame_poses` and `frame_states`, which lets one body serve the pose only `LocalMapper` and the full state `LocalMapperVI`.

The thread set is unchanged. The data flow changes as marked.

```
 [VIO] ProcessFrame records each integrated sample            (new, only when a mapper is wired)
       PublishKeyframe adds state, predecessor and samples     (changed)
       and publishes every local_mapper_kf_max_interval_s     (new, 0 disables)
          │ local_map_kf_queue_                    out_marg_queue wired only for NFR (changed)
          ▼
 [Mapping thread] mpMapper->MapLocally()                       (MapperBase, moved)
   local_mapper_type VI  → LocalMapperVI   (default)
   local_mapper_type NFR → LocalMapper     unchanged steps
      AddKeyframeState      frame_states[t], inertial factor from the predecessor
      IsCullable            merged interval at most local_mapper_vi_max_imu_span_s
      RemoveKeyframeState   merge the two intervals, integrate again
      OptimiseMap           reintegrate stale, Optimise, filterOutliers, Optimise
   CatchUpGravityScale and the epoch carry as today, for both mappers
          │                                  │
          ▼                                  ▼
   QueuePoseUpdates (poses of frame_states)  out_vis_queue (GUI)
```

### 3.3 Pros and cons

| Aspect | `LocalMapper` (NFR) | `LocalMapperVI` |
|---|---|---|
| Scale, gravity, biases, velocities | inherited, not refined | estimated over the window |
| Input | keyframes and every marginalisation packet | keyframes only |
| Old keyframes | dropped | dropped, fixation moves to the new oldest |
| Interior culls | drop the keyframe | drop it and merge its inertial intervals exactly |
| Feedback to the window | the window's own history | an independent inertial estimate over a longer window, sharing raw samples with the window |
| Cost per cycle | $6N$ columns, normal equations | $15N$ columns, 450 at $N = 30$, landmark blocks stored densely across all columns |
| Code | unchanged behaviour | one new class, shared base by moving existing code |
| Gravity and scale corrections | applied | applied, a wrong correction is written into the map until its inertial factors pull it back (§2.5) |
| Risks | none new | memory of dense landmark blocks, timing |

## 4. Implementation plan

Five changes, each compiling and testable alone. Changes 1 and 4 alter no behaviour. Change 2 adds keys that nothing reads until Changes 3 and 5. Change 3 publishes extra mapper keyframes at its default of 0.5 s, which leaves the estimator's estimation untouched. Change 5 makes `LocalMapperVI` the default mapper, the only change that alters the default pipeline.

The in container gate is the syntax check of `/ws/skills/cpp-syntax-check-tooling.md`. On 2026-11-23 the container had `g++` 12.2 and the vendored Eigen, but no `cmake`, `ninja`, ROS, OpenCV headers or `GL/glew.h`, so builds, unit tests and replays run on the host.

### 4.1 Change 1. Inertial payload on the keyframe

Need. The mapper builds a keyframe to keyframe factor from raw samples and starts each keyframe at the estimator's velocity and biases.

Design. The estimator appends every sample it integrates to `mvpKfImuSamples`, at both `integrate` call sites, only when a mapper queue is wired. `PublishKeyframe` swaps the buffer into the keyframe before its early returns on a failed lookup, so a committed keyframe always consumes it, and records the predecessor's timestamp. If the lookup ever fails, the next keyframe's samples begin after a gap, and the mapper detects the gap because the predecessor is not the keyframe it expects (Change 5).

```diff
--- a/include/basalt/utils/imu_types.h
+++ b/include/basalt/utils/imu_types.h
@@ -497,6 +497,13 @@
     PoseStateWithLin<double> pose;
     OpticalFlowResult::Ptr opt_flow_res;
     int64_t mGsEpoch = 0;
+    // Full state at timestamp, in the epoch mGsEpoch.
+    PoseVelBiasState<double> mState;
+    // Timestamp of the previously published keyframe, -1 for the first.
+    int64_t mPrevKfTNs = -1;
+    // Calibrated samples the estimator integrated over (mPrevKfTNs,
+    // timestamp], in order, the last one stretched to timestamp.
+    std::vector<ImuData<double>> mvImuSamples;
 
     EIGEN_MAKE_ALIGNED_OPERATOR_NEW
 };
--- a/include/basalt/vi_estimator/sqrt_keypoint_vio.h
+++ b/include/basalt/vi_estimator/sqrt_keypoint_vio.h
@@ -315,6 +315,9 @@
     bool take_kf;
     // Raised where the keyframe is committed, cleared by PublishKeyframe.
     bool mpIsCurrentFrameKF = false;
+    // Samples integrated since the last keyframe published to the mapper.
+    std::vector<ImuData<double>> mvpKfImuSamples;
+    int64_t mpLastPublishedKfTNs = -1;
 
     struct GsAnchor {
         Vec3 dir;
--- a/src/vi_estimator/sqrt_keypoint_vio.cpp
+++ b/src/vi_estimator/sqrt_keypoint_vio.cpp
@@ -427,6 +427,9 @@
         if (imuAhead) {
             while (imuData->t_ns <= curr_frame->t_ns) {
                 meas->integrate(*imuData, this->mpAccelCov, this->mpGyroCov);
+                if (this->mpKFOutputQueue)
+                    mvpKfImuSamples.push_back(
+                        imuData->template cast<double>());
                 mvpStationaryWindow.push_back(
                     {imuData->t_ns, imuData->accel, imuData->gyro});
                 while (!mvpStationaryWindow.empty() &&
@@ -464,6 +467,8 @@
             int64_t tmp = imuData->t_ns;
             imuData->t_ns = curr_frame->t_ns;
             meas->integrate(*imuData, this->mpAccelCov, this->mpGyroCov);
+            if (this->mpKFOutputQueue)
+                mvpKfImuSamples.push_back(imuData->template cast<double>());
             imuData->t_ns = tmp;
         }
 
@@ -2396,6 +2401,8 @@
     mpIsCurrentFrameKF = false;
 
     if (!this->mpKFOutputQueue) return;
+    std::vector<ImuData<double>> vSamples;
+    vSamples.swap(mvpKfImuSamples);
 
     const auto it_state = frame_states.find(last_state_t_ns);
     const auto it_flow = prev_opt_flow_res.find(last_state_t_ns);
@@ -2413,6 +2420,10 @@
     if (this->mGsCorrectionLog) {
         kf->mGsEpoch = this->mGsCorrectionLog->LatestEpoch();
     }
+    kf->mState = it_state->second.getState().template cast<double>();
+    kf->mPrevKfTNs = mpLastPublishedKfTNs;
+    kf->mvImuSamples = std::move(vSamples);
+    mpLastPublishedKfTNs = last_state_t_ns;
 
     this->mpKFOutputQueue->push(kf);
 }
```

Backwards compatibility. No estimator state or residual changes, and `LocalMapper::IngestKeyframe` ignores the new fields. Executables that wire no mapper (`vio.cpp`, `vio_sim.cpp`, `rs_t265_vio.cpp`) never fill the buffer. One interval at 200 Hz and 1 s holds 200 samples of 56 bytes.

Validation. Syntax check passed for `sqrt_keypoint_vio.cpp`. On a replay, log per keyframe the sample count and check that the first sample is later than `mPrevKfTNs` and the last equals `timestamp`.

### 4.2 Change 2. Configuration keys

Need. Five keys used by the later changes, all added at once so every configuration source is edited once. A missing key is fatal (`context/vio_config_json.md`).

Design. `LocalMapperType` is an enum serialised by name through `magic_enum`, as `LinearizationType` is. The keys are appended after `local_mapper_filter_outlier_threshold` in `serialize`, in all seven `data/*config*.json` files with identical values, and in `data/iccv21/basalt_batch_config.toml`. One JSON file and the TOML file are shown, the other six JSON hunks are identical.

```diff
--- a/include/basalt/utils/vio_config.h
+++ b/include/basalt/utils/vio_config.h
@@ -41,6 +41,8 @@
 
 enum class LinearizationType { ABS_QR, ABS_SC, REL_SC };
 
+enum class LocalMapperType { NFR, VI };
+
 struct VioConfig {
     VioConfig();
     void load(const std::string& filename);
@@ -219,6 +221,18 @@
     size_t local_mapper_max_cull_per_pass;
     int local_mapper_opt_iterations;
     double local_mapper_filter_outlier_threshold;
+    // VI selects the visual inertial mapper, NFR the non linear factor
+    // recovery mapper.
+    LocalMapperType local_mapper_type;
+    // A frame is published to the mapper once this many seconds have passed
+    // since the last published keyframe, 0 disables.
+    double local_mapper_kf_max_interval_s;
+    // Longest inertial interval a cull of the visual inertial mapper may
+    // create by merging two intervals.
+    double local_mapper_vi_max_imu_span_s;
+    // Gyroscope bias change, in rad/s, beyond which an inertial factor of the
+    // visual inertial mapper is integrated again.
+    double local_mapper_vi_reintegrate_bg_thresh;
 };
 
 }  // namespace basalt
--- a/src/utils/vio_config.cpp
+++ b/src/utils/vio_config.cpp
@@ -154,6 +154,10 @@
   local_mapper_max_cull_per_pass = 2;
   local_mapper_opt_iterations = 5;
   local_mapper_filter_outlier_threshold = 3.0;
+  local_mapper_type = LocalMapperType::VI;
+  local_mapper_kf_max_interval_s = 0.5;
+  local_mapper_vi_max_imu_span_s = 3.0;
+  local_mapper_vi_reintegrate_bg_thresh = 0.01;
 }
 
 void VioConfig::save(const std::string& filename) {
@@ -205,6 +209,27 @@
 }
 
 template <class Archive>
+std::string save_minimal(const Archive& ar,
+                         const basalt::LocalMapperType& local_mapper_type) {
+  UNUSED(ar);
+  return std::string(magic_enum::enum_name(local_mapper_type));
+}
+
+template <class Archive>
+void load_minimal(const Archive& ar, basalt::LocalMapperType& local_mapper_type,
+                  const std::string& name) {
+  UNUSED(ar);
+  auto type = magic_enum::enum_cast<basalt::LocalMapperType>(name);
+  if (type.has_value()) {
+    local_mapper_type = type.value();
+  } else {
+    std::cerr << "Could not find the LocalMapperType for " << name
+              << std::endl;
+    std::abort();
+  }
+}
+
+template <class Archive>
 void serialize(Archive& ar, basalt::VioConfig& config) {
   ar(CEREAL_NVP(config.optical_flow_type));
   ar(CEREAL_NVP(config.optical_flow_detection_grid_size));
@@ -312,5 +337,9 @@
   ar(CEREAL_NVP(config.local_mapper_max_cull_per_pass));
   ar(CEREAL_NVP(config.local_mapper_opt_iterations));
   ar(CEREAL_NVP(config.local_mapper_filter_outlier_threshold));
+  ar(CEREAL_NVP(config.local_mapper_type));
+  ar(CEREAL_NVP(config.local_mapper_kf_max_interval_s));
+  ar(CEREAL_NVP(config.local_mapper_vi_max_imu_span_s));
+  ar(CEREAL_NVP(config.local_mapper_vi_reintegrate_bg_thresh));
 }
 }  // namespace cereal
--- a/data/euroc_config.json
+++ b/data/euroc_config.json
@@ -97,6 +97,10 @@
         "config.local_mapper_min_observed_for_cull": 30,
         "config.local_mapper_max_cull_per_pass": 2,
         "config.local_mapper_opt_iterations": 5,
-        "config.local_mapper_filter_outlier_threshold": 3.0
+        "config.local_mapper_filter_outlier_threshold": 3.0,
+        "config.local_mapper_type": "VI",
+        "config.local_mapper_kf_max_interval_s": 0.5,
+        "config.local_mapper_vi_max_imu_span_s": 3.0,
+        "config.local_mapper_vi_reintegrate_bg_thresh": 0.01
     }
 }
--- a/data/iccv21/basalt_batch_config.toml
+++ b/data/iccv21/basalt_batch_config.toml
@@ -107,6 +107,10 @@
 "config.local_mapper_max_cull_per_pass" = 2
 "config.local_mapper_opt_iterations" = 5
 "config.local_mapper_filter_outlier_threshold" = 3.0
+"config.local_mapper_type" = "VI"
+"config.local_mapper_kf_max_interval_s" = 0.5
+"config.local_mapper_vi_max_imu_span_s" = 3.0
+"config.local_mapper_vi_reintegrate_bg_thresh" = 0.01
 
 # which executable to run
 [batch_run]
```

| Key | Default | Read by |
|---|---|---|
| `local_mapper_type` | `VI` | `Controller::initialize`, Change 5 |
| `local_mapper_kf_max_interval_s` | 0.3 | `PublishKeyframe`, Change 3 |
| `local_mapper_vi_max_imu_span_s` | 3.0 | `LocalMapperVI::IsCullable`, Change 5 |
| `local_mapper_vi_reintegrate_bg_thresh` | 0.01 | `LocalMapperVI::ReintegrateStale`, Change 5 |
| `local_mapper_vi_kf_min_interval_s` | 0.3 | `LocalMapperVI::AcceptKeyframe`, Change 6 |

Backwards compatibility. Inert until read. Every file loads, checked with Python `json` on all seven files. Setting `local_mapper_type` to `NFR` and `local_mapper_kf_max_interval_s` to 0.0 in a file restores today's pipeline exactly once all five changes land.

Validation. Syntax check passed for `vio_config.cpp`. Load each file with `VioConfig::load` on the host.

### 4.3 Change 3. Bounded interval between mapper keyframes

Need. In hover the estimator takes no keyframe for many seconds (`src/vi_estimator/sqrt_keypoint_vio.cpp:735-739`), which yields one long inertial factor whose first order bias correction is poor (§2.3.2 Step 3). ORB-SLAM3 inserts an inertial keyframe after 0.5 s regardless (`../../orb_slam3/src/Tracking.cc:3210`).

Design. A frame is published to the mapper, without joining the estimator's keyframe set, when `local_mapper_kf_max_interval_s` has passed since the last publication. Only `PublishKeyframe` changes, so the estimator's own estimation is untouched. Redundant hover keyframes are later merged by culling up to `local_mapper_vi_max_imu_span_s`.

```diff
--- a/src/vi_estimator/sqrt_keypoint_vio.cpp
+++ b/src/vi_estimator/sqrt_keypoint_vio.cpp
@@ -2397,7 +2397,14 @@
 // marginalisation so the pose shipped is the jointly optimised one.
 template <class Scalar_>
 void SqrtKeypointVioEstimator<Scalar_>::PublishKeyframe() {
-    if (!mpIsCurrentFrameKF) return;
+    // A frame is also published, without joining the estimator's keyframes,
+    // once local_mapper_kf_max_interval_s has passed since the last one.
+    const bool due =
+        config.local_mapper_kf_max_interval_s > 0 &&
+        mpLastPublishedKfTNs >= 0 &&
+        double(last_state_t_ns - mpLastPublishedKfTNs) * 1e-9 >=
+            config.local_mapper_kf_max_interval_s;
+    if (!mpIsCurrentFrameKF && !due) return;
     mpIsCurrentFrameKF = false;
 
     if (!this->mpKFOutputQueue) return;
```

Backwards compatibility. The default 0.3 is chosen for `LocalMapperVI`, below ORB-SLAM3's 0.5 s and matching the spacing of Change 6. The estimator's own keyframes, marginalisation and output are unchanged, since only publication to the mapper is affected. With the NFR mapper the extra keyframes carry no marginalisation packet and so no NFR factor, so a configuration selecting `NFR` should set 0.0, which reproduces today's publication.

Validation. A hover replay with 0.5 shows mapper keyframes at least every 0.5 s in `map_cycle_timing.csv`.

### 4.4 Change 4. `MapperBase`

Need. `LocalMapperVI` must reuse the front end, track building, landmark setup, culling and thread loop that today live in `NfrMapper` and `LocalMapper`, which a square root estimator cannot inherit.

Design. The code moves into `MapperBase<Scalar_>`, explicitly instantiated for `double` only. The moved bodies are verbatim except for four mechanical rewrites and six call sites that become virtual steps.

| Rewrite | Reason |
|---|---|
| `lmdb`, `calib` become `Ba().lmdb`, `Ba().calib` | the map lives in the derived class |
| `frame_poses.count(t)`, `.at(t).getPose()`, `.size()`, iteration and `rbegin()` become `HasKeyframe`, `KeyframePose`, `NumKeyframes`, `KeyframeIds`, `LatestKeyframeTNs` | they search both `frame_poses` and `frame_states` |
| `triangulate` becomes `BundleAdjustmentBase<Scalar_>::triangulate` | static member of the map's base |
| `build_tracks`, `setup_opt` become `BuildTracksLocal`, `SetupLocalLandmarks` | `NfrMapper`'s offline methods of the same names would otherwise hide them |

| Virtual step | `LocalMapper` body, from today's code |
|---|---|
| `AddKeyframeState` | the `frame_poses` write of `IngestKeyframe` |
| `IngestAuxiliaryInputs` | the marginalisation queue drain of `MapLocally` |
| `IsCullable` | default true |
| `RemoveKeyframeState` | Steps 3 and 4 of `CullRedundantKeyframes`, factor pruning and `frame_poses.erase` |
| `OptimiseMap` | the two `optimize` calls and `filterOutliers` of `MapLocally` |
| `ApplyGravityScaleCorrection` | today's body, unchanged |

`NfrMapper` gains `MapperBase<double>` as a second base, implements `Ba()`, and loses the front end members and the three methods that moved. `NfrMapper::match_all`, `build_tracks`, `setup_opt`, `optimize` and the factor extraction stay, since they are its offline algorithm. The no-op defaults of the virtual steps keep `NfrMapper` concrete without running any of the pipeline.

The two keyframe helpers `HasKeyframe` and `KeyframePose` reduce to the expressions they replace whenever `frame_states` is empty, which it always is in `NfrMapper` and `LocalMapper`. `KeyframePose` uses `BundleAdjustmentBase::getPoseStateWithLin` (`include/basalt/vi_estimator/ba_base.h:150`), which already searches both maps.

`include/basalt/vi_estimator/mapper_base.h`, new.

```cpp
#pragma once

#include <tbb/concurrent_queue.h>

#include <atomic>
#include <functional>
#include <memory>
#include <set>
#include <thread>

#include "basalt/hash_bow/hash_bow.h"
#include "basalt/utils/common_types.h"
#include "basalt/utils/imu_types.h"
#include "basalt/utils/logger.h"
#include "basalt/utils/tracks.h"
#include "basalt/utils/vio_config.h"
#include "basalt/vi_estimator/ba_base.h"
#include "basalt/visualisation/utils.h"

namespace basalt {

// Keyframe driven mapping shared by every mapper. The map itself, keyframe
// states and landmarks, lives in the bundle adjustment base that Ba() returns.
template <class Scalar_>
class MapperBase {
public:
    using Scalar = Scalar_;
    using PoseUpdateCallback = std::function<void(
        const Eigen::aligned_map<int64_t, PoseStateWithLin<double>>&,
        int64_t)>;

    MapperBase(const VioConfig& config, const Logger::Ptr& logger);
    virtual ~MapperBase() = default;

    virtual BundleAdjustmentBase<Scalar>& Ba() = 0;
    virtual const BundleAdjustmentBase<Scalar>& Ba() const = 0;

    // Keyframes are the union of frame_poses and frame_states.
    bool HasKeyframe(int64_t t_ns) const;
    Sophus::SE3d KeyframePose(int64_t t_ns) const;
    std::vector<int64_t> KeyframeIds() const;
    size_t NumKeyframes() const;
    int64_t LatestKeyframeTNs() const;
    Eigen::aligned_map<int64_t, PoseStateWithLin<double>> KeyframePoses() const;

    // ── Lifecycle ───────────────────────────────────────────────────
    void Initialise();
    void Stop();
    void SetKFInputQueue(tbb::concurrent_bounded_queue<Keyframe::Ptr>* queue);
    void SetVIOPoseUpdateCallback(PoseUpdateCallback cb);
    void SetGravityScaleCorrectionLog(GravityScaleCorrectionLog::Ptr log);

    // ── Pipeline ────────────────────────────────────────────────────
    void MapLocally();  // thread entry point
    void IngestKeyframe(Keyframe::Ptr& kf);
    void MatchLocal();
    void BuildTracksLocal();
    void SetupLocalLandmarks();
    void CullRedundantKeyframes();
    void CollectNewKeyframesAfterMatching();

    void detect_keypoints();
    void detect_timestamp_keypoints(int64_t frame_id,
                                    OpticalFlowInput::Ptr data);
    // Feature matching and inlier filtering for stereo pairs with known pose
    void match_stereo();

    // ── Mapper specific steps ───────────────────────────────────────
    // Stores a new keyframe, with the similarity carrying it to the map's
    // epoch, or nullptr when none applies.
    virtual void AddKeyframeState(const Keyframe& /*kf*/,
                                  const GravityScaleCorrectionLog::Entry*
                                  /*carry*/) {}
    // Consumes inputs other than keyframes and returns how many it took.
    virtual int IngestAuxiliaryInputs(bool& /*nullReceived*/) { return 0; }
    // Whether a keyframe may be culled while the keyframes in alive remain.
    virtual bool IsCullable(int64_t /*t_ns*/,
                            const std::set<int64_t>& /*alive*/) const {
        return true;
    }
    virtual void RemoveKeyframeState(int64_t /*t_ns*/) {}
    // Optimises the map and reports the time spent in each of its steps.
    virtual void OptimiseMap(double& /*optimise1Seconds*/,
                             double& /*filterOutliersSeconds*/,
                             double& /*optimise2Seconds*/) {}
    virtual void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& /*correction*/) {}

    // A null pointer means the mapper assembles no snapshot, so the GUI tap
    // costs nothing. This mirrors the contract of
    // VioEstimatorBase::out_vis_queue exactly. The name is kept un-prefixed for
    // API symmetry with the VIO hook.
    tbb::concurrent_bounded_queue<LocalMapperVisualizationData::Ptr>*
        out_vis_queue = nullptr;

    std::unordered_map<int64_t, OpticalFlowInput::Ptr> img_data;
    Corners feature_corners;
    Matches feature_matches;
    FeatureTracks feature_tracks;

    // Base-pointer to allow LocalMapper to swap in a HashBowStl<256> instance
    // for single-threaded incremental mapping. NfrMapper's constructor still
    // assigns a HashBow<256> (TBB-backed) by default to preserve the offline
    // mapper's concurrent-insertion semantics.
    std::shared_ptr<HashBowBase<256>> hash_bow_database;

    VioConfig config;
    bool mpVioDebugMode;
    Logger::Ptr mpLogger;

    // The eight members up to mpFilterOutlierThreshold are assigned from the
    // local_mapper_* fields of the VioConfig in the constructor.
    size_t mpMaxLocalMapSize;
    size_t mpMinLocalMapSize;
    size_t mpMinRedundantObservers;  // ORB-SLAM3 thObs
    double mpCullRedundancyThresh;   // ORB-SLAM3 redundant_th, monocular
    size_t mpMinObservedForCull;     // anchors below this are exempt
    size_t mpMaxCullPerPass;         // bound the blast radius
    int mpOptIterations;
    double mpFilterOutlierThreshold;
    int mpFilterMinObs = 2;
    double mpMaxInvDist = 2.0;
    double mpMaxCosParallax = 0.9998;
    size_t mpLocalMatchNeighbours = 5;

    std::set<int64_t> mpNewKeyframesForTracking;

    // Stores std::shared_ptr<MatchData> (mirroring the Matches typedef) so
    // copies between feature_matches and this map are pointer-copies, and so
    // the over-aligned Sophus::SE3d inside MatchData is never embedded inside
    // an STL node either.
    std::unordered_map<std::pair<TimeCamId, TimeCamId>,
                       std::shared_ptr<MatchData>,
                       std::hash<std::pair<TimeCamId, TimeCamId>>>
        mpLatestKeyframesMatches;

    TrackBuilder mpTrackBuilder;
    bool mpIsTrackBuilderInitialised = false;
    std::set<TrackId> mpRetiredTrackIds;

    std::atomic<bool> mpStopLocalMapping{false};
    std::atomic<bool> mpIsKFInputQueueSet{false};
    std::thread mpLocalMappingThread;

protected:
    tbb::concurrent_bounded_queue<Keyframe::Ptr>* mpKFInputQueue = nullptr;
    PoseUpdateCallback mpVioPoseUpdateCallback;
    GravityScaleCorrectionLog::Ptr mpGsLog;
    int64_t mpMapGsEpoch = 0;

    void CatchUpGravityScale();
    bool SelectKeyframesToCull(std::vector<int64_t>& keyframesToCull);

    // Deprected
    ObservedByFrameMap BuildObservedSets() const;

    // Deprecated
    CovisMatrix BuildCovisibilityMatrix(const ObservedByFrameMap& seen) const;

    double RedundancyScore(int64_t kf, const ObservedByFrameMap& seen,
                           const std::set<int64_t>& alive,
                           size_t& nObservedOut) const;
    int64_t FindBestRehostKf(int64_t culled_kf, TrackId lm_id,
                             const std::set<int64_t>& candidates);
    void RehostLandmark(TrackId lm_id, int64_t culled_kf, int64_t new_host_kf);
};

}  // namespace basalt
```

`src/vi_estimator/mapper_base.cpp`, new. The constructor and keyframe helpers come first, then the moved bodies.

```cpp
#include "basalt/vi_estimator/mapper_base.h"

#include <basalt/hash_bow/hash_bow.h>
#include <basalt/utils/keypoints.h>
#include <tbb/concurrent_vector.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <basalt/camera/stereographic_param.hpp>
#include <chrono>
#include <iostream>

namespace basalt {

template <class Scalar_>
MapperBase<Scalar_>::MapperBase(const VioConfig& config,
                                const Logger::Ptr& logger)
    : config(config),
      mpVioDebugMode(config.vio_debug),
      mpLogger(logger ? logger : Logger::Disabled()) {
    mpMaxLocalMapSize = config.local_mapper_max_local_map_size;
    mpMinLocalMapSize = config.local_mapper_min_local_map_size;
    mpMinRedundantObservers = config.local_mapper_min_redundant_observers;
    mpCullRedundancyThresh = config.local_mapper_cull_redundancy_thresh;
    mpMinObservedForCull = config.local_mapper_min_observed_for_cull;
    mpMaxCullPerPass = config.local_mapper_max_cull_per_pass;
    mpOptIterations = config.local_mapper_opt_iterations;
    mpFilterOutlierThreshold = config.local_mapper_filter_outlier_threshold;
}

template <class Scalar_>
bool MapperBase<Scalar_>::HasKeyframe(int64_t t_ns) const {
    return Ba().frame_poses.count(t_ns) > 0 ||
           Ba().frame_states.count(t_ns) > 0;
}

template <class Scalar_>
Sophus::SE3d MapperBase<Scalar_>::KeyframePose(int64_t t_ns) const {
    return Ba().getPoseStateWithLin(t_ns).getPose();
}

template <class Scalar_>
std::vector<int64_t> MapperBase<Scalar_>::KeyframeIds() const {
    std::vector<int64_t> vIds;
    vIds.reserve(NumKeyframes());
    for (const auto& kv : Ba().frame_poses) vIds.push_back(kv.first);
    for (const auto& kv : Ba().frame_states) vIds.push_back(kv.first);
    std::sort(vIds.begin(), vIds.end());
    return vIds;
}

template <class Scalar_>
size_t MapperBase<Scalar_>::NumKeyframes() const {
    return Ba().frame_poses.size() + Ba().frame_states.size();
}

template <class Scalar_>
int64_t MapperBase<Scalar_>::LatestKeyframeTNs() const {
    int64_t t = 0;
    if (!Ba().frame_poses.empty()) t = Ba().frame_poses.rbegin()->first;
    if (!Ba().frame_states.empty())
        t = std::max(t, Ba().frame_states.rbegin()->first);
    return t;
}

template <class Scalar_>
Eigen::aligned_map<int64_t, PoseStateWithLin<double>>
MapperBase<Scalar_>::KeyframePoses() const {
    Eigen::aligned_map<int64_t, PoseStateWithLin<double>> poses(
        Ba().frame_poses.begin(), Ba().frame_poses.end());
    for (const auto& [t_ns, state] : Ba().frame_states)
        poses[t_ns] = PoseStateWithLin<double>(t_ns, state.getState().T_w_i);
    return poses;
}

template <class Scalar_>
void MapperBase<Scalar_>::detect_timestamp_keypoints(int64_t frame_id,
                                           OpticalFlowInput::Ptr data) {
    for (size_t i = 0; i < data->img_data.size(); i++) {
        TimeCamId tcid(frame_id, i);
        KeypointsData& kd = feature_corners[tcid];

        if (!data->img_data[i].img.get()) continue;

        const Image<const uint16_t> img =
            data->img_data[i].img->Reinterpret<const uint16_t>();

        detectKeypointsMapping(img, kd, config.mapper_detection_num_points);
        computeAngles(img, kd, true);
        computeDescriptors(img, kd);

        std::vector<bool> success;
        Ba().calib.intrinsics[tcid.cam_id].unproject(kd.corners, kd.corners_3d,
                                                success);

        hash_bow_database->compute_bow(kd.corner_descriptors, kd.hashes,
                                       kd.bow_vector);

        hash_bow_database->add_to_database(tcid, kd.bow_vector);

        // std::cout << "bow " << kd.bow_vector.size() << " desc
        // "
        //          << kd.corner_descriptors.size() <<
        //          std::endl;
    }
}

template <class Scalar_>
void MapperBase<Scalar_>::detect_keypoints() {
    std::vector<int64_t> keys;
    for (const auto& kv : img_data) {
        if (HasKeyframe(kv.first)) {
            keys.emplace_back(kv.first);
        }
    }

    auto t1 = std::chrono::high_resolution_clock::now();

    // parallelisation removed due to crash because of invalid update of
    // `HashBowStl::inverted_index` from two threads
    for (size_t j = 0; j != keys.size(); ++j) {
        auto kv = img_data.find(keys[j]);
        if (kv->second.get()) {
            detect_timestamp_keypoints(kv->first, kv->second);
        }
    }

    auto t2 = std::chrono::high_resolution_clock::now();

    auto elapsed1 =
        std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);

    int cornersTotal = 0;
    int64_t detectTNs = 0;
    for (const int64_t key : keys) {
        if (key > detectTNs) detectTNs = key;
        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); cam++) {
            const auto it = feature_corners.find(TimeCamId(key, cam));
            if (it != feature_corners.end())
                cornersTotal += int(it->second.corners.size());
        }
    }

    mpLogger->AddMapperDetect(detectTNs, int(keys.size()),
                             elapsed1.count() * 1e-6, cornersTotal);
    // mpLogger->PrintMapperDetect();
}

template <class Scalar_>
void MapperBase<Scalar_>::match_stereo() {
    // Pose of camera 1 (right) w.r.t camera 0 (left)
    const Sophus::SE3d T_0_1 =
        Ba().calib.T_i_c[0].inverse() * Ba().calib.T_i_c[1];

    // Essential matrix
    Eigen::Matrix4d E;
    computeEssential(T_0_1, E);

    int64_t stereoTNs = 0;
    for (const auto& kv : img_data)
        if (kv.first > stereoTNs) stereoTNs = kv.first;

    int num_matches = 0;
    int num_inliers = 0;

    for (const auto& kv : img_data) {
        const TimeCamId tcid1(kv.first, 0), tcid2(kv.first, 1);

        MatchData md;
        md.T_i_j = T_0_1;

        // TODO The following statements assume that the keypoints are present
        // in feature_corners. Ensure that the following processing only occurs
        // when the keypoint data is valid.
        const KeypointsData& kd1 = feature_corners[tcid1];
        const KeypointsData& kd2 = feature_corners[tcid2];

        matchDescriptors(kd1.corner_descriptors, kd2.corner_descriptors,
                         md.matches, config.mapper_max_hamming_distance,
                         config.mapper_second_best_test_ratio);

        num_matches += md.matches.size();

        findInliersEssential(kd1, kd2, E, 1e-3, md);

        if (md.inliers.size() > 16) {
            num_inliers += md.inliers.size();
            feature_matches[std::make_pair(tcid1, tcid2)] =
                std::allocate_shared<MatchData>(
                    Eigen::aligned_allocator<MatchData>{}, md);
        }
    }

    mpLogger->AddMapperStereo(stereoTNs, int(img_data.size()), num_matches,
                             num_inliers);
    // mpLogger->PrintMapperStereo();
}

template <class Scalar_>
void MapperBase<Scalar_>::Stop() {
    std::cout << "inside stop function" << std::endl;
    mpStopLocalMapping = true;
    if (mpLocalMappingThread.joinable()) {
        std::cout << "attempting to stop" << std::endl;
        mpLocalMappingThread.join();
        std::cout << "able to stop local mapping thread" << std::endl;
    }
    mpTrackBuilder.ResetTrackId();
    std::cout << "track builder ID reset and mapper stopped" << std::endl;
}

template <class Scalar_>
void MapperBase<Scalar_>::Initialise() {
    mpStopLocalMapping = false;
    mpIsTrackBuilderInitialised = false;
    mpRetiredTrackIds.clear();
    mpNewKeyframesForTracking.clear();
    mpLatestKeyframesMatches.clear();

    // Spawn the mapping thread. It busy-waits in MapLocally until the queue
    // that drives it is wired (mpIsKFInputQueueSet == true).
    mpLocalMappingThread = std::thread(&MapperBase<Scalar_>::MapLocally, this);
}

template <class Scalar_>
void MapperBase<Scalar_>::SetKFInputQueue(
    tbb::concurrent_bounded_queue<Keyframe::Ptr>* queue) {
    mpKFInputQueue = queue;
    mpIsKFInputQueueSet = true;
}

template <class Scalar_>
void MapperBase<Scalar_>::SetVIOPoseUpdateCallback(PoseUpdateCallback cb) {
    mpVioPoseUpdateCallback = std::move(cb);
}

template <class Scalar_>
void MapperBase<Scalar_>::SetGravityScaleCorrectionLog(
    GravityScaleCorrectionLog::Ptr log) {
    mpGsLog = std::move(log);
}

template <class Scalar_>
void MapperBase<Scalar_>::CatchUpGravityScale() {
    if (!mpGsLog) return;

    const int64_t latest = mpGsLog->LatestEpoch();
    if (latest == mpMapGsEpoch) return;

    ApplyGravityScaleCorrection(mpGsLog->Between(mpMapGsEpoch, latest));
    mpMapGsEpoch = latest;
}

template <class Scalar_>
void MapperBase<Scalar_>::MapLocally() {
    // Wait until the driving queue is wired.
    while (!mpStopLocalMapping && !mpIsKFInputQueueSet) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    while (!mpStopLocalMapping) {
        auto t1 = std::chrono::high_resolution_clock::now();

        // Block on the first keyframe so the thread sleeps (zero CPU) when
        // idle, then try_pop any further keyframes that accumulated during the
        // last cycle.
        std::vector<Keyframe::Ptr> vKeyframes;
        bool nullReceived = false;
        Keyframe::Ptr kf;

        mpKFInputQueue->pop(kf);  // blocking — sleeps until VIO selects a KF
        if (!kf) {
            std::cout << "[Local Mapper] got shutdown sentinel" << std::endl;
            break;
        }
        vKeyframes.push_back(kf);

        // only processing one keyframe at at time
        // while (mpKFInputQueue->try_pop(kf)) {
        //     if (!kf) {
        //         nullReceived = true;
        //         break;
        //     }
        //     vKeyframes.push_back(kf);
        // }
        auto tStep = std::chrono::high_resolution_clock::now();
        const double queueWaitSeconds =
            std::chrono::duration<double>(tStep - t1).count();

        const int numKeyframes = int(vKeyframes.size());
        mpNewKeyframesForTracking.clear();
        mpLatestKeyframesMatches.clear();

        CatchUpGravityScale();

        for (Keyframe::Ptr& k : vKeyframes) {
            IngestKeyframe(k);
        }
        vKeyframes.clear();

        const int numMargPackets = IngestAuxiliaryInputs(nullReceived);

        for (auto it = img_data.begin(); it != img_data.end();) {
            if (mpNewKeyframesForTracking.count(it->first) == 0) {
                it = img_data.erase(it);
            } else
                ++it;
        }
        auto tEnd = std::chrono::high_resolution_clock::now();
        const double ingestSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        if (mpNewKeyframesForTracking.empty()) {
            if (nullReceived) break;
            continue;
        }

        tStep = std::chrono::high_resolution_clock::now();
        detect_keypoints();  // only touches img_data (now filtered)
        tEnd = std::chrono::high_resolution_clock::now();
        const double detectKeypointsSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        double matchStereoSeconds = 0.0;
        if (Ba().calib.T_i_c.size() > 1) {
            tStep = std::chrono::high_resolution_clock::now();
            match_stereo();  // inherited — writes to feature_matches
            tEnd = std::chrono::high_resolution_clock::now();
            matchStereoSeconds =
                std::chrono::duration<double>(tEnd - tStep).count();
        }

        tStep = std::chrono::high_resolution_clock::now();
        MatchLocal();  // BoW cross-frame matching for new KFs
        tEnd = std::chrono::high_resolution_clock::now();
        const double matchLocalSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        tStep = std::chrono::high_resolution_clock::now();
        CollectNewKeyframesAfterMatching();  // promote to
                                             // mpLatestKeyframesMatches
        tEnd = std::chrono::high_resolution_clock::now();
        const double collectNewKfsSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        tStep = std::chrono::high_resolution_clock::now();
        BuildTracksLocal();
        tEnd = std::chrono::high_resolution_clock::now();
        const double buildTracksSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        tStep = std::chrono::high_resolution_clock::now();
        SetupLocalLandmarks();
        tEnd = std::chrono::high_resolution_clock::now();
        const double setupOptSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        tStep = std::chrono::high_resolution_clock::now();
        CullRedundantKeyframes();
        tEnd = std::chrono::high_resolution_clock::now();
        const double cullSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        const int64_t cycleTNs = LatestKeyframeTNs();
        double optimize1Seconds = 0.0, filterOutliersSeconds = 0.0,
               optimize2Seconds = 0.0;
        OptimiseMap(optimize1Seconds, filterOutliersSeconds, optimize2Seconds);

        // Publish an immutable local-map snapshot for the GUI. This is the only
        // point in the cycle where the keyframes and lmdb are quiescent on the
        // mapping thread, so the copy is internally consistent and race-free.
        tStep = std::chrono::high_resolution_clock::now();
        if (out_vis_queue) {
            LocalMapperVisualizationData::Ptr vis_data =
                std::make_shared<LocalMapperVisualizationData>();
            vis_data->t_ns = LatestKeyframeTNs();
            Ba().template get_current_points<double>(vis_data->points,
                                                     vis_data->point_ids);
            vis_data->keyframes.reserve(NumKeyframes());
            for (const int64_t t : KeyframeIds())
                vis_data->keyframes.emplace_back(KeyframePose(t));
            mpLogger->AddMapPublish(
                vis_data->t_ns, int(vis_data->points.size()),
                int(vis_data->keyframes.size()), int(Ba().lmdb.numLandmarks()),
                int(Ba().lmdb.getHostKfs().size()));
            // mpLogger->PrintMapPublish();
            out_vis_queue->try_push(std::move(vis_data));  // never block mapper
        }
        tEnd = std::chrono::high_resolution_clock::now();
        const double publishVisSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        tStep = std::chrono::high_resolution_clock::now();
        if (mpVioPoseUpdateCallback) {
            mpVioPoseUpdateCallback(KeyframePoses(), mpMapGsEpoch);
        }
        tEnd = std::chrono::high_resolution_clock::now();
        const double poseUpdateCbSeconds =
            std::chrono::duration<double>(tEnd - tStep).count();

        const double totalSeconds =
            std::chrono::duration<double>(tEnd - t1).count();

        mpLogger->AddMapCycleTiming(
            cycleTNs, numKeyframes, numMargPackets, queueWaitSeconds,
            ingestSeconds, detectKeypointsSeconds, matchStereoSeconds,
            matchLocalSeconds, collectNewKfsSeconds, buildTracksSeconds,
            setupOptSeconds, cullSeconds, optimize1Seconds,
            filterOutliersSeconds, optimize2Seconds, publishVisSeconds,
            poseUpdateCbSeconds, totalSeconds);
        // mpLogger->PrintMapCycleTiming();

        // If the sentinel arrived mid-drain (alongside real data), we still
        // processed all data above — now shut down cleanly.
        if (nullReceived) break;
    }
}

template <class Scalar_>
void MapperBase<Scalar_>::IngestKeyframe(Keyframe::Ptr& kf) {
    if (!kf->opt_flow_res || !kf->opt_flow_res->input_images) return;

    const int64_t t_ns = kf->timestamp;
    if (HasKeyframe(t_ns)) return;

    if (mpGsLog && kf->mGsEpoch != mpMapGsEpoch) {
        const GravityScaleCorrectionLog::Entry carry =
            mpGsLog->Between(kf->mGsEpoch, mpMapGsEpoch);
        AddKeyframeState(*kf, &carry);
    } else {
        AddKeyframeState(*kf, nullptr);
    }
    img_data[t_ns] = kf->opt_flow_res->input_images;
    mpNewKeyframesForTracking.emplace(t_ns);
}

template <class Scalar_>
void MapperBase<Scalar_>::CollectNewKeyframesAfterMatching() {
    for (const auto& kv : feature_matches) {
        const auto& pair = kv.first;
        if (mpNewKeyframesForTracking.count(pair.first.frame_id) ||
            mpNewKeyframesForTracking.count(pair.second.frame_id)) {
            mpLatestKeyframesMatches[pair] = kv.second;
        }
    }
}

template <class Scalar_>
void MapperBase<Scalar_>::MatchLocal() {
    int neighbourPairs = 0;
    const int64_t matchTNs = mpNewKeyframesForTracking.empty()
                                 ? 0
                                 : *mpNewKeyframesForTracking.rbegin();
    std::vector<TimeCamId> keys;
    std::unordered_map<TimeCamId, size_t> id_to_key_idx;

    for (const auto& kv : feature_corners) {
        id_to_key_idx[kv.first] = keys.size();
        keys.push_back(kv.first);
    }

    auto t1 = std::chrono::high_resolution_clock::now();

    struct match_pair {
        size_t i;
        size_t j;
        double score;
    };

    tbb::concurrent_vector<match_pair> ids_to_match;

    tbb::blocked_range<size_t> keys_range(0, keys.size());
    auto compute_pairs = [&](const tbb::blocked_range<size_t>& r) {
        for (size_t i = r.begin(); i != r.end(); ++i) {
            const TimeCamId& tcid = keys[i];
            // Only query from new KFs — this is the key difference from
            // match_all.
            if (mpNewKeyframesForTracking.count(tcid.frame_id) > 0) {
                const KeypointsData& kd = feature_corners.at(tcid);

                std::vector<std::pair<TimeCamId, double>> results;

                hash_bow_database->querry_database(
                    kd.bow_vector, config.mapper_num_frames_to_match, results,
                    &tcid.frame_id);

                double best_score = 0.0;
                size_t above = 0;
                for (const auto& otcid_score : results) {
                    if (otcid_score.first.frame_id == tcid.frame_id) continue;
                    best_score = std::max(best_score, otcid_score.second);
                    const bool aboveThresh =
                        otcid_score.second >
                        config.mapper_frames_to_match_threshold;
                    mpLogger->AddMapBowCandidate(tcid.frame_id, tcid.frame_id,
                                                 otcid_score.first.frame_id,
                                                 otcid_score.second,
                                                 aboveThresh);
                    // mpLogger->PrintMapBowCandidate();
                    if (!aboveThresh) continue;
                    const auto idx_it = id_to_key_idx.find(otcid_score.first);
                    if (idx_it == id_to_key_idx.end()) continue;
                    ++above;
                    match_pair m;
                    m.i = i;
                    m.j = idx_it->second;
                    m.score = otcid_score.second;
                    ids_to_match.emplace_back(m);
                }

                mpLogger->AddMapBowQuery(
                    tcid.frame_id, tcid.frame_id, int(kd.corners.size()),
                    int(kd.corner_descriptors.size()),
                    int(kd.bow_vector.size()), int(results.size()), int(above),
                    best_score, config.mapper_frames_to_match_threshold);
                // mpLogger->PrintMapBowQuery();
            }
        }
    };

    tbb::parallel_for(keys_range, compute_pairs);

    // Temporal neighbours, added unconditionally. Bag-of-words retrieval is a
    // place-recognition mechanism and says nothing useful about the keyframes
    // immediately preceding the current one, which a local map already knows
    // are its neighbours. Relying on retrieval alone left track building
    // with no inputs. BoW Matching to be investigated later to ensure
    // appropriate number of matches are available
    {
        std::set<std::pair<size_t, size_t>> already;
        for (const auto& m : ids_to_match) already.emplace(m.i, m.j);

        std::vector<TimeCamId> vOlder;
        for (const auto& tcid : keys)
            if (mpNewKeyframesForTracking.count(tcid.frame_id) == 0)
                vOlder.push_back(tcid);
        std::sort(vOlder.begin(), vOlder.end(),
                  [](const TimeCamId& a, const TimeCamId& b) {
                      return a.frame_id > b.frame_id;  // newest first
                  });

        size_t nNeighbourPairs = 0;
        for (size_t i = 0; i < keys.size(); ++i) {
            if (mpNewKeyframesForTracking.count(keys[i].frame_id) == 0)
                continue;
            size_t taken = 0;
            for (const TimeCamId& other : vOlder) {
                if (taken >= mpLocalMatchNeighbours) break;
                if (other.frame_id >= keys[i].frame_id) continue;
                const size_t j = id_to_key_idx.at(other);
                ++taken;
                if (already.count({i, j})) continue;
                match_pair m;
                m.i = i;
                m.j = j;
                m.score = 0.0;  // not retrieved, admitted on adjacency
                ids_to_match.emplace_back(m);
                ++nNeighbourPairs;
            }
        }
        neighbourPairs = int(nNeighbourPairs);
    }

    auto t2 = std::chrono::high_resolution_clock::now();

    std::atomic<int> total_matched{0};

    tbb::blocked_range<size_t> range(0, ids_to_match.size());
    auto match_func = [&](const tbb::blocked_range<size_t>& r) {
        int matched = 0;

        for (size_t j = r.begin(); j != r.end(); ++j) {
            const TimeCamId& id1 = keys[ids_to_match[j].i];
            const TimeCamId& id2 = keys[ids_to_match[j].j];

            const KeypointsData& f1 = feature_corners[id1];
            const KeypointsData& f2 = feature_corners[id2];

            MatchData md;

            matchDescriptors(f1.corner_descriptors, f2.corner_descriptors,
                             md.matches, config.mapper_max_hamming_distance,
                             config.mapper_second_best_test_ratio);

            if (static_cast<int>(md.matches.size()) >
                config.mapper_min_matches) {
                matched++;
                findInliersRansac(f1, f2, config.mapper_ransac_threshold,
                                  config.mapper_min_matches, md,
                                  mpVioDebugMode);
            }

            mpLogger->AddMapPairMatch(
                matchTNs, id1.frame_id, id2.frame_id, int(md.matches.size()),
                config.mapper_min_matches, int(md.inliers.size()),
                !md.inliers.empty());
            // mpLogger->PrintMapPairMatch();

            if (!md.inliers.empty()) {
                feature_matches[std::make_pair(id1, id2)] =
                    std::allocate_shared<MatchData>(
                        Eigen::aligned_allocator<MatchData>{}, md);
            }
        }
        total_matched += matched;
    };

    tbb::parallel_for(range, match_func);

    auto t3 = std::chrono::high_resolution_clock::now();

    auto elapsed1 =
        std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);
    auto elapsed2 =
        std::chrono::duration_cast<std::chrono::microseconds>(t3 - t2);

    int num_matches = 0;
    int num_inliers = 0;
    for (const auto& kv : mpLatestKeyframesMatches) {
        num_matches += kv.second->matches.size();
        num_inliers += kv.second->inliers.size();
    }

    mpLogger->AddMapMatchSummary(
        matchTNs, int(ids_to_match.size()), neighbourPairs,
        int(mpLocalMatchNeighbours), total_matched, num_inliers, num_matches,
        elapsed1.count() * 1e-6, elapsed2.count() * 1e-6);
    // mpLogger->PrintMapMatchSummary();
}

template <class Scalar_>
void MapperBase<Scalar_>::BuildTracksLocal() {
    // Convert mpLatestKeyframesMatches (std::unordered_map) to Matches (TBB
    // map) because TrackBuilder::Build uses the Matches API.
    Matches tbb_matches;
    for (const auto& kv : mpLatestKeyframesMatches)
        tbb_matches.insert({kv.first, kv.second});

    if (!mpIsTrackBuilderInitialised) {
        mpTrackBuilder.Build(tbb_matches);
        mpTrackBuilder.Filter(2);
        feature_tracks.clear();
        mpTrackBuilder.Export(feature_tracks);
        mpIsTrackBuilderInitialised = true;
    } else {
        feature_tracks.clear();
        mpTrackBuilder.AddNewMatches(tbb_matches, Ba().lmdb, feature_tracks,
                                     mpRetiredTrackIds);
    }

    std::map<size_t, size_t> hist;
    for (const auto& kv : feature_tracks) hist[kv.second.size()]++;
    // Index i holds length i + 2 (the shortest track Filter(2) admits), and
    // index 9 accumulates every length at or above 11.
    Eigen::VectorXd lenHist = Eigen::VectorXd::Zero(10);
    for (const auto& [len, count] : hist) {
        if (len < 2) continue;
        lenHist[std::min(len, size_t(11)) - 2] += double(count);
    }

    const int64_t tracksTNs = mpNewKeyframesForTracking.empty()
                                  ? 0
                                  : *mpNewKeyframesForTracking.rbegin();
    mpLogger->AddMapTracks(tracksTNs, int(feature_tracks.size()),
                           int(mpTrackBuilder.TrackCount()),
                           int(mpLatestKeyframesMatches.size()),
                           int(mpNewKeyframesForTracking.size()),
                           int(feature_corners.size()), lenHist);
    // mpLogger->PrintMapTracks();
}

template <class Scalar_>
void MapperBase<Scalar_>::SetupLocalLandmarks() {
    const double min_triang_dist2 = config.mapper_min_triangulation_dist *
                                    config.mapper_min_triangulation_dist;

    // Triangulation accounting. Every landmark that fails to enter lmdb does so
    // for exactly one of these reasons, so the totals localise the failure.
    size_t nTracks = 0, nShortTrack = 0, nAlreadyKnown = 0, nNewOk = 0;
    size_t nNoCorners = 0, nNoHostPose = 0, nNoObsPose = 0, nShortBaseline = 0;
    size_t nBadDepth = 0, nNoTriangulation = 0, nObsAdded = 0;
    size_t nBehind = 0, nTooClose = 0, nNonFinite = 0, nLowParallax = 0;
    const size_t nLandmarksBefore = Ba().lmdb.numLandmarks();

    // Step A — retire merged landmarks.
    for (const TrackId retired : mpRetiredTrackIds) {
        if (Ba().lmdb.landmarkExists(retired)) {
            Ba().lmdb.removeLandmark(retired);
        }
    }
    const size_t nRetired = mpRetiredTrackIds.size();
    mpRetiredTrackIds.clear();

    // Step B — iterate updated feature tracks.
    for (const auto& kv : feature_tracks) {
        ++nTracks;
        if (kv.second.size() < 2) {
            ++nShortTrack;
            continue;
        }

        // Add landmark iff not yet known to lmdb — skip-if-exists preserves
        // optimised geometry from previous iterations.
        if (Ba().lmdb.landmarkExists(kv.first)) ++nAlreadyKnown;
        if (!Ba().lmdb.landmarkExists(kv.first)) {
            auto it_h = kv.second.begin();
            TimeCamId tcid_h = it_h->first;
            FeatureId fid_h = it_h->second;

            Eigen::Vector2d pos_2d_h =
                feature_corners.at(tcid_h).corners[fid_h];
            Eigen::Vector4d pos_3d_h;
            Ba().calib.intrinsics[tcid_h.cam_id].unproject(pos_2d_h, pos_3d_h);

            if (!HasKeyframe(tcid_h.frame_id)) {
                ++nNoHostPose;
                continue;
            }
            const Sophus::SE3d T_w_h =
                KeyframePose(tcid_h.frame_id) *
                Ba().calib.T_i_c[tcid_h.cam_id];

            std::vector<std::pair<double, decltype(kv.second.begin())>> vCands;
            for (auto it_o = std::next(it_h); it_o != kv.second.end(); ++it_o) {
                if (feature_corners.count(it_o->first) == 0) {
                    ++nNoCorners;
                    continue;
                }
                if (!HasKeyframe(it_o->first.frame_id)) {
                    ++nNoObsPose;
                    continue;
                }
                const Sophus::SE3d T_w_o =
                    KeyframePose(it_o->first.frame_id) *
                    Ba().calib.T_i_c[it_o->first.cam_id];
                vCands.emplace_back(
                    (T_w_h.inverse() * T_w_o).translation().squaredNorm(),
                    it_o);
            }
            std::sort(
                vCands.begin(), vCands.end(),
                [](const auto& a, const auto& b) { return a.first > b.first; });

            bool triangulated = false;
            for (const auto& cand : vCands) {
                auto it_o = cand.second;
                TimeCamId tcid_o = it_o->first;
                FeatureId fid_o = it_o->second;

                Eigen::Vector2d pos_2d_o =
                    feature_corners.at(tcid_o).corners[fid_o];
                Eigen::Vector4d pos_3d_o;
                Ba().calib.intrinsics[tcid_o.cam_id].unproject(pos_2d_o,
                                                               pos_3d_o);

                Sophus::SE3d T_w_o = KeyframePose(tcid_o.frame_id) *
                                     Ba().calib.T_i_c[tcid_o.cam_id];
                Sophus::SE3d T_h_o = T_w_h.inverse() * T_w_o;

                if (cand.first < min_triang_dist2) {
                    ++nShortBaseline;
                    continue;  // sorted descending, but keep the accounting
                }

                // ORB-SLAM3's parallax gate
                // Near-parallel bearing rays make the
                // linear solve ill-conditioned, and it then returns a point
                // behind the camera or at absurd depth rather than failing.
                const Eigen::Vector3d ray_h = pos_3d_h.head<3>().normalized();
                const Eigen::Vector3d ray_o =
                    (T_h_o.so3() * pos_3d_o.head<3>()).normalized();
                if (ray_h.dot(ray_o) > mpMaxCosParallax) {
                    ++nLowParallax;
                    continue;
                }

                Eigen::Vector4d pos_3d =
                    BundleAdjustmentBase<Scalar_>::triangulate(
                        pos_3d_h.head<3>(), pos_3d_o.head<3>(), T_h_o);
                if (!pos_3d.array().isFinite().all()) {
                    ++nNonFinite;
                    ++nBadDepth;
                    continue;
                }
                if (pos_3d[3] <= 0) {
                    ++nBehind;
                    ++nBadDepth;
                    continue;
                }
                if (pos_3d[3] > mpMaxInvDist) {
                    ++nTooClose;
                    ++nBadDepth;
                    continue;
                }

                Keypoint<Scalar> kpt;
                kpt.host_kf_id = tcid_h;
                kpt.direction = StereographicParam<double>::project(pos_3d);
                kpt.inv_dist = pos_3d[3];
                Ba().lmdb.addLandmark(kv.first, kpt);
                triangulated = true;
                ++nNewOk;
                break;
            }
            if (!triangulated) {
                ++nNoTriangulation;
                continue;
            }
        }

        // Add observations (idempotent — safe to repeat).
        for (const auto& obs_kv : kv.second) {
            if (!HasKeyframe(obs_kv.first.frame_id)) continue;
            if (feature_corners.count(obs_kv.first) == 0) continue;
            KeypointObservation<Scalar> ko;
            ko.kpt_id = kv.first;
            ko.pos = feature_corners.at(obs_kv.first).corners[obs_kv.second];
            Ba().lmdb.addObservation(obs_kv.first, ko);
            ++nObsAdded;
        }
    }

    const int64_t setupOptTNs = LatestKeyframeTNs();
    mpLogger->AddMapSetupOpt(
        setupOptTNs, int(nTracks), int(nShortTrack), int(nAlreadyKnown),
        int(nRetired), int(nNewOk), int(nNoTriangulation), int(nNoCorners),
        int(nNoHostPose), int(nNoObsPose), int(nShortBaseline),
        int(nLowParallax), int(nBadDepth), int(nBehind), int(nTooClose),
        int(nNonFinite), int(nObsAdded), int(nLandmarksBefore),
        int(Ba().lmdb.numLandmarks()), config.mapper_min_triangulation_dist,
        mpMaxCosParallax, mpMaxInvDist);
    // mpLogger->PrintMapSetupOpt();
}

template <class Scalar_>
ObservedByFrameMap MapperBase<Scalar_>::BuildObservedSets() const {
    ObservedByFrameMap seen;
    for (const auto& [host, targets] : Ba().lmdb.getObservations())
        for (const auto& [target, lms] : targets)
            seen[target.frame_id].insert(lms.begin(), lms.end());
    return seen;
}

template <class Scalar_>
CovisMatrix MapperBase<Scalar_>::BuildCovisibilityMatrix(
    const ObservedByFrameMap& seen) const {
    CovisMatrix m;
    for (auto it = seen.begin(); it != seen.end(); ++it)
        for (auto jt = std::next(it); jt != seen.end(); ++jt) {
            std::vector<KeypointId> shared;
            std::set_intersection(it->second.begin(), it->second.end(),
                                  jt->second.begin(), jt->second.end(),
                                  std::back_inserter(shared));
            if (shared.empty()) continue;
            m[it->first][jt->first] = shared.size();
            m[jt->first][it->first] = shared.size();
        }
    return m;
}

template <class Scalar_>
double MapperBase<Scalar_>::RedundancyScore(int64_t kf,
                                            const ObservedByFrameMap& seen,
                                    const std::set<int64_t>& alive,
                                    size_t& nObservedOut) const {
    const ObservedByFrameMap::const_iterator it = seen.find(kf);
    if (it == seen.end() || it->second.empty()) {
        nObservedOut = 0;
        return 0.0;
    }
    size_t redundant = 0;
    for (const KeypointId lm : it->second) {
        size_t others = 0;
        const ObserverFrameMap& observers = Ba().lmdb.GetObserverFrames(lm);
        for (ObserverFrameMap::const_iterator f = observers.begin();
             f != observers.end(); ++f) {
            if (f->first == kf || alive.count(f->first) == 0) continue;
            if (++others >= mpMinRedundantObservers) break;
        }
        if (others >= mpMinRedundantObservers) ++redundant;
    }
    nObservedOut = it->second.size();
    return static_cast<double>(redundant) / static_cast<double>(nObservedOut);
}

template <class Scalar_>
bool MapperBase<Scalar_>::SelectKeyframesToCull(
    std::vector<int64_t>& keyframesToCull) {
    if (NumKeyframes() <= mpMinLocalMapSize) return false;

    const ObservedByFrameMap& seen = Ba().lmdb.GetObservedByFrame();

    if (mpVioDebugMode) {
        const ObservedByFrameMap ref_seen = BuildObservedSets();
        const CovisMatrix ref_covis = BuildCovisibilityMatrix(ref_seen);
        const bool ok =
            ref_seen == seen && ref_covis == Ba().lmdb.GetCovisibility();
        const int64_t covisTNs = LatestKeyframeTNs();
        mpLogger->AddMapCovis(
            covisTNs, ok, int(seen.size()), int(ref_seen.size()),
            int(Ba().lmdb.GetCovisibility().size()), int(ref_covis.size()));
        // mpLogger->PrintMapCovis();
    }

    std::vector<int64_t> ordered;
    ordered.reserve(NumKeyframes());
    for (const int64_t t : KeyframeIds()) ordered.push_back(t);

    const size_t keep_recent =
        std::min<size_t>(mpNewKeyframesForTracking.size(), ordered.size());
    const size_t eligible_end = ordered.size() - keep_recent;
    const size_t max_cull =
        std::min(NumKeyframes() - mpMinLocalMapSize, mpMaxCullPerPass);

    std::set<int64_t> alive(ordered.begin(), ordered.end());

    // Remove one keyframe at a time, always the most redundant survivor, and
    // re-score against `alive` after each removal. Re-scoring reproduces
    // ORB-SLAM3's live-state semantics inside a batch selection, and it is what
    // stops both members of a mutually covisible pair being culled together.
    while (keyframesToCull.size() < max_cull) {
        int64_t worst = -1;
        double worstScore = mpCullRedundancyThresh;
        size_t worstObserved = 0;
        for (size_t i = 0; i < eligible_end; ++i) {
            const int64_t a = ordered[i];
            if (!alive.count(a)) continue;
            if (!IsCullable(a, alive)) continue;
            size_t nObserved = 0;
            const double score = RedundancyScore(a, seen, alive, nObserved);
            if (nObserved < mpMinObservedForCull) continue;
            if (score > worstScore) {
                worstScore = score;
                worst = a;
                worstObserved = nObserved;
            }
        }
        if (worst < 0) break;
        if (mpVioDebugMode)
            std::cout << "[Local Mapper][cull-select] redundancy pick kf="
                      << worst << " score=" << worstScore
                      << " observed=" << worstObserved << std::endl;
        keyframesToCull.push_back(worst);
        alive.erase(worst);
    }

    // Criterion 2 — capacity. Retained because a keyframe that observes nothing
    // scores zero under the redundancy criterion and is exempted by
    // mpMinObservedForCull, so this is the only path that can remove it.
    bool capacityRuleFired = false;
    if (NumKeyframes() > mpMaxLocalMapSize && keyframesToCull.empty()) {
        if (mpVioDebugMode)
            std::cout << "[Local Mapper][cull-select] capacity rule, culling "
                         "oldest keyframe"
                      << std::endl;
        keyframesToCull.push_back(ordered.front());
        capacityRuleFired = true;
    }

    // Observer-count histogram over the whole map. Index i holds landmarks
    // with i observers, and index 9 accumulates 9 or more.
    Eigen::VectorXd observersHist = Eigen::VectorXd::Zero(10);
    {
        std::set<KeypointId> all_lms;
        for (const auto& [kf, lms] : seen)
            all_lms.insert(lms.begin(), lms.end());
        for (const KeypointId lm : all_lms)
            observersHist[std::min(Ba().lmdb.GetObserverFrames(lm).size(),
                                   size_t(9))]++;
    }

    const int64_t cullSelectTNs = LatestKeyframeTNs();
    mpLogger->AddMapCullSelect(cullSelectTNs, int(NumKeyframes()),
                               int(eligible_end), int(keep_recent),
                               int(max_cull), int(mpMinRedundantObservers),
                               int(keyframesToCull.size()), capacityRuleFired,
                               mpCullRedundancyThresh, observersHist);
    // mpLogger->PrintMapCullSelect();

    if (mpVioDebugMode) {
        std::cout << "[Local Mapper][cull-select] selected [";
        for (const int64_t kf : keyframesToCull) std::cout << kf << " ";
        std::cout << "]" << std::endl;
    }

    return !keyframesToCull.empty();
}

template <class Scalar_>
int64_t MapperBase<Scalar_>::FindBestRehostKf(int64_t culled_kf, TrackId lm_id,
                                      const std::set<int64_t>& candidates) {
    int64_t best = -1;
    size_t best_covis = 0;
    if (lm_id < 0 || !Ba().lmdb.landmarkExists(lm_id)) return -1;
    const auto& obs_set = Ba().lmdb.getLandmark(lm_id).obs;

    for (const int64_t c : candidates) {
        if (c == culled_kf) continue;
        // lm_id must be observed by c in at least one camera.
        bool observed = false;
        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam) {
            if (obs_set.count(TimeCamId(c, cam))) {
                observed = true;
                break;
            }
        }
        if (!observed) continue;

        size_t cv = 0;
        const CovisMatrix& covis_matrix = Ba().lmdb.GetCovisibility();
        const CovisMatrix::const_iterator row = covis_matrix.find(c);
        if (row != covis_matrix.end())
            for (CovisRow::const_iterator cell = row->second.begin();
                 cell != row->second.end(); ++cell)
                if (candidates.count(cell->first)) cv += cell->second;

        if (cv > best_covis) {
            best_covis = cv;
            best = c;
        }
    }
    return best;
}

template <class Scalar_>
void MapperBase<Scalar_>::RehostLandmark(TrackId lm_id, int64_t culled_kf,
                                 int64_t new_host_kf) {
    const int64_t rehostTNs = LatestKeyframeTNs();
    const Keypoint<double>& old_kpt = Ba().lmdb.getLandmark(lm_id);

    // Preserve observations and the existing geometry before removeLandmark
    // tears them down. The geometry feeds the reprojection fallback below.
    Eigen::aligned_map<TimeCamId, Eigen::Vector2d> obs_copy(old_kpt.obs.begin(),
                                                            old_kpt.obs.end());
    const TimeCamId old_host_tcid = old_kpt.host_kf_id;
    const Eigen::Vector2d old_direction = old_kpt.direction;
    const double old_inv_dist = old_kpt.inv_dist;

    // Choose the cam_id of the new host that actually observed this landmark.
    // Prefer camera 0 for determinism when both cameras observed it.
    TimeCamId new_host_tcid(new_host_kf, 0);
    if (obs_copy.count(new_host_tcid) == 0 &&
        Ba().calib.intrinsics.size() > 1) {
        bool found_obs = false;
        for (size_t i = 1; i < Ba().calib.intrinsics.size(); i++) {
            TimeCamId alt(new_host_kf, i);
            if (obs_copy.count(alt)) {
                new_host_tcid = alt;
                found_obs = true;
                break;
            }
        }
        if (!found_obs) {
            mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                                   int(obs_copy.size()), 0, 3, 1);
            // mpLogger->PrintMapRehost();
            return;
        }
    } else if (obs_copy.count(new_host_tcid) == 0) {
        mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                               int(obs_copy.size()), 0, 3, 1);
        // mpLogger->PrintMapRehost();
        return;
    }

    // Compute new landmark parameters in the new host frame.
    const Eigen::Vector2d& pos_2d_new = obs_copy.at(new_host_tcid);
    Eigen::Vector4d pos_3d_new_hom;
    if (!Ba().calib.intrinsics[new_host_tcid.cam_id].unproject(pos_2d_new,
                                                          pos_3d_new_hom)) {
        mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                               int(obs_copy.size()), 0, 3, 2);
        // mpLogger->PrintMapRehost();
        return;
    }

    Sophus::SE3d T_w_newh = KeyframePose(new_host_kf) *
                            Ba().calib.T_i_c[new_host_tcid.cam_id];

    Keypoint<double> new_kpt;
    new_kpt.host_kf_id = new_host_tcid;
    bool triangulated = false;
    for (const auto& o : obs_copy) {
        if (o.first == new_host_tcid) continue;
        if (o.first.frame_id == culled_kf) continue;
        if (!HasKeyframe(o.first.frame_id)) continue;

        Eigen::Vector4d p_o_hom;
        if (!Ba().calib.intrinsics[o.first.cam_id].unproject(o.second, p_o_hom))
            continue;
        Sophus::SE3d T_w_o = KeyframePose(o.first.frame_id) *
                             Ba().calib.T_i_c[o.first.cam_id];
        Sophus::SE3d T_newh_o = T_w_newh.inverse() * T_w_o;
        if (T_newh_o.translation().squaredNorm() <
            config.mapper_min_triangulation_dist *
                config.mapper_min_triangulation_dist)
            continue;
        Eigen::Vector4d p_3d =
            BundleAdjustmentBase<Scalar_>::triangulate(
                pos_3d_new_hom.head<3>(), p_o_hom.head<3>(), T_newh_o);
        if (!p_3d.array().isFinite().all() || p_3d[3] <= 0 || p_3d[3] > 2.0)
            continue;
        new_kpt.direction = StereographicParam<double>::project(p_3d);
        new_kpt.inv_dist = p_3d[3];
        triangulated = true;
        break;
    }
    // Fallback. A landmark with only the culled host and the new host as
    // observers has no third view, so the loop above cannot run at all and the
    // landmark was destroyed unconditionally.
    if (!triangulated) {
        const Sophus::SE3d T_w_oldh = KeyframePose(culled_kf) *
                                      Ba().calib.T_i_c[old_host_tcid.cam_id];
        Eigen::Vector4d p_oldh =
            StereographicParam<double>::unproject(old_direction);
        p_oldh[3] = old_inv_dist;
        Eigen::Vector4d p_newh =
            (T_w_newh.inverse() * T_w_oldh).matrix() * p_oldh;
        // triangulate() guarantees a unit-length direction head with the
        // inverse distance in the last component, and the rest of the pipeline
        // relies on that. Rescaling the homogeneous point leaves the 3D
        // position unchanged while restoring the invariant.
        const double dir_norm = p_newh.head<3>().norm();
        if (dir_norm > 0) p_newh /= dir_norm;
        if (p_newh.array().isFinite().all() && dir_norm > 0 && p_newh[3] > 0 &&
            p_newh[3] <= 2.0) {
            new_kpt.direction = StereographicParam<double>::project(p_newh);
            new_kpt.inv_dist = p_newh[3];
            triangulated = true;
            mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                                   int(obs_copy.size()), 0, 2, 0);
            // mpLogger->PrintMapRehost();
        }
    }

    if (!triangulated) {
        mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                               int(obs_copy.size()), 0, 4, 3);
        // mpLogger->PrintMapRehost();
        Ba().lmdb.removeLandmark(lm_id);
        return;
    }

    // Perform the swap.
    Ba().lmdb.removeLandmark(lm_id);
    Ba().lmdb.addLandmark(lm_id, new_kpt);
    int obs_added = 0;
    for (const auto& o : obs_copy) {
        if (o.first.frame_id == culled_kf) continue;
        KeypointObservation<double> ko;
        ko.kpt_id = lm_id;
        ko.pos = o.second;
        Ba().lmdb.addObservation(o.first, ko);
        ++obs_added;
    }

    // If every observation was either from the culled frame or from the new
    // host itself, no entry was added to the observations index for this
    // landmark. The landmark would be dangling in kpts with an empty obs set,
    // which would cause removeLandmarkHelper to receive observations.end()
    // later. Remove it immediately instead.
    const int outcome = obs_added == 0 ? 4 : (obs_added < 2 ? 1 : 0);
    mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                           int(obs_copy.size()), obs_added, outcome,
                           obs_added == 0 ? 4 : 0);
    // mpLogger->PrintMapRehost();

    if (obs_added == 0) {
        Ba().lmdb.removeLandmark(lm_id);
    }
}

template <class Scalar_>
void MapperBase<Scalar_>::CullRedundantKeyframes() {
    std::vector<KeypointId> landmarksToRemove;
    std::vector<int64_t> keyframesToCull;
    bool toCull = SelectKeyframesToCull(keyframesToCull);
    if (!toCull) {
        // Still clear transient per-step data even if no culling occurred.
        img_data.clear();
        feature_tracks.clear();
        mpLatestKeyframesMatches.clear();
        return;
    }

    // ─── Step 1 — rehost landmarks hosted by culled KF ─────────────────
    for (int64_t culled : keyframesToCull) {
        const size_t nLmBeforeKf = Ba().lmdb.numLandmarks();
        const int mapBefore = int(NumKeyframes());
        size_t nRehosted = 0, nNoHost = 0;

        // A keyframe still queued for culling must not become a host, or the
        // landmark pays the rehost cost again when that keyframe's turn comes.
        // RemoveKeyframeState only removes victims already processed.
        const std::set<int64_t> doomed(keyframesToCull.begin(),
                                       keyframesToCull.end());
        std::set<int64_t> candidates;
        for (const int64_t t : KeyframeIds())
            if (!doomed.count(t)) candidates.insert(t);

        // Collect unique landmark IDs hosted by the culled KF via the
        // observations index — avoids getLandmarksForHost (which throws on
        // missing keys) and produces deduplicated IDs in O(N).
        const auto& obs = Ba().lmdb.getObservations();
        std::set<KeypointId> hosted_lm_set;
        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam) {
            TimeCamId tcid(culled, cam);
            auto obs_it = obs.find(tcid);
            if (obs_it == obs.end()) continue;
            for (const auto& [target, kpt_set] : obs_it->second) {
                hosted_lm_set.insert(kpt_set.begin(), kpt_set.end());
            }
        }
        std::vector<TrackId> hosted_lm_ids(hosted_lm_set.begin(),
                                           hosted_lm_set.end());

        landmarksToRemove.clear();
        for (const TrackId lm : hosted_lm_ids) {
            const int64_t new_host = FindBestRehostKf(culled, lm, candidates);
            if (new_host < 0) {
                ++nNoHost;
                mpLogger->AddMapRehost(culled, lm, culled, -1,
                                       int(candidates.size()), 0, 4, 5);
                // mpLogger->PrintMapRehost();
                if (Ba().lmdb.landmarkExists(lm)) {
                    landmarksToRemove.push_back(lm);
                }
            } else {
                ++nRehosted;
                // A candidate that is itself queued for culling is currently
                // accepted here. That is the defect under investigation.
                if (std::find(keyframesToCull.begin(), keyframesToCull.end(),
                              new_host) != keyframesToCull.end()) {
                    mpLogger->AddMapRehost(culled, lm, culled, new_host, 0, 0,
                                           5, 0);
                    // mpLogger->PrintMapRehost();
                }
                RehostLandmark(lm, culled, new_host);
            }
        }
        for (const KeypointId id : landmarksToRemove) {
            Ba().lmdb.removeLandmark(id);
        }

        // ─── Step 2 — remove remaining observations of culled KF ───────────
        Ba().lmdb.removeFrame(culled);

        // ─── Steps 3 and 4 — mapper state, then feature_corners ────────────
        RemoveKeyframeState(culled);
        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam)
            feature_corners.unsafe_erase(TimeCamId(culled, cam));

        // feature_matches: erase any entry involving culled.
        for (auto kv = feature_matches.begin(); kv != feature_matches.end();) {
            if (kv->first.first.frame_id == culled ||
                kv->first.second.frame_id == culled) {
                kv = feature_matches.unsafe_erase(kv);
            } else {
                ++kv;
            }
        }

        // ─── Step 5 — BoW database ──────────────────────────────────────────
        std::vector<TimeCamId> bow_to_drop;
        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam)
            bow_to_drop.emplace_back(TimeCamId(culled, cam));
        hash_bow_database->RemoveKeyframes(bow_to_drop);

        // ─── Step 6 — TrackBuilder cleanup ──────────────────────────────────
        mpTrackBuilder.DeleteTracksAfterCulling({culled});

        mpLogger->AddMapCull(culled, culled, int(keyframesToCull.size()),
                             int(hosted_lm_ids.size()), int(nRehosted),
                             int(nNoHost), int(nLmBeforeKf),
                             int(Ba().lmdb.numLandmarks()), mapBefore,
                             int(NumKeyframes()));
        // mpLogger->PrintMapCull();
    }

    // ─── Step 7 — clear transient per-step data ─────────────────────────
    img_data.clear();
    feature_tracks.clear();
    mpLatestKeyframesMatches.clear();
}
template class MapperBase<double>;

}  // namespace basalt
```

For review, the difference between the moved bodies and their originals, with only the class name and the two renamed methods replaced in the originals.

```diff
--- original bodies
+++ MapperBase bodies
@@ -15,7 +15,7 @@
         computeDescriptors(img, kd);
 
         std::vector<bool> success;
-        calib.intrinsics[tcid.cam_id].unproject(kd.corners, kd.corners_3d,
+        Ba().calib.intrinsics[tcid.cam_id].unproject(kd.corners, kd.corners_3d,
                                                 success);
 
         hash_bow_database->compute_bow(kd.corner_descriptors, kd.hashes,
@@ -34,7 +34,7 @@
 void MapperBase<Scalar_>::detect_keypoints() {
     std::vector<int64_t> keys;
     for (const auto& kv : img_data) {
-        if (frame_poses.count(kv.first) > 0) {
+        if (HasKeyframe(kv.first)) {
             keys.emplace_back(kv.first);
         }
     }
@@ -59,7 +59,7 @@
     int64_t detectTNs = 0;
     for (const int64_t key : keys) {
         if (key > detectTNs) detectTNs = key;
-        for (size_t cam = 0; cam < calib.intrinsics.size(); cam++) {
+        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); cam++) {
             const auto it = feature_corners.find(TimeCamId(key, cam));
             if (it != feature_corners.end())
                 cornersTotal += int(it->second.corners.size());
@@ -74,7 +74,8 @@
 template <class Scalar_>
 void MapperBase<Scalar_>::match_stereo() {
     // Pose of camera 1 (right) w.r.t camera 0 (left)
-    const Sophus::SE3d T_0_1 = calib.T_i_c[0].inverse() * calib.T_i_c[1];
+    const Sophus::SE3d T_0_1 =
+        Ba().calib.T_i_c[0].inverse() * Ba().calib.T_i_c[1];
 
     // Essential matrix
     Eigen::Matrix4d E;
@@ -222,20 +223,7 @@
         }
         vKeyframes.clear();
 
-        std::vector<MargData::Ptr> vecData;
-        MargData::Ptr data;
-        while (mpMargInputQueue && mpMargInputQueue->try_pop(data)) {
-            if (!data) {
-                nullReceived = true;
-                break;
-            }
-            vecData.push_back(data);
-        }
-        const int numMargPackets = int(vecData.size());
-        for (MargData::Ptr& packet : vecData) {
-            IngestMargData(packet);
-        }
-        vecData.clear();
+        const int numMargPackets = IngestAuxiliaryInputs(nullReceived);
 
         for (auto it = img_data.begin(); it != img_data.end();) {
             if (mpNewKeyframesForTracking.count(it->first) == 0) {
@@ -253,13 +241,13 @@
         }
 
         tStep = std::chrono::high_resolution_clock::now();
-        detect_keypoints();  // inherited — only touches img_data (now filtered)
+        detect_keypoints();  // only touches img_data (now filtered)
         tEnd = std::chrono::high_resolution_clock::now();
         const double detectKeypointsSeconds =
             std::chrono::duration<double>(tEnd - tStep).count();
 
         double matchStereoSeconds = 0.0;
-        if (calib.T_i_c.size() > 1) {
+        if (Ba().calib.T_i_c.size() > 1) {
             tStep = std::chrono::high_resolution_clock::now();
             match_stereo();  // inherited — writes to feature_matches
             tEnd = std::chrono::high_resolution_clock::now();
@@ -281,13 +269,13 @@
             std::chrono::duration<double>(tEnd - tStep).count();
 
         tStep = std::chrono::high_resolution_clock::now();
-        build_tracks();  // LocalMapper (shadowing NfrMapper)
+        BuildTracksLocal();
         tEnd = std::chrono::high_resolution_clock::now();
         const double buildTracksSeconds =
             std::chrono::duration<double>(tEnd - tStep).count();
 
         tStep = std::chrono::high_resolution_clock::now();
-        setup_opt();  // LocalMapper (shadowing NfrMapper)
+        SetupLocalLandmarks();
         tEnd = std::chrono::high_resolution_clock::now();
         const double setupOptSeconds =
             std::chrono::duration<double>(tEnd - tStep).count();
@@ -298,52 +286,28 @@
         const double cullSeconds =
             std::chrono::duration<double>(tEnd - tStep).count();
 
-        tStep = std::chrono::high_resolution_clock::now();
-        optimize(mpOptIterations, 0);
-        tEnd = std::chrono::high_resolution_clock::now();
-        const double optimize1Seconds =
-            std::chrono::duration<double>(tEnd - tStep).count();
-
-        tStep = std::chrono::high_resolution_clock::now();
-        // The hard-coded 4 deleted every landmark left
-        // with fewer than four inlier observations, and the measured histogram
-        // peaks at two and three, so it removed 150 to 250 landmarks per cycle.
-        // filterOutliers(mpFilterOutlierThreshold, 4);
-        const size_t nLmBeforeFilter = lmdb.numLandmarks();
-        filterOutliers(mpFilterOutlierThreshold, mpFilterMinObs);
-        const int64_t cycleTNs =
-            frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
-        mpLogger->AddMapFilter(cycleTNs, int(nLmBeforeFilter),
-                               int(lmdb.numLandmarks()), mpFilterMinObs,
-                               mpFilterOutlierThreshold);
-        // mpLogger->PrintMapFilter();
-        tEnd = std::chrono::high_resolution_clock::now();
-        const double filterOutliersSeconds =
-            std::chrono::duration<double>(tEnd - tStep).count();
-
-        tStep = std::chrono::high_resolution_clock::now();
-        optimize(mpOptIterations, 1);
-        tEnd = std::chrono::high_resolution_clock::now();
-        const double optimize2Seconds =
-            std::chrono::duration<double>(tEnd - tStep).count();
+        const int64_t cycleTNs = LatestKeyframeTNs();
+        double optimize1Seconds = 0.0, filterOutliersSeconds = 0.0,
+               optimize2Seconds = 0.0;
+        OptimiseMap(optimize1Seconds, filterOutliersSeconds, optimize2Seconds);
 
         // Publish an immutable local-map snapshot for the GUI. This is the only
-        // point in the cycle where frame_poses and lmdb are quiescent on the
+        // point in the cycle where the keyframes and lmdb are quiescent on the
         // mapping thread, so the copy is internally consistent and race-free.
         tStep = std::chrono::high_resolution_clock::now();
         if (out_vis_queue) {
             LocalMapperVisualizationData::Ptr vis_data =
                 std::make_shared<LocalMapperVisualizationData>();
-            vis_data->t_ns =
-                frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
-            get_current_points(vis_data->points, vis_data->point_ids);
-            vis_data->keyframes.reserve(frame_poses.size());
-            for (const auto& kv : frame_poses)
-                vis_data->keyframes.emplace_back(kv.second.getPose());
+            vis_data->t_ns = LatestKeyframeTNs();
+            Ba().template get_current_points<double>(vis_data->points,
+                                                     vis_data->point_ids);
+            vis_data->keyframes.reserve(NumKeyframes());
+            for (const int64_t t : KeyframeIds())
+                vis_data->keyframes.emplace_back(KeyframePose(t));
             mpLogger->AddMapPublish(
                 vis_data->t_ns, int(vis_data->points.size()),
-                int(vis_data->keyframes.size()), int(lmdb.numLandmarks()),
-                int(lmdb.getHostKfs().size()));
+                int(vis_data->keyframes.size()), int(Ba().lmdb.numLandmarks()),
+                int(Ba().lmdb.getHostKfs().size()));
             // mpLogger->PrintMapPublish();
             out_vis_queue->try_push(std::move(vis_data));  // never block mapper
         }
@@ -353,7 +317,7 @@
 
         tStep = std::chrono::high_resolution_clock::now();
         if (mpVioPoseUpdateCallback) {
-            mpVioPoseUpdateCallback(frame_poses, mpMapGsEpoch);
+            mpVioPoseUpdateCallback(KeyframePoses(), mpMapGsEpoch);
         }
         tEnd = std::chrono::high_resolution_clock::now();
         const double poseUpdateCbSeconds =
@@ -382,15 +346,15 @@
     if (!kf->opt_flow_res || !kf->opt_flow_res->input_images) return;
 
     const int64_t t_ns = kf->timestamp;
-    if (frame_poses.count(t_ns) > 0) return;
+    if (HasKeyframe(t_ns)) return;
 
-    // Rebuilt rather than copied so linearized stays false, which
-    // NfrMapper::optimize asserts before applying an increment.
-    Sophus::SE3d T_w_i = kf->pose.getPose();
     if (mpGsLog && kf->mGsEpoch != mpMapGsEpoch) {
-        T_w_i = mpGsLog->Between(kf->mGsEpoch, mpMapGsEpoch).Apply(T_w_i);
+        const GravityScaleCorrectionLog::Entry carry =
+            mpGsLog->Between(kf->mGsEpoch, mpMapGsEpoch);
+        AddKeyframeState(*kf, &carry);
+    } else {
+        AddKeyframeState(*kf, nullptr);
     }
-    frame_poses[t_ns] = PoseStateWithLin<double>(t_ns, T_w_i);
     img_data[t_ns] = kf->opt_flow_res->input_images;
     mpNewKeyframesForTracking.emplace(t_ns);
 }
@@ -605,7 +569,7 @@
         mpIsTrackBuilderInitialised = true;
     } else {
         feature_tracks.clear();
-        mpTrackBuilder.AddNewMatches(tbb_matches, lmdb, feature_tracks,
+        mpTrackBuilder.AddNewMatches(tbb_matches, Ba().lmdb, feature_tracks,
                                      mpRetiredTrackIds);
     }
 
@@ -641,12 +605,12 @@
     size_t nNoCorners = 0, nNoHostPose = 0, nNoObsPose = 0, nShortBaseline = 0;
     size_t nBadDepth = 0, nNoTriangulation = 0, nObsAdded = 0;
     size_t nBehind = 0, nTooClose = 0, nNonFinite = 0, nLowParallax = 0;
-    const size_t nLandmarksBefore = lmdb.numLandmarks();
+    const size_t nLandmarksBefore = Ba().lmdb.numLandmarks();
 
     // Step A — retire merged landmarks.
     for (const TrackId retired : mpRetiredTrackIds) {
-        if (lmdb.landmarkExists(retired)) {
-            lmdb.removeLandmark(retired);
+        if (Ba().lmdb.landmarkExists(retired)) {
+            Ba().lmdb.removeLandmark(retired);
         }
     }
     const size_t nRetired = mpRetiredTrackIds.size();
@@ -662,8 +626,8 @@
 
         // Add landmark iff not yet known to lmdb — skip-if-exists preserves
         // optimised geometry from previous iterations.
-        if (lmdb.landmarkExists(kv.first)) ++nAlreadyKnown;
-        if (!lmdb.landmarkExists(kv.first)) {
+        if (Ba().lmdb.landmarkExists(kv.first)) ++nAlreadyKnown;
+        if (!Ba().lmdb.landmarkExists(kv.first)) {
             auto it_h = kv.second.begin();
             TimeCamId tcid_h = it_h->first;
             FeatureId fid_h = it_h->second;
@@ -671,15 +635,15 @@
             Eigen::Vector2d pos_2d_h =
                 feature_corners.at(tcid_h).corners[fid_h];
             Eigen::Vector4d pos_3d_h;
-            calib.intrinsics[tcid_h.cam_id].unproject(pos_2d_h, pos_3d_h);
+            Ba().calib.intrinsics[tcid_h.cam_id].unproject(pos_2d_h, pos_3d_h);
 
-            if (!frame_poses.count(tcid_h.frame_id)) {
+            if (!HasKeyframe(tcid_h.frame_id)) {
                 ++nNoHostPose;
                 continue;
             }
             const Sophus::SE3d T_w_h =
-                frame_poses.at(tcid_h.frame_id).getPose() *
-                calib.T_i_c[tcid_h.cam_id];
+                KeyframePose(tcid_h.frame_id) *
+                Ba().calib.T_i_c[tcid_h.cam_id];
 
             std::vector<std::pair<double, decltype(kv.second.begin())>> vCands;
             for (auto it_o = std::next(it_h); it_o != kv.second.end(); ++it_o) {
@@ -687,13 +651,13 @@
                     ++nNoCorners;
                     continue;
                 }
-                if (!frame_poses.count(it_o->first.frame_id)) {
+                if (!HasKeyframe(it_o->first.frame_id)) {
                     ++nNoObsPose;
                     continue;
                 }
                 const Sophus::SE3d T_w_o =
-                    frame_poses.at(it_o->first.frame_id).getPose() *
-                    calib.T_i_c[it_o->first.cam_id];
+                    KeyframePose(it_o->first.frame_id) *
+                    Ba().calib.T_i_c[it_o->first.cam_id];
                 vCands.emplace_back(
                     (T_w_h.inverse() * T_w_o).translation().squaredNorm(),
                     it_o);
@@ -711,10 +675,11 @@
                 Eigen::Vector2d pos_2d_o =
                     feature_corners.at(tcid_o).corners[fid_o];
                 Eigen::Vector4d pos_3d_o;
-                calib.intrinsics[tcid_o.cam_id].unproject(pos_2d_o, pos_3d_o);
+                Ba().calib.intrinsics[tcid_o.cam_id].unproject(pos_2d_o,
+                                                               pos_3d_o);
 
-                Sophus::SE3d T_w_o = frame_poses.at(tcid_o.frame_id).getPose() *
-                                     calib.T_i_c[tcid_o.cam_id];
+                Sophus::SE3d T_w_o = KeyframePose(tcid_o.frame_id) *
+                                     Ba().calib.T_i_c[tcid_o.cam_id];
                 Sophus::SE3d T_h_o = T_w_h.inverse() * T_w_o;
 
                 if (cand.first < min_triang_dist2) {
@@ -735,7 +700,8 @@
                 }
 
                 Eigen::Vector4d pos_3d =
-                    triangulate(pos_3d_h.head<3>(), pos_3d_o.head<3>(), T_h_o);
+                    BundleAdjustmentBase<Scalar_>::triangulate(
+                        pos_3d_h.head<3>(), pos_3d_o.head<3>(), T_h_o);
                 if (!pos_3d.array().isFinite().all()) {
                     ++nNonFinite;
                     ++nBadDepth;
@@ -756,7 +722,7 @@
                 kpt.host_kf_id = tcid_h;
                 kpt.direction = StereographicParam<double>::project(pos_3d);
                 kpt.inv_dist = pos_3d[3];
-                lmdb.addLandmark(kv.first, kpt);
+                Ba().lmdb.addLandmark(kv.first, kpt);
                 triangulated = true;
                 ++nNewOk;
                 break;
@@ -769,25 +735,24 @@
 
         // Add observations (idempotent — safe to repeat).
         for (const auto& obs_kv : kv.second) {
-            if (!frame_poses.count(obs_kv.first.frame_id)) continue;
+            if (!HasKeyframe(obs_kv.first.frame_id)) continue;
             if (feature_corners.count(obs_kv.first) == 0) continue;
             KeypointObservation<Scalar> ko;
             ko.kpt_id = kv.first;
             ko.pos = feature_corners.at(obs_kv.first).corners[obs_kv.second];
-            lmdb.addObservation(obs_kv.first, ko);
+            Ba().lmdb.addObservation(obs_kv.first, ko);
             ++nObsAdded;
         }
     }
 
-    const int64_t setupOptTNs =
-        frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
+    const int64_t setupOptTNs = LatestKeyframeTNs();
     mpLogger->AddMapSetupOpt(
         setupOptTNs, int(nTracks), int(nShortTrack), int(nAlreadyKnown),
         int(nRetired), int(nNewOk), int(nNoTriangulation), int(nNoCorners),
         int(nNoHostPose), int(nNoObsPose), int(nShortBaseline),
         int(nLowParallax), int(nBadDepth), int(nBehind), int(nTooClose),
         int(nNonFinite), int(nObsAdded), int(nLandmarksBefore),
-        int(lmdb.numLandmarks()), config.mapper_min_triangulation_dist,
+        int(Ba().lmdb.numLandmarks()), config.mapper_min_triangulation_dist,
         mpMaxCosParallax, mpMaxInvDist);
     // mpLogger->PrintMapSetupOpt();
 }
@@ -795,7 +760,7 @@
 template <class Scalar_>
 ObservedByFrameMap MapperBase<Scalar_>::BuildObservedSets() const {
     ObservedByFrameMap seen;
-    for (const auto& [host, targets] : lmdb.getObservations())
+    for (const auto& [host, targets] : Ba().lmdb.getObservations())
         for (const auto& [target, lms] : targets)
             seen[target.frame_id].insert(lms.begin(), lms.end());
     return seen;
@@ -819,7 +784,8 @@
 }
 
 template <class Scalar_>
-double MapperBase<Scalar_>::RedundancyScore(int64_t kf, const ObservedByFrameMap& seen,
+double MapperBase<Scalar_>::RedundancyScore(int64_t kf,
+                                            const ObservedByFrameMap& seen,
                                     const std::set<int64_t>& alive,
                                     size_t& nObservedOut) const {
     const ObservedByFrameMap::const_iterator it = seen.find(kf);
@@ -830,7 +796,7 @@
     size_t redundant = 0;
     for (const KeypointId lm : it->second) {
         size_t others = 0;
-        const ObserverFrameMap& observers = lmdb.GetObserverFrames(lm);
+        const ObserverFrameMap& observers = Ba().lmdb.GetObserverFrames(lm);
         for (ObserverFrameMap::const_iterator f = observers.begin();
              f != observers.end(); ++f) {
             if (f->first == kf || alive.count(f->first) == 0) continue;
@@ -843,33 +809,33 @@
 }
 
 template <class Scalar_>
-bool MapperBase<Scalar_>::SelectKeyframesToCull(std::vector<int64_t>& keyframesToCull) {
-    if (frame_poses.size() <= mpMinLocalMapSize) return false;
+bool MapperBase<Scalar_>::SelectKeyframesToCull(
+    std::vector<int64_t>& keyframesToCull) {
+    if (NumKeyframes() <= mpMinLocalMapSize) return false;
 
-    const ObservedByFrameMap& seen = lmdb.GetObservedByFrame();
+    const ObservedByFrameMap& seen = Ba().lmdb.GetObservedByFrame();
 
     if (mpVioDebugMode) {
         const ObservedByFrameMap ref_seen = BuildObservedSets();
         const CovisMatrix ref_covis = BuildCovisibilityMatrix(ref_seen);
-        const bool ok = ref_seen == seen && ref_covis == lmdb.GetCovisibility();
-        const int64_t covisTNs =
-            frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
+        const bool ok =
+            ref_seen == seen && ref_covis == Ba().lmdb.GetCovisibility();
+        const int64_t covisTNs = LatestKeyframeTNs();
         mpLogger->AddMapCovis(
             covisTNs, ok, int(seen.size()), int(ref_seen.size()),
-            int(lmdb.GetCovisibility().size()), int(ref_covis.size()));
+            int(Ba().lmdb.GetCovisibility().size()), int(ref_covis.size()));
         // mpLogger->PrintMapCovis();
     }
 
     std::vector<int64_t> ordered;
-    ordered.reserve(frame_poses.size());
-    for (const auto& kv : frame_poses) ordered.push_back(kv.first);
-    std::sort(ordered.begin(), ordered.end());
+    ordered.reserve(NumKeyframes());
+    for (const int64_t t : KeyframeIds()) ordered.push_back(t);
 
     const size_t keep_recent =
         std::min<size_t>(mpNewKeyframesForTracking.size(), ordered.size());
     const size_t eligible_end = ordered.size() - keep_recent;
     const size_t max_cull =
-        std::min(frame_poses.size() - mpMinLocalMapSize, mpMaxCullPerPass);
+        std::min(NumKeyframes() - mpMinLocalMapSize, mpMaxCullPerPass);
 
     std::set<int64_t> alive(ordered.begin(), ordered.end());
 
@@ -884,6 +850,7 @@
         for (size_t i = 0; i < eligible_end; ++i) {
             const int64_t a = ordered[i];
             if (!alive.count(a)) continue;
+            if (!IsCullable(a, alive)) continue;
             size_t nObserved = 0;
             const double score = RedundancyScore(a, seen, alive, nObserved);
             if (nObserved < mpMinObservedForCull) continue;
@@ -906,7 +873,7 @@
     // scores zero under the redundancy criterion and is exempted by
     // mpMinObservedForCull, so this is the only path that can remove it.
     bool capacityRuleFired = false;
-    if (frame_poses.size() > mpMaxLocalMapSize && keyframesToCull.empty()) {
+    if (NumKeyframes() > mpMaxLocalMapSize && keyframesToCull.empty()) {
         if (mpVioDebugMode)
             std::cout << "[Local Mapper][cull-select] capacity rule, culling "
                          "oldest keyframe"
@@ -923,13 +890,12 @@
         for (const auto& [kf, lms] : seen)
             all_lms.insert(lms.begin(), lms.end());
         for (const KeypointId lm : all_lms)
-            observersHist[std::min(lmdb.GetObserverFrames(lm).size(),
+            observersHist[std::min(Ba().lmdb.GetObserverFrames(lm).size(),
                                    size_t(9))]++;
     }
 
-    const int64_t cullSelectTNs =
-        frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
-    mpLogger->AddMapCullSelect(cullSelectTNs, int(frame_poses.size()),
+    const int64_t cullSelectTNs = LatestKeyframeTNs();
+    mpLogger->AddMapCullSelect(cullSelectTNs, int(NumKeyframes()),
                                int(eligible_end), int(keep_recent),
                                int(max_cull), int(mpMinRedundantObservers),
                                int(keyframesToCull.size()), capacityRuleFired,
@@ -950,14 +916,14 @@
                                       const std::set<int64_t>& candidates) {
     int64_t best = -1;
     size_t best_covis = 0;
-    if (lm_id < 0 || !lmdb.landmarkExists(lm_id)) return -1;
-    const auto& obs_set = lmdb.getLandmark(lm_id).obs;
+    if (lm_id < 0 || !Ba().lmdb.landmarkExists(lm_id)) return -1;
+    const auto& obs_set = Ba().lmdb.getLandmark(lm_id).obs;
 
     for (const int64_t c : candidates) {
         if (c == culled_kf) continue;
         // lm_id must be observed by c in at least one camera.
         bool observed = false;
-        for (size_t cam = 0; cam < calib.intrinsics.size(); ++cam) {
+        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam) {
             if (obs_set.count(TimeCamId(c, cam))) {
                 observed = true;
                 break;
@@ -966,7 +932,7 @@
         if (!observed) continue;
 
         size_t cv = 0;
-        const CovisMatrix& covis_matrix = lmdb.GetCovisibility();
+        const CovisMatrix& covis_matrix = Ba().lmdb.GetCovisibility();
         const CovisMatrix::const_iterator row = covis_matrix.find(c);
         if (row != covis_matrix.end())
             for (CovisRow::const_iterator cell = row->second.begin();
@@ -984,9 +950,8 @@
 template <class Scalar_>
 void MapperBase<Scalar_>::RehostLandmark(TrackId lm_id, int64_t culled_kf,
                                  int64_t new_host_kf) {
-    const int64_t rehostTNs =
-        frame_poses.empty() ? 0 : frame_poses.rbegin()->first;
-    const Keypoint<double>& old_kpt = lmdb.getLandmark(lm_id);
+    const int64_t rehostTNs = LatestKeyframeTNs();
+    const Keypoint<double>& old_kpt = Ba().lmdb.getLandmark(lm_id);
 
     // Preserve observations and the existing geometry before removeLandmark
     // tears them down. The geometry feeds the reprojection fallback below.
@@ -999,9 +964,10 @@
     // Choose the cam_id of the new host that actually observed this landmark.
     // Prefer camera 0 for determinism when both cameras observed it.
     TimeCamId new_host_tcid(new_host_kf, 0);
-    if (obs_copy.count(new_host_tcid) == 0 && calib.intrinsics.size() > 1) {
+    if (obs_copy.count(new_host_tcid) == 0 &&
+        Ba().calib.intrinsics.size() > 1) {
         bool found_obs = false;
-        for (size_t i = 1; i < calib.intrinsics.size(); i++) {
+        for (size_t i = 1; i < Ba().calib.intrinsics.size(); i++) {
             TimeCamId alt(new_host_kf, i);
             if (obs_copy.count(alt)) {
                 new_host_tcid = alt;
@@ -1025,7 +991,7 @@
     // Compute new landmark parameters in the new host frame.
     const Eigen::Vector2d& pos_2d_new = obs_copy.at(new_host_tcid);
     Eigen::Vector4d pos_3d_new_hom;
-    if (!calib.intrinsics[new_host_tcid.cam_id].unproject(pos_2d_new,
+    if (!Ba().calib.intrinsics[new_host_tcid.cam_id].unproject(pos_2d_new,
                                                           pos_3d_new_hom)) {
         mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                                int(obs_copy.size()), 0, 3, 2);
@@ -1033,8 +999,8 @@
         return;
     }
 
-    Sophus::SE3d T_w_newh = frame_poses.at(new_host_kf).getPose() *
-                            calib.T_i_c[new_host_tcid.cam_id];
+    Sophus::SE3d T_w_newh = KeyframePose(new_host_kf) *
+                            Ba().calib.T_i_c[new_host_tcid.cam_id];
 
     Keypoint<double> new_kpt;
     new_kpt.host_kf_id = new_host_tcid;
@@ -1042,20 +1008,21 @@
     for (const auto& o : obs_copy) {
         if (o.first == new_host_tcid) continue;
         if (o.first.frame_id == culled_kf) continue;
-        if (!frame_poses.count(o.first.frame_id)) continue;
+        if (!HasKeyframe(o.first.frame_id)) continue;
 
         Eigen::Vector4d p_o_hom;
-        if (!calib.intrinsics[o.first.cam_id].unproject(o.second, p_o_hom))
+        if (!Ba().calib.intrinsics[o.first.cam_id].unproject(o.second, p_o_hom))
             continue;
-        Sophus::SE3d T_w_o = frame_poses.at(o.first.frame_id).getPose() *
-                             calib.T_i_c[o.first.cam_id];
+        Sophus::SE3d T_w_o = KeyframePose(o.first.frame_id) *
+                             Ba().calib.T_i_c[o.first.cam_id];
         Sophus::SE3d T_newh_o = T_w_newh.inverse() * T_w_o;
         if (T_newh_o.translation().squaredNorm() <
             config.mapper_min_triangulation_dist *
                 config.mapper_min_triangulation_dist)
             continue;
         Eigen::Vector4d p_3d =
-            triangulate(pos_3d_new_hom.head<3>(), p_o_hom.head<3>(), T_newh_o);
+            BundleAdjustmentBase<Scalar_>::triangulate(
+                pos_3d_new_hom.head<3>(), p_o_hom.head<3>(), T_newh_o);
         if (!p_3d.array().isFinite().all() || p_3d[3] <= 0 || p_3d[3] > 2.0)
             continue;
         new_kpt.direction = StereographicParam<double>::project(p_3d);
@@ -1067,8 +1034,8 @@
     // observers has no third view, so the loop above cannot run at all and the
     // landmark was destroyed unconditionally.
     if (!triangulated) {
-        const Sophus::SE3d T_w_oldh = frame_poses.at(culled_kf).getPose() *
-                                      calib.T_i_c[old_host_tcid.cam_id];
+        const Sophus::SE3d T_w_oldh = KeyframePose(culled_kf) *
+                                      Ba().calib.T_i_c[old_host_tcid.cam_id];
         Eigen::Vector4d p_oldh =
             StereographicParam<double>::unproject(old_direction);
         p_oldh[3] = old_inv_dist;
@@ -1095,20 +1062,20 @@
         mpLogger->AddMapRehost(rehostTNs, lm_id, culled_kf, new_host_kf,
                                int(obs_copy.size()), 0, 4, 3);
         // mpLogger->PrintMapRehost();
-        lmdb.removeLandmark(lm_id);
+        Ba().lmdb.removeLandmark(lm_id);
         return;
     }
 
     // Perform the swap.
-    lmdb.removeLandmark(lm_id);
-    lmdb.addLandmark(lm_id, new_kpt);
+    Ba().lmdb.removeLandmark(lm_id);
+    Ba().lmdb.addLandmark(lm_id, new_kpt);
     int obs_added = 0;
     for (const auto& o : obs_copy) {
         if (o.first.frame_id == culled_kf) continue;
         KeypointObservation<double> ko;
         ko.kpt_id = lm_id;
         ko.pos = o.second;
-        lmdb.addObservation(o.first, ko);
+        Ba().lmdb.addObservation(o.first, ko);
         ++obs_added;
     }
 
@@ -1124,7 +1091,7 @@
     // mpLogger->PrintMapRehost();
 
     if (obs_added == 0) {
-        lmdb.removeLandmark(lm_id);
+        Ba().lmdb.removeLandmark(lm_id);
     }
 }
 
@@ -1143,25 +1110,25 @@
 
     // ─── Step 1 — rehost landmarks hosted by culled KF ─────────────────
     for (int64_t culled : keyframesToCull) {
-        const size_t nLmBeforeKf = lmdb.numLandmarks();
-        const int mapBefore = int(frame_poses.size());
+        const size_t nLmBeforeKf = Ba().lmdb.numLandmarks();
+        const int mapBefore = int(NumKeyframes());
         size_t nRehosted = 0, nNoHost = 0;
 
         // A keyframe still queued for culling must not become a host, or the
         // landmark pays the rehost cost again when that keyframe's turn comes.
-        // frame_poses.erase only removes victims already processed.
+        // RemoveKeyframeState only removes victims already processed.
         const std::set<int64_t> doomed(keyframesToCull.begin(),
                                        keyframesToCull.end());
         std::set<int64_t> candidates;
-        for (const auto& kv : frame_poses)
-            if (!doomed.count(kv.first)) candidates.insert(kv.first);
+        for (const int64_t t : KeyframeIds())
+            if (!doomed.count(t)) candidates.insert(t);
 
         // Collect unique landmark IDs hosted by the culled KF via the
         // observations index — avoids getLandmarksForHost (which throws on
         // missing keys) and produces deduplicated IDs in O(N).
-        const auto& obs = lmdb.getObservations();
+        const auto& obs = Ba().lmdb.getObservations();
         std::set<KeypointId> hosted_lm_set;
-        for (size_t cam = 0; cam < calib.intrinsics.size(); ++cam) {
+        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam) {
             TimeCamId tcid(culled, cam);
             auto obs_it = obs.find(tcid);
             if (obs_it == obs.end()) continue;
@@ -1180,7 +1147,7 @@
                 mpLogger->AddMapRehost(culled, lm, culled, -1,
                                        int(candidates.size()), 0, 4, 5);
                 // mpLogger->PrintMapRehost();
-                if (lmdb.landmarkExists(lm)) {
+                if (Ba().lmdb.landmarkExists(lm)) {
                     landmarksToRemove.push_back(lm);
                 }
             } else {
@@ -1197,29 +1164,15 @@
             }
         }
         for (const KeypointId id : landmarksToRemove) {
-            lmdb.removeLandmark(id);
+            Ba().lmdb.removeLandmark(id);
         }
 
         // ─── Step 2 — remove remaining observations of culled KF ───────────
-        lmdb.removeFrame(culled);
+        Ba().lmdb.removeFrame(culled);
 
-        // ─── Step 3 — prune NFR factors referencing culled KF ──────────────
-        rel_pose_factors.erase(
-            std::remove_if(rel_pose_factors.begin(), rel_pose_factors.end(),
-                           [culled](const RelPoseFactor& f) {
-                               return f.t_i_ns == culled || f.t_j_ns == culled;
-                           }),
-            rel_pose_factors.end());
-        roll_pitch_factors.erase(
-            std::remove_if(roll_pitch_factors.begin(), roll_pitch_factors.end(),
-                           [culled](const RollPitchFactor& f) {
-                               return f.t_ns == culled;
-                           }),
-            roll_pitch_factors.end());
-
-        // ─── Step 4 — erase frame_poses and feature_corners ─────────────────
-        frame_poses.erase(culled);
-        for (size_t cam = 0; cam < calib.intrinsics.size(); ++cam)
+        // ─── Steps 3 and 4 — mapper state, then feature_corners ────────────
+        RemoveKeyframeState(culled);
+        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam)
             feature_corners.unsafe_erase(TimeCamId(culled, cam));
 
         // feature_matches: erase any entry involving culled.
@@ -1234,7 +1187,7 @@
 
         // ─── Step 5 — BoW database ──────────────────────────────────────────
         std::vector<TimeCamId> bow_to_drop;
-        for (size_t cam = 0; cam < calib.intrinsics.size(); ++cam)
+        for (size_t cam = 0; cam < Ba().calib.intrinsics.size(); ++cam)
             bow_to_drop.emplace_back(TimeCamId(culled, cam));
         hash_bow_database->RemoveKeyframes(bow_to_drop);
 
@@ -1244,8 +1197,8 @@
         mpLogger->AddMapCull(culled, culled, int(keyframesToCull.size()),
                              int(hosted_lm_ids.size()), int(nRehosted),
                              int(nNoHost), int(nLmBeforeKf),
-                             int(lmdb.numLandmarks()), mapBefore,
-                             int(frame_poses.size()));
+                             int(Ba().lmdb.numLandmarks()), mapBefore,
+                             int(NumKeyframes()));
         // mpLogger->PrintMapCull();
     }
 
@@ -1253,4 +1206,4 @@
     img_data.clear();
     feature_tracks.clear();
     mpLatestKeyframesMatches.clear();
-}
\ No newline at end of file
+}
```

`include/basalt/vi_estimator/local_mapper.h`, rewritten. The removed declarations moved to `MapperBase`.

```cpp
#pragma once

#include <tbb/concurrent_queue.h>

#include <atomic>
#include <memory>

#include "basalt/vi_estimator/nfr_mapper.h"

namespace basalt {

class LocalMapper : public basalt::NfrMapper {
public:
    using Scalar = double;
    using Ptr = std::shared_ptr<LocalMapper>;

    LocalMapper(const Calibration<double>& calib, const VioConfig& config,
                const Logger::Ptr& logger = nullptr);
    ~LocalMapper();

    void SetMarginalisationDataInputQueue(
        tbb::concurrent_bounded_queue<MargData::Ptr>* queue);
    void IngestMargData(MargData::Ptr& data);

    void AddKeyframeState(
        const Keyframe& kf,
        const GravityScaleCorrectionLog::Entry* carry) override;
    int IngestAuxiliaryInputs(bool& nullReceived) override;
    void RemoveKeyframeState(int64_t t_ns) override;
    void OptimiseMap(double& optimise1Seconds, double& filterOutliersSeconds,
                     double& optimise2Seconds) override;
    void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& correction) override;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::atomic<bool> mpIsMargDataInputQueueSet{false};

private:
    tbb::concurrent_bounded_queue<MargData::Ptr>* mpMargInputQueue = nullptr;

    static void TransformMargDataBySim3(
        MargData& data, const GravityScaleCorrectionLog::Entry& correction);
    void PruneFactorsWithUnknownKeyframes(size_t relBegin, size_t rpBegin);
};

}  // namespace basalt
```

`src/vi_estimator/local_mapper.cpp`, rewritten. It keeps the constructor, the marginalisation packet path and today's `ApplyGravityScaleCorrection`, and gains the four overrides. The commented `ComputeCovisibility` block stays.

```cpp
#include "basalt/vi_estimator/local_mapper.h"

#include <basalt/hash_bow/hash_bow.h>
#include <basalt/utils/keypoints.h>

#include <algorithm>
#include <basalt/camera/stereographic_param.hpp>
#include <chrono>
#include <iostream>

namespace basalt {

// ═══════════════════════════════════════════════════════════════════
// Construction / Destruction / Lifecycle
// ═══════════════════════════════════════════════════════════════════

LocalMapper::LocalMapper(const Calibration<double>& calib,
                         const VioConfig& config, const Logger::Ptr& logger)
    : NfrMapper(calib, config, logger) {
    // Replace NfrMapper's TBB-backed HashBow with the STL-backed variant that
    // supports RemoveKeyframes (needed for keyframe culling).
    hash_bow_database =
        std::make_shared<HashBowStl<256>>(config.mapper_bow_num_bits);
    // Only this estimator reads covisibility.
    lmdb.EnableCovisibilityTracking(true);
}

LocalMapper::~LocalMapper() { Stop(); }

void LocalMapper::SetMarginalisationDataInputQueue(
    tbb::concurrent_bounded_queue<MargData::Ptr>* queue) {
    mpMargInputQueue = queue;
    mpIsMargDataInputQueueSet = true;
}

void LocalMapper::ApplyGravityScaleCorrection(
    const GravityScaleCorrectionLog::Entry& correction) {
    for (auto& [t_ns, state] : frame_poses) {
        state = PoseStateWithLin<double>(t_ns, correction.Apply(state.getPose()));
    }

    for (const auto& kv : lmdb.getLandmarks()) {
        lmdb.getLandmark(kv.first).inv_dist /= correction.mScale;
    }

    Sophus::Matrix6d D_inv = Sophus::Matrix6d::Identity();
    D_inv.topLeftCorner<3, 3>() /= correction.mScale;
    for (RelPoseFactor& rpf : rel_pose_factors) {
        rpf.T_i_j.translation() *= correction.mScale;
        rpf.cov_inv = D_inv * rpf.cov_inv * D_inv;
    }

    for (RollPitchFactor& rpf : roll_pitch_factors) {
        rpf.R_w_i_meas = correction.mQ * rpf.R_w_i_meas;
    }
}

void LocalMapper::TransformMargDataBySim3(
    MargData& data, const GravityScaleCorrectionLog::Entry& correction) {
    const double s = correction.mScale;
    const Eigen::Matrix3d Q_inv_m = correction.mQ.inverse().matrix();

    for (auto& kv : data.frame_poses) kv.second.TransformBySim3(correction.mQ, s);
    for (auto& kv : data.frame_states) kv.second.TransformBySim3(correction.mQ, s);

    for (const auto& [id, idx] : data.aom.abs_order_map) {
        const int col = idx.first;
        std::vector<std::pair<int, Eigen::Matrix3d>> blocks = {
            {col, Q_inv_m / s}, {col + 3, Q_inv_m}};
        if (idx.second == POSE_VEL_BIAS_SIZE) {
            blocks.emplace_back(col + 6, Q_inv_m / s);
        }

        for (const auto& [start, M] : blocks) {
            data.abs_H.middleCols(start, 3) = data.abs_H.middleCols(start, 3) * M;
            data.abs_H.middleRows(start, 3) =
                M.transpose() * data.abs_H.middleRows(start, 3);
            data.abs_b.segment<3>(start) =
                M.transpose() * data.abs_b.segment<3>(start);
        }
    }
}

// ═══════════════════════════════════════════════════════════════════
// IngestMargData
// ═══════════════════════════════════════════════════════════════════

void LocalMapper::IngestMargData(MargData::Ptr& data) {
    // Images arrive with the keyframe. Dropping the packet's copy makes
    // processMargData's img_data write inert without altering NfrMapper,
    // which the offline mapper still depends on.
    data->opt_flow_res.clear();

    if (mpGsLog && data->mGsEpoch != mpMapGsEpoch) {
        TransformMargDataBySim3(
            *data, mpGsLog->Between(data->mGsEpoch, mpMapGsEpoch));
        data->mGsEpoch = mpMapGsEpoch;
    }

    const size_t relBegin = rel_pose_factors.size();
    const size_t rpBegin = roll_pitch_factors.size();

    // Inherited factor extraction (mutates data).
    processMargData(*data);
    const bool valid = extractNonlinearFactors(*data);
    if (!valid) return;

    // Refresh only keyframes the mapper already holds. Insertion is
    // deliberately absent, so a keyframe removed by CullRedundantKeyframes is
    // never resurrected by a later marginalisation packet.
    for (const auto& kv : data->frame_poses) {
        if (data->kfs_all.count(kv.first) == 0) continue;
        auto it = frame_poses.find(kv.first);
        if (it == frame_poses.end()) continue;
        it->second =
            PoseStateWithLin<double>(kv.second.getT_ns(), kv.second.getPose());
    }
    PruneFactorsWithUnknownKeyframes(relBegin, rpBegin);
}

// ═══════════════════════════════════════════════════════════════════
// PruneFactorsWithUnknownKeyframes
// ═══════════════════════════════════════════════════════════════════

// extractNonlinearFactors draws its endpoints from the packet, so it can name
// keyframes the mapper has culled. Both the BA reduce and computeRelPose /
// computeRollPitch read those endpoints with frame_poses.at, which throws.
void LocalMapper::PruneFactorsWithUnknownKeyframes(size_t relBegin,
                                                   size_t rpBegin) {
    auto known = [this](int64_t t) { return frame_poses.count(t) > 0; };

    rel_pose_factors.erase(
        std::remove_if(
            rel_pose_factors.begin() + static_cast<std::ptrdiff_t>(relBegin),
            rel_pose_factors.end(),
            [&](const RelPoseFactor& f) {
                return !known(f.t_i_ns) || !known(f.t_j_ns);
            }),
        rel_pose_factors.end());

    roll_pitch_factors.erase(
        std::remove_if(
            roll_pitch_factors.begin() + static_cast<std::ptrdiff_t>(rpBegin),
            roll_pitch_factors.end(),
            [&](const RollPitchFactor& f) { return !known(f.t_ns); }),
        roll_pitch_factors.end());
}

// ═══════════════════════════════════════════════════════════════════
// Mapper specific steps
// ═══════════════════════════════════════════════════════════════════

void LocalMapper::AddKeyframeState(
    const Keyframe& kf, const GravityScaleCorrectionLog::Entry* carry) {
    // Rebuilt rather than copied so linearized stays false, which
    // NfrMapper::optimize asserts before applying an increment.
    Sophus::SE3d T_w_i = kf.pose.getPose();
    if (carry) T_w_i = carry->Apply(T_w_i);
    frame_poses[kf.timestamp] = PoseStateWithLin<double>(kf.timestamp, T_w_i);
}

int LocalMapper::IngestAuxiliaryInputs(bool& nullReceived) {
    std::vector<MargData::Ptr> vecData;
    MargData::Ptr data;
    while (mpMargInputQueue && mpMargInputQueue->try_pop(data)) {
        if (!data) {
            nullReceived = true;
            break;
        }
        vecData.push_back(data);
    }
    for (MargData::Ptr& packet : vecData) {
        IngestMargData(packet);
    }
    return int(vecData.size());
}

void LocalMapper::RemoveKeyframeState(int64_t t_ns) {
    rel_pose_factors.erase(
        std::remove_if(rel_pose_factors.begin(), rel_pose_factors.end(),
                       [t_ns](const RelPoseFactor& f) {
                           return f.t_i_ns == t_ns || f.t_j_ns == t_ns;
                       }),
        rel_pose_factors.end());
    roll_pitch_factors.erase(
        std::remove_if(
            roll_pitch_factors.begin(), roll_pitch_factors.end(),
            [t_ns](const RollPitchFactor& f) { return f.t_ns == t_ns; }),
        roll_pitch_factors.end());
    frame_poses.erase(t_ns);
}

void LocalMapper::OptimiseMap(double& optimise1Seconds,
                              double& filterOutliersSeconds,
                              double& optimise2Seconds) {
    auto tStep = std::chrono::high_resolution_clock::now();
    optimize(mpOptIterations, 0);
    auto tEnd = std::chrono::high_resolution_clock::now();
    optimise1Seconds = std::chrono::duration<double>(tEnd - tStep).count();

    tStep = std::chrono::high_resolution_clock::now();
    // The hard-coded 4 deleted every landmark left
    // with fewer than four inlier observations, and the measured histogram
    // peaks at two and three, so it removed 150 to 250 landmarks per cycle.
    // filterOutliers(mpFilterOutlierThreshold, 4);
    const size_t nLmBeforeFilter = lmdb.numLandmarks();
    filterOutliers(mpFilterOutlierThreshold, mpFilterMinObs);
    mpLogger->AddMapFilter(LatestKeyframeTNs(), int(nLmBeforeFilter),
                           int(lmdb.numLandmarks()), mpFilterMinObs,
                           mpFilterOutlierThreshold);
    // mpLogger->PrintMapFilter();
    tEnd = std::chrono::high_resolution_clock::now();
    filterOutliersSeconds = std::chrono::duration<double>(tEnd - tStep).count();

    tStep = std::chrono::high_resolution_clock::now();
    optimize(mpOptIterations, 1);
    tEnd = std::chrono::high_resolution_clock::now();
    optimise2Seconds = std::chrono::duration<double>(tEnd - tStep).count();
}

// ═══════════════════════════════════════════════════════════════════
// ComputeCovisibility
// ═══════════════════════════════════════════════════════════════════

// size_t LocalMapper::ComputeCovisibility(int64_t tid_a, int64_t tid_b,
//                                         int num_cameras) {
//     size_t covisibility = 0;
//     for (int i = 0; i < num_cameras; i++) {
//         for (int j = 0; j < num_cameras; j++) {
//             covisibility += lmdb.getObservationsCountForPair(
//                 TimeCamId(tid_a, i), TimeCamId(tid_b, j));
//             covisibility += lmdb.getObservationsCountForPair(
//                 TimeCamId(tid_b, j), TimeCamId(tid_a, i));
//         }
//     }
//     return covisibility;
// }

}  // namespace basalt
```

`NfrMapper` and the library source list.

```diff
--- a/include/basalt/vi_estimator/nfr_mapper.h
+++ b/include/basalt/vi_estimator/nfr_mapper.h
@@ -36,6 +36,7 @@
 
 #include <basalt/utils/common_types.h>
 #include <basalt/utils/nfr.h>
+#include <basalt/vi_estimator/mapper_base.h>
 #include <basalt/vi_estimator/sc_ba_base.h>
 #include <basalt/vi_estimator/vio_estimator.h>
 #include <tbb/concurrent_unordered_map.h>
@@ -55,7 +56,8 @@
 template <size_t N>
 class HashBow;
 
-class NfrMapper : public ScBundleAdjustmentBase<double> {
+class NfrMapper : public ScBundleAdjustmentBase<double>,
+                  public MapperBase<double> {
 public:
     using Scalar = double;
 
@@ -171,6 +173,9 @@
     NfrMapper(const basalt::Calibration<double>& calib,
               const VioConfig& config, const Logger::Ptr& logger = nullptr);
 
+    BundleAdjustmentBase<double>& Ba() override { return *this; }
+    const BundleAdjustmentBase<double>& Ba() const override { return *this; }
+
     void addMargData(basalt::MargData::Ptr& data);
 
     void processMargData(basalt::MargData& m);
@@ -185,14 +190,6 @@
 
     void computeRollPitch(double& roll_pitch_error);
 
-    void detect_keypoints();
-
-    void detect_timestamp_keypoints(int64_t frame_id,
-                                    OpticalFlowInput::Ptr data);
-
-    // Feature matching and inlier filtering for stereo pairs with known pose
-    void match_stereo();
-
     void match_all();
 
     void build_tracks();
@@ -204,25 +201,6 @@
     Eigen::aligned_vector<RollPitchFactor> roll_pitch_factors;
     Eigen::aligned_vector<RelPoseFactor> rel_pose_factors;
 
-    std::unordered_map<int64_t, OpticalFlowInput::Ptr> img_data;
-
-    Corners feature_corners;
-
-    Matches feature_matches;
-
-    FeatureTracks feature_tracks;
-
-    // Base-pointer to allow LocalMapper to swap in a HashBowStl<256> instance
-    // for single-threaded incremental mapping. NfrMapper's constructor still
-    // assigns a HashBow<256> (TBB-backed) by default to preserve the offline
-    // mapper's concurrent-insertion semantics.
-    std::shared_ptr<HashBowBase<256>> hash_bow_database;
-
-    VioConfig config;
-
     double lambda, min_lambda, max_lambda, lambda_vee;
-
-    bool mpVioDebugMode;
-    Logger::Ptr mpLogger;
 };
 }  // namespace basalt
--- a/src/vi_estimator/nfr_mapper.cpp
+++ b/src/vi_estimator/nfr_mapper.cpp
@@ -45,13 +45,11 @@
 
 NfrMapper::NfrMapper(const Calibration<double>& calib, const VioConfig& config,
                      const Logger::Ptr& logger)
-    : config(config),
+    : MapperBase<double>(config, logger),
       lambda(config.mapper_lm_lambda_min),
       min_lambda(config.mapper_lm_lambda_min),
       max_lambda(config.mapper_lm_lambda_max),
-      lambda_vee(2),
-      mpVioDebugMode(config.vio_debug),
-      mpLogger(logger ? logger : Logger::Disabled()) {
+      lambda_vee(2) {
     this->calib = calib;
     this->obs_std_dev = config.mapper_obs_std_dev;
     this->huber_thresh = config.mapper_obs_huber_thresh;
@@ -477,125 +475,6 @@
 (NfrMapper::detect_timestamp_keypoints, detect_keypoints and match_stereo,
  lines 480 to 597, are deleted. Their bodies appear in mapper_base.cpp.)
```

```diff
--- a/CMakeLists.txt
+++ b/CMakeLists.txt
@@ -398,6 +398,7 @@
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/sqrt_keypoint_vo.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/vio_estimator.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/local_mapper.cpp
+    ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/mapper_base.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/controller.cpp
 )
```

Backwards compatibility. Behaviour preserving. With `frame_states` empty, every helper equals the expression it replaced, `KeyframeIds` returns the same sorted timestamps `SelectKeyframesToCull` sorted itself, the cull steps run in the same order, `cycleTNs` is read before `OptimiseMap` instead of after the first `optimize`, which leaves the keyframe set unchanged, and the pose callback receives a copy of `frame_poses` instead of a reference. `src/mapper.cpp`, `src/mapper_sim.cpp` and `src/mapper_sim_naive.cpp` use `img_data`, `feature_corners`, `feature_matches`, `feature_tracks`, `detect_keypoints` and `match_stereo`, which remain public through `MapperBase`, and the rest from `NfrMapper`, which keeps them. `LocalMapper::build_tracks` and `LocalMapper::setup_opt` are removed. Their only caller was `MapLocally`, and no test or tool calls them.

Validation. Syntax check passed for `mapper_base.cpp`, `local_mapper.cpp`, `nfr_mapper.cpp` and `controller.cpp`. On the host, `test_nfr` and the offline `basalt_mapper`. Five replays each of `/ws/data/telemetry_72` before and after, comparing the distributions of `map_setup_opt.csv`, `map_cull.csv` and `map_cycle_timing.csv` and the se3 ATE, since the mapper's thread timing makes byte equality impossible.

### 4.5 Change 5. `LocalMapperVI` and its selection

Need. The visual inertial mapper of §2, selected by `local_mapper_type`.

Design. `LocalMapperVI` derives from `SqrtBundleAdjustmentBase<double>` for the map store and the linearisation machinery, and from `MapperBase<double>` for the pipeline. It overrides five of the six steps.

1. `AddKeyframeState` writes the full state, carried to the map's epoch by the estimator's correction when one applies, and creates the inertial factor if the keyframe's predecessor is the newest held keyframe and its samples run from after the predecessor to its own timestamp. Otherwise a new inertial chain starts at this keyframe.
2. `IsCullable` refuses an interior cull whose merged interval, measured between the surviving neighbours in `alive`, exceeds `local_mapper_vi_max_imu_span_s`. Checking against `alive` covers two adjacent keyframes selected in one pass.
3. `RemoveKeyframeState` merges the two intervals around an interior keyframe and integrates the merged one again, or discards the single factor of an end keyframe.
4. `OptimiseMap` reintegrates stale factors (§2.3.2 Step 3), runs `Optimise`, `filterOutliers` and `Optimise`.
5. `Optimise` is a Levenberg Marquardt loop written from scratch on `LinearizationAbsQR` with no prior, holding the four columns of §2.1.5. The damping, acceptance test and lambda schedule copy those of `SqrtKeypointVioEstimator::optimize` (`context/vio_opt.md` §8.3 and §10). It uses `vio_lm_lambda_initial`, `vio_lm_lambda_min` and `vio_lm_lambda_max`. A keyframe without any inertial factor has zero gradient and only damping on its velocity and bias columns, so its step there is exactly zero.
6. `ApplyGravityScaleCorrection` maps every state, velocity included, by the similarity and divides inverse distances by its scale, as `LocalMapper` does (§2.5).

`include/basalt/vi_estimator/local_mapper_vi.h`, new.

```cpp
#pragma once

#include <basalt/imu/preintegration.h>
#include <basalt/vi_estimator/mapper_base.h>
#include <basalt/vi_estimator/sqrt_ba_base.h>

#include <map>
#include <memory>
#include <vector>

namespace basalt {

// Local mapper whose keyframes hold pose, velocity and biases, joined in time
// order by inertial factors integrated from the samples of each interval.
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

    Vec3 mpG;
    Vec3 mpGyroBiasSqrtWeight, mpAccelBiasSqrtWeight;
    Vec3 mpAccelCov, mpGyroCov;
    double mpMaxImuSpanS;
    double mpReintegrateBgThresh;
    double mpLambdaInitial, mpLambdaMin, mpLambdaMax;

    // Integrates the interval ending at endTNs at its first keyframe's
    // current biases into mImuMeas.
    void Integrate(int64_t endTNs);
    // Integrates again every interval whose first keyframe's gyroscope bias
    // moved beyond the threshold, and returns how many.
    int ReintegrateStale();
    void Optimise(int numIterations, int optPass, int reintegrated);
};

}  // namespace basalt
```

`src/vi_estimator/local_mapper_vi.cpp`, new.

```cpp
#include "basalt/vi_estimator/local_mapper_vi.h"

#include <basalt/hash_bow/hash_bow.h>
#include <basalt/linearization/linearization_base.hpp>
#include <basalt/vi_estimator/sc_ba_base.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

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
    mpReintegrateBgThresh = config.local_mapper_vi_reintegrate_bg_thresh;
    mpLambdaInitial = config.vio_lm_lambda_initial;
    mpLambdaMin = config.vio_lm_lambda_min;
    mpLambdaMax = config.vio_lm_lambda_max;
}

LocalMapperVI::~LocalMapperVI() { Stop(); }

void LocalMapperVI::AddKeyframeState(
    const Keyframe& kf, const GravityScaleCorrectionLog::Entry* carry) {
    const int64_t t_ns = kf.timestamp;
    Sophus::SE3d T_w_i = kf.pose.getPose();
    Vec3 vel_w_i = kf.mState.vel_w_i;
    if (carry) {
        T_w_i = carry->Apply(T_w_i);
        vel_w_i = carry->mScale * (carry->mQ * vel_w_i);
    }

    const int64_t latest =
        frame_states.empty() ? -1 : frame_states.rbegin()->first;
    frame_states[t_ns] = PoseVelBiasStateWithLin<double>(
        t_ns, T_w_i, vel_w_i, kf.mState.bias_gyro, kf.mState.bias_accel,
        false);

    // An inertial factor needs the newest held keyframe as predecessor and
    // the samples of the whole interval, else a new chain starts here.
    const std::vector<ImuData<double>>& vSamples = kf.mvImuSamples;
    if (latest < 0 || kf.mPrevKfTNs != latest || vSamples.empty() ||
        vSamples.front().t_ns <= latest || vSamples.back().t_ns != t_ns)
        return;

    Interval& interval = mpIntervals[t_ns];
    interval.mStartTNs = latest;
    interval.mvSamples = vSamples;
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
    const int reintegrated = ReintegrateStale();

    auto tStep = std::chrono::high_resolution_clock::now();
    Optimise(mpOptIterations, 0, reintegrated);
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

    tStep = std::chrono::high_resolution_clock::now();
    Optimise(mpOptIterations, 1, 0);
    tEnd = std::chrono::high_resolution_clock::now();
    optimise2Seconds = std::chrono::duration<double>(tEnd - tStep).count();
}

void LocalMapperVI::Optimise(int numIterations, int optPass,
                             int reintegrated) {
    if (frame_states.size() < 2) return;

    AbsOrderMap aom;
    for (const auto& kv : frame_states) {
        aom.abs_order_map[kv.first] =
            std::make_pair(int(aom.total_size), POSE_VEL_BIAS_SIZE);
        aom.total_size += POSE_VEL_BIAS_SIZE;
        aom.items++;
    }

    // Holding the oldest keyframe's position and yaw removes the four
    // directions neither vision nor inertia observes.
    const int anchor = aom.abs_order_map.begin()->second.first;
    const std::array<int, 4> vHeld = {anchor, anchor + 1, anchor + 2,
                                      anchor + 5};

    ImuLinData<double> ild = {mpG, mpGyroBiasSqrtWeight, mpAccelBiasSqrtWeight,
                              {}};
    for (const auto& kv : mImuMeas) ild.imu_meas[kv.first] = &kv.second;

    LinearizationBase<double, POSE_SIZE>::Options lqrOptions;
    lqrOptions.lb_options.huber_parameter = huber_thresh;
    lqrOptions.lb_options.obs_std_dev = obs_std_dev;
    lqrOptions.linearization_type = LinearizationType::ABS_QR;
    std::unique_ptr<LinearizationBase<double, POSE_SIZE>> lqr =
        LinearizationBase<double, POSE_SIZE>::create(this, aom, lqrOptions,
                                                     nullptr, &ild);

    double lambda = mpLambdaInitial;
    double lambdaVee = 2;
    double errorBefore = 0;
    double visualError = 0, imuError = 0, bgError = 0, baError = 0;
    int iterations = 0, rejected = 0;
    bool terminated = false;

    for (; iterations < numIterations && !terminated; iterations++) {
        const double errorTotal = lqr->linearizeProblem();
        if (iterations == 0) errorBefore = errorTotal;
        lqr->performQR();

        MatX H;
        VecX b;
        lqr->get_dense_H_b(H, b);
        for (const int c : vHeld) {
            H.row(c).setZero();
            H.col(c).setZero();
            H(c, c) = 1;
            b[c] = 0;
        }

        MatX H_damped = H;
        H_damped.diagonal() += (H.diagonal() * lambda).cwiseMax(mpLambdaMin);
        const VecX inc = -H_damped.ldlt().solve(b);
        if (!inc.array().isFinite().all()) {
            lambda *= lambdaVee;
            lambdaVee *= 2;
            terminated = lambda > mpLambdaMax;
            continue;
        }

        backup();
        const double lDiff = lqr->backSubstitute(inc);
        for (auto& [t_ns, state] : frame_states) {
            state.applyInc(inc.segment<POSE_VEL_BIAS_SIZE>(
                aom.abs_order_map.at(t_ns).first));
        }

        double visual = 0, imu = 0, bg = 0, ba = 0;
        computeError(visual);
        ScBundleAdjustmentBase<double>::computeImuError(
            aom, imu, bg, ba, frame_states, mImuMeas,
            mpGyroBiasSqrtWeight.array().square(),
            mpAccelBiasSqrtWeight.array().square(), mpG);
        const double fDiff = errorTotal - (visual + imu + bg + ba);

        if (lDiff > 0 && fDiff > 0) {
            lambda *= std::max(1.0 / 3, 1 - std::pow(2 * fDiff / lDiff - 1, 3));
            lambda = std::max(mpLambdaMin, lambda);
            lambdaVee = 2;
            visualError = visual;
            imuError = imu;
            bgError = bg;
            baError = ba;
            terminated =
                fDiff < 1e-6 || inc.array().abs().maxCoeff() < 1e-4;
        } else {
            restore();
            ++rejected;
            lambda *= lambdaVee;
            lambdaVee *= 2;
            terminated = lambda > mpLambdaMax;
        }
    }

    mpLogger->AddMapViOpt(LatestKeyframeTNs(), optPass, iterations, rejected,
                          errorBefore, visualError, imuError, bgError, baError,
                          lambda, int(frame_states.size()),
                          int(mImuMeas.size()), int(lmdb.numLandmarks()),
                          reintegrated);
}

void LocalMapperVI::ApplyGravityScaleCorrection(
    const GravityScaleCorrectionLog::Entry& correction) {
    for (auto& [t_ns, state] : frame_states) {
        state.TransformBySim3(correction.mQ, correction.mScale);
    }
    for (const auto& kv : lmdb.getLandmarks()) {
        lmdb.getLandmark(kv.first).inv_dist /= correction.mScale;
    }
}

}  // namespace basalt
```

Selection in the controller, the two consumers of the mapper object, the `map_vi_opt.csv` record, and the source list. `GetLocalMapper` keeps its signature and returns null in `VI` mode. `GetMapper` returns whichever mapper was selected. The visualiser and `basalt_slam.cpp` use only `out_vis_queue`, `NumKeyframes` and `mpMaxLocalMapSize`, so they move to `GetMapper`. In `VI` mode `out_marg_queue` stays null, so the estimator builds no packet and pushes no sentinel into it (`src/vi_estimator/sqrt_keypoint_vio.cpp:245`), and the keyframe queue's sentinel still releases the mapper at shutdown.

```diff
--- a/include/basalt/controller.h
+++ b/include/basalt/controller.h
@@ -3,6 +3,7 @@
 #include <basalt/optical_flow/optical_flow.h>
 #include <basalt/utils/vio_config.h>
 #include <basalt/vi_estimator/local_mapper.h>
+#include <basalt/vi_estimator/local_mapper_vi.h>
 #include <basalt/vi_estimator/vio_estimator.h>
 #include <basalt/visualisation/utils.h>  // basalt::GtPose
 
@@ -63,6 +64,8 @@
                         std::optional<Sophus::SE3d> gtcw = std::nullopt);
 
     std::shared_ptr<basalt::LocalMapper> GetLocalMapper() const;
+    // The mapper selected by local_mapper_type, never null after initialize.
+    std::shared_ptr<basalt::MapperBase<double>> GetMapper() const;
     basalt::VioEstimatorBase<double>::Ptr GetVIO() const;
     basalt::OpticalFlowBase::Ptr GetOpticalFlow() const;
     basalt::Calibration<double>& GetCalibration();
@@ -92,6 +95,7 @@
     tbb::concurrent_bounded_queue<basalt::MargData::Ptr> local_map_input_queue_;
     tbb::concurrent_bounded_queue<basalt::Keyframe::Ptr> local_map_kf_queue_;
     std::shared_ptr<basalt::LocalMapper> local_mapper_;
+    std::shared_ptr<basalt::MapperBase<double>> mpMapper;
 
     basalt::Logger::Ptr mpLogger;
 
--- a/src/controller.cpp
+++ b/src/controller.cpp
@@ -91,8 +91,8 @@
     // (4) Local mapper receives nullptr from VIO → exits its loop.
     //     Stop() joins the mapper thread.
     std::cout << "Stopping Local Mapping" << std::endl;
-    if (local_mapper_) {
-        local_mapper_->Stop();
+    if (mpMapper) {
+        mpMapper->Stop();
     }
     std::cout << "Local Mapping Stopped" << std::endl;
 
@@ -203,25 +203,31 @@
     }
 
     // 4. Wire VIO outputs to the local mapper input queues. The keyframe queue
-    //    drives the mapper, the marginalisation queue refines what it holds.
-    local_map_input_queue_.set_capacity(10);
-    vio_estimator_->out_marg_queue = &local_map_input_queue_;
-
+    //    drives the mapper, the marginalisation queue refines what the
+    //    non linear factor recovery mapper holds.
     local_map_kf_queue_.set_capacity(100);
     vio_estimator_->mpKFOutputQueue = &local_map_kf_queue_;
 
-    // 5. Create and wire the local mapper.
-    local_mapper_ =
-        std::make_shared<basalt::LocalMapper>(calib_, vio_config_, mpLogger);
-    local_mapper_->SetMarginalisationDataInputQueue(&local_map_input_queue_);
-    local_mapper_->SetKFInputQueue(&local_map_kf_queue_);
-    local_mapper_->SetGravityScaleCorrectionLog(
-        vio_estimator_->mGsCorrectionLog);
-    local_mapper_->SetVIOPoseUpdateCallback(
+    // 5. Create and wire the local mapper selected by local_mapper_type.
+    if (vio_config_.local_mapper_type == basalt::LocalMapperType::VI) {
+        mpMapper = std::make_shared<basalt::LocalMapperVI>(calib_, vio_config_,
+                                                           mpLogger);
+    } else {
+        local_map_input_queue_.set_capacity(10);
+        vio_estimator_->out_marg_queue = &local_map_input_queue_;
+        local_mapper_ = std::make_shared<basalt::LocalMapper>(
+            calib_, vio_config_, mpLogger);
+        local_mapper_->SetMarginalisationDataInputQueue(
+            &local_map_input_queue_);
+        mpMapper = local_mapper_;
+    }
+    mpMapper->SetKFInputQueue(&local_map_kf_queue_);
+    mpMapper->SetGravityScaleCorrectionLog(vio_estimator_->mGsCorrectionLog);
+    mpMapper->SetVIOPoseUpdateCallback(
         [this](const auto& poses, int64_t gsEpoch) {
             vio_estimator_->QueuePoseUpdates(poses, gsEpoch);
         });
-    local_mapper_->Initialise();
+    mpMapper->Initialise();
 
     if (mpUseProducerConsumerArchitecture) {
         // 6. Connect Queues for producer consumer architecture
@@ -354,6 +360,10 @@
     return local_mapper_;
 }
 
+std::shared_ptr<basalt::MapperBase<double>> Controller::GetMapper() const {
+    return mpMapper;
+}
+
 basalt::VioEstimatorBase<double>::Ptr Controller::GetVIO() const {
     return vio_estimator_;
 }
--- a/include/basalt/visualisation/visualiser.h
+++ b/include/basalt/visualisation/visualiser.h
@@ -59,7 +59,7 @@
     basalt::Controller& mpController;
     basalt::Calibration<double>& mpCalib;
     basalt::VioEstimatorBase<double>::Ptr mpVio;
-    std::shared_ptr<basalt::LocalMapper> mpLocalMapper;
+    std::shared_ptr<basalt::MapperBase<double>> mpLocalMapper;
     // Held only to read patch_coord for the optical-flow overlay (G1).
     basalt::OpticalFlowBase::Ptr mpOpticalFlow;
 
--- a/src/visualisation/visualiser.cpp
+++ b/src/visualisation/visualiser.cpp
@@ -23,7 +23,7 @@
     : mpController(controller),
       mpCalib(controller.GetCalibration()),
       mpVio(controller.GetVIO()),
-      mpLocalMapper(controller.GetLocalMapper()),
+      mpLocalMapper(controller.GetMapper()),
       mpOpticalFlow(controller.GetOpticalFlow()) {}
 
 SlamVisualiser::~SlamVisualiser() { Stop(); }
--- a/src/basalt_slam.cpp
+++ b/src/basalt_slam.cpp
@@ -249,14 +249,14 @@
     }
 
     // ── Test assertions ─────────────────────────────────────────────
-    auto local_mapper = controller->GetLocalMapper();
+    auto local_mapper = controller->GetMapper();
 
     if (!local_mapper) {
         std::cerr << "FAIL: LocalMapper is null" << std::endl;
         return 1;
     }
 
-    size_t fp_size = local_mapper->frame_poses.size();
+    size_t fp_size = local_mapper->NumKeyframes();
     size_t max_size = local_mapper->mpMaxLocalMapSize;
 
     std::cout << "LocalMapper frame_poses.size() = " << fp_size << std::endl;
--- a/include/basalt/utils/logger.h
+++ b/include/basalt/utils/logger.h
@@ -372,6 +372,12 @@
                      double thresh);
     void PrintMapFilter();
 
+    void AddMapViOpt(int64_t tNs, int optPass, int iterations, int rejected,
+                     double errorBefore, double visual, double imu, double bg,
+                     double ba, double lambda, int keyframes, int imuFactors,
+                     int landmarks, int reintegrated);
+    void PrintMapViOpt();
+
     void AddMapPublish(int64_t tNs, int points, int keyframes,
                       int lmdbLandmarks, int hostKfs);
     void PrintMapPublish();
--- a/src/utils/logger.cpp
+++ b/src/utils/logger.cpp
@@ -575,6 +575,13 @@
              {{"t_ns", "ns"}, {"lm_before", "count"}, {"lm_after", "count"},
               {"min_obs", "count"}, {"thresh", "f"}});
 
+    Register("map_vi_opt", "[Local Mapper][vi-opt]",
+             {{"t_ns", "ns"}, {"opt_pass", "count"}, {"iterations", "count"},
+              {"rejected", "count"}, {"error_before", "f"}, {"visual", "f"},
+              {"imu", "f"}, {"bg", "f"}, {"ba", "f"}, {"lambda", "f"},
+              {"keyframes", "count"}, {"imu_factors", "count"},
+              {"landmarks", "count"}, {"reintegrated", "count"}});
+
     Register("map_publish", "[Local Mapper][publish]",
              {{"t_ns", "ns"}, {"points", "count"}, {"keyframes", "count"},
               {"lmdb_landmarks", "count"}, {"host_kfs", "count"}});
@@ -1504,6 +1511,31 @@
 
 void Logger::PrintMapFilter() { Emit("map_filter"); }
 
+void Logger::AddMapViOpt(int64_t tNs, int optPass, int iterations, int rejected,
+                         double errorBefore, double visual, double imu,
+                         double bg, double ba, double lambda, int keyframes,
+                         int imuFactors, int landmarks, int reintegrated) {
+    if (!mpEnabled) return;
+    AggregateStats& s = mpAggregates.at("map_vi_opt");
+    s.add_int("t_ns", tNs);
+    s.add("opt_pass", double(optPass));
+    s.add("iterations", double(iterations));
+    s.add("rejected", double(rejected));
+    s.add("error_before", errorBefore);
+    s.add("visual", visual);
+    s.add("imu", imu);
+    s.add("bg", bg);
+    s.add("ba", ba);
+    s.add("lambda", lambda);
+    s.add("keyframes", double(keyframes));
+    s.add("imu_factors", double(imuFactors));
+    s.add("landmarks", double(landmarks));
+    s.add("reintegrated", double(reintegrated));
+    s.CommitRow();
+}
+
+void Logger::PrintMapViOpt() { Emit("map_vi_opt"); }
+
 void Logger::AddMapPublish(int64_t tNs, int points, int keyframes,
                            int lmdbLandmarks, int hostKfs) {
     if (!mpEnabled) return;
--- a/CMakeLists.txt
+++ b/CMakeLists.txt
@@ -398,6 +398,7 @@
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/sqrt_keypoint_vo.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/vio_estimator.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/local_mapper.cpp
+    ${CMAKE_CURRENT_SOURCE_DIR}/src/vi_estimator/local_mapper_vi.cpp
     ${CMAKE_CURRENT_SOURCE_DIR}/src/controller.cpp
 )
 
```

Backwards compatibility. `VI` is the default in the code and in every configuration file, so the default pipeline changes at this change. The `NFR` branch wires exactly today's objects and queues, with `mpMapper` pointing at the same `LocalMapper`, and selecting it together with `local_mapper_kf_max_interval_s` 0.0 restores today's behaviour. `GetLocalMapper` returns null in `VI` mode, and its only callers, the visualiser and `basalt_slam.cpp`, move to `GetMapper` in this change.

Validation. Syntax check passed for `local_mapper_vi.cpp`, `controller.cpp` and `logger.cpp`. On the host, replays of `telemetry_72`, `telemetry_73` and `telemetry_40` at the defaults, five each, against five each with `NFR` and 0.0. Check that the map follows each correction of the period without a seam between consecutive keyframes, and that the inertial residuals of `map_vi_opt.csv` settle within a few cycles after a coarse installation. Check that every interval joins its neighbours and that `map_vi_opt.csv` shows a decreasing cost with few rejected steps. Compare the mapper's keyframe trajectory against ground truth by sim3 and se3 ATE, and its sim3 scale against the estimator's, with the local map term of `doc/VIO.md` §3.2.9 on and off. Measure the resident memory and the cycle time at 30 keyframes. Confirm `Stop` returns.

### 4.6 Change 6. Keyframe spacing, batch ingestion and a non blocking tap

Need. §2.6. As first implemented the mapper took 1102 ms per cycle against a 167 ms budget, fell 29 s of flight behind, and its stalling propagated into the estimator.

Design. Three changes, the first two of which make the mapper keep up and the third of which stops a slow mapper ever reaching the estimator.

1. Spacing at the input. `MapperBase::IngestKeyframe` asks a new virtual `AcceptKeyframe` before any bookkeeping, so a skipped keyframe costs no front end work at all rather than being ingested and culled later. `LocalMapperVI` accepts a keyframe only when it is at least `local_mapper_vi_kf_min_interval_s` after the last one held. The samples of a skipped keyframe are kept in `mvpPendingSamples` and join the interval of the next keyframe accepted, so the inertial stream stays contiguous and no information from the inertial sensor is lost by thinning. `mpLastSeenTNs` tracks every keyframe seen, accepted or not, and a predecessor that does not match it marks the held samples broken, which starts a new inertial chain instead of integrating across a gap.
2. Batch ingestion. The drain loop of `MapLocally`, present but commented out since the keyframe driven mapper was written, is restored, so every keyframe queued during the last cycle is taken in the next one. Because the optimisation is one cost per cycle, a backlog is absorbed by a larger batch rather than by more cycles. The capacity rule of `SelectKeyframesToCull` then has to remove as many keyframes as the map is over its bound, since a batch adds several per cycle and the rule removed exactly one.
3. A non blocking tap. `PublishKeyframe` uses `try_push`, as the state and visualisation taps have since 2026-08-23 (`context/vio_localmapper_correction_loop.md`). On a refusal the samples are returned to `mvpKfImuSamples` and `mpLastPublishedKfTNs` is left alone, so the refused keyframe's inertial samples join the next one published and the mapper's stream stays contiguous. `debug_finalize` reports the cumulative count.

```diff
--- a/include/basalt/vi_estimator/mapper_base.h
+++ b/include/basalt/vi_estimator/mapper_base.h
@@ -66,6 +66,9 @@
     void match_stereo();
 
     // ── Mapper specific steps ───────────────────────────────────────
+    // Whether the keyframe enters the map. A rejected keyframe costs no
+    // front end work, so an override must take over anything it carries.
+    virtual bool AcceptKeyframe(const Keyframe& /*kf*/) { return true; }
     // Stores a new keyframe, with the similarity carrying it to the map's
     // epoch, or nullptr when none applies.
     virtual void AddKeyframeState(const Keyframe& /*kf*/,
--- a/src/vi_estimator/mapper_base.cpp
+++ b/src/vi_estimator/mapper_base.cpp
@@ -275,14 +275,16 @@
         }
         vKeyframes.push_back(kf);
 
-        // only processing one keyframe at at time
-        // while (mpKFInputQueue->try_pop(kf)) {
-        //     if (!kf) {
-        //         nullReceived = true;
-        //         break;
-        //     }
-        //     vKeyframes.push_back(kf);
-        // }
+        // Every keyframe queued while the last cycle ran is taken now. The
+        // optimisation is one cost per cycle rather than per keyframe, so a
+        // backlog is drained by making the batch larger, not by more cycles.
+        while (mpKFInputQueue->try_pop(kf)) {
+            if (!kf) {
+                nullReceived = true;
+                break;
+            }
+            vKeyframes.push_back(kf);
+        }
         auto tStep = std::chrono::high_resolution_clock::now();
         const double queueWaitSeconds =
             std::chrono::duration<double>(tStep - t1).count();
@@ -422,6 +424,7 @@
 
     const int64_t t_ns = kf->timestamp;
     if (HasKeyframe(t_ns)) return;
+    if (!AcceptKeyframe(*kf)) return;
 
     if (mpGsLog && kf->mGsEpoch != mpMapGsEpoch) {
         const GravityScaleCorrectionLog::Entry carry =
@@ -947,13 +950,20 @@
     // Criterion 2 — capacity. Retained because a keyframe that observes nothing
     // scores zero under the redundancy criterion and is exempted by
     // mpMinObservedForCull, so this is the only path that can remove it.
+    // A batch adds several keyframes per cycle, so the rule removes as many
+    // as the map is over its bound rather than one per cycle.
     bool capacityRuleFired = false;
-    if (NumKeyframes() > mpMaxLocalMapSize && keyframesToCull.empty()) {
+    for (size_t i = 0;
+         NumKeyframes() - keyframesToCull.size() > mpMaxLocalMapSize &&
+         i < ordered.size();
+         ++i) {
+        if (std::find(keyframesToCull.begin(), keyframesToCull.end(),
+                      ordered[i]) != keyframesToCull.end())
+            continue;
         if (mpVioDebugMode)
             std::cout << "[Local Mapper][cull-select] capacity rule, culling "
-                         "oldest keyframe"
-                      << std::endl;
-        keyframesToCull.push_back(ordered.front());
+                      << ordered[i] << std::endl;
+        keyframesToCull.push_back(ordered[i]);
         capacityRuleFired = true;
     }
 
--- a/include/basalt/vi_estimator/local_mapper_vi.h
+++ b/include/basalt/vi_estimator/local_mapper_vi.h
@@ -28,6 +28,7 @@
     BundleAdjustmentBase<double>& Ba() override { return *this; }
     const BundleAdjustmentBase<double>& Ba() const override { return *this; }
 
+    bool AcceptKeyframe(const Keyframe& kf) override;
     void AddKeyframeState(
         const Keyframe& kf,
         const GravityScaleCorrectionLog::Entry* carry) override;
@@ -55,10 +56,17 @@
     // Keyed by the keyframe that ends the interval.
     std::map<int64_t, Interval> mpIntervals;
 
+    // Samples of the keyframes skipped since the last accepted one, in
+    // order, and the timestamp of the last keyframe seen, accepted or not.
+    std::vector<ImuData<double>> mvpPendingSamples;
+    int64_t mpLastSeenTNs = -1;
+    bool mpPendingBroken = false;
+
     Vec3 mpG;
     Vec3 mpGyroBiasSqrtWeight, mpAccelBiasSqrtWeight;
     Vec3 mpAccelCov, mpGyroCov;
     double mpMaxImuSpanS;
+    double mpKfMinIntervalS;
     double mpReintegrateBgThresh;
     double mpLambdaInitial, mpLambdaMin, mpLambdaMax;
 
--- a/src/vi_estimator/local_mapper_vi.cpp
+++ b/src/vi_estimator/local_mapper_vi.cpp
@@ -28,6 +28,7 @@
     mpAccelCov = calib.dicrete_time_accel_noise_std().array().square();
     mpGyroCov = calib.dicrete_time_gyro_noise_std().array().square();
     mpMaxImuSpanS = config.local_mapper_vi_max_imu_span_s;
+    mpKfMinIntervalS = config.local_mapper_vi_kf_min_interval_s;
     mpReintegrateBgThresh = config.local_mapper_vi_reintegrate_bg_thresh;
     mpLambdaInitial = config.vio_lm_lambda_initial;
     mpLambdaMin = config.vio_lm_lambda_min;
@@ -36,6 +37,27 @@
 
 LocalMapperVI::~LocalMapperVI() { Stop(); }
 
+bool LocalMapperVI::AcceptKeyframe(const Keyframe& kf) {
+    // A keyframe whose predecessor is not the last one seen leaves a gap in
+    // the inertial stream, so the samples held so far cannot be joined to it.
+    if (mpLastSeenTNs >= 0 && kf.mPrevKfTNs != mpLastSeenTNs)
+        mpPendingBroken = true;
+    mpLastSeenTNs = kf.timestamp;
+
+    const int64_t latest =
+        frame_states.empty() ? -1 : frame_states.rbegin()->first;
+    if (latest >= 0 && mpKfMinIntervalS > 0 &&
+        double(kf.timestamp - latest) * 1e-9 < mpKfMinIntervalS) {
+        // Skipped for spacing. Its samples belong to the interval that ends
+        // at the next accepted keyframe, so they are held, not dropped.
+        mvpPendingSamples.insert(mvpPendingSamples.end(),
+                                 kf.mvImuSamples.begin(),
+                                 kf.mvImuSamples.end());
+        return false;
+    }
+    return true;
+}
+
 void LocalMapperVI::AddKeyframeState(
     const Keyframe& kf, const GravityScaleCorrectionLog::Entry* carry) {
     const int64_t t_ns = kf.timestamp;
@@ -52,16 +74,24 @@
         t_ns, T_w_i, vel_w_i, kf.mState.bias_gyro, kf.mState.bias_accel,
         false);
 
+    // The interval of this keyframe is the samples held for the keyframes
+    // skipped since the last accepted one followed by its own.
+    std::vector<ImuData<double>> vSamples;
+    vSamples.swap(mvpPendingSamples);
+    const bool broken = mpPendingBroken;
+    mpPendingBroken = false;
+    vSamples.insert(vSamples.end(), kf.mvImuSamples.begin(),
+                    kf.mvImuSamples.end());
+
     // An inertial factor needs the newest held keyframe as predecessor and
     // the samples of the whole interval, else a new chain starts here.
-    const std::vector<ImuData<double>>& vSamples = kf.mvImuSamples;
-    if (latest < 0 || kf.mPrevKfTNs != latest || vSamples.empty() ||
+    if (broken || latest < 0 || vSamples.empty() ||
         vSamples.front().t_ns <= latest || vSamples.back().t_ns != t_ns)
         return;
 
     Interval& interval = mpIntervals[t_ns];
     interval.mStartTNs = latest;
-    interval.mvSamples = vSamples;
+    interval.mvSamples = std::move(vSamples);
     Integrate(t_ns);
 }
 
--- a/include/basalt/vi_estimator/sqrt_keypoint_vio.h
+++ b/include/basalt/vi_estimator/sqrt_keypoint_vio.h
@@ -318,6 +318,8 @@
     // Samples integrated since the last keyframe published to the mapper.
     std::vector<ImuData<double>> mvpKfImuSamples;
     int64_t mpLastPublishedKfTNs = -1;
+    // Keyframes the mapper's queue refused, cumulative.
+    int64_t mpKfQueueDropped = 0;
 
     struct GsAnchor {
         Vec3 dir;
--- a/src/vi_estimator/sqrt_keypoint_vio.cpp
+++ b/src/vi_estimator/sqrt_keypoint_vio.cpp
@@ -2429,10 +2429,18 @@
     }
     kf->mState = it_state->second.getState().template cast<double>();
     kf->mPrevKfTNs = mpLastPublishedKfTNs;
-    kf->mvImuSamples = std::move(vSamples);
-    mpLastPublishedKfTNs = last_state_t_ns;
+    kf->mvImuSamples = vSamples;
 
-    this->mpKFOutputQueue->push(kf);
+    // A mapper slower than the keyframe rate must never stall the estimator,
+    // as the state and visualisation taps already ensure. On a refusal the
+    // samples are kept, so they join the next keyframe published and the
+    // mapper's inertial stream stays contiguous.
+    if (!this->mpKFOutputQueue->try_push(kf)) {
+        mvpKfImuSamples = std::move(vSamples);
+        mpKfQueueDropped++;
+        return;
+    }
+    mpLastPublishedKfTNs = last_state_t_ns;
 }
 
 template <class Scalar_>
@@ -3346,6 +3354,8 @@
 
 template <class Scalar_>
 void SqrtKeypointVioEstimator<Scalar_>::debug_finalize() {
+    std::cout << "Keyframes refused by the mapper queue: " << mpKfQueueDropped
+              << std::endl;
     // mpLogger->PrintSummary();
     mpLogger->SaveLegacyStats();
     mpLogger->SaveAll();
--- a/include/basalt/utils/vio_config.h
+++ b/include/basalt/utils/vio_config.h
@@ -230,6 +230,11 @@
     // Longest inertial interval a cull of the visual inertial mapper may
     // create by merging two intervals.
     double local_mapper_vi_max_imu_span_s;
+    // Shortest interval between two keyframes of the visual inertial mapper.
+    // A keyframe closer than this to the last one is skipped, and its
+    // inertial samples join the interval of the next one kept. 0 keeps every
+    // keyframe.
+    double local_mapper_vi_kf_min_interval_s;
     // Gyroscope bias change, in rad/s, beyond which an inertial factor of the
     // visual inertial mapper is integrated again.
     double local_mapper_vi_reintegrate_bg_thresh;
--- a/src/utils/vio_config.cpp
+++ b/src/utils/vio_config.cpp
@@ -155,8 +155,9 @@
   local_mapper_opt_iterations = 5;
   local_mapper_filter_outlier_threshold = 3.0;
   local_mapper_type = LocalMapperType::VI;
-  local_mapper_kf_max_interval_s = 0.5;
+  local_mapper_kf_max_interval_s = 0.3;
   local_mapper_vi_max_imu_span_s = 3.0;
+  local_mapper_vi_kf_min_interval_s = 0.3;
   local_mapper_vi_reintegrate_bg_thresh = 0.01;
 }
 
@@ -340,6 +341,7 @@
   ar(CEREAL_NVP(config.local_mapper_type));
   ar(CEREAL_NVP(config.local_mapper_kf_max_interval_s));
   ar(CEREAL_NVP(config.local_mapper_vi_max_imu_span_s));
+  ar(CEREAL_NVP(config.local_mapper_vi_kf_min_interval_s));
   ar(CEREAL_NVP(config.local_mapper_vi_reintegrate_bg_thresh));
 }
 }  // namespace cereal
--- a/data/sitl_config_vo.json
+++ b/data/sitl_config_vo.json
@@ -99,8 +99,9 @@
         "config.local_mapper_opt_iterations": 5,
         "config.local_mapper_filter_outlier_threshold": 3.0,
         "config.local_mapper_type": "VI",
-        "config.local_mapper_kf_max_interval_s": 0.5,
+        "config.local_mapper_kf_max_interval_s": 0.3,
         "config.local_mapper_vi_max_imu_span_s": 3.0,
+        "config.local_mapper_vi_kf_min_interval_s": 0.3,
         "config.local_mapper_vi_reintegrate_bg_thresh": 0.01
     }
 }
```

Backwards compatibility. `AcceptKeyframe` defaults to true, so `LocalMapper` and `NfrMapper` ingest exactly as before. The restored drain loop and the capacity rule act on both mappers. For `LocalMapper` the loop restores the behaviour the keyframe driven mapper was written with, and the capacity rule removes more than one keyframe only when the map is more than one over its bound, which batching is the only thing that causes. The `try_push` tap changes the estimator for every mapper, and is the one change that can lose a keyframe, which only happens once the mapper is 100 keyframes behind.

Validation. Syntax check passed for `mapper_base.cpp`, `local_mapper_vi.cpp`, `local_mapper.cpp`, `sqrt_keypoint_vio.cpp` and `vio_config.cpp`. On the host, replays measuring the cycle total and the batch size against the keyframe rate, the keyframes refused, the shared keyframe count of `vio_local_map.csv`, and the trajectory error, against the 1102 ms and zero shared keyframes measured before.

### 4.6.1 Change 8. A gated map scale step and a velocity prior from the estimator, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `data/*.json`, `data/iccv21/basalt_batch_config.toml`, `LocalMapperVI`, `Logger::AddMapViOpt`

Need. In the flights of 2026-11-25 the map's speed fell to 0.47 to 0.13 of the truth while the window held 0.80 to 0.97 (`../context/takeoff_scale_initialisation.md` §15, §16). Two mechanisms were measured.

1. `RescaleMap` applied its closed form step at every cycle. In steady flight the steps had a median of 0.001 to 0.006 in log scale against their own standard deviation of 0.013 to 0.017, statistically noise, but they leaned negative and compounded to a quarter to a third of the map's shrink, $-0.06$ to $-0.13$ in log scale over 5 to 7 s. Where the variance rose to 0.03 to 0.09, still below the gate of 0.1 shared with the coarse phase, single steps of 0.74 and 0.68 were applied, and over 40 to 50 s of `18-02-27` the steps summed to $-1.15$ of a total shrink of $-1.39$.
2. The rest came from the bundle adjustment. The mapper holds at most 30 keyframes, culls without marginalising, and at constant velocity its inertial factors carry no scale information (§4.6 of the context file), so nothing holds the map's scale and it wanders with each new keyframe and landmark.

Design. Two additions, inert at their defaults.

| Key | Default | SITL | Meaning |
|---|---|---|---|
| `local_mapper_vi_scale_min_sigmas` | 0 | 2.0 | a scale step is applied only when its magnitude is at least this many standard deviations of the log scale, 0 always |
| `local_mapper_vi_scale_step_max` | 0 | 0.05 | largest log scale step applied, 0 no limit |
| `local_mapper_vi_vel_prior_std` | 0 | 0.3 | standard deviation in m/s of a prior $\frac{1}{2 \sigma^2} |\mathbf{v}_k - \mathbf{v}^{\text{vio}}_k|^2$ on every keyframe's velocity, 0 disables |

The velocity prior anchors the map's scale where its inertial factors cannot. $\mathbf{v}^{\text{vio}}_k$ is the estimator's velocity of the keyframe rotated into the map's world by the same alignment that seeds the keyframe's pose, $\mathbf{R}_l \mathbf{R}_{\text{vio},l}^\top \mathbf{v}$, stored in `mvpVioVel` when the keyframe is added and erased when it is removed, before the inertial prediction replaces the seeded velocity. The window held its speed within 0.86 to 1.20 of the truth over 4 s intervals in these flights, so a standard deviation of 0.3 m/s, about 7 % of a 4 m/s climb, lets accelerated motion and the inertial factors correct the map while constant velocity flight is held near the window's scale. The prior enters `Optimise` as diagonal blocks of $\mathbf{H}$ and terms of $\mathbf{b}$ on columns 6 to 8 of each state, its cost enters the error before the step and after it, and its model decrease $-w (\mathbf{r}^\top \Delta\mathbf{v} + \frac{1}{2} |\Delta\mathbf{v}|^2)$ is added to the linear model's, so that the Levenberg-Marquardt acceptance judges the objective that was solved. `RescaleMap` includes the prior in the quadratic it minimises, since the scaling moves every velocity. The gate separates a determined scale, $s > 0$ and variance at most `vio_gs_dm_coarse_scale_var`, which still sets `mpScaleInitialised` so that the mapper publishes poses, from an applied step, which also needs the significance test, and the applied step is clamped.

```cpp
    const bool determined = s > 0 && var <= mpScaleVarMax;
    const double logS = s > 0 ? std::log(s) : 0;
    const bool apply =
        determined && (mpScaleMinSigmas <= 0 ||
                       std::abs(logS) >= mpScaleMinSigmas * std::sqrt(var));
    mpLogger->AddMapViScale(LatestKeyframeTNs(), s, var, apply,
                            mpScaleInitialised || determined);
    if (determined) mpScaleInitialised = true;
    if (!apply) return;

    const double sApplied =
        mpScaleStepMax > 0
            ? std::exp(std::clamp(logS, -mpScaleStepMax, mpScaleStepMax))
            : s;
```

```cpp
        // The velocity prior 0.5 w |v - v_vio|^2, columns 6 to 8 of a state.
        if (velW > 0) {
            for (const auto& [t_ns, v] : mvpVioVel) {
                const auto it = aom.abs_order_map.find(t_ns);
                if (it == aom.abs_order_map.end()) continue;
                const int c = it->second.first + 6;
                const Vec3 r = frame_states.at(t_ns).getState().vel_w_i - v;
                H.block<3, 3>(c, c).diagonal().array() += velW;
                b.segment<3>(c) += velW * r;
            }
        }
```

`map_vi_opt.csv` gains `vel_prior`, the prior's cost after the accepted step.

Backwards compatibility. At the defaults the significance test always passes, the step is not clamped and the prior's weight is zero, so `RescaleMap` and `Optimise` compute exactly what they did, and `mpScaleInitialised` is set on the same cycles. Every configuration source carries the three keys. The velocity prior makes the map's scale follow the estimator's in constant velocity flight, so the map is no longer an independent scale estimate there, which §13.2 of the context file weighed against a map that collapses on its own.

Validation. Run on 2026-11-25 in the dev container, `-fsyntax-only` of `local_mapper_vi.cpp`, `logger.cpp` and `vio_config.cpp` under GCC 12.2 with the vendored Eigen 3.4.0, with no error or warning, and every line within 80 columns. Outstanding, a host build and flights. `map_vi_scale.csv` should show `applied` 0 on most cycles of steady flight and no applied step beyond 0.05 in log scale, `map_vi_opt.csv` a `vel_prior` of the order of the number of keyframes or less, and `vio_local_map.csv` a `scale_gap` within about $\pm 0.1$ in steady flight where it reached $-0.5$ to $-1.8$.

### 4.6.2 Change 9. ORB-SLAM3's local inertial bundle adjustment replaces the optimisation of `LocalMapperVI`, with the scale handed over from the estimator

Status, 2026-11-25. Plan, awaiting review. Nothing in this section is implemented. Note, 2026-11-28. The estimator change of this section is implemented by `plans/vio_vislam_architecture.md` Change F2 and its local inertial BA by Change F13, as the ablations of `plans/vislam_ablation.md` refined it. (Note, 2026-11-25. The first version of this section added the new optimisation behind a mode key beside the current one and fixed the map's capacity at 60. On review it became a replacement of the current optimisation, the anchors were tied to a real time budget, and the hand over of scale and gravity from the estimator, phases A to C below, was added after the investigation of `../context/takeoff_scale_initialisation.md` §17.)

#### Need

`LocalMapperVI` optimises every keyframe it holds, at most 30, with only the oldest keyframe's position and yaw held, and moves its scale at every cycle through `RescaleMap` and the bundle adjustment. Culled keyframes leave no information. The map's speed fell to 0.47 to 0.13 of the truth in the flights of 2026-11-25 while the window held 0.86 to 1.20 (`../context/takeoff_scale_initialisation.md` §16). ORB-SLAM3 holds the scale of its local map by optimising only a temporal window of the newest 10 or 25 keyframes, conditioned on a previous keyframe fixed in pose, velocity and biases and on covisible keyframes fixed in pose (§16.5 of the context file).

Three facts of §17 of the context file shape the hand over. The mapper's window of 25 fills about 3.5 s after the stationary release, with or before the coarse convergence at 3.2 to 4.7 s, so most keyframes of the first window were seeded while the coarse jobs still changed the window's scale. The delayed installs after convergence move a correct scale by 2 to 6 % with no better than chance direction (§13.1, §14.10). The mapper is today 1.7 to 2.5 times too slow for real time at the median, the simulator running at 0.33 of real time.

#### ORB-SLAM3's `LocalInertialBA`, read from source

`/ws/ros_ws/src/slam/orb_slam3/src/Optimizer.cc:2385-2955`, called from `LocalMapping.cc:149-150` once the map is inertially initialised.

1. Window size. `bLarge` is true when tracking has more than 75 inliers in the monocular case (`LocalMapping.cc:149`). Then `maxOpt` = 25 and `opt_it` = 4, else 10 and 10 (`:2389-2394`). `Nd = min(KeyFramesInMap - 2, maxOpt)` (`:2396`).
2. Optimisable keyframes. The current keyframe and its predecessors through `mPrevKF`, `Nd` in all, each with pose, velocity, gyroscope bias and accelerometer bias free (`:2402-2414`, `:2529-2553`). `maxCovKF` = 0, so no other keyframe is optimised (`:2452`).
3. Local map points. Every point observed by an optimisable keyframe (`:2419-2435`), optimised and marginalised in the Schur complement (`setMarginalized(true)`).
4. Fixed keyframes. The predecessor of the oldest optimisable keyframe, fixed in pose, velocity and both biases (`:2437-2449`, `:2567-2588`); if it does not exist, the oldest optimisable keyframe takes its place. Then, for each local point, the first observer that is neither optimisable nor already fixed, fixed in pose, up to `maxFixKF` = 200 (`:2482-2504`).
5. Inertial edges. For every optimisable keyframe $i$, one `EdgeInertial` between `mPrevKF` and $i$ with information $\mathbf{C}_{0:9,0:9}^{-1}$ of the preintegration (`G2oTypes.cc:492-511`), and one `EdgeGyroRW` and one `EdgeAccRW` with information $\mathbf{C}_{9:12,9:12}^{-1}$ and $\mathbf{C}_{12:15,12:15}^{-1}$ (`Optimizer.cc:2653-2665`). The edge from the fixed keyframe into the window, $i = N - 1$, has its information multiplied by $10^{-2}$ and a Huber kernel of $\delta = \sqrt{16.92}$ (`:2635-2645`); before the second inertial initialisation every inertial edge has that kernel (`bRecInit`).
6. Visual edges. Every observation of a local point by an optimisable or fixed keyframe, with information $\frac{1}{\sigma_l^2}$, $\sigma_l$ the pyramid level's scale with 1 px at level 0, and a Huber kernel of $\delta = \sqrt{5.991}$ on the whitened residual (`:2707-2735`).
7. Solver. g2o Levenberg-Marquardt with initial $\lambda$ of $10^{-2}$ when `bLarge`, else 1, for `opt_it` iterations (`:2509-2522`, `:2829`).
8. Outliers. After the optimisation, a monocular observation is erased when its $\chi^2$ exceeds 5.991, or 1.5 × 5.991 for a point closer than 10 m, or when the point is behind the camera (`:2835-2867`).
9. Failure. When not `bLarge` and the robust cost after the optimisation is more than twice the cost before, or either is NaN, the result is discarded (`:2885-2890`).
10. No scale step, no marginalisation, no prior. The scale changes only through the scheduled global steps (`InitializeIMU`, `ScaleRefinement`, `LocalMapping.cc:193-251`).

#### What Basalt already matches

| ORB-SLAM3 | Basalt `LocalMapperVI` | Equivalent |
|---|---|---|
| `EdgeInertial`, 9 rows, information $\mathbf{C}^{-1}$ of the preintegration | `ImuBlock`, 9 rows whitened by `get_sqrt_cov_inv()` of `IntegratedImuMeasurement` | yes, the same model, parametrised differently |
| `EdgeGyroRW`, `EdgeAccRW`, information $\frac{1}{\sigma^2 \Delta t}$ | `ImuBlock` bias rows weighted by `bias_weight_sqrt / sqrt(dt)` (`imu_block.hpp:205-236`) | yes |
| bias corrected preintegration, `SetNewBias` | first order bias Jacobians and `ReintegrateStale` | yes |
| map points as marginalised XYZ vertices | landmarks as host anchored inverse distance, eliminated by QR in `LinearizationAbsQR` | yes, same Schur structure |
| Huber $\sqrt{5.991}$ on the whitened residual, $\sigma$ = 1 px at level 0 | Huber on the pixel residual, then whitened by `obs_std_dev` (`landmark_block_abs_dynamic.hpp:483-499`) | yes with `mapper_obs_std_dev` = 1.0 and `mapper_obs_huber_thresh` = 2.4477, configuration only |
| culling merges preintegration when the gap stays under 3 s | `RemoveKeyframeState` merges intervals up to `local_mapper_vi_max_imu_span_s` = 3 s | yes |

#### High level design

The estimator initialises scale and gravity, the role of ORB-SLAM3's inertial initialisation and its two early visual inertial BAs, and the map takes them over at convergence, the role of ORB-SLAM3's mature map.

| Phase | Window (estimator) | Map | $\mathbf{T}_{mw}$ and rows |
|---|---|---|---|
| A, take-off to coarse convergence | coarse jobs estimate scale and gravity (Changes 9 to 11 of `stationary_warm_start.md`) | follows every correction of the gravity and scale log; local inertial BA with the previous keyframe fixed in pose only | rows open at the first free coarse job as today; $\mathbf{T}_{mw}$ identity |
| B, from convergence | the period folds at once, no delayed phase; the window's scale is no longer a variable | local inertial BA, previous keyframe fixed in all 15 directions, covisible anchors fixed; no scale step | $\mathbf{T}_{mw}$ fitted from the fold, so from convergence |
| C, later, not in this change | | ORB-SLAM3's scheduled scale and gravity refinement, sent to the window | |

The map follows the corrections until convergence because a correction of the log is a similarity of the window's whole world, and a map seeded from that world must undergo the same similarity to stay consistent with it. After convergence the log stops, since the period has folded, so following it costs nothing and the map is from then on conditioned only on its own past.

#### Changes

1. Estimator, fold at convergence after one readvance. A coarse phase that ends by convergence (`coarseConverged`, Change 11 of `stationary_warm_start.md`) still starts the forced delayed readvance it starts today (`mpDmForceReplace`), and sets `mpGsFoldAfterReplace`. When that readvance is installed, at the next marginalisation, the install sets `mpGsFoldPending`, and `marginalize` folds, beside the existing clock, `if (elapsed || mpGsFoldPending) FoldGravityScale();`. The fold cannot run inside `UpdateDelayedMarg`, since `FoldGravityScale` destroys the store that function is using. The readvance relinearises every step of the store, about 60 to 100 at convergence since the reset, at the final block with one smoothing pass, so the prior that the fold strips of the block is consistent with the final scale and gravity. At convergence no step has yet reached the boundary, the store holding fewer than `vio_gs_dm_delay` steps, and the block is held between coarse jobs, so the prior is already close to consistent and the readvance is cheap insurance against the steps pushed after the last coarse install. After the fold the scale is no longer a state, so the prior cannot drift in scale, only accumulate the ordinary first estimate linearisation error of Basalt's estimator. A coarse phase that ends at the delay, a slow take-off that never converged, still runs the delayed phase and folds on the clock. This changes the meaning of `vio_gs_dm_coarse_converge_count` directly, convergence now folding the period, and only `data/sitl_config_vo.json` sets it.
2. Mapper, follow the corrections. `LocalMapperVI::ApplyGravityScaleCorrection` is restored, applying `correction.Apply` to every keyframe pose, rotating and scaling every velocity by the correction's rotation and scale, leaving the biases, which are in the body frame, unchanged, and dividing every landmark's inverse distance by the scale, as `LocalMapper::ApplyGravityScaleCorrection` does (`local_mapper.cpp:36-56`). `MapperBase::CatchUpGravityScale` already calls it at the start of every cycle. The decision of `plans/vio_abs_pose_fix.md` §10 that removed it is corrected in place there with a note naming this change.
3. Mapper, the optimisation. `OptimiseMap` runs one `LocalInertialBa` in place of `RescaleMap`, `Optimise`, `filterOutliers` and the second `Optimise`, which are removed together with Change 8's velocity prior and its keys, `local_mapper_vi_vel_prior_std`, `local_mapper_vi_scale_min_sigmas` and `local_mapper_vi_scale_step_max`, since a replacement leaves no caller for them.
   1. Window. The keyframes of `frame_states` in time order. `nd = min(NumKeyframes() - 2, large ? 25 : 10)`, the newest `nd` optimisable, `large` when the newest keyframe's tracked count exceeds `local_mapper_vi_large_tracked` (75). The count is `connected0` of the estimator's `measure`, kept as `mpLastConnected` and sent in a new `Keyframe::mNumTracked`.
   2. Previous keyframe. Before the map is mature, pose fixed and velocity and biases free under their random walk rows, so that a weakly determined bias is not frozen (`dynamic_marginalisation.md` §6.6), the role of ORB-SLAM3's robust kernel on every inertial edge before its second initialisation. From maturity, all 15 directions fixed. The map is mature from the first cycle after the estimator's fold, which the mapper reads as two consecutive keyframes carrying the same nonzero `mGsEpoch`, the `ended` branch of `MapperBase::UpdateScaleSettled` (`mapper_base.cpp:266-274`), recorded in a new `mpGsEnded`. The settle threshold branch is not used for maturity, since it can settle before the fold, and a threshold of 0 settles at the first keyframe.
   3. Anchors. Keyframes outside the window that observe a local landmark, ordered by the number of local landmarks they observe, the first `mpAnchorCap` of them fixed in pose, ORB-SLAM3 taking the first observer of each point up to 200. Fixed states are removed from the solve by solving only the sub block of $\mathbf{H}$ and $\mathbf{b}$ of the optimisable states, rather than zeroing rows of a dense matrix the size of the whole map, so the solve's cost is that of the window alone.
   4. Real time budget. `mpAnchorCap` is adapted after every cycle so that the mapper fits the keyframe period at real time. With $t$ the cycle's busy wall time, `total` less `queue_wait`, and $B$ = `local_mapper_vi_cycle_budget_s`, the cap is multiplied by 0.8 when $t > B$ and increased by 2 when $t < 0.7 B$, between 0 and `local_mapper_vi_max_anchors` = 200, ORB-SLAM3's bound. $B$ defaults to 0.2 s, 60 % of the real time keyframe period of 0.33 s. The map's capacity `local_mapper_max_local_map_size` follows as $26 +$ `mpAnchorCap`, so the capacity rule culls the oldest keyframes beyond what the budget can anchor. The cycle's busy time, the cap and the counts are logged so that the budget can be set from a flight at real time.
   5. Local landmarks. Every landmark hosted in or observed by an optimisable keyframe, from `lmdb.getObservations()`, passed to `LinearizationBase::create` as `lost_landmarks` with an empty `used_frames`, which selects exactly that set (`linearization_abs_qr.cpp:116-125`). The landmark blocks need every observing keyframe in the order map, so the order map holds the window, the previous keyframe and the anchors, and an observation in a keyframe beyond the cap is dropped from that landmark for the cycle.
   6. Inertial rows. `ImuLinData` holds the intervals whose two keyframes are both optimisable. The interval from the previous keyframe into the window is linearised by hand in `PreviousEdgeRows`, the nine rows of `IntegratedImuMeasurement::residual` with their Jacobians, whitened by $\sqrt{10^{-2} w}$ times `get_sqrt_cov_inv()` with $w$ the Huber weight for $\delta = \sqrt{16.92}$ recomputed every iteration, and its two bias rows at full weight, entering $\mathbf{H}$, $\mathbf{b}$, the cost before and after a step and the model decrease. The covariance of `IntegratedImuMeasurement` is private to the `basalt-headers` submodule, so it cannot be scaled in place.
   7. Visual weights. `mapper_obs_std_dev` 1.0 and `mapper_obs_huber_thresh` $\sqrt{5.991} = 2.4477$ in `data/sitl_config_vo.json`, which with Basalt's Huber on the pixel residual reproduces ORB-SLAM3's level 0 weighting.
   8. Solver, outliers and failure. The existing Levenberg-Marquardt loop with an initial $\lambda$ of $10^{-2}$ and 4 iterations when `large`, else 1 and 10, one pass. Then `filterOutliers(local_mapper_filter_outlier_threshold, mpFilterMinObs)` at 3.0 px, ORB-SLAM3's close point threshold. When not `large` and the cost after the pass is more than twice the cost before or not finite, `restore()` returns the states and landmarks of the pass.
   9. Scale. No step within the map. `mpScaleInitialised` is set at the first keyframe, the map taking the estimator's scale through its seeding and the followed corrections, so the mapper publishes poses from the start.
4. Logs. `map_vi_opt.csv` gains `window`, `anchors`, `anchor_cap`, `local_landmarks`, `large`, `mature`, `failed` and `busy`; `map_vi_scale.csv` is no longer written.

#### Prototype used for the replay comparison of 2026-11-25

A prototype of phases A and B was built outside the repository (`/tmp/bcmp/prop`) behind a key `local_mapper_vi_local_inertial_ba`, with these simplifications against the design above, to be removed in the implementation.

1. The down weighted inertial factor into the window is a copy of the interval integrated with 100 times the noise covariance, which scales the information of the nine preintegrated rows by $10^{-2}$ exactly, with no Huber kernel. The bias rows keep their full weight, as in ORB-SLAM3.
2. Anchors are every keyframe of the map outside the window, at most `local_mapper_max_local_map_size` = 40 in total, fixed by zeroing their rows and columns of the dense system, so the solve still spans the whole map. The real time budget of the anchor cap is not implemented.
3. The window holds 25 keyframes when the newest keyframe observes more than 75 of the mapper's landmarks, a proxy for the estimator's tracked count.
4. Maturity is three mapper cycles without a new epoch of the correction log.
5. The Levenberg-Marquardt loop accepts only decreasing steps, so ORB-SLAM3's discard on a doubled cost cannot fire and is omitted.
6. `map_vi_opt.csv` rows with `opt_pass` 2 hold, in order of the existing columns, the final cost in `visual`, the tracked count in `imu`, the window size in `bg`, the number of fixed keyframes in `ba`, the local landmarks in `landmarks`, `large` in `reintegrated` and `mature` in `vel_prior`.

#### Replay comparison of 2026-11-25 and defects found

Three runs each of master, the working tree and the prototype on `/ws/data/telemetry_118` (the bag of flight `2026-11-25_18-02-27`), table at `/ws/logs/slam_compare/2026-11-25_19-28-02/table.md`. On this fast take-off every accuracy metric was identical across the three runs of a variant, so the repeated runs measured only compute there. Slow and mid take-offs are not reproducible between replays, since the replay drops frames under load and asynchronous coarse jobs install at times set by the scheduler (`../context/vislam_ablation_study.md` §1, §15). Note, 2026-11-26. This paragraph first named `telemetry_118` the bag of `18-05-52`, whose bag is `telemetry_119`, and stated that replays are deterministic in general.

| Metric | master | working tree | prototype |
|---|---|---|---|
| first coarse install after release (s) | 1.02 | 0.55 | 0.55 |
| fold (s, from `vio_prior.csv`) | 19.7 | 9.97 | 3.37 to 3.48 |
| window error RMS (m) | 2.95 | 1.78 | 1.66 |
| output error RMS (m) | 2.95 | 2.68 | 23.2 |
| map over truth speed, median | 0.83 | 0.92 | 1.60 |
| $\mathbf{T}_{mw}$ translation max (m) | none | 1.97 | 31.6 |
| VIO `measure` p95 (ms) | 9.5 | 51.7 | 102 |
| mapper busy median (ms) | 68 | 484 | 824 |

1. The fold after one readvance works. The prototype converged at 3.26 to 3.37 s, installed the forced readvance 0.05 s later and folded 0.05 s after that, with the full prior cost at most 79.
2. Defect, the following map is overscaled from its first cycle. `scale_gap` was $+0.34$ at 0.3 s and $+0.5$ to $+0.6$ through the coarse phase, and $\mathbf{T}_{mw}$, active from the fold, turns the gap into 31 m of output error. The prototype seeded each keyframe from its own metric inertial prediction (`LocalMapperVI::AddKeyframeState` overwrites the seed with `predictState`), so its map never shrank with the window before the first coarse installation, and it then also applied the window's recovery corrections, whose cumulative scale reached 1.88 by 2.3 s, matching the map's speed of 1.6 to 1.85 times the window's. A following map must seed from the window's motion and skip the inertial overwrite, which fixed it in the ablation (`vislam_ablation.md` §4 item 2), the map's scale ratio then being 0.93 to 1.07. Note, 2026-11-26. This item first attributed the overscale to the `carry` of `IngestKeyframe` combined with `CatchUpGravityScale`, which the logs of the ablation did not support.
3. Defect of the prototype's compute. The local inertial BA solves the dense system of all 40 keyframes and the mapper ran at 824 ms per cycle, 2.5 times the real time keyframe period, against 68 ms on master. The fixed states must be removed from the solve and the anchors bounded by the budget of the design.
4. Defect of the working tree's compute. Its VIO `measure` p95 is 52 ms against 9.5 ms on master and its mapper 484 ms against 68 ms, both to be traced.
5. Defect of the logs. Records written less often than the flush period lose their last rows when the replay is interrupted (`vio_gravity_scale.csv` and `vio_delayed_marg.csv` end at 96 and 224 rows), so `period_end_s` and `coarse_end_s` of `compare_variants.py` are unreliable. The logger should flush at shutdown.

#### Configuration

| Key | Default | SITL |
|---|---|---|
| `local_mapper_vi_large_tracked` (new) | 75 | 75 |
| `local_mapper_vi_max_anchors` (new) | 200 | 200 |
| `local_mapper_vi_cycle_budget_s` (new) | 0.2 | 0.2 |
| `mapper_obs_std_dev`, `mapper_obs_huber_thresh` (existing) | unchanged | 1.0, 2.4477 |
| `local_mapper_max_local_map_size` (existing) | read as the starting capacity | 30, then $26 +$ `mpAnchorCap` |
| `local_mapper_vi_scale_min_sigmas`, `local_mapper_vi_scale_step_max`, `local_mapper_vi_vel_prior_std` (Change 8) | removed | removed |

#### The prior at the fold

A coarse installation is itself a delayed marginalisation readvance. `DelayedMargJob::Run` runs `Coarse`, then a smoothing pass when the scale was freed, then `Forward`, which readvances every step of the store at the corrected block, and `InstallCoarseJob` is followed by `InstallDelayedJob(*job)`, which installs that readvanced prior (`sqrt_keypoint_vio.cpp`, the `install` lambda of `UpdateDelayedMarg`). The convergence counter of Change 11 of `stationary_warm_start.md` advances only on a successful installation, `InstallCoarseJob` returning false for a job with no span or past its deadline, so the installation that completes convergence always carries a prior readvanced at the converged block. Change 1 folds at the end of the same `marginalize` call, before any other step is linearised at another block, so the prior that `FoldGravityScale` conditions on the block is the one just readvanced at the final scale and gravity, and a further readvance would recompute the same prior. The smoothed readvance that begins the delayed phase today is not such a recomputation, since it smooths the departed states again and installs a prior whose minimum moved the scale by 2 to 6 % in every recent flight (§14.10 and §17.4 of the context file). After the fold the window has no gravity and scale variable in either design, so shortening the delayed phase from about 6 s to nothing changes nothing after the fold. The window's prior then evolves as Basalt's ordinary first estimate prior, and the scale drift that remains, a median of 0.03 to 0.11 in log scale per 4 s interval over the flights of §18 of the context file, is the drift of a direction the window cannot observe at constant velocity, which the delayed phase did not correct either (§13.1), and which the anchored map is meant to hold. The fold writes an event 6 row of `vio_prior.csv` (Change 10 of `stationary_warm_start.md`) immediately before conditioning, so that the prior at the fold can be checked on every flight.

#### Defects found by the comparison of 2026-11-25

The comparison of §18 of the context file, 135 runs since 2026-11-21 grouped by code version and take-off class with `scripts/analysis/compare_variants.py`, found the following, which this change must account for or record.

1. Tracking loss is not detected. In `2026-11-25_18-49-50` the vehicle descended below its start and the simulator reset it at 143 to 161 s, the window's connected landmarks fell to 0, and the window integrated the inertial data alone while its accelerometer bias rose from 0.03 to 1.2 m/s², diverging to 1.4 km. VINS-Mono returns to initialisation on such a failure (§VI-G of its paper). Not addressed here, recorded for a separate change.
2. The stationary flag drops for single frames on the ground, a median of 3.5 resets before take-off in the two fast flights of Change 11 against 0 in master's fast replays, each running `ResetPriorToLastState`. The release should need two consecutive moving frames and the flow stage a minimum feature count (§11 item 3 of the context file). Not addressed here, recorded.
3. The visual inertial mapper is 2.4 to 3.7 times the cost of master's NFR mapper, a median busy time of 695 to 1,057 ms per cycle against 286 ms, and no variant is real time, master's load being 1.8 and the working tree's 2.1 to 3.2 of the real time keyframe period. Change 3 must meet the budget of item 3.4 with the anchors it can afford, and the cycle's busy time is the acceptance measure.
4. A mid class take-off can fail to converge, `18-49-50` ending its coarse phase at the delay at 10.9 s with a starting cost of 5,492. Phase A then runs to the delay and the delayed phase and its clock fold run as today, and maturity comes at that fold, which item 3.2 already handles.
5. In `18-05-52` the fold left no event 4 row in `vio_gravity_scale.csv` although `vio_prior.csv` shows the block gone at 8.4 s. The event 6 row of the prior above records the fold independently; the missing row is recorded as open.
6. The first in-flight evidence on Change 8, `18-49-50` up to its crash, had an output error below its window's, 12.3 against 18.9 m RMS, a map to window gap within 0.05 for 68 % of the samples against 4 to 26 % before, and a maximum $\mathbf{T}_{mw}$ translation of 13.8 m against 46 to 130 m. One flight is not a statistic, and Change 9 replaces Change 8, so the replays of §18 should include Change 8 as a variant.

#### Phase C, deliberately left for later

ORB-SLAM3 refines a monocular map's scale and gravity direction every 10 s until 75 s or 100 keyframes, with poses, velocities and biases fixed (`Optimizer.cc:3391`), and brings the step to tracking (`UpdateFrameIMU`). Here a map side step would have to reach the window after its fold, which needs a new path in the estimator that applies a similarity to the window's states, prior and landmarks, as `RecentreGravityScale` does during the period. Its value is unmeasured with the anchored map, and the motion of these flights carries little inertial scale information (§16.2 of the context file), so it waits for flights of phases A and B.

#### Backwards compatibility

The replacement changes the visual inertial mapper for every configuration that selects it, `local_mapper_type` VI, at the user's request. The NFR mapper, `LocalMapper`, is untouched, and `mapper_obs_std_dev` and `mapper_obs_huber_thresh` change only in `data/sitl_config_vo.json`. The fold at convergence changes only configurations with `vio_gs_dm_coarse_converge_count` above 0, only the SITL file. `Keyframe::mNumTracked` is read only by `LocalMapperVI`. Every configuration source loses the three keys of Change 8 and gains the three new ones.

#### Blast radius

| Symbol | Consumers | Effect |
|---|---|---|
| `LocalMapperVI::OptimiseMap`, `Optimise`, `RescaleMap`, `VelPriorCost` | `MapperBase::MapLocally` | replaced by `LocalInertialBa` |
| `LocalMapperVI::ApplyGravityScaleCorrection` | `MapperBase::CatchUpGravityScale` | restored |
| `SqrtKeypointVioEstimator::UpdateDelayedMarg`, `marginalize` | the VIO thread | fold at convergence |
| `SqrtKeypointVioEstimator::PublishKeyframe`, `Keyframe` | both mappers | one integer added |
| `MapperBase` capacity | `SelectKeyframesToCull` | capacity read from the anchor cap for the VI mapper |
| `Logger::AddMapViOpt`, `AddMapViScale` | `LocalMapperVI` | columns added, scale record no longer written |

#### Validation

In the container, the syntax check of `local_mapper_vi.cpp`, `mapper_base.cpp`, `sqrt_keypoint_vio.cpp`, `logger.cpp` and `vio_config.cpp`, and a build of `LocalMapperVI` with the recipe of 2026-11-23 for a unit test on a synthetic map of 40 keyframes on a spline with exact inertial factors and landmarks, which shrinks the positions and velocities of the newest 10 by 20 % and checks that `LocalInertialBa` restores their scale while the anchors do not move, and that a correction of the log applied through `ApplyGravityScaleCorrection` leaves the visual and inertial costs unchanged. On the host, flights compared with `2026-11-25_18-02-27` and `18-05-52`, expecting the fold at 3 to 5 s, $\mathbf{T}_{mw}$ from then, `scale_gap` within about $\pm 0.05$ throughout, the map's speed within 10 % of the truth, and the mapper's busy time below 0.2 s per cycle at real time with the anchor cap it settles to.

### 4.7 Change 7. Documentation and context

`doc/LocalMapper.md` gains a section on `MapperBase`, the selection and `LocalMapperVI`. `doc/VIO.md` §3.2.9 notes that the poses may come from either mapper. `context/keyframe_driven_local_mapping.md` records the keyframe payload and its contiguity invariant and the span rule. `context/vio_config_json.md` records the four keys.

The Pangolin translation units `src/visualisation/visualiser.cpp`, `src/basalt_slam.cpp`, `src/mapper.cpp` and `src/mapper_sim.cpp` could not be syntax checked in the container for lack of `GL/glew.h`. Their uses of the changed classes were checked by inspection and must be compiled on the host.

### 4.8 Blast radius

| Symbol | Change | Consumers checked |
|---|---|---|
| `struct Keyframe` | 1 | `PublishKeyframe`, `MapperBase::IngestKeyframe`, both `AddKeyframeState` |
| `SqrtKeypointVioEstimator::ProcessFrame`, `PublishKeyframe` | 1, 3 | `Controller::TrackMonocular`, producer consumer loop `:224-260` |
| `VioConfig` | 2 | eight configuration sources |
| `NfrMapper` | 4 | `LocalMapper`, `src/mapper.cpp`, `src/mapper_sim.cpp`, `src/mapper_sim_naive.cpp`, `test_nfr` |
| `LocalMapper` | 4 | `Controller`, `src/basalt_slam.cpp`, `SlamVisualiser` |
| `Controller::initialize`, `Stop`, `GetMapper` | 5 | `src/basalt_slam.cpp`, `SlamVisualiser`, the parent `slam` package, which calls neither getter |
| `Logger` | 5 | new record only |

### 4.9 Deliberately not done

1. Marginalisation in the mapper, a prior, and `MargData` output for a global mapper. The global mapper's input will be designed with it.
2. Moving estimator code into `SqrtBundleAdjustmentBase`. The mapper reuses the existing linearisation classes and writes its own loop.
3. A gravity and scale block in the mapper, redundant without a prior (§2.1.5).
4. Delayed marginalisation in the mapper.
5. A switch on the estimator's gravity and scale corrections to the mapper. The NFR mapper always applies them and the visual inertial mapper never does (§2.5). Note, 2026-11-24. This item previously stated that the corrections are always applied to every mapper.

### 4.10 Validation run on 2026-11-23

The container has the full toolchain, namely `g++` 12.2, `cmake`, `ninja`, `colcon`, ROS Humble, `/usr/include/eigen3`, `/usr/include/opencv4`, `libtbb` and `libfmt`, on 32 cores with 30 GB of memory, so builds, unit tests and replays all run here. Note, 2026-11-24. This paragraph previously stated that the container had no `cmake`, ROS, OpenCV or `GL/glew.h`, which was read from a probe that had run under a restricted sandbox and reported them absent. Only Google Benchmark is genuinely missing, which the upstream `thirdparty/basalt-headers/test` requires, so a scratch build disables that one target. A build needs at most five compiler jobs, because `linearization_abs_qr.cpp` with both instantiations exhausts the memory at sixteen and the compiler is killed.

1. Syntax check of `mapper_base.cpp`, `local_mapper.cpp`, `local_mapper_vi.cpp`, `nfr_mapper.cpp`, `sqrt_keypoint_vio.cpp`, `sqrt_keypoint_vo.cpp`, `controller.cpp`, `vio_config.cpp`, `logger.cpp`, `vio_estimator.cpp` and `linearization_abs_qr.cpp` in the working tree with the recorded flags and `-Werror`. All passed. The four Pangolin units were checked by inspection only.
2. All seven `data/*config*.json` files parse.
3. A linked gtest of `LocalMapperVI`, built outside the repository from the library sources it needs with the OpenCV keypoint functions stubbed, on a synthetic 5.5 s flight of 12 keyframes whose truth is generated by Basalt's own preintegration. All five tests passed.
   1. At the true states the inertial cost of the 11 factors is below $10^{-12}$.
   2. A keyframe missing from the stream breaks the chain at its successor.
   3. A culled interior keyframe's merged factor equals direct integration of the concatenated samples, and the oldest keyframe's removal discards only its outgoing factor.
   4. The span rule allows a 1.0 s merge and refuses a 3.5 s one against 3.0 s.
   5. From a map scaled by 1.3 and tilted 3 degrees, with landmarks consistent with the wrong world so that only inertia sees the error, six calls of `OptimiseMap` recovered a scale ratio of 1.00002, a largest tilt error of 0.0015 degrees and a largest relative position error of 0.8 mm over a 30 m path. The absolute error settles at a constant yaw of 0.039 degrees about the oldest keyframe, the gauge drift recorded in `context/keyframe_driven_local_mapping.md` item 9.
4. `LocalMapper::CullRedundantKeyframes`, four passes on one synthetic map of 34 keyframes and 1020 landmarks, through a build of `HEAD` and a build of the change. The printed maps, 26 keyframes and 1017 landmarks with hosts, bearings and inverse distances at 17 significant digits, were byte identical.

Added 2026-11-24, run in this container.

5. The standalone library and the five bundled test binaries built with `-Werror`, and every test passed, namely `test_vio` 15, `test_nfr` 5, `test_qr` 3, `test_linearization` 4 and `test_patch` 2.
6. `colcon build --packages-select slam` into a separate install space, with `-DCXX_MARCH=x86-64-v3` and `-DPangolin_DIR=/usr/local/lib/cmake/Pangolin`, succeeded, which is the first compilation of the four Pangolin units.
7. The live run `/ws/logs/slam/2026-11-24_00-00-21`, 928 frames over 66.4 s of a 134 by 122 m square at 150 m, with `local_mapper_type` `VI` and 30 keyframes. The mapper optimised correctly, the cost falling from 222000 to 52000 per cycle with no rejected step, 29 inertial factors and about 2650 landmarks, and the trajectory gave an `se3` error of 1.46 m with a worst of 4.56 m over 409 m of path and a `sim3` scale of 0.990. It also exposed the throughput defect of §2.6, namely a cycle of 1102 ms against a 167 ms budget, 224 cycles for 310 keyframes published, the mapper 29 s of flight behind, 51 frames in which the estimator stalled for 600 to 1300 ms on the mapper's queue, and a shared keyframe count that fell from a median of 7 to 0, which switched off the correction loop of `doc/VIO.md` §3.2.9. Change 6 answers all three.

Outstanding on the host. The replays of §4.4 and §4.6, including the latest bags `/ws/data/telemetry_88` and `/ws/data/telemetry_89`.

## References

[1] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel and J. D. Tardós, ORB-SLAM3, an accurate open-source library for visual, visual-inertial and multi-map SLAM, IEEE Transactions on Robotics 37(6), 2021. Code read at `../../orb_slam3/src/LocalMapping.cc`, `Tracking.cc`, `Optimizer.cc`, `ImuTypes.cc`.

[2] C. Forster, L. Carlone, F. Dellaert and D. Scaramuzza, On-manifold preintegration for real-time visual-inertial odometry, IEEE Transactions on Robotics 33(1), 2017.
