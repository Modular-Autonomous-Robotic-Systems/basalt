# Absolute Pose Correction of the VIO Outputs from the Upper Mapper

## 1. Introduction

The estimator window cannot move its absolute estimate towards the mapper's. Its marginalisation prior is a function of the absolute offsets $\boldsymbol{\delta} = \mathbf{x} \boxminus \mathbf{x}_\text{lin}$ of its own states, and every factor on those states is evaluated with Jacobians at the first estimates $\mathbf{x}_\text{lin}$ (`plans/local_mapper_correction_ingestion.md` §2.2.3 and §2.2.4). Writing a corrected pose into the window outside the solve moves $\boldsymbol{\delta}$ with no factor asking for it, which was defect 1 of that plan and the reason the overwrite was removed. The relative pose rows that replaced it, `LocalMapRows` and `LocalMapRows2` (`src/vi_estimator/sqrt_keypoint_vio.cpp:3153-3199`), are invariant to any rigid motion of the window by construction (`plans/local_mapper_correction_ingestion.md` §3.6). They correct the window's shape and scale and nothing else. The position and yaw of the window, which are exactly what the window cannot observe and what a mapper corrects, never reach the outputs.

This plan brings the correction to the outputs instead of to the window. The window keeps a transform $\mathbf{T}_{mw}$ from its own world $w$ to the upper mapper's world $m$, translation and yaw only, estimated in every solve against the mapper's keyframe poses. Every output pose of the estimator, the state output and the visualisation, is premultiplied by $\mathbf{T}_{mw}$, and the keyframes it publishes to the mapper carry its own poses. Note, 2026-11-28. This sentence previously included the published keyframes among the premultiplied poses, which closed a loop of gain close to one through the map, and `plans/vio_vislam_architecture.md` Change F5 publishes the window's own poses, as VINS-Mono keeps the odometry's poses in its pose graph. Internally the window runs on the same prior, the same linearisation points and the same states. This is how VINS-Mono carries loop closure corrections into its odometry (§2.2). The upper mapper is the local mapper today and becomes the global mapper at loop closure, so the names in code say global map.

Two estimates of $\mathbf{T}_{mw}$ were implemented side by side, as the two topologies of the relative rows were, and the second alone remains. Note, 2026-11-28. `plans/vio_vislam_architecture.md` Change F6 removed `GlobalMapPoseDriftRows` and `vio_global_map_drift_all`, after the ablations rejected the newest keyframe fit, lifted the restriction of the fit to the visual inertial mapper, and gated the fit by a refit and a rejection bound.

1. `GlobalMapPoseDriftRows`. $\mathbf{T}_{mw}$ is the correction that makes the newest window keyframe with a mapper pose agree with that pose. This is VINS-Mono's drift and VINS-Fusion's `WGPS_T_WVIO` (§2.2, §2.3).
2. `GlobalMapPoseDriftRows2`. $\mathbf{T}_{mw}$ is the correction that minimises the mean pose error over every window keyframe with a mapper pose. This is the absolute orientation problem of Horn and Umeyama in four degrees of freedom, extended by orientation residuals (§2.4).

Both treat the window poses and the mapper poses as constants. Both are solved inside the window's Levenberg–Marquardt iteration as a block with no column shared with the window, so the window's step is the one it would take without them (§3.6). §4 compares the information the two modes carry, in the manner of the topology analysis of the relative rows (`plans/local_mapper_correction_ingestion.md` §3.5).

A second change concerns the visual inertial local mapper. A replay with every keyframe accepted (`/ws/logs/slam/2026-11-24_15-26-11`, `local_mapper_vi_kf_min_interval_s` = 0) gave accurate early scale estimates and a sluggish mapper. The mapper now accepts every keyframe and skips redundancy culling until the VIO's scale has settled for three consecutive updates, and then culls and spaces its keyframes as configured, so that a dense map supports the scale while it is uncertain and a sparse one covers a larger area afterwards (§5).

The marginalisation prior and the NFR mapper's marginalisation packets are untouched. Their transformation into the mapper's world is left to a later change (§9).

## 2. Literature review

### 2.1 Notation and identities

A pose is $\mathbf{T} = (\mathbf{R}, \mathbf{p}) \in SE(3)$, acting on a point as $\mathbf{T} \mathbf{x} = \mathbf{R} \mathbf{x} + \mathbf{p}$. $\mathbf{T}_{ab}$ maps coordinates in frame $b$ to frame $a$, so $\mathbf{T}_{wk}$ is keyframe $k$ in the window's world and $\mathbf{T}_{mw}$ maps the window's world to the mapper's. Basalt perturbs a pose on the left in the world frame, translation first (`PoseState::incPose`, `thirdparty/basalt-headers/include/basalt/imu/imu_types.h:98-101`),

$$\mathbf{p} \leftarrow \mathbf{p} + \delta\mathbf{p},$$

$$\mathbf{R} \leftarrow \text{Exp}(\delta\boldsymbol{\varphi})\,\mathbf{R}.$$

$[\mathbf{v}]_\times$ is the skew matrix with $[\mathbf{v}]_\times \mathbf{w} = \mathbf{v} \times \mathbf{w}$. $\mathbf{e}_z = (0, 0, 1)^\top$ is the world's vertical, along which gravity acts in both worlds. $\mathbf{R}_z(\psi) = \text{Exp}(\psi\,\mathbf{e}_z)$ is a rotation by the yaw $\psi$. A whitened residual is $\mathbf{r} = \boldsymbol{\Sigma}^{-\frac{1}{2}}(\mathbf{h}(\mathbf{x}) - \mathbf{z})$ and its cost $\frac{1}{2}|\mathbf{r}|^2$. The derivations use eight identities.

(I1) For $\mathbf{R} \in SO(3)$ and $\boldsymbol{\phi} \in \mathbb{R}^3$, $\text{Exp}(\boldsymbol{\phi})\,\mathbf{R} = \mathbf{R}\,\text{Exp}(\mathbf{R}^\top \boldsymbol{\phi})$, the adjoint of $SO(3)$ [7].

(I2) For small $\boldsymbol{\epsilon}$, $\text{Log}\big(\text{Exp}(\boldsymbol{\phi})\,\text{Exp}(\boldsymbol{\epsilon})\big) \approx \boldsymbol{\phi} + \mathbf{J}_r^{-1}(\boldsymbol{\phi})\,\boldsymbol{\epsilon}$, with $\mathbf{J}_r^{-1}(\boldsymbol{\phi}) \approx \mathbf{I}$ for small $\boldsymbol{\phi}$ [7]. `rightJacobianInvSO3` implements $\mathbf{J}_r^{-1}$ (`thirdparty/basalt-headers/include/basalt/utils/sophus_utils.hpp:195`).

(I3) For small $\boldsymbol{\epsilon}$, $\text{Exp}(\boldsymbol{\epsilon})\,\mathbf{u} \approx \mathbf{u} + \boldsymbol{\epsilon} \times \mathbf{u} = \mathbf{u} - [\mathbf{u}]_\times \boldsymbol{\epsilon}$.

(I4) For $\mathbf{q} \in \mathbb{R}^3$, $\mathbf{e}_z \times \mathbf{q} = (-q_y, q_x, 0)^\top$, by expanding the cross product. Write $\mathbf{q}^\perp = \mathbf{e}_z \times \mathbf{q}$. Its squared length is $|\mathbf{q}^\perp|^2 = q_x^2 + q_y^2$, the squared horizontal distance of $\mathbf{q}$ from the vertical axis through the origin.

(I5) A rotation about $\mathbf{e}_z$ preserves the vertical, $\mathbf{R}_z(\psi)\,\mathbf{e}_z = \mathbf{e}_z$, so for any $\mathbf{R}$ the angle between $\mathbf{R}^\top \mathbf{e}_z$ and $(\mathbf{R}_z(\psi)\,\mathbf{R})^\top \mathbf{e}_z = \mathbf{R}^\top \mathbf{R}_z(\psi)^\top \mathbf{e}_z = \mathbf{R}^\top \mathbf{e}_z$ is zero. Premultiplying a pose by a yaw leaves its roll and pitch, the direction of gravity in the body, unchanged.

(I6) For vectors $\mathbf{h}_1, \dots, \mathbf{h}_N$ with mean $\bar{\mathbf{h}}$,

$$\sum_k |\mathbf{h}_k|^2 - N |\bar{\mathbf{h}}|^2 = \sum_k |\mathbf{h}_k - \bar{\mathbf{h}}|^2.$$

Proof. Expanding the right side, $\sum_k |\mathbf{h}_k|^2 - 2\bar{\mathbf{h}}^\top \sum_k \mathbf{h}_k + N |\bar{\mathbf{h}}|^2$, and substituting $\sum_k \mathbf{h}_k = N\bar{\mathbf{h}}$ gives $\sum_k |\mathbf{h}_k|^2 - N |\bar{\mathbf{h}}|^2$. This is the parallel axis theorem, and the scalar form of (I9) of `plans/local_mapper_correction_ingestion.md`.

(I7) Block diagonal systems. If $\mathbf{H} = \text{blkdiag}(\mathbf{A}, \mathbf{B})$ and $\mathbf{b} = (\mathbf{b}_A, \mathbf{b}_B)$, the solution of $\mathbf{H} \mathbf{x} = \mathbf{b}$ is $\mathbf{x} = (\mathbf{A}^{-1} \mathbf{b}_A, \mathbf{B}^{-1} \mathbf{b}_B)$, because the product of $\mathbf{H}$ with that vector is $(\mathbf{b}_A, \mathbf{b}_B)$. The Schur complement of $\mathbf{B}$ in $\mathbf{H}$ is $\mathbf{A} - \mathbf{0}\,\mathbf{B}^{-1}\,\mathbf{0} = \mathbf{A}$.

(I8) Least squares line fit. Fit $y_k = a + c\,(x_k - \bar{x})$ to $N$ points with independent errors of variance $\sigma^2$. The estimates are $\hat{a} = \bar{y}$ and $\hat{c} = \frac{\sum_k (x_k - \bar{x}) y_k}{S_{xx}}$ with $S_{xx} = \sum_k (x_k - \bar{x})^2$. They are uncorrelated, since $\sum_k (x_k - \bar{x}) = 0$, with variances $\frac{\sigma^2}{N}$ and $\frac{\sigma^2}{S_{xx}}$. The fitted value at $x$ therefore has the variance [10]

$$\text{Var}\big(\hat{a} + \hat{c}\,(x - \bar{x})\big) = \sigma^2 \Big(\frac{1}{N} + \frac{(x - \bar{x})^2}{S_{xx}}\Big).$$

### 2.2 Drift correction in VINS-Mono

VINS-Mono runs a sliding window estimator and, in a separate thread, a pose graph over all keyframes [1]. The window never receives the pose graph's poses. The pose graph keeps a drift, a yaw rotation $\mathbf{r}_\text{drift}$ and a translation $\mathbf{t}_\text{drift}$, and applies it to everything the odometry outputs. After each 4 DOF pose graph optimisation it computes the drift from the newest optimised keyframe `cur_kf`, whose odometry pose is $(\mathbf{R}^\text{vio}, \mathbf{t}^\text{vio})$ and whose optimised pose is $(\mathbf{R}^\text{cur}, \mathbf{t}^\text{cur})$ (`pose_graph/src/pose_graph.cpp`, `PoseGraph::optimize4DoF`) [2],

```cpp
yaw_drift = Utility::R2ypr(cur_r).x() - Utility::R2ypr(vio_r).x();
r_drift = Utility::ypr2R(Vector3d(yaw_drift, 0, 0));
t_drift = cur_t - r_drift * vio_t;
```

and every newer keyframe and every odometry message is mapped by it (`pose_graph_node.cpp`, `vio_callback`) [2],

```cpp
vio_t = posegraph.r_drift * vio_t + posegraph.t_drift;
vio_q = posegraph.r_drift * vio_q;
```

New keyframes enter the pose graph at their drift corrected pose (`PoseGraph::addKeyFrame`) [2]. The mathematics follows in three steps.

Step 1. The drift is a transform $\mathbf{T}_{mw} = (\mathbf{R}_z(\psi), \mathbf{t})$ from the odometry world to the pose graph world. Its yaw $\psi$ is the yaw of $\mathbf{R}^\text{cur}$ less the yaw of $\mathbf{R}^\text{vio}$, and roll and pitch are left alone because gravity makes them observable to the odometry [1, §VIII].

Step 2. The translation is chosen so that the newest keyframe's position agrees exactly, $\mathbf{R}_z(\psi)\,\mathbf{t}^\text{vio} + \mathbf{t} = \mathbf{t}^\text{cur}$, which gives $\mathbf{t} = \mathbf{t}^\text{cur} - \mathbf{R}_z(\psi)\,\mathbf{t}^\text{vio}$, the code's `t_drift`.

Step 3. The odometry's own estimate is never changed, so its prior and its linearisation points stay consistent, and the drift is recomputed from scratch at every pose graph optimisation rather than integrated.

The drift spans exactly the four directions the odometry cannot observe, three translations and the yaw about gravity [1, §VIII]. A correction in those four directions moves the odometry's output between two equally likely solutions of the odometry's own problem, which is why it can be applied outside the estimator without contradicting it. This is the formulation adopted here, with the pose graph replaced by the local mapper and the single keyframe of Step 2 kept as mode 1.

### 2.3 Global fusion in VINS-Fusion

VINS-Fusion's global fusion fuses odometry with GPS in a separate pose graph and maintains `WGPS_T_WVIO`, the transform from the odometry world to the GPS world [3]. After each solve it is set from the last frame of the graph (`global_fusion/src/globalOpt.cpp`, `GlobalOptimization::optimize`),

```cpp
WGPS_T_WVIO = WGPS_T_body * WVIO_T_body.inverse();
```

and every odometry pose is mapped by it in `GlobalOptimization::inputOdom` [3],

```cpp
globalQ = WGPS_T_WVIO.block<3, 3>(0, 0) * OdomQ;
Eigen::Vector3d globalP = WGPS_T_WVIO.block<3, 3>(0, 0) * OdomP + WGPS_T_WVIO.block<3, 1>(0, 3);
```

This is the drift of §2.2 in six degrees of freedom, $\mathbf{T}_{mw} = \hat{\mathbf{T}}_{mK} \mathbf{T}_{wK}^{-1}$ for the last frame $K$, with $\hat{\mathbf{T}}_{mK}$ its globally optimised pose. It would also rotate roll and pitch, which this plan forbids (§3.1).

### 2.4 Absolute orientation

The rigid transform that best aligns two sets of corresponding points $\mathbf{q}_k$ and $\hat{\mathbf{p}}_k$ minimises $\sum_k w_k |\mathbf{R} \mathbf{q}_k + \mathbf{t} - \hat{\mathbf{p}}_k|^2$. Horn [4], Arun, Huang and Blostein [5] and Umeyama [6] solve it in closed form in two steps.

Step 1. For any $\mathbf{R}$ the cost is quadratic in $\mathbf{t}$, and setting its derivative $2\sum_k w_k (\mathbf{R} \mathbf{q}_k + \mathbf{t} - \hat{\mathbf{p}}_k)$ to zero gives $\mathbf{t} = \bar{\hat{\mathbf{p}}} - \mathbf{R}\,\bar{\mathbf{q}}$, with bars the weighted means. The optimal translation aligns the centroids.

Step 2. Substituting Step 1 leaves $\sum_k w_k |\mathbf{R}(\mathbf{q}_k - \bar{\mathbf{q}}) - (\hat{\mathbf{p}}_k - \bar{\hat{\mathbf{p}}})|^2$, which is minimised by the rotation that best aligns the centred sets, read from the singular value decomposition of their cross covariance [6].

Two consequences carry over. First, the translation is anchored at the centroid of the keyframes rather than at any single one, which averages the errors of all of them. Second, the rotation is determined by the spread of the points about their centroid, so a set with no spread determines no rotation from positions. Mode 2 is this problem restricted to a yaw, augmented by the orientation residuals of the keyframes, and solved by Gauss Newton inside the window's iteration rather than in closed form (§3.5).

### 2.5 Overwriting instead of transforming

ORB-SLAM3 after a map merge and ICE-BA after a global correction overwrite the local window's states with the corrected ones (`plans/local_mapper_correction_ingestion.md` §2.3 and §2.6.4). ICE-BA can do so because its local priors are relative and its keyframes are constants of the local window. ORB-SLAM3 discards its prior at a map change. Basalt's prior is absolute and is kept, so it can do neither (`plans/local_mapper_correction_ingestion.md` §2.6.5). Transforming the outputs, as VINS-Mono does, is the only route that keeps the prior.

### 2.6 What carries over

1. From VINS-Mono, the correction lives outside the estimator as a transform on its outputs, spans exactly the four unobservable directions, is recomputed from scratch at every update, and also places the keyframes the upper level receives.
2. From VINS-Fusion, the same transform from the newest frame, applied to every output pose.
3. From absolute orientation, the centroid anchoring and the dependence of the rotation's information on the spread of the keyframes, which mode 2 exploits.
4. From Basalt, the pose error residual and its Jacobian, `relPoseErrorGS` (`include/basalt/utils/ba_utils.h:139-178`), already verified by `RelPoseTest` and `RelPoseGSTest` (`test/src/test_nfr.cpp:24-112`).

## 3. Problem formulation

### 3.1 The transform

The window's world $w$ and the mapper's world $m$ are both gravity aligned. The visual inertial mapper estimates gravity through its inertial factors and fixes the position and yaw of its oldest keyframe as its gauge (`plans/local_mapper_vislam.md` §2). The window's gauge is the same four directions. The two worlds therefore differ by a translation and a yaw, and the transform is parametrised as

$$\mathbf{T}_{mw} = (\mathbf{R}_z(\psi), \mathbf{t}).$$

Roll and pitch are excluded for two reasons. They are observable to both estimators through gravity, so a difference in them is an error and not a gauge, and the roll and pitch of every keyframe the window publishes are what the mapper's inertial factors and roll pitch factors are built on. By (I5) a yaw leaves every pose's roll and pitch unchanged, so the corrected outputs carry the window's own attitude with respect to gravity.

The tangent of $\mathbf{T}_{mw}$ is $\boldsymbol{\xi} = (\delta\mathbf{t}, \delta\psi) \in \mathbb{R}^4$, applied on the left in the mapper's world,

$$\mathbf{t} \leftarrow \mathbf{t} + \delta\mathbf{t},$$

$$\mathbf{R}_z(\psi) \leftarrow \mathbf{R}_z(\delta\psi)\,\mathbf{R}_z(\psi).$$

This is Basalt's left increment of §2.1 with $\delta\boldsymbol{\varphi} = \delta\psi\,\mathbf{e}_z$, so the rotation stays a yaw.

The corrected output of a window state $(\mathbf{T}_{wi}, \mathbf{v}_{wi})$ is

$$\mathbf{T}_{mi} = \mathbf{T}_{mw} \mathbf{T}_{wi},$$

$$\mathbf{v}_{mi} = \mathbf{R}_z(\psi)\,\mathbf{v}_{wi},$$

with the biases unchanged, since they live in the body frame. A landmark $\mathbf{x}_w$ becomes $\mathbf{T}_{mw} \mathbf{x}_w$.

### 3.2 The constants

At every outer iteration of `optimize` the window collects the keyframes present both in `mvpLocalMapPoses` and in its order map, oldest first, with their mapper poses carried to the latest gravity and scale epoch by `GetLocalMapPoses` (`src/vi_estimator/sqrt_keypoint_vio.cpp:3129-3150`). For each such keyframe $k$ it stores the pair

$$(\mathbf{T}_{wk}, \hat{\mathbf{T}}_{mk}),$$

the window's current pose of $k$ at this linearisation and the mapper's pose. Both are held constant through the iteration's step and its evaluation. Taking the window poses at the linearisation of the iteration rather than at every evaluation keeps the model decrease and the actual decrease of the $\mathbf{T}_{mw}$ block consistent, because the block has no Jacobian on the window states (§3.6). $N$ is the number of pairs.

### 3.3 Residual

The residual of keyframe $k$ is the pose error of its corrected pose $\mathbf{C}_k = \mathbf{T}_{mw} \mathbf{T}_{wk}$ against the mapper's pose, expressed in the mapper keyframe's frame,

$$\mathbf{r}_k = \text{log}_d\big(\hat{\mathbf{T}}_{mk}^{-1} \mathbf{C}_k\big),$$

with $\text{log}_d$ the decoupled logarithm `se3_logd`, which returns translation and rotation vector separately (`sophus_utils.hpp:62-68`). Writing $\mathbf{C}_k = (\mathbf{R}_{Ck}, \mathbf{p}_{Ck})$ and $\hat{\mathbf{T}}_{mk} = (\hat{\mathbf{R}}_k, \hat{\mathbf{p}}_k)$, its two parts are

$$\mathbf{r}_{t,k} = \hat{\mathbf{R}}_k^\top (\mathbf{p}_{Ck} - \hat{\mathbf{p}}_k),$$

$$\mathbf{r}_{R,k} = \text{Log}\big(\hat{\mathbf{R}}_k^\top \mathbf{R}_{Ck}\big).$$

This is `relPoseErrorGS` with $\mathbf{T}_{i,j} = \mathbf{I}$, $\mathbf{T}_{w,i} = \mathbf{C}_k$, $\mathbf{T}_{w,j} = \hat{\mathbf{T}}_{mk}$ and scale $1$, since the function returns $\text{log}_d(\mathbf{T}_{i,j} \mathbf{T}_{w,j}^{-1} \mathbf{T}_{w,i})$ (`ba_utils.h:146-148`). The residual is wrapped as `driftPoseError` in `ba_utils.h` (Change 2).

The residual has six rows although the transform has four degrees of freedom. The roll and pitch components of $\mathbf{r}_{R,k}$ measure the attitude disagreement of the two estimators, which no yaw can remove. They stay in the residual as a constant offset of the cost, contribute nothing to the step, since their columns are zero by §3.4, and are reported in the log as part of the largest rotation residual.

Each residual is whitened by the upper Cholesky factor $\mathbf{W}$ of the isotropic information

$$\boldsymbol{\Lambda} = \text{diag}(w_p^2 \mathbf{I}_3, w_R^2 \mathbf{I}_3),$$

with $\sigma_p$ = `vio_global_map_drift_pos_std` and $\sigma_R$ = `vio_global_map_drift_rot_std_deg` in radians.

### 3.4 Jacobians

The Jacobian of $\mathbf{r}_k$ with respect to $\boldsymbol{\xi}$ is derived in four steps.

Step 1. The residual's Jacobian with respect to Basalt's left increment of $\mathbf{C}_k$, $(\delta\mathbf{p}_C, \delta\boldsymbol{\varphi}_C)$. The translation $\mathbf{p}_{Ck}$ enters $\mathbf{r}_{t,k}$ linearly and the rotation increment does not move it, so

$$\frac{\partial\mathbf{r}_{t,k}}{\partial\delta\mathbf{p}_C} = \hat{\mathbf{R}}_k^\top,$$

$$\frac{\partial\mathbf{r}_{t,k}}{\partial\delta\boldsymbol{\varphi}_C} = \mathbf{0}.$$

For the rotation, (I1) with $\mathbf{R} = \mathbf{R}_{Ck}$ gives $\text{Exp}(\delta\boldsymbol{\varphi}_C)\,\mathbf{R}_{Ck} = \mathbf{R}_{Ck}\,\text{Exp}(\mathbf{R}_{Ck}^\top \delta\boldsymbol{\varphi}_C)$, so the rotation residual becomes $\text{Log}\big(\hat{\mathbf{R}}_k^\top \mathbf{R}_{Ck}\,\text{Exp}(\mathbf{R}_{Ck}^\top \delta\boldsymbol{\varphi}_C)\big)$. (I2) with $\boldsymbol{\phi} = \mathbf{r}_{R,k}$ and $\boldsymbol{\epsilon} = \mathbf{R}_{Ck}^\top \delta\boldsymbol{\varphi}_C$ gives

$$\frac{\partial\mathbf{r}_{R,k}}{\partial\delta\boldsymbol{\varphi}_C} = \mathbf{J}_r^{-1}(\mathbf{r}_{R,k})\,\mathbf{R}_{Ck}^\top,$$

$$\frac{\partial\mathbf{r}_{R,k}}{\partial\delta\mathbf{p}_C} = \mathbf{0}.$$

With $\mathbf{E}_k = \text{Exp}(\mathbf{r}_{R,k}) = \hat{\mathbf{R}}_k^\top \mathbf{R}_{Ck}$ the first block is $\hat{\mathbf{R}}_k^\top = \mathbf{E}_k \mathbf{R}_{Ck}^\top$, so stacking gives

$$\mathbf{J}_{C,k} = \begin{bmatrix} \mathbf{E}_k & \mathbf{0} \\ \mathbf{0} & \mathbf{J}_r^{-1}(\mathbf{r}_{R,k}) \end{bmatrix} \begin{bmatrix} \mathbf{R}_{Ck}^\top & \mathbf{0} \\ \mathbf{0} & \mathbf{R}_{Ck}^\top \end{bmatrix},$$

which is `d_res_d_T_w_i` of `relPoseErrorGS` at scale $1$, `rightJacobianInvSE3Decoupled(res, J)` times the block diagonal `Adj` (`ba_utils.h:150-163`), and the matrix of §2.7.4 Step 4 of `plans/local_mapper_correction_ingestion.md` with $\mathbf{T}_i = \mathbf{C}_k$.

Step 2. How $\boldsymbol{\xi}$ moves $\mathbf{C}_k$. Write $\mathbf{q}_k = \mathbf{R}_z(\psi)\,\mathbf{p}_{wk}$, the window position of $k$ rotated into the mapper's axes, so that $\mathbf{p}_{Ck} = \mathbf{q}_k + \mathbf{t}$ and $\mathbf{q}_k = \mathbf{p}_{Ck} - \mathbf{t}$. Applying $\boldsymbol{\xi}$,

$$\mathbf{p}_{Ck}' = \mathbf{R}_z(\delta\psi)\,\mathbf{q}_k + \mathbf{t} + \delta\mathbf{t}.$$

(I3) with $\boldsymbol{\epsilon} = \delta\psi\,\mathbf{e}_z$ and $\mathbf{u} = \mathbf{q}_k$ gives $\mathbf{R}_z(\delta\psi)\,\mathbf{q}_k \approx \mathbf{q}_k + \delta\psi\,\mathbf{e}_z \times \mathbf{q}_k$, and with (I4),

$$\mathbf{p}_{Ck}' \approx \mathbf{p}_{Ck} + \delta\mathbf{t} + \mathbf{q}_k^\perp\,\delta\psi.$$

The rotation becomes $\mathbf{R}_z(\delta\psi)\,\mathbf{R}_z(\psi)\,\mathbf{R}_{wk} = \text{Exp}(\delta\psi\,\mathbf{e}_z)\,\mathbf{R}_{Ck}$, a left increment of $\mathbf{C}_k$ by $\delta\psi\,\mathbf{e}_z$.

Step 3. The two results of Step 2 give the increment of $\mathbf{C}_k$ as a linear map of $\boldsymbol{\xi}$,

$$\begin{bmatrix} \delta\mathbf{p}_C \\ \delta\boldsymbol{\varphi}_C \end{bmatrix} = \mathbf{M}_k \boldsymbol{\xi},$$

$$\mathbf{M}_k = \begin{bmatrix} \mathbf{I}_3 & \mathbf{q}_k^\perp \\ \mathbf{0} & \mathbf{e}_z \end{bmatrix},$$

a $6 \times 4$ matrix whose last column holds $(-q_{k,y}, q_{k,x}, 0, 0, 0, 1)^\top$ by (I4).

Step 4. By the chain rule the Jacobian of the whitened residual is

$$\frac{\partial\mathbf{W} \mathbf{r}_k}{\partial\boldsymbol{\xi}} = \mathbf{W} \mathbf{J}_{C,k} \mathbf{M}_k.$$

It has no column for any window state, so the window's states, prior and linearisation are untouched by construction. Residual and Jacobian are evaluated at the current $\mathbf{T}_{mw}$, because $\mathbf{T}_{mw}$ enters no prior and has no first estimate. The Jacobian is checked numerically by `DriftPoseTest` (Change 8).

### 3.5 The two modes

The two modes differ only in which pairs of §3.2 they use and in their weights, as `LocalMapRows` and `LocalMapRows2` do.

1. Newest, `GlobalMapPoseDriftRows`. The pair of the newest shared keyframe $K$, with $w_p = \frac{1}{\sigma_p}$ and $w_R = \frac{1}{\sigma_R}$. Four unknowns meet six rows, of which the translation and the yaw part of the rotation determine $\mathbf{T}_{mw}$ exactly, so the minimiser makes the corrected keyframe agree with the mapper in position and yaw and leaves only the roll and pitch disagreement. This is the drift of §2.2.
2. All, `GlobalMapPoseDriftRows2`. All $N$ pairs, with $w_p = \frac{1}{\sigma_p \sqrt{N}}$ and $w_R = \frac{1}{\sigma_R \sqrt{N}}$, so that the cost is the mean of the keyframes' pose errors and its total weight does not grow with the overlap. This is the absolute orientation problem of §2.4 in four degrees of freedom with orientation residuals.

`vio_global_map_drift_all` selects mode 2 when true.

### 3.6 One problem with two blocks

The block is solved inside the window's iteration, as asked, with no column shared. Order the unknowns as the window's tangent $\boldsymbol{\delta}_w$ followed by $\boldsymbol{\xi}$. The visual, inertial, prior, stationary and local map rows have zero columns on $\boldsymbol{\xi}$, and the drift rows have zero columns on $\boldsymbol{\delta}_w$. The damped normal equations of the joint problem are therefore

$$\begin{bmatrix} \mathbf{H}_w + \lambda\,\mathbf{D}_w & \mathbf{0} \\ \mathbf{0} & \mathbf{H}_\xi + \lambda\,\mathbf{D}_\xi \end{bmatrix} \begin{bmatrix} \boldsymbol{\delta}_w \\ \boldsymbol{\xi} \end{bmatrix} = -\begin{bmatrix} \mathbf{b}_w \\ \mathbf{b}_\xi \end{bmatrix},$$

with $\mathbf{D}$ the clamped diagonal damping of `optimize` (`sqrt_keypoint_vio.cpp:2091-2094`), $\mathbf{H}_\xi = \sum_k (\mathbf{W} \mathbf{J}_{C,k} \mathbf{M}_k)^\top (\mathbf{W} \mathbf{J}_{C,k} \mathbf{M}_k)$ and $\mathbf{b}_\xi = \sum_k (\mathbf{W} \mathbf{J}_{C,k} \mathbf{M}_k)^\top \mathbf{W} \mathbf{r}_k$. By (I7) the solution is the window's own step and a separate $4 \times 4$ solve, and the Schur complement of the $\boldsymbol{\xi}$ block, the window's information once $\mathbf{T}_{mw}$ is eliminated, is $\mathbf{H}_w$ unchanged. The implementation therefore keeps the window's matrix as it is and solves the $4 \times 4$ block beside it with the same $\lambda$, which is the joint solve written block by block.

The two blocks share the Levenberg–Marquardt control. The drift cost joins `error_total` and `after_error_total`, its exact model decrease joins `l_diff`, its step joins `step_norminf`, and a rejected step restores $\mathbf{T}_{mw}$ with the window. The window's step for a given $\lambda$ is unchanged, but the shared ratio $\frac{f_\text{diff}}{l_\text{diff}}$ and the shared termination tests mean that $\lambda$ and the number of iterations can differ from a run without the block. The drift problem is nearly linear, so its actual decrease is close to its model decrease, which raises the shared ratio slightly and lowers $\lambda$ slightly faster. This coupling is the price of solving in the same problem and is zero when the block is off, the default.

### 3.7 Gate

The block is active, and the outputs are corrected, when all of the following hold.

1. `vio_global_map_drift_pos_std` and `vio_global_map_drift_rot_std_deg` are positive.
2. `local_mapper_type` is `VI`. The NFR mapper also consumes the estimator's marginalisation packets, which stay in the window's world (§9), so a corrected keyframe and an uncorrected packet would disagree.
3. The gravity and scale period is not active. During the period the window's world changes by a similarity at every solve (`RecentreGravityScale`), which a translation and yaw cannot follow. After the fold the window's world is fixed (`FoldGravityScale`). Note, 2026-11-24. This item previously gave as its reason that the mapper applies the estimator's corrections, so that holding $\mathbf{T}_{mw} = \mathbf{I}$ kept the two worlds identical. Since §10 the visual inertial mapper keeps its own world and that reason no longer holds.
4. `mpLocalMapOpen` is set, the gate of the relative rows (`sqrt_keypoint_vio.cpp:1728`, `:2924`).
5. At least one window keyframe has a mapper pose.

Until the first step is applied the outputs are bit identical to today's, because no multiplication by $\mathbf{T}_{mw}$ takes place. Sophus builds the product of two rotations through the quaternion constructor of `SO3`, which divides by the quaternion's norm (`thirdparty/Sophus/sophus/so3.hpp:357-369`, `:527-533`), so a multiplication by the identity is not guaranteed to be bit exact, and the flag `mpTmwActive` skips it.

### 3.8 The loop through the mapper

The keyframes the estimator publishes carry $\mathbf{T}_{mw} \mathbf{T}_{wk}$ and $\mathbf{R}_z(\psi)\,\mathbf{v}_{wk}$. The visual inertial mapper seeds each new keyframe's state from them (`LocalMapperVI::AddKeyframeState`, `src/vi_estimator/local_mapper_vi.cpp:61-98`), so new keyframes enter at a pose already consistent with the mapper's world. The mapper then refines them while holding its oldest keyframe's position and yaw, and returns them, and $\mathbf{T}_{mw}$ is re-estimated from scratch at every solve. No quantity is integrated around the loop, so a disagreement cannot accumulate through it. The inertial factor between the last keyframe published before a change of $\mathbf{T}_{mw}$ and the first after it sees a jump in its initial values only, which the mapper's solve removes, as for any other correction.

The relative rows are unaffected. A pair's measurement $\hat{\mathbf{T}}_{mi}^{-1} \hat{\mathbf{T}}_{mj}$ is invariant to a common premultiplication of the mapper poses, so whether the mapper's world differs from the window's by $\mathbf{T}_{mw}$ or not, `LocalMapRows` sees the same constants. `LocalMapGaps` compares relative rotations and translations and is likewise unchanged.

### 3.9 What stays in the window's world

The window's states, the prior, the delayed marginalisation store, the landmarks, the `vio_state` log and the marginalisation packets to the NFR mapper stay in the window's world. The `vio_state` log keeps the raw window pose, and the new `vio_global_map_drift` log records $\mathbf{T}_{mw}$, so the corrected pose of any row can be reconstructed. The `gt_eval` log records the pose returned by `ProcessFrame`, which becomes the corrected one (`src/controller.cpp:260-277`).

## 4. Information content of the two modes

The modes are compared in a linearised model that isolates their difference, as the topologies were in `plans/local_mapper_correction_ingestion.md` §3.5, followed by the effects the model does not capture.

### 4.1 The information of one keyframe

Assume the corrected keyframe agrees with the mapper to first order, so $\mathbf{E}_k \approx \mathbf{I}$ and $\mathbf{J}_r^{-1} \approx \mathbf{I}$ by (I2). Then $\mathbf{J}_{C,k} \approx \text{blkdiag}(\hat{\mathbf{R}}_k^\top, \hat{\mathbf{R}}_k^\top)$ in Step 1 of §3.4 with $\mathbf{R}_{Ck} \approx \hat{\mathbf{R}}_k$. The information is isotropic within each block, and a rotation of the rows does not change $\mathbf{J}^\top \boldsymbol{\Lambda} \mathbf{J}$, so the information of keyframe $k$ is

$$\mathbf{H}_k = \mathbf{M}_k^\top \boldsymbol{\Lambda} \mathbf{M}_k.$$

Multiplying out $\mathbf{M}_k$ of §3.4 Step 3, with $\mathbf{e}_z^\top \mathbf{e}_z = 1$,

$$\mathbf{H}_k = \begin{bmatrix} w_p^2 \mathbf{I}_3 & w_p^2 \mathbf{q}_k^\perp \\ w_p^2 \mathbf{q}_k^{\perp\top} & w_p^2 |\mathbf{q}_k^\perp|^2 + w_R^2 \end{bmatrix}.$$

The translation block is the position rows. The yaw entry has two sources, the yaw part of the rotation rows, $w_R^2$, and the lever arm, $w_p^2 |\mathbf{q}_k^\perp|^2$, because a yaw about the origin moves a keyframe at horizontal distance $|\mathbf{q}_k^\perp|$ by that distance per radian. The roll and pitch rows have zero columns and add nothing.

### 4.2 Mode 1

Mode 1 has $N = 1$ with $w_p^2 = \frac{1}{\sigma_p^2}$ and $w_R^2 = \frac{1}{\sigma_R^2}$. The lever arm couples yaw and translation through the off diagonal block. Its meaning follows by eliminating the translation. The Schur complement of the translation block (§2.2.3 of the ingestion plan) gives the yaw information once the translation is free,

$$\frac{|\mathbf{q}_K^\perp|^2}{\sigma_p^2} + \frac{1}{\sigma_R^2} - \frac{1}{\sigma_p^2}\,\mathbf{q}_K^{\perp\top} \mathbf{q}_K^\perp = \frac{1}{\sigma_R^2}.$$

The lever arm cancels exactly. A single keyframe's position cannot tell a yaw about the origin from a translation, so its yaw comes from its rotation rows alone. Its translation information is $\frac{1}{\sigma_p^2}$ per axis, and the translation is anchored at the keyframe itself, since $\mathbf{t}$ is then $\hat{\mathbf{p}}_K - \mathbf{q}_K$. The system is exactly determined in position and yaw, so the residual at the minimiser is the roll and pitch disagreement alone. Mode 1 has no redundancy and no way to see a wrong mapper pose.

### 4.3 Mode 2

Mode 2 sums $N$ keyframes with $w_p^2 = \frac{1}{N\sigma_p^2}$ and $w_R^2 = \frac{1}{N\sigma_R^2}$. Summing $\mathbf{H}_k$ of §4.1,

$$\mathbf{H} = \begin{bmatrix} \frac{1}{\sigma_p^2} \mathbf{I}_3 & \frac{1}{\sigma_p^2} \bar{\mathbf{q}}^\perp \\ \frac{1}{\sigma_p^2} \bar{\mathbf{q}}^{\perp\top} & \frac{1}{N\sigma_p^2} \sum_k |\mathbf{q}_k^\perp|^2 + \frac{1}{\sigma_R^2} \end{bmatrix},$$

with $\bar{\mathbf{q}}^\perp = \frac{1}{N}\sum_k \mathbf{q}_k^\perp$, which is $\mathbf{e}_z \times \bar{\mathbf{q}}$ by linearity of the cross product. Eliminating the translation as in §4.2,

$$\frac{1}{N\sigma_p^2} \sum_k |\mathbf{q}_k^\perp|^2 + \frac{1}{\sigma_R^2} - \frac{1}{\sigma_p^2} |\bar{\mathbf{q}}^\perp|^2.$$

By (I6) with $\mathbf{h}_k = \mathbf{q}_k^\perp$, $\sum_k |\mathbf{q}_k^\perp|^2 - N |\bar{\mathbf{q}}^\perp|^2 = \sum_k |\mathbf{q}_k^\perp - \bar{\mathbf{q}}^\perp|^2$. The length of $\mathbf{q}_k^\perp - \bar{\mathbf{q}}^\perp = \mathbf{e}_z \times (\mathbf{q}_k - \bar{\mathbf{q}})$ is the horizontal distance of keyframe $k$ from the centroid, written $|\mathbf{h}_k - \bar{\mathbf{h}}|$ with $\mathbf{h}$ the horizontal part of $\mathbf{q}$. The yaw information of mode 2 is therefore

$$\mathcal{I}_\psi = \frac{1}{\sigma_p^2} \cdot \frac{1}{N}\sum_k |\mathbf{h}_k - \bar{\mathbf{h}}|^2 + \frac{1}{\sigma_R^2}.$$

The first term is the absolute orientation information of §2.4 Step 2, the horizontal spread of the keyframes, and the second the mean of the rotation rows. Its translation information is $\frac{1}{\sigma_p^2}$ per axis, anchored at the centroid by §2.4 Step 1. The yaw information of mode 2 exceeds that of mode 1 by the spread term, and its translation information equals it, because of the mean weighting.

### 4.4 The decomposition of a disagreement

Let $\mathbf{d}_k$ be the disagreement of keyframe $k$ in the mapper's world after some $\mathbf{T}_{mw}$, and take the rotations to agree, as in §3.5.1 of the ingestion plan. A translation of $\mathbf{T}_{mw}$ adds the same vector to every $\mathbf{d}_k$, the uniform shift $\boldsymbol{\iota}_N$ of that plan's (I10). The two modes remove it differently.

1. Mode 1 sets the translation so that $\mathbf{d}_K = \mathbf{0}$, which leaves $\mathbf{d}_k - \mathbf{d}_K$ at every other keyframe. This is the anchor of the star topology placed at the newest shared keyframe rather than the oldest, an oblique projection of $\mathbf{d}$ along $\boldsymbol{\iota}_N$.
2. Mode 2 sets it so that the mean is zero, which leaves $\mathbf{d}_k - \bar{\mathbf{d}}$. This is the orthogonal projection $\mathbf{P} \mathbf{d}$ of that plan's §3.5.2 Step 7a.

By §3.5.1 Step 3d of the ingestion plan the translation cost that mode 2 leaves at its minimiser, with $\sigma_p$ in common, is $\frac{1}{2\sigma_p^2} \cdot \frac{1}{N}\sum_k |\mathbf{d}_k - \bar{\mathbf{d}}|^2$, which is $E_2$, the cost of the pairwise relative rows. Allowing the yaw to move as well can only lower it further. The two parts of the system thus divide every disagreement between them. Mode 2 takes the best common translation and yaw, the part the relative rows cannot see, and `LocalMapRows2` takes what remains, the part $\mathbf{T}_{mw}$ cannot see. Mode 1 pairs in the same way with the anchor topology, at a different anchor.

### 4.5 Accuracy under independent map errors

Model the mapper's poses as the truth plus independent errors of standard deviations $\sigma$ per position axis and $\sigma_\psi$ in yaw, the model of §3.5.3 of the ingestion plan, with the weights of §3.5 set to the same values. Mode 2 is a weighted least squares problem whose weights are all scaled by the same $\frac{1}{N}$, and a common scale of the weights does not move a least squares minimiser. Its estimate is therefore the generalised least squares estimate under this model, and its covariance is the inverse of the unscaled information, $N$ times that of §4.3.

1. Translation at the centroid. Mode 1 has variance $\sigma^2$ per axis at keyframe $K$. Mode 2 has $\frac{\sigma^2}{N}$ at the centroid.
2. Yaw. Mode 1 has $\sigma_\psi^2$. Mode 2 has $\big(N\sigma_\psi^{-2} + \sigma^{-2} \sum_k |\mathbf{h}_k - \bar{\mathbf{h}}|^2\big)^{-1}$.
3. At the current frame. The output that matters is the current frame, at horizontal distance $\ell$ from the anchor of each mode. A yaw error $\epsilon_\psi$ displaces it laterally by $\ell\,\epsilon_\psi$, and the translation and yaw estimates are uncorrelated at the anchor by the centring of §2.4, so the lateral variance is the anchor variance plus $\ell^2$ times the yaw variance. With $\sigma_\psi \to \infty$, mode 2 on keyframes evenly spaced by $\Delta$ along a straight track reduces to the line fit of (I8), with $S_{xx} = \Delta^2 \frac{N(N^2 - 1)}{12}$, and at the newest keyframe, $\ell = \Delta\frac{N - 1}{2}$ from the centroid,

$$\sigma^2\Big(\frac{1}{N} + \frac{\Delta^2 (N - 1)^2 / 4}{\Delta^2 N(N^2 - 1) / 12}\Big) = \sigma^2 \cdot \frac{4N - 2}{N(N + 1)}.$$

At $N = 5$ this is $0.6\,\sigma^2$, and at $N = 7$ it is $0.46\,\sigma^2$, against $\sigma^2$ for mode 1 at its own anchor. Mode 2 is more accurate at the newest keyframe even before its rotation rows are counted.

With the values of `data/sitl_config_vo.json`, $\sigma_p = 0.15$ m and $\sigma_R = 0.11°$, the median overlap of the replay of §5.1, $N = 5$ (`vio_local_map.csv`, `keyframes`), and the cruise keyframe spacing $\Delta = 2.01$ m (`context/vio_optical_flow_instrumentation.md`), the spread term of §4.3 is $\frac{1}{0.0225} \cdot \frac{1}{5} \cdot 4.04 \cdot \frac{5 \cdot 24}{12} = 359$ rad$^{-2}$ against $\frac{1}{\sigma_R^2} = 2.71 \times 10^5$ rad$^{-2}$, so the yaw comes almost entirely from the rotation rows in both modes. The comparison then reduces to averaging.

| Quantity, independent errors | Mode 1 | Mode 2 |
| --- | --- | --- |
| Translation std per axis at the anchor | $0.15$ m | $\frac{0.15}{\sqrt{5}} = 0.067$ m |
| Yaw std | $0.11°$ | $\frac{0.11°}{\sqrt{5}} = 0.049°$ |
| Lateral std added at $\ell = 8$ m | $8 \cdot 0.0019 = 0.015$ m | $8 \cdot 0.00086 = 0.0069$ m |

Under fully correlated errors, a common offset of all mapper poses, the two modes give the same transform, since both reproduce the offset exactly. The mapper's errors lie between the two cases, so the gain of mode 2 lies between $1$ and $\sqrt{N}$ in standard deviation.

### 4.6 Temporal behaviour

The outputs inherit every change of $\mathbf{T}_{mw}$ as a jump.

1. Mode 1 changes whenever the newest shared keyframe changes or the mapper revises it, by the full disagreement difference $\mathbf{d}_{K'} - \mathbf{d}_K$.
2. Mode 2 changes as keyframes enter and leave the overlap one at a time, each by $\frac{1}{N}$ of its disagreement relative to the mean, and by the mapper's revisions averaged over $N$ keyframes.

Mode 2 is therefore smoother by about $N$ in step size, the same contrast as the marginalisation steps of the anchor topology in §3.5.4 item 3 of the ingestion plan.

### 4.7 Effects outside the linear model

1. Lever arm conditioning. The off diagonal entries of §4.1 grow with $|\mathbf{q}_k^\perp|$, the horizontal distance of the keyframe from the window's origin, hundreds of metres in a long flight. The Schur complements of §4.2 and §4.3 show the estimate is unaffected, and a $4 \times 4$ LDLT in double precision is exact enough, but the diagonal damping of Levenberg–Marquardt acts on the yaw entry $w_p^2 |\mathbf{q}^\perp|^2 + w_R^2$, which slows the yaw step by $1 + \lambda$ at most. With $\lambda$ near `vio_lm_lambda_min` = $10^{-5}$ the effect is negligible.
2. Convergence from identity. The first solve after the gate opens starts from $\mathbf{T}_{mw} = \mathbf{I}$. The problem is linear in $\mathbf{t}$ and nearly linear in $\psi$ for yaw disagreements of a few degrees, so one or two Gauss Newton steps converge, and the shared iterations of `optimize` suffice. A frame that terminates early leaves the remainder to the next frame, which starts from the current value.
3. Mapper latency. The mapper's poses arrive one mapper cycle late, 0.5 to 2 s in the replay of §5.1, so the newest shared keyframe may lie several keyframes behind the current frame. Mode 1 extrapolates from it, mode 2 from the centroid, and §4.5 item 3 bounds both.
4. Roll and pitch disagreement. It remains in the residual as an irreducible cost. Through $\mathbf{J}_r^{-1}(\mathbf{r}_{R,k})$ it couples weakly into the yaw column at second order, which is the correct linearisation of the yaw error in its presence.

### 4.8 Comparison

| Property | Mode 1, `GlobalMapPoseDriftRows` | Mode 2, `GlobalMapPoseDriftRows2` |
| --- | --- | --- |
| Keyframes used | the newest shared one | all $N$ shared |
| Weights $w_p^2$, $w_R^2$ | $\frac{1}{\sigma_p^2}$, $\frac{1}{\sigma_R^2}$ | $\frac{1}{N\sigma_p^2}$, $\frac{1}{N\sigma_R^2}$ |
| Translation anchored at | the newest shared keyframe | the centroid |
| Translation information per axis | $\frac{1}{\sigma_p^2}$ | $\frac{1}{\sigma_p^2}$ |
| Yaw information | $\frac{1}{\sigma_R^2}$ | $\frac{1}{\sigma_R^2} + \frac{1}{\sigma_p^2} \cdot \frac{1}{N}\sum_k \vert\mathbf{h}_k - \bar{\mathbf{h}}\vert^2$ |
| Residual at the minimiser | roll and pitch only | roll and pitch plus at most $E_2$ |
| Projection of the disagreement | oblique, along $\boldsymbol{\iota}_N$ at $K$ | orthogonal, $\mathbf{P}$ |
| Variance at the newest keyframe, line track, no rotation rows | $\sigma^2$ | $\sigma^2 \frac{4N - 2}{N(N + 1)}$ |
| Step of the output at an overlap change | full | about $\frac{1}{N}$ |
| Sensitivity to one wrong mapper pose | total if it is $K$, none otherwise | $\frac{1}{N}$ whichever it is |
| Precedent | VINS-Mono drift, VINS-Fusion `WGPS_T_WVIO` | Horn, Umeyama |
| Rows, columns | $6$, $4$ | $6N$, $4$ |

### 4.9 Expected outcome

1. Mode 2 gives smoother corrected outputs and a lower error against ground truth at the current frame when the mapper's keyframe errors are of similar size.
2. Mode 1 follows the mapper's newest estimate most closely, which matters when the mapper's newest keyframes are the most accurate, as after a loop closure of the future global mapper.
3. Both leave the window's estimate, the `vio_state` log and the relative rows' behaviour unchanged except through the shared Levenberg–Marquardt control of §3.6.

## 5. Keyframe acceptance until the scale settles

### 5.1 Evidence

The replay `/ws/logs/slam/2026-11-24_15-26-11` ran `data/sitl_config_vo.json` with `local_mapper_vi_kf_min_interval_s` = 0, so the visual inertial mapper accepted every keyframe, with `local_mapper_kf_max_interval_s` = 0.3 and `local_mapper_max_local_map_size` = 30. Times below are relative to the first gravity and scale epoch, $t_0$ = 50.619 s of bag time.

1. The map held 30 keyframes from the first ten seconds to the end (`map_vi_opt.csv`, `keyframes`).
2. The mapper's cycle grew from a median of 0.49 s in the first ten seconds to between 1.06 and 2.02 s from 20 s onwards, of which the two optimisation passes took 85 to 90 percent (`map_cycle_timing.csv`, `total`, `optimize_1`, `optimize_2`). Each cycle drained two to four keyframes, so the mapper ran up to two seconds behind the estimator.
3. The scale was held at $1$ until 4.95 s, moved in large coarse steps until the first delayed marginalisation was installed at 12.54 s (`vio_gravity_scale.csv`, `swap_event` = 6), including a step of $-0.044$ in log scale at the install, and then moved by less than $10^{-3}$ per epoch. The gravity and scale block was folded at 22.92 s (`vio_delayed_marg.csv`, `fold_settled`).

The dense map helps while the scale is uncertain, because every short inertial interval constrains it with little preintegration noise. Once the scale is fixed, the same density only shortens the map's horizon and lengthens its cycle. A sparser map after settling covers a larger area with the same number of keyframes, and the inertial span between kept keyframes stays bounded by `local_mapper_vi_max_imu_span_s`, so the inertial factors do not accrue additional pose error (`plans/local_mapper_vislam.md` §2).

### 5.2 The rule

A scale update is an epoch of the gravity and scale log whose scale differs from the previous epoch's. The log appends an epoch at every solve of the period (`RecentreGravityScale`, `sqrt_keypoint_vio.cpp:2565`), including solves that change only the gravity direction, and while the scale is held its steps are exactly zero, so only epochs with a nonzero scale step count. The scale has settled once `local_mapper_scale_settle_count` consecutive updates each have an absolute log scale step below `local_mapper_scale_settle_thresh`. The state latches.

The threshold was set from the replay of §5.1 by replaying the rule over its 229 scale updates.

| Threshold | Settled at | Epoch | Later updates at or above the threshold | Largest later step |
| --- | --- | --- | --- | --- |
| $5 \times 10^{-4}$ | 12.81 s | 300 | 9 | $1.02 \times 10^{-3}$ |
| $10^{-3}$ | 12.81 s | 300 | 1 | $1.02 \times 10^{-3}$ |
| $2 \times 10^{-3}$ | 8.58 s | 201 | 12 | $4.44 \times 10^{-2}$ |
| $5 \times 10^{-3}$ | 8.58 s | 201 | 2 | $4.44 \times 10^{-2}$ |
| $10^{-2}$ | 7.21 s | 169 | 4 | $4.44 \times 10^{-2}$ |

A threshold of $2 \times 10^{-3}$ or more latches during the coarse phase and misses the step of $-0.044$ at the install. $10^{-3}$ latches 0.27 s after the install, after the install's step and two follow up steps of $-0.0099$ and $-0.0011$, and only one later step reaches the threshold, by 2 percent. $5 \times 10^{-4}$ latches at the same epoch with less margin. The plan sets $10^{-3}$, that is 0.1 percent of scale per update, with a count of $3$.

The estimator stops appending epochs once the period is folded, so a fold before the rule latches would leave the mapper dense for the rest of the run. Every keyframe the estimator publishes during the period follows at least one solve and hence one new epoch, since `PublishKeyframe` runs after `optimize` in `optimize_and_marg` (`sqrt_keypoint_vio.cpp:2388-2394`). Two consecutive keyframes that carry the same nonzero epoch therefore mark the end of the period, and the rule latches on it as well. The keyframe's own epoch, `Keyframe::mGsEpoch`, is used rather than the log's latest epoch, so the test does not depend on when the mapper's thread reads the log. In the replay this fallback would have fired at 22.92 s, after the main rule.

When the estimator has no gravity and scale log, or the threshold is $0$, the scale is settled from the first keyframe and the mapper behaves exactly as today.

### 5.3 What settling changes

1. Before settling, `LocalMapperVI::AcceptKeyframe` accepts every keyframe, ignoring `local_mapper_vi_kf_min_interval_s`. After settling, the configured spacing applies.
2. Before settling, `MapperBase::SelectKeyframesToCull` skips its redundancy criterion and applies only its capacity criterion, which removes the oldest keyframes beyond `local_mapper_max_local_map_size` (`mapper_base.cpp:950-966`), so the map is a dense window of the newest keyframes. After settling, the redundancy criterion culls the dense backlog, at most `local_mapper_max_cull_per_pass` per cycle, and the map grows sparse.

`data/sitl_config_vo.json` sets `local_mapper_vi_kf_min_interval_s` back to the default 0.3 s, since the dense phase now comes from the rule. The value 0 of the replay would keep every keyframe after settling as well.

## 6. Implementation plan

### Change 1. Configuration keys, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `data/*.json`, `data/iccv21/basalt_batch_config.toml`

Three keys follow `vio_local_map_pairwise` (`vio_config.h:118`), and two follow `local_mapper_vi_kf_min_interval_s` (`vio_config.h:237`).

```cpp
    // Standard deviations of the upper mapper's keyframe poses in the fit of
    // the translation and yaw from the window's world to the mapper's,
    // translation in metres and rotation in degrees, 0 disables the fit and
    // the correction of the outputs.
    double vio_global_map_drift_pos_std;
    double vio_global_map_drift_rot_std_deg;
    // Fit to every keyframe the mapper and the window share when true, and to
    // the newest of them when false.
    bool vio_global_map_drift_all;
```

```cpp
    // Largest absolute log scale step of the gravity and scale log that counts
    // towards settling, 0 settles at once. Until the scale settles the mapper
    // keeps every keyframe and culls only beyond its capacity.
    double local_mapper_scale_settle_thresh;
    // Consecutive scale steps below the threshold that settle the scale.
    int local_mapper_scale_settle_count;
```

Defaults in `VioConfig::VioConfig`, after `vio_local_map_pairwise = true;` (`vio_config.cpp:94`) and after `local_mapper_vi_kf_min_interval_s = 0.3;` (`:160`).

```cpp
  vio_global_map_drift_pos_std = 0.0;
  vio_global_map_drift_rot_std_deg = 0.0;
  vio_global_map_drift_all = true;
```

```cpp
  local_mapper_scale_settle_thresh = 0.0;
  local_mapper_scale_settle_count = 3;
```

Serialisation, after `ar(CEREAL_NVP(config.vio_local_map_pairwise));` (`:279`) and after `ar(CEREAL_NVP(config.local_mapper_vi_kf_min_interval_s));` (`:344`).

```cpp
  ar(CEREAL_NVP(config.vio_global_map_drift_pos_std));
  ar(CEREAL_NVP(config.vio_global_map_drift_rot_std_deg));
  ar(CEREAL_NVP(config.vio_global_map_drift_all));
```

```cpp
  ar(CEREAL_NVP(config.local_mapper_scale_settle_thresh));
  ar(CEREAL_NVP(config.local_mapper_scale_settle_count));
```

Every file in `data/` gains the keys at the same places, because a missing key is fatal (`context/vio_config_json.md`). In the seven JSON files, after `"config.vio_local_map_pairwise": true,`,

```json
        "config.vio_global_map_drift_pos_std": 0.0,
        "config.vio_global_map_drift_rot_std_deg": 0.0,
        "config.vio_global_map_drift_all": true,
```

and after `"config.local_mapper_vi_kf_min_interval_s": ...,`,

```json
        "config.local_mapper_scale_settle_thresh": 0.0,
        "config.local_mapper_scale_settle_count": 3,
```

with the same lines in TOML syntax in `data/iccv21/basalt_batch_config.toml` after lines 51 and 113. `data/sitl_config_vo.json` instead sets the drift standard deviations to those of its relative rows, enables the settle rule with the threshold of §5.2, and restores the default spacing.

```json
        "config.vio_global_map_drift_pos_std": 0.15,
        "config.vio_global_map_drift_rot_std_deg": 0.11,
        "config.vio_global_map_drift_all": true,
```

```json
        "config.local_mapper_vi_kf_min_interval_s": 0.3,
        "config.local_mapper_scale_settle_thresh": 0.001,
        "config.local_mapper_scale_settle_count": 3,
```

Backwards compatibility. Every file except `data/sitl_config_vo.json` keeps its behaviour, the drift being off and the settle threshold $0$. The SITL configuration changes deliberately. Its outputs are corrected after the gravity and scale period, and its mapper is dense until the scale settles and spaced by 0.3 s afterwards.

### Change 2. The drift residual, `include/basalt/utils/ba_utils.h`

Added after `relPoseErrorGS` (`ba_utils.h:178`), in the file's two space indentation.

```cpp
// Pose error of T_w_k carried into the world m by the translation and yaw
// T_m_w, against T_m_k, with its Jacobian in the left world increment of
// T_m_w restricted to its translation and its rotation about the world z
// axis.
template <class Scalar>
Sophus::Vector6<Scalar> driftPoseError(
    const Sophus::SE3<Scalar>& T_m_w, const Sophus::SE3<Scalar>& T_w_k,
    const Sophus::SE3<Scalar>& T_m_k,
    Eigen::Matrix<Scalar, 6, 4>* d_res_d_drift = nullptr) {
  const Sophus::SE3<Scalar> T_c = T_m_w * T_w_k;
  Sophus::Matrix6<Scalar> d_res_d_T_c;
  const Sophus::Vector6<Scalar> res = relPoseErrorGS<Scalar>(
      Sophus::SE3<Scalar>(), T_c, T_m_k, Scalar(1),
      d_res_d_drift ? &d_res_d_T_c : nullptr);

  if (d_res_d_drift) {
    // A yaw of T_m_w moves the corrected position by e_z x q.
    const Eigen::Matrix<Scalar, 3, 1> q =
        T_c.translation() - T_m_w.translation();
    Eigen::Matrix<Scalar, 6, 4> M;
    M.setZero();
    M.template topLeftCorner<3, 3>().setIdentity();
    M(0, 3) = -q.y();
    M(1, 3) = q.x();
    M(5, 3) = Scalar(1);
    *d_res_d_drift = d_res_d_T_c * M;
  }

  return res;
}
```

Backwards compatibility. A new function in a header, used only by Change 4.

### Change 3. Declarations, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`

`GetLocalMapPoses` (`sqrt_keypoint_vio.h:177-181`) gains an optional argument whose default keeps its gate, and its comment states the new case.

```cpp
    // Timestamps of the keyframes the mapper and the window share, oldest
    // first, and their mapper poses carried to the latest epoch. Empty while
    // the gate is closed, or while the local map rows are off unless
    // requireRows is false.
    void GetLocalMapPoses(const AbsOrderMap& aom, std::vector<int64_t>& vIds,
                          Eigen::aligned_vector<Sophus::SE3d>& vPoses,
                          bool requireRows = true) const;
```

A pair type at namespace scope, before `class SqrtKeypointVioEstimator`, so that the free function of Change 4 takes it without naming a template instantiation. Both instantiations hold the poses in `double`, as `mvpLocalMapPoses` does.

```cpp
// A window keyframe pose and the upper mapper's pose of the same keyframe
// carried to the latest epoch.
struct DriftPair {
    Sophus::SE3d mTwk;
    Sophus::SE3d mTmk;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
```

Added after `RelPoseFactorRows` (`:205-209`).

```cpp
    // Pairs of every keyframe the mapper and the window share, oldest first.
    // Empty while the fit of the transform to the mapper's world is off or
    // its gate is closed.
    void GetGlobalMapPairs(const AbsOrderMap& aom,
                           Eigen::aligned_vector<DriftPair>& vPairs) const;
    // Rows of the pose error of the newest shared keyframe carried by Tmw,
    // with columns for the translation and yaw of Tmw only.
    void GlobalMapPoseDriftRows(const Eigen::aligned_vector<DriftPair>& vPairs,
                                const Sophus::SE3d& Tmw, Eigen::MatrixXd& J,
                                Eigen::VectorXd& r, double* maxTrans = nullptr,
                                double* maxRot = nullptr) const;
    // The same rows for every shared keyframe, each weighted by the inverse
    // of their number.
    void GlobalMapPoseDriftRows2(
        const Eigen::aligned_vector<DriftPair>& vPairs, const Sophus::SE3d& Tmw,
        Eigen::MatrixXd& J, Eigen::VectorXd& r, double* maxTrans = nullptr,
        double* maxRot = nullptr) const;
    // A pose, point or state carried from the window's world to the mapper's.
    Sophus::SE3d ToMapFrame(const Sophus::SE3d& T) const;
    Eigen::Vector3d ToMapFrame(const Eigen::Vector3d& p) const;
    PoseVelBiasState<double> ToMapFrame(const PoseVelBiasState<double>& s) const;
```

Members, after `mpLocalMapDiag` (`:455`).

```cpp
    // Translation and yaw from the window's world to the upper mapper's,
    // fitted in optimize and applied to every published pose once
    // mpTmwActive is set.
    Sophus::SE3d mpTmw;
    bool mpTmwActive = false;
    // Pair count, cost and largest unweighted residuals of the fit at the end
    // of the last optimize.
    int mpDriftPairs = 0;
    double mpDriftCost = 0, mpDriftMaxTrans = 0, mpDriftMaxRot = 0;
```

Backwards compatibility. The existing callers of `GetLocalMapPoses` pass three arguments and keep their gate. Everything else is new.

### Change 4. The rows and the output transform, `src/vi_estimator/sqrt_keypoint_vio.cpp`

The gate of `GetLocalMapPoses` (`:3134-3136`) honours the new argument.

```cpp
    if (!mpLocalMapOpen ||
        (requireRows && (config.vio_local_map_pos_std <= 0 ||
                         config.vio_local_map_rot_std_deg <= 0)))
        return;
```

The definition's signature gains `bool requireRows` to match Change 3.

`localMapInformation` (`:3106-3115`) becomes a call of a general function, with bit identical results, since the operations and their order are unchanged.

```cpp
// Isotropic information of one pose error with both variances multiplied by
// norm, rotation standard deviation in radians.
Sophus::Matrix6d poseInformation(double posStd, double rotStd, double norm) {
    Sophus::Matrix6d info = Sophus::Matrix6d::Zero();
    info.diagonal().head<3>().setConstant(1.0 / (posStd * posStd * norm));
    info.diagonal().tail<3>().setConstant(1.0 / (rotStd * rotStd * norm));
    return info;
}

// Isotropic information of one local map pair with both variances multiplied
// by norm.
Sophus::Matrix6d localMapInformation(const VioConfig& config, double norm) {
    return poseInformation(config.vio_local_map_pos_std,
                           config.vio_local_map_rot_std_deg * M_PI / 180.0,
                           norm);
}

// The same for one pose error of the fit to the upper mapper's world.
Sophus::Matrix6d driftInformation(const VioConfig& config, double norm) {
    return poseInformation(config.vio_global_map_drift_pos_std,
                           config.vio_global_map_drift_rot_std_deg * M_PI /
                               180.0,
                           norm);
}

// Whitened drift pose errors of the given pairs and their Jacobians in the
// translation and yaw of Tmw.
void poseDriftRows(const Eigen::aligned_vector<DriftPair>& vPairs,
                   const Sophus::SE3d& Tmw, const Sophus::Matrix6d& info, Eigen::MatrixXd& J,
    Eigen::VectorXd& r, double* maxTrans, double* maxRot) {
    J.setZero(POSE_SIZE * vPairs.size(), 4);
    r.setZero(POSE_SIZE * vPairs.size());
    if (vPairs.empty()) return;

    const Sophus::Matrix6d W = info.llt().matrixU();
    for (size_t k = 0; k < vPairs.size(); ++k) {
        Eigen::Matrix<double, POSE_SIZE, 4> Jk;
        const Sophus::Vector6d res =
            driftPoseError<double>(Tmw, vPairs[k].mTwk, vPairs[k].mTmk, &Jk);
        const int row = int(POSE_SIZE * k);
        J.block<POSE_SIZE, 4>(row, 0) = W * Jk;
        r.segment<POSE_SIZE>(row) = W * res;
        if (maxTrans) *maxTrans = std::max(*maxTrans, res.head<3>().norm());
        if (maxRot) *maxRot = std::max(*maxRot, res.tail<3>().norm());
    }
}
```

The members, after `RelPoseFactorRows` (`:3249-3294`).

```cpp
template <class Scalar_>
void SqrtKeypointVioEstimator<Scalar_>::GetGlobalMapPairs(
    const AbsOrderMap& aom, Eigen::aligned_vector<DriftPair>& vPairs) const {
    vPairs.clear();
    if (mpGsActive || config.vio_global_map_drift_pos_std <= 0 ||
        config.vio_global_map_drift_rot_std_deg <= 0 ||
        config.local_mapper_type != LocalMapperType::VI)
        return;

    std::vector<int64_t> vIds;
    Eigen::aligned_vector<Sophus::SE3d> vPoses;
    GetLocalMapPoses(aom, vIds, vPoses, false);
    vPairs.reserve(vIds.size());
    for (size_t k = 0; k < vIds.size(); ++k) {
        vPairs.push_back(
            {getPoseStateWithLin(vIds[k]).getPose().template cast<double>(),
             vPoses[k]});
    }
}

template <class Scalar_>
void SqrtKeypointVioEstimator<Scalar_>::GlobalMapPoseDriftRows(
    const Eigen::aligned_vector<DriftPair>& vPairs, const Sophus::SE3d& Tmw,
    Eigen::MatrixXd& J, Eigen::VectorXd& r, double* maxTrans,
    double* maxRot) const {
    Eigen::aligned_vector<DriftPair> vNewest;
    if (!vPairs.empty()) vNewest.push_back(vPairs.back());
    poseDriftRows(vNewest, Tmw, driftInformation(config, 1.0), J, r, maxTrans,
                  maxRot);
}

template <class Scalar_>
void SqrtKeypointVioEstimator<Scalar_>::GlobalMapPoseDriftRows2(
    const Eigen::aligned_vector<DriftPair>& vPairs, const Sophus::SE3d& Tmw,
    Eigen::MatrixXd& J, Eigen::VectorXd& r, double* maxTrans,
    double* maxRot) const {
    poseDriftRows(vPairs, Tmw,
                  driftInformation(config, double(std::max<size_t>(
                                               1, vPairs.size()))),
                  J, r, maxTrans, maxRot);
}

template <class Scalar_>
Sophus::SE3d SqrtKeypointVioEstimator<Scalar_>::ToMapFrame(
    const Sophus::SE3d& T) const {
    return mpTmwActive ? mpTmw * T : T;
}

template <class Scalar_>
Eigen::Vector3d SqrtKeypointVioEstimator<Scalar_>::ToMapFrame(
    const Eigen::Vector3d& p) const {
    return mpTmwActive ? Eigen::Vector3d(mpTmw * p) : p;
}

template <class Scalar_>
PoseVelBiasState<double> SqrtKeypointVioEstimator<Scalar_>::ToMapFrame(
    const PoseVelBiasState<double>& s) const {
    if (!mpTmwActive) return s;
    PoseVelBiasState<double> m = s;
    m.T_w_i = mpTmw * s.T_w_i;
    m.vel_w_i = mpTmw.so3() * s.vel_w_i;
    return m;
}
```

Backwards compatibility. `localMapInformation` returns the same matrix bit for bit, and `GetLocalMapPoses` keeps its gate for its existing callers. The rest is new and runs only when the drift is configured.

### Change 5. The block in `SqrtKeypointVioEstimator::optimize`

Five insertions, in the order of the iteration.

At linearisation, after the local map rows and the first iteration's diagnostics (`:1931-1946`).

```cpp
            // The transform to the upper mapper's world is fitted beside the
            // window with no column in common, against the window poses of
            // this linearisation held constant.
            Eigen::aligned_vector<DriftPair> vDriftPairs;
            GetGlobalMapPairs(aom, vDriftPairs);
            Eigen::MatrixXd driftJ;
            Eigen::VectorXd driftR;
            if (config.vio_global_map_drift_all)
                GlobalMapPoseDriftRows2(vDriftPairs, mpTmw, driftJ, driftR);
            else
                GlobalMapPoseDriftRows(vDriftPairs, mpTmw, driftJ, driftR);
            const bool applyDrift = driftJ.rows() > 0;
            if (applyDrift)
                error_total += Scalar(0.5 * driftR.squaredNorm());
```

The step, declared beside `inc` and solved after the window's damping loop, after `if (scaleCol >= 0) ...` (`:2115-2117`).

```cpp
                VecX inc;
                Eigen::Vector4d driftInc = Eigen::Vector4d::Zero();
```

```cpp
                    // The block diagonal system is solved block by block
                    // with the window's damping.
                    if (applyDrift) {
                        Eigen::Matrix4d Hd = driftJ.transpose() * driftJ;
                        const Eigen::Vector4d bd = driftJ.transpose() * driftR;
                        Hd.diagonal() += (Hd.diagonal() * double(lambda))
                                             .cwiseMax(double(min_lambda));
                        driftInc = Hd.ldlt().solve(bd);
                    }
```

The model decrease and the backup, after the local map rows' decrease (`:2138-2141`) and after `backup();` (`:2121`).

```cpp
                    if (applyDrift) {
                        driftInc = -driftInc;
                        const Eigen::VectorXd dr = driftJ * driftInc;
                        l_diff -= Scalar(dr.dot(driftR + 0.5 * dr));
                    }
```

```cpp
                const Sophus::SE3d tmwBackup = mpTmw;
```

The application and the step size, after the gravity and scale increment (`:2169-2172`) and replacing the computation of `step_norminf` (`:2175`).

```cpp
                if (applyDrift) {
                    mpTmw.translation() += driftInc.head<3>();
                    mpTmw.so3() =
                        Sophus::SO3d::rotZ(driftInc[3]) * mpTmw.so3();
                    mpTmwActive = true;
                }

                // compute stepsize
                Scalar step_norminf = inc.array().abs().maxCoeff();
                if (applyDrift)
                    step_norminf = std::max(
                        step_norminf, Scalar(driftInc.cwiseAbs().maxCoeff()));
```

The cost after the step, after the local map rows' cost (`:2230-2238`), and the restore on rejection, after `restore();` (`:2352`).

```cpp
                if (applyDrift) {
                    Eigen::MatrixXd driftJNew;
                    Eigen::VectorXd driftRNew;
                    if (config.vio_global_map_drift_all)
                        GlobalMapPoseDriftRows2(vDriftPairs, mpTmw, driftJNew,
                                                driftRNew);
                    else
                        GlobalMapPoseDriftRows(vDriftPairs, mpTmw, driftJNew,
                                               driftRNew);
                    after_error_total +=
                        Scalar(0.5 * driftRNew.squaredNorm());
                }
```

```cpp
                    restore();
                    mpTmw = tmwBackup;
```

After the loop, beside `if (mpGsActive) RecentreGravityScale();` (`:2363`), the fit is evaluated at the final window poses for the log.

```cpp
        {
            Eigen::aligned_vector<DriftPair> vPairs;
            GetGlobalMapPairs(aom, vPairs);
            Eigen::MatrixXd J;
            Eigen::VectorXd r;
            mpDriftMaxTrans = mpDriftMaxRot = 0;
            if (config.vio_global_map_drift_all)
                GlobalMapPoseDriftRows2(vPairs, mpTmw, J, r, &mpDriftMaxTrans,
                                        &mpDriftMaxRot);
            else
                GlobalMapPoseDriftRows(vPairs, mpTmw, J, r, &mpDriftMaxTrans,
                                       &mpDriftMaxRot);
            mpDriftPairs = int(r.rows() / POSE_SIZE);
            mpDriftCost = 0.5 * r.squaredNorm();
        }
```

`SqrtKeypointVioEstimator::measure` resets the four statistics beside the local map ones (`:667-669`).

```cpp
    mpDriftPairs = 0;
    mpDriftCost = mpDriftMaxTrans = mpDriftMaxRot = 0;
```

Backwards compatibility. With the drift off, `applyDrift` is false in every iteration, so `error_total`, `l_diff`, `step_norminf`, `after_error_total` and the solve are unchanged, and the only added work is an empty pair list.

### Change 6. Corrected outputs, `SqrtKeypointVioEstimator::measure` and `PublishKeyframe`

The state output (`:1009-1014`).

```cpp
    if (this->out_state_queue) {
        typename PoseVelBiasState<double>::Ptr data(
            new PoseVelBiasState<double>(
                ToMapFrame(p.getState().template cast<double>())));

        this->out_state_queue->try_push(data);
    }
```

The visualisation output (`:1023-1033`).

```cpp
        for (const auto& kv : frame_states) {
            data->states.emplace_back(
                ToMapFrame(kv.second.getState().T_w_i.template cast<double>()));
        }

        for (const auto& kv : frame_poses) {
            data->frames.emplace_back(
                ToMapFrame(kv.second.getPose().template cast<double>()));
        }

        get_current_points(data->points, data->point_ids);
        for (Eigen::Vector3d& pt : data->points) pt = ToMapFrame(pt);
```

The pose returned to the controller (`:1054-1055`).

```cpp
    const PoseVelBiasState<double> out =
        ToMapFrame(p.getState().template cast<double>());
    typename PoseVelBiasState<Scalar>::Ptr d(new PoseVelBiasState<Scalar>(
        p.getT_ns(), out.T_w_i.template cast<Scalar>(),
        out.vel_w_i.template cast<Scalar>(), mpBg, mpBa));
```

The keyframe published to the mapper (`:2423-2430`). Note, 2026-11-28. Superseded by `plans/vio_vislam_architecture.md` Change F5, which publishes the window's own pose.

```cpp
    kf->pose = PoseStateWithLin<double>(
        last_state_t_ns,
        ToMapFrame(it_state->second.getState().T_w_i.template cast<double>()));
```

```cpp
    kf->mState = ToMapFrame(it_state->second.getState().template cast<double>());
```

`computeProjections` and the optical flow result are image quantities and stay as they are.

Backwards compatibility. While `mpTmwActive` is false every `ToMapFrame` returns its argument, so the outputs are bit identical. The cast of the returned pose to `double` and back is exact for both instantiations. With the drift on, every consumer of `out_state_queue`, `out_vis_queue`, the return of `ProcessFrame` and `mpKFOutputQueue` receives poses in the mapper's world, which is the purpose of the change.

### Change 7. Logs, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`, `SqrtKeypointVioEstimator::measure`

Two records. The estimator's, registered after `vio_local_map` (`logger.cpp:374-380`).

```cpp
    Register("vio_global_map_drift", "[VIO][global-map-drift]",
             {{"t_ns", "ns"}, {"keyframes", "count"}, {"all", "count"},
              {"p_m_w", "vec3"}, {"yaw_m_w_deg", "f"}, {"cost", "f"},
              {"max_trans_res", "f"}, {"max_rot_res_deg", "f"}});
```

The mapper's, registered after `map_vi_opt` (`:578-583`).

```cpp
    Register("map_scale_settle", "[Local Mapper][scale-settle]",
             {{"t_ns", "ns"}, {"epoch", "count"}, {"step", "f"},
              {"run", "count"}, {"settled", "count"}, {"reason", "count"}});
```

Declarations after `PrintVioLocalMap` (`logger.h:199`) and after `PrintMapViOpt` (`:379`).

```cpp
    void AddVioGlobalMapDrift(int64_t tNs, int keyframes, bool all,
                              const Eigen::Vector3d& pMW, double yawMWDeg,
                              double cost, double maxTransRes,
                              double maxRotResDeg);
    void PrintVioGlobalMapDrift();
```

```cpp
    void AddMapScaleSettle(int64_t tNs, int64_t epoch, double step, int run,
                           bool settled, int reason);
    void PrintMapScaleSettle();
```

Definitions after `Logger::PrintVioLocalMap` (`logger.cpp:892`) and after `Logger::PrintMapViOpt`.

```cpp
void Logger::AddVioGlobalMapDrift(int64_t tNs, int keyframes, bool all,
                                  const Eigen::Vector3d& pMW, double yawMWDeg,
                                  double cost, double maxTransRes,
                                  double maxRotResDeg) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("vio_global_map_drift");
    s.add_int("t_ns", tNs);
    s.add("keyframes", double(keyframes));
    s.add("all", all ? 1.0 : 0.0);
    s.add("p_m_w", Eigen::VectorXd(pMW));
    s.add("yaw_m_w_deg", yawMWDeg);
    s.add("cost", cost);
    s.add("max_trans_res", maxTransRes);
    s.add("max_rot_res_deg", maxRotResDeg);
    s.CommitRow();
}

void Logger::PrintVioGlobalMapDrift() { Emit("vio_global_map_drift"); }
```

```cpp
void Logger::AddMapScaleSettle(int64_t tNs, int64_t epoch, double step,
                               int run, bool settled, int reason) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("map_scale_settle");
    s.add_int("t_ns", tNs);
    s.add("epoch", double(epoch));
    s.add("step", step);
    s.add("run", double(run));
    s.add("settled", settled ? 1.0 : 0.0);
    s.add("reason", double(reason));
    s.CommitRow();
}

void Logger::PrintMapScaleSettle() { Emit("map_scale_settle"); }
```

The estimator's row, after `AddVioLocalMap` in `measure` (`sqrt_keypoint_vio.cpp:987-994`).

```cpp
    mpLogger->AddVioGlobalMapDrift(
        opt_flow_meas->t_ns, mpDriftPairs, config.vio_global_map_drift_all,
        mpTmw.translation(),
        std::atan2(mpTmw.so3().matrix()(1, 0), mpTmw.so3().matrix()(0, 0)) *
            180.0 / M_PI,
        mpDriftCost, mpDriftMaxTrans, mpDriftMaxRot * 180.0 / M_PI);
```

The `reason` column of `map_scale_settle` is $0$ for a counted step, $1$ when the count is reached, $2$ when the period has ended and $3$ when there is no log or the threshold is $0$.

Backwards compatibility. Two new CSV files, the estimator's written every frame with zeros while the drift is off.

### Change 8. The settle rule, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`, `src/vi_estimator/local_mapper_vi.cpp`

Protected members and the method, after `mpMapGsEpoch` (`mapper_base.h:152`).

```cpp
    // Whether the estimator's scale has settled, after which keyframes are
    // culled for redundancy and spaced as configured.
    bool mpScaleSettled = false;
    double mpScaleSettleThresh;
    int mpScaleSettleCount;
    int mpScaleSettleRun = 0;
    int64_t mpSettleEpoch = 0;
    int64_t mpLastKfEpoch = 0;
    // Advances the settle rule over the scale steps of the gravity and scale
    // log up to the epoch of kf.
    void UpdateScaleSettled(const Keyframe& kf);
```

In the constructor (`mapper_base.cpp:21-29`).

```cpp
    mpScaleSettleThresh = config.local_mapper_scale_settle_thresh;
    mpScaleSettleCount = config.local_mapper_scale_settle_count;
```

The method, after `CatchUpGravityScale` (`:244-252`).

```cpp
template <class Scalar_>
void MapperBase<Scalar_>::UpdateScaleSettled(const Keyframe& kf) {
    if (mpScaleSettled) return;
    if (!mpGsLog || mpScaleSettleThresh <= 0) {
        mpScaleSettled = true;
        mpLogger->AddMapScaleSettle(kf.timestamp, kf.mGsEpoch, 0.0, 0, true, 3);
        return;
    }

    // The estimator appends an epoch at every solve of its gravity and scale
    // period, so two keyframes of one nonzero epoch follow its end.
    const bool ended = kf.mGsEpoch > 0 && kf.mGsEpoch == mpLastKfEpoch;
    mpLastKfEpoch = kf.mGsEpoch;
    if (ended) {
        mpScaleSettled = true;
        mpLogger->AddMapScaleSettle(kf.timestamp, kf.mGsEpoch, 0.0,
                                    mpScaleSettleRun, true, 2);
        return;
    }

    for (; mpSettleEpoch < kf.mGsEpoch; ++mpSettleEpoch) {
        const double step = std::log(
            mpGsLog->Between(mpSettleEpoch, mpSettleEpoch + 1).mScale);
        if (step == 0.0) continue;
        mpScaleSettleRun =
            std::abs(step) < mpScaleSettleThresh ? mpScaleSettleRun + 1 : 0;
        const bool settled = mpScaleSettleRun >= mpScaleSettleCount;
        mpLogger->AddMapScaleSettle(kf.timestamp, mpSettleEpoch + 1, step,
                                    mpScaleSettleRun, settled, settled ? 1 : 0);
        if (settled) {
            mpScaleSettled = true;
            mpSettleEpoch = kf.mGsEpoch;
            return;
        }
    }
}
```

The call in `IngestKeyframe`, before `AcceptKeyframe` (`:427`).

```cpp
    UpdateScaleSettled(*kf);
    if (!AcceptKeyframe(*kf)) return;
```

The redundancy loop of `SelectKeyframesToCull` (`:921`) runs only once settled. The capacity rule below it is untouched.

```cpp
    while (mpScaleSettled && keyframesToCull.size() < max_cull) {
```

The spacing of `LocalMapperVI::AcceptKeyframe` (`local_mapper_vi.cpp:49-50`) applies only once settled.

```cpp
    if (latest >= 0 && mpScaleSettled && mpKfMinIntervalS > 0 &&
        double(kf.timestamp - latest) * 1e-9 < mpKfMinIntervalS) {
```

`Between(e, e + 1).mScale` is the ratio of consecutive cumulative scales, which is exactly $1$ when the estimator appended a pure rotation, because `Append` multiplies the previous cumulative scale by $1$ (`include/basalt/utils/imu_types.h:412-418`), so `step == 0.0` identifies those epochs exactly.

Backwards compatibility. With the threshold $0$, or without a log, `mpScaleSettled` is true from the first keyframe, before the first cull, so the redundancy loop and the spacing run exactly as today. The rule lives in `MapperBase`, so with a positive threshold the NFR mapper's redundancy culling waits for the scale too. Its acceptance has no spacing and is unaffected.

### Change 9. Tests and documentation

`DriftPoseTest` in `test/src/test_nfr.cpp`, after `RelPoseGSTest`, checks the Jacobian of Change 2 numerically in the increment of §3.1.

```cpp
TEST(PreIntegrationTestSuite, DriftPoseTest) {
  const Sophus::SE3d T_m_w(Sophus::SO3d::rotZ(0.7),
                           Eigen::Vector3d(120.0, -45.0, 3.0));
  Sophus::SE3d T_w_k = Sophus::se3_expd(Sophus::Vector6d::Random());
  T_w_k.translation() += Eigen::Vector3d(80.0, 60.0, 10.0);
  const Sophus::SE3d T_m_k =
      Sophus::se3_expd(Sophus::Vector6d::Random() / 100) * T_m_w * T_w_k;

  Eigen::Matrix<double, 6, 4> d_res_d_drift;
  basalt::driftPoseError<double>(T_m_w, T_w_k, T_m_k, &d_res_d_drift);

  Eigen::Vector4d x0;
  x0.setZero();
  test_jacobian(
      "d_res_d_drift", d_res_d_drift,
      [&](const Eigen::Vector4d& x) {
        Sophus::SE3d T_m_w_new = T_m_w;
        T_m_w_new.translation() += x.head<3>();
        T_m_w_new.so3() = Sophus::SO3d::rotZ(x[3]) * T_m_w_new.so3();
        return basalt::driftPoseError<double>(T_m_w_new, T_w_k, T_m_k);
      },
      x0);
}
```

The lever arm column of §3.4 Step 3 depends on $\mathbf{q}_k = \mathbf{R}_z(\psi)\,\mathbf{p}_{wk}$, the keyframe's window position, and not on the translation of $\mathbf{T}_{mw}$, so the keyframe is placed 100 m from the window's origin to exercise it. The same check, run standalone in the container on 2026-11-24 with the code of Change 2, gave a largest Jacobian entry of 68.1 and a largest difference from central finite differences of $2.1 \times 10^{-7}$, and $7.5 \times 10^{-8}$ with the keyframe near the origin.

Documentation. `doc/VIO.md` gains a section on the transform to the mapper's world after its local map section, with §3.1, §3.3, §3.4 and §3.6 of this plan in short. `doc/LocalMapper.md` §13 gains the settle rule of §5.2 and §5.3. `context/keyframe_driven_local_mapping.md` and `context/vio_localmapper_correction_loop.md` gain the facts of §3.7, §3.8 and §5, and `context/vio_config_json.md` the five keys.

## 7. Blast radius

| Symbol | Consumers | Effect |
| --- | --- | --- |
| `GetLocalMapPoses` | `LocalMapRows`, `LocalMapRows2`, `LocalMapGaps`, new `GetGlobalMapPairs` | default argument keeps the existing gate |
| `localMapInformation` | `LocalMapRows`, `LocalMapRows2` | same matrix, bit for bit |
| `optimize` | every frame | unchanged unless the drift is configured |
| `out_state_queue` | `Controller::process_pose_queue_loop`, `SlamVisualiser`, offline drivers `vio.cpp`, `vio_sim.cpp`, `mapper_sim_naive.cpp`, `rs_t265_vio.cpp` | corrected poses when the drift is on |
| `out_vis_queue` | `SlamVisualiser` | corrected states, frames and points when on |
| `ProcessFrame` return | `Controller::ProcessFrame` and `gt_eval` | corrected pose when on |
| `mpKFOutputQueue` | `MapperBase::IngestKeyframe` | corrected `pose` and `mState` when on |
| `MapperBase::IngestKeyframe` | both mappers | settle rule advanced per keyframe |
| `MapperBase::SelectKeyframesToCull` | both mappers | redundancy criterion waits for the settle when its threshold is positive |
| `LocalMapperVI::AcceptKeyframe` | visual inertial mapper | spacing waits for the settle |
| `VioConfig` | every JSON and TOML file in `data/` | five new keys |

`mvpLocalMapPoses`, the prior, the delayed store, `RecentreGravityScale`, `FoldGravityScale`, the marginalisation packets and the mapper's optimisation are not touched.

## 8. Validation

Items 1 to 3 ran in the container on 2026-11-24. Items 4 to 6 need the host and remain outstanding.

1. Syntax check of `sqrt_keypoint_vio.cpp` (both instantiations), `mapper_base.cpp`, `local_mapper_vi.cpp`, `local_mapper.cpp`, `nfr_mapper.cpp`, `sqrt_keypoint_vo.cpp`, `vio_estimator.cpp`, `vio_config.cpp`, `logger.cpp` and `controller.cpp` with the recipe of `/ws/skills/cpp-syntax-check-tooling.md`. All passed with no error or warning. The JSON files of `data/` all parse.
2. `driftPoseError` as committed in `ba_utils.h` against central finite differences in the increment of §3.1, with the keyframe 100 m from the window's origin, gave a largest Jacobian entry of 68.1 and a largest difference of $2.1 \times 10^{-7}$. `DriftPoseTest` in `test/src/test_nfr.cpp` is the same check under gtest, to run on the host with `test_nfr`.
3. A linked gtest of the settle rule through `LocalMapperVI::IngestKeyframe`, built with the 2026-11-23 recipe outside the repository, passed 3 of 3. It latches at the third consecutive scale step below the threshold after a larger step reset the count, keeps every keyframe 0.1 s apart before and only those 0.25 s apart after, latches when two keyframes carry the same nonzero epoch, and is settled at once without a log or with the threshold at 0. The earlier `LocalMapperVI` suite, rebuilt against the same sources, passed 4 of 5. `BrokenChainStartsNewChain` fails because it calls `AddKeyframeState` directly, while the break of the inertial chain is now detected in `LocalMapperVI::AcceptKeyframe` through `mpPendingBroken`, a change made to the mapper after that suite was written and unrelated to this plan.
4. On the host, `colcon build --packages-select slam` with `-Werror`, then `test_vio`, `test_nfr` and `test_linearization`.
5. On the host, replays of the latest square and random navigation bags with `data/sitl_config_vo.json`, which enables both features with mode 2. Compare against runs with `vio_global_map_drift_all` false, with both drift standard deviations 0, and with `local_mapper_scale_settle_thresh` 0. Read `gt_eval.csv` after the fold, the jumps of `vio_global_map_drift.csv`, `map_scale_settle.csv` for the settle time, the mapper's cycle time and horizon from `map_cycle_timing.csv` and `map_vi_opt.csv`, and `vio_state.csv`, which must agree across the drift variants up to the shared Levenberg–Marquardt control of §3.6.
6. On the host, a replay of another configuration, whose `vio_state.csv` and `gt_eval.csv` must equal a run of the previous binary.

## 9. Decisions and deliberately not done

1. Four degrees of freedom, not six. Roll and pitch are observable to both estimators through gravity, and the published keyframes' roll and pitch feed the mapper's inertial and roll pitch factors, so the transform never changes them (§3.1). A six degree of freedom transform, as VINS-Fusion's, would hide an attitude disagreement in the outputs.
2. The transform is not a state of the window. Adding it to the order map would put it in the prior at the next marginalisation and couple it to the window's gauge projector. Solving it as a separate block of the same iteration gives the same step without either (§3.6).
3. The window poses are frozen per iteration rather than per evaluation, so that the block's model decrease matches its actual decrease (§3.2).
4. No prior or smoothing on $\mathbf{T}_{mw}$ between frames. It is re-estimated from scratch at every solve, as VINS-Mono's drift is, which keeps the loop through the mapper free of integration (§3.8). Mode 2 already averages.
5. No correction during the gravity and scale period. Corrections in that period are defined in the window's world, and conjugating them by $\mathbf{T}_{mw}$ for the mapper is avoided by holding $\mathbf{T}_{mw} = \mathbf{I}$ until the fold (§3.7).
6. The marginalisation prior and the NFR mapper's packets stay in the window's world, and the drift is restricted to the visual inertial mapper. Carrying the prior into the mapper's world is a later change.
7. The `vio_state` log stays raw, so existing analyses keep their meaning, and the transform is logged beside it.
8. The settle rule counts scale steps only, as asked. Gravity direction steps were small throughout the replay, below 0.12° per epoch (`vio_gravity_scale.csv`, `tilt_step_deg`), and `DelayedMargBlockSettled` (`include/basalt/vi_estimator/delayed_marginalisation.h:248-261`) was not reused, because it would count the exactly zero steps of the held scale as settled.
9. The settle state latches. Releasing it on a later large step would re-densify a map that has already culled its backlog, and the replay shows one later step above the threshold, by 2 percent.

## 10. An independent mapper scale and a time based fold

### 10.1 Motivation

The SITL flight `/ws/logs/slam/2026-11-24_16-49-31` tracked ground truth to about 1 m for 15 s and then lost its scale three times (`context/vio_localmapper_correction_loop.md`, the section of 2026-11-24). The worst loss, in the constant 6 m/s descent, drove the cumulative scale from 2.14 to 0.06 in seven seconds and froze the output at 0.3 m while the vehicle was still 20 m up. Two defects made it possible.

1. The mapper carried the estimator's scale. `MapperBase::CatchUpGravityScale` applied every similarity of the gravity and scale log to the visual inertial mapper (`plans/local_mapper_vislam.md` §2.5), and its visual cost, 42,000 to 66,000, outweighed its inertial cost, 125 to 496, so its own IMU never pulled the map back. Its relative poses therefore repeated the estimator's past scale, and the relative rows of `LocalMapRows2` fed that scale back with the information of a 0.15 m keyframe. In the descent their curvature on the log scale was 2094 against 1084 for the rest of the window, and their gradient pushed the scale down at every frame.
2. The period never folded. The fold test asked the cumulative scale to stay within 0.5 percent over 185 epochs, which ordinary drift never allowed, so the scale stayed free for the whole flight, each step rescaled the trajectory about the world origin, and $\mathbf{T}_{mw}$, held while the period is active, never acted.

This section gives the mapper its own metric world, in the manner of ORB-SLAM3, lets the estimator reach the mapper's scale through the relative rows from the first coarse scale release, and replaces the fold test by a time limit counted from the first delayed install. Every piece of code made redundant by the two changes is removed.

### 10.2 How ORB-SLAM3 initialises and refines scale

ORB-SLAM3 [11] runs tracking and local mapping in separate threads over one atlas map. Tracking estimates the current frame against the map, and local mapping owns the map's states, including its scale, gravity direction, velocities and biases. Local mapping alone estimates the inertial parameters, and tracking simply uses the map as it is. The schedule, read verbatim from `LocalMapping::Run` (`src/LocalMapping.cc`) [12], is as follows.

1. While the map is not inertially initialised, every local mapping cycle calls `InitializeIMU(1e2, 1e10, true)` for a monocular camera, with prior weights on the gyroscope and accelerometer biases. The ORB-SLAM3 paper states that this first initialisation waits for 10 keyframes spanning 2 s in the monocular case [11, §V-A].
2. With the map initialised, `mTinit` accumulates the time between keyframes that moved more than 0.05 m. At `mTinit > 5.0` the initialisation is repeated with weaker priors, `InitializeIMU(1.f, 1e5, true)` (VIBA 1), and at `mTinit > 15.0` with none, `InitializeIMU(0.f, 0.f, true)` (VIBA 2).
3. For a monocular camera, `ScaleRefinement()` runs once in each of the windows $(25, 25.5)$, $(35, 35.5)$, $\dots$, $(75, 75.5)$ s of `mTinit`, while the map holds at most 200 keyframes.

`InitializeIMU` solves the inertial only maximum a posteriori problem of Campos et al. [13]. The keyframe poses are fixed up to one scale $s$, and the unknowns are $s$, the gravity direction $\mathbf{R}_{wg}$, the keyframe velocities and the two biases, with the preintegrated inertial residuals of §2.2.5 of `plans/local_mapper_correction_ingestion.md` as the only measurements. The solution is applied to the whole map by `Map::ApplyScaledRotation` (`src/Map.cc`) [12], read verbatim.

```cpp
void Map::ApplyScaledRotation(const Sophus::SE3f &T, const float s, const bool bScaledVel)
{
    unique_lock<mutex> lock(mMutexMap);

    // Body position (IMU) of first keyframe is fixed to (0,0,0)
    Sophus::SE3f Tyw = T;
    Eigen::Matrix3f Ryw = Tyw.rotationMatrix();
    Eigen::Vector3f tyw = Tyw.translation();

    for(set<KeyFrame*>::iterator sit=mspKeyFrames.begin(); sit!=mspKeyFrames.end(); sit++)
    {
        KeyFrame* pKF = *sit;
        Sophus::SE3f Twc = pKF->GetPoseInverse();
        Twc.translation() *= s;
        Sophus::SE3f Tyc = Tyw*Twc;
        Sophus::SE3f Tcy = Tyc.inverse();
        pKF->SetPose(Tcy);
        Eigen::Vector3f Vw = pKF->GetVelocity();
        if(!bScaledVel)
            pKF->SetVelocity(Ryw*Vw);
        else
            pKF->SetVelocity(Ryw*Vw*s);

    }
    for(set<MapPoint*>::iterator sit=mspMapPoints.begin(); sit!=mspMapPoints.end(); sit++)
    {
        MapPoint* pMP = *sit;
        pMP->SetWorldPos(s * Ryw * pMP->GetWorldPos() + tyw);
        pMP->UpdateNormalAndDepth();
    }
    mnMapChange++;
}
```

A full inertial bundle adjustment follows each initialisation. The internals of `InitializeIMU` and `ScaleRefinement` were not read verbatim, because the fetch of `LocalMapping.cc` was truncated, and are described here from the paper [13] only.

Three points transfer. The map, not the odometry, owns the scale, and no correction flows from the odometry into the map. The scale is estimated with the poses held up to scale, which makes it a small problem solved repeatedly. The map is rescaled as one similarity with its first keyframe fixed.

Two points do not transfer and are deliberately left out. The gravity direction is not re-estimated as a separate unknown, because the visual inertial mapper already holds every keyframe's roll and pitch as variables of its bundle adjustment against a fixed gravity (`plans/local_mapper_vislam.md` §2), which observes the gravity direction once the keyframes carry inertial factors. The schedule of fixed times is replaced by a test on the information the inertial factors hold about the scale, which the estimator's coarse phase already uses (`vio_gs_dm_coarse_scale_var`) and which adapts to the motion actually flown. The tracking side of ORB-SLAM3, which estimates the current frame against the map, has no counterpart, since the estimator keeps its own window and reads the map only through the relative rows.

### 10.3 Notation and identities

The symbols of §2.1 and of §2.2.5 of `plans/local_mapper_correction_ingestion.md` are reused. The mapper's world is $m$, its keyframe $k$ has the state $(\mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_{g,k}, \mathbf{b}_{a,k})$, and a landmark is hosted by keyframe $h$ with a unit bearing $\mathbf{b}$ in the host camera and an inverse distance $\rho$, its homogeneous coordinates in the host camera being $(\mathbf{b}, \rho)$ (`linearizePoint`, `include/basalt/utils/ba_utils.h:181-200`). $s > 0$ is a scale, $\sigma = \ln s$ its logarithm, and $a$ is the oldest keyframe of the map, whose position and yaw the mapper holds (`LocalMapperVI::Optimise`). Two further identities are used.

(I9) Projective invariance. For $\lambda > 0$ the homogeneous vectors $\mathbf{x}$ and $\lambda\mathbf{x}$ project to the same pixel, because every camera model of Basalt projects the direction of the first three coordinates of $\mathbf{T} \mathbf{x}$, and $\mathbf{T}(\lambda\mathbf{x}) = \lambda\,\mathbf{T} \mathbf{x}$ for any $4 \times 4$ matrix.

(I10) A quadratic through three points. If $E(s) = c_0 + c_1 s + c_2 s^2$, then for any $h > 0$ the values $E_0 = E(1)$, $E_+ = E(1 + h)$ and $E_- = E(1 - h)$ give

$$E'(1) = \frac{E_+ - E_-}{2h},$$

$$E''(1) = \frac{E_+ - 2E_0 + E_-}{h^2},$$

exactly. Proof. Expanding, $E_\pm = E(1) \pm h\,E'(1) + \frac{h^2}{2} E''(1)$ with no higher term, since $E$ is quadratic. The difference of the two gives the first formula, and their sum less $2E_0$ gives the second.

### 10.4 The relative rows need no carry from an independent mapper

The relative rows compare $\hat{\mathbf{T}}_{ij} = \hat{\mathbf{T}}_i^{-1} \hat{\mathbf{T}}_j$ of the mapper with $\mathbf{T}_j^{-1} \mathbf{T}_i$ of the window (§3.2 of `plans/local_mapper_correction_ingestion.md`). Let the mapper's world differ from any other world by a similarity, $\hat{\mathbf{T}}_k \to (\mathbf{Q}\hat{\mathbf{R}}_k, \lambda\mathbf{Q}\hat{\mathbf{p}}_k + \mathbf{t})$ for every $k$. The measurement becomes, in two steps.

Step 1. The relative rotation is $(\mathbf{Q}\hat{\mathbf{R}}_i)^\top \mathbf{Q}\hat{\mathbf{R}}_j = \hat{\mathbf{R}}_i^\top \hat{\mathbf{R}}_j$, unchanged.

Step 2. The relative translation is $(\mathbf{Q}\hat{\mathbf{R}}_i)^\top (\lambda\mathbf{Q}\hat{\mathbf{p}}_j + \mathbf{t} - \lambda\mathbf{Q}\hat{\mathbf{p}}_i - \mathbf{t}) = \lambda\,\hat{\mathbf{R}}_i^\top (\hat{\mathbf{p}}_j - \hat{\mathbf{p}}_i)$, scaled by $\lambda$ and otherwise unchanged.

A rotation or translation between the worlds therefore never reaches the rows, and only a scale does. The carry `GravityScaleCorrectionLog::Between(epoch, latest)` of `GetLocalMapPoses` exists to put the mapper's poses into the estimator's latest world, which is right for a mapper that follows the log, as the NFR mapper does, because its relative translations are expressed in the scale of the epoch it caught up to. A mapper with its own metric world must not be carried. Its relative translations are metric, and the row's residual $\mathbf{r}_t = s\,\hat{\mathbf{R}}_{ij} \mathbf{R}_j^\top (\mathbf{p}_i - \mathbf{p}_j) + \hat{\mathbf{t}}_{ij}$ (§3.2 of that plan) already multiplies the window's translation by the block's scale $s$, the factor from the window's world to the metric one. The rows then pull $s$ towards the mapper's metric scale, which is what this section asks for. The roll and pitch of the two worlds may differ, since each estimates gravity on its own, and Steps 1 and 2 show that this does not matter either.

### 10.5 Keyframe seeding by inertial prediction

A mapper that keeps its own world cannot place a new keyframe at the estimator's pose, since the estimator's world differs from it by a similarity that changes at every solve of the period. The new keyframe is instead predicted from the newest keyframe the map holds, $l$, with the interval of samples that joins them, as ORB-SLAM3's tracking predicts with the map's inertial state.

The interval is preintegrated at $l$'s current biases by `LocalMapperVI::Integrate`, giving $\Delta\mathbf{R}$, $\Delta\mathbf{v}$, $\Delta\mathbf{p}$ over $\Delta t$ (§2.2.5 Step 1 of the ingestion plan). Solving the three definitions of Step 1 for the state of $k$ gives the prediction `IntegratedImuMeasurement::predictState` implements (`thirdparty/basalt-headers/include/basalt/imu/preintegration.h:193-204`),

$$\mathbf{R}_k = \mathbf{R}_l \Delta\mathbf{R},$$

$$\mathbf{v}_k = \mathbf{v}_l + \mathbf{g}\Delta t + \mathbf{R}_l \Delta\mathbf{v},$$

$$\mathbf{p}_k = \mathbf{p}_l + \mathbf{v}_l \Delta t + \frac{1}{2}\mathbf{g}\Delta t^2 + \mathbf{R}_l \Delta\mathbf{p},$$

with the biases of $l$. The prediction is expressed entirely in the map's world, since $\mathbf{R}_l$, $\mathbf{p}_l$ and $\mathbf{v}_l$ are the map's, and its inertial residual is zero at the prediction by construction, so the new keyframe enters at the minimum of its own inertial factor. When no interval can be formed, because the inertial chain is broken, the keyframe is placed by the estimator's motion since $l$ instead, $\mathbf{T}_k = \mathbf{T}_l (\mathbf{T}^{w}_l)^{-1} \mathbf{T}^{w}_k$, with $\mathbf{T}^{w}$ the estimator's poses of the two keyframes and the velocity rotated by $\mathbf{R}_l (\mathbf{R}^{w}_l)^\top$. That relative motion is in the estimator's scale, which differs from the map's by at most one interval's worth of drift, and the next bundle adjustment removes it. The first keyframe takes the estimator's pose, which fixes the map's origin and its initial gravity alignment.

### 10.6 The map's scale in closed form

The scale step is the inertial only problem of [13] restricted to the one direction the visual terms cannot see, solved in closed form at every mapper cycle.

#### 10.6.1 The scale path

Let $\mathbf{t}_{ic}$ be the translation of the camera to IMU extrinsic `calib.T_i_c[0]`, so that the centre of keyframe $k$'s camera is $\mathbf{c}_k = \mathbf{p}_k + \mathbf{R}_k \mathbf{t}_{ic}$. For $s > 0$ define the path through the map's state that scales every camera centre about that of the oldest keyframe $a$,

$$\mathbf{c}_k(s) = \mathbf{c}_a + s\,(\mathbf{c}_k - \mathbf{c}_a),$$

$$\mathbf{p}_k(s) = \mathbf{c}_k(s) - \mathbf{R}_k \mathbf{t}_{ic},$$

$$\mathbf{v}_k(s) = s\,\mathbf{v}_k,$$

$$\rho(s) = \frac{\rho}{s},$$

with every rotation and bias unchanged. At $k = a$ the first equation gives $\mathbf{c}_a(s) = \mathbf{c}_a$ and hence $\mathbf{p}_a(s) = \mathbf{p}_a$.

#### 10.6.2 The visual cost is constant along the path

Step 1. A landmark of host $h$ observed in keyframe $t$ projects $\mathbf{T}_{t,h} (\mathbf{b}, \rho)$, where $\mathbf{T}_{t,h}$ is the pose of host camera $h$ in target camera $t$. The camera poses are $(\mathbf{R}_k \mathbf{R}_{ic}, \mathbf{c}_k)$, with $\mathbf{R}_{ic}$ the extrinsic rotation, so $\mathbf{T}_{t,h} = (\mathbf{R}, \mathbf{t})$ with $\mathbf{R} = (\mathbf{R}_t \mathbf{R}_{ic})^\top \mathbf{R}_h \mathbf{R}_{ic}$ and $\mathbf{t} = (\mathbf{R}_t \mathbf{R}_{ic})^\top (\mathbf{c}_h - \mathbf{c}_t)$.

Step 2. Along the path the rotations are unchanged and, by the first equation of §10.6.1, $\mathbf{c}_h(s) - \mathbf{c}_t(s) = s\,(\mathbf{c}_h - \mathbf{c}_t)$, so $\mathbf{T}_{t,h}(s) = (\mathbf{R}, s\,\mathbf{t})$.

Step 3. The first three coordinates of the transformed point are $\mathbf{R} \mathbf{b} + s\,\mathbf{t}\,\rho(s) = \mathbf{R} \mathbf{b} + s\,\mathbf{t}\,\frac{\rho}{s} = \mathbf{R} \mathbf{b} + \mathbf{t}\,\rho$, the same as at $s = 1$, and the fourth is $\rho(s) = \frac{\rho}{s}$, a positive multiple of $\rho$. By (I9) only the first three coordinates' direction is projected, so every pixel, and with it the visual cost, is exactly unchanged.

With a single camera this holds for any extrinsic. With two cameras the second camera's centre does not lie on the path of the first, the stereo baseline fixes the scale visually, and the path is no longer free of visual cost. The step is therefore applied only with a single camera, and a stereo map is treated as having its scale from the start.

#### 10.6.3 The inertial cost is quadratic along the path

Step 1. The rotation residual and the bias random walk residuals depend only on rotations and biases, so they are constant along the path.

Step 2. By the second equation of §10.6.1, for the interval from $i$ to $j$,

$$\mathbf{p}_j(s) - \mathbf{p}_i(s) = s\,(\mathbf{c}_j - \mathbf{c}_i) - (\mathbf{R}_j - \mathbf{R}_i)\,\mathbf{t}_{ic},$$

which is affine in $s$, and $\mathbf{v}(s) = s\,\mathbf{v}$ is linear. The translation and velocity residuals of §2.2.5 Step 3 of the ingestion plan,

$$\mathbf{e}_p = \mathbf{R}_i^\top \Big(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t - \frac{1}{2}\mathbf{g}\Delta t^2\Big) - \Delta\mathbf{p}(\mathbf{b}),$$

$$\mathbf{e}_v = \mathbf{R}_i^\top (\mathbf{v}_j - \mathbf{v}_i - \mathbf{g}\Delta t) - \Delta\mathbf{v}(\mathbf{b}),$$

are affine in $\mathbf{p}$ and $\mathbf{v}$ with $\mathbf{R}_i$ and the bias corrected increments constant along the path, so they are affine in $s$.

Step 3. Each whitened residual is affine in $s$, $\mathbf{r}(s) = \mathbf{r}_0 + s\,\mathbf{r}_1$, so its cost $\frac{1}{2}|\mathbf{r}_0 + s\,\mathbf{r}_1|^2$ is a quadratic in $s$, and so is the sum,

$$E(s) = c_0 + c_1 s + c_2 s^2,$$

with $c_2 = \frac{1}{2}\sum |\mathbf{r}_1|^2 \geq 0$. `ScBundleAdjustmentBase::computeImuError` evaluates $E$ on a copy of the map's states moved to the point $s$ of the path. Its own `scale` argument multiplies $\mathbf{p}_j - \mathbf{p}_i$ rather than $\mathbf{c}_j - \mathbf{c}_i$ (`preintegration.h:300-335`), which is the path of a zero extrinsic, so it is not used.

#### 10.6.4 The optimal scale and its variance

Step 1. By (I10) three evaluations give the slope $g = E'(1)$ and the curvature $H = E''(1) = 2c_2$ exactly, for any $h$. The code uses $h = 0.1$.

Step 2. The minimum of the quadratic is where $E'(s) = g + H(s - 1) = 0$,

$$s^\ast = 1 - \frac{g}{H},$$

defined when $H > 0$.

Step 3. In the log scale, $s = s^\ast e^{\delta\sigma}$ gives $s - s^\ast \approx s^\ast \delta\sigma$, so near the minimum $E \approx E(s^\ast) + \frac{1}{2} H s^{\ast 2} \delta\sigma^2$. The information on $\sigma$ is $H s^{\ast 2}$, and since $E$ is half a sum of squared whitened residuals, §2.2.1 of the ingestion plan reads its inverse as the variance of the log scale,

$$\text{Var}(\sigma) = \frac{1}{H s^{\ast 2}}.$$

Step 4. The step is applied only when $s^\ast > 0$ and $\text{Var}(\sigma) \leq$ `vio_gs_dm_coarse_scale_var`, the bound under which the estimator's coarse job frees its own scale (`include/basalt/vi_estimator/delayed_marginalisation.h:774-789`). The variance of Step 3 holds the velocities and biases fixed, so it is a conditional variance and smaller than the marginal one the coarse job uses. The bundle adjustment that follows re-estimates the velocities, and the next cycle repeats the step from its result, so the two together descend the full problem by alternation.

Step 5. The step never raises the map's cost. By §10.6.2 the visual cost is unchanged, by §10.6.3 Step 1 the rotation and bias terms are unchanged, and by Step 2 the translation and velocity terms fall by $E(1) - E(s^\ast) = \frac{g^2}{2H} \geq 0$.

#### 10.6.5 Gauge

The path leaves $\mathbf{p}_a$, by the last line of §10.6.1, and every rotation fixed, so it moves none of the four coordinates the mapper holds, the position and yaw of $a$. Scaling about the oldest keyframe rather than the world origin also keeps the map's absolute positions continuous, which $\mathbf{T}_{mw}$ of §3 relies on, and is the counterpart of ORB-SLAM3 holding its first keyframe at the origin.

#### 10.6.6 When the map's poses are sent

The map's poses are sent to the estimator only once one step has passed the test of §10.6.4 Step 4, so the estimator never pulls towards a scale the map has not determined. In a constant velocity motion $\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t$ and $\mathbf{v}_j - \mathbf{v}_i$ vanish, $\mathbf{r}_1 = \mathbf{0}$, $H = 0$, and no step is applied, which is the correct reading of the descent of §10.1, where the old loop instead lent the estimator the information of 0.15 m keyframes.

### 10.7 The gate of the relative rows

The rows open, `mpLocalMapOpen`, at the first coarse install whose job freed the scale (`DelayedMargJob::mCoarseScaleFree`), rather than at the first delayed install. This is the estimator's counterpart of ORB-SLAM3's first `InitializeIMU`. The estimator has a metric estimate, and the mapper, which sends poses only once its own scale has passed the same test, has one too.

During the coarse phase the window holds the gravity and scale block (`gsHoldBlock`, `sqrt_keypoint_vio.cpp:2067-2079`), so the scale column of the rows is masked and the rows act on the positions only, pulling the window's relative translations towards the map's metric ones. The coarse job rescales the window at each install by its own estimate. The two agree when both are metric. When they disagree, the coarse install sets the scale and the rows pull the shape between installs, which bounds the disagreement by one install interval of three frames. From the first delayed install the block is free and the rows act on the scale column as before.

### 10.8 A fold after a fixed time from the first delayed install

The fold test of `UpdateDelayedMarg` is removed, and the period folds once `vio_gs_duration_s` seconds have passed since the first delayed install, the first moment a delayed prior exists. The clock previously started at the first moving frame, which made the delayed time a residue of the variable coarse duration, 6 to 15 s after take off in the runs of §5.1 and §10.1.

The log scale's largest later change, $\max_{t' \geq T} |\ln s(t') - \ln s(T)|$, at $T$ seconds after the first delayed install, measured from `vio_gravity_scale.csv` up to the end of each period's log, was as follows.

| Run | Log after install | $T = 0$ | $T = 2$ | $T = 5$ | $T = 10$ |
|---|---|---|---|---|---|
| `2026-11-24_15-26-11` | 10.4 s | 0.013 | 0.002 | 0.002 | 0.001 |
| `2026-11-24_16-32-55` | 72.9 s | 0.017 | 0.020 | 0.020 | 0.020 |
| `2026-11-24_16-40-57` | 26.7 s | 0.001 | 0.001 | 0.001 | 0.001 |
| `2026-11-24_16-28-42` | 39.7 s | 1.567 | 1.567 | 1.567 | 1.564 |
| `2026-11-24_16-49-31` | 78.1 s | 3.804 | 3.797 | 3.784 | 3.568 |

In the three runs whose period behaved, the scale moved by at most 2 percent after the second second, and in the two that failed, the large later moves are the events of §10.1 and of `context/stationary_detection.md`, which a fold would have prevented. `data/sitl_config_vo.json` therefore sets `vio_gs_duration_s` to 5 s, two and a half times the settling time of the healthy runs. After the fold the relative rows keep pulling the window's relative translations, and through them its scale, towards the map's, and $\mathbf{T}_{mw}$ starts.

### 10.9 Changes

#### Change 10. The mapper's own world, `include/basalt/vi_estimator/local_mapper_vi.h`, `src/vi_estimator/local_mapper_vi.cpp`

The override of `ApplyGravityScaleCorrection` is removed from the header and the source, so `MapperBase::CatchUpGravityScale` reaches the base's empty default and the visual inertial mapper ignores the log. The header loses

```cpp
    void ApplyGravityScaleCorrection(
        const GravityScaleCorrectionLog::Entry& correction) override;
```

and gains, beside `OptimiseMap`,

```cpp
    bool PublishesPoses() const override;
```

and among the private members, after `double mpLambdaInitial, mpLambdaMin, mpLambdaMax;`,

```cpp
    // Largest variance of the log scale at which the map's scale step is
    // applied, whether one has been, and the estimator's pose of the newest
    // keyframe the map holds.
    double mpScaleVarMax;
    bool mpScaleInitialised = false;
    Sophus::SE3d mpLatestVioPose;

    AbsOrderMap StateOrder() const;
    // Scales the map about its oldest keyframe by the factor that minimises
    // its inertial cost, when the inertial factors determine it.
    void RescaleMap();
```

The constructor reads the bound after `mpReintegrateBgThresh`, and treats a stereo map as having its scale from the start, by §10.6.2.

```cpp
    mpScaleVarMax = config.vio_gs_dm_coarse_scale_var;
    mpScaleInitialised = calib.T_i_c.size() > 1;
```

`LocalMapperVI::AddKeyframeState` becomes, with `carry` unused because the mapper no longer follows the estimator's corrections.

```cpp
void LocalMapperVI::AddKeyframeState(
    const Keyframe& kf, const GravityScaleCorrectionLog::Entry* /*carry*/) {
    const int64_t t_ns = kf.timestamp;
    const int64_t latest =
        frame_states.empty() ? -1 : frame_states.rbegin()->first;

    // The map keeps its own world. The first keyframe takes the estimator's
    // pose and a later one the estimator's motion since the newest keyframe
    // held, until the inertial prediction below replaces it.
    Sophus::SE3d T_w_i = kf.pose.getPose();
    Vec3 vel_w_i = kf.mState.vel_w_i;
    if (latest >= 0) {
        const Sophus::SE3d T_l = frame_states.at(latest).getState().T_w_i;
        T_w_i = T_l * mpLatestVioPose.inverse() * kf.pose.getPose();
        vel_w_i = T_l.so3() * mpLatestVioPose.so3().inverse() * vel_w_i;
    }
    mpLatestVioPose = kf.pose.getPose();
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

    PoseVelBiasState<double> next = frame_states.at(latest).getState();
    mImuMeas.at(latest).predictState(frame_states.at(latest).getState(), mpG,
                                     next);
    next.t_ns = t_ns;
    frame_states[t_ns] = PoseVelBiasStateWithLin<double>(
        t_ns, next.T_w_i, next.vel_w_i, next.bias_gyro, next.bias_accel,
        false);
}
```

The order map of `Optimise` moves into `StateOrder`, which `Optimise` and `RescaleMap` share. In `Optimise` the lines

```cpp
    AbsOrderMap aom;
    for (const auto& kv : frame_states) {
        aom.abs_order_map[kv.first] =
            std::make_pair(int(aom.total_size), POSE_VEL_BIAS_SIZE);
        aom.total_size += POSE_VEL_BIAS_SIZE;
        aom.items++;
    }
```

become

```cpp
    const AbsOrderMap aom = StateOrder();
```

and the new members replace the removed `ApplyGravityScaleCorrection` at the end of the file.

```cpp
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

// Scaling every camera centre about the oldest keyframe's, every velocity by
// s and every inverse distance by 1/s leaves the visual cost of a single
// camera unchanged and makes the inertial cost a quadratic in s, whose
// minimum three evaluations give exactly.
void LocalMapperVI::RescaleMap() {
    if (mImuMeas.empty() || calib.T_i_c.size() != 1) return;
    const AbsOrderMap aom = StateOrder();
    const Vec3 t_i_c = calib.T_i_c[0].translation();
    const Vec3 c_a = frame_states.begin()->second.getState().T_w_i * t_i_c;
    auto scaled = [&](double s) {
        Eigen::aligned_map<int64_t, PoseVelBiasStateWithLin<double>> states;
        for (const auto& [t_ns, state] : frame_states) {
            PoseVelBiasState<double> x = state.getState();
            const Vec3 c = x.T_w_i * t_i_c;
            x.T_w_i.translation() =
                c_a + s * (c - c_a) - x.T_w_i.so3() * t_i_c;
            x.vel_w_i *= s;
            states[t_ns] = PoseVelBiasStateWithLin<double>(
                t_ns, x.T_w_i, x.vel_w_i, x.bias_gyro, x.bias_accel, false);
        }
        return states;
    };
    auto imuCost = [&](double s) {
        double imu = 0, bg = 0, ba = 0;
        ScBundleAdjustmentBase<double>::computeImuError(
            aom, imu, bg, ba, scaled(s), mImuMeas,
            mpGyroBiasSqrtWeight.array().square(),
            mpAccelBiasSqrtWeight.array().square(), mpG);
        return imu;
    };
    constexpr double h = 0.1;
    const double e0 = imuCost(1.0);
    const double ePlus = imuCost(1.0 + h);
    const double eMinus = imuCost(1.0 - h);
    const double grad = (ePlus - eMinus) / (2 * h);
    const double curv = (ePlus - 2 * e0 + eMinus) / (h * h);
    const double s = curv > 0 ? 1 - grad / curv : 0;
    const double var = s > 0 ? 1 / (curv * s * s) : 0;
    const bool apply = s > 0 && var <= mpScaleVarMax;
    mpLogger->AddMapViScale(LatestKeyframeTNs(), s, var, apply,
                            mpScaleInitialised || apply);
    if (!apply) return;

    mpScaleInitialised = true;
    frame_states = scaled(s);
    for (const auto& kv : lmdb.getLandmarks()) {
        lmdb.getLandmark(kv.first).inv_dist /= s;
    }
}

bool LocalMapperVI::PublishesPoses() const { return mpScaleInitialised; }
```

`OptimiseMap` starts with the step.

```cpp
    RescaleMap();
    const int reintegrated = ReintegrateStale();
```

Backwards compatibility. Only the visual inertial mapper changes. Its seeding, its scale step and its silence until the scale is known are the intended behaviour, and the NFR mapper is untouched.

#### Change 11. The publication hook, `include/basalt/vi_estimator/mapper_base.h`, `src/vi_estimator/mapper_base.cpp`

A hook beside `ApplyGravityScaleCorrection` (`mapper_base.h:89-90`), with a default that keeps every other mapper as it is.

```cpp
    // Whether the map's poses are ready to be sent to the estimator.
    virtual bool PublishesPoses() const { return true; }
```

The callback in `MapLocally` (`mapper_base.cpp:436-438`) asks it.

```cpp
        if (mpVioPoseUpdateCallback && PublishesPoses()) {
            mpVioPoseUpdateCallback(KeyframePoses(), mpMapGsEpoch);
        }
```

Backwards compatibility. The NFR mapper returns the default true and publishes as before.

#### Change 12. No carry for the visual inertial mapper, and the earlier gate, `src/vi_estimator/sqrt_keypoint_vio.cpp`

In `GetLocalMapPoses` (`:3177-3181`) the carry applies only to the NFR mapper, by §10.4.

```cpp
    // The NFR mapper follows the estimator's corrections, so its poses are
    // carried to the latest epoch. The visual inertial mapper keeps its own
    // metric world, which the relative rows compare through the scale.
    const bool carry = this->mGsCorrectionLog &&
                       config.local_mapper_type == LocalMapperType::NFR;
    for (const auto& [id, entry] : mvpLocalMapPoses) {
        if (aom.abs_order_map.count(id) == 0) continue;
        const auto& [T, epoch] = entry;
        vIds.push_back(id);
        vPoses.push_back(
            carry ? this->mGsCorrectionLog->Between(epoch, latest).Apply(T)
                  : T);
    }
```

In the install lambda of `UpdateDelayedMarg` (`:2990-2996`) the first coarse install that freed the scale opens the rows, by §10.7.

```cpp
            if (InstallCoarseJob(*job)) {
                catchup = InstallDelayedJob(*job);
                installed = 1;
                mpGsSwapEvent = 5;
                if (job->mCoarseScaleFree) mpLocalMapOpen = true;
            }
```

Backwards compatibility. Configurations without the gravity and scale period never reach the coarse install. The NFR mapper's carry is unchanged.

#### Change 13. The time based fold, `include/basalt/vi_estimator/sqrt_keypoint_vio.h`, `src/vi_estimator/sqrt_keypoint_vio.cpp`, `include/basalt/utils/vio_config.h`

The header replaces the fold test's members (`sqrt_keypoint_vio.h:390-393`)

```cpp
    // Epochs of the last vio_gs_dm_fold_settle_count + 1 marginalisations of
    // the delayed phase, and whether they satisfy the fold test.
    std::deque<int64_t> mvpGsFoldEpochs;
    bool mpGsFoldSettled = false;
```

by the start of the delayed phase.

```cpp
    // Time of the first delayed install, from which vio_gs_duration_s counts.
    int64_t mpGsDelayedStartNs = -1;
```

The delayed branch of the install lambda records it.

```cpp
        } else {
            catchup = InstallDelayedJob(*job);
            maxPosInc = job->mMaxPosInc;
            installed = 1;
            mpGsSwapEvent = 6;
            mpLocalMapOpen = true;
            if (mpGsDelayedStartNs < 0) mpGsDelayedStartNs = last_state_t_ns;
        }
```

The fold in `marginalize` (`:1735-1739`) counts from it.

```cpp
        const bool elapsed =
            mpGsDelayedStartNs >= 0 &&
            last_state_t_ns - mpGsDelayedStartNs >=
                int64_t(config.vio_gs_duration_s * 1e9);
        if (elapsed) FoldGravityScale();
```

The fold test block of `UpdateDelayedMarg` (`:3074-3089`), from `// Fold test over the last marginalisations of the delayed phase.` to its closing brace, is deleted, and the call of `AddVioDelayedMarg` loses its last argument, ending in `int(mpDmMotionIndex));`. `mpGsStartNs` stays, as the one shot guard of the motion index (`:547-550`).

The comment of `vio_gs_duration_s` (`vio_config.h:150-153`) states the new reference.

```cpp
    // Optimise gravity direction and metric scale until vio_gs_duration_s
    // seconds after the first delayed install, then fold them into the
    // state. Requires
    // vio_linearization_type ABS_QR and vio_sqrt_marg.
```

Backwards compatibility. The fold's clock now starts later, at the first delayed install instead of the first moving frame, which is the intended change and affects only configurations with `vio_gs_enable` true, of which `data/sitl_config_vo.json` is the only one. A period whose delayed phase never starts never folds, as a period never folded before its time.

#### Change 14. Removal of the fold test, `include/basalt/utils/vio_config.h`, `src/utils/vio_config.cpp`, `data/*.json`, `data/iccv21/basalt_batch_config.toml`, `include/basalt/vi_estimator/delayed_marginalisation.h`, `test/src/test_vio.cpp`, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`, `scripts/analysis/analysis.py`

Every line below is deleted with nothing in its place.

1. `vio_config.h:192-197`, the comment and the three members `vio_gs_dm_fold_settle_scale`, `vio_gs_dm_fold_settle_tilt_deg` and `vio_gs_dm_fold_settle_count`.
2. `vio_config.cpp:124-126`, their defaults, and `:310-312`, their `CEREAL_NVP` lines.
3. The three `config.vio_gs_dm_fold_settle_*` lines of each of the seven JSON files (lines 72 to 74) and of the TOML file (lines 80 to 82).
4. `delayed_marginalisation.h:246-261`, the comment and the function `DelayedMargBlockSettled`, whose only caller was the fold test.
5. `test_vio.cpp:1014-1039`, the comment and `TEST(VioTestSuite, DelayedMargBlockSettledTest)`.
6. The column `{"fold_settled", "count"}` of `vio_delayed_marg` (`logger.cpp:409`), whose line becomes `{"motion_index", "count"}});`, the parameter `int foldSettled` of `Logger::AddVioDelayedMarg` in `logger.h:217` and `logger.cpp:956`, whose parameter lists end in `int motionIndex);` and `int motionIndex) {`, and its line `s.add("fold_settled", double(foldSettled));` (`logger.cpp:987`).
7. `analysis.py:1502`, the series `"fold test satisfied"`, whose column no longer exists.

Backwards compatibility. A configuration file that still carries the three keys is accepted, since extra keys are inert (`context/vio_config_json.md`). Logs written before the change keep their `fold_settled` column, which nothing reads after item 7.

#### Change 15. The mapper's scale log, `include/basalt/utils/logger.h`, `src/utils/logger.cpp`

Registered after `map_scale_settle`.

```cpp
    Register("map_vi_scale", "[Local Mapper][vi-scale]",
             {{"t_ns", "ns"}, {"scale", "f"}, {"log_scale_var", "f"},
              {"applied", "count"}, {"initialised", "count"}});
```

Declared after `PrintMapScaleSettle`.

```cpp
    void AddMapViScale(int64_t tNs, double scale, double logScaleVar,
                       bool applied, bool initialised);
    void PrintMapViScale();
```

Defined after `Logger::PrintMapScaleSettle`.

```cpp
void Logger::AddMapViScale(int64_t tNs, double scale, double logScaleVar,
                           bool applied, bool initialised) {
    if (!mpEnabled) return;
    AggregateStats& s = mpAggregates.at("map_vi_scale");
    s.add_int("t_ns", tNs);
    s.add("scale", scale);
    s.add("log_scale_var", logScaleVar);
    s.add("applied", applied ? 1.0 : 0.0);
    s.add("initialised", initialised ? 1.0 : 0.0);
    s.CommitRow();
}

void Logger::PrintMapViScale() { Emit("map_vi_scale"); }
```

Backwards compatibility. A new CSV file only.

#### Change 16. Configuration and documentation

`data/sitl_config_vo.json` sets `"config.vio_gs_duration_s": 5.0` by §10.8. No other configuration enables the period.

The decision of `plans/local_mapper_vislam.md` §2.5, that the visual inertial mapper always applies the estimator's corrections, is corrected in place with a note naming this section, and the gate of §3.7 item 3 of this plan keeps holding $\mathbf{T}_{mw}$ during the period for its remaining reason, that the window's world changes by a similarity at every solve of the period, which a translation and yaw cannot follow. `doc/LocalMapper.md` §13 records the mapper's own world, the seeding and the scale step, `doc/VIO.md` §3.2.9 the carry restricted to the NFR mapper and the earlier gate, and §3.3 the fold clock. `context/keyframe_driven_local_mapping.md` and `context/vio_config_json.md` gain the facts of §10.4 to §10.8 and the removed keys.

### 10.10 Blast radius

| Symbol | Consumers | Effect |
|---|---|---|
| `LocalMapperVI::AddKeyframeState` | `MapperBase::IngestKeyframe` | seeds from the map's own state, ignores `carry` |
| `LocalMapperVI::ApplyGravityScaleCorrection` | `MapperBase::CatchUpGravityScale` | removed, the base default does nothing |
| `MapperBase::PublishesPoses` | `MapperBase::MapLocally` | true except for a visual inertial map whose scale is not yet determined |
| `GetLocalMapPoses` carry | `LocalMapRows`, `LocalMapRows2`, `LocalMapGaps`, `GetGlobalMapPairs` | uncarried poses for the visual inertial mapper |
| `mpLocalMapOpen` | `GetLocalMapPoses` | opens at the first coarse scale release |
| fold rule | `marginalize` | time from the first delayed install, fold test removed |
| `vio_gs_dm_fold_settle_*` | `vio_config`, eight configuration sources | removed |
| `DelayedMargBlockSettled` | fold test, its unit test | removed with both |
| `Logger::AddVioDelayedMarg` | `UpdateDelayedMarg` | one argument and one column fewer |

### 10.11 Validation

Items 1 to 3 ran in the container on 2026-11-24. Items 4 and 5 need the host and remain outstanding.

1. The syntax check of `local_mapper_vi.cpp`, `mapper_base.cpp`, `local_mapper.cpp`, `nfr_mapper.cpp`, `sqrt_keypoint_vio.cpp` (both instantiations), `sqrt_keypoint_vo.cpp`, `vio_config.cpp`, `logger.cpp`, `controller.cpp`, `test/src/test_vio.cpp` and `test/src/test_nfr.cpp` passed with no error or warning, and every JSON file of `data/` parses.
2. A linked test of `LocalMapperVI`, built with the 2026-11-23 recipe outside the repository on the synthetic flight of that harness with one camera offset by $(0.5, 0, 0.1)$ m, as on the SITL vehicle, passed 3 of 3. Keyframes handed to the mapper 5 m off and at twice the true velocity were placed by the inertial prediction within $10^{-9}$ of the truth. A map moved along the scale path by 1.3, with landmark depths perturbed by up to 20 percent so that the visual cost was 482,776, kept that visual cost to all printed digits when scaled and after `RescaleMap`, and one `RescaleMap` returned its positions from 13.5 m of error to $6.8 \times 10^{-14}$ m. A constant velocity descent at 6 m/s left the map untouched and `PublishesPoses` false.
3. The earlier `LocalMapperVI` suite, rebuilt against the same sources, passed 4 of 5, with `RecoversScaleAndTiltFromInertia` now at a relative position error of 0.19 mm and a tilt of 0.00035° against 0.8 mm and 0.0015° before. `BrokenChainStartsNewChain` fails as it did before this change, because it calls `AddKeyframeState` directly while the break is detected in `AcceptKeyframe`. The settle tests passed 3 of 3. The SITL calibration `data/sitl_calib.json` has one camera, so the scale step runs in flight.
4. On the host, `colcon build --packages-select slam` with `-Werror`, then `test_vio` without `DelayedMargBlockSettledTest`, and `test_nfr`.
5. On the host, replays of the latest SITL missions. `map_vi_scale.csv` must show the first applied step within a few seconds of take off, `vio_local_map.csv` `keyframes` nonzero from the first coarse release, `vio_gravity_scale.csv` ending 5 s after the first install with a `swap_event` of 4, `vio_global_map_drift.csv` nonzero after it, and through the descent `hess_local_map` must stay below `hess_rest` whenever `applied` is 0.

### 10.12 Decisions and deliberately not done

1. The gravity direction is not re-estimated in the scale step, because the map's bundle adjustment already estimates every keyframe's roll and pitch against a fixed gravity.
2. The step holds velocities and biases fixed and alternates with the bundle adjustment, rather than solving the joint inertial only problem of [13], because the joint problem needs a new linear system while the alternation reuses `computeImuError` and the existing bundle adjustment.
3. The step is skipped for a stereo map, whose baseline fixes the scale visually, so that the bundle adjustment alone moves it.
4. The scale step runs at every cycle, not on ORB-SLAM3's schedule of fixed times, because the variance test of §10.6.4 already refuses a step the motion does not support.
5. The NFR mapper keeps following the estimator's corrections, because its marginalisation packets are expressed in the estimator's world.
6. The fold test is removed rather than kept beside the time rule, because the time rule folds every flight, while the test fired only where the scale held within 0.5 percent over 185 epochs, at 20.6 s after take off in `2026-11-24_15-26-11`, and never in `2026-11-24_16-49-31`. Note, 2026-11-24. This item previously stated that the test never fired in a flight, which held for the failed flight but not for the good run, where it folded the period.

## References

[1] T. Qin, P. Li, S. Shen, "VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator", IEEE Transactions on Robotics, 34(4), 2018.

[2] HKUST Aerial Robotics, VINS-Mono source, `pose_graph/src/pose_graph.cpp` and `pose_graph/src/pose_graph_node.cpp`, https://github.com/HKUST-Aerial-Robotics/VINS-Mono.

[3] HKUST Aerial Robotics, VINS-Fusion source, `global_fusion/src/globalOpt.cpp`, https://github.com/HKUST-Aerial-Robotics/VINS-Fusion.

[4] B. K. P. Horn, "Closed-form solution of absolute orientation using unit quaternions", Journal of the Optical Society of America A, 4(4), 1987.

[5] K. S. Arun, T. S. Huang, S. D. Blostein, "Least-Squares Fitting of Two 3-D Point Sets", IEEE Transactions on Pattern Analysis and Machine Intelligence, 9(5), 1987.

[6] S. Umeyama, "Least-Squares Estimation of Transformation Parameters Between Two Point Patterns", IEEE Transactions on Pattern Analysis and Machine Intelligence, 13(4), 1991.

[7] J. Solà, J. Deray, D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537, 2018.

[8] L. von Stumberg, V. Usenko, D. Cremers, "Direct Sparse Visual-Inertial Odometry using Dynamic Marginalization", ICRA 2018.

[9] V. Usenko, N. Demmel, D. Schubert, J. Stückler, D. Cremers, "Visual-Inertial Mapping with Non-Linear Factor Recovery", IEEE Robotics and Automation Letters, 5(2), 2020.

[10] S. Weisberg, "Applied Linear Regression", 4th edition, Wiley, 2014, §2.

[11] C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, J. D. Tardós, "ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM", IEEE Transactions on Robotics, 37(6), 2021.

[12] UZ-SLAMLab, ORB-SLAM3 source, `src/LocalMapping.cc` and `src/Map.cc`, https://github.com/UZ-SLAMLab/ORB_SLAM3, read 2026-11-24.

[13] C. Campos, J. M. M. Montiel, J. D. Tardós, "Inertial-Only Optimization for Visual-Inertial Initialization", ICRA 2020.
