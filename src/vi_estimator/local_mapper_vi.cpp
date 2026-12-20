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
    MarginaliseOldest(t_ns);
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

void LocalMapperVI::OptimiseMap(double& optimise1Seconds,
                                double& filterOutliersSeconds,
                                double& optimise2Seconds) {
    mpStableCycles = mpMapGsEpoch == mpPrevEpoch ? mpStableCycles + 1 : 0;
    mpPrevEpoch = mpMapGsEpoch;

    auto tStep = std::chrono::high_resolution_clock::now();
    ReintegrateStale();
    LocalInertialBa();
    AlignGauge();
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
        double lDiff = lqr->backSubstitute(inc);
        if (priorOnPrev) {
            const lmvi::Vec15 dr = Jp * inc.segment<15>(prevCol);
            lDiff -= dr.dot(rp + 0.5 * dr);
        }
        for (auto& [t_ns, state] : frame_states)
            state.applyInc(inc.segment<POSE_VEL_BIAS_SIZE>(
                aom.abs_order_map.at(t_ns).first));
        const double errNew = lqr->linearizeProblem() + priorError();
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
            err = lqr->linearizeProblem() + priorError();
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

}  // namespace basalt
