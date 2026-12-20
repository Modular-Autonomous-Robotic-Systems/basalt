#pragma once

#include <basalt/imu/preintegration.h>
#include <basalt/vi_estimator/mapper_base.h>
#include <basalt/vi_estimator/sqrt_ba_base.h>

#include <map>
#include <memory>
#include <set>
#include <vector>

namespace basalt {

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
    // Tracked landmarks of the newest keyframe above which the adjustment
    // starts with ORB-SLAM3's small damping, the step below which it ends,
    // and the factor on the noise of the inertial link into the window.
    static constexpr int kLargeTracked = 75;
    static constexpr double kConvergeStep = 1e-3;
    static constexpr double kPrevLinkScale = 100.0;
    static constexpr double kNumericStep = 1e-6;

    AbsOrderMap StateOrder() const;
    // Number of newest keyframes the inertial adjustment frees.
    int ActiveCount() const;
    // Log of the map's summed displacement between consecutive keyframes over
    // the estimator's, zero below 5 cm of estimator displacement.
    double ScaleGap() const;
    // ORB-SLAM3's local inertial bundle adjustment over the active keyframes.
    void LocalInertialBa();
    // Moves the map by the yaw and translation that best align its keyframes'
    // positions to the estimator's, leaving its shape and scale unchanged.
    void AlignGauge();

    // Integrates the interval ending at endTNs at its first keyframe's
    // current biases into mImuMeas.
    void Integrate(int64_t endTNs);
    // Integrates again every interval whose first keyframe's gyroscope bias
    // moved beyond the threshold, and returns how many.
    int ReintegrateStale();
    void ArchiveFactors(int64_t t_ns, GlobalMap& global) const override;
};

}  // namespace basalt
