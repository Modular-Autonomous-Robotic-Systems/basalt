#pragma once

#include <tbb/concurrent_queue.h>

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>

#include "basalt/hash_bow/hash_bow.h"
#include "basalt/imu/preintegration.h"
#include "basalt/utils/common_types.h"
#include "basalt/utils/imu_types.h"
#include "basalt/utils/logger.h"
#include "basalt/utils/tracks.h"
#include "basalt/utils/vio_config.h"
#include "basalt/vi_estimator/ba_base.h"
#include "basalt/visualisation/utils.h"

namespace basalt {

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
    // Whether the keyframe enters the map. A rejected keyframe costs no
    // front end work, so an override must take over anything it carries.
    virtual bool AcceptKeyframe(const Keyframe& /*kf*/) { return true; }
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
    // Whether the map's poses are ready to be sent to the estimator.
    virtual bool PublishesPoses() const { return true; }
    // Keyframes the next optimisation frees, every keyframe by default.
    virtual std::set<int64_t> ActiveKeyframeSet() const;
    // A copy of the global map, safe to call from any thread.
    GlobalMap GlobalMapSnapshot() const;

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
    int mpMaxThreads = 0;

protected:
    // Writes a keyframe that leaves the local map, with the landmarks it
    // hosts, to the global map.
    void ArchiveKeyframe(int64_t t_ns);
    // Adds the mapper's own factors of a keyframe that leaves the map.
    virtual void ArchiveFactors(int64_t /*t_ns*/,
                                GlobalMap& /*global*/) const {}
    GlobalMap mpGlobalMap;
    mutable std::mutex mpMtxGlobalMap;

    tbb::concurrent_bounded_queue<Keyframe::Ptr>* mpKFInputQueue = nullptr;
    PoseUpdateCallback mpVioPoseUpdateCallback;
    GravityScaleCorrectionLog::Ptr mpGsLog;
    int64_t mpMapGsEpoch = 0;
    // Whether the estimator's scale has settled, after which keyframes are
    // culled for redundancy.
    bool mpScaleSettled = false;
    double mpScaleSettleThresh;
    int mpScaleSettleCount;
    int mpScaleSettleRun = 0;
    int64_t mpSettleEpoch = 0;
    int64_t mpLastKfEpoch = 0;
    // Advances the settle rule over the scale steps of the gravity and scale
    // log up to the epoch of kf.
    void UpdateScaleSettled(const Keyframe& kf);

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
