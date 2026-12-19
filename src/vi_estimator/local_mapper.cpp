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

void LocalMapper::ArchiveFactors(int64_t t_ns, GlobalMap& global) const {
    for (const RelPoseFactor& f : rel_pose_factors)
        if (f.t_i_ns == t_ns || f.t_j_ns == t_ns)
            global.mvRelPoseFactors.push_back(f);
    for (const RollPitchFactor& f : roll_pitch_factors)
        if (f.t_ns == t_ns) global.mvRollPitchFactors.push_back(f);
}

}  // namespace basalt
