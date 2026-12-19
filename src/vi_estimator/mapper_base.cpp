#include "basalt/vi_estimator/mapper_base.h"

#include <basalt/hash_bow/hash_bow.h>
#include <basalt/utils/keypoints.h>
#include <tbb/concurrent_vector.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <basalt/camera/stereographic_param.hpp>
#include <chrono>
#include <cmath>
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
    mpScaleSettleThresh = config.local_mapper_scale_settle_thresh;
    mpScaleSettleCount = config.local_mapper_scale_settle_count;
    mpMaxThreads = config.local_mapper_max_threads;
    mpLocalMatchNeighbours = size_t(config.local_mapper_match_neighbours);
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
    mpLocalMappingThread = std::thread([this] {
        if (mpMaxThreads > 0) {
            tbb::task_arena arena(mpMaxThreads);
            arena.execute([this] { MapLocally(); });
        } else {
            MapLocally();
        }
    });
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

        // Every keyframe queued while the last cycle ran is taken now. The
        // optimisation is one cost per cycle rather than per keyframe, so a
        // backlog is drained by making the batch larger, not by more cycles.
        while (mpKFInputQueue->try_pop(kf)) {
            if (!kf) {
                nullReceived = true;
                break;
            }
            vKeyframes.push_back(kf);
        }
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
        if (mpVioPoseUpdateCallback && PublishesPoses()) {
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
    UpdateScaleSettled(*kf);
    if (!AcceptKeyframe(*kf)) return;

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
    while (mpScaleSettled && keyframesToCull.size() < max_cull) {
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
    // A batch adds several keyframes per cycle, so the rule removes as many
    // as the map is over its bound rather than one per cycle.
    bool capacityRuleFired = false;
    for (size_t i = 0;
         NumKeyframes() - keyframesToCull.size() > mpMaxLocalMapSize &&
         i < ordered.size();
         ++i) {
        if (std::find(keyframesToCull.begin(), keyframesToCull.end(),
                      ordered[i]) != keyframesToCull.end())
            continue;
        if (mpVioDebugMode)
            std::cout << "[Local Mapper][cull-select] capacity rule, culling "
                      << ordered[i] << std::endl;
        keyframesToCull.push_back(ordered[i]);
        capacityRuleFired = true;
    }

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

    // The global map takes each culled keyframe with the landmarks it hosts
    // before they are rehosted.
    for (const int64_t culled : keyframesToCull) ArchiveKeyframe(culled);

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

template class MapperBase<double>;

}  // namespace basalt
