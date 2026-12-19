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
    void ArchiveFactors(int64_t t_ns, GlobalMap& global) const override;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::atomic<bool> mpIsMargDataInputQueueSet{false};

private:
    tbb::concurrent_bounded_queue<MargData::Ptr>* mpMargInputQueue = nullptr;

    static void TransformMargDataBySim3(
        MargData& data, const GravityScaleCorrectionLog::Entry& correction);
    void PruneFactorsWithUnknownKeyframes(size_t relBegin, size_t rpBegin);
};

}  // namespace basalt
