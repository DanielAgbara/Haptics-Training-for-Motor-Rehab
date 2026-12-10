#pragma once
// Study protocol (C++14). No data logging.
#include "Participant.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace rehabexperiment {
enum class Phase { Practice, PreTest, Familiarization, ConditionTrial, PostTest };
inline const char* name(Condition c) { return c == Condition::N ? "N" : c == Condition::U ? "U" : "B"; }
inline const char* name(Phase p) {
    switch (p) {
    case Phase::Practice: return "practice";
    case Phase::PreTest: return "pre_test";
    case Phase::Familiarization: return "familiarization";
    case Phase::ConditionTrial: return "condition";
    default: return "post_test";
    }
}
struct ExperimentConfig {
    // Candidate shapes may be changed BEFORE freezing the study configuration.
    std::array<std::string, 8> shapes{{"circle", "superellipse", "sine", "ellipse", "bezier", "spiral", "clothoid", "figure8"}};
    unsigned repetitionsPerShape = 2;
    double analysisHz = 200.0;        // Provisional uniform resampling rate.
    double maxSampleGapS = 0.05;      // Provisional data-quality threshold.
    double trialTimeoutS = 120.0;     // Provisional timeout, not specified in paper.
    // Controller gains are defined only in RehabilitationController.h.
    // The application applies the shared device-specific force ceiling.
    void validate() const {
        if (repetitionsPerShape != 2 ||
            !(analysisHz > 0 && analysisHz <= 10000) || !(maxSampleGapS > 0 && maxSampleGapS <= 1) ||
            !(trialTimeoutS > 0 && trialTimeoutS <= 600))
            throw std::invalid_argument("Invalid experiment configuration");
    }
};
struct Trial {
    unsigned number;                 // 1-based within session.
    Phase phase;
    Condition condition;
    std::string shape;
    unsigned block;                  // 1-3 for condition blocks, 0 otherwise.
    bool scored() const { return phase == Phase::ConditionTrial || phase == Phase::PreTest || phase == Phase::PostTest; }
};
// Both modes execute the full protocol; only block assignment differs.
inline std::vector<Trial> makeSchedule(const ExperimentConfig& cfg, unsigned participantSlot, bool testing = false) {
    cfg.validate();
    const auto order = blockOrder(participantSlot, testing);
    std::vector<Trial> plan = {
        {1, Phase::Practice, Condition::N, "line", 0},
        {2, Phase::PreTest, Condition::N, "triple_sine", 0},
        {3, Phase::PreTest, Condition::N, "rose5", 0},
        {4, Phase::PreTest, Condition::N, "lissajous34", 0}
    };
    for (unsigned block = 0; block < order.size(); ++block)
        for (unsigned pass = 0; pass < cfg.repetitionsPerShape; ++pass)
            for (const auto& shape : cfg.shapes)
                plan.push_back(Trial{static_cast<unsigned>(plan.size()+1), Phase::ConditionTrial,
                                    order[block], shape, block+1});
    // Post-test condition is chosen by the participant after training.
    for (const auto& shape : {"triple_sine", "rose5", "lissajous34"})
        plan.push_back(Trial{static_cast<unsigned>(plan.size()+1), Phase::PostTest,
                             Condition::N, shape, 0});
    return plan;
}
} // namespace rehabexperiment
