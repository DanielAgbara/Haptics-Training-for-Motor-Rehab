#pragma once
// Study settings and reproducible, counterbalanced session plans (C++14).
#include <algorithm>
#include <array>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace rehabexperiment {
enum class Condition { N, U, B };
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
    std::array<std::string, 2> shapes{{"circle", "figure8"}};
    std::uint32_t seed = 384;          // Save seed and generated assignment table.
    unsigned repetitionsPerShape = 3;
    double analysisHz = 200.0;        // Provisional uniform resampling rate.
    double maxSampleGapS = 0.05;      // Provisional data-quality threshold.
    double trialTimeoutS = 120.0;     // Provisional timeout, not specified in paper.
    double maxForceN = 3.0;           // Requested ceiling, NOT validated operating force.
    double stiffness = 25.0, followerDamping = 0.01, leaderDamping = 0.01;
    void validate() const {
        if (shapes[0].empty() || shapes[1].empty() || shapes[0] == shapes[1] ||
            repetitionsPerShape == 0 || repetitionsPerShape > 100 ||
            !(analysisHz > 0 && analysisHz <= 10000) || !(maxSampleGapS > 0 && maxSampleGapS <= 1) ||
            !(trialTimeoutS > 0 && trialTimeoutS <= 600) || !(maxForceN > 0 && maxForceN <= 3))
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
// participantSlot is the preassigned recruitment slot 0..11, NOT a name or ID.
// Shuffling in sets of six balances position and first-order transitions.
inline std::vector<Trial> makeSchedule(const ExperimentConfig& cfg, unsigned participantSlot) {
    cfg.validate();
    if (participantSlot >= 12) throw std::invalid_argument("Expected participant slot 0..11");
    using C = Condition;
    std::array<std::string, 6> orders{{"NUB","NBU","UNB","UBN","BNU","BUN"}};
    std::mt19937 allocation(cfg.seed);
    for (unsigned set = 0; set <= participantSlot / 6; ++set) {
        orders = {{"NUB","NBU","UNB","UBN","BNU","BUN"}};
        std::shuffle(orders.begin(), orders.end(), allocation);
    }
    std::mt19937 rng(cfg.seed ^ (0x9e3779b9u * (participantSlot + 1)));
    auto shapes = cfg.shapes;
    std::shuffle(shapes.begin(), shapes.end(), rng);
    std::vector<Trial> result;
    auto add = [&](Phase p, C c, const std::string& s, unsigned b) {
        result.push_back(Trial{static_cast<unsigned>(result.size()+1), p, c, s, b});
    };
    for (const auto& s : shapes) add(Phase::Practice, C::N, s, 0);
    for (const auto& s : shapes) add(Phase::PreTest, C::N, s, 0);
    unsigned block = 0;
    for (char ch : orders[participantSlot % 6]) {
        ++block;
        C c = ch == 'N' ? C::N : ch == 'U' ? C::U : C::B;
        // Familiarization shape is a provisional randomized choice.
        add(Phase::Familiarization, c, shapes[rng() % 2], block);
        std::vector<std::string> shuffled;
        for (unsigned j=0; j<cfg.repetitionsPerShape; ++j)
            for (const auto& s : shapes) shuffled.push_back(s);
        std::shuffle(shuffled.begin(), shuffled.end(), rng);
        for (const auto& s : shuffled) add(Phase::ConditionTrial, c, s, block);
    }
    for (const auto& s : shapes) add(Phase::PostTest, C::N, s, 0);
    return result;
}
} // namespace rehabexperiment
