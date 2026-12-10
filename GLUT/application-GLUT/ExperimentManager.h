#pragma once
// Trial sequencing and event detection. One owner thread; no graphics or disk I/O.
// Use a common monotonic clock and call update on synchronized device samples.
#include "ExperimentConfig.h"
#include "PathGenerators.h"
#include <cmath>
#include <limits>

namespace rehabexperiment {
using chai3d::cVector3d;
enum class State { WaitingForStart, Ready, Running, Completed, Aborted, Rest, StageComplete, PostTestChoice, SessionComplete };
struct Sample {
    double time = 0; // Seconds on common monotonic clock, NOT wall time.
    cVector3d position[2] = {cVector3d(0,0,0),cVector3d(0,0,0)};
    cVector3d velocity[2] = {cVector3d(0,0,0),cVector3d(0,0,0)}; // Task frame, [leader, follower].
    cVector3d rawForce[2] = {cVector3d(0,0,0),cVector3d(0,0,0)};
    cVector3d limitedForce[2] = {cVector3d(0,0,0),cVector3d(0,0,0)}; // Both in device coordinates (N).
    cVector3d rawPosition[2] = {cVector3d(0,0,0),cVector3d(0,0,0)}; // Device frame, for commanded-work estimate.
    bool saturated[2] = {false,false};
    bool valid = false; // Must include verified hardware status and timing.
};
struct Events {
    double go = std::numeric_limits<double>::quiet_NaN();
    rehabpath::HandProgress hand[2]; // Times share the same clock as Sample.
};
class ExperimentManager {
    ExperimentConfig cfg;
    std::vector<Trial> plan;
    std::size_t cursor = 0;
    bool testMode = false;
    unsigned selectedBlock = 0;
    const rehabpath::Trajectory* path = nullptr; // Owner must keep geometry alive.
    State status = State::Rest; // Show the first stage before preparing a trial.
    Events events_;
    const char* reason_ = "";
    double lastTime = -std::numeric_limits<double>::infinity();
public:
    ExperimentManager(const ExperimentConfig& c, unsigned slot, bool testing = false) : cfg(c), plan(makeSchedule(c,slot,testing)), testMode(testing) {}
    const std::vector<Trial>& schedule() const { return plan; }
    unsigned postTestBlock() const { return selectedBlock; }
    const Trial& current() const { return plan.at(cursor); }
    State state() const { return status; }
    const Events& events() const { return events_; }
    const char* reason() const { return reason_; }
    // The application MUST additionally gate on workspace and device safety.
    Condition requestedCondition() const { return status == State::Running ? current().condition : Condition::N; }
    void prepare(const rehabpath::Trajectory& t) {
        if (status != State::WaitingForStart || path || t.id != current().shape)
            throw std::logic_error("Wrong trajectory or trial state");
        path = &t;
        events_ = Events{};
        for (auto& h : events_.hand) h.reset(t); // Reserve checkpoint storage outside update.
        lastTime = -std::numeric_limits<double>::infinity();
        reason_ = "";
    }
    void abort(const char* reason = "operator_abort") {
        if (status == State::Running || status == State::Ready || status == State::WaitingForStart) {
            status = State::Aborted; reason_ = reason; // Pass a static string literal.
        }
    }
    void update(const Sample& s) {
        if (!path || (status != State::WaitingForStart && status != State::Ready && status != State::Running)) return;
        if (!s.valid || !std::isfinite(s.time) || s.time <= lastTime ||
            !std::isfinite(s.position[0].length()) || !std::isfinite(s.position[1].length())) {
            abort("invalid_sample"); return;
        }
        if (status == State::Running && s.time-lastTime > cfg.maxSampleGapS) { abort("sample_gap"); return; }
        lastTime = s.time;
        if (status != State::Running) {
            status = path->start.contains(s.position[0]) && path->start.contains(s.position[1]) ? State::Ready : State::WaitingForStart;
            return;
        }
        if (s.time-events_.go > cfg.trialTimeoutS) { abort("timeout"); return; }
        for (unsigned i=0; i<2; ++i) events_.hand[i].update(*path,s.position[i],s.time);
        if (events_.hand[0].finished && events_.hand[1].finished) status = State::Completed;
    }
    // Call at the actual GO cue, using the latest synchronized sample timestamp.
    // No assistance is requested while waiting, resting, or after finishing.
    bool go(double t) {
        if (status != State::Ready || t != lastTime) return false;
        events_.go = t; status = State::Running; return true;
    }
    // Only completed trials advance. Practice repeats indefinitely.
    // An aborted attempt is retried, never counted as a completed trial.
    void advance() {
        if (status != State::Completed && status != State::Aborted)
            throw std::logic_error("Trial not terminal");
        path = nullptr;
        if (status == State::Aborted || current().phase == Phase::Practice) {
            status = State::WaitingForStart;
            return;
        }
        // Keep cursor on the completed trial until the operator acknowledges.
        if (cursor + 1 == plan.size() || current().phase != plan[cursor+1].phase ||
            current().block != plan[cursor+1].block) {
            status = State::StageComplete;
            return;
        }
        ++cursor;
        status = State::WaitingForStart;
    }
    // Debug-only shortcut: skip one scheduled trial, without recording an attempt.
    // Practice still ends with N. This method is called under the application mutex.
    bool skipTrial() {
        if (!testMode || (status != State::WaitingForStart && status != State::Ready &&
            status != State::Running && status != State::Aborted)) return false;
        if (current().phase == Phase::Practice) return false;
        status = State::Completed;
        advance();
        return true;
    }
    // Select the actual condition from this session's training order, not a new shuffle.
    bool choosePostTestBlock(unsigned block) {
        if (status != State::PostTestChoice || block < 1 || block > 3) return false;
        for (const auto& trial : plan) {
            if (trial.phase == Phase::ConditionTrial && trial.block == block) {
                const Condition condition = trial.condition;
                for (auto& post : plan)
                    if (post.phase == Phase::PostTest) post.condition = condition;
                selectedBlock = block;
                return true;
            }
        }
        return false;
    }
    bool confirmPostTest() {
        if (status != State::PostTestChoice || selectedBlock == 0) return false;
        status = State::WaitingForStart;
        return true;
    }
    // Operator N ends familiarization, even during an ongoing practice trial.
    bool finishPractice() {
        if (status == State::SessionComplete || current().phase != Phase::Practice) return false;
        path = nullptr;
        ++cursor;
        status = State::Rest;
        return true;
    }
    void acknowledgeStage() {
        if (status != State::StageComplete) return;
        if (++cursor == plan.size()) status = State::SessionComplete;
        else status = current().phase == Phase::PostTest ? State::PostTestChoice : State::Rest;
    }
    void endRest() { if (status == State::Rest) status = State::WaitingForStart; }
};
} // namespace rehabexperiment
