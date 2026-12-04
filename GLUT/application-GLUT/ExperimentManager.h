#pragma once
// Trial sequencing and event detection. One owner thread; no graphics or disk I/O.
// Use a common monotonic clock and call update on synchronized device samples.
#include "ExperimentConfig.h"
#include "PathGenerators.h"
#include <cmath>
#include <limits>

namespace rehabexperiment {
using chai3d::cVector3d;
enum class State { WaitingForStart, Ready, Running, Completed, Aborted, Rest, SessionComplete };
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
    const rehabpath::Trajectory* path = nullptr; // Owner must keep geometry alive.
    State status = State::Rest; // Show the first stage before preparing a trial.
    Events events_;
    const char* reason_ = "";
    double lastTime = -std::numeric_limits<double>::infinity();
public:
    ExperimentManager(const ExperimentConfig& c, unsigned slot) : cfg(c), plan(makeSchedule(c,slot)) {}
    const std::vector<Trial>& schedule() const { return plan; }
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
    // Advance only after saving the attempt and its reason, including aborts.
    // No automatic retries: define a retry policy before participant testing.
    void advance() {
        if (status != State::Completed && status != State::Aborted) throw std::logic_error("Trial not terminal");
        const Trial& previous = current();
        path = nullptr;
        if (++cursor == plan.size()) { status = State::SessionComplete; return; }
        const Trial& next = current();
        // Pause at every stage or block boundary, including familiarization.
        const bool breakRequired = (previous.block != next.block) ||
            (previous.phase != next.phase);
        status = breakRequired ? State::Rest : State::WaitingForStart;
    }
    void endRest() { if (status == State::Rest) status = State::WaitingForStart; }
};
} // namespace rehabexperiment
