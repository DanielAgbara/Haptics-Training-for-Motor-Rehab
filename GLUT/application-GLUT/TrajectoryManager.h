#pragma once
// Graphics-thread path rendering and manual preview. World owns scene objects.
#include "PathGenerators.h"
#include <chrono>
#include <string>
#include <vector>
#include <stdexcept>
#include <algorithm>

namespace rehabtrajectory {
class TrajectoryManager {
public:
    enum class TrialState { WAIT_FOR_START, RUNNING, COMPLETE, ABORTED };

    void initialize(chai3d::cWorld* world, const rehabpath::LibraryConfig& config = rehabpath::LibraryConfig()) {
        using namespace chai3d;
        if (!world || !trajectories.empty())
            throw std::logic_error("Trajectory manager requires a world and one-time initialization");
        trajectories = rehabpath::buildLibrary(config);
        const cVector3d offset(0, 0, config.verticalOffset);
        for (auto& path : trajectories) {
            for (auto& point : path.points) point += offset;
            path.start.center += offset;
            path.finish.center += offset;
            for (auto& gate : path.checkpoints) gate.region.center += offset;
        }
        for (const auto& path : trajectories) {
            auto* group = new cGenericObject();
            world->addChild(group);
            for (std::size_t j = 1; j < path.points.size(); ++j) {
                auto* segment = new cShapeLine(path.points[j-1], path.points[j]);
                segment->setLineWidth(PATH_LINE_WIDTH);
                segment->m_colorPointA.setGreenLime();
                segment->m_colorPointB.setGreenLime();
                group->addChild(segment);
            }
            auto marker = [&](const rehabpath::Region& region, float r, float g, float b) {
                auto* sphere = new cShapeSphere(region.radius);
                sphere->setLocalPos(region.center + cVector3d(-0.004, 0, 0));
                sphere->m_material->setColorf(r, g, b);
                group->addChild(sphere);
                return sphere;
            };
            // Forward arrows use traversal order, including at self-intersections.
            auto directionArrow = [&](std::size_t index) {
                if (index + 1 >= path.points.size()) return;
                std::size_t next = index + 1;
                while (next + 1 < path.points.size() &&
                       (path.points[next] - path.points[index]).length() < ARROW_LENGTH_M) ++next;
                cVector3d direction = path.points[next] - path.points[index];
                const double magnitude = direction.length();
                if (magnitude < 1e-9) return;
                direction = direction / magnitude;
                const cVector3d side(0.0, -direction.z(), direction.y());
                const cVector3d base = path.points[index] + cVector3d(0.001, 0, 0);
                const cVector3d tip = base + direction * ARROW_LENGTH_M;
                const cVector3d head = tip - direction * ARROW_HEAD_M;
                auto arrowLine = [&](const cVector3d& a, const cVector3d& b) {
                    auto* line = new cShapeLine(a, b);
                    line->setLineWidth(ARROW_LINE_WIDTH);
                    line->m_colorPointA.set(1.0f, 1.0f, 0.0f);
                    line->m_colorPointB.set(1.0f, 1.0f, 0.0f);
                    group->addChild(line);
                };
                arrowLine(base, tip);
                arrowLine(tip, head + side * (0.65 * ARROW_HEAD_M));
                arrowLine(tip, head - side * (0.65 * ARROW_HEAD_M));
            };
            // Retain non-owning pointers in traversal order for visual updates.
            checkpointMarkers.emplace_back();
            for (const auto& cp : path.checkpoints) {
                checkpointMarkers.back().push_back(marker(cp.region, 0.5f, 0.5f, 0.5f));
                directionArrow(cp.pointIndex);
            }
            directionArrow(0);
            marker(path.start, 0.1f, 0.4f, 1.0f);
            if (!path.closed) marker(path.finish, 0.9f, 0.15f, 0.2f);
            group->setShowEnabled(false, true);
            pathGroups.push_back(group);
        }
        select(0);
    }

    void select(std::size_t index) {
        if (index >= trajectories.size()) throw std::out_of_range("Invalid trajectory index");
        selectedPath = index;
        for (std::size_t i = 0; i < pathGroups.size(); ++i)
            pathGroups[i]->setShowEnabled(i == selectedPath, true);
        for (auto& hand : progress) hand.reset(current());
        trialState = TrialState::WAIT_FOR_START;
        setCheckpointProgress(0, 0);
    }

    // A checkpoint turns green only once BOTH hands have passed it in order.
    // Counts come from HandProgress, not a second geometric detector.
    // Call only from the graphics thread; no device or servo operations here.
    void setCheckpointProgress(std::size_t leaderPassed, std::size_t followerPassed) {
        const std::size_t both = (std::min)(leaderPassed, followerPassed);
        auto& markers = checkpointMarkers.at(selectedPath);
        for (std::size_t i = 0; i < markers.size(); ++i) {
            if (i < both) markers[i]->m_material->setColorf(0.0f, 1.0f, 0.0f);
            else markers[i]->m_material->setColorf(0.5f, 0.5f, 0.5f);
        }
    }

    void setVisible(bool visible) {
        for (std::size_t i = 0; i < pathGroups.size(); ++i)
            pathGroups[i]->setShowEnabled(visible && i == selectedPath, true);
    }
    void next() { select((selectedPath + 1) % count()); }
    void previous() { select((selectedPath + count() - 1) % count()); }
    void reset() { select(selectedPath); }
    std::size_t count() const {
        if (trajectories.empty()) throw std::logic_error("Initialize trajectory manager first");
        return trajectories.size();
    }
    std::size_t index() const { return selectedPath; }
    const rehabpath::Trajectory& current() const { return trajectories.at(selectedPath); }
    const rehabpath::HandProgress& hand(std::size_t i) const {
        if (i >= 2) throw std::out_of_range("Invalid hand index");
        return progress[i];
    }
    TrialState state() const { return trialState; }
    bool running() const { return trialState == TrialState::RUNNING; }

    void update(const chai3d::cVector3d& leader,
                const chai3d::cVector3d& follower, bool valid, bool pressed) {
        const auto& path = current();
        const auto now = std::chrono::steady_clock::now();
        valid = valid && std::isfinite(leader.length()) && std::isfinite(follower.length());
        if (running() && !valid) {
            trialState = TrialState::ABORTED;
            return;
        }
        if (trialState == TrialState::WAIT_FOR_START && pressed && valid &&
            path.start.contains(leader) && path.start.contains(follower)) {
            goTime = now;
            trialState = TrialState::RUNNING;
        }
        if (running()) {
            const double t = std::chrono::duration<double>(now - goTime).count();
            progress[0].update(path, leader, t);
            progress[1].update(path, follower, t);
            setCheckpointProgress(progress[0].nextCheckpoint, progress[1].nextCheckpoint);
            if (progress[0].finished && progress[1].finished)
                trialState = TrialState::COMPLETE;
        }
    }
    std::string pathText() const {
        return "Path: " + current().name + " | Blue: start  Red: finish  Yellow: direction  Green: passed";
    }
    std::string trialText() const {
        const char* message = running() ? "GO - follow yellow arrows" :
            trialState == TrialState::COMPLETE ? "Complete - R to repeat" :
            trialState == TrialState::ABORTED ? "Aborted - R to reset" :
            "Move both cursors to blue start, then press the leader grey button";
        return std::string(message) + " | L: " + std::to_string(progress[0].nextCheckpoint) +
            " F: " + std::to_string(progress[1].nextCheckpoint) + "/" +
            std::to_string(current().checkpoints.size());
    }
private:
    static constexpr double ARROW_LENGTH_M = 0.009;
    static constexpr double ARROW_HEAD_M = 0.0035;
    static constexpr double PATH_LINE_WIDTH = 3.0;
    static constexpr double ARROW_LINE_WIDTH = 3.0;
    std::vector<rehabpath::Trajectory> trajectories;
    std::vector<chai3d::cGenericObject*> pathGroups;
    std::vector<std::vector<chai3d::cShapeSphere*>> checkpointMarkers;
    std::size_t selectedPath = 0;
    rehabpath::HandProgress progress[2];
    TrialState trialState = TrialState::WAIT_FOR_START;
    std::chrono::steady_clock::time_point goTime;
};
} // namespace rehabtrajectory
