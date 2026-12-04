#pragma once
// TrajectoryManager.h - visual path library and independent hand preview.
// All methods run on the graphics thread. The CHAI3D world owns scene objects.
// No device access, force commands, or experimental scheduling in this class.
#include "PathGenerators.h"
#include <chrono>
#include <string>
#include <vector>
#include <stdexcept>

namespace rehabtrajectory {

class TrajectoryManager {
public:
    enum class TrialState { WAIT_FOR_START, RUNNING, COMPLETE, ABORTED };

    // Build all candidate paths and their visual markers once, before rendering.
    void initialize(chai3d::cWorld* world, const rehabpath::LibraryConfig& config = rehabpath::LibraryConfig())
    {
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
        for (const auto& path : trajectories)
        {
            auto* group = new cGenericObject();
            world->addChild(group);
            for (std::size_t j = 1; j < path.points.size(); ++j)
            {
                auto* segment = new cShapeLine(path.points[j-1], path.points[j]);
                segment->setLineWidth(PATH_LINE_WIDTH);
                segment->m_colorPointA.setGreenLime();
                segment->m_colorPointB.setGreenLime();
                group->addChild(segment);
            }
            // Mark acceptance regions using small colored spheres.
            auto marker = [&](const rehabpath::Region& region, float r, float g, float b)
            {
                auto* sphere = new cShapeSphere(region.radius);
                // Slightly behind the cursor/path plane to reduce visual occlusion.
                sphere->setLocalPos(region.center + cVector3d(-0.004, 0, 0));
                sphere->m_material->setColorf(r, g, b);
                group->addChild(sphere);
            };
            // Draw a forward-pointing arrow at each checkpoint and at the start.
            // Use the next points in traversal order, NOT the nearest spatial point:
            // this keeps arrows on the correct branch of a figure eight.
            auto directionArrow = [&](std::size_t index)
            {
                if (index + 1 >= path.points.size()) return;
                std::size_t next = index + 1;
                while (next + 1 < path.points.size() &&
                       (path.points[next] - path.points[index]).length() < ARROW_LENGTH_M)
                    ++next;
                cVector3d direction = path.points[next] - path.points[index];
                const double magnitude = direction.length();
                if (magnitude < 1e-9) return;
                direction = direction / magnitude;
                const cVector3d side(0.0, -direction.z(), direction.y());
                // Lift arrows toward the camera so the path and markers do not hide them.
                const cVector3d base = path.points[index] + cVector3d(0.001, 0, 0);
                const cVector3d tip = base + direction * ARROW_LENGTH_M;
                const cVector3d head = tip - direction * ARROW_HEAD_M;
                auto arrowLine = [&](const cVector3d& a, const cVector3d& b)
                {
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
            for (const auto& cp : path.checkpoints)
            {
                marker(cp.region, 0.5f, 0.5f, 0.5f);
                directionArrow(cp.pointIndex);
            }
            directionArrow(0);
            marker(path.start, 0.1f, 0.4f, 1.0f);
            if (!path.closed) marker(path.finish, 0.9f, 0.15f, 0.2f);
            // A closed path uses the same blue marker for start AND finish.
            group->setShowEnabled(false, true);
            pathGroups.push_back(group);
        }
        select(0);
    }

    // Selecting a path resets both hands. The caller disarms forces first.
    void select(std::size_t index) {
        if (index >= trajectories.size()) throw std::out_of_range("Invalid trajectory index");
        selectedPath = index;
        for (std::size_t i = 0; i < pathGroups.size(); ++i)
            pathGroups[i]->setShowEnabled(i == selectedPath, true);
        for (auto& hand : progress) hand.reset(current());
        trialState = TrialState::WAIT_FOR_START;
    }

    // Hide all paths during a protocol transition; restore only the selected path.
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

    // A fresh button press starts the trial when both hands are at the start. Validity is supplied by
    // the application; this is a graphics-rate preview, not research timing.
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
            if (progress[0].finished && progress[1].finished)
                trialState = TrialState::COMPLETE;
        }
    }

    // Overlay strings; the application owns and positions its labels.
    std::string pathText() const {
        return "Path: " + current().name + " | Blue: start  Red: finish  Yellow: direction";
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
    // Visualization parameters only; do not change physical path dimensions.
    static constexpr double ARROW_LENGTH_M = 0.009;
    static constexpr double ARROW_HEAD_M = 0.0035;
    static constexpr double PATH_LINE_WIDTH = 3.0;
    static constexpr double ARROW_LINE_WIDTH = 3.0;
    std::vector<rehabpath::Trajectory> trajectories;
    std::vector<chai3d::cGenericObject*> pathGroups; // Non-owning; world owns them.
    std::size_t selectedPath = 0;
    rehabpath::HandProgress progress[2];
    TrialState trialState = TrialState::WAIT_FOR_START;
    std::chrono::steady_clock::time_point goTime;
};

} // namespace rehabtrajectory
