#pragma once
// WorkspaceMapping.h -- inkwell-referenced planar mapping for two PHANToM devices.
// Header-only, C++11. All positions in m, velocities in m/s, forces in N.
// Call calibrateInkwells() after opening both devices and BEFORE starting the
// servo thread or displaying cursors. Both styluses must be in their holders.
// This is application-level alignment, not a replacement for hardware calibration.

#include "chai3d.h"
#include <cmath>
#include <chrono>
#include <thread>
#include <limits>
#include <string>
#include <stdexcept>
#include <vector>

namespace rehabworkspace {
using chai3d::cVector3d;
using chai3d::cGenericHapticDevicePtr;

inline bool finite(const cVector3d& v) {
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}
inline double dot(const cVector3d& a, const cVector3d& b) {
    return a.x()*b.x() + a.y()*b.y() + a.z()*b.z();
}

// Rows of the device-to-workspace rotation corresponding to task Y and Z.
// Defaults assume both device bases are physically aligned. Verify on hardware.
// Unit orthogonal axes imply 1:1 position scaling and power-preserving force mapping.
struct DeviceConfig {
    cVector3d yAxis = cVector3d(0, 1, 0);
    cVector3d zAxis = cVector3d(0, 0, 1);
    // Offset from inkwell to task origin, expressed in workspace YZ coordinates.
    // Set per device after verifying comfortable reachable workspace.
    cVector3d taskOffset = cVector3d(0, 0, 0);
};

struct CalibrationConfig {
    DeviceConfig device[2];
    int samples = 200;
    int sampleIntervalMs = 5;
    double maxStationarySpread = 0.001; // 1 mm maximum deviation from mean.
    // TEMPORARY: allow the known false position status for visualization only.
    // Never permits assistance unless position status is trustworthy.
    bool allowUnverifiedPositionForPreview = false;
};

class WorkspaceMapping {
public:
    WorkspaceMapping() : origin_(0,0,0), ready_(false) {}

    static bool validConfig(const DeviceConfig& c) {
        const double tol = 1e-6;
        return finite(c.yAxis) && finite(c.zAxis) && finite(c.taskOffset) &&
            std::abs(dot(c.yAxis,c.yAxis)-1.0) < tol &&
            std::abs(dot(c.zAxis,c.zAxis)-1.0) < tol &&
            std::abs(dot(c.yAxis,c.zAxis)) < tol &&
            std::abs(c.taskOffset.x()) < tol;
    }

    void initialize(const cVector3d& inkwellOrigin, const DeviceConfig& config) {
        ready_ = false;
        if (!finite(inkwellOrigin) || !validConfig(config))
            throw std::invalid_argument("Invalid workspace origin or axes");
        origin_ = inkwellOrigin;
        config_ = config;
        ready_ = true;
    }

    bool isCalibrated() const { return ready_; }
    const cVector3d& inkwellOrigin() const { return origin_; }

    // p_task = P R (p_device - p_inkwell) - taskOffset.
    cVector3d mapPosition(const cVector3d& raw) const {
        requireReady();
        return project(raw - origin_) - config_.taskOffset;
    }

    // v_task = P R v_device. Translation does not affect velocity.
    cVector3d mapVelocity(const cVector3d& raw) const {
        requireReady();
        return project(raw);
    }

    // F_device = R^T P^T F_task. Ignore task X, which is outside the plane.
    // Apply the device force cap AFTER this transformation in the application.
    cVector3d mapForceToDevice(const cVector3d& taskForce) const {
        requireReady();
        return config_.yAxis * taskForce.y() + config_.zAxis * taskForce.z();
    }

private:
    cVector3d origin_;
    DeviceConfig config_;
    bool ready_;
    void requireReady() const {
        if (!ready_) throw std::logic_error("Workspace is not calibrated");
    }
    cVector3d project(const cVector3d& v) const {
        return cVector3d(0, dot(config_.yAxis,v), dot(config_.zAxis,v));
    }
};

struct CalibrationResult {
    WorkspaceMapping mapping[2];
    bool success = false;
    bool positionStatusVerified = false;
    std::string message;
    // A necessary condition only: hardware and controller safety checks remain required.
    bool assistanceEligible() const { return success && positionStatusVerified; }
};

// Startup-only routine. The caller must open both devices first and must not
// start any other thread that accesses the devices until this function returns.
// Stationarity does NOT prove that a stylus is docked or data is fresh.
inline CalibrationResult calibrateInkwells(
    const cGenericHapticDevicePtr (&devices)[2],
    const CalibrationConfig& config = CalibrationConfig()) {
    CalibrationResult result;
    const cVector3d zero(0,0,0);
    if (config.samples < 2 || config.samples > 10000 ||
        config.sampleIntervalMs < 1 || config.sampleIntervalMs > 1000 ||
        !std::isfinite(config.maxStationarySpread) || config.maxStationarySpread <= 0 ||
        !WorkspaceMapping::validConfig(config.device[0]) ||
        !WorkspaceMapping::validConfig(config.device[1])) {
        result.message = "Invalid calibration configuration";
        return result;
    }
    if (!devices[0] || !devices[1]) {
        result.message = "Two opened devices are required";
        return result;
    }
    // Request zero on BOTH devices, even if one command fails.
    const bool zero0 = devices[0]->setForceAndTorqueAndGripperForce(zero,zero,0.0);
    const bool zero1 = devices[1]->setForceAndTorqueAndGripperForce(zero,zero,0.0);
    if (!zero0 || !zero1) {
        result.message = "Zero-force command failed";
        return result;
    }
    // CHAI3D calibration hook. Some PHANToM wrappers only check readiness;
    // successful return is not independent proof of OpenHaptics calibration.
    if (!devices[0]->calibrate() || !devices[1]->calibrate()) {
        result.message = "CHAI3D calibration hook failed";
        return result;
    }
    cVector3d sum[2] = {zero,zero};
    // Fixed-size sample histories allocated only during startup.
    std::vector<cVector3d> history[2];
    history[0].reserve(config.samples);
    history[1].reserve(config.samples);
    bool allStatus = true;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int k=0; k<config.samples; ++k) {
        for (int i=0; i<2; ++i) {
            cVector3d p(nan,nan,nan);
            const bool status = devices[i]->getPosition(p);
            allStatus = allStatus && status;
            if (!finite(p) || (!status && !config.allowUnverifiedPositionForPreview)) {
                result.message = "Invalid or unverified position from device " + std::to_string(i);
                return result;
            }
            sum[i] = sum[i] + p;
            history[i].push_back(p);
        }
        if (k+1 < config.samples)
            std::this_thread::sleep_for(std::chrono::milliseconds(config.sampleIntervalMs));
    }
    for (int i=0; i<2; ++i) {
        const cVector3d mean = sum[i] / static_cast<double>(config.samples);
        if (!finite(mean)) { result.message = "Nonfinite calibration mean"; return result; }
        for (const auto& p : history[i]) {
            const double deviation = (p-mean).length();
            if (!std::isfinite(deviation) || deviation > config.maxStationarySpread) {
                result.message = "Stylus moved during calibration: device " + std::to_string(i);
                return result;
            }
        }
    }
    for (int i=0; i<2; ++i)
        result.mapping[i].initialize(sum[i]/static_cast<double>(config.samples),config.device[i]);
    result.success = true;
    result.positionStatusVerified = allStatus;
    result.message = allStatus ? "Inkwell origins captured" :
        "Inkwell origins captured for visual preview only; assistance disabled";
    return result;
}
} // namespace rehabworkspace
