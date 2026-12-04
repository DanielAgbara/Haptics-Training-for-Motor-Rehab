
#pragma once

// Haptic assistance controller for two PHANToM devices.
//
// Experimental conditions:
// N: No haptic assistance
// U: Unilateral haptic assistance
// B: Bilateral asymmetric haptic assistance
//
// Device 0: Unaffected hand (leader)
// Device 1: Affected hand (follower)
//
// Positions: m
// Velocities: m/s
// Forces: N

#include "chai3d.h"
#include <cmath>

namespace rehabcontrol {

    using chai3d::cVector3d;

    // =====================================================
    // EXPERIMENTAL CONDITIONS
    // =====================================================

    enum Mode {
        NO_HAPTICS = 0,
        UNILATERAL = 1,
        BILATERAL = 2
    };

    // =====================================================
    // CONTROLLER GAINS
    // =====================================================

    struct Gains {

        // Affected hand spring stiffness (N/m)
        double affectedK = 20.0;

        // Affected hand relative damping (N*s/m)
        double affectedB = 0.01;

        // Unaffected hand relative damping (N*s/m)
        double unaffectedB = 0.01;
    };

    // =====================================================
    // FORCE OUTPUTS
    // =====================================================

    struct ForcePair {
        cVector3d unaffected;
        cVector3d affected;
    };

    // =====================================================
    // HAPTIC CONTROLLER
    // =====================================================

    inline cVector3d guideToStart(const cVector3d& target,
                                  const cVector3d& position,
                                  const cVector3d& velocity)
    {
        constexpr double kp = 20.0; // N/m
        constexpr double kd = 0.01; // N*s/m
        return kp * (target - position) - kd * velocity;
    }

    inline ForcePair calculate(
        Mode mode,
        const Gains& gains,
        const cVector3d& unaffectedPos,
        const cVector3d& unaffectedVel,
        const cVector3d& affectedPos,
        const cVector3d& affectedVel)
    {
        // Initialize both forces to zero.
        ForcePair forces{
            cVector3d(0.0, 0.0, 0.0),
            cVector3d(0.0, 0.0, 0.0)
        };

        // Relative position error.
        const cVector3d positionError =
            unaffectedPos - affectedPos;

        // Relative velocity error.
        const cVector3d velocityError =
            unaffectedVel - affectedVel;

        switch (mode) {

            // =============================================
            // CONDITION N: NO HAPTIC ASSISTANCE
            // =============================================

        case NO_HAPTICS:

            // Both hands move independently.

            forces.unaffected = cVector3d(0, 0, 0);
            forces.affected = cVector3d(0, 0, 0);

            break;

            // =============================================
            // CONDITION U: UNILATERAL ASSISTANCE
            // =============================================

        case UNILATERAL:

            // Unaffected hand moves freely.

            forces.unaffected = cVector3d(0, 0, 0);

            // Affected hand receives spring-damper
            // assistance from the unaffected hand.

            forces.affected =
                gains.affectedK * positionError
                + gains.affectedB * velocityError;

            break;

            // =============================================
            // CONDITION B: BILATERAL ASYMMETRIC ASSISTANCE
            // =============================================

        case BILATERAL:

            // Unaffected hand receives relative damping.

            forces.unaffected =
                -gains.unaffectedB * velocityError;

            // Affected hand receives spring-damper
            // assistance from the unaffected hand.

            forces.affected =
                gains.affectedK * positionError
                + gains.affectedB * velocityError;

            break;

            // =============================================
            // INVALID MODE: DEFAULT TO ZERO FORCE
            // =============================================

        default:
            break;
        }

        return forces;
    }

    // =====================================================
    // FORCE MAGNITUDE LIMITER
    // =====================================================

    inline cVector3d limitMagnitude(
        const cVector3d& force,
        double limit)
    {
        const double magnitude = force.length();

        // Reject invalid force commands or limits.
        if (!std::isfinite(magnitude) ||
            !std::isfinite(limit) ||
            limit <= 0.0)
        {
            return cVector3d(0, 0, 0);
        }

        // Preserve force direction while limiting magnitude.
        if (magnitude > limit && magnitude > 1e-12)
        {
            return force * (limit / magnitude);
        }

        return force;
    }

} // namespace rehabcontrol
