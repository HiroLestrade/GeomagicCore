#pragma once

#include "GeomagicCoreAPI.h"

/// Input snapshot passed to IEstimator::estimate() each control tick.
struct EstimatorInput
{
    double q[3];     // joint angles (rad)
    double qpf[3];   // filtered joint velocity (rad/s)
    double qppf[3];  // filtered joint acceleration (rad/s^2)
    double tau[3];   // applied torques (N-m), output of IController
    double t;        // elapsed time since motion start (s)
    double dt;       // sample period (s)
};

/// Abstract estimator interface — mirrors IController / ITrajectory pattern.
class GEOMAGICCORE_API IEstimator
{
public:
    virtual ~IEstimator() = default;

    /// Called once at the start of each motion (moveTo).
    virtual void reset() = 0;

    /// Computes the external-torque estimate for the current tick.
    /// tau_e[3]: output — estimated external joint torques (N-m).
    virtual void estimate(const EstimatorInput& in, double tau_e[3]) = 0;
};
