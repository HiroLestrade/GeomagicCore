#pragma once

#include "IEstimator.h"

/// Direct estimation of external joint torques using the robot dynamic model.
///
///   tau_e = H(q)*qpp + C(q,qp)*qp + tau_f(qp) + g(q) - tau
///
/// where tau_f(qp) = cf[i]*qpf[i] (viscous friction) and tau is the
/// torque commanded by the controller in the same tick.
///
/// Reference: Arteaga & Gutierrez-Giles (2023), J. Franklin Inst. 360.
class GEOMAGICCORE_API DirectEstimation : public IEstimator
{
public:
    DirectEstimation() = default;

    void reset()   override;
    void estimate(const EstimatorInput& in, double tau_e[3]) override;
};
