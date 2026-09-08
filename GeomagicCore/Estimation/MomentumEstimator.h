#pragma once

#include "IEstimator.h"

/// Residual-based external-torque estimator of Section 3.1.2 in Guajardo,
/// "Force Estimation for Bilateral Teleoperation of Robot Manipulators with
/// Time Varying Delays", Eqs. (3.35)-(3.43).
///
///   Hhat'(q)  = C(q, qhat') + C^T(q, qhat')                            (3.35)
///   phat'     = Hhat'(q) qhat' + H(q) qhat''                           (3.36)
///   tauhat_t  = C^T(q, qhat') qhat' - D qhat' - g(q) + u               (3.37)
///   nu_h      = tauhat_tl - phat'_l  |  nu_e = phat'_r - tauhat_tr     (3.38)/(3.39)
///
/// The residual filters (3.40)-(3.41) are integral expressions in phat and
/// tauhat. Differentiating them removes phat entirely and leaves, for both
/// roles, the same first-order form
///
///   tauhat' = K (nu - tauhat + ubar),  ubar = -Ku sign(tauhat - nu)    (3.42)/(3.43)
///
/// which is what is integrated here: phat(t0) is the integration constant, so
/// this form is equivalent and free of the drift of an open integrator.
///
/// The role only selects the sign convention of (3.38) vs (3.39): Local
/// estimates tau_h (the human torque on the local robot), Remote estimates
/// tau_e (the environment torque on the remote robot).
///
/// This class owns no differentiator: qhat' and qhat'' arrive as
/// EstimatorInput::qpf and ::qppf, computed once per robot by BilateralLoop and
/// shared with that robot's BilateralController. Running a second copy over the
/// same encoder signal would put two disagreeing velocity estimates in the same
/// torque loop, which the reference implementation does not do.
///
/// Not thread-safe by design. BilateralLoop drives both estimators from one
/// thread, so the exchange needs no synchronisation; getEstimate() is a plain
/// copy meant for the UI, where a torn read would only blink one displayed
/// value.
class GEOMAGICCORE_API MomentumEstimator : public IEstimator
{
public:
    enum Role { Local, Remote };

    struct Gains
    {
        double k[3];    // Kh  / Ke   — residual filter bandwidth
        double ku[3];   // Kuh / Kue  — relay term of (3.42)/(3.43)
    };

    explicit MomentumEstimator(Role role);

    void setGains(const Gains& gains);

    void reset()                                             override;

    /// in.qpf carries qhat' (3.29) and in.qppf carries qhat'' (3.30); in.q the
    /// measured position and in.tau the torque actually applied.
    void estimate(const EstimatorInput& in, double tau_e[3]) override;

    /// Copies the last estimate. For display; inside the control loop the
    /// estimate reaches the other controller through BilateralLoop.
    void getEstimate(double tau[3]) const;

private:
    const Role m_role;
    Gains      m_gains;
    double     m_tau[3];   // tauhat_h / tauhat_e
};
