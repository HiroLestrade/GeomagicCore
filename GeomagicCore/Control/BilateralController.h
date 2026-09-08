#pragma once

#include "GeomagicCoreAPI.h"
#include "IController.h"

/// Bilateral position/force control law of Section 3.1 in Guajardo, "Force
/// Estimation for Bilateral Teleoperation of Robot Manipulators with Time
/// Varying Delays", Eqs. (3.1)-(3.11).
///
///   u_l = -Ka_l qhat'_l - Kp_l so_l + tau_dh - Kf_l dp_l               (3.1)
///   u_r = -Ka_r qhat'_r - Kp_r so_r - tau_de + Kf_r dp_r               (3.2)
///
/// with
///
///   so_i   = qhat'_i - q'_ri                                           (3.3)
///   dq_i   = q_i - q_di                                                (3.4)
///   q'_ri  = qhat'_di - Lambda_x dq_i - Kgamma sigma_i                 (3.5)
///   sigma' = Kbeta s_i + sign(s_i)                                     (3.6)
///   s_i    = qhat'_i - qhat'_di + Lambda_x dq_i                        (3.8)
///   tau_di = tauhat_j(t - T_j(t))                                      (3.9)
///   dtau_i = tauhat_i - tau_di                                         (3.10)
///   dp_i   = integral of dtau_i                                        (3.11)
///
/// The law carries no gravity feedforward: g_i(q_i) stays on the left-hand
/// side of the closed loop (3.16), exactly as in the thesis.
///
/// This class owns no differentiator. BilateralLoop runs one set per robot and
/// feeds the results in: qhat'_i arrives as ControlInput::qpf, and qhat'_di
/// through setReference(). That same qhat'_i then goes to this robot's
/// MomentumEstimator, so control and estimation share one velocity estimate
/// instead of each running its own copy over the same encoder signal — which
/// is how the reference implementation does it.
///
/// This class also does not reach across to the other robot. BilateralLoop
/// hands it q_di, qhat'_di, tauhat_i and tau_di through setReference()
/// immediately before each compute(), from a single snapshot taken on one
/// thread. That is what makes the channel break deterministic: every tick,
/// tau_di is exactly one sample old, never zero and never two. With both robots
/// on the same host the channel delay T_j(t) of (3.9)/(3.13) is zero; a delay
/// buffer for the experiments of Section 4.1 would be inserted in
/// BilateralLoop, on the values it passes here.
class GEOMAGICCORE_API BilateralController : public IController
{
public:
    enum Role { Local, Remote };

    struct Gains
    {
        double ka[3];       // Ka_i
        double kp[3];       // Kp_i
        double kf[3];       // Kf_i
        double lambda[3];   // Lambda_x i
        double kbeta[3];    // Kbeta_i
        double kgamma[3];   // Kgamma_i
    };

    explicit BilateralController(Role role);

    void setGains(const Gains& gains);

    /// Scales the whole force-channel term of (3.1)/(3.2) -- both tau_di and
    /// the Kf*dp correction. 1.0 is the law as written. 0.0 leaves position-only
    /// teleoperation: the peer position still drives the loop, no estimated
    /// torque is reflected, and dp is frozen so it cannot wind up. Purely a
    /// diagnostic handle -- the law has no such factor.
    void setForceChannelGain(double gain);

    /// Channel inputs for the next compute(), all from the same snapshot:
    ///   qd     : the other robot's position,          q_di of (3.13)
    ///   qdhp   : the other robot's velocity estimate, qhat'_di of (3.22)
    ///   tauHat : this robot's own torque estimate,    tauhat_i of (3.10)
    ///   tauD   : the other robot's torque estimate,   tau_di of (3.9)
    void setReference(const double qd[3], const double qdhp[3],
                      const double tauHat[3], const double tauD[3]);

    void reset()                                          override;

    /// in.qpf carries qhat'_i (3.29) and in.q the measured position; the rest
    /// of ControlInput is unused, since the reference comes from the channel
    /// and not from a trajectory.
    void compute(const ControlInput& in, double taus[3])  override;

private:
    const Role m_role;
    Gains      m_gains;

    double m_qd[3];       // q_di     (3.13)
    double m_qdhp[3];     // qhat'_di (3.22)
    double m_tauHat[3];   // tauhat_i (3.10)
    double m_tauD[3];     // tau_di   (3.9)

    double m_forceGain;   // scales tau_di; 1.0 = the law as written
    double m_sigma[3];    // sigma_i  (3.6)
    double m_dp[3];       // dp_i     (3.11)
};
