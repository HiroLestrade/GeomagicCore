#pragma once

#include "GeomagicCoreAPI.h"
#include "IController.h"
#include "LevantDifferentiator.h"

class GeomagicDevice;
class MomentumEstimator;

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
/// The communication channel is represented by setPeer(): q_di is read from
/// the other robot's device and tau_di from the other robot's estimator, both
/// at the control rate. With both robots on the same host the channel delay
/// T_j(t) is zero; a delay buffer for the experiments of Section 4.1 would be
/// inserted on these two reads.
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

    /// Bounds of Assumption 3.1, applied to both differentiators: the one on
    /// q_i and the one on q_di. Their estimates feed the torque command
    /// directly, so this is the setting that decides whether the loop buzzes.
    void setDifferentiatorBounds(double L, double M);

    /// This robot's own torque estimator — the source of tauhat_i in (3.10).
    void setEstimator(const MomentumEstimator* est);

    /// The other end of the channel: q_di of (3.13) and tau_di of (3.9).
    void setPeer(const GeomagicDevice* device, const MomentumEstimator* est);

    void reset()                                          override;
    void compute(const ControlInput& in, double taus[3])  override;

private:
    const Role m_role;
    Gains      m_gains;

    const MomentumEstimator* m_estimator;
    const GeomagicDevice*    m_peerDevice;
    const MomentumEstimator* m_peerEstimator;

    LevantDifferentiator m_diffQ;    // qhat'_i  from q_i     (3.23)-(3.30)
    LevantDifferentiator m_diffQd;   // qhat'_di from q_di    (3.18)-(3.22)

    double m_sigma[3];   // sigma_i (3.6)
    double m_dp[3];      // dp_i    (3.11)
};
