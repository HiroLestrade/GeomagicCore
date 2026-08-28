#include "stdafx.h"
#include "BilateralController.h"
#include "GeomagicDevice.h"
#include "MomentumEstimator.h"

#include <cstring>

namespace
{
    double sgn(double x)
    {
        return (x > 0.0) - (x < 0.0);
    }
}

BilateralController::BilateralController(Role role)
    : m_role(role)
    , m_estimator(NULL)
    , m_peerDevice(NULL)
    , m_peerEstimator(NULL)
    , m_diffQ(true)
    , m_diffQd(false)
{
    memset(&m_gains, 0, sizeof(m_gains));
    reset();
}

void BilateralController::setGains(const Gains& gains)
{
    m_gains = gains;
}

void BilateralController::setDifferentiatorBounds(double L, double M)
{
    m_diffQ.setBounds(L, M);
    m_diffQd.setBounds(L, M);
}

void BilateralController::setEstimator(const MomentumEstimator* est)
{
    m_estimator = est;
}

void BilateralController::setPeer(const GeomagicDevice* device,
                                  const MomentumEstimator* est)
{
    m_peerDevice    = device;
    m_peerEstimator = est;
}

void BilateralController::reset()
{
    m_diffQ.reset();
    m_diffQd.reset();
    for (int i = 0; i < 3; i++)
        m_sigma[i] = m_dp[i] = 0.0;
}

void BilateralController::compute(const ControlInput& in, double taus[3])
{
    // Without the other end of the channel there is no reference to track.
    if (!m_peerDevice)
    {
        taus[0] = taus[1] = taus[2] = 0.0;
        return;
    }

    // ── Channel: q_di (3.13) and tau_di (3.9), both at T_j(t) = 0 ───────────
    double qd[3];
    m_peerDevice->getJointAngles(qd);

    double taud[3] = { 0.0, 0.0, 0.0 };
    if (m_peerEstimator)
        m_peerEstimator->getEstimate(taud);

    double tauHat[3] = { 0.0, 0.0, 0.0 };
    if (m_estimator)
        m_estimator->getEstimate(tauHat);

    // ── Velocity estimates, Section 3.1.1 ──────────────────────────────────
    double qhp[3], qhpp[3];
    m_diffQ.update(in.q, in.dt, qhp, qhpp);   // qhat'_i   (3.29)

    double qdhp[3];
    m_diffQd.update(qd, in.dt, qdhp, NULL);   // qhat'_di  (3.22)

    // The local robot pushes the force channel with +tau_d, the remote one
    // with -tau_d: the sign of (3.1) against (3.2).
    const double sign_i = (m_role == Local) ? 1.0 : -1.0;

    for (int k = 0; k < 3; k++)
    {
        double dq = in.q[k] - qd[k];                                   // (3.4)

        // s_i = qhat'_i - qhat'_di + Lambda_x dq_i                    // (3.8)
        double s = qhp[k] - qdhp[k] + m_gains.lambda[k] * dq;

        // sigma' = Kbeta s_i + sign(s_i)                              // (3.6)
        m_sigma[k] += (m_gains.kbeta[k] * s + sgn(s)) * in.dt;

        // q'_ri = qhat'_di - Lambda_x dq_i - Kgamma sigma_i           // (3.5)
        double qr = qdhp[k] - m_gains.lambda[k] * dq
                            - m_gains.kgamma[k] * m_sigma[k];

        // so_i = qhat'_i - q'_ri                                      // (3.3)
        double so = qhp[k] - qr;

        // dp_i = integral of (tauhat_i - tau_di)                      // (3.10)-(3.11)
        m_dp[k] += (tauHat[k] - taud[k]) * in.dt;

        // u_i, Eqs. (3.1)/(3.2)
        taus[k] = -m_gains.ka[k] * qhp[k]
                  -m_gains.kp[k] * so
                  + sign_i * (taud[k] - m_gains.kf[k] * m_dp[k]);
    }
}
