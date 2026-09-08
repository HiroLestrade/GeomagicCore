#include "stdafx.h"
#include "BilateralController.h"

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
    , m_forceGain(1.0)
{
    memset(&m_gains, 0, sizeof(m_gains));
    reset();
}

void BilateralController::setGains(const Gains& gains)
{
    m_gains = gains;
}

void BilateralController::setForceChannelGain(double gain)
{
    m_forceGain = (gain > 0.0) ? gain : 0.0;
}

void BilateralController::setReference(const double qd[3], const double qdhp[3],
                                       const double tauHat[3], const double tauD[3])
{
    for (int i = 0; i < 3; i++)
    {
        m_qd[i]     = qd[i];
        m_qdhp[i]   = qdhp[i];
        m_tauHat[i] = tauHat[i];
        m_tauD[i]   = tauD[i];
    }
}

void BilateralController::reset()
{
    for (int i = 0; i < 3; i++)
    {
        m_sigma[i] = m_dp[i] = 0.0;
        m_qd[i] = m_qdhp[i] = m_tauHat[i] = m_tauD[i] = 0.0;
    }
}

void BilateralController::compute(const ControlInput& in, double taus[3])
{
    // The local robot pushes the force channel with +tau_d, the remote one
    // with -tau_d: the sign of (3.1) against (3.2).
    const double sign_i = (m_role == Local) ? 1.0 : -1.0;

    for (int k = 0; k < 3; k++)
    {
        const double qhp = in.qpf[k];   // qhat'_i  (3.29), from BilateralLoop

        double dq = in.q[k] - m_qd[k];                                 // (3.4)

        // s_i = qhat'_i - qhat'_di + Lambda_x dq_i                    // (3.8)
        double s = qhp - m_qdhp[k] + m_gains.lambda[k] * dq;

        // sigma' = Kbeta s_i + sign(s_i)                              // (3.6)
        m_sigma[k] += (m_gains.kbeta[k] * s + sgn(s)) * in.dt;

        // q'_ri = qhat'_di - Lambda_x dq_i - Kgamma sigma_i           // (3.5)
        double qr = m_qdhp[k] - m_gains.lambda[k] * dq
                              - m_gains.kgamma[k] * m_sigma[k];

        // so_i = qhat'_i - q'_ri                                      // (3.3)
        double so = qhp - qr;

        // Force channel, Eqs. (3.9)-(3.11). The diagnostic factor scales the
        // WHOLE term: at 1.0 this is the law as written, at 0.0 the channel is
        // off. dp is frozen while it is off — it integrates the mismatch
        // tauhat_i - tau_di, so leaving it running with tau_di suppressed would
        // make it integrate this robot's own estimate without anything to
        // cancel it, and -Kf*dp would then walk the arm away on its own.
        double channel = 0.0;
        if (m_forceGain > 0.0)
        {
            m_dp[k] += (m_tauHat[k] - m_tauD[k]) * in.dt;   // (3.10)-(3.11)
            channel  = m_forceGain * sign_i
                     * (m_tauD[k] - m_gains.kf[k] * m_dp[k]);
        }

        // u_i, Eqs. (3.1)/(3.2)
        taus[k] = -m_gains.ka[k] * qhp
                  -m_gains.kp[k] * so
                  + channel;
    }
}
