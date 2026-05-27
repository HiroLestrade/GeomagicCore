#include "stdafx.h"
#include "PIDController.h"

#include <cstring>

PIDController::PIDController()
{
    memset(&m_gains, 0, sizeof(m_gains));
    reset();
}

void PIDController::setGains(const Gains& gains)
{
    m_gains = gains;
}

void PIDController::reset()
{
    m_ei[0] = m_ei[1] = m_ei[2] = 0.0;
}

void PIDController::compute(const ControlInput& in, double taus[3])
{
    for (int i = 0; i < 3; i++)
    {
        double e = in.q[i] - in.qd[i];
        m_ei[i] += e * in.dt;
        taus[i]  = -m_gains.kp[i] * e
                   -m_gains.ki[i] * m_ei[i]
                   -m_gains.kd[i] * in.qpf[i];
    }
}
