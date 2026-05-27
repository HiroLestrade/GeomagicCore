#include "stdafx.h"
#include "PolyTrajectory.h"

void PolyTrajectory::init(const double q0[3], const double qf[3], double tf)
{
    m_tf = tf;
    for (int i = 0; i < 3; i++)
    {
        m_a0[i] = q0[i];
        m_qf[i] = qf[i];

        if (tf <= 0.0) { m_a3[i] = m_a4[i] = m_a5[i] = 0.0; continue; }

        const double d   = qf[i] - q0[i];
        const double tf3 = tf * tf * tf;
        m_a3[i] =  10.0 * d / tf3;
        m_a4[i] = -15.0 * d / (tf3 * tf);
        m_a5[i] =   6.0 * d / (tf3 * tf * tf);
    }
}

void PolyTrajectory::evaluate(double t, double qd[3], double qpd[3], double qppd[3]) const
{
    if (t >= m_tf)
    {
        for (int i = 0; i < 3; i++) { qd[i] = m_qf[i]; qpd[i] = 0.0; qppd[i] = 0.0; }
        return;
    }
    if (t < 0.0) t = 0.0;

    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;

    for (int i = 0; i < 3; i++)
    {
        qd[i]   = m_a0[i]        + m_a3[i]*t3  +  m_a4[i]*t4   +  m_a5[i]*t5;
        qpd[i]  = 3.0*m_a3[i]*t2 + 4.0*m_a4[i]*t3 + 5.0*m_a5[i]*t4;
        qppd[i] = 6.0*m_a3[i]*t  + 12.0*m_a4[i]*t2 + 20.0*m_a5[i]*t3;
    }
}
