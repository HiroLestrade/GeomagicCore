#include "stdafx.h"
#include "LevantDifferentiator.h"

#include <cmath>

namespace
{
    // Levant & Livne tuning: lambda_2 = 2, lambda_1 = 1.5, lambda_0 = 1.1,
    // mu_2 = 4, mu_1 = 3, mu_0 = 2.
    const double LAM2 = 2.0;
    const double LAM1 = 1.5;
    const double LAM0 = 1.1;
    const double MU2  = 4.0;
    const double MU1  = 3.0;
    const double MU0  = 2.0;

    // Defaults. L is a bound on the highest derivative reconstructed; 500 is
    // generous for hand-driven motion of the Touch at T = 2 ms, where the
    // residual chatter it leaves is O(L*T^2) = 2 mrad/s in velocity.
    // M = 0 because L is constant here — see the header.
    const double DEFAULT_L = 500.0;
    const double DEFAULT_M = 0.0;

    double sgn(double x)
    {
        return (x > 0.0) - (x < 0.0);
    }
}

LevantDifferentiator::LevantDifferentiator(bool withAcceleration)
    : m_withAcc(withAcceleration)
{
    setBounds(DEFAULT_L, DEFAULT_M);
    reset();
}

void LevantDifferentiator::setBounds(double L, double M)
{
    m_L   = (L > 0.0) ? L : DEFAULT_L;
    m_M   = (M > 0.0) ? M : 0.0;
    m_L13 = pow(m_L, 1.0 / 3.0);
    m_L12 = sqrt(m_L);
}

void LevantDifferentiator::reset()
{
    m_first = true;
    for (int i = 0; i < 3; i++)
        m_z0[i] = m_z1[i] = m_z2[i] = 0.0;
}

void LevantDifferentiator::update(const double q[3], double dt,
                                  double qp[3], double qpp[3])
{
    if (m_first)
    {
        for (int i = 0; i < 3; i++)
        {
            m_z0[i] = q[i];
            m_z1[i] = 0.0;
            m_z2[i] = 0.0;
        }
        m_first = false;
    }

    for (int i = 0; i < 3; i++)
    {
        if (m_withAcc)
        {
            // Eqs. (3.23)-(3.28).
            double s0 = m_z0[i] - q[i];
            double v0 = -LAM2 * m_L13 * pow(fabs(s0), 2.0 / 3.0) * sgn(s0)
                        - MU2 * m_M * s0 + m_z1[i];

            double s1 = m_z1[i] - v0;
            double v1 = -LAM1 * m_L12 * sqrt(fabs(s1)) * sgn(s1)
                        - MU1 * m_M * s1 + m_z2[i];

            double s2 = m_z2[i] - v1;
            double v2 = -LAM0 * m_L * sgn(s2) - MU0 * m_M * s2;

            m_z0[i] += v0 * dt;
            m_z1[i] += v1 * dt;
            m_z2[i] += v2 * dt;

            qp[i] = m_z1[i];                  // (3.29)
            if (qpp) qpp[i] = m_z2[i];        // (3.30)
        }
        else
        {
            // Eqs. (3.18)-(3.21), with the two-state exponents (see header).
            double s0 = m_z0[i] - q[i];
            double v0 = -LAM1 * m_L12 * sqrt(fabs(s0)) * sgn(s0)
                        - MU1 * m_M * s0 + m_z1[i];

            double s1 = m_z1[i] - v0;
            double v1 = -LAM0 * m_L * sgn(s1) - MU0 * m_M * s1;

            m_z0[i] += v0 * dt;
            m_z1[i] += v1 * dt;

            qp[i] = m_z1[i];                  // (3.22)
            if (qpp) qpp[i] = 0.0;
        }
    }
}
