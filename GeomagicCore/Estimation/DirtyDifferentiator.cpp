#include "stdafx.h"
#include "DirtyDifferentiator.h"

DirtyDifferentiator::DirtyDifferentiator(double lambda)
    : m_lambda(lambda > 0.0 ? lambda : 30.0)
{
    reset();
}

void DirtyDifferentiator::setLambda(double lambda)
{
    if (lambda > 0.0)
        m_lambda = lambda;
}

void DirtyDifferentiator::reset()
{
    m_first = true;
    for (int i = 0; i < 3; i++)
        m_qPrev[i] = m_v1[i] = m_v2[i] = m_a1[i] = 0.0;
}

void DirtyDifferentiator::update(const double q[3], double dt,
                                 double qp[3], double qpp[3])
{
    if (m_first)
    {
        for (int i = 0; i < 3; i++)
        {
            m_qPrev[i] = q[i];
            m_v1[i] = m_v2[i] = m_a1[i] = 0.0;
        }
        m_first = false;
    }

    for (int i = 0; i < 3; i++)
    {
        double raw = (q[i] - m_qPrev[i]) / dt;
        m_qPrev[i] = q[i];

        // Two cascaded poles. The second one is what keeps this usable inside a
        // torque loop: with a single pole |v/q| flattens out at lambda above
        // the corner, so the velocity term keeps full authority at frequencies
        // where it lags 90 degrees and acts as negative stiffness. The second
        // pole rolls that off as 1/omega.
        m_v1[i] += m_lambda * (raw     - m_v1[i]) * dt;
        m_v2[i] += m_lambda * (m_v1[i] - m_v2[i]) * dt;
        qp[i] = m_v2[i];

        if (qpp)
        {
            m_a1[i] += m_lambda * ((m_v1[i] - m_v2[i]) * m_lambda - m_a1[i]) * dt;
            qpp[i] = m_a1[i];
        }
    }
}
