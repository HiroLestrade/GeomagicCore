#include "stdafx.h"
#include "MomentumEstimator.h"
#include "GeomagicModel.h"

#include <cmath>

namespace
{
    // Effective gravity parameters identified on this pair of units
    // (see DirectEstimation.cpp): they absorb the motor-gain error so that
    // g(q) matches the torque actually commanded at rest. GeomagicModel's
    // computeDynamics carries the Table A.2 values, which leave a constant
    // bias in tauhat_t of (3.37) — and that bias would be reflected straight
    // onto the other robot through tau_di.
    const double PI7G = 0.007421;
    const double PI8G = 0.015879;
    const double GRAV = 9.81;

    // Boundary layer of the relay of (3.42)/(3.43). The sign() as printed is
    // evaluated every 2 ms and its output is injected into the *other* robot's
    // torque through tau_di, so a pure relay puts a 500 Hz square wave of
    // amplitude K*Ku on the peer. Inside +-RELAY_EPS the term becomes
    // proportional, which trades finite-time convergence of the estimate for
    // convergence to a neighbourhood -- the usual chattering trade.
    const double RELAY_EPS = 0.005;   // N-m
}

MomentumEstimator::MomentumEstimator(Role role)
    : m_role(role)
    , m_diff(true)
{
    InitializeCriticalSection(&m_cs);

    // Kh = Ke = 20 I, Kuh = Kue = 0.01 I (Section 4.1).
    for (int i = 0; i < 3; i++)
    {
        m_gains.k[i]  = 20.0;
        m_gains.ku[i] = 0.01;
    }
    reset();
}

MomentumEstimator::~MomentumEstimator()
{
    DeleteCriticalSection(&m_cs);
}

void MomentumEstimator::setDifferentiatorBounds(double L, double M)
{
    m_diff.setBounds(L, M);
}

void MomentumEstimator::setGains(const Gains& gains)
{
    EnterCriticalSection(&m_cs);
    m_gains = gains;
    LeaveCriticalSection(&m_cs);
}

void MomentumEstimator::reset()
{
    m_diff.reset();
    EnterCriticalSection(&m_cs);
    m_tau[0] = m_tau[1] = m_tau[2] = 0.0;
    LeaveCriticalSection(&m_cs);
}

void MomentumEstimator::getEstimate(double tau[3]) const
{
    EnterCriticalSection(&m_cs);
    for (int i = 0; i < 3; i++)
        tau[i] = m_tau[i];
    LeaveCriticalSection(&m_cs);
}

void MomentumEstimator::estimate(const EstimatorInput& in, double tau_e[3])
{
    // Velocity and acceleration estimates, Eqs. (3.29)-(3.30). The control
    // loop's dirty-derivative filter is not used here.
    double qhp[3], qhpp[3];
    m_diff.update(in.q, in.dt, qhp, qhpp);

    double H[3][3], C[3][3], G[3];
    GeomagicModel::computeDynamics(in.q, qhp, NULL, H, C, G);

    // Effective gravity of this unit, replacing the Table A.2 values.
    G[0] = 0.0;
    G[1] = GRAV * (cos(in.q[1]) * PI7G + cos(in.q[1] + in.q[2]) * PI8G);
    G[2] = GRAV *  cos(in.q[1] + in.q[2]) * PI8G;

    const double* D = GeomagicModel::cf;   // viscous friction, diagonal

    double php[3];   // phat'    (3.36)
    double taut[3];  // tauhat_t (3.37)
    for (int i = 0; i < 3; i++)
    {
        // Hhat'(q) qhat' = (C + C^T) qhat', Eqs. (3.35)-(3.36).
        double Hdqp = 0.0;
        double Hqpp = 0.0;
        double CTqp = 0.0;
        for (int j = 0; j < 3; j++)
        {
            Hdqp += (C[i][j] + C[j][i]) * qhp[j];
            Hqpp +=  H[i][j] * qhpp[j];
            CTqp +=  C[j][i] * qhp[j];
        }
        php[i]  = Hdqp + Hqpp;
        taut[i] = CTqp - D[i] * qhp[i] - G[i] + in.tau[i];
    }

    EnterCriticalSection(&m_cs);
    for (int i = 0; i < 3; i++)
    {
        // (3.38) for the local robot, (3.39) for the remote one.
        double nu = (m_role == Local) ? (taut[i] - php[i])
                                      : (php[i]  - taut[i]);

        // tauhat' = K (nu - tauhat + ubar), with ubar = -Ku sign(tauhat - nu).
        double e = nu - m_tau[i];
        m_tau[i] += m_gains.k[i]
                  * (e + m_gains.ku[i] * GeomagicModel::sat(e, RELAY_EPS))
                  * in.dt;

        tau_e[i] = m_tau[i];
    }
    LeaveCriticalSection(&m_cs);
}
