#include "stdafx.h"
#include "DirectEstimation.h"

#include <cmath>

namespace
{
    // ── Dynamic model parameters, Table A.2 (least-squares identification) ──
    const double PI1 = 0.00453641;    // m2c2^2*lc2^2 + m3*a2^2 + I2
    const double PI2 = 0.000341864;   // m3*a2*lc3
    const double PI3 = 0.004503919;   // m3*lc3^2 + I3
    const double PI4 = 0.001373760;   // cf1 (viscous friction, joint 1)
    const double PI5 = 0.001188021;   // cf2 (viscous friction, joint 2)
    const double PI6 = 0.000553657;   // cf3 (viscous friction, joint 3)
    const double PI7 = 0.004948273;   // m2*lc2
    const double PI8 = 0.012955526;   // m3*lc3

    const double GRAV = 9.81;         // gravity acceleration (m/s^2)

    // ── Effective parameters identified on this unit (2026-08-11) ──────────
    // Gravity: least-squares fit over 9 static poses (tau_cmd vs pose). They
    // are EFFECTIVE values: they absorb the motor-gain error, so g(q) matches
    // the torque actually commanded at rest (rms 0.02 N-m). The table values
    // PI7/PI8 above stay in use for the inertial/Coriolis terms only.
    const double PI7G = 0.007421;     // effective m2*lc2  (table: 0.004948273)
    const double PI8G = 0.015879;     // effective m3*lc3  (table: 0.012955526)

    // Coulomb friction (not in the Table A.2 model): per-direction median fit
    // of the motion residual. Joint 1 did not move in the ID run -> left 0.
    const double TAUC[3] = { 0.0, 0.036, 0.035 };  // N-m
    const double QP_EPS  = 0.05;                   // rad/s, smooth sign() width

    // DH link lengths, Table A.1
    const double A2 = 0.145;          // a2 (m)
    const double A3 = 0.135;          // a3 (m)

    // ── Levant differentiator gains, Eqs. (65)-(66), tuning of Section 4 ──
    // lambda_i2 = 2, lambda_i1 = 1.5, lambda_i0 = 1.1
    // mu_i2 = 4, mu_i1 = 3, mu_i0 = 2, M_i = 50, L_i = 1, for i = 1,2,3.
    const double LAM2 = 2.0;
    const double LAM1 = 1.5;
    const double LAM0 = 1.1;
    const double MU2  = 4.0;
    const double MU1  = 3.0;
    const double MU0  = 2.0;
    const double MI   = 50.0;
    const double LI   = 1.0;

    double sgn(double x)
    {
        return (x > 0.0) - (x < 0.0);
    }
}

DirectEstimation::DirectEstimation()
{
    reset();
}

void DirectEstimation::reset()
{
    m_first = true;
    for (int i = 0; i < 3; i++)
    {
        m_x0[i] = m_x1[i] = m_x2[i] = 0.0;
        m_tauF[i] = 0.0;
        m_F[i] = 0.0;
    }
}

void DirectEstimation::getForce(double F[3]) const
{
    for (int i = 0; i < 3; i++)
        F[i] = m_F[i];
}

// Exact differentiator of Section 3.9, Eqs. (65)-(66) (Levant & Livne):
//
//   s_i0 = x_i0 - q_i
//   x'_i0 = v_i0 = -lam2*L^(1/3)*|s_i0|^(2/3)*sign(s_i0) - mu2*M*s_i0 + x_i1
//   s_i1 = x_i1 - v_i0
//   x'_i1 = v_i1 = -lam1*L^(1/2)*|s_i1|^(1/2)*sign(s_i1) - mu1*M*s_i1 + x_i2
//   s_i2 = x_i2 - v_i1
//   x'_i2 =        -lam0*L*sign(s_i2)                    - mu0*M*s_i2
//
// with qp_i = x_i1 (Eq. 69) and qpp_i = x_i2 (Eq. 70).
void DirectEstimation::differentiate(const double q[3], double dt,
                                     double qp[3], double qpp[3])
{
    if (m_first)
    {
        for (int i = 0; i < 3; i++)
        {
            m_x0[i] = q[i];
            m_x1[i] = 0.0;
            m_x2[i] = 0.0;
        }
        m_first = false;
    }

    for (int i = 0; i < 3; i++)
    {
        double s0 = m_x0[i] - q[i];
        double v0 = -LAM2 * pow(LI, 1.0 / 3.0) * pow(fabs(s0), 2.0 / 3.0) * sgn(s0)
                    - MU2 * MI * s0 + m_x1[i];

        double s1 = m_x1[i] - v0;
        double v1 = -LAM1 * sqrt(LI) * sqrt(fabs(s1)) * sgn(s1)
                    - MU1 * MI * s1 + m_x2[i];

        double s2 = m_x2[i] - v1;
        double v2 = -LAM0 * LI * sgn(s2) - MU0 * MI * s2;

        m_x0[i] += v0 * dt;
        m_x1[i] += v1 * dt;
        m_x2[i] += v2 * dt;

        qp[i]  = m_x1[i];
        qpp[i] = m_x2[i];
    }
}

// Dynamic model of Appendix A: inertia matrix H(q) (A.1), gravity vector g(q)
// (A.2) and Coriolis matrix C(q,qp), in terms of the parameters of Table A.2.
void DirectEstimation::dynamics(const double q[3], const double qp[3],
                                double H[3][3], double C[3][3], double G[3])
{
    double c2  = cos(q[1]),        s2  = sin(q[1]);
    double c3  = cos(q[2]),        s3  = sin(q[2]);
    double c23 = cos(q[1] + q[2]), s23 = sin(q[1] + q[2]);

    // H(q), Eq. (A.1)
    H[0][0] = c2 * c2 * PI1 + c2 * c23 * PI2 + s23 * s23 * PI3;
    H[0][1] = 0.0;
    H[0][2] = 0.0;
    H[1][0] = 0.0;
    H[1][1] = PI1 + 2.0 * c3 * PI2 + PI3;
    H[1][2] = c3 * PI2 + PI3;
    H[2][0] = 0.0;
    H[2][1] = c3 * PI2 + PI3;
    H[2][2] = PI3;

    // g(q), Eq. (A.2), with the effective gravity parameters of this unit
    G[0] = 0.0;
    G[1] = GRAV * (c2 * PI7G + c23 * PI8G);
    G[2] = GRAV * c23 * PI8G;

    // C(q,qp) elements ce11..ce33
    C[0][0] = -c2 * s2 * qp[1] * PI1
              - 0.5 * (c2 * s23 * (qp[1] + qp[2]) + s2 * c23 * qp[1]) * PI2
              + c23 * s23 * (qp[1] + qp[2]) * PI3;
    C[0][1] = -c2 * s2 * qp[0] * PI1
              - 0.5 * (s2 * c23 + c2 * s23) * qp[0] * PI2
              + s23 * c23 * qp[0] * PI3;
    C[0][2] = -0.5 * c2 * s23 * qp[0] * PI2 + c23 * s23 * qp[0] * PI3;
    C[1][0] =  c2 * s2 * qp[0] * PI1
              + 0.5 * (s2 * c23 + c2 * s23) * qp[0] * PI2
              - s23 * c23 * qp[0] * PI3;
    C[1][1] = -s3 * qp[2] * PI2;
    C[1][2] = -s3 * (qp[1] + qp[2]) * PI2;
    C[2][0] =  0.5 * c2 * s23 * qp[0] * PI2 - c23 * s23 * qp[0] * PI3;
    C[2][1] =  s3 * qp[1] * PI2;
    C[2][2] =  0.0;
}

// Analytic Jacobian of Appendix A1.
void DirectEstimation::jacobian(const double q[3], double J[3][3])
{
    double c1  = cos(q[0]),        s1  = sin(q[0]);
    double c2  = cos(q[1]),        s2  = sin(q[1]);
    double c23 = cos(q[1] + q[2]), s23 = sin(q[1] + q[2]);

    double r = A2 * c2 + A3 * c23;   // horizontal reach
    double h = A2 * s2 + A3 * s23;   // height

    J[0][0] = -r * s1;   J[0][1] = -c1 * h;   J[0][2] = -A3 * c1 * s23;
    J[1][0] =  r * c1;   J[1][1] = -s1 * h;   J[1][2] = -A3 * s1 * s23;
    J[2][0] =  0.0;      J[2][1] =  r;        J[2][2] =  A3 * c23;
}

void DirectEstimation::estimate(const EstimatorInput& in, double tau_e[3])
{
    // Velocities/accelerations from the exact differentiator (Section 3.9),
    // instead of the dirty-derivative filter of the control loop.
    double qp[3], qpp[3];
    differentiate(in.q, in.dt, qp, qpp);

    double H[3][3], C[3][3], G[3];
    dynamics(in.q, qp, H, C, G);

    // Eq. (10): tau_e = H*qpp + C*qp + tau_f(qp) + g - tau
    // tau_f = viscous (Table A.2) + Coulomb (identified), smooth sign to avoid
    // chatter around qp = 0.
    const double cf[3] = { PI4, PI5, PI6 };
    for (int i = 0; i < 3; i++)
    {
        double Hqpp = 0.0;
        double Cqp  = 0.0;
        for (int j = 0; j < 3; j++)
        {
            Hqpp += H[i][j] * qpp[j];
            Cqp  += C[i][j] * qp[j];
        }
        double s = qp[i] / QP_EPS;
        if (s >  1.0) s =  1.0;
        if (s < -1.0) s = -1.0;
        tau_e[i] = Hqpp + Cqp + cf[i] * qp[i] + TAUC[i] * s + G[i] - in.tau[i];
    }

    // One-pole low-pass (fc = 8 Hz) on tau_e: the loop runs at ~1 kHz but the
    // UI samples at ~20 Hz, so the raw estimate aliases differentiator noise.
    const double RC    = 1.0 / (2.0 * 3.14159265358979 * 8.0);
    const double alpha = in.dt / (in.dt + RC);
    for (int i = 0; i < 3; i++)
    {
        m_tauF[i] += alpha * (tau_e[i] - m_tauF[i]);
        tau_e[i]   = m_tauF[i];
    }

    // Cartesian force (Assumption 4): F_e = J^-T(q) * tau_e,
    // i.e. the solution of J^T * F = tau_e.
    double J[3][3];
    jacobian(in.q, J);

    double JT[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            JT[i][j] = J[j][i];

    double det = JT[0][0] * (JT[1][1] * JT[2][2] - JT[1][2] * JT[2][1])
               - JT[0][1] * (JT[1][0] * JT[2][2] - JT[1][2] * JT[2][0])
               + JT[0][2] * (JT[1][0] * JT[2][1] - JT[1][1] * JT[2][0]);

    if (fabs(det) > 1e-9)
    {
        double inv[3][3];
        inv[0][0] =  (JT[1][1] * JT[2][2] - JT[1][2] * JT[2][1]) / det;
        inv[0][1] = -(JT[0][1] * JT[2][2] - JT[0][2] * JT[2][1]) / det;
        inv[0][2] =  (JT[0][1] * JT[1][2] - JT[0][2] * JT[1][1]) / det;
        inv[1][0] = -(JT[1][0] * JT[2][2] - JT[1][2] * JT[2][0]) / det;
        inv[1][1] =  (JT[0][0] * JT[2][2] - JT[0][2] * JT[2][0]) / det;
        inv[1][2] = -(JT[0][0] * JT[1][2] - JT[0][2] * JT[1][0]) / det;
        inv[2][0] =  (JT[1][0] * JT[2][1] - JT[1][1] * JT[2][0]) / det;
        inv[2][1] = -(JT[0][0] * JT[2][1] - JT[0][1] * JT[2][0]) / det;
        inv[2][2] =  (JT[0][0] * JT[1][1] - JT[0][1] * JT[1][0]) / det;

        for (int i = 0; i < 3; i++)
            m_F[i] = inv[i][0] * tau_e[0] + inv[i][1] * tau_e[1] + inv[i][2] * tau_e[2];
    }
    // Near a singularity the last valid force estimate is kept.
}
