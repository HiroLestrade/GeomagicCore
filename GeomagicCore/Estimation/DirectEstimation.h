#pragma once

#include "IEstimator.h"

/// Direct estimation (DE) of external joint torques using the robot dynamic
/// model, Eq. (10) of Arteaga & Gutierrez-Giles (2023), J. Franklin Inst. 360:
///
///   tau_e = H(q)*qpp + C(q,qp)*qp + tau_f(qp) + g(q) - tau
///
/// qp and qpp are NOT taken from the control-loop filter: they are produced by
/// the exact (Levant) differentiator of Section 3.9, Eqs. (65)-(66), integrated
/// internally each tick. The dynamic model of the Phantom Touch (Appendix A,
/// Table A.2) is also embedded here, so the estimator is fully self-contained.
class GEOMAGICCORE_API DirectEstimation : public IEstimator
{
public:
    DirectEstimation();

    void reset()   override;
    void estimate(const EstimatorInput& in, double tau_e[3]) override;

    /// Copies the last Cartesian force estimate F_e = J^-T(q)*tau_e into F[3]
    /// (N, expressed in the base frame). All zeros before the first tick.
    void getForce(double F[3]) const;

private:
    // Levant exact differentiator, Section 3.9 Eqs. (65)-(66).
    // Updates the internal states and returns qp = x1, qpp = x2.
    void differentiate(const double q[3], double dt, double qp[3], double qpp[3]);

    // Dynamic model of Appendix A: H (A.1), g (A.2) and the C(q,qp) elements.
    static void dynamics(const double q[3], const double qp[3],
                         double H[3][3], double C[3][3], double G[3]);

    // Analytic Jacobian of Appendix A1; used to map tau_e to Cartesian force.
    static void jacobian(const double q[3], double J[3][3]);

    bool   m_first;      // differentiator states not yet initialized
    double m_x0[3];      // position estimate       (x_i0)
    double m_x1[3];      // velocity estimate       (x_i1)
    double m_x2[3];      // acceleration estimate   (x_i2)
    double m_tauF[3];    // low-pass filtered tau_e (anti-alias for slow consumers)
    double m_F[3];       // last Cartesian force estimate (N)
};
