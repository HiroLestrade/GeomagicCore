#pragma once

#include "GeomagicCoreAPI.h"

/// Sliding-mode exact differentiator of Levant & Livne, as used for the
/// velocity estimator of Section 3.1.1 in Guajardo, "Force Estimation for
/// Bilateral Teleoperation of Robot Manipulators with Time Varying Delays".
/// Applied element-wise to a 3-joint vector.
///
/// Order 3 (withAcceleration = true), Eqs. (3.23)-(3.30): from q_i it produces
/// the velocity estimate qhat'_i (3.29) and the acceleration estimate
/// qhat''_i (3.30).
///
/// Order 2 (withAcceleration = false), Eqs. (3.18)-(3.22): from the delayed
/// position q_di it produces the reference-velocity estimate qhat'_di (3.22).
/// The first stage uses the |s|^(1/2) / L^(1/2) pair of the standard two-state
/// Levant differentiator. Eq. (3.19) as printed carries the |s|^(2/3) /
/// L^(1/3) pair, which belongs to the *first* stage of the three-state form of
/// (3.24) and is inconsistent with a two-state design.
///
/// L and M are the bounds of Assumption 3.1: L bounds the highest derivative
/// being reconstructed, and M bounds |L'|/L, Eqs. (3.46)-(3.47). The mu_k*M
/// terms exist only to track a time-varying L. Here L is a constant, so L' = 0
/// and M = 0 satisfies the assumption — which is the default, and it matters:
/// a non-zero M turns the differentiator into a lightly damped resonator
/// (zeta = 0.21 at 2.93*M rad/s, independent of L), and that mode sits inside
/// the torque loop when the estimate feeds a controller.
class GEOMAGICCORE_API LevantDifferentiator
{
public:
    explicit LevantDifferentiator(bool withAcceleration);

    /// L: bound on the highest derivative (|q'''| for order 3, |q''| for
    /// order 2). M: bound on |L'|/L; leave at 0 for a constant L.
    void setBounds(double L, double M);

    /// Discards the internal states; the next update() re-seeds them from q.
    void reset();

    /// One explicit-Euler step of period dt.
    /// qpp may be NULL, and is always NULL-safe for the order-2 form.
    void update(const double q[3], double dt, double qp[3], double qpp[3]);

private:
    const bool m_withAcc;
    bool       m_first;
    double     m_L;
    double     m_M;
    double     m_L13;     // L^(1/3), precomputed
    double     m_L12;     // L^(1/2), precomputed
    double     m_z0[3];   // zeta_ik0 — position state
    double     m_z1[3];   // zeta_ik1 — velocity state
    double     m_z2[3];   // zeta_ik2 — acceleration state (order 3 only)
};
