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
/// being reconstructed, and M bounds |L'|/L, Eqs. (3.46)-(3.47). In the
/// discretised differentiator they do very different jobs, and the pairing
/// matters more than either value alone:
///
///   M is the tracking bandwidth. The mu_k*M terms are the linear part of the
///     differentiator; they are what follows the signal.
///   L is the relay amplitude. The last stage is -lambda_0*L*sign(s), so the
///     top state moves by lambda_0*L*T every tick whatever the input does.
///     At T = 2 ms: L = 1 gives 0.0022 per tick, L = 500 gives 1.1.
///
/// Reading Assumption 3.1 as "L constant, therefore M = 0" is correct about the
/// assumption and wrong about this implementation: it removes what tracks and
/// keeps only what chatters. The working pairing on this hardware is L = 1,
/// M = 50 — small relay, bandwidth from the linear terms. A large L with M = 0
/// puts a sawtooth straight into the torque command when the estimate feeds a
/// controller.
class GEOMAGICCORE_API LevantDifferentiator
{
public:
    explicit LevantDifferentiator(bool withAcceleration);

    /// L: relay amplitude, also the bound on the highest derivative (|q'''|
    /// for order 3, |q''| for order 2). M: tracking bandwidth, the bound on
    /// |L'|/L. See the class comment before changing either.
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
