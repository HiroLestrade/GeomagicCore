#pragma once

#include "GeomagicCoreAPI.h"

/// Plain filtered finite difference — the "dirty derivative" JointController
/// already computes for the single-robot experiment, where the PID uses it and
/// behaves well on this hardware.
///
///   raw = (q - q_prev) / dt
///   v1 += lambda * (raw - v1) * dt
///   v2 += lambda * (v1  - v2) * dt        <- velocity output
///
/// Two cascaded poles, not one. With a single pole |v/q| flattens out at lambda
/// above the corner, so the velocity term keeps full authority at frequencies
/// where it already lags 90 degrees and therefore acts as negative stiffness --
/// measured, that moved the limit cycle from 25 Hz to 43 Hz rather than
/// removing it. The second pole rolls it off as 1/omega, which at lambda = 30
/// gives BOTH more dissipation at 2 Hz (0.60 against 0.39) and three times less
/// gain at 43 Hz than a single pole at lambda = 10.
///
/// It offers no finite-time convergence guarantee, which is the whole point of
/// the Levant differentiator of Section 3.1.1. What it also has no trace of is
/// a resonance: real poles only, so nothing inside it can ring.
///
/// That matters here because the discretised Levant differentiator at T = 2 ms
/// does ring: its mu_k*M terms form a mode at 2.93*M rad/s with damping 0.21,
/// and a recorded run put the entire energy of qhat' at that frequency (25 Hz),
/// at an rms of 2800 deg/s against a true joint speed of a few tens. See
/// LevantDifferentiator for the trade.
class GEOMAGICCORE_API DirtyDifferentiator
{
public:
    explicit DirtyDifferentiator(double lambda = 30.0);

    /// Corner of the first-order filter, in rad/s.
    void setLambda(double lambda);

    /// Discards the internal state; the next update() re-seeds it from q.
    void reset();

    /// One step of period dt. qpp may be NULL.
    void update(const double q[3], double dt, double qp[3], double qpp[3]);

private:
    double m_lambda;
    bool   m_first;
    double m_qPrev[3];
    double m_v1[3];     // first pole
    double m_v2[3];     // second pole -- the velocity output
    double m_a1[3];     // acceleration estimate
};
