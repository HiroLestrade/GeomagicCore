#pragma once

#include "GeomagicCoreAPI.h"
#include "BilateralController.h"
#include "MomentumEstimator.h"
#include "LevantDifferentiator.h"
#include "DirtyDifferentiator.h"

class GeomagicDevice;
struct BilateralLoopImpl;

/// Single control loop for the bilateral pair, mirroring the structure of the
/// reference implementation used for the thesis experiments (one multimedia
/// timer whose callback computes both robots).
///
/// Every tick, in this order:
///
///   1. read q_l and q_r — ONE snapshot, both from the same instant;
///   2. run the differentiators: per robot, one order-3 on its own position
///      giving qhat'_i and qhat''_i, and one order-2 on the peer position
///      giving qhat'_di, and low-pass every one of those estimates;
///   3. hand each controller the peer position, the peer velocity estimate and
///      the torque estimates of the PREVIOUS tick, then compute both laws;
///   4. apply both torques;
///   5. run both estimators with the torques just applied, and with the SAME
///      qhat'_i / qhat''_i the controller used.
///
/// Three properties follow from doing it this way, and none survives a design
/// where each robot owns its own timer and each block its own differentiator:
///
///   - The exchange break is deterministic. tau_di of (3.9) is exactly one
///     sample old on every tick. With one timer per robot it varies between
///     zero and two samples, and the two timers beat against each other, so
///     the phase of that loop sweeps continuously.
///   - There is one velocity estimate per robot, not two. The control law and
///     the torque estimator are driven by the same qhat'_i, so they cannot
///     disagree, and the chatter of the differentiator enters the torque loop
///     once rather than twice.
///   - No synchronisation is needed anywhere. The controllers, estimators and
///     differentiators are only ever touched from this thread, so the exchange
///     costs no lock inside a real-time callback.
///
/// The loop owns its two controllers, two estimators and four differentiators;
/// accessors are exposed for gain setting and for reading the estimates from
/// the UI.
class GEOMAGICCORE_API BilateralLoop
{
public:
    /// local is robot i = l of (3.1), remote is i = r of (3.2).
    /// The devices must outlive the loop.
    BilateralLoop(GeomagicDevice& local, GeomagicDevice& remote,
                  double sampleTime = 0.002);
    ~BilateralLoop();

    BilateralController& localController()  { return m_ctrlL; }
    BilateralController& remoteController() { return m_ctrlR; }
    MomentumEstimator&   localEstimator()   { return m_estL; }
    MomentumEstimator&   remoteEstimator()  { return m_estR; }

    /// Where qhat' comes from.
    ///   Levant : the differentiator of Section 3.1.1, as the thesis specifies.
    ///   Dirty  : a filtered finite difference, the estimator the single-robot
    ///            experiment already runs on this hardware.
    /// A recorded run showed the Levant estimate on joint 3 sitting entirely at
    /// 25 Hz — the resonance of its own mu_k*M terms — at 2800 deg/s rms, which
    /// drove the joint-3 torque command to 2.1 N-m rms against a 1 N-m limit and
    /// kept it saturated 73% of the time. The dirty derivative on the same
    /// recording gives 30 deg/s rms and 0.34 N-m.
    enum VelocitySource { Levant, Dirty };

    /// Selects the velocity estimator. With Dirty the low-pass of
    /// setVelocityFilter() is bypassed: that estimator already carries its own
    /// first-order filter and stacking a second one only adds phase lag.
    void setVelocitySource(VelocitySource source);

    /// Corner of the dirty derivative's filter, rad/s. Ignored under Levant.
    void setDirtyLambda(double lambda);

    /// Bounds L and M of Assumption 3.1 for one robot's differentiators: the
    /// order-3 one on its own position and the order-2 one on the peer's.
    /// M is the tracking bandwidth, L the relay amplitude — see
    /// LevantDifferentiator. L = 1, M = 50 is the pairing that works on this
    /// hardware; a large L with M = 0 chatters into the torque command.
    void setLocalDifferentiatorBounds(double L, double M);
    void setRemoteDifferentiatorBounds(double L, double M);

    /// First-order low-pass on the differentiator outputs, in rad/s, before
    /// they reach the control law and the estimator. The reference
    /// implementation uses 1.0 on qhat' and qhat'' and 0.7 on qhat'_di, and it
    /// is not optional polish: with L = 1, M = 50 the raw estimate carries the
    /// lightly damped mode of the mu_k*M terms, and measured on the closed-loop
    /// position signal it comes out about nine times the true joint velocity.
    /// Passing that straight into -(Ka + Kp)*qhat' is what makes the arm ring.
    ///
    /// Note what the filter does NOT do: at 1 rad/s it also removes most of the
    /// real velocity content, so the damping term goes nearly silent and
    /// so_i collapses towards Lambda_x*dq_i. The loop that remains is close to
    /// proportional position control, and its damping comes from the arm's own
    /// friction rather than from -Ka*qhat'. Kp*Lambda_x therefore has to stay
    /// small enough not to ring against that.
    ///
    /// Pass 0 to disable a filter.
    void setVelocityFilter(double lambdaOwn, double lambdaPeer);

    /// Resets both controllers, both estimators and all four differentiators,
    /// then starts ticking. Raises the system timer resolution to 1 ms for the
    /// life of the run.
    void start();

    /// Stops the loop and zeroes the torques on both devices.
    void stop();

    bool isRunning() const;

    /// Number of doubles per logged row. Layout:
    ///   t,
    ///   qL[3], qR[3],                 measured position (rad)
    ///   vRawL[3], vRawR[3],           qhat'_i straight out of the differentiator
    ///   vFiltL[3], vFiltR[3],         qhat'_i after the low-pass, as the law sees it
    ///   tauL[3], tauR[3]              commanded torque (N-m), before saturation
    static const int LogStride = 25;

    /// Rows captured since the last start(). Capped at LogCapacity.
    int logRowCount() const { return m_logRows; }

    /// Copies up to maxRows rows into dest, which must hold
    /// maxRows * LogStride doubles. Returns the number of rows written.
    int copyLog(double* dest, int maxRows) const;

private:
    static void CALLBACK timerCallback(UINT uID, UINT uMsg, DWORD_PTR dwUser,
                                       DWORD_PTR dw1, DWORD_PTR dw2);
    void tick();

    GeomagicDevice& m_deviceL;
    GeomagicDevice& m_deviceR;
    const double    m_T;

    BilateralController m_ctrlL;
    BilateralController m_ctrlR;
    MomentumEstimator   m_estL;
    MomentumEstimator   m_estR;

    // One velocity estimate per robot, shared by its controller and its
    // estimator, plus one for each peer position. (3.23)-(3.30) and
    // (3.18)-(3.22).
    LevantDifferentiator m_diffL;    // qhat'_l, qhat''_l  from q_l
    LevantDifferentiator m_diffR;    // qhat'_r, qhat''_r  from q_r
    LevantDifferentiator m_diffDL;   // qhat'_dl           from q_r
    LevantDifferentiator m_diffDR;   // qhat'_dr           from q_l

    // Same four roles, filtered finite differences.
    VelocitySource      m_source;
    DirtyDifferentiator m_dirtyL, m_dirtyR, m_dirtyDL, m_dirtyDR;

    // Low-pass state on the differentiator outputs.
    double m_lamOwn;
    double m_lamPeer;
    double m_vfL[3],  m_vfR[3];    // qhat'_i  filtered
    double m_afL[3],  m_afR[3];    // qhat''_i filtered
    double m_dvfL[3], m_dvfR[3];   // qhat'_di filtered

    // Previous tick's estimates — the one-sample break of the channel.
    double m_tauHatL[3];
    double m_tauHatR[3];

    double m_tini;
    bool   m_firstCall;

    // Tick log, for working out what the arms are actually doing. Preallocated
    // so the control callback never allocates; it simply stops recording when
    // full. 120 s at 500 Hz.
    static const int LogCapacity = 60000;
    double* m_log;
    int     m_logRows;

    BilateralLoopImpl* m_impl;
};
