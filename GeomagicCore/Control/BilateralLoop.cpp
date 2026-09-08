#include "stdafx.h"
#include "BilateralLoop.h"
#include "GeomagicDevice.h"

#include <mmsystem.h>

struct BilateralLoopImpl
{
    MMRESULT timerId          = 0;
    bool     timerPeriodBegun = false;
};

BilateralLoop::BilateralLoop(GeomagicDevice& local, GeomagicDevice& remote,
                             double sampleTime)
    : m_deviceL(local)
    , m_deviceR(remote)
    , m_T(sampleTime)
    , m_ctrlL(BilateralController::Local)
    , m_ctrlR(BilateralController::Remote)
    , m_estL(MomentumEstimator::Local)
    , m_estR(MomentumEstimator::Remote)
    , m_diffL(true)
    , m_diffR(true)
    , m_diffDL(false)
    , m_diffDR(false)
    , m_source(Dirty)
    , m_lamOwn(1.0)
    , m_lamPeer(0.7)
    , m_tini(0.0)
    , m_firstCall(true)
    , m_log(new double[(size_t)LogCapacity * LogStride])
    , m_logRows(0)
    , m_impl(new BilateralLoopImpl())
{
    for (int i = 0; i < 3; i++)
    {
        m_tauHatL[i] = m_tauHatR[i] = 0.0;
        m_vfL[i] = m_vfR[i] = m_afL[i] = m_afR[i] = m_dvfL[i] = m_dvfR[i] = 0.0;
    }
}

void BilateralLoop::setVelocitySource(VelocitySource source)
{
    m_source = source;
}

void BilateralLoop::setDirtyLambda(double lambda)
{
    m_dirtyL.setLambda(lambda);
    m_dirtyR.setLambda(lambda);
    m_dirtyDL.setLambda(lambda);
    m_dirtyDR.setLambda(lambda);
}

void BilateralLoop::setVelocityFilter(double lambdaOwn, double lambdaPeer)
{
    m_lamOwn  = (lambdaOwn  > 0.0) ? lambdaOwn  : 0.0;
    m_lamPeer = (lambdaPeer > 0.0) ? lambdaPeer : 0.0;
}

BilateralLoop::~BilateralLoop()
{
    stop();
    delete[] m_log;
    delete m_impl;
}

int BilateralLoop::copyLog(double* dest, int maxRows) const
{
    int rows = (m_logRows < maxRows) ? m_logRows : maxRows;
    for (int i = 0; i < rows * LogStride; i++)
        dest[i] = m_log[i];
    return rows;
}

bool BilateralLoop::isRunning() const
{
    return m_impl->timerId != 0;
}

void BilateralLoop::setLocalDifferentiatorBounds(double L, double M)
{
    m_diffL.setBounds(L, M);
    m_diffDL.setBounds(L, M);
}

void BilateralLoop::setRemoteDifferentiatorBounds(double L, double M)
{
    m_diffR.setBounds(L, M);
    m_diffDR.setBounds(L, M);
}

void BilateralLoop::start()
{
    stop();

    m_ctrlL.reset();
    m_ctrlR.reset();
    m_estL.reset();
    m_estR.reset();
    m_diffL.reset();
    m_diffR.reset();
    m_diffDL.reset();
    m_diffDR.reset();
    m_dirtyL.reset();
    m_dirtyR.reset();
    m_dirtyDL.reset();
    m_dirtyDR.reset();
    for (int i = 0; i < 3; i++)
    {
        m_tauHatL[i] = m_tauHatR[i] = 0.0;
        m_vfL[i] = m_vfR[i] = m_afL[i] = m_afR[i] = m_dvfL[i] = m_dvfR[i] = 0.0;
    }

    m_firstCall = true;
    m_logRows   = 0;

    // The reference raises the system timer resolution before arming the
    // timer. Without it the multimedia timer period drifts well past the 2 ms
    // the loop assumes when it integrates.
    if (timeBeginPeriod(1) == TIMERR_NOERROR)
        m_impl->timerPeriodBegun = true;

    m_impl->timerId = timeSetEvent((UINT)(m_T * 1000.0), 0, timerCallback,
                                   (DWORD_PTR)this, TIME_PERIODIC);
}

void BilateralLoop::stop()
{
    if (m_impl->timerId != 0)
    {
        timeKillEvent(m_impl->timerId);
        m_impl->timerId = 0;
    }

    if (m_impl->timerPeriodBegun)
    {
        timeEndPeriod(1);
        m_impl->timerPeriodBegun = false;
    }

    const double zero[3] = { 0.0, 0.0, 0.0 };
    m_deviceL.setTorques(zero);
    m_deviceR.setTorques(zero);
}

void CALLBACK BilateralLoop::timerCallback(UINT uID, UINT uMsg, DWORD_PTR dwUser,
                                           DWORD_PTR dw1, DWORD_PTR dw2)
{
    reinterpret_cast<BilateralLoop*>(dwUser)->tick();
}

void BilateralLoop::tick()
{
    // 1. One snapshot: both positions read back to back, before anything is
    //    computed from either of them.
    double qL[3], qR[3];
    m_deviceL.getJointAngles(qL);
    m_deviceR.getJointAngles(qR);

    if (m_firstCall)
    {
        m_tini      = (double)timeGetTime();
        m_firstCall = false;
    }
    const double t = ((double)timeGetTime() - m_tini) / 1000.0;

    // 2. Differentiators — once per robot. qhpL/qhppL go to BOTH the local
    //    controller and the local estimator; likewise on the remote side.
    double qhpL[3], qhppL[3], qhpR[3], qhppR[3];
    double qdhpL[3], qdhpR[3];
    if (m_source == Levant)
    {
        m_diffL.update(qL, m_T, qhpL, qhppL);   // qhat'_l, qhat''_l  (3.29)/(3.30)
        m_diffR.update(qR, m_T, qhpR, qhppR);   // qhat'_r, qhat''_r
        m_diffDL.update(qR, m_T, qdhpL, NULL);  // qhat'_dl from q_r  (3.22)
        m_diffDR.update(qL, m_T, qdhpR, NULL);  // qhat'_dr from q_l
    }
    else
    {
        m_dirtyL.update(qL, m_T, qhpL, qhppL);
        m_dirtyR.update(qR, m_T, qhpR, qhppR);
        m_dirtyDL.update(qR, m_T, qdhpL, NULL);
        m_dirtyDR.update(qL, m_T, qdhpR, NULL);
    }

    // Keep the unfiltered estimates for the log: comparing them against the
    // filtered ones is what tells whether a ripple starts in the differentiator
    // or in the arm itself.
    double rawVL[3], rawVR[3];
    for (int i = 0; i < 3; i++) { rawVL[i] = qhpL[i]; rawVR[i] = qhpR[i]; }

    // Low-pass, as the reference does. Everything downstream — the control law
    // and the estimator — sees the filtered signals, never the raw ones.
    for (int i = 0; i < 3; i++)
    {
        m_vfL[i]  += m_lamOwn  * (qhpL[i]  - m_vfL[i])  * m_T;
        m_vfR[i]  += m_lamOwn  * (qhpR[i]  - m_vfR[i])  * m_T;
        m_afL[i]  += m_lamOwn  * (qhppL[i] - m_afL[i])  * m_T;
        m_afR[i]  += m_lamOwn  * (qhppR[i] - m_afR[i])  * m_T;
        m_dvfL[i] += m_lamPeer * (qdhpL[i] - m_dvfL[i]) * m_T;
        m_dvfR[i] += m_lamPeer * (qdhpR[i] - m_dvfR[i]) * m_T;
    }
    if (m_source == Levant && m_lamOwn > 0.0)
    {
        for (int i = 0; i < 3; i++)
        {
            qhpL[i] = m_vfL[i];  qhppL[i] = m_afL[i];
            qhpR[i] = m_vfR[i];  qhppR[i] = m_afR[i];
        }
    }
    if (m_source == Levant && m_lamPeer > 0.0)
    {
        for (int i = 0; i < 3; i++)
        {
            qdhpL[i] = m_dvfL[i];
            qdhpR[i] = m_dvfR[i];
        }
    }

    ControlInput inL, inR;
    inL.t = inR.t = t;
    inL.dt = inR.dt = m_T;
    for (int i = 0; i < 3; i++)
    {
        inL.q[i] = qL[i];
        inR.q[i] = qR[i];
        inL.qpf[i]  = qhpL[i];
        inR.qpf[i]  = qhpR[i];
        inL.qppf[i] = qhppL[i];
        inR.qppf[i] = qhppR[i];
        // The bilateral law takes its reference from the channel, not from a
        // trajectory.
        inL.qd[i]  = inR.qd[i]  = 0.0;
        inL.qdp[i] = inR.qdp[i] = 0.0;
        inL.qdpp[i] = inR.qdpp[i] = 0.0;
    }

    // 3. Channel: each side gets the peer position and velocity from this
    //    snapshot, and the torque estimates from the previous tick — the
    //    deterministic break.
    m_ctrlL.setReference(qR, qdhpL, m_tauHatL, m_tauHatR);
    m_ctrlR.setReference(qL, qdhpR, m_tauHatR, m_tauHatL);

    double tauL[3] = { 0.0, 0.0, 0.0 };
    double tauR[3] = { 0.0, 0.0, 0.0 };
    m_ctrlL.compute(inL, tauL);
    m_ctrlR.compute(inR, tauR);

    // 4. Apply both, so the two robots are commanded from the same instant.
    m_deviceL.setTorques(tauL);
    m_deviceR.setTorques(tauR);

    // 5. Estimators, with the torque actually applied — the model torques of
    //    (3.37) must be matched against what the motors exert, not against the
    //    commanded value before saturation — and with the same velocity
    //    estimate the controller just used.
    EstimatorInput eiL, eiR;
    eiL.t = eiR.t = t;
    eiL.dt = eiR.dt = m_T;
    for (int i = 0; i < 3; i++)
    {
        eiL.q[i] = qL[i];
        eiR.q[i] = qR[i];
        eiL.qpf[i]  = qhpL[i];
        eiR.qpf[i]  = qhpR[i];
        eiL.qppf[i] = qhppL[i];
        eiR.qppf[i] = qhppR[i];
        eiL.tau[i] = GeomagicDevice::appliedTorque(tauL[i]);
        eiR.tau[i] = GeomagicDevice::appliedTorque(tauR[i]);
    }

    m_estL.estimate(eiL, m_tauHatL);
    m_estR.estimate(eiR, m_tauHatR);

    // 6. Log. qhpL/qhpR were overwritten by the filter in step 2, so the raw
    //    estimates are re-read from the differentiator states through the
    //    values captured before filtering.
    if (m_logRows < LogCapacity)
    {
        double* row = m_log + (size_t)m_logRows * LogStride;
        int k = 0;
        row[k++] = t;
        for (int i = 0; i < 3; i++) row[k++] = qL[i];
        for (int i = 0; i < 3; i++) row[k++] = qR[i];
        for (int i = 0; i < 3; i++) row[k++] = rawVL[i];
        for (int i = 0; i < 3; i++) row[k++] = rawVR[i];
        for (int i = 0; i < 3; i++) row[k++] = qhpL[i];
        for (int i = 0; i < 3; i++) row[k++] = qhpR[i];
        for (int i = 0; i < 3; i++) row[k++] = tauL[i];
        for (int i = 0; i < 3; i++) row[k++] = tauR[i];
        m_logRows++;
    }
}
