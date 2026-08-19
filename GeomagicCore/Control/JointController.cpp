#include "stdafx.h"
#include "JointController.h"

#include <mmsystem.h>

struct JointControllerImpl
{
    MMRESULT timerId = 0;
};

JointController::JointController(GeomagicDevice& device, double sampleTime)
    : m_device(device)
    , m_T(sampleTime)
    , m_lamfilt(10.0)
    , m_ctrl(NULL)
    , m_traj(NULL)
    , m_estimator(NULL)
    , m_tf(0.0)
    , m_tini(0.0)
    , m_firstCall(true)
    , m_completed(false)
    , m_impl(new JointControllerImpl())
    , m_tickCb(NULL)
    , m_tickUserData(NULL)
{
    for (int i = 0; i < 3; i++)
    {
        m_qf[i] = m_q_1[i] = m_qpf[i] = m_qppf[i] = 0.0;
        m_tauE[i] = 0.0;
    }
}

JointController::~JointController()
{
    stop();
    delete m_impl;
}

void JointController::setController(IController* ctrl)
{
    m_ctrl = ctrl;
}

void JointController::setTrajectory(ITrajectory* traj)
{
    m_traj = traj;
}

void JointController::setEstimator(IEstimator* est)
{
    m_estimator = est;
}

void JointController::getLastEstimate(double tau_e[3]) const
{
    for (int i = 0; i < 3; i++)
        tau_e[i] = m_tauE[i];
}

void JointController::setTickCallback(TickCallback cb, void* userData)
{
    m_tickCb       = cb;
    m_tickUserData = userData;
}

bool JointController::isRunning() const
{
    return m_impl->timerId != 0;
}

void JointController::moveTo(const double qf[3], double tf)
{
    stop();

    for (int i = 0; i < 3; i++)
        m_qf[i] = qf[i];
    m_tf        = tf;
    m_firstCall = true;
    m_completed = false;

    if (m_ctrl)
        m_ctrl->reset();

    if (m_estimator)
        m_estimator->reset();

    m_impl->timerId = timeSetEvent((UINT)(m_T * 1000), 0, timerCallback, (DWORD_PTR)this, TIME_PERIODIC);
}

void JointController::start()
{
    stop();

    m_tf        = 1e9;
    m_firstCall = true;
    m_completed = false;

    if (m_ctrl)      m_ctrl->reset();
    if (m_estimator) m_estimator->reset();

    m_impl->timerId = timeSetEvent((UINT)(m_T * 1000), 0, timerCallback, (DWORD_PTR)this, TIME_PERIODIC);
}

void JointController::stop()
{
    if (m_impl->timerId != 0)
    {
        timeKillEvent(m_impl->timerId);
        m_impl->timerId = 0;
    }
    const double zero[3] = { 0.0, 0.0, 0.0 };
    m_device.setTorques(zero);
}

void CALLBACK JointController::timerCallback(UINT uID, UINT uMsg, DWORD_PTR dwUser, DWORD_PTR dw1, DWORD_PTR dw2)
{
    JointController* pCtrl = reinterpret_cast<JointController*>(dwUser);
    pCtrl->tick();
}

void JointController::tick()
{
    double q[3];
    m_device.getJointAngles(q);

    if (m_firstCall)
    {
        m_tini = (double)timeGetTime();
        if (m_traj)
            m_traj->init(q, m_qf, m_tf);
        for (int i = 0; i < 3; i++)
        {
            m_q_1[i]  = q[i];
            m_qpf[i]  = 0.0;
            m_qppf[i] = 0.0;
        }
        m_firstCall = false;
    }

    double t = ((double)timeGetTime() - m_tini) / 1000.0;

    ControlInput in;
    in.t  = t;
    in.dt = m_T;

    double qd[3]   = { 0.0, 0.0, 0.0 };
    double qpd[3]  = { 0.0, 0.0, 0.0 };
    double qppd[3] = { 0.0, 0.0, 0.0 };
    if (m_traj)
        m_traj->evaluate(t, qd, qpd, qppd);

    for (int i = 0; i < 3; i++)
    {
        double qp    = (q[i] - m_q_1[i]) / m_T;
        double qpfp  = m_lamfilt * (qp      - m_qpf[i]);
        double qppfp = m_lamfilt * (qpfp    - m_qppf[i]);

        m_qpf[i]  += qpfp  * m_T;
        m_qppf[i] += qppfp * m_T;
        m_q_1[i]   = q[i];

        in.q[i]    = q[i];
        in.qd[i]   = qd[i];
        in.qdp[i]  = qpd[i];
        in.qdpp[i] = qppd[i];
        in.qpf[i]  = m_qpf[i];
        in.qppf[i] = m_qppf[i];
    }

    double taus[3] = { 0.0, 0.0, 0.0 };
    if (m_ctrl)
        m_ctrl->compute(in, taus);

    m_device.setTorques(taus);

    if (m_estimator)
    {
        EstimatorInput ei;
        ei.t  = t;
        ei.dt = m_T;
        for (int i = 0; i < 3; i++)
        {
            ei.q[i]    = q[i];
            ei.qpf[i]  = m_qpf[i];
            ei.qppf[i] = m_qppf[i];
            // The model torques are N-m actually exerted by the motors, so the
            // estimator must subtract the applied torque, not the commanded one.
            ei.tau[i]  = GeomagicDevice::appliedTorque(taus[i]);
        }
        m_estimator->estimate(ei, m_tauE);
    }

    if (m_tickCb)
    {
        TickData td;
        td.t = t;
        for (int i = 0; i < 3; i++)
        {
            td.q[i]    = q[i];
            td.taus[i] = taus[i];
            td.qpf[i]  = m_qpf[i];
            td.qppf[i] = m_qppf[i];
            td.qd[i]   = qd[i];
            td.qdp[i]  = qpd[i];
            td.qdpp[i] = qppd[i];
        }
        m_tickCb(td, m_tickUserData);
    }

    if (!m_completed && t > m_tf)
        m_completed = true;
}
