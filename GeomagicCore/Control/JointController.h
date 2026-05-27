#pragma once

#include "GeomagicCoreAPI.h"
#include "GeomagicDevice.h"
#include "IController.h"
#include "ITrajectory.h"
#include "IEstimator.h"

// Datos de cada iteracion del controlador, expuestos al callback de registro.
struct TickData
{
    double t;
    double q[3];
    double taus[3];
    double qpf[3];
    double qppf[3];
    double qd[3];
    double qdp[3];
    double qdpp[3];
};

typedef void (*TickCallback)(const TickData& data, void* userData);

class JointControllerImpl;

class GEOMAGICCORE_API JointController
{
public:
    JointController(GeomagicDevice& device, double sampleTime = 0.002);
    ~JointController();

    // Sets the controller that computes torques each tick.
    // The caller owns the pointer; JointController does not delete it.
    void setController(IController* ctrl);

    // Sets the trajectory that generates the reference each tick.
    // The caller owns the pointer; JointController does not delete it.
    void setTrajectory(ITrajectory* traj);

    // Sets the external-torque estimator invoked after each controller tick.
    // The caller owns the pointer; JointController does not delete it.
    // Pass nullptr to disable estimation.
    void setEstimator(IEstimator* est);

    // Copies the last computed external-torque estimate into tau_e[3].
    // All zeros if no estimator is set or no tick has run yet.
    void getLastEstimate(double tau_e[3]) const;

    // Starts a motion to qf (radians) in tf seconds.
    // Calls ctrl->reset() and stops any motion already in progress.
    void moveTo(const double qf[3], double tf);

    // Starts the control loop without a trajectory. Runs until stop() is called.
    void start();

    // Stops the current motion immediately and zeroes torques.
    void stop();

    // Registra un callback invocado al final de cada iteracion del controlador.
    // Pasar cb=NULL para desactivar. userData se reenvía sin modificar.
    void setTickCallback(TickCallback cb, void* userData);

    bool isRunning()   const;
    bool isCompleted() const { return m_completed; }

    // Devuelve el valor de timeGetTime() capturado en el primer tick (ms).
    // Cero si el movimiento aún no ha iniciado su primer tick.
    double getMotionStartTime() const { return m_tini; }

private:
    static void CALLBACK timerCallback(UINT uID, UINT uMsg, DWORD_PTR dwUser, DWORD_PTR dw1, DWORD_PTR dw2);
    void tick();

    GeomagicDevice& m_device;
    const double    m_T;
    const double    m_lamfilt;

    IController*  m_ctrl;
    ITrajectory*  m_traj;
    IEstimator*   m_estimator;
    double        m_tauE[3];

    double   m_qf[3];
    double   m_tf;

    // Filter state
    double   m_q_1[3];
    double   m_qpf[3];
    double   m_qppf[3];

    double               m_tini;
    bool                 m_firstCall;
    bool                 m_completed;
    JointControllerImpl* m_impl;
    TickCallback         m_tickCb;
    void*                m_tickUserData;
};
