#include "stdafx.h"
#include "GeomagicExports.h"
#include "GeomagicDevice.h"
#include "GeomagicScheduler.h"
#include "JointController.h"
#include "PIDController.h"
#include "PolyTrajectory.h"
#include "GeomagicModel.h"
#include "DirectEstimation.h"
#include "ATIForceSensor.h"

#include <cstring>

// ── Device ───────────────────────────────────────────────────────────────────

void* __cdecl GeomagicDevice_Create()
{
    return new GeomagicDevice();
}

void __cdecl GeomagicDevice_Destroy(void* device)
{
    delete static_cast<GeomagicDevice*>(device);
}

void __cdecl GeomagicDevice_StartScheduler()
{
    GeomagicScheduler::instance().startAll();
}

int __cdecl GeomagicDevice_Initialize(void* device, const char* deviceName)
{
    return static_cast<GeomagicDevice*>(device)->initialize(deviceName) ? 1 : 0;
}

int __cdecl GeomagicDevice_Calibrate(void* device)
{
    return static_cast<GeomagicDevice*>(device)->calibrate() ? 1 : 0;
}

void __cdecl GeomagicDevice_GetJointAngles(void* device, double* q)
{
    static_cast<GeomagicDevice*>(device)->getJointAngles(q);
}

void __cdecl GeomagicDevice_SetTorques(void* device, const double* taus)
{
    static_cast<GeomagicDevice*>(device)->setTorques(taus);
}

int __cdecl GeomagicDevice_IsInitialized(void* device)
{
    return static_cast<GeomagicDevice*>(device)->isInitialized() ? 1 : 0;
}

// ── Joint Controller ─────────────────────────────────────────────────────────

void* __cdecl GeomagicController_Create(void* device, double sampleTime)
{
    return new JointController(*static_cast<GeomagicDevice*>(device), sampleTime);
}

void __cdecl GeomagicController_Destroy(void* controller)
{
    delete static_cast<JointController*>(controller);
}

void __cdecl GeomagicController_SetController(void* controller, void* icontroller)
{
    static_cast<JointController*>(controller)->setController(static_cast<IController*>(icontroller));
}

void __cdecl GeomagicController_SetTrajectory(void* controller, void* itrajectory)
{
    static_cast<JointController*>(controller)->setTrajectory(static_cast<ITrajectory*>(itrajectory));
}

void __cdecl GeomagicController_MoveTo(void* controller, const double* qf, double tf)
{
    static_cast<JointController*>(controller)->moveTo(qf, tf);
}

void __cdecl GeomagicController_Stop(void* controller)
{
    static_cast<JointController*>(controller)->stop();
}

int __cdecl GeomagicController_IsRunning(void* controller)
{
    return static_cast<JointController*>(controller)->isRunning() ? 1 : 0;
}

int __cdecl GeomagicController_IsCompleted(void* controller)
{
    return static_cast<JointController*>(controller)->isCompleted() ? 1 : 0;
}

double __cdecl GeomagicController_GetMotionStartTime(void* controller)
{
    return static_cast<JointController*>(controller)->getMotionStartTime();
}

void __cdecl GeomagicController_SetEstimator(void* controller, void* estimator)
{
    static_cast<JointController*>(controller)->setEstimator(static_cast<IEstimator*>(estimator));
}

void __cdecl GeomagicController_GetLastEstimate(void* controller, double* tau_e)
{
    static_cast<JointController*>(controller)->getLastEstimate(tau_e);
}

// ── PID Controller ───────────────────────────────────────────────────────────

void* __cdecl GeomagicPIDController_Create()
{
    return new PIDController();
}

void __cdecl GeomagicPIDController_Destroy(void* pid)
{
    delete static_cast<PIDController*>(pid);
}

void __cdecl GeomagicPIDController_SetGains(void* pid, const double* kp, const double* ki, const double* kd)
{
    PIDController::Gains g;
    for (int i = 0; i < 3; i++)
    {
        g.kp[i] = kp[i];
        g.ki[i] = ki[i];
        g.kd[i] = kd[i];
    }
    static_cast<PIDController*>(pid)->setGains(g);
}

// ── Poly Trajectory ──────────────────────────────────────────────────────────

void* __cdecl GeomagicPolyTrajectory_Create()
{
    return new PolyTrajectory();
}

void __cdecl GeomagicPolyTrajectory_Destroy(void* traj)
{
    delete static_cast<PolyTrajectory*>(traj);
}

void __cdecl GeomagicPolyTrajectory_Evaluate(void* traj, double t,
    double* qd, double* qpd, double* qppd)
{
    static_cast<PolyTrajectory*>(traj)->evaluate(t, qd, qpd, qppd);
}

// ── Model ────────────────────────────────────────────────────────────────────

void __cdecl GeomagicModel_ForwardKinematics(const double* q, double* p)
{
    double R06[3][3], Jm[3][3];
    GeomagicModel::computeKinematics(q, p, R06, Jm);
}

int __cdecl GeomagicModel_InverseKinematics(const double* p, double* q)
{
    return GeomagicModel::computeInverseKinematics(p, q) ? 1 : 0;
}

void __cdecl GeomagicModel_GetJacobian(const double* q, double* Jm)
{
    double o6[3], R06[3][3], J[3][3];
    GeomagicModel::computeKinematics(q, o6, R06, J);
    // Row-major: Jm[i*3+j] = J[i][j]
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            Jm[i * 3 + j] = J[i][j];
}

// ── Direct Estimation ────────────────────────────────────────────────────────

void* __cdecl GeomagicDirectEstimation_Create()
{
    return new DirectEstimation();
}

void __cdecl GeomagicDirectEstimation_Destroy(void* estimator)
{
    delete static_cast<DirectEstimation*>(estimator);
}

void __cdecl GeomagicDirectEstimation_GetForce(void* estimator, double* F)
{
    static_cast<DirectEstimation*>(estimator)->getForce(F);
}

// ── Joint Controller (free-form start) ───────────────────────────────────────

void __cdecl GeomagicController_Start(void* controller)
{
    static_cast<JointController*>(controller)->start();
}

// ── ATI Force/Torque Sensor ──────────────────────────────────────────────────

void* __cdecl GeomagicATISensor_Create()
{
    return new ATIForceSensor();
}

void __cdecl GeomagicATISensor_Destroy(void* sensor)
{
    delete static_cast<ATIForceSensor*>(sensor);
}

int __cdecl GeomagicATISensor_Initialize(void* sensor, const char* channels)
{
    return static_cast<ATIForceSensor*>(sensor)->initialize(channels) ? 1 : 0;
}

int __cdecl GeomagicATISensor_Read(void* sensor, double* ft)
{
    return static_cast<ATIForceSensor*>(sensor)->read(ft) ? 1 : 0;
}

int __cdecl GeomagicATISensor_Tare(void* sensor)
{
    return static_cast<ATIForceSensor*>(sensor)->tare() ? 1 : 0;
}

void __cdecl GeomagicATISensor_LoadDefaultCalibration(void* sensor)
{
    static_cast<ATIForceSensor*>(sensor)->loadDefaultCalibration();
}

void __cdecl GeomagicATISensor_SetCalibrationMatrix(void* sensor, const double* matrix)
{
    double m[6][6];
    memcpy(m, matrix, sizeof(m));
    static_cast<ATIForceSensor*>(sensor)->setCalibrationMatrix(m);
}

int __cdecl GeomagicATISensor_IsInitialized(void* sensor)
{
    return static_cast<ATIForceSensor*>(sensor)->isInitialized() ? 1 : 0;
}

void __cdecl GeomagicATISensor_Close(void* sensor)
{
    static_cast<ATIForceSensor*>(sensor)->close();
}
