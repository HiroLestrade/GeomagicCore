#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// ── Device ───────────────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicDevice_Create();
__declspec(dllexport) void  __cdecl GeomagicDevice_Destroy(void* device);
__declspec(dllexport) int   __cdecl GeomagicDevice_Initialize(void* device, const char* deviceName);
__declspec(dllexport) int   __cdecl GeomagicDevice_Calibrate(void* device);
__declspec(dllexport) void  __cdecl GeomagicDevice_GetJointAngles(void* device, double* q);
__declspec(dllexport) void  __cdecl GeomagicDevice_SetTorques(void* device, const double* taus);
__declspec(dllexport) int   __cdecl GeomagicDevice_IsInitialized(void* device);
__declspec(dllexport) void  __cdecl GeomagicDevice_StartScheduler();

// ── Joint Controller ─────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicController_Create(void* device, double sampleTime);
__declspec(dllexport) void  __cdecl GeomagicController_Destroy(void* controller);
__declspec(dllexport) void  __cdecl GeomagicController_SetController(void* controller, void* icontroller);
__declspec(dllexport) void  __cdecl GeomagicController_SetTrajectory(void* controller, void* itrajectory);
__declspec(dllexport) void  __cdecl GeomagicController_MoveTo(void* controller, const double* qf, double tf);
__declspec(dllexport) void  __cdecl GeomagicController_Stop(void* controller);
__declspec(dllexport) int   __cdecl GeomagicController_IsRunning(void* controller);
__declspec(dllexport) int   __cdecl GeomagicController_IsCompleted(void* controller);
__declspec(dllexport) double __cdecl GeomagicController_GetMotionStartTime(void* controller);
__declspec(dllexport) void  __cdecl GeomagicController_SetEstimator(void* controller, void* estimator);
__declspec(dllexport) void  __cdecl GeomagicController_GetLastEstimate(void* controller, double* tau_e);
__declspec(dllexport) void  __cdecl GeomagicController_Start(void* controller);

// ── PID Controller ───────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicPIDController_Create();
__declspec(dllexport) void  __cdecl GeomagicPIDController_Destroy(void* pid);
__declspec(dllexport) void  __cdecl GeomagicPIDController_SetGains(void* pid,
    const double* kp, const double* ki, const double* kd);

// ── Poly Trajectory ──────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicPolyTrajectory_Create();
__declspec(dllexport) void  __cdecl GeomagicPolyTrajectory_Destroy(void* traj);
__declspec(dllexport) void  __cdecl GeomagicPolyTrajectory_Evaluate(void* traj, double t,
    double* qd, double* qpd, double* qppd);

// ── Model ────────────────────────────────────────────────────────────────────
__declspec(dllexport) void __cdecl GeomagicModel_ForwardKinematics(const double* q, double* p);
__declspec(dllexport) int  __cdecl GeomagicModel_InverseKinematics(const double* p, double* q);
__declspec(dllexport) void __cdecl GeomagicModel_GetJacobian(const double* q, double* Jm);

// ── Direct Estimation ────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicDirectEstimation_Create();
__declspec(dllexport) void  __cdecl GeomagicDirectEstimation_Destroy(void* estimator);

// Last Cartesian force estimate F_e = J^-T(q) * tau_e.
// F[3] = { Fx(N), Fy(N), Fz(N) } expressed in the robot base frame.
// All zeros before the first control tick with the estimator attached.
__declspec(dllexport) void  __cdecl GeomagicDirectEstimation_GetForce(void* estimator, double* F);

// ── ATI Force/Torque Sensor ──────────────────────────────────────────────────
// Independent of the robot: create, initialize and read it on its own schedule.
__declspec(dllexport) void* __cdecl GeomagicATISensor_Create();
__declspec(dllexport) void  __cdecl GeomagicATISensor_Destroy(void* sensor);

// channels: DAQmx channel string, e.g. "Dev1/ai0:5" (6 channels, RSE, +-10 V).
__declspec(dllexport) int   __cdecl GeomagicATISensor_Initialize(void* sensor, const char* channels);

// Reads the sensor and applies the calibration matrix.
// ft[6] = { Fx(N), Fy(N), Fz(N), Tx(N-m), Ty(N-m), Tz(N-m) }
__declspec(dllexport) int   __cdecl GeomagicATISensor_Read(void* sensor, double* ft);

// Captures the current reading as bias (tare). Call with the sensor unloaded.
__declspec(dllexport) int   __cdecl GeomagicATISensor_Tare(void* sensor);

// Loads the built-in calibration of the ATI Nano-17 S/N FT24902.
__declspec(dllexport) void  __cdecl GeomagicATISensor_LoadDefaultCalibration(void* sensor);

// matrix: 36 doubles in row-major order (row i, column j = matrix[i*6+j]).
__declspec(dllexport) void  __cdecl GeomagicATISensor_SetCalibrationMatrix(void* sensor, const double* matrix);

__declspec(dllexport) int   __cdecl GeomagicATISensor_IsInitialized(void* sensor);
__declspec(dllexport) void  __cdecl GeomagicATISensor_Close(void* sensor);

#ifdef __cplusplus
}
#endif
