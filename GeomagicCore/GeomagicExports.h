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

// ── MPC Trajectory ───────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicMpcTrajectory_Create();
__declspec(dllexport) void  __cdecl GeomagicMpcTrajectory_Destroy(void* traj);
__declspec(dllexport) void  __cdecl GeomagicMpcTrajectory_Evaluate(void* traj, double t,
    double* qd, double* qpd, double* qppd);

// ── Model ────────────────────────────────────────────────────────────────────
__declspec(dllexport) void __cdecl GeomagicModel_ForwardKinematics(const double* q, double* p);
__declspec(dllexport) int  __cdecl GeomagicModel_InverseKinematics(const double* p, double* q);
__declspec(dllexport) void __cdecl GeomagicModel_GetJacobian(const double* q, double* Jm);

// ── Direct Estimation ────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicDirectEstimation_Create();
__declspec(dllexport) void  __cdecl GeomagicDirectEstimation_Destroy(void* estimator);



#ifdef __cplusplus
}
#endif
