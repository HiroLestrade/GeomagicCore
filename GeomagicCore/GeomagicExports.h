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

// Rotation matrix from the base frame (0) to the end-effector frame, R30(q),
// flattened row-major: R[i*3+j] = R30[i][j].
__declspec(dllexport) void __cdecl GeomagicModel_GetRotation(const double* q, double* R);

// ── Direct Estimation ────────────────────────────────────────────────────────
__declspec(dllexport) void* __cdecl GeomagicDirectEstimation_Create();
__declspec(dllexport) void  __cdecl GeomagicDirectEstimation_Destroy(void* estimator);

// Last Cartesian force estimate F_e = J^-T(q) * tau_e.
// F[3] = { Fx(N), Fy(N), Fz(N) } expressed in the robot base frame.
// All zeros before the first control tick with the estimator attached.
__declspec(dllexport) void  __cdecl GeomagicDirectEstimation_GetForce(void* estimator, double* F);

// -- Bilateral Controller (Guajardo Eqs. 3.1-3.11) ---------------------------
// isLocal: 1 for the local robot (3.1), 0 for the remote one (3.2).
__declspec(dllexport) void* __cdecl GeomagicBilateralController_Create(int isLocal);
__declspec(dllexport) void  __cdecl GeomagicBilateralController_Destroy(void* controller);
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetGains(void* controller,
    const double* ka, const double* kp, const double* kf,
    const double* lambda, const double* kbeta, const double* kgamma);
// This robot's own estimator: source of tauhat_i in (3.10).
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetEstimator(void* controller, void* estimator);
// The other end of the channel: q_di (3.13) and tau_di (3.9).
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetPeer(void* controller,
    void* peerDevice, void* peerEstimator);
// Bounds L and M of Assumption 3.1 for the two internal differentiators.
// M = 0 for a constant L; a non-zero M adds a zeta = 0.21 mode at 2.93*M rad/s
// straight inside the torque loop.
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetDifferentiatorBounds(
    void* controller, double L, double M);

// -- Momentum Estimator (Guajardo Eqs. 3.35-3.43) ---------------------------
// isLocal: 1 estimates tau_h (3.38), 0 estimates tau_e (3.39).
__declspec(dllexport) void* __cdecl GeomagicMomentumEstimator_Create(int isLocal);
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_Destroy(void* estimator);
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_SetGains(void* estimator,
    const double* k, const double* ku);
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_SetDifferentiatorBounds(
    void* estimator, double L, double M);
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_GetEstimate(void* estimator, double* tau);

#ifdef __cplusplus
}
#endif
