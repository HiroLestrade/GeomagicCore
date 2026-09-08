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

// -- Bilateral Loop (single loop driving both robots) ------------------------
// Owns both controllers and both estimators; the handles it returns stay valid
// until the loop is destroyed and must not be freed by the caller.
__declspec(dllexport) void* __cdecl GeomagicBilateralLoop_Create(
    void* localDevice, void* remoteDevice, double sampleTime);
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_Destroy(void* loop);
__declspec(dllexport) void* __cdecl GeomagicBilateralLoop_GetLocalController(void* loop);
__declspec(dllexport) void* __cdecl GeomagicBilateralLoop_GetRemoteController(void* loop);
__declspec(dllexport) void* __cdecl GeomagicBilateralLoop_GetLocalEstimator(void* loop);
__declspec(dllexport) void* __cdecl GeomagicBilateralLoop_GetRemoteEstimator(void* loop);
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_Start(void* loop);
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_Stop(void* loop);
__declspec(dllexport) int   __cdecl GeomagicBilateralLoop_IsRunning(void* loop);
// Tick log. Each row is 25 doubles:
//   t, qL[3], qR[3], vRawL[3], vRawR[3], vFiltL[3], vFiltR[3], tauL[3], tauR[3]
// Cleared on Start; recording stops when the buffer fills (120 s at 500 Hz).
__declspec(dllexport) int __cdecl GeomagicBilateralLoop_GetLogStride();
__declspec(dllexport) int __cdecl GeomagicBilateralLoop_GetLogRowCount(void* loop);
__declspec(dllexport) int __cdecl GeomagicBilateralLoop_CopyLog(void* loop,
    double* dest, int maxRows);
// Bounds L and M of Assumption 3.1 for one robot's differentiators. The loop
// owns them: one order-3 on the robot's own position, shared by its controller
// and its estimator, and one order-2 on the peer's position.
// M is the tracking bandwidth, L the relay amplitude. L = 1, M = 50 is the
// pairing that works on this hardware; a large L with M = 0 chatters into the
// torque command.
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_SetLocalDifferentiatorBounds(
    void* loop, double L, double M);
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_SetRemoteDifferentiatorBounds(
    void* loop, double L, double M);
// First-order low-pass on the differentiator outputs, in rad/s, applied before
// they reach the control law and the estimator. Reference values: 1.0 on the
// robot's own qhat'/qhat'', 0.7 on the peer's qhat'_di. Pass 0 to disable.
__declspec(dllexport) void  __cdecl GeomagicBilateralLoop_SetVelocityFilter(
    void* loop, double lambdaOwn, double lambdaPeer);
// Velocity estimator: 0 = Levant (Section 3.1.1), 1 = filtered finite
// difference. Under 1 the SetVelocityFilter low-pass is bypassed.
__declspec(dllexport) void __cdecl GeomagicBilateralLoop_SetVelocitySource(
    void* loop, int source);
__declspec(dllexport) void __cdecl GeomagicBilateralLoop_SetDirtyLambda(
    void* loop, double lambda);

// -- Bilateral Controller (Guajardo Eqs. 3.1-3.11) ---------------------------
// Handles come from GeomagicBilateralLoop_Get*Controller.
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetGains(void* controller,
    const double* ka, const double* kp, const double* kf,
    const double* lambda, const double* kbeta, const double* kgamma);
// Scales tau_di in (3.1)/(3.2). 1.0 = the law as written, 0.0 = position-only.
__declspec(dllexport) void  __cdecl GeomagicBilateralController_SetForceChannelGain(
    void* controller, double gain);

// -- Momentum Estimator (Guajardo Eqs. 3.35-3.43) ---------------------------
// Handles come from GeomagicBilateralLoop_Get*Estimator.
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_SetGains(void* estimator,
    const double* k, const double* ku);
// For display. Inside the loop the estimate reaches the other controller
// without going through here.
__declspec(dllexport) void  __cdecl GeomagicMomentumEstimator_GetEstimate(void* estimator, double* tau);

#ifdef __cplusplus
}
#endif
