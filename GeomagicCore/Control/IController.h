#pragma once

struct ControlInput
{
    double q[3];     // joint angles (rad)
    double qd[3];    // desired position from trajectory (rad)
    double qdp[3];   // desired velocity from trajectory (rad/s)
    double qdpp[3];  // desired acceleration from trajectory (rad/s^2)
    double qpf[3];   // filtered velocity (rad/s)
    double qppf[3];  // filtered acceleration (rad/s^2)
    double t;        // time since motion start (s)
    double dt;       // sample time (s)
};

class IController
{
public:
    virtual ~IController() = default;

    // Called once when a new moveTo() starts, to reset internal state.
    virtual void reset() = 0;

    // Computes joint torques given the current state.
    // in  : current state from JointController
    // taus: output torques (N-m), one per joint
    virtual void compute(const ControlInput& in, double taus[3]) = 0;
};
