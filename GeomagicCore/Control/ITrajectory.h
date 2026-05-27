#pragma once

class ITrajectory
{
public:
    virtual ~ITrajectory() = default;

    // Called once at motion start with initial position q0, target qf and duration tf.
    virtual void init(const double q0[3], const double qf[3], double tf) = 0;

    // Returns desired position, velocity and acceleration at time t (seconds since init).
    virtual void evaluate(double t, double qd[3], double qpd[3], double qppd[3]) const = 0;
};
