#include "stdafx.h"
#include "MpcTrajectory.h"
#include <cmath>

static constexpr double kDeg2Rad = PI / 180.0;
static constexpr double kOmega   = 2.0 * PI / 5.0;   // rad/s (period = 5 s)

void MpcTrajectory::init(const double[3], const double[3], double)
{
    // Open-loop sinusoidal trajectory — no parameters needed.
}

void MpcTrajectory::evaluate(double t, double qd[3], double qpd[3], double qppd[3]) const
{
    // q1 = (pi/180) * (  0 + 20 * sin(omega*t))
    // q2 = (pi/180) * ( 20 + 10 * sin(omega*t + pi/4))
    // q3 = (pi/180) * (-70 + 25 * sin(omega*t + pi/2))

    const double th1 = kOmega * t;
    const double th2 = kOmega * t + PI / 4.0;
    const double th3 = kOmega * t + PI / 2.0;

    qd[0] = kDeg2Rad * (  0.0 + 20.0 * std::sin(th1));
    qd[1] = kDeg2Rad * ( 20.0 + 10.0 * std::sin(th2));
    qd[2] = kDeg2Rad * (-70.0 + 25.0 * std::sin(th3));

    qpd[0] = kDeg2Rad * 20.0 * kOmega * std::cos(th1);
    qpd[1] = kDeg2Rad * 10.0 * kOmega * std::cos(th2);
    qpd[2] = kDeg2Rad * 25.0 * kOmega * std::cos(th3);

    const double w2 = kOmega * kOmega;
    qppd[0] = -kDeg2Rad * 20.0 * w2 * std::sin(th1);
    qppd[1] = -kDeg2Rad * 10.0 * w2 * std::sin(th2);
    qppd[2] = -kDeg2Rad * 25.0 * w2 * std::sin(th3);
}
