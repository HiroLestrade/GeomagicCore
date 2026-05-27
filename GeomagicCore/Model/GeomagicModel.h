#pragma once

#include "GeomagicCoreAPI.h"

// Geometric and dynamic model of the Geomagic Phantom robot.
// DH convention: a, d, alpha per joint. theta is the variable.
//
// DH parameters (standard DH, theta is variable):
//   Joint 1: a=0.000,  d=0, alpha=pi/2  (base rotation)
//   Joint 2: a=0.145,  d=0, alpha=0     (shoulder, L1=0.145 m)
//   Joint 3: a=0.135,  d=0, alpha=0     (elbow,    L2=0.135 m)

class GEOMAGICCORE_API GeomagicModel
{
public:
    // Direct kinematics: joint angles q[3] (rad) -> end-effector pose.
    // o6[3]      : origin of frame 6 expressed in frame 0 (meters)
    // R06[3][3]  : rotation matrix from frame 0 to frame 6
    // Jm[3][3]   : geometric Jacobian (linear velocity rows)
    static void computeKinematics(const double q[3],
                                  double o6[3],
                                  double R06[3][3],
                                  double Jm[3][3]);

    // Dynamic model: H·q'' + C·q' + G = tau
    // q[3]       : joint angles (rad)
    // qp[3]      : joint velocities (rad/s)
    // th[3]      : dynamic parameters (inertia/friction estimates)
    // H[3][3]    : inertia matrix
    // C[3][3]    : Coriolis/centrifugal matrix
    // G[3]       : gravity vector
    static void computeDynamics(const double q[3],
                                const double qp[3],
                                const double th[3],
                                double H[3][3],
                                double C[3][3],
                                double G[3]);

    // Inverse kinematics: end-effector position p[3] -> joint angles q[3].
    // Elbow-up solution (q[2] >= 0). Returns false if p is outside the workspace.
    static bool computeInverseKinematics(const double p[3], double q[3]);

    // Utility: sign function
    static double sign(double x);

    // Utility: saturation function with boundary layer epsilon
    static double sat(double x, double epsilon);

    // DH parameters (public for use in controllers/analysis)
    static const double a[3];
    static const double d[3];
    static const double alpha[3];

    // Viscous friction coefficients cf[3] = {pi4, pi5, pi6} (Table A.2)
    static const double cf[3];
};
