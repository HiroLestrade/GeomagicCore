#include "stdafx.h"
#include "GeomagicModel.h"

#include <math.h>

const double GeomagicModel::a[3]     = { 0.0,    0.145,  0.135 };
const double GeomagicModel::d[3]     = { 0.0,    0.0,    0.0   };
const double GeomagicModel::alpha[3] = { PI/2.0, 0.0,    0.0   };

static const double PI1 = 0.00453641;
static const double PI2 = 0.000341864;
static const double PI3 = 0.004503919;
static const double PI4 = 0.001373760;
static const double PI5 = 0.001188021;
static const double PI6 = 0.000553657;
static const double PI7 = 0.004948273;
static const double PI8 = 0.012955526;

const double GeomagicModel::cf[3] = { PI4, PI5, PI6 };

static const double GR = 9.81;

void GeomagicModel::computeKinematics(const double q[3],
                                      double o6[3],
                                      double R06[3][3],
                                      double Jm[3][3])
{
    const double c1  = cos(q[0]), s1  = sin(q[0]);
    const double c2  = cos(q[1]), s2  = sin(q[1]);
    const double c23 = cos(q[1] + q[2]), s23 = sin(q[1] + q[2]);

    const double a1 = a[1], a2 = a[2];

    const double r = a1*c2 + a2*c23;   // planar reach
    const double h = a1*s2 + a2*s23;   // height

    // End-effector position (frame-0 origin of frame 6)
    o6[0] = c1 * r;
    o6[1] = s1 * r;
    o6[2] = h;

    // Rotation matrix R06
    R06[0][0] =  c1*c23;  R06[0][1] = -c1*s23;  R06[0][2] =  s1;
    R06[1][0] =  s1*c23;  R06[1][1] = -s1*s23;  R06[1][2] = -c1;
    R06[2][0] =  s23;     R06[2][1] =  c23;      R06[2][2] =  0.0;

    // Geometric Jacobian: J[:,j] = z_{j-1} x (o6 - o_{j-1})
    Jm[0][0] = -s1*r;         Jm[0][1] = -c1*h;         Jm[0][2] = -c1*a2*s23;
    Jm[1][0] =  c1*r;         Jm[1][1] = -s1*h;         Jm[1][2] = -s1*a2*s23;
    Jm[2][0] =  0.0;          Jm[2][1] =  r;            Jm[2][2] =  a2*c23;
}

void GeomagicModel::computeDynamics(const double q[3],
                                    const double qp[3],
                                    const double th[3],
                                    double H[3][3],
                                    double C[3][3],
                                    double G[3])
{
    (void)th;

    const double c2  = cos(q[1]);
    const double s2  = sin(q[1]);
    const double c3  = cos(q[2]),  s3  = sin(q[2]);
    const double c23 = cos(q[1] + q[2]),  s23 = sin(q[1] + q[2]);

    const double qp1 = qp[0], qp2 = qp[1], qp3 = qp[2];

    H[0][0] = c2*c2*PI1 + c2*c23*PI2 + s23*s23*PI3;
    H[0][1] = 0.0;
    H[0][2] = 0.0;

    H[1][0] = 0.0;
    H[1][1] = PI1 + 2.0*c3*PI2 + PI3;
    H[1][2] = c3*PI2 + PI3;

    H[2][0] = 0.0;
    H[2][1] = c3*PI2 + PI3;
    H[2][2] = PI3;

    G[0] = 0.0;
    G[1] = GR * (c2*PI7 + c23*PI8);
    G[2] = GR * c23*PI8;

    C[0][0] = -c2*s2*qp1*PI1
              - 0.5*(c2*s23*(qp2 + qp3) + s2*c23*qp2)*PI2
              + c23*s23*(qp2 + qp3)*PI3;

    C[0][1] = -c2*s2*qp1*PI1
              - 0.5*(s2*c23 + c2*s23)*qp1*PI2
              + s23*c23*qp1*PI3;

    C[0][2] = -0.5*c2*s23*qp1*PI2
              + c23*s23*qp1*PI3;

    C[1][0] =  c2*s2*qp1*PI1
              + 0.5*(s2*c23 + c2*s23)*qp1*PI2
              - s23*c23*qp1*PI3;

    C[1][1] = -s3*qp3*PI2;

    C[1][2] = -s3*(qp2 + qp3)*PI2;

    C[2][0] =  0.5*c2*s23*qp1*PI2
              - c23*s23*qp1*PI3;

    C[2][1] =  s3*qp2*PI2;

    C[2][2] =  0.0;
}

bool GeomagicModel::computeInverseKinematics(const double p[3], double q[3])
{
    const double x = p[0], y = p[1], z = p[2];
    const double a2 = a[1], a3 = a[2];

    q[0] = atan2(y, x);

    const double r = sqrt(x * x + y * y);
    const double D = (r * r + z * z - a2 * a2 - a3 * a3) / (2.0 * a2 * a3);
    if (D < -1.0 || D > 1.0)return false;

    q[2] = atan2(-sqrt(1.0 - D * D), D);

    q[1] = atan2(z, r) - atan2(a3 * sin(q[2]), a2 + a3 * cos(q[2]));

    return true;
}

double GeomagicModel::sign(double x)
{
    if (x > 0.0) return  1.0;
    if (x < 0.0) return -1.0;
    return 0.0;
}

double GeomagicModel::sat(double x, double epsilon)
{
    if (x >  epsilon) return  1.0;
    if (x < -epsilon) return -1.0;
    return x / epsilon;
}

