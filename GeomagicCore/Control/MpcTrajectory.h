#pragma once

#include "GeomagicCoreAPI.h"
#include "ITrajectory.h"

class GEOMAGICCORE_API MpcTrajectory : public ITrajectory
{
public:
    void init(const double q0[3], const double qf[3], double tf) override;
    void evaluate(double t, double qd[3], double qpd[3], double qppd[3]) const override;
};
