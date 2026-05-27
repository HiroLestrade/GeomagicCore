#pragma once

#include "GeomagicCoreAPI.h"
#include "IController.h"

class GEOMAGICCORE_API PIDController : public IController
{
public:
    struct Gains
    {
        double kp[3];
        double ki[3];
        double kd[3];
    };

    PIDController();

    void setGains(const Gains& gains);

    void reset()                                            override;
    void compute(const ControlInput& in, double taus[3])    override;

private:
    Gains  m_gains;
    double m_ei[3];  
};
