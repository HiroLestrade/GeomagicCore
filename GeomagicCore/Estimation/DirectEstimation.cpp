#include "stdafx.h"
#include "DirectEstimation.h"
#include "GeomagicModel.h"

void DirectEstimation::reset()
{
    // Stateless estimator — nothing to reset.
}

void DirectEstimation::estimate(const EstimatorInput& in, double tau_e[3])
{
    double H[3][3], C[3][3], G[3];
    GeomagicModel::computeDynamics(in.q, in.qpf, nullptr, H, C, G);

    for (int i = 0; i < 3; i++)
    {
        double Hqpp = 0.0;
        double Cqp  = 0.0;
        for (int j = 0; j < 3; j++)
        {
            Hqpp += H[i][j] * in.qppf[j];
            Cqp  += C[i][j] * in.qpf[j];
        }
        double tau_f = GeomagicModel::cf[i] * in.qpf[i];  // viscous friction
        tau_e[i] = Hqpp + Cqp + tau_f + G[i] - in.tau[i];
    }
}
