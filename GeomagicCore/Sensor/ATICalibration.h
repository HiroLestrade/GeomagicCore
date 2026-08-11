#pragma once

// Calibration for ATI Nano-17  —  S/N: FT24902  —  Date: 2018-06-15
// Source: UserAxis block of the .cal file (ForceUnits=N, TorqueUnits=N-mm).
// The Tx/Ty/Tz rows are divided by 1000 to convert N-mm -> N-m, which is the
// convention of IForceSensor::read() (see IForceSensor.h).
//
// Rows    : Fx(N), Fy(N), Fz(N), Tx(N-m), Ty(N-m), Tz(N-m)
// Columns : SG0 .. SG5

static const double ATI_CAL_FT24902[6][6] = {
    { -0.01249,  -0.01077,  -0.09976,  -1.71978,   0.05417,   1.67327 }, // Fx  [N/V]
    {  0.00503,   2.02909,  -0.07554,  -0.99200,  -0.03344,  -0.95017 }, // Fy  [N/V]
    {  1.89130,  -0.07133,   1.91333,  -0.00082,   1.87074,  -0.04959 }, // Fz  [N/V]
    {  0.00002374, 0.01246745, 0.01009350, -0.00606840, -0.01058771, -0.00557236 }, // Tx [N-m/V]
    { -0.01190068, 0.00045286, 0.00681557,  0.01061524,  0.00586162, -0.01049391 }, // Ty [N-m/V]
    {  0.00001689, 0.00726131, 0.00045652,  0.00686611,  0.00030522,  0.00716980 }, // Tz [N-m/V]
};
