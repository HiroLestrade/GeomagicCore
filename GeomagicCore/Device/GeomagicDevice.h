#pragma once

#include "GeomagicCoreAPI.h"
#include <HD/hd.h>
#include <HDU/hduVector.h>

struct DeviceState
{
    hduVector3Dd position;
};

class GEOMAGICCORE_API GeomagicDevice
{
public:
    GeomagicDevice();
    ~GeomagicDevice();

    // Registers this device with GeomagicScheduler (which stops the scheduler,
    // adds the device, and restarts it so OpenHaptics sees the full device list).
    bool initialize(const char* deviceName = nullptr);

    // Runs the calibration routine synchronously.
    bool calibrate();

    // Returns the current calibrated joint angles (radians).
    void getJointAngles(double q[3]) const;

    // Sets the torques the servo loop will apply on the next cycle.
    void setTorques(const double taus[3]);

    // Torque (N-m) the motors actually apply for a commanded torque tau (N-m):
    // the commanded value with the +-1 N-m sign-preserving saturation of runFrame.
    // The effective scale was identified experimentally as ~1.0 (static-pose fit
    // of the estimator bias, 2026-08-11): the 1500 device gain of runFrame already
    // absorbs the motor constants, so commanded N-m ~= applied N-m.
    // Used by the estimator so tau_e = model - tau uses the real applied torque.
    static double appliedTorque(double tau);

    HHD          getHandle()     const { return m_hHD; }
    DeviceState& getState()            { return m_state; }
    bool         isInitialized() const { return m_initialized; }

    // Called by GeomagicScheduler::servoCallback after hdMakeCurrentDevice.
    void runFrame();

private:
    HHD         m_hHD;
    DeviceState m_state;
    // volatile: written on the HD servo thread, read on the UI thread.
    volatile double m_q[3];
    volatile double m_taus[3];
    bool        m_initialized;
};
