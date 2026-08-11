#pragma once

#include "GeomagicCoreAPI.h"

/// Abstract 6-axis force/torque sensor — mirrors the IController / IEstimator pattern.
///
/// The sensor is an independent acquisition device: it knows nothing about the
/// haptic device, the scheduler or the control loop. Hardware-specific setup
/// (DAQ channels, calibration) lives in the concrete implementation.
class GEOMAGICCORE_API IForceSensor
{
public:
    virtual ~IForceSensor() = default;

    /// Reads the current wrench.
    /// ft[6] = { Fx(N), Fy(N), Fz(N), Tx(N-m), Ty(N-m), Tz(N-m) }
    /// Returns false (and zeroes ft) if the sensor is not ready or the read fails.
    virtual bool read(double ft[6]) = 0;

    /// Captures the current reading as bias (zero offset). Call unloaded.
    virtual bool tare() = 0;

    /// Releases the acquisition resources. Safe to call more than once.
    virtual void close() = 0;

    virtual bool isInitialized() const = 0;
};
