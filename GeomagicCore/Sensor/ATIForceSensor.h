#pragma once

#include "IForceSensor.h"

/// ATI 6-axis F/T transducer read through an NI-DAQmx analog-input task.
///
/// The six strain-gauge voltages are acquired on demand (software-timed, one
/// sample per channel) and converted to forces/torques with a 6x6 calibration
/// matrix: ft = C * (v - bias).
///
/// Not thread-safe: the underlying DAQmx task must be driven from a single
/// thread. Read it from the loop that consumes the data (e.g. a logging tick),
/// never from two threads at once.
class GEOMAGICCORE_API ATIForceSensor : public IForceSensor
{
public:
    ATIForceSensor();
    ~ATIForceSensor();

    // Creates and starts the DAQmx task.
    // channels: DAQmx channel string, e.g. "Dev1/ai0:5" (6 channels, RSE, +-10 V).
    // Closes any task already open before re-initializing.
    bool initialize(const char* channels);

    // Loads the built-in calibration of the ATI Nano-17 S/N FT24902.
    void loadDefaultCalibration();

    // Loads a 6x6 calibration matrix (row i -> FT component i, column j -> gauge j).
    void setCalibrationMatrix(const double matrix[6][6]);

    bool read(double ft[6]) override;
    bool tare() override;
    void close() override;
    bool isInitialized() const override { return m_initialized; }

private:
    void*  m_task;        // DAQmx TaskHandle (void* so NIDAQmx.h stays out of the header)
    double m_cal[6][6];   // Calibration matrix
    double m_bias[6];     // Tare offset (raw voltages)
    bool   m_initialized;
};
