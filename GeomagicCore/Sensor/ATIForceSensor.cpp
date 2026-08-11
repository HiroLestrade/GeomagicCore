#include "stdafx.h"
#include "ATIForceSensor.h"
#include "ATICalibration.h"

#include <NIDAQmx.h>
#include <cstring>

ATIForceSensor::ATIForceSensor()
    : m_task(NULL)
    , m_initialized(false)
{
    memset(m_cal,  0, sizeof(m_cal));
    memset(m_bias, 0, sizeof(m_bias));

    // Identity by default: read() returns raw volts until a matrix is loaded.
    for (int i = 0; i < 6; i++)
        m_cal[i][i] = 1.0;
}

ATIForceSensor::~ATIForceSensor()
{
    close();
}

bool ATIForceSensor::initialize(const char* channels)
{
    close();

    TaskHandle hTask = NULL;

    if (DAQmxCreateTask("ATI_FT", &hTask) != 0)
        return false;

    if (DAQmxCreateAIVoltageChan(hTask, channels, "",
                                 DAQmx_Val_RSE,
                                 -10.0, 10.0,
                                 DAQmx_Val_Volts, NULL) != 0)
    {
        DAQmxClearTask(hTask);
        return false;
    }

    if (DAQmxStartTask(hTask) != 0)
    {
        DAQmxClearTask(hTask);
        return false;
    }

    m_task        = hTask;
    m_initialized = true;
    return true;
}

bool ATIForceSensor::read(double ft[6])
{
    if (!m_initialized)
    {
        for (int i = 0; i < 6; i++) ft[i] = 0.0;
        return false;
    }

    double voltages[6] = { 0.0 };
    int32  samplesRead = 0;

    if (DAQmxReadAnalogF64((TaskHandle)m_task, 1, 1.0,
                           DAQmx_Val_GroupByChannel,
                           voltages, 6, &samplesRead, NULL) != 0)
    {
        for (int i = 0; i < 6; i++) ft[i] = 0.0;
        return false;
    }

    for (int i = 0; i < 6; i++)
    {
        ft[i] = 0.0;
        for (int j = 0; j < 6; j++)
            ft[i] += m_cal[i][j] * (voltages[j] - m_bias[j]);
    }
    return true;
}

bool ATIForceSensor::tare()
{
    if (!m_initialized) return false;

    int32 samplesRead = 0;
    return DAQmxReadAnalogF64((TaskHandle)m_task, 1, 1.0,
                              DAQmx_Val_GroupByChannel,
                              m_bias, 6, &samplesRead, NULL) == 0;
}

void ATIForceSensor::loadDefaultCalibration()
{
    setCalibrationMatrix(ATI_CAL_FT24902);
}

void ATIForceSensor::setCalibrationMatrix(const double matrix[6][6])
{
    memcpy(m_cal, matrix, sizeof(m_cal));
}

void ATIForceSensor::close()
{
    if (m_task)
    {
        DAQmxStopTask((TaskHandle)m_task);
        DAQmxClearTask((TaskHandle)m_task);
        m_task = NULL;
    }
    m_initialized = false;
}
