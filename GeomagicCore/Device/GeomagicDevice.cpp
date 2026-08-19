#include "stdafx.h"
#include "GeomagicDevice.h"
#include "GeomagicScheduler.h"

#include <HDU/hduError.h>
#include <Windows.h>

static HDCallbackCode HDCALLBACK calibrationStatusCallback(void* pUserData)
{
    HDenum* pStatus = (HDenum*)pUserData;

    HHD hHD = hdGetCurrentDevice();
    hdBeginFrame(hHD);

    int supportedCalibrationStyles;
    hdGetIntegerv(HD_CALIBRATION_STYLE, &supportedCalibrationStyles);

    if (supportedCalibrationStyles & HD_CALIBRATION_ENCODER_RESET ||
        supportedCalibrationStyles & HD_CALIBRATION_INKWELL)
    {
        hdUpdateCalibration(supportedCalibrationStyles);
    }

    hdEndFrame(hHD);
    return HD_CALLBACK_DONE;
}

GeomagicDevice::GeomagicDevice()
    : m_hHD(HD_INVALID_HANDLE)
    , m_initialized(false)
{
    m_q[0]    = m_q[1]    = m_q[2]    = 0.0;
    m_taus[0] = m_taus[1] = m_taus[2] = 0.0;
}

GeomagicDevice::~GeomagicDevice()
{
    if (m_initialized)
    {
        // GeomagicScheduler stops the scheduler before removing this device,
        // so hdDisableDevice is called only after the servo loop has stopped.
        GeomagicScheduler::instance().unregisterDevice(this);
        hdDisableDevice(m_hHD);
        m_hHD = HD_INVALID_HANDLE;
    }
}

bool GeomagicDevice::initialize(const char* deviceName)
{
    HDErrorInfo error;

    // hdInitDevice makes this device current on the calling thread.
    m_hHD = hdInitDevice(deviceName);
    if (HD_DEVICE_ERROR(error = hdGetError()))
        return false;

    if (!hdIsEnabled(HD_FORCE_OUTPUT))
        hdEnable(HD_FORCE_OUTPUT);

    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hdDisableDevice(m_hHD);
        m_hHD = HD_INVALID_HANDLE;
        return false;
    }

    m_initialized = true;

    // registerDevice stops the running scheduler (if any), appends this device,
    // then restarts the scheduler so the shared callback sees the full list.
    GeomagicScheduler::instance().registerDevice(this);
    return true;
}

bool GeomagicDevice::calibrate()
{
    // Make this device current on the calling thread so the synchronous
    // callback targets the right device.
    hdMakeCurrentDevice(m_hHD);
    HDenum status;
    hdScheduleSynchronous(calibrationStatusCallback, &status, HD_DEFAULT_SCHEDULER_PRIORITY);
    return status != HD_CALIBRATION_NEEDS_MANUAL_INPUT;
}

void GeomagicDevice::getJointAngles(double q[3]) const
{
    q[0] = m_q[0];
    q[1] = m_q[1];
    q[2] = m_q[2];
}

void GeomagicDevice::setTorques(const double taus[3])
{
    m_taus[0] = taus[0];
    m_taus[1] = taus[1];
    m_taus[2] = taus[2];
}

double GeomagicDevice::appliedTorque(double tau)
{
    if (tau >  1.0) tau =  1.0;
    if (tau < -1.0) tau = -1.0;
    return tau;
}

void GeomagicDevice::runFrame()
{
    // hdBeginFrame(m_hHD) establishes m_hHD as the current device for reads,
    // matching the pattern used in the CoulombForceDual SDK example.
    hdBeginFrame(m_hHD);

    hdGetDoublev(HD_CURRENT_JOINT_ANGLES, m_state.position);

    m_q[0] = -m_state.position[0];
    m_q[1] = (m_state.position[1] - 3.78  * PI / 180.0) * (90.0 / 88.42);
    m_q[2] = (m_state.position[2] - m_state.position[1] + 6.76 * PI / 180.0 - PI / 2.0) * (45.0 / 43.54);

    // 1500 = empirical N-m -> device-units gain for this unit (includes the
    // motor constants); appliedTorque applies the sign-preserving saturation.
    HDdouble torque[3];
    for (int i = 0; i < 3; i++)
        torque[i] = 1500.0 * appliedTorque(m_taus[i]);
    torque[0] *= -1.0;

    // hdMakeCurrentDevice is required before writes (hdSetDoublev).
    hdMakeCurrentDevice(m_hHD);
    hdSetDoublev(HD_CURRENT_JOINT_TORQUE, torque);

    hdEndFrame(m_hHD);
}
