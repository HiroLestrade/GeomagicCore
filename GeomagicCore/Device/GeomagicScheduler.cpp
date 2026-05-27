#include "stdafx.h"
#include "GeomagicScheduler.h"
#include "GeomagicDevice.h"

#include <algorithm>

GeomagicScheduler& GeomagicScheduler::instance()
{
    static GeomagicScheduler s;
    return s;
}

GeomagicScheduler::GeomagicScheduler()
    : m_handle(0)
{
    InitializeCriticalSection(&m_cs);
}

GeomagicScheduler::~GeomagicScheduler()
{
    stopScheduler();
    DeleteCriticalSection(&m_cs);
}

void GeomagicScheduler::stopScheduler()
{
    if (m_handle)
    {
        hdUnschedule(m_handle);
        hdStopScheduler();
        m_handle = 0;
    }
}

void GeomagicScheduler::registerDevice(GeomagicDevice* device)
{
    EnterCriticalSection(&m_cs);
    m_devices.push_back(device);
    LeaveCriticalSection(&m_cs);
    // Caller must invoke startAll() once all devices have been initialized.
}

void GeomagicScheduler::startAll()
{
    EnterCriticalSection(&m_cs);

    stopScheduler();

    if (!m_devices.empty())
    {
        m_handle = hdScheduleAsynchronous(servoCallback, this, HD_DEFAULT_SCHEDULER_PRIORITY);
        hdStartScheduler();
        Sleep(500);
    }

    LeaveCriticalSection(&m_cs);
}

void GeomagicScheduler::unregisterDevice(GeomagicDevice* device)
{
    EnterCriticalSection(&m_cs);

    stopScheduler();
    m_devices.erase(std::remove(m_devices.begin(), m_devices.end(), device), m_devices.end());

    if (!m_devices.empty())
    {
        m_handle = hdScheduleAsynchronous(servoCallback, this, HD_DEFAULT_SCHEDULER_PRIORITY);
        hdStartScheduler();
        Sleep(500);
    }

    LeaveCriticalSection(&m_cs);
}

HDCallbackCode HDCALLBACK GeomagicScheduler::servoCallback(void* pUserData)
{
    GeomagicScheduler* self = static_cast<GeomagicScheduler*>(pUserData);

    for (GeomagicDevice* dev : self->m_devices)
        dev->runFrame();

    return HD_CALLBACK_CONTINUE;
}
