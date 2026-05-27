#pragma once

#include <vector>
#include <Windows.h>
#include <HD/hd.h>

class GeomagicDevice;

// Singleton that owns the HD scheduler lifecycle and the active device list.
//
// Contract:
//   - registerDevice()   : adds the device to the list. Does NOT start the scheduler.
//   - startAll()         : starts the scheduler with whatever devices are in the list.
//   - unregisterDevice() : stops the scheduler, removes the device, restarts it if
//                          any devices remain.
//
// Callers must initialize ALL devices before calling startAll(), which is the
// sequence required by the OpenHaptics multi-device API.
class GeomagicScheduler
{
public:
    static GeomagicScheduler& instance();

    void registerDevice(GeomagicDevice* device);
    void unregisterDevice(GeomagicDevice* device);
    void startAll();

private:
    GeomagicScheduler();
    ~GeomagicScheduler();

    void stopScheduler();

    static HDCallbackCode HDCALLBACK servoCallback(void* pUserData);

    std::vector<GeomagicDevice*> m_devices;
    HDSchedulerHandle             m_handle;
    CRITICAL_SECTION              m_cs;
};
