// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS IOHIDEventService for the SM8550 ADSP QSH Ambient Light Sensor.
// Publishes a built-in AppleVendor ALS service (UsagePage 0xFF00 / Usage 0x04, Built-In = true,
// kUSBContainerID matching the built-in display, crgb = 1 when spectral channels are enabled)
// so CoreBrightness exposes native Auto-Brightness and True Tone (Harmony) and consumes live
// hardware lux + CIE 1931 XYZ / CCT events.
#include <IOKit/hid/IOHIDEventService.h>
#include <IOKit/hid/IOHIDEvent.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "ShengAlsHidCore.h"
#include "ShengAlsColorCore.h"

// [0] stage (0=off, 1=started, <0=err), [1] reports_in, [2] events_dispatched, [3] copy_events,
// [4] report_interval_sets, [5] last_lux, [6] report_interval_us, [7] reserved
extern "C" {
volatile int32_t native_als_hid_stats[8];
// [0] color_enabled (crgb), [1] has_valid_color, [2] last_cct_k, [3] last_mat_idx,
// [4] last_ir_g_milli, [5] last_x_milli, [6] last_z_milli, [7] color_events_dispatched
volatile int32_t native_als_hid_color[8];

IOHIDEvent *sheng_iohid_als_color_event(uint64_t ts, uint32_t level, uint8_t colorSpace,
                                        double c0, double c1, double c2, uint32_t options)
    __asm__("__ZN10IOHIDEvent23ambientLightSensorEventEyjhdddj");
void sheng_iohid_event_set_double(IOHIDEvent *ev, uint32_t field, double value, uint32_t options)
    __asm__("__ZN10IOHIDEvent14setDoubleValueEjdj");
}

namespace {
constexpr uint8_t  kShengHidColorSpaceXYZ       = 1u;
constexpr uint32_t kShengHidFieldAlsColorTemp   = (12u << 16) | 10u;
constexpr uint32_t kShengHidFieldAlsIlluminance = (12u << 16) | 11u;
constexpr double   kShengAlsCctDeltaK           = 100.0;
} // namespace

class ShengAlsHidService;
static ShengAlsHidService *volatile gAlsHidService = nullptr;

class ShengAlsHidService : public IOHIDEventService {
    OSDeclareDefaultStructors(ShengAlsHidService)

    IOWorkLoop *workLoop = nullptr;
    IOTimerEventSource *dispatchTimer = nullptr;
    IOLock *stateLock = nullptr;
    OSString *transportStr = nullptr;
    OSString *manufacturerStr = nullptr;
    OSString *productStr = nullptr;

    ShengAlsHidFilter filter{};
    ShengAlsColorSample lastColor{};
    double lastEmittedCct = 0.0;
    uint32_t pendingMlux = 0u;
    uint32_t pendingIr = 0u;
    uint32_t pendingR = 0u;
    uint32_t pendingG = 0u;
    uint32_t pendingB = 0u;
    uint32_t lastLux = 0u;
    uint32_t lastMlux = 0u;
    bool pendingValid = false;
    bool pendingHasColor = false;
    bool hasSample = false;
    bool hasEmittedColor = false;
    bool colorEnabled = true;

    static uint64_t nowMs() {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns / NSEC_PER_MSEC;
    }

    static IOHIDEvent *makeEvent(uint32_t lux, uint32_t mlux, bool useColor, const ShengAlsColorSample &cs) {
        const uint64_t now = mach_absolute_time();
        if (useColor) {
            const double illum = cs.valid ? cs.lux : (static_cast<double>(mlux) / 1000.0);
            const double x = cs.valid ? cs.xyz[0] : 0.0;
            const double y = cs.valid ? cs.xyz[1] : 0.0;
            const double z = cs.valid ? cs.xyz[2] : 0.0;
            IOHIDEvent *ev = sheng_iohid_als_color_event(
                now, lux, kShengHidColorSpaceXYZ, x, y, z, 0u);
            if (ev) {
                if (cs.valid) {
                    sheng_iohid_event_set_double(ev, kShengHidFieldAlsColorTemp, cs.cct, 0u);
                }
                sheng_iohid_event_set_double(ev, kShengHidFieldAlsIlluminance, illum, 0u);
                return ev;
            }
        }
        return IOHIDEvent::ambientLightSensorEvent(now, lux, 0u, 0u, 0u, 0u, 0u);
    }

    void publishContainerID() {
        uint64_t seed = 0;
        if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
            OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
            if (id && id->getLength() >= sizeof(seed)) {
                memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
            }
            chosen->release();
        }
        char uuid[37];
        sheng_als_format_container_uuid(seed, uuid);
        setProperty("kUSBContainerID", uuid);
    }

    static void dispatchTimerFired(OSObject *owner, IOTimerEventSource *) {
        ShengAlsHidService *self = OSDynamicCast(ShengAlsHidService, owner);
        if (self) self->flushPending();
    }

    void flushPending() {
        if (!stateLock) return;
        uint32_t mlux = 0u, irBits = 0u, rBits = 0u, gBits = 0u, bBits = 0u;
        bool valid = false, hasColor = false;
        IOLockLock(stateLock);
        if (pendingValid) {
            mlux = pendingMlux;
            irBits = pendingIr;
            rBits = pendingR;
            gBits = pendingG;
            bBits = pendingB;
            hasColor = pendingHasColor;
            pendingValid = false;
            valid = true;
        }
        IOLockUnlock(stateLock);
        if (!valid) return;

        const uint32_t lux = sheng_als_mlux_to_lux(mlux);
        ShengAlsColorSample cs{};
        if (colorEnabled && hasColor) {
            (void)sheng_als_stk3bcx_compute(mlux, irBits, rBits, gBits, bBits, &cs);
        }

        const uint64_t ms = nowMs();
        bool emit = false;
        IOLockLock(stateLock);
        lastLux = lux;
        lastMlux = mlux;
        hasSample = true;
        if (cs.valid) {
            lastColor = cs;
        } else {
            lastColor = {};
            lastColor.lux = static_cast<double>(mlux) / 1000.0;
        }
        emit = sheng_als_hid_filter_accept(&filter, lux, ms) != 0;
        if (cs.valid && (!hasEmittedColor || sheng_als_double_abs(cs.cct - lastEmittedCct) >= kShengAlsCctDeltaK)) {
            emit = true;
            filter.has_dispatched = 1u;
            filter.last_lux = lux;
            filter.last_dispatch_ms = ms;
        }
        if (emit && cs.valid) {
            hasEmittedColor = true;
            lastEmittedCct = cs.cct;
        }
        IOLockUnlock(stateLock);

        native_als_hid_stats[5] = static_cast<int32_t>(lux);
        if (cs.valid) {
            const double sum = cs.xyz[0] + cs.xyz[1] + cs.xyz[2];
            const int32_t cctInt = static_cast<int32_t>(cs.cct + 0.5);
            const int32_t xm = sum > 0.0 ? static_cast<int32_t>((cs.xyz[0] / sum) * 1000.0 + 0.5) : 0;
            const int32_t zm = sum > 0.0 ? static_cast<int32_t>((cs.xyz[2] / sum) * 1000.0 + 0.5) : 0;
            native_als_hid_color[1] = 1;
            native_als_hid_color[2] = cctInt;
            native_als_hid_color[3] = static_cast<int32_t>(cs.mat_idx);
            native_als_hid_color[4] = static_cast<int32_t>(cs.ir_g_milli);
            native_als_hid_color[5] = xm;
            native_als_hid_color[6] = zm;
            if (emit) {
                setProperty("CurrentCCT", static_cast<unsigned long long>(cctInt), 32);
            }
        }
        if (!emit) return;

        setProperty("CurrentLux", static_cast<unsigned long long>(lux), 32);
        setProperty("CurrentLuxValue", static_cast<unsigned long long>(lux), 32);
        IOHIDEvent *event = makeEvent(lux, mlux, colorEnabled, cs);
        if (event) {
            dispatchEvent(event, 0u);
            event->release();
            native_als_hid_stats[2] = native_als_hid_stats[2] + 1;
            if (colorEnabled && cs.valid) {
                native_als_hid_color[7] = native_als_hid_color[7] + 1;
            }
        }
    }

public:
    IOWorkLoop *getWorkLoop() const override {
        return workLoop;
    }

    bool handleStart(IOService *provider) override {
        if (!IOHIDEventService::handleStart(provider)) return false;

        stateLock = IOLockAlloc();
        workLoop = IOWorkLoop::workLoop();
        if (!stateLock || !workLoop) return false;

        dispatchTimer = IOTimerEventSource::timerEventSource(this, &ShengAlsHidService::dispatchTimerFired);
        if (!dispatchTimer || workLoop->addEventSource(dispatchTimer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(dispatchTimer);
            return false;
        }

        transportStr = OSString::withCString("ADSP");
        manufacturerStr = OSString::withCString("Xiaomi");
        productStr = OSString::withCString("als");
        if (!transportStr || !manufacturerStr || !productStr) return false;

        sheng_als_hid_filter_init(&filter, SHENG_ALS_HID_DEFAULT_INTERVAL_US);

        unsigned alsColorArg = 1u;
        (void)PE_parse_boot_argn("als-color", &alsColorArg, sizeof(alsColorArg));
        colorEnabled = (alsColorArg != 0u);
        for (unsigned i = 0u; i < 8u; ++i) native_als_hid_color[i] = 0;
        native_als_hid_color[0] = colorEnabled ? 1 : 0;

        setProperty("Built-In", true);
        setProperty("HIDServiceSupport", true);
        setProperty("Orientation", 1ULL, 32);
        setProperty("Placement", 1ULL, 32);
        setProperty("ALSSensorType", 0ULL, 32);
        if (colorEnabled) {
            setProperty("crgb", 1ULL, 32);
        }
        publishContainerID();

        native_als_hid_stats[6] = static_cast<int32_t>(filter.report_interval_us);
        __atomic_store_n(&gAlsHidService, this, __ATOMIC_RELEASE);
        native_als_hid_stats[0] = 1;
        return true;
    }

    void handleStop(IOService *provider) override {
        ShengAlsHidService *expected = this;
        (void)__atomic_compare_exchange_n(&gAlsHidService, &expected, nullptr, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
        native_als_hid_stats[0] = 0;
        if (dispatchTimer) {
            dispatchTimer->cancelTimeout();
            if (workLoop) workLoop->removeEventSource(dispatchTimer);
            OSSafeReleaseNULL(dispatchTimer);
        }
        IOHIDEventService::handleStop(provider);
    }

    void free() override {
        ShengAlsHidService *expected = this;
        (void)__atomic_compare_exchange_n(&gAlsHidService, &expected, nullptr, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
        if (dispatchTimer) {
            dispatchTimer->cancelTimeout();
            if (workLoop) workLoop->removeEventSource(dispatchTimer);
            OSSafeReleaseNULL(dispatchTimer);
        }
        OSSafeReleaseNULL(transportStr);
        OSSafeReleaseNULL(manufacturerStr);
        OSSafeReleaseNULL(productStr);
        OSSafeReleaseNULL(workLoop);
        if (stateLock) {
            IOLockFree(stateLock);
            stateLock = nullptr;
        }
        IOHIDEventService::free();
    }

    OSString *getTransport() override { return transportStr; }
    OSString *getManufacturer() override { return manufacturerStr; }
    OSString *getProduct() override { return productStr; }
    UInt32 getLocationID() override { return 5u; }
    UInt32 getVendorID() override { return 0u; }
    UInt32 getProductID() override { return 0u; }
    UInt32 getPrimaryUsagePage() override { return SHENG_ALS_HID_USAGE_PAGE_APPLE_VENDOR; }
    UInt32 getPrimaryUsage() override { return SHENG_ALS_HID_USAGE_ALS; }

    UInt32 getReportInterval() override {
        if (!stateLock) return SHENG_ALS_HID_DEFAULT_INTERVAL_US;
        IOLockLock(stateLock);
        const UInt32 interval = filter.report_interval_us;
        IOLockUnlock(stateLock);
        return interval;
    }

    IOReturn setSystemProperties(OSDictionary *properties) override {
        if (properties && stateLock) {
            if (OSNumber *ri = OSDynamicCast(OSNumber, properties->getObject("ReportInterval"))) {
                const uint32_t clamped = sheng_als_clamp_report_interval_us(ri->unsigned32BitValue());
                IOLockLock(stateLock);
                sheng_als_hid_filter_set_interval(&filter, clamped);
                IOLockUnlock(stateLock);
                setProperty("ReportInterval", static_cast<unsigned long long>(clamped), 32);
                native_als_hid_stats[4] = native_als_hid_stats[4] + 1;
                native_als_hid_stats[6] = static_cast<int32_t>(clamped);
            }
        }
        return IOHIDEventService::setSystemProperties(properties);
    }

    IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *, IOOptionBits) override {
        if (type != kIOHIDEventTypeAmbientLightSensor || !stateLock) return nullptr;
        IOLockLock(stateLock);
        const bool ok = hasSample;
        const uint32_t lux = lastLux;
        const uint32_t mlux = lastMlux;
        const ShengAlsColorSample cs = lastColor;
        const bool useColor = colorEnabled;
        IOLockUnlock(stateLock);
        if (!ok) return nullptr;
        native_als_hid_stats[3] = native_als_hid_stats[3] + 1;
        return makeEvent(lux, mlux, useColor, cs);
    }

    IOHIDEvent *copyMatchingEvent(OSDictionary *matching) override {
        if (matching) {
            if (OSNumber *typeNum = OSDynamicCast(OSNumber, matching->getObject("EventType"))) {
                if (typeNum->unsigned32BitValue() != kIOHIDEventTypeAmbientLightSensor) return nullptr;
            }
        }
        return copyEvent(kIOHIDEventTypeAmbientLightSensor, nullptr, 0u);
    }

    void onSample(uint32_t mlux, uint32_t irBits, uint32_t rBits, uint32_t gBits, uint32_t bBits, bool hasColor) {
        if (!stateLock || !dispatchTimer) return;
        IOLockLock(stateLock);
        pendingMlux = mlux;
        pendingIr = irBits;
        pendingR = rBits;
        pendingG = gBits;
        pendingB = bBits;
        pendingHasColor = hasColor;
        pendingValid = true;
        IOLockUnlock(stateLock);
        native_als_hid_stats[1] = native_als_hid_stats[1] + 1;
        dispatchTimer->setTimeoutUS(1);
    }
};

OSDefineMetaClassAndStructors(ShengAlsHidService, IOHIDEventService)

extern "C" IOService *sheng_als_hid_allocate(void) {
    return new ShengAlsHidService;
}

extern "C" int sheng_als_hid_active(void) {
    return __atomic_load_n(&gAlsHidService, __ATOMIC_ACQUIRE) != nullptr ? 1 : 0;
}

extern "C" void sheng_als_hid_report_sample(uint32_t mlux, uint32_t ir_bits, uint32_t r_bits,
                                            uint32_t g_bits, uint32_t b_bits, int has_color) {
    ShengAlsHidService *svc = __atomic_load_n(&gAlsHidService, __ATOMIC_ACQUIRE);
    if (svc) svc->onSample(mlux, ir_bits, r_bits, g_bits, b_bits, has_color != 0);
}

extern "C" void sheng_als_hid_report_lux(uint32_t mlux) {
    sheng_als_hid_report_sample(mlux, 0u, 0u, 0u, 0u, 0);
}
