// SPDX-License-Identifier: BSD-2-Clause-Patent
// Numeric IORegistry telemetry publisher for ErhaiStatus on sheng (SM8550).
// Publishes cached CPU frequency, thermal ceiling, die temperatures, speed limit,
// refresh rate, and max GPU clock every 1000 ms (pauses while sleeping or panel off).
// Zero MMIO and zero locks on read paths.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include "ThermalProbe.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
void sheng_telemetry_static_init(void) __asm__("__GLOBAL__sub_I_ShengTelemetry.cpp");
extern volatile uint32_t native_cpufreq_cur_khz[3] __attribute__((weak_import));
extern volatile uint32_t native_cpufreq_cap_khz[3] __attribute__((weak_import));
extern volatile uint32_t native_cpufreq_max_khz[3] __attribute__((weak_import));
extern volatile uint32_t native_thermal_info[9] __attribute__((weak_import));
extern volatile int32_t native_thermal_now[THERMAL_GROUPS] __attribute__((weak_import));
extern volatile uint32_t sheng_thermal_pressure_level __attribute__((weak_import));
extern volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern uint32_t native_dpu9_get_refresh_hz(void) __attribute__((weak_import));
void sheng_telemetry_probe(void);
}

namespace {
volatile uint32_t gStarted;
constexpr uint32_t kPeriodMs = 1000u;
constexpr uint32_t kShengRefreshHz = 120u;
constexpr uint32_t kShengGpuMaxMhz = 680u;
}  // namespace

class ShengTelemetry : public IOService {
    OSDeclareDefaultStructors(ShengTelemetry)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *timer = nullptr;

    void setU32(const char *key, uint32_t val) {
        setProperty(key, static_cast<unsigned long long>(val), 32);
    }

    void setS32(const char *key, int32_t val) {
        OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(static_cast<int64_t>(val)), 32);
        if (n) {
            setProperty(key, n);
            n->release();
        }
    }

    void update() {
        static const char *const kCurKeys[3] = { "cpu0-current-khz", "cpu1-current-khz", "cpu2-current-khz" };
        static const char *const kMaxKeys[3] = { "cpu0-max-khz", "cpu1-max-khz", "cpu2-max-khz" };
        static const char *const kCapKeys[3] = { "cpu0-ceiling-khz", "cpu1-ceiling-khz", "cpu2-ceiling-khz" };

        uint32_t minSpeedPct = 100u;
        bool haveRatio = false;
        for (unsigned d = 0; d < 3u; ++d) {
            const uint32_t cur = &native_cpufreq_cur_khz[0] ? __atomic_load_n(&native_cpufreq_cur_khz[d], __ATOMIC_ACQUIRE) : 0u;
            const uint32_t mx  = &native_cpufreq_max_khz[0] ? __atomic_load_n(&native_cpufreq_max_khz[d], __ATOMIC_ACQUIRE) : 0u;
            const uint32_t cap = &native_cpufreq_cap_khz[0] ? __atomic_load_n(&native_cpufreq_cap_khz[d], __ATOMIC_ACQUIRE) : 0u;
            if (cur) setU32(kCurKeys[d], cur);
            if (mx)  setU32(kMaxKeys[d], mx);
            if (cap) setU32(kCapKeys[d], cap);
            if (mx && cap) {
                const uint32_t pct = cap >= mx ? 100u : static_cast<uint32_t>((uint64_t)cap * 100ull / mx);
                if (!haveRatio || pct < minSpeedPct) {
                    minSpeedPct = pct;
                    haveRatio = true;
                }
            }
        }
        if (&native_thermal_info[0] && __atomic_load_n(&native_thermal_info[0], __ATOMIC_ACQUIRE) == 2u && &native_thermal_now[0]) {
            int32_t hotCpu = THERMAL_NONE;
            for (unsigned g = THERMAL_GROUP_CPU_D0; g <= THERMAL_GROUP_CPUSS; ++g) {
                const int32_t v = __atomic_load_n(&native_thermal_now[g], __ATOMIC_ACQUIRE);
                if (v != THERMAL_NONE && (hotCpu == THERMAL_NONE || v > hotCpu)) hotCpu = v;
            }
            if (hotCpu != THERMAL_NONE) setS32("hottest-cpu-deci-c", hotCpu / 100);
            const int32_t gpuMc = __atomic_load_n(&native_thermal_now[THERMAL_GROUP_GPU], __ATOMIC_ACQUIRE);
            if (gpuMc != THERMAL_NONE) setS32("gpu-temp-deci-c", gpuMc / 100);
            const int32_t skinMc = __atomic_load_n(&native_thermal_now[THERMAL_GROUP_OTHER], __ATOMIC_ACQUIRE);
            if (skinMc != THERMAL_NONE) setS32("skin-mC", skinMc);
        }
        if (!haveRatio && &sheng_thermal_pressure_level) {
            const uint32_t p = __atomic_load_n(&sheng_thermal_pressure_level, __ATOMIC_ACQUIRE);
            minSpeedPct = p >= 4u ? 25u : (100u - p * 15u);
        }
        if (minSpeedPct < 10u) minSpeedPct = 10u;
        if (minSpeedPct > 100u) minSpeedPct = 100u;
        setU32("cpu-speed-limit", minSpeedPct);
        const uint32_t hz = &native_dpu9_get_refresh_hz ? native_dpu9_get_refresh_hz() : 0u;
        setU32("refresh-hz", (hz >= 30u && hz <= 240u) ? hz : kShengRefreshHz);
        setU32("gpu-max-mhz", kShengGpuMaxMhz);
    }

    static void tickFired(OSObject *owner, IOTimerEventSource *) {
        ShengTelemetry *self = static_cast<ShengTelemetry *>(owner);
        const bool sleeping = &sheng_system_sleeping && __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0u;
        const bool panelOff = &native_legacy_panel_off && __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0u;
        if (!sleeping && !panelOff) {
            self->update();
        }
        if (self->timer) self->timer->setTimeoutMS(kPeriodMs);
    }

public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        update();
        loop = IOWorkLoop::workLoop();
        timer = IOTimerEventSource::timerEventSource(this, &ShengTelemetry::tickFired);
        if (!loop || !timer || loop->addEventSource(timer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(timer);
            OSSafeReleaseNULL(loop);
            return false;
        }
        timer->setTimeoutMS(kPeriodMs);
        registerService();
        return true;
    }

    void stop(IOService *provider) override {
        if (timer) {
            timer->cancelTimeout();
            if (loop) loop->removeEventSource(timer);
            OSSafeReleaseNULL(timer);
        }
        OSSafeReleaseNULL(loop);
        IOService::stop(provider);
    }
};

OSDefineMetaClassAndStructors(ShengTelemetry, IOService)

extern "C" void sheng_telemetry_probe(void)
{
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    const OSSymbol *sym = OSSymbol::withCString("ShengTelemetry");
    const bool taken = sym && OSMetaClass::getMetaClassWithName(sym);
    OSSafeReleaseNULL(sym);
    if (taken) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return;
    sheng_telemetry_static_init();
    if (OSMetaClass::postModLoad(handle)) return;
    ShengTelemetry *svc = OSTypeAlloc(ShengTelemetry);
    if (!svc || !svc->init()) {
        OSSafeReleaseNULL(svc);
        return;
    }
    IOService *platform = IOService::getPlatform();
    if (!svc->attach(platform)) {
        svc->release();
        return;
    }
    if (!svc->start(platform)) {
        svc->detach(platform);
        svc->release();
        return;
    }
    svc->release();
}
