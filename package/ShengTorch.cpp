// SPDX-License-Identifier: BSD-2-Clause-Patent
// Rear flash-LED torch service for Xiaomi Pad 6S Pro (sheng, PM8550 SID 1 @ 0xee00, channel 0 only).
// Boot args:
//   sheng-torch=0  disabled (default when omitted)
//   sheng-torch=1  read-only SPMI survey of PPID 0x1ee
//   sheng-torch=2  full control (strict allowlist, RMW + read-back, thermal derate, sleep/shutdown OFF)
// Class registered late via OSMetaClass::preModLoad / postModLoad (matching ThermalLevel.cpp).
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#endif
#include "ShengTorch.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
void sheng_torch_static_init(void) __asm__("__GLOBAL__sub_I_ShengTorch.cpp");
// [0] mode, [1] stage (1 probing, 2 surveyed, 3 ready, <0 error), [2] apid | owner<<16,
// [3] rev | type<<8 | subtype<<16, [4] lit, [5] mA, [6] writes, [7] failures.
volatile int32_t native_torch_stats[8];
void sheng_torch_probe(void);
}

namespace {
struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

bool mapWindow(Window &w, uint64_t phys, uint64_t bytes)
{
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, bytes);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void releaseWindow(Window &w)
{
    if (w.map) w.map->release();
    w = {};
}

uint64_t nowMs()
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

struct TorchCtx {
    br_arbiter arb;
    Window core, cnfg, obs, chn;
    int apid;
    int owner;
    int writable;
};

TorchCtx gHw;
IOLock *gLock;
struct Request {
    bool pending;
    uint32_t ma;
    uint32_t seconds;
};
Request gReq;
st_state gTorch;
uint32_t gMode;
bool gReady;
uint32_t gPublishedMa;
char gState[128] = "starting";
char gSurveyText[192] = "";
IOService *gSelf;
volatile uint32_t gStarted;

int busRead(void *ctx, uint8_t reg, uint8_t *val)
{
    TorchCtx *c = static_cast<TorchCtx *>(ctx);
    if (!c || !c->obs.va || c->apid < 0) return -1;
    return br_read8(c->obs.va, &c->arb, c->apid, reg, val);
}

int busWrite(void *ctx, uint8_t reg, uint8_t val)
{
    TorchCtx *c = static_cast<TorchCtx *>(ctx);
    if (!c || !c->chn.va || !c->writable) return -1;
    /* gHw.chn maps only the single 4 KiB page for c->apid, so channel index is 0. */
    int rc = br_write8(c->chn.va, 0, reg, val);
    if (rc == 0) native_torch_stats[6] = native_torch_stats[6] + 1;
    else native_torch_stats[7] = native_torch_stats[7] + 1;
    return rc;
}

void publishState(IOService *self)
{
    if (!self || !gLock) return;
    IOLockLock(gLock);
    char state[sizeof(gState)];
    strlcpy(state, gState, sizeof(state));
    const bool lit = gTorch.lit != 0;
    const uint32_t ma = gTorch.lit ? gTorch.ma : 0u;
    const bool changed = (ma != gPublishedMa);
    gPublishedMa = ma;
    IOLockUnlock(gLock);

    native_torch_stats[4] = lit ? 1 : 0;
    native_torch_stats[5] = static_cast<int32_t>(ma);
    self->setProperty("sheng-torch-state", state);
    self->setProperty("sheng-torch-lit", lit);
    self->setProperty("sheng-torch-ma", static_cast<unsigned long long>(ma), 32);
    if (changed) {
        self->messageClients(kIOMessageServicePropertyChange, const_cast<char *>("sheng-torch-ma"));
    }
}

void offNow(enum st_reason why)
{
    if (!gLock) return;
    IOLockLock(gLock);
    gReq.pending = false;
    const bool act = gReady && (gTorch.lit || gTorch.need_off);
    const st_outcome o = st_quiesce(&gTorch, why);
    if (act) st_describe(&gTorch, nowMs(), gState, sizeof(gState));
    IOLockUnlock(gLock);
    if (act) {
        IOLog("ShengTorch: off (%s): ok=%d writes=%u rb=%u\n",
              st_reason_name(why), o.steps.ok, o.steps.writes, o.steps.readbacks);
        publishState(gSelf);
    }
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
IOReturn torchSleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t)
{
    switch (message) {
    case kIOMessageSystemWillSleep:
        offNow(ST_REASON_SLEEP);
        break;
    case kIOMessageSystemWillNotSleep:
    case kIOMessageSystemHasPoweredOn:
        if (gLock) {
            IOLockLock(gLock);
            st_resume(&gTorch);
            IOLockWakeup(gLock, &gReq, false);
            IOLockUnlock(gLock);
        }
        break;
    default:
        break;
    }
    return kIOReturnSuccess;
}
#endif
}  // namespace

class ShengTorch : public IOService {
    OSDeclareDefaultStructors(ShengTorch)
    static void threadEntry(void *self, wait_result_t);
    void run();
    void serve();

public:
    bool start(IOService *provider) override;
    IOReturn setProperties(OSObject *properties) override;
    void systemWillShutdown(IOOptionBits specifier) override;
};

OSDefineMetaClassAndStructors(ShengTorch, IOService)

bool ShengTorch::start(IOService *provider)
{
    if (!IOService::start(provider)) return false;
    setProperty("sheng-torch", static_cast<unsigned long long>(gMode), 32);
    setProperty("sheng-torch-lit", false);
    setProperty("sheng-torch-ma", 0ull, 32);
    setProperty("sheng-torch-state", "starting");
    gSelf = this;
    thread_t t = nullptr;
    if (kernel_thread_start(&ShengTorch::threadEntry, this, &t) != KERN_SUCCESS) {
        native_torch_stats[1] = -1;
        setProperty("sheng-torch-state", "unavailable: thread failed");
        return false;
    }
    thread_deallocate(t);
    registerService();
    return true;
}

void ShengTorch::threadEntry(void *self, wait_result_t)
{
    thread_set_thread_name(current_thread(), "sheng-torch");
    static_cast<ShengTorch *>(self)->run();
}

void ShengTorch::run()
{
    native_torch_stats[1] = 1;
    if (!mapWindow(gHw.core, ST_SPMI_CORE, ST_SPMI_CORE_BYTES) ||
        !mapWindow(gHw.cnfg, ST_SPMI_CNFG, ST_SPMI_CNFG_BYTES)) {
        releaseWindow(gHw.core);
        releaseWindow(gHw.cnfg);
        native_torch_stats[1] = -2;
        IOLockLock(gLock);
        strlcpy(gState, "unavailable: spmi map failed", sizeof(gState));
        IOLockUnlock(gLock);
        publishState(this);
        return;
    }

    gHw.arb = { gHw.core.va, gHw.cnfg.va, ST_SPMI_EE };
    br_found found = {};
    int frc = st_find_apid(&gHw.arb, ST_FLASH_PPID, &found);
    gHw.apid = found.apid;
    gHw.owner = found.owner;
    native_torch_stats[2] = (found.apid >= 0 ? (found.apid & 0xffff) : 0xffff) |
                            ((found.owner & 0xff) << 16);
    if (frc != 0 || found.apid < 0) {
        releaseWindow(gHw.core);
        releaseWindow(gHw.cnfg);
        native_torch_stats[1] = -3;
        IOLockLock(gLock);
        snprintf(gState, sizeof(gState), "unavailable: PPID 0x1ee not found (rc=%d)", frc);
        IOLockUnlock(gLock);
        publishState(this);
        return;
    }

    const uint64_t obsBytes = ((uint64_t)BR_OBS_APID_STRIDE * found.apids + 0xfffu) & ~0xfffull;
    if (!mapWindow(gHw.obs, ST_SPMI_OBS, obsBytes)) {
        releaseWindow(gHw.core);
        releaseWindow(gHw.cnfg);
        native_torch_stats[1] = -4;
        IOLockLock(gLock);
        strlcpy(gState, "unavailable: spmi observer map failed", sizeof(gState));
        IOLockUnlock(gLock);
        publishState(this);
        return;
    }

    st_bus roBus = { &gHw, busRead, nullptr };
    st_survey s = {};
    st_run_survey(&roBus, &s);
    native_torch_stats[3] = (int32_t)((uint32_t)s.revision | ((uint32_t)s.type << 8) | ((uint32_t)s.subtype << 16));
    const char *refusal = st_write_refusal(&s, found.apid, found.owner);
    snprintf(gSurveyText, sizeof(gSurveyText),
             "rev=0x%02x type=0x%02x sub=0x%02x apid=%d ee=%d ch0_it=%u ires=0x%02x en=0x%02x/%02x sts=%02x/%02x/%02x %s",
             s.revision, s.type, s.subtype, found.apid, found.owner,
             s.reg[ST_REG_ITARGET0] & ST_ITARGET_MASK, s.reg[ST_REG_IRES] & 0x0fu,
             s.reg[ST_REG_MODULE_EN], s.reg[ST_REG_CHAN_EN],
             s.reg[ST_REG_STATUS1], s.reg[ST_REG_STATUS2], s.reg[ST_REG_STATUS3],
             refusal ? refusal : "writable");
    setProperty("sheng-torch-survey", gSurveyText);
    IOLog("ShengTorch: survey %s\n", gSurveyText);
    native_torch_stats[1] = 2;

    if (gMode < 2u || refusal) {
        IOLockLock(gLock);
        if (gMode < 2u) {
            strlcpy(gState, "unavailable: read-only survey (sheng-torch=1)", sizeof(gState));
        } else {
            snprintf(gState, sizeof(gState), "unavailable: %s", refusal);
            native_torch_stats[1] = -5;
        }
        IOLockUnlock(gLock);
        publishState(this);
        releaseWindow(gHw.obs);
        releaseWindow(gHw.core);
        releaseWindow(gHw.cnfg);
        return;
    }

    /* Map ONLY the single 4 KiB write channel page for this flash APID. */
    const uint64_t chnPhys = (uint64_t)ST_SPMI_CHN + (uint64_t)BR_CHNL_APID_STRIDE * (uint32_t)found.apid;
    if (!mapWindow(gHw.chn, chnPhys, 0x1000u)) {
        native_torch_stats[1] = -6;
        IOLockLock(gLock);
        strlcpy(gState, "unavailable: write channel map failed", sizeof(gState));
        IOLockUnlock(gLock);
        publishState(this);
        releaseWindow(gHw.obs);
        releaseWindow(gHw.core);
        releaseWindow(gHw.cnfg);
        return;
    }

    gHw.writable = 1;
    st_bus rwBus = { &gHw, busRead, busWrite };
    IOLockLock(gLock);
    st_init(&gTorch, &rwBus);
    gReady = true;
    const st_outcome boot = st_check_boot_state(&gTorch, &s);
    st_describe(&gTorch, nowMs(), gState, sizeof(gState));
    IOLockUnlock(gLock);
    native_torch_stats[1] = 3;
    if (boot.reason == ST_REASON_BOOT_FOUND_ON) {
        IOLog("ShengTorch: was lit at boot, turned off ok=%d\n", boot.steps.ok);
    }
    publishState(this);
    serve();
}

void ShengTorch::serve()
{
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    IONotifier *sleepNotifier = nullptr;
    unsigned notifierTries = 0;
#endif
    for (;;) {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (!sleepNotifier && notifierTries < 240u) {
            if (IOService::getPMRootDomain()) {
                sleepNotifier = registerSleepWakeInterest(&torchSleepWake, nullptr, nullptr);
            }
            ++notifierTries;
        }
#endif
        IOLockLock(gLock);
        if (!gReq.pending) {
            const uint64_t now = nowMs();
            const bool active = (gTorch.power_block == ST_REASON_NONE) && (gTorch.lit || gTorch.need_off);
            uint32_t waitMs = active ? 1000u : 60000u;
            if (gTorch.lit && gTorch.deadline_ms != UINT64_MAX && gTorch.deadline_ms < now + waitMs) {
                waitMs = gTorch.deadline_ms > now ? static_cast<uint32_t>(gTorch.deadline_ms - now) : 1u;
            }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            if (!active && !sleepNotifier && notifierTries < 240u) waitMs = 250u;
#endif
            uint64_t deadline = 0;
            clock_interval_to_deadline(waitMs, kMillisecondScale, &deadline);
            IOLockSleepDeadline(gLock, &gReq, deadline, THREAD_UNINT);
        }
        const uint64_t now = nowMs();
        const bool operational = (gTorch.power_block == ST_REASON_NONE);
        const Request r = gReq;
        gReq.pending = false;
        st_outcome o = {};
        bool acted = false, polled = false;
        if (r.pending && operational) {
            o = st_request(&gTorch, now, r.ma, r.seconds);
            acted = true;
        } else if (operational && (gTorch.lit || gTorch.need_off)) {
            o = st_poll(&gTorch, now);
            polled = true;
        }
        st_describe(&gTorch, now, gState, sizeof(gState));
        IOLockUnlock(gLock);

        if (acted) {
            IOLog("ShengTorch: req %u mA %u s -> lit=%d ma=%u reason=%s ok=%d w=%u rb=%u ref=%u\n",
                  r.ma, r.seconds, o.lit, o.ma, st_reason_name(o.reason),
                  o.steps.ok, o.steps.writes, o.steps.readbacks, o.steps.refused);
            publishState(this);
        } else if (polled && !o.lit) {
            IOLog("ShengTorch: guard off (%s) ok=%d\n", st_reason_name(o.reason), o.steps.ok);
            publishState(this);
        }
    }
}

IOReturn ShengTorch::setProperties(OSObject *properties)
{
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) return kIOReturnBadArgument;
    OSObject *setObj = dict->getObject("sheng-torch-set");
    if (!setObj) return kIOReturnUnsupported;
    if (gMode < 2u || !gLock) return kIOReturnUnsupported;
    task_t caller = current_task();
    if (IOUserClient::clientHasPrivilege(caller, kIOClientPrivilegeLocalUser) != kIOReturnSuccess &&
        IOUserClient::clientHasPrivilege(caller, kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
        return kIOReturnNotPrivileged;
    }
    uint32_t ma = 0u;
    if (OSNumber *n = OSDynamicCast(OSNumber, setObj)) {
        uint64_t raw = n->unsigned64BitValue();
        ma = raw > ST_HARD_MAX_MA ? ST_HARD_MAX_MA : static_cast<uint32_t>(raw);
    } else if (OSBoolean *b = OSDynamicCast(OSBoolean, setObj)) {
        ma = b->isTrue() ? ST_DEFAULT_MA : 0u;
    } else {
        return kIOReturnBadArgument;
    }
    uint32_t seconds = 0u;
    if (OSObject *secObj = dict->getObject("sheng-torch-seconds")) {
        OSNumber *sn = OSDynamicCast(OSNumber, secObj);
        if (!sn) return kIOReturnBadArgument;
        uint64_t rawSec = sn->unsigned64BitValue();
        seconds = rawSec > ST_MAX_SECONDS ? ST_MAX_SECONDS : static_cast<uint32_t>(rawSec);
    }
    IOLockLock(gLock);
    const bool ready = gReady && gTorch.power_block == ST_REASON_NONE;
    if (ready) {
        gReq.pending = true;
        gReq.ma = ma;
        gReq.seconds = seconds;
        IOLockWakeup(gLock, &gReq, false);
    }
    IOLockUnlock(gLock);
    return ready ? kIOReturnSuccess : kIOReturnNotReady;
}

void ShengTorch::systemWillShutdown(IOOptionBits specifier)
{
    offNow(ST_REASON_SHUTDOWN);
    IOService::systemWillShutdown(specifier);
}

extern "C" void sheng_torch_probe(void)
{
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    uint32_t mode = 0u;
    PE_parse_boot_argn("sheng-torch", &mode, sizeof(mode));
    if (!mode) return;
    if (mode > 2u) mode = 2u;
    gMode = mode;
    native_torch_stats[0] = static_cast<int32_t>(mode);
    gLock = IOLockAlloc();
    if (!gLock) {
        native_torch_stats[1] = -10;
        return;
    }
    const OSSymbol *sym = OSSymbol::withCString("ShengTorch");
    const bool taken = sym && OSMetaClass::getMetaClassWithName(sym);
    OSSafeReleaseNULL(sym);
    if (taken) {
        native_torch_stats[1] = -11;
        return;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        native_torch_stats[1] = -12;
        return;
    }
    sheng_torch_static_init();
    if (OSMetaClass::postModLoad(handle)) {
        native_torch_stats[1] = -13;
        return;
    }
    ShengTorch *svc = OSTypeAlloc(ShengTorch);
    if (!svc || !svc->init()) {
        OSSafeReleaseNULL(svc);
        native_torch_stats[1] = -14;
        return;
    }
    IOService *platform = IOService::getPlatform();
    if (!svc->attach(platform)) {
        svc->release();
        native_torch_stats[1] = -15;
        return;
    }
    if (!svc->start(platform)) {
        svc->detach(platform);
        svc->release();
        native_torch_stats[1] = -16;
        return;
    }
    svc->release();
}
