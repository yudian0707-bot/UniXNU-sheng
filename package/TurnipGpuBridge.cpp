// SPDX-License-Identifier: BSD-2-Clause-Patent
// Board bridge connecting UniXNU-sheng (SM8550 / Adreno 740, 16 KiB CPU / 4 KiB GPU hybrid)
// to TurnipMetal/kernel/ behind opt-in boot-arg gpu-turnip=1.
#include "TurnipGpuBridge.h"
#include "ArmSmmu4K.h"
#include "ArmSmmu4KMmio.h"
#include "ArmSmmu4KProgram.h"
#include "ArmSmmu4KStreams.h"
#include "GpuDevice.h"
#include "GpuUserClient.h"
#include "A740Regs.h"
#include "A740Rings.h"
#include "NativeAdrenoPwrup.h"
#include "GpuIfpc.h"

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern volatile uint32_t native_adreno_cp_aperture[4];
extern volatile uint32_t sheng_system_sleeping __attribute__((weak));
kern_return_t OSKextLoadKextWithIdentifier(const char *);
void turnip_accelerator_static_init(void) __asm__("__GLOBAL__sub_I_TurnipAccelerator.cpp");
IOService *turnip_accelerator_allocate(void);
unsigned turnip_accelerator_instance_size(void);
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                           uint32_t *readback, uint64_t *router) __attribute__((weak));
IOService *native_adreno_published_service(void) __attribute__((weak));
}

namespace {
// Verified A740 register dword offsets from Adreno740/NativeAdrenoA740HwInit.h.
// NOTE: A740_CP_RB_RPTR_ADDR_BV in A740Regs.h is 0x0808 which is actually CP_SQE_CNTL on A740!
// The real CP_BV_RB_RPTR_ADDR on A740 is 0x00a98.
constexpr uint32_t kRegRbbmStatus = 0x00210u;
constexpr uint32_t kRegRbbmStatus1 = 0x00211u;
constexpr uint32_t kRegRbbmStatus2 = 0x00212u;
constexpr uint32_t kRegRbbmStatus3 = 0x00213u;
constexpr uint32_t kRegRbbmInt0Status = 0x00201u;
constexpr uint32_t kRegRbbmIntClearCmd = 0x00037u;
constexpr uint32_t kRegRbbmInt0Mask = 0x00038u;
constexpr uint32_t kRegCpSqeCntl = 0x00808u;
constexpr uint32_t kRegCpHwFault = 0x00821u;
constexpr uint32_t kRegCpIntStatus = 0x00823u;
constexpr uint32_t kRegCpProtectStatus = 0x00824u;
constexpr uint32_t kRegCpSqeStatAddr = 0x00908u;
constexpr uint32_t kRegCpSqeStatData = 0x00909u;
constexpr uint32_t kRegCpIb1Base = 0x00928u;
constexpr uint32_t kRegCpIb1Rem = 0x0092au;
constexpr uint32_t kRegCpIb2Base = 0x0092bu;
constexpr uint32_t kRegCpIb2Rem = 0x0092du;
constexpr uint32_t kRegCpRoqAvailIb1 = 0x00949u;
constexpr uint32_t kRegCpRoqAvailIb2 = 0x0094au;
constexpr uint32_t kRegCpBvHwFault = 0x00a61u;
constexpr uint32_t kRegCpBvRbRptr = 0x00a66u;
constexpr uint32_t kRegCpBvIb1Base = 0x00a6du;
constexpr uint32_t kRegCpBvIb1Rem = 0x00a70u;
constexpr uint32_t kRegCpBvIb2Base = 0x00a71u;
constexpr uint32_t kRegCpBvIb2Rem = 0x00a74u;
constexpr uint32_t kRegCpBvSqeStatAddr = 0x00a87u;
constexpr uint32_t kRegCpBvSqeStatData = 0x00a88u;
constexpr uint32_t kRegCpBvRoqAvailIb1 = 0x00a90u;
constexpr uint32_t kRegCpBvRoqAvailIb2 = 0x00a91u;
constexpr uint32_t kRegCpBvRbRptrAddr = 0x00a98u;
constexpr uint32_t kIrqMask = 0x33d283c2u;
constexpr uint32_t kFaultIrqMask =
    (1u << 1) | (1u << 6) | (1u << 7) | (1u << 9) |
    (1u << 22) | (1u << 23) | (1u << 24) | (1u << 25) | (1u << 28) | (1u << 29);

constexpr unsigned kGpuBank = 0u;
constexpr unsigned kGpuAsid = 2u;
constexpr uint32_t kGpuSpiIntid = 332u;

// Fixed kernel IOVAs below 512 MiB (0x20000000), clear of GMEM 0x1000000..0x12fffff.
constexpr uint64_t kZeroPageIova = 0x0ULL;
constexpr size_t kZeroPageBytes = 0x10000u;
constexpr uint64_t kSqeIova = 0x100000ULL;
constexpr size_t kSqeBytes = 0x13000u;
constexpr uint64_t kPwrupIova = 0x301000ULL;
constexpr uint64_t kScratchIova = 0x302000ULL;
constexpr uint64_t kSmmuInfoIova = 0x2000000ULL;
constexpr uint64_t kPostambleIova = 0x2001000ULL;
constexpr uint64_t kRingIovaBase = 0x2100000ULL;
constexpr uint64_t kMemptrsIovaBase = 0x2180000ULL;
constexpr uint64_t kRecordIovaBase = 0x3000000ULL;
constexpr uint64_t kRecordIovaStride = 0x500000ULL;
constexpr uint64_t kPoolStart = 0x20000000ULL;

constexpr uint64_t kGpuBudgetBytes = 6ULL << 30;
constexpr uint64_t kRenderReserveBytes = 256ULL << 20;

ShengTurnipBoardOps gOps{};
ArmSmmu4KMmio gSmmuMmio{};
ArmSmmu4KIo gSmmuIo{};
ArmSmmu4KStreamState gStreamState{};
uint64_t gContextOffset = 0u;
uint64_t gSmmuRoot = 0u;
unsigned gOasBits = 0u;

GpuSpace gTurnipSpace;
A740Rings gTurnipRings;
GpuDevice gTurnipDevice;

GpuMemory gZeroMem, gSqeMem, gPwrupMem, gScratchMem, gSmmuInfoMem, gPostambleMem;
GpuMemory gRingMem[GpuRings::Count], gMemptrsMem[GpuRings::Count], gRecordMem[GpuRings::Count];
GpuRange gZeroRange, gSqeRange, gPwrupRange, gScratchRange, gSmmuInfoRange, gPostambleRange;
GpuRange gRingRange[GpuRings::Count], gMemptrsRange[GpuRings::Count], gRecordRange[GpuRings::Count];

thread_call_t gRetireCall = nullptr;
thread_call_t gFaultCall = nullptr;
IOLock *gMultiRingOobLock = nullptr;
bool gMultiRingOobHeld = false;
volatile uint32_t gTurnipActive = 0u;
volatile uint32_t gTurnipReady = 0u;
volatile uint32_t gTurnipIrqAttached = 0u;
volatile uint32_t gTurnipIrqCount = 0u;
volatile uint32_t gTurnipIrqEmpty = 0u;
volatile uint32_t gTurnipSubmits = 0u;
volatile uint32_t gDispFenceQueries = 0u;
volatile uint32_t gDispFenceBusy = 0u;
volatile uint32_t gDispFenceFallback = 0u;
volatile uint32_t gFaultCount = 0u;
volatile uint32_t gLastFaultStatus = 0u;
volatile uint32_t gLastFaultFsr = 0u;
volatile uint64_t gLastFaultFar = 0u;
volatile uint32_t gFirstFaultStatus = 0u;
volatile uint32_t gFirstFaultFsr = 0u;
volatile uint32_t gFirstFaultFsynr = 0u;
volatile uint64_t gFirstFaultFar = 0u;
volatile uint32_t gFirstSmmuFsr = 0u;
volatile uint32_t gFirstSmmuFsynr = 0u;
volatile uint64_t gFirstSmmuFar = 0u;
volatile uint64_t gBootFarBefore = 0u;
volatile uint32_t gBootZapOk = 0u;
volatile uint32_t gBootBeginStatus = 0u;
volatile uint32_t gBootNopOk = 0u;
volatile uint32_t gBootIrqBefore = 0u;
volatile uint32_t gBootIrqAfter = 0u;
volatile uint32_t gBootFramedOk = 0u;
volatile uint32_t gBootFramedVal = 0u;
volatile uint32_t gBootFramedBv = 0u;
volatile uint32_t gBootFramedRptr = 0u;
volatile uint32_t gBootFramedBvr = 0u;
volatile uint32_t gPrrOk = 0u;
volatile uint32_t gPrrActlr = 0u;
volatile uint64_t gPrrPhys = 0u;
unsigned gSpaceBits = 0u;

bool readPhysBytes(uint64_t phys, void *dst, size_t bytes)
{
    if (!phys || !dst || !bytes || bytes > 4096u) return false;
    const uint64_t page = phys & ~0xfffULL;
    const size_t off = size_t(phys & 0xfffULL);
    if (off + bytes > 4096u) return false;
    IODeviceMemory *mem = IODeviceMemory::withRange(page, 4096u);
    if (!mem) return false;
    IOMemoryMap *map = mem->map(kIOMapAnywhere | kIOMapReadOnly);
    mem->release();
    if (!map) return false;
    const volatile uint8_t *src = reinterpret_cast<const volatile uint8_t *>(map->getVirtualAddress()) + off;
    uint8_t *out = static_cast<uint8_t *>(dst);
    for (size_t i = 0; i < bytes; ++i) out[i] = src[i];
    map->release();
    return true;
}

bool translateIova(uint64_t iova, uint64_t *physOut)
{
    if (!gSmmuRoot || !physOut || gSpaceBits != 39u) return false;
    uint64_t tablePa = gSmmuRoot & 0x0000fffffffff000ULL;
    const unsigned shifts[3] = {30u, 21u, 12u};
    for (unsigned lvl = 0; lvl < 3u; ++lvl) {
        const uint64_t idx = (iova >> shifts[lvl]) & 0x1ffULL;
        uint64_t pte = 0u;
        if (!readPhysBytes(tablePa + idx * 8u, &pte, sizeof(pte))) return false;
        if ((pte & 3u) != 3u) return false;
        tablePa = pte & 0x0000fffffffff000ULL;
    }
    *physOut = tablePa | (iova & 0xfffULL);
    return true;
}

void (*volatile gDisplayWakeCb)(void *) = nullptr;
void *volatile gDisplayWakeCtx = nullptr;

static inline unsigned widthBits(unsigned code)
{
    static const uint8_t table[16] = {32, 36, 40, 42, 44, 48};
    return code < 6u ? table[code] : 0u;
}

bool readAlwaysOnCounter(uint64_t *out)
{
    if (!out) return false;
    const bool needOob = (gOps.oobAcquire != nullptr);
    const bool oobHeld = !needOob || gOps.oobAcquire(nullptr);
    if (!oobHeld) return false;
    if (gOps.gxLiveReady && !gOps.gxLiveReady()) {
        if (needOob && gOps.oobRelease) gOps.oobRelease(nullptr);
        return false;
    }
    uint32_t hi1 = 0u, lo = 0u, hi2 = 0u;
    for (unsigned i = 0; i < 8u; ++i) {
        hi1 = gOps.gpuRd(A740_CP_ALWAYS_ON_COUNTER + 1u);
        lo = gOps.gpuRd(A740_CP_ALWAYS_ON_COUNTER);
        hi2 = gOps.gpuRd(A740_CP_ALWAYS_ON_COUNTER + 1u);
        if (hi1 == hi2) break;
    }
    if (needOob && gOps.oobRelease) gOps.oobRelease(nullptr);
    *out = (uint64_t(hi1) << 32) | lo;
    return true;
}

bool readSmmuFault(uint32_t *fsr, uint64_t *far, uint32_t *fsynr)
{
    if (!gContextOffset || !gSmmuIo.read32) return false;
    uint32_t rFsr = 0u, rLo = 0u, rHi = 0u, rFsynr = 0u;
    if (gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x58u, &rFsr) ||
        gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x60u, &rLo) ||
        gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x64u, &rHi) ||
        gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x68u, &rFsynr)) {
        return false;
    }
    if (fsr) *fsr = rFsr;
    if (far) *far = (uint64_t(rHi) << 32) | rLo;
    if (fsynr) *fsynr = rFsynr;
    return true;
}

IOReturn walkerFlush(void *, uint64_t iova, uint64_t bytes)
{
    if (!gContextOffset) return kIOReturnNotReady;
    ArmSmmu4KProgramResult res{};
    if (bytes && !((iova | bytes) & (GpuPageSize - 1u)) && (bytes / GpuPageSize) <= ArmSmmu4KTlbPageLimit) {
        const ArmSmmu4KRange range{iova, 0u, bytes, 0u, 0u, 0u};
        return ArmSmmu4KSyncContextTlbPages(&gSmmuIo, gContextOffset, kGpuAsid, &range, 1u, 1000u, &res) == ArmSmmu4KSuccess
            ? kIOReturnSuccess : kIOReturnIOError;
    }
    return ArmSmmu4KSyncContextTlb(&gSmmuIo, gContextOffset, kGpuAsid, 0u, 1000u, &res) == ArmSmmu4KSuccess
        ? kIOReturnSuccess : kIOReturnIOError;
}

bool walkerStill(void *) { return false; }

IOReturn walkerSettle(void *)
{
    if (!gContextOffset) return kIOReturnNotReady;
    ArmSmmu4KProgramResult res{};
    return ArmSmmu4KSyncContextTlb(&gSmmuIo, gContextOffset, kGpuAsid, 0u, 1000u, &res) == ArmSmmu4KSuccess
        ? kIOReturnSuccess : kIOReturnIOError;
}

void walkerFault(void *)
{
    if (!gContextOffset || !gSmmuIo.read32 || !gSmmuIo.write32) return;
    uint32_t sctlr = 0u;
    if (!gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset), &sctlr)) {
        (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset), sctlr & ~1u);
        (void)gSmmuIo.barrier(gSmmuIo.cookie);
    }
}

// Qualcomm SM8550 Adreno SMMU-500 hardware PRR (Partially Resident Resource):
// ARM_SMMU_GFX_PRR_CFG_LADDR = 0x6008, UADDR = 0x600C, CB_ACTLR bit 5 = GFX_ACTLR_PRR.
IOReturn walkerDiscard(void *, uint64_t physical)
{
    constexpr size_t kPrrCfgLo = 0x6008u;
    constexpr size_t kPrrCfgHi = 0x600cu;
    constexpr uint32_t kActlrPrrBit = 1u << 5;
    if (!gContextOffset || !gSmmuIo.read32 || !gSmmuIo.write32 || gSmmuMmio.bytes < 0x6010u) {
        return kIOReturnUnsupported;
    }
    const uint32_t lo = uint32_t(physical);
    const uint32_t hi = uint32_t(physical >> 32);
    if (gSmmuIo.write32(gSmmuIo.cookie, kPrrCfgLo, lo) ||
        gSmmuIo.write32(gSmmuIo.cookie, kPrrCfgHi, hi)) {
        return kIOReturnUnsupported;
    }
    uint32_t actlr = 0u;
    if (gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x4u, &actlr) ||
        gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x4u, actlr | kActlrPrrBit)) {
        return kIOReturnUnsupported;
    }
    (void)gSmmuIo.barrier(gSmmuIo.cookie);
    uint32_t rbLo = 0u, rbHi = 0u, rbActlr = 0u;
    (void)gSmmuIo.read32(gSmmuIo.cookie, kPrrCfgLo, &rbLo);
    (void)gSmmuIo.read32(gSmmuIo.cookie, kPrrCfgHi, &rbHi);
    (void)gSmmuIo.read32(gSmmuIo.cookie, size_t(gContextOffset) + 0x4u, &rbActlr);
    __atomic_store_n(&gPrrActlr, rbActlr, __ATOMIC_RELAXED);
    __atomic_store_n(&gPrrPhys, (uint64_t(rbHi) << 32) | rbLo, __ATOMIC_RELAXED);
    if (rbLo != lo || rbHi != hi || !(rbActlr & kActlrPrrBit)) {
        return kIOReturnUnsupported;
    }
    ArmSmmu4KProgramResult tlb{};
    (void)ArmSmmu4KSyncContextTlb(&gSmmuIo, gContextOffset, kGpuAsid, 1u, 1000u, &tlb);
    __atomic_store_n(&gPrrOk, 1u, __ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

IOReturn powerAcquire(void *)
{
    if (gOps.oobAcquire && !gOps.oobAcquire(nullptr)) return kIOReturnNotReady;
    return kIOReturnSuccess;
}
bool multiRingBusy()
{
    if (gTurnipRings.singleRing()) return false;
    if (gTurnipRings.current() != GpuRings::Desktop || gTurnipRings.switching()) return true;
    for (unsigned r = 1u; r < GpuRings::Count; ++r) {
        const A740Ring &ring = gTurnipRings.ringAt(r);
        if (int32_t(ring.lastSubmitted() - ring.completed()) > 0) return true;
    }
    return false;
}
void holdMultiRingOobIfNeeded()
{
    if (!gOps.oobAcquire || !gMultiRingOobLock) return;
    if (!multiRingBusy()) return;
    IOLockLock(gMultiRingOobLock);
    if (!gMultiRingOobHeld && multiRingBusy()) {
        if (gOps.oobAcquire(nullptr)) {
            gMultiRingOobHeld = true;
        }
    }
    IOLockUnlock(gMultiRingOobLock);
}
void releaseMultiRingOobIfIdle()
{
    if (!gOps.oobRelease || !gMultiRingOobLock) return;
    bool doRelease = false;
    IOLockLock(gMultiRingOobLock);
    if (gMultiRingOobHeld && !multiRingBusy()) {
        gMultiRingOobHeld = false;
        doRelease = true;
    }
    IOLockUnlock(gMultiRingOobLock);
    if (doRelease) gOps.oobRelease(nullptr);
}
void powerRelease(void *)
{
    holdMultiRingOobIfNeeded();
    if (gOps.oobRelease) gOps.oobRelease(nullptr);
}
bool powerAwake(void *) { return true; }
void powerPlaced(void *) { (void)__atomic_fetch_add(&gTurnipSubmits, 1u, __ATOMIC_RELAXED); }
bool powerPolled(void *) { return __atomic_load_n(&gTurnipIrqAttached, __ATOMIC_ACQUIRE) == 0u; }
void powerRingFailed(void *) { IOLog("TurnipGpu: ring failed\n"); }
void powerLog(const char *line) { IOLog("TurnipGpu: %s\n", line ? line : ""); }

int ringWrite32(void *, uint32_t reg, uint32_t value) { gOps.gpuWr(reg, value); return 0; }
int ringRead32(void *, uint32_t reg, uint32_t *value)
{
    if (gOps.gxLiveReady && !gOps.gxLiveReady()) return -1;
    *value = gOps.gpuRd(reg);
    return 0;
}
int ringBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); return 0; }
int ringGmuWrite32(void *, uint32_t dword, uint32_t value) { gOps.gmuWr(dword, value); return 0; }
int ringFenceStatus(void *, int clear, uint32_t *status)
{
    if (clear) {
        gOps.gmuWr(SHENG_GMU_REG_AHB_FENCE_STATUS_CLR, 0x7u);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    return gOps.gmuRd(SHENG_GMU_REG_AHB_FENCE_STATUS, status);
}
void ringDelayUs(void *, uint32_t us) { IODelay(us); }

IOReturn allocMapKernelBuf(GpuMemory &mem, GpuRange &range, uint64_t iova, size_t bytes,
                           unsigned perms, bool contiguous)
{
    IOReturn status = mem.allocate(bytes, gOasBits, contiguous);
    if (!status) status = mem.makeWriteCombined();
    if (!status) status = gTurnipSpace.reserveAt(&range, iova, bytes);
    if (!status) status = gTurnipSpace.map(&range, mem, {perms, false});
    return status;
}

bool waitDesktopFence(uint32_t target, unsigned timeoutMs)
{
    for (unsigned i = 0; i < timeoutMs * 20u; ++i) {
        if (int32_t(gTurnipRings[GpuRings::Desktop].completed() - target) >= 0) return true;
        IODelay(50);
    }
    return false;
}

void turnipRetireWork(thread_call_param_t, thread_call_param_t)
{
    if (powerAcquire(nullptr) == kIOReturnSuccess) {
        gTurnipDevice.retired();
        powerRelease(nullptr);
    } else {
        gTurnipDevice.retired();
    }
    releaseMultiRingOobIfIdle();
    void (*cb)(void *) = __atomic_load_n(&gDisplayWakeCb, __ATOMIC_ACQUIRE);
    if (cb) cb(__atomic_load_n(&gDisplayWakeCtx, __ATOMIC_RELAXED));
}

void turnipFaultWork(thread_call_param_t, thread_call_param_t)
{
    const uint32_t cnt = __atomic_load_n(&gFaultCount, __ATOMIC_RELAXED);
    const uint32_t st = __atomic_load_n(&gLastFaultStatus, __ATOMIC_RELAXED);
    const uint32_t fsr = __atomic_load_n(&gLastFaultFsr, __ATOMIC_RELAXED);
    const uint64_t far = __atomic_load_n(&gLastFaultFar, __ATOMIC_RELAXED);
    uint32_t rbbm = 0xdeadbeefu, hwFault = 0xdeadbeefu, cpInt = 0xdeadbeefu, cpProt = 0xdeadbeefu;
    const bool needOob = (gOps.oobAcquire != nullptr);
    const bool oobHeld = !needOob || gOps.oobAcquire(nullptr);
    if (oobHeld && (!gOps.gxLiveReady || gOps.gxLiveReady())) {
        rbbm = gOps.gpuRd(kRegRbbmStatus);
        hwFault = gOps.gpuRd(kRegCpHwFault);
        cpInt = gOps.gpuRd(kRegCpIntStatus);
        cpProt = gOps.gpuRd(kRegCpProtectStatus);
    }
    if (needOob && oobHeld && gOps.oobRelease) gOps.oobRelease(nullptr);
    IOLog("TurnipGpu: fault #%u int=%x rbbm=%x cp_fault=%x cpi=%x prot=%x fsr=%x far=%llx\n",
          cnt, st, rbbm, hwFault, cpInt, cpProt, fsr, static_cast<unsigned long long>(far));
    const uint32_t faultBits = fsr & ~0x600u;
    if (faultBits) {
        gTurnipDevice.faulted(far);
        // Clear latched fault bits in CB0 FSR (write-1-to-clear); terminate if stalled (SS bit 30).
        if (gContextOffset && gSmmuIo.write32) {
            if (faultBits & (1u << 30)) {
                (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x08u, 1u);
            }
            (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x58u, faultBits);
            (void)gSmmuIo.barrier(gSmmuIo.cookie);
        }
    }
}

void turnipGpuIrq(void *)
{
    bool ifpc = false;
    if (gOps.irqEnter && !gOps.irqEnter(&ifpc)) return;
    const uint32_t status = gOps.gpuRd(kRegRbbmInt0Status);
    if (status) gOps.gpuWr(kRegRbbmIntClearCmd, status);
    (void)__atomic_fetch_add(&gTurnipIrqCount, 1u, __ATOMIC_RELAXED);
    if (status) {
        __atomic_store_n(&gTurnipIrqEmpty, 0u, __ATOMIC_RELAXED);
    } else if (__atomic_fetch_add(&gTurnipIrqEmpty, 1u, __ATOMIC_RELAXED) > 100000u) {
        gOps.gpuWr(kRegRbbmInt0Mask, 0u);
    }
    bool scheduleFault = false;
    if (status & kFaultIrqMask) {
        const uint32_t n = __atomic_fetch_add(&gFaultCount, 1u, __ATOMIC_RELAXED) + 1u;
        __atomic_store_n(&gLastFaultStatus, status, __ATOMIC_RELAXED);
        uint32_t fsr = 0u, fsynr = 0u;
        uint64_t far = 0u;
        if (readSmmuFault(&fsr, &far, &fsynr)) {
            __atomic_store_n(&gLastFaultFsr, fsr, __ATOMIC_RELAXED);
            __atomic_store_n(&gLastFaultFar, far, __ATOMIC_RELAXED);
            if (n == 1u) {
                __atomic_store_n(&gFirstFaultStatus, status, __ATOMIC_RELAXED);
                __atomic_store_n(&gFirstFaultFsr, fsr, __ATOMIC_RELAXED);
                __atomic_store_n(&gFirstFaultFsynr, fsynr, __ATOMIC_RELAXED);
                __atomic_store_n(&gFirstFaultFar, far, __ATOMIC_RELAXED);
            }
            if ((fsr & ~0x600u) && __atomic_load_n(&gFirstSmmuFsr, __ATOMIC_RELAXED) == 0u) {
                __atomic_store_n(&gFirstSmmuFsr, fsr, __ATOMIC_RELAXED);
                __atomic_store_n(&gFirstSmmuFsynr, fsynr, __ATOMIC_RELAXED);
                __atomic_store_n(&gFirstSmmuFar, far, __ATOMIC_RELAXED);
            }
        } else if (n == 1u) {
            __atomic_store_n(&gFirstFaultStatus, status, __ATOMIC_RELAXED);
        }
        if (n >= 16u) {
            gOps.gpuWr(kRegRbbmInt0Mask, kIrqMask & ~kFaultIrqMask);
        }
        scheduleFault = (gFaultCall != nullptr);
    }
    gTurnipDevice.completed();
    if (gOps.irqExit) gOps.irqExit(ifpc);
    if (scheduleFault) thread_call_enter(gFaultCall);
    if (gRetireCall) thread_call_enter(gRetireCall);
    if (status & ((1u << 20) | (1u << 8))) {
        void (*cb)(void *) = __atomic_load_n(&gDisplayWakeCb, __ATOMIC_ACQUIRE);
        if (cb) cb(__atomic_load_n(&gDisplayWakeCtx, __ATOMIC_RELAXED));
    }
}

void turnipTickThread(void *, wait_result_t)
{
    unsigned seconds = 0u;
    for (;;) {
        IOSleep(1000);
        if (__atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE) == 0u) continue;
        if (&sheng_system_sleeping && __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE)) continue;
        if (powerAcquire(nullptr) == kIOReturnSuccess) {
            gTurnipDevice.tick();
            powerRelease(nullptr);
        }
        releaseMultiRingOobIfIdle();
        if (++seconds >= 60u) {
            seconds = 0u;
            uint64_t gpu = 0u;
            if (readAlwaysOnCounter(&gpu)) {
                const uint64_t cpu = mach_absolute_time();
                gTurnipDevice.setClock(gpu, cpu);
            }
        }
    }
}

bool setOsDataU32(IOService *svc, const char *key, uint32_t value)
{
    OSData *data = OSData::withBytes(&value, sizeof(value));
    if (!data) return false;
    const bool ok = svc->setProperty(key, data);
    data->release();
    return ok;
}

} // namespace

extern "C" {

bool sheng_turnip_gpu_start(const ShengTurnipBoardOps *ops)
{
    if (!ops || !ops->smmuBase || !ops->smmuBytes || !ops->gpuRd || !ops->gpuWr || !ops->gpuWr64 ||
        !ops->gmuWr || !ops->gmuRd || !ops->setActlr || !ops->hwInit || !ops->setRow) {
        return false;
    }
    if (!ops->sqeImage || ops->sqeBytes < 8u || ops->sqeBytes - 4u > kSqeBytes) {
        ops->setRow(7, "T no sqe");
        return false;
    }
    gOps = *ops;
    __atomic_store_n(&gTurnipActive, 1u, __ATOMIC_RELEASE);
    char row[64];

    // 1. Bind SMMU MMIO and determine OAS/IAS.
    gSmmuMmio = {reinterpret_cast<volatile unsigned char *>(const_cast<uint8_t *>(ops->smmuBase)), ops->smmuBytes};
    if (ArmSmmu4KBindMmio(&gSmmuMmio, &gSmmuIo) != ArmSmmu4KSuccess) {
        ops->setRow(6, "T smmu bind fail");
        return false;
    }
    uint32_t id2 = 0u;
    if (gSmmuIo.read32(gSmmuIo.cookie, 0x28u, &id2)) {
        ops->setRow(6, "T smmu id2 fail");
        return false;
    }
    unsigned oas = widthBits((id2 >> 4) & 0xfu);
    if (oas > 40u) oas = 40u;
    const unsigned ias = widthBits((id2 >> 8) & 0xfu);
    if (!oas || ias < 38u) {
        snprintf(row, sizeof(row), "T bad id2 o%u i%u", oas, ias);
        ops->setRow(6, row);
        IOLog("TurnipGpu: unsupported SMMU ID2 %#x (oas=%u ias=%u)\n", id2, oas, ias);
        return false;
    }
    gOasBits = oas;
    const unsigned spaceBits = ias > 39u ? 39u : ias;
    gSpaceBits = spaceBits;
    const uint64_t spaceBytes = UINT64_C(1) << spaceBits;

    // 2. Prepare GpuSpace (512 GiB on SM8550 -> fits GpuDevice::RenderAddresses = 64 GiB).
    const GpuSpaceConfig spaceCfg{spaceBits, oas, spaceBytes, kPoolStart, spaceBytes};
    IOReturn status = gTurnipSpace.prepare(spaceCfg, &gSmmuRoot);
    if (status) {
        snprintf(row, sizeof(row), "T space %x", unsigned(status));
        ops->setRow(6, row);
        return false;
    }

    // 3. Program SMMU Bank 0 (ASID 2) and attach SIDs 0/1 -> slots 0/1.
    const ArmSmmu4KConfig lowerCfg{spaceBits, oas, gSmmuRoot, size_t(spaceBytes / GpuPageSize)};
    const ArmSmmu4KResult lowerRes{gSmmuRoot, 0xff44ULL, 1u, 0u, 4u - (spaceBits - 12u + 8u) / 9u, 0u};
    const ArmSmmu4KContextConfig ctxCfg{&lowerCfg, nullptr, &lowerRes, nullptr, 0u, id2, kGpuAsid, 1u, 0u, 1u, 0u};
    ArmSmmu4KProgramResult progRes{};
    const ArmSmmu4KStatus pSt = ArmSmmu4KProgramDisabledContext(&gSmmuIo, kGpuBank, &ctxCfg, 1000u, &progRes);
    if (pSt != ArmSmmu4KSuccess) {
        snprintf(row, sizeof(row), "T prog %u p%u", unsigned(pSt), progRes.phase);
        ops->setRow(6, row);
        return false;
    }
    gContextOffset = progRes.context_offset;
    const ArmSmmu4KStream routes[2] = {{0u, 0u}, {1u, 1u}};
    ArmSmmu4KStreamResult streamRes{};
    const ArmSmmu4KStatus sSt = ArmSmmu4KAttachStreams(&gSmmuIo, &gStreamState, routes, 2u, kGpuBank, &ctxCfg, &streamRes);
    if (sSt != ArmSmmu4KSuccess) {
        snprintf(row, sizeof(row), "T route %u p%u", unsigned(sSt), streamRes.phase);
        ops->setRow(6, row);
        return false;
    }
    (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x4u, 0x301u);
    (void)gSmmuIo.barrier(gSmmuIo.cookie);
    ArmSmmu4KProgramResult actlrTlb{};
    (void)ArmSmmu4KSyncContextTlb(&gSmmuIo, gContextOffset, kGpuAsid, 1u, 1000u, &actlrTlb);
    {
        uint32_t initFsr = 0u, initFsynr = 0u;
        uint64_t initFar = 0u;
        if (readSmmuFault(&initFsr, &initFar, &initFsynr)) {
            __atomic_store_n(&gBootFarBefore, initFar, __ATOMIC_RELAXED);
            const uint32_t stale = initFsr & ~0x600u;
            if (stale) {
                if (stale & (1u << 30)) (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x08u, 1u);
                (void)gSmmuIo.write32(gSmmuIo.cookie, size_t(gContextOffset) + 0x58u, stale);
                (void)gSmmuIo.barrier(gSmmuIo.cookie);
            }
        }
    }

    const GpuWalker walker{nullptr, gSmmuRoot, walkerFlush, walkerStill, walkerSettle, walkerFault, walkerDiscard};
    status = gTurnipSpace.attach(walker);
    if (status) {
        snprintf(row, sizeof(row), "T walker %x", unsigned(status));
        ops->setRow(6, row);
        return false;
    }

    // 4. Allocate and map fixed kernel buffers below 512 MiB (all contiguous=false to avoid OOM).
    // Match NativeAdrenoGpuContext (unprivileged R/W and R/X) so unprivileged IB1 self-test,
    // BV timestamp writes, and postambles never hit an A740 APRIV permission fault.
    const unsigned rwKern = ArmSmmu4KRead | ArmSmmu4KWrite;
    const unsigned rxKern = ArmSmmu4KRead | ArmSmmu4KExecute;
    status = allocMapKernelBuf(gZeroMem, gZeroRange, kZeroPageIova, kZeroPageBytes, ArmSmmu4KRead, false);
    if (!status) status = allocMapKernelBuf(gSqeMem, gSqeRange, kSqeIova, kSqeBytes, rxKern, false);
    if (!status) status = allocMapKernelBuf(gPwrupMem, gPwrupRange, kPwrupIova, GpuPageSize, rwKern, false);
    if (!status) status = allocMapKernelBuf(gScratchMem, gScratchRange, kScratchIova, GpuPageSize, rwKern, false);
    if (!status) status = allocMapKernelBuf(gSmmuInfoMem, gSmmuInfoRange, kSmmuInfoIova, GpuPageSize, rwKern, false);
    if (!status) status = allocMapKernelBuf(gPostambleMem, gPostambleRange, kPostambleIova, GpuPageSize, rwKern, false);
    for (unsigned r = 0; !status && r < GpuRings::Count; ++r) {
        status = allocMapKernelBuf(gRingMem[r], gRingRange[r], kRingIovaBase + uint64_t(r) * A740_RING_BYTES,
                                   A740_RING_BYTES, rwKern, false);
        if (!status)
            status = allocMapKernelBuf(gMemptrsMem[r], gMemptrsRange[r], kMemptrsIovaBase + uint64_t(r) * GpuPageSize,
                                       GpuPageSize, rwKern, false);
        if (!status)
            status = allocMapKernelBuf(gRecordMem[r], gRecordRange[r], kRecordIovaBase + uint64_t(r) * kRecordIovaStride,
                                       A740_PREEMPT_RECORD_BYTES, rwKern, false);
    }
    if (status) {
        snprintf(row, sizeof(row), "T kbuf %x", unsigned(status));
        ops->setRow(7, row);
        return false;
    }

    // 5. Copy SQE microcode (skip first dword) and verify readback.
    volatile uint8_t *sqeCpu = static_cast<volatile uint8_t *>(gSqeMem.mapping());
    for (uint64_t i = 4u; i < ops->sqeBytes; ++i) sqeCpu[i - 4u] = ops->sqeImage[i];
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint64_t i = 4u; i < ops->sqeBytes; ++i) {
        if (sqeCpu[i - 4u] != ops->sqeImage[i]) {
            ops->setRow(7, "T sqe mismatch");
            return false;
        }
    }

    // 6. Initialize GPU hardware pointing CP_SQE_INSTR_BASE at kSqeIova.
    ops->hwInit(false, kSqeIova);
    ops->gmuWr(SHENG_GMU_REG_AHB_FENCE_STATUS_CLR, 0x7u);
    ops->gmuWr(SHENG_GMU_REG_AO_AHB_FENCE_CTRL, 0u);
    __asm__ volatile("dsb sy" ::: "memory");

    // 7. Build A740 power-up reglist. Enable GMEM save/restore BEFORE snapshotting so pwrup
    //    restores 0x8e50 = 1. When IFPC is enabled, pack the full 58 IFPC + 16 preemption + 2 dynamic list.
    ops->gpuWr(A740_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1u);
    __asm__ volatile("dsb sy" ::: "memory");
    size_t pwrupWritten = 0u;
    if (ops->ifpcWanted && ops->buildIfpcPwrup) {
        status = ops->buildIfpcPwrup(gPwrupMem.mapping(), GpuPageSize, &pwrupWritten) == 0
            ? kIOReturnSuccess : kIOReturnIOError;
    } else {
        status = NativeAdrenoPwrupList::buildA740(ringRead32, nullptr, static_cast<uint8_t *>(gPwrupMem.mapping()),
                                                  GpuPageSize, &pwrupWritten);
    }
    if (status) {
        snprintf(row, sizeof(row), "T pwrup %x", unsigned(status));
        ops->setRow(7, row);
        return false;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    // 8. Attach 4-ring A740 scheduler (include ASID 2 in TTBR0 bits [63:48]).
    A740GpuBuffer bufs[A740BufferCount]{};
    for (unsigned r = 0; r < GpuRings::Count; ++r) {
        bufs[A740BufferRing + r] = {gRingRange[r].iova, A740_RING_BYTES, gRingMem[r].mapping()};
        bufs[A740BufferMemptrs + r] = {gMemptrsRange[r].iova, GpuPageSize, gMemptrsMem[r].mapping()};
        bufs[A740BufferRecord + r] = {gRecordRange[r].iova, A740_PREEMPT_RECORD_BYTES, gRecordMem[r].mapping()};
    }
    bufs[A740BufferSmmuInfo] = {kSmmuInfoIova, GpuPageSize, gSmmuInfoMem.mapping()};
    bufs[A740BufferPostamble] = {kPostambleIova, GpuPageSize, gPostambleMem.mapping()};

    unsigned turnipPreempt = 0u;
    (void)PE_parse_boot_argn("gpu-turnip-preempt", &turnipPreempt, sizeof(turnipPreempt));
    const bool singleRing = (turnipPreempt == 0u);
    const A740RingIo rio{
        nullptr, ringWrite32, ringRead32, ringBarrier,
        nullptr, ringGmuWrite32,
        nullptr, ringFenceStatus,
        ringDelayUs,
        nullptr, gOps.keepaliveAcquire, gOps.keepaliveRelease,
        nullptr, nullptr,
        singleRing
    };
    const uint64_t ttbr0 = (uint64_t(kGpuAsid) << 48) | gSmmuRoot;
    status = gTurnipRings.attach(rio, bufs, ttbr0);
    if (status) {
        snprintf(row, sizeof(row), "T rings %x", unsigned(status));
        ops->setRow(7, row);
        return false;
    }

    ops->gpuWr64(A740_CP_RB_BASE, gRingRange[0].iova);
    ops->gpuWr(A740_CP_RB_CNTL, a740RbCntl(A740_RING_BYTES));
    ops->gpuWr64(A740_CP_RB_RPTR_ADDR, gMemptrsRange[0].iova);
    ops->gpuWr64(kRegCpBvRbRptrAddr, gMemptrsRange[0].iova + A740_MEMPTRS_BV_RPTR);
    ops->gpuWr(A740_CP_RB_RPTR, 0u);
    ops->gpuWr(A740_CP_RB_WPTR, 0u);
    ops->gpuWr(kRegCpSqeCntl, 1u);
    __asm__ volatile("dsb sy" ::: "memory");

    gTurnipRings.restart();

    // 9. Submit A740 CP_ME_INIT (exact words from NativeAdrenoCpInit.cpp).
    const uint32_t initWords[10] = {
        a740Pm4Type7(0x17u, 1u),
        1u << 27,
        a740Pm4Type7(0x48u, 7u),
        (1u << 0) | (1u << 1) | (1u << 3) | (1u << 6) | (1u << 8),
        0x00000003u,
        0x20000000u,
        0x00000002u,
        uint32_t(kPwrupIova),
        uint32_t(kPwrupIova >> 32),
        1u << 31
    };
    uint32_t fence = 0u;
    status = gTurnipRings[GpuRings::Desktop].submit(initWords, 10u, &fence);
    if (status || !waitDesktopFence(fence, 200u)) {
        snprintf(row, sizeof(row), "T meinit %x", unsigned(status));
        ops->setRow(7, row);
        return false;
    }

    // 10. Scratch write verification (CP_MEM_WRITE = 0x3d).
    volatile uint32_t *scratch = static_cast<volatile uint32_t *>(gScratchMem.mapping());
    scratch[0] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t writeWords[4] = {
        a740Pm4Type7(0x3du, 3u),
        uint32_t(kScratchIova),
        uint32_t(kScratchIova >> 32),
        0x5e9a740u
    };
    status = gTurnipRings[GpuRings::Desktop].submit(writeWords, 4u, &fence);
    if (status || !waitDesktopFence(fence, 200u) || scratch[0] != 0x5e9a740u) {
        snprintf(row, sizeof(row), "T scratch %x %x", unsigned(status), scratch[0]);
        ops->setRow(7, row);
        return false;
    }

    // 11. Authenticate ZAP shader and leave secure mode on Desktop ring.
    if (ops->zapAuth && ops->zapAuth()) {
        const uint32_t secWords[2] = {a740Pm4Type7(0x66u, 1u), 0u};
        status = gTurnipRings[GpuRings::Desktop].submit(secWords, 2u, &fence);
        if (status || !waitDesktopFence(fence, 200u)) {
            ops->setRow(2, "T zap sec fail");
        } else {
            __atomic_store_n(&gBootZapOk, 1u, __ATOMIC_RELEASE);
            ops->setRow(2, "T Z ok");
        }
    } else {
        ops->setRow(2, "T Z skip");
    }

    // 12. Install Desktop's KMD postamble and preemption record pointers.
    status = gTurnipRings[GpuRings::Desktop].begin();
    __atomic_store_n(&gBootBeginStatus, uint32_t(status), __ATOMIC_RELEASE);
    if (status) {
        snprintf(row, sizeof(row), "T begin %x", unsigned(status));
        ops->setRow(7, row);
        return false;
    }

    // 13. Attach SPI 332 and verify fence IRQ delivery.
    gRetireCall = thread_call_allocate_with_options(turnipRetireWork, nullptr,
                                                    THREAD_CALL_PRIORITY_KERNEL_HIGH, THREAD_CALL_OPTIONS_ONCE);
    gFaultCall = thread_call_allocate_with_options(turnipFaultWork, nullptr,
                                                   THREAD_CALL_PRIORITY_HIGH, THREAD_CALL_OPTIONS_ONCE);
    uint32_t readback = 0u;
    uint64_t router = ~0ull;
    const IOReturn irqSt = armcpu_spi_attach
        ? armcpu_spi_attach(kGpuSpiIntid, false, turnipGpuIrq, nullptr, &readback, &router)
        : kIOReturnUnsupported;
    __atomic_store_n(&gTurnipIrqAttached, irqSt == kIOReturnSuccess ? 1u : 0u, __ATOMIC_RELEASE);
    IOSleep(20);
    const uint32_t beforeIrq = __atomic_load_n(&gTurnipIrqCount, __ATOMIC_RELAXED);
    const uint32_t nopWord = a740Pm4Type7(A740_PM4_CP_NOP, 0u);
    const bool nopOk = !gTurnipRings[GpuRings::Desktop].submit(&nopWord, 1u, &fence) && waitDesktopFence(fence, 200u);
    __atomic_store_n(&gBootNopOk, nopOk ? 1u : 0u, __ATOMIC_RELEASE);
    IOSleep(20);
    const uint32_t afterIrq = __atomic_load_n(&gTurnipIrqCount, __ATOMIC_RELAXED);
    __atomic_store_n(&gBootIrqBefore, beforeIrq, __ATOMIC_RELEASE);
    __atomic_store_n(&gBootIrqAfter, afterIrq, __ATOMIC_RELEASE);
    snprintf(row, sizeof(row), "T I a%x n%u/%u%c", unsigned(irqSt), beforeIrq, afterIrq, nopOk ? '+' : '-');
    ops->setRow(3, row);

    // 13b. Framed 1-IB self-test (exercises emitPrologue(reset=true) + CP_INDIRECT_BUFFER + emitFramedFence BV/BR sync).
    {
        volatile uint32_t *ibWords = scratch + (0x100u / 4u);
        scratch[2] = 0u;
        ibWords[0] = a740Pm4Type7(0x3du, 3u);
        ibWords[1] = uint32_t(kScratchIova + 8u);
        ibWords[2] = uint32_t((kScratchIova + 8u) >> 32);
        ibWords[3] = 0xa740f00du;
        __asm__ volatile("dsb sy" ::: "memory");
        const GpuIb testIb{kScratchIova + 0x100u, 4u, 0u};
        uint32_t framedFence = 0u;
        const IOReturn fSt = gTurnipRings.submit(GpuRings::Desktop, 0x7fffffffu, &testIb, 1u, &framedFence);
        const bool fOk = !fSt && waitDesktopFence(framedFence, 200u) && scratch[2] == 0xa740f00du;
        const volatile uint32_t *m0 = static_cast<const volatile uint32_t *>(gMemptrsMem[0].mapping());
        __atomic_store_n(&gBootFramedOk, fOk ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gBootFramedVal, scratch[2], __ATOMIC_RELEASE);
        __atomic_store_n(&gBootFramedBv, m0 ? m0[3] : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gBootFramedRptr, ops->gpuRd(A740_CP_RB_RPTR), __ATOMIC_RELEASE);
        __atomic_store_n(&gBootFramedBvr, ops->gpuRd(kRegCpBvRbRptr), __ATOMIC_RELEASE);
        IOLog("TurnipGpu: framed self-test ok=%u val=%#x bv=%u rptr=%#x bvr=%#x\n",
              fOk ? 1u : 0u, scratch[2], m0 ? m0[3] : 0u,
              ops->gpuRd(A740_CP_RB_RPTR), ops->gpuRd(kRegCpBvRbRptr));
    }

    // 14. Register TurnipAccelerator and start GpuDevice before registerService().
    if (OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily")) {
        ops->setRow(6, "T nokext");
        return false;
    }
    const OSSymbol *baseName = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *parent = baseName ? OSMetaClass::getMetaClassWithName(baseName) : nullptr;
    OSSafeReleaseNULL(baseName);
    if (!parent || parent->getClassSize() != 136u) {
        ops->setRow(6, "T nobase");
        return false;
    }
    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!modHandle) {
        ops->setRow(6, "T premod");
        return false;
    }
    turnip_accelerator_static_init();
    if (OSMetaClass::postModLoad(modHandle) || turnip_accelerator_instance_size() != 136u) {
        ops->setRow(6, "T postmod");
        return false;
    }
    IOService *accel = turnip_accelerator_allocate();
    if (!accel || !accel->init()) {
        OSSafeReleaseNULL(accel);
        ops->setRow(6, "T noaccel");
        return false;
    }
    accel->setProperty("MetalPluginName", "TurnipMetal");
    accel->setProperty("MetalPluginClassName", "TurnipMetalDevice");
    accel->setProperty("IOGLBundleName", "AppleMetalOpenGLRenderer");
    accel->setProperty("NativeSandboxGrantProcess", "*");
    accel->setProperty("model", "Adreno 740");
    accel->setProperty("gpu-core-count", 6u, 32u);
    (void)setOsDataU32(accel, "vendor-id", 0x5143u);
    (void)setOsDataU32(accel, "device-id", A740_CHIP_ID);

    IOService *attachParent = native_adreno_published_service ? native_adreno_published_service() : nullptr;
    if (!attachParent) attachParent = IOService::getPlatform();
    IOService *gpuNode = new IOService;
    bool gpuNodeUp = false;
    if (gpuNode && gpuNode->init()) {
        gpuNode->setName("sgx");
        if (gpuNode->attach(attachParent)) {
            attachParent = gpuNode;
            gpuNodeUp = true;
        }
    }

    if (!accel->attach(attachParent)) {
        OSSafeReleaseNULL(gpuNode);
        accel->release();
        ops->setRow(6, "T attach fail");
        return false;
    }

    GpuDeviceConfig cfg{};
    cfg.rings = &gTurnipRings;
    cfg.space = &gTurnipSpace;
    cfg.power = {nullptr, powerAcquire, powerRelease, powerAwake, powerPlaced, powerPolled, powerRingFailed, powerLog};
    cfg.info.chip_id = A740_CHIP_ID;
    cfg.info.flags = GpuInfoCached | GpuInfoRayTracing;
    cfg.info.gmem_base = 0x1000000ULL;
    cfg.info.uche_trap_base = 0x1fffffffff000ULL;
    cfg.info.gmem_bytes = 3u << 20;
    cfg.info.highest_bank_bit = 16u;
    cfg.info.ubwc_swizzle = 6u;
    cfg.info.ubwc_version = 4u;
    cfg.info.macrotile_mode = 1u;
    cfg.info.cores = 6u;
    cfg.info.max_bo_bytes = GpuMemoryMaxBytes;
    cfg.info.budget_bytes = kGpuBudgetBytes;
    cfg.output_bits = oas;
    cfg.render_reserve = kRenderReserveBytes;

    gMultiRingOobLock = IOLockAlloc();
    status = GpuStart(&gTurnipDevice, accel, cfg);
    if (status) {
        accel->detach(attachParent);
        OSSafeReleaseNULL(gpuNode);
        accel->release();
        snprintf(row, sizeof(row), "T start %x", unsigned(status));
        ops->setRow(6, row);
        return false;
    }

    uint64_t bootGpuClock = 0u;
    if (readAlwaysOnCounter(&bootGpuClock)) {
        gTurnipDevice.setClock(bootGpuClock, mach_absolute_time());
    }
    __atomic_store_n(&gTurnipReady, 1u, __ATOMIC_RELEASE);

    accel->registerService();
    if (gpuNodeUp) attachParent->registerService();
    OSSafeReleaseNULL(gpuNode);

    if (ops->activateIfpc) ops->activateIfpc();

    thread_t tickThread = nullptr;
    if (kernel_thread_start(turnipTickThread, nullptr, &tickThread) == KERN_SUCCESS) thread_deallocate(tickThread);
    if (ops->startHeartbeat) ops->startHeartbeat();
    unsigned dcvs = 0u;
    if (PE_parse_boot_argn("gpu-dcvs", &dcvs, sizeof(dcvs)) && dcvs && ops->startDcvs) ops->startDcvs();

    ops->setRow(6, "T TurnipMetal UP");
    ops->setRow(7, "T A740 4-ring ok");
    IOLog("TurnipGpu: TurnipMetal A740 online (oas=%u space=%u irq=%u)\n",
          oas, spaceBits, __atomic_load_n(&gTurnipIrqAttached, __ATOMIC_RELAXED));
    return true;
}

bool sheng_turnip_gpu_active(void)
{
    return __atomic_load_n(&gTurnipActive, __ATOMIC_ACQUIRE) != 0u;
}

bool sheng_turnip_gpu_ring_pending(void)
{
    if (__atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE) == 0u) return false;
    return int32_t(gTurnipRings.submitted() - gTurnipRings.retired()) > 0;
}

uint32_t sheng_turnip_gpu_submit_count(void)
{
    return __atomic_load_n(&gTurnipSubmits, __ATOMIC_RELAXED);
}

bool sheng_turnip_gpu_query_fences(uint32_t *issued, uint32_t *retired)
{
    if (!issued || !retired) return false;
    if (__atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE) == 0u) {
        *issued = 0u;
        *retired = 0u;
        return true;
    }
    *issued = gTurnipRings.submitted();
    *retired = gTurnipRings.retired();
    return true;
}

bool sheng_turnip_gpu_surfaces_writing(const void *const *surfaces, uint32_t count)
{
    if (__atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE) == 0u || !surfaces || !count) return false;
    (void)__atomic_fetch_add(&gDispFenceQueries, 1u, __ATOMIC_RELAXED);
    const bool busy = gTurnipDevice.surfacesWriting(surfaces, count);
    if (busy) (void)__atomic_fetch_add(&gDispFenceBusy, 1u, __ATOMIC_RELAXED);
    return busy;
}

bool sheng_turnip_gpu_any_writing(void)
{
    if (__atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE) == 0u) return false;
    (void)__atomic_fetch_add(&gDispFenceQueries, 1u, __ATOMIC_RELAXED);
    (void)__atomic_fetch_add(&gDispFenceFallback, 1u, __ATOMIC_RELAXED);
    const bool busy = gTurnipDevice.anyWriting();
    if (busy) (void)__atomic_fetch_add(&gDispFenceBusy, 1u, __ATOMIC_RELAXED);
    return busy;
}

void sheng_turnip_gpu_register_display_wake(void (*cb)(void *), void *ctx)
{
    __atomic_store_n(&gDisplayWakeCtx, ctx, __ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWakeCb, cb, __ATOMIC_RELEASE);
}

size_t sheng_turnip_gpu_describe(char *out, size_t size)
{
    if (!out || !size) return 0u;
    const uint32_t active = __atomic_load_n(&gTurnipActive, __ATOMIC_ACQUIRE);
    const uint32_t ready = __atomic_load_n(&gTurnipReady, __ATOMIC_ACQUIRE);
    if (!active && !ready) return 0u;
    size_t used = 0u;
    auto add = [&](const char *fmt, auto... args) {
        if (used + 1u >= size) return;
        const int n = snprintf(out + used, size - used, fmt, args...);
        if (n > 0) used += size_t(n) < size - used ? size_t(n) : size - used - 1u;
    };
    uint32_t curFsr = 0u, curFsynr = 0u;
    uint64_t curFar = 0u;
    (void)readSmmuFault(&curFsr, &curFar, &curFsynr);
    add("hw: ready=%u active=%u irq_att=%u irqs=%u submits=%u faults=%u last_int=%#x fsr=%#x(now=%#x) far=%#llx ap=%#x/%#x disp_f=%u/%u/%u\n",
        ready, active,
        __atomic_load_n(&gTurnipIrqAttached, __ATOMIC_RELAXED),
        __atomic_load_n(&gTurnipIrqCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gTurnipSubmits, __ATOMIC_RELAXED),
        __atomic_load_n(&gFaultCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gLastFaultStatus, __ATOMIC_RELAXED),
        __atomic_load_n(&gLastFaultFsr, __ATOMIC_RELAXED), curFsr,
        static_cast<unsigned long long>(__atomic_load_n(&gLastFaultFar, __ATOMIC_RELAXED)),
        native_adreno_cp_aperture[0], native_adreno_cp_aperture[1],
        __atomic_load_n(&gDispFenceQueries, __ATOMIC_RELAXED),
        __atomic_load_n(&gDispFenceBusy, __ATOMIC_RELAXED),
        __atomic_load_n(&gDispFenceFallback, __ATOMIC_RELAXED));
    add("first: int=%#x fsr=%#x fsynr=%#x far=%#llx | smmu: fsr=%#x fsynr=%#x far=%#llx | boot_far=%#llx\n",
        __atomic_load_n(&gFirstFaultStatus, __ATOMIC_RELAXED),
        __atomic_load_n(&gFirstFaultFsr, __ATOMIC_RELAXED),
        __atomic_load_n(&gFirstFaultFsynr, __ATOMIC_RELAXED),
        static_cast<unsigned long long>(__atomic_load_n(&gFirstFaultFar, __ATOMIC_RELAXED)),
        __atomic_load_n(&gFirstSmmuFsr, __ATOMIC_RELAXED),
        __atomic_load_n(&gFirstSmmuFsynr, __ATOMIC_RELAXED),
        static_cast<unsigned long long>(__atomic_load_n(&gFirstSmmuFar, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gBootFarBefore, __ATOMIC_RELAXED)));
    uint64_t ib1Addr = 0u, ib2Addr = 0u;
    uint32_t curRptr = 0u;
    if (gOps.gpuRd) {
        const bool needOob = (gOps.oobAcquire != nullptr);
        const bool oobHeld = !needOob || gOps.oobAcquire(nullptr);
        if (oobHeld && (!gOps.gxLiveReady || gOps.gxLiveReady())) {
            curRptr = gOps.gpuRd(A740_CP_RB_RPTR);
            const uint32_t ib1Lo = gOps.gpuRd(kRegCpIb1Base);
            const uint32_t ib1Hi = gOps.gpuRd(kRegCpIb1Base + 1u);
            const uint32_t ib2Lo = gOps.gpuRd(kRegCpIb2Base);
            const uint32_t ib2Hi = gOps.gpuRd(kRegCpIb2Base + 1u);
            ib1Addr = (uint64_t(ib1Hi) << 32) | ib1Lo;
            ib2Addr = (uint64_t(ib2Hi) << 32) | ib2Lo;
            const uint64_t bvIb1 = (uint64_t(gOps.gpuRd(kRegCpBvIb1Base + 1u)) << 32) | gOps.gpuRd(kRegCpBvIb1Base);
            const uint64_t bvIb2 = (uint64_t(gOps.gpuRd(kRegCpBvIb2Base + 1u)) << 32) | gOps.gpuRd(kRegCpBvIb2Base);
            uint32_t sqePc = 0u, sqeOp = 0u, bvSqePc = 0u, bvSqeOp = 0u;
            if (gOps.gpuWr) {
                gOps.gpuWr(kRegCpSqeStatAddr, 0u);
                sqePc = gOps.gpuRd(kRegCpSqeStatData);
                sqeOp = gOps.gpuRd(kRegCpSqeStatData);
                gOps.gpuWr(kRegCpBvSqeStatAddr, 0u);
                bvSqePc = gOps.gpuRd(kRegCpBvSqeStatData);
                bvSqeOp = gOps.gpuRd(kRegCpBvSqeStatData);
            }
            const volatile uint32_t *m0 = static_cast<const volatile uint32_t *>(gMemptrsMem[0].mapping());
            add("regs: rbbm=%#x/%#x/%#x/%#x int0=%#x cphw=%#x cpi=%#x prot=%#x scr2=%#x swcntl=%#x sqe=%#x/%#x bvsqe=%#x/%#x\n",
                gOps.gpuRd(kRegRbbmStatus), gOps.gpuRd(kRegRbbmStatus1),
                gOps.gpuRd(kRegRbbmStatus2), gOps.gpuRd(kRegRbbmStatus3),
                gOps.gpuRd(kRegRbbmInt0Status), gOps.gpuRd(kRegCpHwFault),
                gOps.gpuRd(kRegCpIntStatus), gOps.gpuRd(kRegCpProtectStatus),
                gOps.gpuRd(A740_CP_SCRATCH_REG2), gOps.gpuRd(A740_CP_CONTEXT_SWITCH_CNTL),
                sqePc, sqeOp, bvSqePc, bvSqeOp);
            const uint64_t rbBase = (uint64_t(gOps.gpuRd(A740_CP_RB_BASE + 1u)) << 32) | gOps.gpuRd(A740_CP_RB_BASE);
            add("br: rbase=%#llx rptr=%#x wptr=%#x ib1=%#llx/%u ib2=%#llx/%u roq=%#x/%#x m0=(%u,%u,%u,%u)\n",
                static_cast<unsigned long long>(rbBase),
                curRptr, gOps.gpuRd(A740_CP_RB_WPTR),
                static_cast<unsigned long long>(ib1Addr), gOps.gpuRd(kRegCpIb1Rem),
                static_cast<unsigned long long>(ib2Addr), gOps.gpuRd(kRegCpIb2Rem),
                gOps.gpuRd(kRegCpRoqAvailIb1), gOps.gpuRd(kRegCpRoqAvailIb2),
                m0 ? m0[0] : 0u, m0 ? m0[1] : 0u, m0 ? m0[2] : 0u, m0 ? m0[3] : 0u);
            add("bv: bvr=%#x hwf=%#x ib1=%#llx/%u ib2=%#llx/%u roq=%#x/%#x\n",
                gOps.gpuRd(kRegCpBvRbRptr), gOps.gpuRd(kRegCpBvHwFault),
                static_cast<unsigned long long>(bvIb1), gOps.gpuRd(kRegCpBvIb1Rem),
                static_cast<unsigned long long>(bvIb2), gOps.gpuRd(kRegCpBvIb2Rem),
                gOps.gpuRd(kRegCpBvRoqAvailIb1), gOps.gpuRd(kRegCpBvRoqAvailIb2));
        } else {
            add("%s", "regs: gx collapsed (IFPC)\n");
        }
        if (needOob && oobHeld && gOps.oobRelease) gOps.oobRelease(nullptr);
    }
    const A740RingWptrStats ws0 = gTurnipRings.ringAt(0).wptrStats();
    add("rings: mode=%s cur=%u sw=%u fail=%u nudges=%u sr=%u sc=%u r0w=(%u,%u,%u,%u) mroob=%u sub=%#x ret=%#x | r0=%u/%u(n%u,g%u,s%u) r1=%u/%u r2=%u/%u r3=%u/%u\n",
        gTurnipRings.singleRing() ? "1r" : "4r",
        gTurnipRings.current(), gTurnipRings.switching() ? 1u : 0u, gTurnipRings.failed() ? 1u : 0u,
        gTurnipRings.nudgeCount(), gTurnipRings.switchRetries(), gTurnipRings.staleStopClears(),
        ws0.writes, ws0.dropped, ws0.retries, ws0.failures,
        gMultiRingOobHeld ? 1u : 0u, gTurnipRings.submitted(), gTurnipRings.retired(),
        gTurnipRings.ringAt(0).lastSubmitted(), gTurnipRings.ringAt(0).completed(),
        gTurnipRings.ringAt(0).writeIndex(), gTurnipRings.ringAt(0).given(), gTurnipRings.ringAt(0).rptrShadow(),
        gTurnipRings.ringAt(1).lastSubmitted() & 0x3fffffffu, gTurnipRings.ringAt(1).completed() & 0x3fffffffu,
        gTurnipRings.ringAt(2).lastSubmitted() & 0x3fffffffu, gTurnipRings.ringAt(2).completed() & 0x3fffffffu,
        gTurnipRings.ringAt(3).lastSubmitted() & 0x3fffffffu, gTurnipRings.ringAt(3).completed() & 0x3fffffffu);
    add("boot: zap=%u begin=%#x nop=%u irq=%u->%u framed=%u(val=%#x,bv=%u,r=%#x,b=%#x) prr=%u(actlr=%#x,pa=%#llx)\n",
        __atomic_load_n(&gBootZapOk, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootBeginStatus, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootNopOk, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootIrqBefore, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootIrqAfter, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootFramedOk, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootFramedVal, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootFramedBv, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootFramedRptr, __ATOMIC_RELAXED),
        __atomic_load_n(&gBootFramedBvr, __ATOMIC_RELAXED),
        __atomic_load_n(&gPrrOk, __ATOMIC_RELAXED),
        __atomic_load_n(&gPrrActlr, __ATOMIC_RELAXED),
        static_cast<unsigned long long>(__atomic_load_n(&gPrrPhys, __ATOMIC_RELAXED)));
    if (const volatile uint32_t *r0w = static_cast<const volatile uint32_t *>(gRingMem[0].mapping())) {
        const uint32_t mask = uint32_t(A740_RING_BYTES / 4u - 1u);
        const uint32_t start = (curRptr - 16u) & mask;
        add("r0[%#x..+24]:", start);
        for (uint32_t i = 0; i < 24u; ++i) add(" %08x", r0w[(start + i) & mask]);
        add("%s", "\n");
    }
    if (ib1Addr && !(ib1Addr & 3u)) {
        uint64_t pa = 0u;
        if (translateIova(ib1Addr, &pa)) {
            const size_t avail = 4096u - size_t(pa & 0xfffULL);
            const size_t nw = avail / 4u < 64u ? avail / 4u : 64u;
            uint32_t w[64]{};
            if (nw && readPhysBytes(pa, w, nw * 4u)) {
                add("ib1@%#llx(pa=%#llx):", static_cast<unsigned long long>(ib1Addr), static_cast<unsigned long long>(pa));
                for (size_t i = 0; i < nw; ++i) add(" %08x", w[i]);
                add("%s", "\n");
            }
        }
    }
    if (ib2Addr && !(ib2Addr & 3u)) {
        uint64_t pa = 0u;
        if (translateIova(ib2Addr, &pa)) {
            const size_t avail = 4096u - size_t(pa & 0xfffULL);
            const size_t nw = avail / 4u < 16u ? avail / 4u : 16u;
            uint32_t w[16]{};
            if (nw && readPhysBytes(pa, w, nw * 4u)) {
                add("ib2@%#llx(pa=%#llx):", static_cast<unsigned long long>(ib2Addr), static_cast<unsigned long long>(pa));
                for (size_t i = 0; i < nw; ++i) add(" %08x", w[i]);
                add("%s", "\n");
            }
        }
    }
    if (ready && used + 1u < size) {
        const size_t n = gTurnipDevice.describe(out + used, size - used);
        used += n < size - used ? n : size - used - 1u;
    }
    out[used] = '\0';
    return used;
}

} // extern "C"
