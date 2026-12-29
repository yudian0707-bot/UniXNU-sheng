// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8550 DPU 9.0 Display Backend for Xiaomi Pad 6S Pro (sheng, NT36532E 3048x2032).
//
// Registers with GopFramebuffer's NativeDpuBackend.h interface and uses the shared
// SM8550 DPU 9.0 kit (Sm8550Dpu9Catalog/Planes/Color/Sync.h) to provide:
//   - 2-LM / 2-pipe (3048x2032, 1524 px/LM, DSC 1.1 762x16, splash 0xb8000000)
//   - Multi-layer SSPP allocation (VIG0..3 + DMA0..5) and SmartDMA v2.5 Multi-Rect
//   - QSEED4 v3.2 scaling, NV12/P010 CSC10, 10-bit l10r, FP16 RGhA
//   - UBWC 4.0 (MDSS+0x58 readback + FDT highest_bank_bit) and per-pipe error counters
//   - Same-layout FetchLayout fast-flip (address + CTL_FLUSH only)
//   - DSPP PCC/GC/IGC/Dither helpers and GPU<->DPU scanout sync (RecoveryDrain,
//     ProofCache, ScanoutWaitCoordinator, DeferredFenceQuery)
//   - VFP-scheduled DSI DCS (DSI_DMA_SCHEDULE_CTRL @ DSI + 0x100)
//
// All MMIO mappings align down to PAGE_SIZE so this driver works identically on
// 16 KiB CPU + 4 KiB GPU hybrid kernels and 4 KiB CPU kernels.

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "NativeDpuBackend.h"
#include "dpu/Sm8550Dpu9Catalog.h"
#include "dpu/Sm8550Dpu9Planes.h"
#include "dpu/Sm8550Dpu9Color.h"
#include "dpu/Sm8550Dpu9Sync.h"
#if defined(SHENG_TURNIP_GPU) && !defined(SHENG_DPU9_HOST_TEST)
#include "TurnipGpuBridge.h"
#endif

extern "C" bool sheng_dp_dpu_is_active(void) __attribute__((weak_import));

#ifndef SHENG_DPU9_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread_call.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>

extern "C" {
bool sheng_display_standby_mmio_ready(void);
bool sheng_dpu_vblank_avr_kick(void);
bool sheng_display_send_hs_dma(const uint8_t *packet, uint32_t bytes);
}
#endif

namespace {

constexpr uint32_t kShengPanelWidth  = 3048u;
constexpr uint32_t kShengPanelHeight = 2032u;
constexpr uint8_t  kShengPanelMixers = 2u;
constexpr uint32_t kShengDscSliceW   = 762u;
constexpr uint32_t kShengDscSliceH   = 16u;
constexpr uint64_t kShengSplashBase  = 0xb8000000ull;
constexpr uint32_t kShengDefaultHz   = 120u;
constexpr uint32_t kDsiDmaSchedCtrl  = 0x0100u;

// NT36532E video-mode vertical timing constants (vertical sync + back porch).
constexpr uint32_t kNt36532eVpw = 2u;
constexpr uint32_t kNt36532eVbp = 14u;

// SM8550 DPU 9.0 / MDSS UBWC 4.0 register offsets & bitfields (aligned with
// ianchb/sm8550-mainline: drivers/gpu/drm/msm/registers/display/mdss.xml,
// drivers/gpu/drm/msm/msm_mdss.c, include/linux/soc/qcom/ubwc.h,
// drivers/soc/qcom/ubwc_config.c, drivers/gpu/drm/msm/disp/dpu1/dpu_hw_sspp.c).
constexpr uint32_t kMdssUbwcDecHwVer     = 0x0058u;
constexpr uint32_t kMdssUbwcStaticReg    = 0x0144u;
constexpr uint32_t kMdssUbwcCtrl2Reg     = 0x0150u;
constexpr uint32_t kMdssUbwcPredModeReg  = 0x0154u;
constexpr uint32_t kSsppSwPixExtC0Lr     = 0x0100u;
constexpr uint32_t kSsppSwPixExtC0Tb     = 0x0104u;
constexpr uint32_t kSsppSwPixExtC0Req    = 0x0108u;
constexpr uint32_t kSsppSwPixExtC1Lr     = 0x0110u;
constexpr uint32_t kSsppSwPixExtC1Tb     = 0x0114u;
constexpr uint32_t kSsppSwPixExtC1Req    = 0x0118u;
constexpr uint32_t kSsppSwPixExtC3Lr     = 0x0120u;
constexpr uint32_t kSsppSwPixExtC3Tb     = 0x0124u;
constexpr uint32_t kSsppSwPixExtC3Req    = 0x0128u;
constexpr uint32_t kDpuFetchCfgReset     = 0x00000087u;
constexpr uint32_t kMdpOpBwcEn           = 1u << 0;
constexpr uint32_t kMdpOpPeOverride      = 1u << 31;
constexpr uint32_t kUbwcFetchMode        = 2u << 30;
constexpr uint32_t kUbwcBgraUnpackWzyx   = 0x03010002u;
constexpr uint32_t kUbwcStaticCtrlRgb40  = 1u << 30;
constexpr uint32_t kUbwcErrClearBit      = 1u << 31;

// Mainline msm_mdss_6x_setup_ubwc() encoding for MDSS_UBWC_STATIC (0x144).
constexpr uint32_t encodeMainlineMdssUbwcStatic(uint32_t swizzle, uint32_t hbb,
                                                bool bankSpread, bool macrotile) {
    const uint32_t hbbEnc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return (swizzle & 0x7u) |
           (bankSpread ? (1u << 3) : 0u) |
           ((hbbEnc & 0x7u) << 4) |
           (macrotile ? (1u << 12) : 0u);
}

// Mainline qcom_ubwc_version_tag() encoding for MDSS_UBWC_CTRL_2 (0x150).
// SM8550 uses UBWC 4.0 encoding (ubwc_config.c: ubwc_4_0_hbb16 -> tag 2),
// even though MDSS_UBWC_DEC_HW_VERSION reports a 4.3-capable decoder (0x40030001).
constexpr uint32_t mainlineUbwcCtrl2Tag(uint32_t decHwVer) {
    (void)decHwVer;
    return 2u; // UBWC 4.0
}

// Mainline dpu_hw_sspp.c SSPP_FETCH_CONFIG (0x48) encoding for UBWC fetch.
constexpr uint32_t encodeMainlineFetchConfig(uint32_t hbb) {
    const uint32_t hbbEnc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return kDpuFetchCfgReset | (hbbEnc << 18);
}

extern "C" void syncUbwcDiag(void);
constexpr uint32_t kSsppRec1SrcSize   = 0x0160u;
constexpr uint32_t kSsppRec1OutSize   = 0x0164u;
constexpr uint32_t kSsppRec1SrcXy     = 0x0168u;
constexpr uint32_t kSsppRec1OutXy     = 0x016cu;
constexpr uint32_t kSsppMultirectOp   = 0x0158u;

// CTL flush bits for Layer Mixers 0..1.
// Note: BIT(31) in CTL_FLUSH is the CTL_INTF_FLUSH summary bit in DPU 9.0
// (dpu_hw_ctl.c); it only clears once CTL_INTF_FLUSH is also written and cleared.
// Setting it without programming CTL_INTF_FLUSH keeps CTL_FLUSH & pendingFlushMask
// permanently non-zero, forcing every direct flip into the 50 ms latch timeout (20 FPS).
constexpr uint32_t kCtlFlushLm0       = 1u << 6;
constexpr uint32_t kCtlFlushLm1       = 1u << 7;

// SM8550 DPU 9.0 DSPP / PCC v4.0 constants (verified against mainline Linux
// dpu_9_0_sm8550.h: DSPP0=0x54000, DSPP1=0x56000, len=0x1800, stride=0x2000;
// note Sm8550Dpu9Catalog.h carries kDsppStride=0x1000 which must NOT be used here).
constexpr uint32_t kShengDsppBase       = 0x54000u;
constexpr uint32_t kShengDsppStride     = 0x02000u;
constexpr uint32_t kShengDsppPccOffset  = 0x01700u;
constexpr uint32_t kCtlDsppFlushBase    = 0x0013cu;
constexpr uint32_t kCtlDsppPccFlushBit  = 1u << 4;
constexpr uint32_t kCtlFlushDspp        = 1u << 29;

// SM8550 DPU 9.0 static-screen AVR constants (verified against ianchb/sm8550-mainline @ 42f3b40c
// dpu_hw_intf.c, dpu_9_0_sm8550.h, dpu_hw_ctl.c, dsi.xml and NT36532E 120/60 Hz AVR mode).
constexpr uint32_t kShengIntf1Base      = 0x35000u;
constexpr uint32_t kShengIntf2Base      = 0x36000u;
constexpr uint32_t kIntfConfig          = 0x004u;
constexpr uint32_t kIntfHsyncCtl        = 0x008u;
constexpr uint32_t kIntfVsyncPeriodF0   = 0x00cu;
constexpr uint32_t kIntfVsyncWidthF0    = 0x014u;
constexpr uint32_t kIntfDispVStartF0    = 0x01cu;
constexpr uint32_t kIntfDispVEndF0      = 0x024u;
constexpr uint32_t kIntfDispHctl        = 0x03cu;
constexpr uint32_t kIntfDataHctl        = 0x064u;
constexpr uint32_t kIntfFrameCount      = 0x0acu;
constexpr uint32_t kIntfLineCount       = 0x0b0u;
constexpr uint32_t kIntfProgFetchStart  = 0x170u;
constexpr uint32_t kIntfAvrControl      = 0x270u;
constexpr uint32_t kIntfAvrMode         = 0x274u;
constexpr uint32_t kIntfAvrVtotal       = 0x27cu;
constexpr uint32_t kCtlIntfFlush        = 0x110u;
constexpr uint32_t kCtlIntfFlushDsi     = (1u << 1) | (1u << 2);
constexpr uint32_t kCtlFlushIntf        = 1u << 31;
constexpr uint32_t kDsiVidCfg0Raw       = 0x010u; // dsi.xml 0x00c + 4 (DSI 6G v2.7 shift)
constexpr uint32_t kDsiActiveHRaw       = 0x024u; // dsi.xml 0x020 + 4
constexpr uint32_t kDsiActiveVRaw       = 0x028u; // dsi.xml 0x024 + 4
constexpr uint32_t kDsiTotalRaw         = 0x02cu; // dsi.xml 0x028 + 4
constexpr uint32_t kDsiActiveHsyncRaw   = 0x030u; // dsi.xml 0x02c + 4
constexpr uint32_t kDsiVsyncVposRaw     = 0x038u; // dsi.xml 0x034 + 4
constexpr uint32_t kDsiTimingFlushRaw   = 0x1e4u; // dsi.xml 0x1e0 + 4
constexpr uint32_t kDsiTimingDbRaw      = 0x1e8u; // dsi.xml 0x1e4 + 4
constexpr uint32_t kDsiVidCfg0Avr       = 1u << 29;
constexpr uint32_t kAvrIdleMs           = 150u;
constexpr uint32_t kAvrMinVp            = 1000000u;
constexpr uint32_t kAvrMaxVp            = 4000000u;

// NT36532E 120 Hz bootloader baseline reference constants (per bonded link).
constexpr int32_t  kNt36532eBaseHfpLink = 196;
constexpr int32_t  kNt36532eBaseVfp     = 26;
constexpr uint8_t  kMipiDsiLongWrite    = 0x39u;
constexpr uint8_t  kMsmDsiFlagLong      = 0x40u;
constexpr uint8_t  kMsmDsiFlagLast      = 0x80u;

// MMIO abstraction (real IODeviceMemory in kernel, mock register bank in host tests).
struct MmioOps {
    void *cookie;
    uint32_t (*rdMdss)(void *cookie, uint32_t off);
    void     (*wrMdss)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdMdp)(void *cookie, uint32_t off);
    void     (*wrMdp)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdDsi)(void *cookie, unsigned dsiIdx, uint32_t off);
    void     (*wrDsi)(void *cookie, unsigned dsiIdx, uint32_t off, uint32_t val);
    uint64_t (*nowAbs)(void *cookie);
    uint32_t (*fdtHbb)(void *cookie);
    void     (*barrier)(void *cookie);
};

#ifndef SHENG_DPU9_HOST_TEST
struct MmioRegion {
    OSSharedPtr<IOMemoryMap> map;
    volatile uint8_t *va = nullptr;

    bool mapPhys(uint64_t phys, uint64_t bytes) {
        const uint64_t pageMask = uint64_t(PAGE_SIZE) - 1u;
        const uint64_t offset = phys & pageMask;
        const uint64_t span = (bytes + offset + pageMask) & ~pageMask;
        IODeviceMemory *mem = IODeviceMemory::withRange(phys - offset, span);
        if (!mem) return false;
        map = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
        mem->release();
        va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress() + offset) : nullptr;
        return va != nullptr;
    }

    void unmap() {
        map.reset();
        va = nullptr;
    }

    uint32_t rd32(uint32_t off) const {
        return va ? *reinterpret_cast<const volatile uint32_t *>(va + off) : 0u;
    }

    void wr32(uint32_t off, uint32_t val) const {
        if (va) *reinterpret_cast<volatile uint32_t *>(va + off) = val;
    }
};

struct KernelMmio {
    MmioRegion mdss;
    MmioRegion mdp;
    MmioRegion dsi[2];

    bool mapAll() {
        return mdss.mapPhys(sm8550_dpu9::kMdssPhysBase, sm8550_dpu9::kMdssRegionSize) &&
               mdp.mapPhys(sm8550_dpu9::kMdpPhysBase, sm8550_dpu9::kMdpRegionSize) &&
               dsi[0].mapPhys(sm8550_dpu9::kDsi0PhysBase, 0x1000u) &&
               dsi[1].mapPhys(sm8550_dpu9::kDsi1PhysBase, 0x1000u);
    }

    void unmapAll() {
        dsi[1].unmap();
        dsi[0].unmap();
        mdp.unmap();
        mdss.unmap();
    }
};

KernelMmio gKernelMmio;

uint32_t kRdMdss(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdss.rd32(off); }
void     kWrMdss(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdss.wr32(off, v); }
uint32_t kRdMdp(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdp.rd32(off); }
void     kWrMdp(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdp.wr32(off, v); }
uint32_t kRdDsi(void *c, unsigned i, uint32_t off) { return i < 2u ? static_cast<KernelMmio *>(c)->dsi[i].rd32(off) : 0u; }
void     kWrDsi(void *c, unsigned i, uint32_t off, uint32_t v) { if (i < 2u) static_cast<KernelMmio *>(c)->dsi[i].wr32(off, v); }
uint64_t kNowAbs(void *) { return mach_absolute_time(); }
void     kBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); }

uint32_t kFdtHbb(void *) {
    static const char *const kPaths[] = {
        "/soc@0/display-subsystem@ae00000",
        "/soc/display-subsystem@ae00000",
        "/chosen",
    };
    for (const char *path : kPaths) {
        IORegistryEntry *entry = IORegistryEntry::fromPath(path, gIODTPlane);
        if (!entry) continue;
        OSData *prop = OSDynamicCast(OSData, entry->getProperty("qcom,highest-bank-bit"));
        if (!prop) prop = OSDynamicCast(OSData, entry->getProperty("highest-bank-bit"));
        uint32_t hbb = 0u;
        if (prop && prop->getLength() == 4u) {
            memcpy(&hbb, prop->getBytesNoCopy(), 4u);
            // FDT cells are big-endian if raw; handle both little and big endian values in 14..16.
            if (hbb < 14u || hbb > 16u) {
                const uint32_t swapped = __builtin_bswap32(hbb);
                if (swapped >= 14u && swapped <= 16u) hbb = swapped;
            }
        }
        entry->release();
        if (hbb >= 14u && hbb <= 16u) return hbb;
    }
    return 0u;
}
#endif

struct Dpu9State {
    MmioOps io{};
    sm8550_dpu9::PanelTopology topo{kShengPanelWidth, kShengPanelHeight, kShengPanelMixers};
    sm8550_dpu9::UbwcConfig ubwc{};
    sm8550_dpu9::UbwcErrorCounters ubwcErrors{};
    sm8550_dpu9::RecoveryDrain recoveryDrain{};
    sm8550_dpu9::ProofCache proofCache{};
    sm8550_dpu9::ScanoutWaitCoordinator waitCoord{};
    sm8550_dpu9::DeferredFenceQuery deferredFence{};

    bool started = false;
    bool blanked = false;
    bool hasLayout = false;
    bool ubwcReady = false;
    uint32_t ubwcPipeMask = 0u;
    uint32_t ubwcDecVer = 0u;
    uint32_t ubwcMdss144 = 0u;
    uint32_t ubwcCtrl2 = 0u;
    uint32_t ubwcPred = 0u;
    uint32_t refreshHz = kShengDefaultHz;
    uint32_t defaultBgraFmt = 0x237ffu;
    uint32_t defaultBgraPat = 0x03020001u;
    uint32_t pendingFlushMask = 0u;
    uint64_t splashBase = kShengSplashBase;
    uint32_t dscSliceW = kShengDscSliceW;
    uint32_t dscSliceH = kShengDscSliceH;

    native_dpu::FetchLayout lastLayout{};
    sm8550_dpu9::rm::Plan lastPlan{};
    native_dpu::SurfaceKey liveKeys[native_dpu::kMaxLayers]{};
    uint32_t liveKeyCount = 0u;
    native_dpu::SurfaceKey stagedKeys[native_dpu::kMaxLayers]{};
    uint32_t stagedKeyCount = 0u;

    // Telemetry counters for diagnostics.
    uint32_t presents = 0u;
    uint32_t fastFlips = 0u;
    uint32_t fullPrograms = 0u;
    uint32_t latches = 0u;
    uint32_t ubwcFlips = 0u;
    uint32_t vfpDcsCount = 0u;
    uint32_t lastDsiSched = 0u;
};

Dpu9State gDpu9;

#ifndef SHENG_DPU9_HOST_TEST
void dpu9InitPccLock();
void avrInit();
void modeInitLock();
#endif
void dpu9ReplayPcc(Dpu9State &st);
void avrOnPresent(Dpu9State &st, uint64_t nowAbs);
void avrUnblock();
void modeCaptureBaselineLocked(Dpu9State &st);
int  dpu9SwitchRefreshLocked(Dpu9State &st, uint32_t newHz);
extern "C" void sheng_dpu9_avr_quiesce(void);

static void convertLayers(const native_dpu::LayerDesc *layers, uint32_t count,
                          bool active[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::Geometry geom[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::Video video[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::UbwcSurface ubwc[sm8550_dpu9::kMaxLayers],
                          sm8550_dpu9::rm::LayerCaps caps[sm8550_dpu9::kMaxLayers]) {
    const uint32_t n = count < sm8550_dpu9::kMaxLayers ? count : sm8550_dpu9::kMaxLayers;
    for (uint32_t i = 0; i < sm8550_dpu9::kMaxLayers; ++i) {
        active[i] = false;
        geom[i] = {};
        video[i] = {};
        ubwc[i] = {};
        caps[i] = {false};
    }
    for (uint32_t i = 0; i < n; ++i) {
        const auto &L = layers[i];
        active[i] = L.active;
        if (!L.active) continue;
        geom[i] = {L.geom.sx, L.geom.sy, L.geom.sw, L.geom.sh,
                   L.geom.dx, L.geom.dy, L.geom.dw, L.geom.dh};
        video[i] = {L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                    L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
        ubwc[i] = {L.ubwc.active, L.ubwc.pixelOffset, L.ubwc.pixelPitch, L.ubwc.flagPitch, L.ubwc.totalBytes};
        const bool isRgbSingle = !L.video.enabled() && L.format != native_dpu::kFmtRgba16f && !L.ubwc.active;
        caps[i] = {L.mrEligible && isRgbSingle && !geom[i].scaled()};
    }
}

static bool validateAndPlan(const Dpu9State &st, const native_dpu::LayerDesc *layers, uint32_t count,
                            sm8550_dpu9::rm::Plan &plan) {
    if (!layers || !count || count > native_dpu::kMaxLayers) return false;
    bool active[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::Geometry geom[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::Video video[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::UbwcSurface ubwc[sm8550_dpu9::kMaxLayers];
    sm8550_dpu9::rm::LayerCaps caps[sm8550_dpu9::kMaxLayers];
    convertLayers(layers, count, active, geom, video, ubwc, caps);

    for (uint32_t i = 0; i < count; ++i) {
        if (!layers[i].active) continue;
        const auto &L = layers[i];
        if (!L.iova) return false;
        if (L.video.enabled()) {
            if (!sm8550_dpu9::isVideoFourcc(L.format)) return false;
            sm8550_dpu9::Qseed4Config qcfg{};
            if (!sm8550_dpu9::computeQseed4Config(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh, true, qcfg))
                return false;
        } else {
            sm8550_dpu9::PixelFormat pf{};
            if (!sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf))
                return false;
            if (L.ubwc.active) {
                if (!sm8550_dpu9::ubwcCovers(L.ubwc.totalBytes, L.ubwc.pixelOffset, L.ubwc.pixelPitch,
                                             L.ubwc.flagPitch, uint64_t(L.geom.sx) + L.geom.sw,
                                             uint64_t(L.geom.sy) + L.geom.sh))
                    return false;
            } else if (!L.stride || L.stride < L.geom.sw * pf.bpp) {
                return false;
            }
            if (geom[i].scaled()) {
                sm8550_dpu9::Qseed4Config qcfg{};
                if (!sm8550_dpu9::computeQseed4Config(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh, false, qcfg))
                    return false;
            }
        }
    }
    const bool allowDma45 = !(&sheng_dp_dpu_is_active && sheng_dp_dpu_is_active());
    if (!sm8550_dpu9::rm::allocate(st.topo, active, geom, video, caps, allowDma45, true, plan)) return false;
    // VIG2/3 are reserved for source-split external scaling while DP owns CTL1.
    // Multi-layer boot configurations opt out of external scaling.
    return allowDma45 || count > 1u || !(plan.pipeMask & 0xcu);
}

static void programPipeAddresses(Dpu9State &st, const sm8550_dpu9::rm::Assign &a,
                                 const native_dpu::LayerDesc &L) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    if (L.video.enabled()) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.video.yBase);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova + L.video.uvBase);
    } else if (L.ubwc.active) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    } else {
        const uint32_t addrReg = (a.rect == 0u) ? sm8550_dpu9::kSsppSrc0Addr : sm8550_dpu9::kSsppSrc1Addr;
        st.io.wrMdp(st.io.cookie, base + addrReg, L.iova);
    }
}

static void programPipeFull(Dpu9State &st, const sm8550_dpu9::rm::Assign &a,
                            const native_dpu::LayerDesc &L) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    const uint32_t sliceW = st.topo.sliceWidth();
    const uint32_t outW = uint32_t(a.ox1 - a.ox0);
    const uint32_t outH = uint32_t(a.oy1 - a.oy0);
    const uint32_t lmX = a.ox0 - uint32_t(a.slice) * sliceW;
    const uint32_t lmY = a.oy0;

    // Proportional source crop for multi-LM horizontal split.
    const uint32_t srcRelX = L.geom.dw ? uint32_t((uint64_t(a.ox0 - L.geom.dx) * L.geom.sw) / L.geom.dw) : 0u;
    const uint32_t srcW = L.geom.dw ? uint32_t((uint64_t(outW) * L.geom.sw) / L.geom.dw) : outW;
    const uint32_t srcH = L.geom.sh;
    const uint32_t srcX = L.geom.sx + srcRelX;
    const uint32_t srcY = L.geom.sy;

    if (a.rect == 0u) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcSize,    (srcH << 16) | srcW);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcImgSize, (L.geom.sh << 16) | L.geom.sw);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcXy,      (srcY << 16) | srcX);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutSize,    (outH << 16) | outW);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutXy,      (lmY << 16) | lmX);

        uint32_t opMode = 0u;
        if (L.video.enabled()) {
            const sm8550_dpu9::Video v{L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                                       L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, (v.uvPitch << 16) | v.yPitch);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, sm8550_dpu9::encodeVideoSrcFormat(v));
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, 0x03020001u);

            const auto csc = sm8550_dpu9::encodeCsc10Regs(v);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, csc.opMode);
            for (unsigned j = 0; j < 5u; ++j)
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10CoeffBase + j * 4u, csc.coeff[j]);
        } else {
            sm8550_dpu9::PixelFormat pf{};
            (void)sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf);
            const uint32_t pBit = 1u << a.pipe;
            if (L.ubwc.active) {
                // Mainline dpu_hw_sspp.c (UBWC 4.0 RGB + WZYX unpack).
                const uint32_t reqSize = (srcH << 16) | srcW;
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.ubwc.pixelPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.ubwc.flagPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat | kUbwcFetchMode);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, kUbwcBgraUnpackWzyx);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, kUbwcStaticCtrlRgb40);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig,
                            encodeMainlineFetchConfig(st.ubwc.highestBankBit));
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC0Req, reqSize);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC1Req, reqSize);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Lr, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Tb, 0u);
                st.io.wrMdp(st.io.cookie, base + kSsppSwPixExtC3Req, reqSize);
                opMode |= kMdpOpBwcEn | kMdpOpPeOverride;
                st.ubwcPipeMask |= pBit;
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
            } else {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, pf.unpackPattern);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.stride);
                if (st.ubwcPipeMask & pBit) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig, kDpuFetchCfgReset);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
                    st.ubwcPipeMask &= ~pBit;
                }
            }
            if (pf.isFp16) {
                const auto srcTr = static_cast<sm8550_dpu9::Transfer>(L.transfer);
                const uint32_t fpOp = sm8550_dpu9::fp16OpMode(srcTr, sm8550_dpu9::Transfer::Sdr);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, fpOp);
            }
        }
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcOpMode, opMode);

        // QSEED4 v3.2 programming on VIG pipes.
        if (sm8550_dpu9::rm::isVig(a.pipe)) {
            sm8550_dpu9::Qseed4Config qcfg{};
            if (sm8550_dpu9::computeQseed4Config(srcW, srcH, outW, outH, L.video.enabled(), qcfg)) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, qcfg.opMode);
                if (qcfg.enabled) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x10u, qcfg.phaseStepX);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x14u, qcfg.phaseStepY);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4Offset + 0x20u, (qcfg.preloadY << 16) | qcfg.preloadX);
                }
            }
        }
        // SmartDMA Multi-Rect mode control.
        const uint32_t mrCtl = (a.mrMode == sm8550_dpu9::rm::kParallel) ? 0x1u :
                               (a.mrMode == sm8550_dpu9::rm::kTimeMx)   ? 0x3u : 0x0u;
        st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, mrCtl);
    } else {
        // SmartDMA REC1 secondary rectangle.
        st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcSize, (srcH << 16) | srcW);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcXy,   (srcY << 16) | srcX);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1OutSize, (outH << 16) | outW);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1OutXy,   (lmY << 16) | lmX);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.stride);
    }

    programPipeAddresses(st, a, L);
}

static void programCtl0Mixers(Dpu9State &st, const sm8550_dpu9::rm::Plan &plan, bool blank) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    uint32_t fetchActive = 0u;
    uint32_t flushMask = kCtlFlushLm0 | kCtlFlushLm1;

    for (unsigned s = 0; s < st.topo.mixers; ++s) {
        uint32_t ext[5] = {};
        if (!blank) {
            for (unsigned i = 0; i < plan.count; ++i) {
                const auto &a = plan.items[i];
                if (a.slice != s) continue;
                sm8550_dpu9::rm::encodeStage(a.pipe, a.rect, a.stage, ext);
                fetchActive |= sm8550_dpu9::rm::fetchActiveBit(a.pipe);
                flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
            }
        } else {
            uint32_t c0 = 0u, c1 = 0u;
            sm8550_dpu9::packBorderColor(0xff000000u, c0, c1);
            const uint32_t lm = sm8550_dpu9::lmBase(s);
            st.io.wrMdp(st.io.cookie, lm + sm8550_dpu9::kLmBorderColor0, c0);
            st.io.wrMdp(st.io.cookie, lm + sm8550_dpu9::kLmBorderColor1, c1);
        }
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayer0 + s * 4u,    ext[0]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt0 + s * 4u, ext[1]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt1 + s * 4u, ext[2]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt2 + s * 4u, ext[3]);
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt3 + s * 4u, ext[4]);
    }

    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFetchPipeActive, fetchActive);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFlush, flushMask);
    st.io.barrier(st.io.cookie);
    st.pendingFlushMask = flushMask;
}

static bool dpu9Start(void *ctx, uint32_t width, uint32_t height, uint32_t hz) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st) return false;
    if (!width) width = kShengPanelWidth;
    if (!height) height = kShengPanelHeight;
    const uint8_t mixers = (width >= 2048u && (width % 2u) == 0u) ? 2u : 1u;
    const sm8550_dpu9::PanelTopology topo{width, height, mixers};
    if (!topo.valid()) return false;

#ifndef SHENG_DPU9_HOST_TEST
    if (!st->io.rdMdp) {
        if (!gKernelMmio.mapAll()) return false;
        st->io = {&gKernelMmio, kRdMdss, kWrMdss, kRdMdp, kWrMdp, kRdDsi, kWrDsi, kNowAbs, kFdtHbb, kBarrier};
    }
#else
    if (!st->io.rdMdp) return false;
#endif

    st->topo = topo;
    st->refreshHz = (hz == 60u || hz == 90u || hz == 120u || hz == 144u) ? hz : kShengDefaultHz;
    const uint32_t decVer = st->io.rdMdss(st->io.cookie, kMdssUbwcDecHwVer);
    const uint32_t fdtHbb = st->io.fdtHbb ? st->io.fdtHbb(st->io.cookie) : 0u;
    // Match ianchb/sm8550-mainline ubwc_config.c (sm8550 = ubwc_4_0_hbb16) and GpuPowerProbe.cpp (hbb=16).
    const uint32_t hbb = (fdtHbb >= 14u && fdtHbb <= 16u) ? fdtHbb : sm8550_dpu9::kUbwcDefaultHbb;
    st->ubwc = {sm8550_dpu9::kUbwcVersion, hbb, sm8550_dpu9::kUbwcDefaultSwizzle, 1u, 1u, sm8550_dpu9::kUbwcMinAccLength};
    st->ubwcErrors.reset();
    st->ubwcReady = false;
    st->ubwcPipeMask = 0u;
    st->ubwcDecVer = decVer;
    st->ubwcMdss144 = st->io.rdMdss(st->io.cookie, kMdssUbwcStaticReg);
    st->ubwcCtrl2 = st->io.rdMdss(st->io.cookie, kMdssUbwcCtrl2Reg);
    st->ubwcPred = st->io.rdMdss(st->io.cookie, kMdssUbwcPredModeReg);

    // Configure global MDSS UBWC 4.0 decoder registers per mainline msm_mdss_6x_setup_ubwc()
    // with readback verification and rollback on mismatch.
    if ((decVer >> 24) == 0x40u) {
        const uint32_t bootRegs[3] = {st->ubwcMdss144, st->ubwcCtrl2, st->ubwcPred};
        const uint32_t targetRegs[3] = {
            encodeMainlineMdssUbwcStatic(st->ubwc.swizzle, hbb, true, true),
            mainlineUbwcCtrl2Tag(decVer),
            1u,
        };
        const bool alreadyOk = (bootRegs[0] == targetRegs[0] &&
                                bootRegs[1] == targetRegs[1] &&
                                bootRegs[2] == targetRegs[2]);
        if (alreadyOk) {
            st->ubwcReady = true;
        } else {
            st->io.wrMdss(st->io.cookie, kMdssUbwcStaticReg, targetRegs[0]);
            st->io.wrMdss(st->io.cookie, kMdssUbwcCtrl2Reg, targetRegs[1]);
            st->io.wrMdss(st->io.cookie, kMdssUbwcPredModeReg, targetRegs[2]);
            st->io.barrier(st->io.cookie);
            const uint32_t rb0 = st->io.rdMdss(st->io.cookie, kMdssUbwcStaticReg);
            const uint32_t rb1 = st->io.rdMdss(st->io.cookie, kMdssUbwcCtrl2Reg);
            const uint32_t rb2 = st->io.rdMdss(st->io.cookie, kMdssUbwcPredModeReg);
            if (rb0 == targetRegs[0] && rb1 == targetRegs[1] && rb2 == targetRegs[2]) {
                st->ubwcMdss144 = rb0;
                st->ubwcCtrl2 = rb1;
                st->ubwcPred = rb2;
                st->ubwcReady = true;
            } else {
                st->io.wrMdss(st->io.cookie, kMdssUbwcStaticReg, bootRegs[0]);
                st->io.wrMdss(st->io.cookie, kMdssUbwcCtrl2Reg, bootRegs[1]);
                st->io.wrMdss(st->io.cookie, kMdssUbwcPredModeReg, bootRegs[2]);
                st->io.barrier(st->io.cookie);
            }
        }
    }

    // Capture bootloader's live VIG0 BGRA format/unpack pattern if valid.
    const uint32_t liveFmt = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcFormat);
    const uint32_t livePat = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcUnpackPat);
    if (liveFmt) st->defaultBgraFmt = liveFmt;
    if (livePat) st->defaultBgraPat = livePat;

    // Record counters on every start/present/latch so BootLog always reflects live state.
    st->started = true;
    st->blanked = false;
    st->hasLayout = false;
    st->pendingFlushMask = 0u;
    modeCaptureBaselineLocked(*st);
    syncUbwcDiag();
    dpu9ReplayPcc(*st);
    avrUnblock();
    return true;
}

static void dpu9Stop(void *ctx) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st) return;
    sheng_dpu9_avr_quiesce();
    st->started = false;
    st->hasLayout = false;
    st->ubwcReady = false;
    st->ubwcPipeMask = 0u;
    st->pendingFlushMask = 0u;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) st->waitCoord.setLiveSlot(i, 0u);
    st->liveKeyCount = 0u;
    st->stagedKeyCount = 0u;
#ifndef SHENG_DPU9_HOST_TEST
    if (st->io.cookie == &gKernelMmio) {
        gKernelMmio.unmapAll();
        st->io = {};
    }
#endif
}

static bool dpu9CanScanout(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    sm8550_dpu9::rm::Plan plan{};
    return validateAndPlan(*st, layers, layerCount, plan);
}

static bool dpu9Present(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount,
                        bool fastFlip, uint64_t *outLatchHint) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;

    const native_dpu::FetchLayout nextLayout = native_dpu::FetchLayout::fromLayers(layers, layerCount);
    const bool reusePlan = fastFlip && st->hasLayout && !st->blanked && st->lastLayout.matches(nextLayout);

    if (reusePlan) {
        uint32_t flushMask = 0u;
        for (unsigned i = 0; i < st->lastPlan.count; ++i) {
            const auto &a = st->lastPlan.items[i];
            programPipeAddresses(*st, a, layers[a.layer]);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
        st->io.barrier(st->io.cookie);
        st->io.wrMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush, flushMask);
        st->io.barrier(st->io.cookie);
        st->pendingFlushMask = flushMask;
        ++st->fastFlips;
    } else {
        sm8550_dpu9::rm::Plan plan{};
        if (!validateAndPlan(*st, layers, layerCount, plan)) return false;
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            programPipeFull(*st, a, layers[a.layer]);
        }
        programCtl0Mixers(*st, plan, false);
        st->lastPlan = plan;
        st->lastLayout = nextLayout;
        st->hasLayout = true;
        st->blanked = false;
        ++st->fullPrograms;
    }

    // Track staged surface keys so pollLatched promotes them to live scanout keys.
    st->stagedKeyCount = 0u;
    for (uint32_t i = 0; i < layerCount && st->stagedKeyCount < native_dpu::kMaxLayers; ++i) {
        if (!layers[i].active) continue;
        st->stagedKeys[st->stagedKeyCount++] = layers[i].surface;
        const uint64_t key = layers[i].surface.first ? layers[i].surface.first : layers[i].iova;
        st->waitCoord.setLiveSlot(st->stagedKeyCount - 1u, key);
    }
    for (uint32_t i = st->stagedKeyCount; i < native_dpu::kMaxLayers; ++i)
        st->waitCoord.setLiveSlot(i, 0u);

    // Observe & W1C clear per-pipe UBWC error status on active pipes.
    for (unsigned i = 0; i < st->lastPlan.count; ++i) {
        const unsigned p = st->lastPlan.items[i].pipe;
        const uint32_t err = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus);
        if (err) {
            st->ubwcErrors.observe(p, err);
            st->io.wrMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus, kUbwcErrClearBit);
        }
    }

    for (uint32_t i = 0; i < layerCount; ++i) {
        if (layers[i].active && layers[i].ubwc.active) {
            ++st->ubwcFlips;
            break;
        }
    }
    ++st->presents;
    const uint64_t latchNow = st->io.nowAbs ? st->io.nowAbs(st->io.cookie) : 0u;
    if (outLatchHint) *outLatchHint = latchNow;
    syncUbwcDiag();
    avrOnPresent(*st, latchNow);
    return true;
}

static bool dpu9Blank(void *ctx, bool blankOn) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (blankOn) {
        sheng_dpu9_avr_quiesce();
        programCtl0Mixers(*st, st->lastPlan, true);
        st->blanked = true;
        for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) st->waitCoord.setLiveSlot(i, 0u);
        st->liveKeyCount = 0u;
        st->stagedKeyCount = 0u;
    } else {
        st->blanked = false;
        st->hasLayout = false; // force full re-program on next present
        dpu9ReplayPcc(*st);
        avrUnblock();
    }
    return true;
}

static bool dpu9PollLatched(void *ctx, uint64_t *outConfirmAbs) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    const uint32_t pending = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush);
    if ((pending & st->pendingFlushMask) != 0u) return false;

    st->pendingFlushMask = 0u;
    for (uint32_t i = 0; i < st->stagedKeyCount; ++i) st->liveKeys[i] = st->stagedKeys[i];
    st->liveKeyCount = st->stagedKeyCount;
    ++st->latches;
    if (outConfirmAbs && st->io.nowAbs) *outConfirmAbs = st->io.nowAbs(st->io.cookie);
    syncUbwcDiag();
    if (st->waitCoord.scanoutReleased()) {
#ifndef SHENG_DPU9_HOST_TEST
        if (&native_dpu_scanout_released) native_dpu_scanout_released();
#endif
    }
    return true;
}

static bool dpu9ScanoutBusy(void *ctx, uint64_t surfaceKey) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    return st ? st->waitCoord.scanoutBusy(surfaceKey) : false;
}

static void dpu9ScanoutReleased(void *ctx) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (st) (void)st->waitCoord.scanoutReleased();
}

static uint32_t dpu9ActiveScanoutKeys(void *ctx, native_dpu::SurfaceKey *outKeys, uint32_t maxKeys) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    if (!st || !outKeys || !maxKeys) return 0u;
    const uint32_t n = st->liveKeyCount < maxKeys ? st->liveKeyCount : maxKeys;
    for (uint32_t i = 0; i < n; ++i) outKeys[i] = st->liveKeys[i];
    return n;
}

static bool dpu9SetRefreshRate(void *ctx, uint32_t hz) {
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (hz != 60u && hz != 90u && hz != 120u && hz != 144u) return false;
    return dpu9SwitchRefreshLocked(*st, hz) == 0;
}

static uint32_t dpu9GetRefreshRate(void *ctx) {
    auto *st = static_cast<const Dpu9State *>(ctx);
    return st ? st->refreshHz : kShengDefaultHz;
}

static bool dpu9ScheduleVfpDcs(void *ctx, const uint8_t *packet, uint32_t length, uint32_t flags) {
    (void)flags;
    auto *st = static_cast<Dpu9State *>(ctx);
    if (!st || !st->started || !packet || !length || length > 256u) return false;
    const uint32_t sched = sm8550_dpu9::computeVfpDcsSchedule(kNt36532eVpw, kNt36532eVbp,
                                                              st->topo.height, !st->blanked);
    if (!sched) return false;
    for (unsigned d = 0; d < st->topo.mixers && d < 2u; ++d) {
        st->io.wrDsi(st->io.cookie, d, kDsiDmaSchedCtrl, sched);
    }
    st->io.barrier(st->io.cookie);
    st->lastDsiSched = sched;
    ++st->vfpDcsCount;
    return true;
}

const NativeDpuBackendOps gShengDpu9Ops = {
    native_dpu::kBackendAbiVersion,
    sizeof(NativeDpuBackendOps),
    native_dpu::kCapMultiLayer |
        native_dpu::kCapSmartDma |
        native_dpu::kCapQseed4 |
        native_dpu::kCapYuvNv12P010 |
        native_dpu::kCap10BitL10r |
        native_dpu::kCapFp16Rgha |
        native_dpu::kCapUbwcDirect |
        native_dpu::kCapFastFlip |
        native_dpu::kCapSmmuLeafAudit |
        native_dpu::kCapDynamicRefresh |
        native_dpu::kCapVfpDcs,
    "sm8550-dpu9-sheng",
    &gDpu9,
    dpu9Start,
    dpu9Stop,
    dpu9CanScanout,
    dpu9Present,
    dpu9Blank,
    dpu9PollLatched,
    // Delegate per-surface producer fence waiting to NativeLegacyDisplay's OPT-E1
    // native_adreno_surface_fence() path (with lock-free ring-done fallback and IRQ wakes).
    nullptr,
    dpu9ScanoutBusy,
    dpu9ScanoutReleased,
    dpu9ActiveScanoutKeys,
    dpu9SetRefreshRate,
    dpu9GetRefreshRate,
    dpu9ScheduleVfpDcs,
};

#if defined(SHENG_TURNIP_GPU) && !defined(SHENG_DPU9_HOST_TEST)
static bool dpu9TurnipQuerySurfaceFences(void *, const native_dpu::SurfaceKey *, uint32_t,
                                         uint32_t *issued, uint32_t *retired, uint32_t *status) {
    if (!issued || !retired || !status) return false;
    *status = native_dpu::kFenceReadyGlobal;
    return sheng_turnip_gpu_query_fences(issued, retired);
}

const NativeDpuBackendOps gShengDpu9TurnipOps = {
    native_dpu::kBackendAbiVersion,
    sizeof(NativeDpuBackendOps),
    gShengDpu9Ops.capabilities,
    "sm8550-dpu9-sheng",
    &gDpu9,
    dpu9Start,
    dpu9Stop,
    dpu9CanScanout,
    dpu9Present,
    dpu9Blank,
    dpu9PollLatched,
    dpu9TurnipQuerySurfaceFences,
    dpu9ScanoutBusy,
    dpu9ScanoutReleased,
    dpu9ActiveScanoutKeys,
    dpu9SetRefreshRate,
    dpu9GetRefreshRate,
    dpu9ScheduleVfpDcs,
};
#endif

} // namespace

// Fixed-size UBWC surface/companion registry (mirrors PadDpuUbwc.h: never evicts
// an active entry mid-stream; direct entries are refcounted; companion descriptors
// are unique and retained while registered).
namespace {
constexpr unsigned kUbwcMaxEntries = 64u;
constexpr unsigned kScanoutMaxSlots = 8u;

struct UbwcRegistryEntry {
    uint64_t physical = 0u;
    void *compDesc = nullptr;
    uint32_t totalBytes = 0u;
    uint32_t pixelOffset = 0u;
    uint32_t pixelPitch = 0u;
    uint32_t flagPitch = 0u;
    uint32_t users = 0u;
    uint64_t compGen = 0u;
    uint64_t ownerId = 0u;
    bool ready = true;
    uint64_t compPa = 0u;
};

UbwcRegistryEntry gUbwcEntries[kUbwcMaxEntries];
uint64_t gScanoutSlotPa[kScanoutMaxSlots];
uint32_t gUbwcEntryCount = 0u;
#ifndef SHENG_DPU9_HOST_TEST
IOLock *gUbwcLock = nullptr;

void ubwcLock() {
    if (!gUbwcLock) return;
    IOLockLock(gUbwcLock);
}
void ubwcUnlock() {
    if (!gUbwcLock) return;
    IOLockUnlock(gUbwcLock);
}
#else
void ubwcLock() {}
void ubwcUnlock() {}
using HostCompPaFn = uint64_t (*)(void *);
using HostCompRefFn = void (*)(void *);
using HostCompPrepareFn = bool (*)(void *);
static HostCompPaFn gHostCompPaFn = nullptr;
static HostCompRefFn gHostCompRetainFn = nullptr;
static HostCompRefFn gHostCompReleaseFn = nullptr;
static HostCompPrepareFn gHostCompPrepareFn = nullptr;
#endif

void ubwcRetainComp(void *comp) {
    if (!comp) return;
#ifndef SHENG_DPU9_HOST_TEST
    static_cast<IOMemoryDescriptor *>(comp)->retain();
#else
    if (gHostCompRetainFn) gHostCompRetainFn(comp);
#endif
}

void ubwcReleaseComp(void *comp) {
    if (!comp) return;
#ifndef SHENG_DPU9_HOST_TEST
    static_cast<IOMemoryDescriptor *>(comp)->release();
#else
    if (gHostCompReleaseFn) gHostCompReleaseFn(comp);
#endif
}

bool ubwcRetainAndQueryCompPa(void *comp, uint64_t *outPa) {
    if (!comp || !outPa) return false;
    ubwcRetainComp(comp);
#ifndef SHENG_DPU9_HOST_TEST
    IOByteCount seg0Len = 0;
    const uint64_t pa = static_cast<IOMemoryDescriptor *>(comp)->getPhysicalSegment(0, &seg0Len, kIOMemoryMapperNone);
    if (seg0Len == 0 || pa == 0u) {
        ubwcReleaseComp(comp);
        return false;
    }
    *outPa = pa;
    return true;
#else
    const uint64_t pa = gHostCompPaFn
        ? gHostCompPaFn(comp)
        : static_cast<uint64_t>(reinterpret_cast<uintptr_t>(comp));
    if (pa == 0u) {
        ubwcReleaseComp(comp);
        return false;
    }
    *outPa = pa;
    return true;
#endif
}

bool ubwcPrepareComp(void *comp) {
    if (!comp) return true;
#ifndef SHENG_DPU9_HOST_TEST
    return static_cast<IOMemoryDescriptor *>(comp)->prepare() == kIOReturnSuccess;
#else
    return !gHostCompPrepareFn || gHostCompPrepareFn(comp);
#endif
}

bool ubwcStoreEntry(uint64_t physical, void *compDesc, uint32_t totalBytes,
                    uint32_t pixelOffset, uint32_t pixelPitch, uint32_t flagPitch) {
    if (!physical || (physical & 4095u) ||
        !sm8550_dpu9::ubwcCovers(totalBytes, pixelOffset, pixelPitch, flagPitch, pixelPitch / 4u, 1u))
        return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool ok = false;
    bool addedComp = false;
    uint64_t compPa = 0u;
    // Retain BEFORE publishing into gUbwcEntries so a concurrent native_adreno_clear_ubwc_by_companion()
    // cannot release compDesc before our retain runs (eliminates post-unlock UAF race).
    if (compDesc && !ubwcRetainAndQueryCompPa(compDesc, &compPa)) return false;
    ubwcLock();
    int emptyIdx = -1;
    bool matched = false;
    for (unsigned i = 0; i < kUbwcMaxEntries; ++i) {
        auto &e = gUbwcEntries[i];
        if (!e.physical) {
            if (emptyIdx < 0) emptyIdx = int(i);
            continue;
        }
        if (e.physical != physical) {
            if (compDesc && (e.compDesc == compDesc || (compPa && e.compPa == compPa))) { matched = true; break; }
            continue;
        }
        matched = true;
        // Legacy unowned writes must never match, increment, or overwrite an owner-bound entry.
        if (e.ownerId == 0u && e.compDesc == compDesc && e.compPa == compPa && e.totalBytes == totalBytes &&
            e.pixelOffset == pixelOffset && e.pixelPitch == pixelPitch &&
            e.flagPitch == flagPitch && e.users != UINT32_MAX) {
            if (!e.compDesc) ++e.users;
            ok = true;
        }
        break;
    }
    if (!matched && emptyIdx >= 0) {
        auto &e = gUbwcEntries[emptyIdx];
        e = {physical, compDesc, totalBytes, pixelOffset, pixelPitch, flagPitch, 1u, 0u, 0u, true, compPa};
        ++gUbwcEntryCount;
        addedComp = (compDesc != nullptr);
        ok = true;
    }
    ubwcUnlock();
    if (!addedComp && compDesc) ubwcReleaseComp(compDesc);
    return ok;
}

} // namespace

extern "C" {
// [0] registered (1=yes, 0=off, -1=failed), [1] presents, [2] fastFlips, [3] fullPrograms,
// [4] latches, [5] ubwcHbb, [6] ubwcErrorEvents, [7] vfpDcsCount
volatile int32_t native_dpu9_stats[8];
// [0] ready, [1] decVer, [2] mdss144, [3] ctrl2, [4] pred,
// [5] ubwcFlips, [6] uerrEvents, [7] lastErr, [8] regEntries, [9] hbb
volatile uint32_t native_dpu9_ubwc_diag[10];
volatile int32_t native_dpu9_ubwc_mode = 0;

void syncUbwcDiag(void) {
    native_dpu9_stats[1] = int32_t(gDpu9.presents);
    native_dpu9_stats[2] = int32_t(gDpu9.fastFlips);
    native_dpu9_stats[3] = int32_t(gDpu9.fullPrograms);
    native_dpu9_stats[4] = int32_t(gDpu9.latches);
    native_dpu9_stats[5] = int32_t(gDpu9.ubwc.highestBankBit);
    native_dpu9_stats[6] = int32_t(gDpu9.ubwcErrors.totalEvents);
    native_dpu9_stats[7] = int32_t(gDpu9.vfpDcsCount);
    native_dpu9_ubwc_diag[0] = gDpu9.ubwcReady ? 1u : 0u;
    native_dpu9_ubwc_diag[1] = gDpu9.ubwcDecVer;
    native_dpu9_ubwc_diag[2] = gDpu9.ubwcMdss144;
    native_dpu9_ubwc_diag[3] = gDpu9.ubwcCtrl2;
    native_dpu9_ubwc_diag[4] = gDpu9.ubwcPred;
    native_dpu9_ubwc_diag[5] = gDpu9.ubwcFlips;
    native_dpu9_ubwc_diag[6] = gDpu9.ubwcErrors.totalEvents;
    native_dpu9_ubwc_diag[7] = gDpu9.ubwcErrors.lastMask;
    native_dpu9_ubwc_diag[8] = __atomic_load_n(&gUbwcEntryCount, __ATOMIC_RELAXED);
    native_dpu9_ubwc_diag[9] = gDpu9.ubwc.highestBankBit;
}

bool native_dpu_ubwc_ready(void) {
    return __atomic_load_n(&gDpu9.ubwcReady, __ATOMIC_ACQUIRE);
}

bool native_adreno_dpu_ubwc_ready(void) {
    return native_dpu_ubwc_ready();
}

uint32_t native_dpu_ubwc_hbb(void) {
    return __atomic_load_n(&gDpu9.ubwcReady, __ATOMIC_ACQUIRE)
        ? gDpu9.ubwc.highestBankBit
        : sm8550_dpu9::kUbwcDefaultHbb;
}

void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical) {
    if (slot < kScanoutMaxSlots) __atomic_store_n(&gScanoutSlotPa[slot], physical, __ATOMIC_RELEASE);
}

bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa) {
    if (!first_pa) return false;
    for (unsigned i = 0; i < kScanoutMaxSlots; ++i) {
        if (__atomic_load_n(&gScanoutSlotPa[i], __ATOMIC_ACQUIRE) == first_pa) return true;
    }
    return false;
}

bool native_adreno_note_ubwc_surface(uint64_t first_pa, uint32_t bytes,
                                     uint32_t m0, uint32_t m1, uint32_t m2) {
    const bool ok = ubwcStoreEntry(first_pa, nullptr, bytes, m0, m1, m2);
    syncUbwcDiag();
    return ok;
}

#if defined(SHENG_TURNIP_GPU) && !defined(SHENG_DPU9_HOST_TEST)
uint32_t turnipSurfPixelFormat(const OSObject *) __asm("__ZNK9IOSurface14getPixelFormatEv");
uint32_t turnipSurfPlaneCount(const OSObject *) __asm("__ZNK9IOSurface13getPlaneCountEv");
uint64_t turnipSurfPlaneOffset(const OSObject *, uint32_t) __asm("__ZNK9IOSurface14getPlaneOffsetEj");
uint64_t turnipSurfPlaneWidth(const OSObject *, uint32_t) __asm("__ZNK9IOSurface13getPlaneWidthEj");
uint64_t turnipSurfPlaneHeight(const OSObject *, uint32_t) __asm("__ZNK9IOSurface14getPlaneHeightEj");
uint64_t turnipSurfPlaneBytesPerElement(const OSObject *, uint32_t) __asm("__ZNK9IOSurface23getPlaneBytesPerElementEj");
uint32_t turnipSurfPlaneElementWidth(const OSObject *, uint32_t) __asm("__ZNK9IOSurface20getPlaneElementWidthEj");
uint32_t turnipSurfPlaneElementHeight(const OSObject *, uint32_t) __asm("__ZNK9IOSurface21getPlaneElementHeightEj");
uint32_t turnipSurfCompressionTypeOfPlane(const OSObject *, uint32_t) __asm("__ZNK9IOSurface25getCompressionTypeOfPlaneEj");
uint64_t turnipSurfAllocSize(const OSObject *) __asm("__ZNK9IOSurface12getAllocSizeEv");
static constexpr uint64_t turnipUbwcAlign(uint64_t v, uint64_t a) { return (v + a - 1u) / a * a; }
static bool gTurnipBootWanted = false;

bool sheng_dpu9_turnip_ubwc_enabled(void) {
    return gTurnipBootWanted && native_dpu_ubwc_ready() &&
           __atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE) >= 2;
}

// Match TurnipMetal/SurfacePixels.h bit-for-bit for single-plane '&BGA' compressed IOSurfaces.
// Returns true and registers in gUbwcEntries[] (compDesc=nullptr) when the surface carries
// in-place UBWC 4.0 pixels; out_base_off receives the 4 KiB-aligned plane 0 offset.
bool sheng_dpu9_probe_turnip_ubwc_surface(OSObject *surface, uint64_t anchor_pa,
                                          uint64_t mem_bytes, uint64_t *out_base_off) {
    if (out_base_off) *out_base_off = 0u;
    if (!surface || !anchor_pa || (anchor_pa & 4095u) || !sheng_dpu9_turnip_ubwc_enabled()) return false;
    if (turnipSurfPixelFormat(surface) != 0x26424741u) return false; // '&BGA'
    if (turnipSurfPlaneCount(surface) != 1u) return false;
    if (turnipSurfCompressionTypeOfPlane(surface, 0u) == 0u) return false;
    const uint64_t planeOff = turnipSurfPlaneOffset(surface, 0u);
    const uint64_t width = turnipSurfPlaneWidth(surface, 0u);
    const uint64_t height = turnipSurfPlaneHeight(surface, 0u);
    const uint64_t bpe = turnipSurfPlaneBytesPerElement(surface, 0u);
    const uint32_t ew = turnipSurfPlaneElementWidth(surface, 0u);
    const uint32_t eh = turnipSurfPlaneElementHeight(surface, 0u);
    const uint64_t elemPixels = uint64_t(ew) * uint64_t(eh);
    const uint64_t pixels = elemPixels ? elemPixels : 1u;
    const uint64_t bpp = (bpe % pixels) ? 0u : (bpe / pixels);
    const uint64_t allocSize = turnipSurfAllocSize(surface);
    if (bpp != 4u || width < 64u || height == 0u || (planeOff & 4095u) != 0u) return false;
    const uint64_t flagsRow = turnipUbwcAlign(turnipUbwcAlign(width, 16u) / 16u, 64u);
    const uint64_t flags = turnipUbwcAlign(flagsRow * turnipUbwcAlign(turnipUbwcAlign(height, 4u) / 4u, 16u), 4096u);
    const uint64_t row = turnipUbwcAlign(width * 4u, 256u);
    const uint64_t tiles = turnipUbwcAlign(row * turnipUbwcAlign(height, 16u), 4096u);
    const uint64_t total = flags + tiles;
    if (total == 0u || total > 0xffffffffu || flags > 0xffffffffu || row > 0xffffu || flagsRow > 0xffffu) return false;
    if (planeOff + total > allocSize || planeOff + total > mem_bytes) return false;
    if (!native_adreno_note_ubwc_surface(anchor_pa, uint32_t(total), uint32_t(flags), uint32_t(row), uint32_t(flagsRow)))
        return false;
    if (out_base_off) *out_base_off = planeOff;
    return true;
}
#endif

bool native_adreno_note_ubwc_companion(uint64_t anchor_pa, void *companion_desc,
                                       uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) {
    const bool ok = companion_desc && ubwcStoreEntry(anchor_pa, companion_desc, bytes, m0, m1, m2);
    syncUbwcDiag();
    return ok;
}

bool native_adreno_ubwc_companion_state_ready(void) {
    return true;
}

bool native_adreno_note_ubwc_companion_pending_owned(uint64_t owner_id, uint64_t anchor_pa,
                                                     void *companion_desc, uint32_t bytes,
                                                     uint32_t m0, uint32_t m1, uint32_t m2,
                                                     uint64_t gen) {
    if (!owner_id || !anchor_pa || (anchor_pa & 4095u) || !companion_desc || gen == 0u ||
        !sm8550_dpu9::ubwcCovers(bytes, m0, m1, m2, m1 / 4u, 1u))
        return false;
    uint64_t compPa = 0u;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    if (!ubwcRetainAndQueryCompPa(companion_desc, &compPa)) return false;
    bool ok = false;
    bool addedComp = false;
    void *oldComp = nullptr;
    ubwcLock();
    int emptyIdx = -1;
    int anchorIdx = -1;
    bool conflict = false;
    for (unsigned i = 0; i < kUbwcMaxEntries; ++i) {
        auto &e = gUbwcEntries[i];
        if (!e.physical) {
            if (emptyIdx < 0) emptyIdx = int(i);
            continue;
        }
        if (e.ownerId == owner_id && e.compGen == gen && e.compDesc != companion_desc) {
            conflict = true;
            break;
        }
        if (e.physical == anchor_pa) {
            anchorIdx = int(i);
        } else if (e.compDesc == companion_desc || (compPa && e.compPa == compPa)) {
            conflict = true;
            break;
        }
    }
    if (!conflict) {
        if (anchorIdx >= 0) {
            auto &e = gUbwcEntries[anchorIdx];
            if (e.ownerId == owner_id && e.compDesc != nullptr) {
                const bool layoutParity = (e.compPa == compPa && e.totalBytes == bytes &&
                                           e.pixelOffset == m0 && e.pixelPitch == m1 &&
                                           e.flagPitch == m2);
                if (e.compDesc == companion_desc && e.compGen == gen) {
                    // Idempotent re-registration requires exact layout metadata and physical address parity.
                    if (layoutParity) ok = true;
                } else if (gen > e.compGen) {
                    // Reject same-descriptor layout-changing replacements so identity-only cache consumers
                    // can never silently reuse obsolete UBWC layout metadata for the same descriptor.
                    if (e.compDesc != companion_desc || layoutParity) {
                        oldComp = e.compDesc;
                        e = {anchor_pa, companion_desc, bytes, m0, m1, m2, 1u, gen, owner_id, false, compPa};
                        addedComp = true;
                        ok = true;
                    }
                }
            }
        } else if (emptyIdx >= 0) {
            auto &e = gUbwcEntries[emptyIdx];
            e = {anchor_pa, companion_desc, bytes, m0, m1, m2, 1u, gen, owner_id, false, compPa};
            ++gUbwcEntryCount;
            addedComp = true;
            ok = true;
        }
    }
    ubwcUnlock();
    if (oldComp) ubwcReleaseComp(oldComp);
    if (!addedComp) ubwcReleaseComp(companion_desc);
    syncUbwcDiag();
    return ok;
}

bool native_adreno_commit_ubwc_companion_owned(uint64_t owner_id, uint64_t anchor_pa,
                                               void *companion_desc, uint64_t gen) {
    if (!owner_id || !anchor_pa || !companion_desc || gen == 0u) return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool ok = false;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.ownerId == owner_id && e.physical == anchor_pa &&
            e.compDesc == companion_desc && e.compGen == gen) {
            e.ready = true;
            ok = true;
            break;
        }
    }
    ubwcUnlock();
    if (ok) syncUbwcDiag();
    return ok;
}

bool native_adreno_invalidate_ubwc_companion_owned(uint64_t owner_id, uint64_t anchor_pa,
                                                   void *companion_desc, uint64_t gen) {
    if (!owner_id || !anchor_pa || !companion_desc || gen == 0u) return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    void *oldComp = nullptr;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.ownerId == owner_id && e.physical == anchor_pa &&
            e.compDesc == companion_desc && e.compGen == gen) {
            oldComp = e.compDesc;
            e = {};
            if (gUbwcEntryCount) --gUbwcEntryCount;
            break;
        }
    }
    ubwcUnlock();
    if (oldComp) ubwcReleaseComp(oldComp);
    if (oldComp) syncUbwcDiag();
    return oldComp != nullptr;
}

bool native_adreno_ubwc_companion_ready(uint64_t anchor_pa, uint64_t comp_pa,
                                        uint32_t bytes, uint32_t m0,
                                        uint32_t m1, uint32_t m2) {
    if (!anchor_pa || !comp_pa) return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool ok = false;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa && e.ready && e.compDesc != nullptr &&
            e.compPa == comp_pa && e.totalBytes == bytes &&
            e.pixelOffset == m0 && e.pixelPitch == m1 && e.flagPitch == m2) {
            ok = true;
            break;
        }
    }
    ubwcUnlock();
    return ok;
}

void native_adreno_clear_ubwc_surface(uint64_t first_pa) {
    if (!first_pa) return;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return;
#endif
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.physical == first_pa && !e.compDesc && e.users) {
            if (!--e.users) { e = {}; if (gUbwcEntryCount) --gUbwcEntryCount; }
            break;
        }
    }
    ubwcUnlock();
    syncUbwcDiag();
}

void native_adreno_clear_ubwc_by_companion(void *companion_desc) {
    if (!companion_desc) return;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return;
#endif
    bool found = false;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.compDesc == companion_desc) {
            e = {};
            if (gUbwcEntryCount) --gUbwcEntryCount;
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (found) ubwcReleaseComp(companion_desc);
    syncUbwcDiag();
}

void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa) {
    if (!anchor_pa) return;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return;
#endif
    void *comp = nullptr;
    bool changed = false;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa) {
            // Restrict legacy anchor-wide clear strictly to unowned companion entries (ownerId == 0).
            if (e.ownerId == 0u && e.compDesc) {
                comp = e.compDesc;
                e = {};
                if (gUbwcEntryCount) --gUbwcEntryCount;
                changed = true;
            }
            break;
        }
    }
    ubwcUnlock();
    if (comp) ubwcReleaseComp(comp);
    if (changed) syncUbwcDiag();
}

#ifndef SHENG_DPU9_HOST_TEST
bool native_dpu_retain_ubwc_companion(uint64_t anchor_pa, IOMemoryDescriptor **out_comp,
                                      uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
                                      uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch) {
    if (!out_comp) return false;
    *out_comp = nullptr;
#else
bool native_dpu_retain_ubwc_companion(uint64_t anchor_pa, void **out_comp,
                                      uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
                                      uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch) {
    if (!out_comp) return false;
    *out_comp = nullptr;
#endif
    if (!anchor_pa) return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool found = false;
    void *comp = nullptr;
    uint32_t total = 0u, off = 0u, pitch = 0u, flag = 0u;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa && e.ready) {
            comp = e.compDesc;
            total = e.totalBytes;
            off = e.pixelOffset;
            pitch = e.pixelPitch;
            flag = e.flagPitch;
            if (comp) ubwcRetainComp(comp);
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (!found) return false;
    if (comp && !ubwcPrepareComp(comp)) {
        ubwcReleaseComp(comp);
        return false;
    }
#ifndef SHENG_DPU9_HOST_TEST
    *out_comp = static_cast<IOMemoryDescriptor *>(comp);
#else
    *out_comp = comp;
#endif
    if (out_total_bytes) *out_total_bytes = total;
    if (out_pixel_offset) *out_pixel_offset = off;
    if (out_pixel_pitch) *out_pixel_pitch = pitch;
    if (out_flag_pitch) *out_flag_pitch = flag;
    syncUbwcDiag();
    return true;
}

bool native_dpu_query_ubwc_surface(uint64_t anchor_pa, uint32_t *out_total_bytes,
                                   uint32_t *out_pixel_offset, uint32_t *out_pixel_pitch,
                                   uint32_t *out_flag_pitch) {
    if (!anchor_pa) return false;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool found = false;
    uint32_t total = 0u, off = 0u, pitch = 0u, flag = 0u;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa && e.ready) {
            total = e.totalBytes;
            off = e.pixelOffset;
            pitch = e.pixelPitch;
            flag = e.flagPitch;
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (!found) return false;
    if (out_total_bytes) *out_total_bytes = total;
    if (out_pixel_offset) *out_pixel_offset = off;
    if (out_pixel_pitch) *out_pixel_pitch = pitch;
    if (out_flag_pitch) *out_flag_pitch = flag;
    return true;
}

#ifndef SHENG_DPU9_HOST_TEST
bool native_dpu_ubwc_companion_matches(uint64_t anchor_pa, const IOMemoryDescriptor *comp_desc, bool cur_active) {
#else
bool native_dpu_ubwc_companion_matches(uint64_t anchor_pa, const void *comp_desc, bool cur_active) {
#endif
    if (!anchor_pa) return !cur_active;
#ifndef SHENG_DPU9_HOST_TEST
    if (!gUbwcLock) return !cur_active;
#endif
    bool found = false;
    const void *cur = nullptr;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa && e.ready) {
            found = true;
            cur = e.compDesc;
            break;
        }
    }
    ubwcUnlock();
    return (found == cur_active) && (!found || cur == comp_desc);
}

void sheng_dpu9_backend_probe(void) {
#ifndef SHENG_DPU9_HOST_TEST
    unsigned enabled = 1u;
    if (PE_parse_boot_argn("dpu9", &enabled, sizeof(enabled)) && enabled == 0u) return;
    unsigned scanout = 0u;
    if (!PE_parse_boot_argn("dpu-scanout", &scanout, sizeof(scanout)) || scanout < 2u) return;
    if (!gUbwcLock) gUbwcLock = IOLockAlloc();
    dpu9InitPccLock();
    avrInit();
    modeInitLock();
    unsigned ubwcMode = 0u;
    if (PE_parse_boot_argn("dpu-ubwc", &ubwcMode, sizeof(ubwcMode)) && ubwcMode <= 2u) {
        __atomic_store_n(&native_dpu9_ubwc_mode, int32_t(ubwcMode), __ATOMIC_RELEASE);
    }
    if (!native_dpu_register_backend) {
        native_dpu9_stats[0] = -1;
        return;
    }
    const NativeDpuBackendOps *ops = &gShengDpu9Ops;
#if defined(SHENG_TURNIP_GPU) && !defined(SHENG_DPU9_HOST_TEST)
    unsigned turnip = 0u;
    if (PE_parse_boot_argn("gpu-turnip", &turnip, sizeof(turnip)) && turnip == 1u) {
        gTurnipBootWanted = true;
        ops = &gShengDpu9TurnipOps;
    }
#endif
    const int rc = native_dpu_register_backend(ops);
    native_dpu9_stats[0] = (rc == 0) ? 1 : -2;
#endif
}

const NativeDpuBackendOps *sheng_dpu9_backend_ops(void) {
    return &gShengDpu9Ops;
}
}

namespace {
struct PccState {
    int32_t mode = 1; // 0=bypass, 1=macOS Night Shift/True Tone, 2=warm 3500K diag test
    sm8550_dpu9::Matrix macMatrix = sm8550_dpu9::kUnityMatrix;
    uint32_t correctionQ16 = 65536u;
    bool active = false;
    int32_t setMatrixCalls = 0;
    int32_t appliedCount = 0;
    int32_t corrCalls = 0;
};

PccState gPcc;
#ifndef SHENG_DPU9_HOST_TEST
IOLock *gPccLock = nullptr;
void pccLock() { if (gPccLock) IOLockLock(gPccLock); }
void pccUnlock() { if (gPccLock) IOLockUnlock(gPccLock); }
#else
void pccLock() {}
void pccUnlock() {}
#endif

int32_t q32ToMilli(int64_t q) {
    const __int128 num = static_cast<__int128>(q) * 1000 + (q >= 0 ? (sm8550_dpu9::kQ32One / 2) : -(sm8550_dpu9::kQ32One / 2));
    return static_cast<int32_t>(num / sm8550_dpu9::kQ32One);
}

int64_t scaleQ32ByQ16(int64_t q, uint32_t gainQ16) {
    const __int128 prod = static_cast<__int128>(q) * static_cast<__int128>(gainQ16);
    const __int128 rounded = (prod + (prod >= 0 ? 32768 : -32768)) / 65536;
    const int64_t lo = -4LL * sm8550_dpu9::kQ32One;
    const int64_t hi = 4LL * sm8550_dpu9::kQ32One - (1LL << 17);
    if (rounded < lo) return lo;
    if (rounded > hi) return hi;
    return static_cast<int64_t>(rounded);
}
} // namespace

extern "C" {
// [0] mode, [1] active, [2] set_matrix calls, [3] applied count,
// [4] correction calls, [5] last correction Q16, [6] eff R[0] milli, [7] eff B[8] milli
volatile int32_t native_dpu9_pcc_diag[8];
}

namespace {
void applyPccLocked(Dpu9State &st) {
    native_dpu9_pcc_diag[0] = gPcc.mode;
    native_dpu9_pcc_diag[2] = gPcc.setMatrixCalls;
    native_dpu9_pcc_diag[4] = gPcc.corrCalls;
    native_dpu9_pcc_diag[5] = static_cast<int32_t>(gPcc.correctionQ16);
    if (!st.started || st.blanked || !st.io.wrMdp) return;

    sm8550_dpu9::AffineMatrix eff = sm8550_dpu9::kUnityAffine;
    if (gPcc.mode == 2) {
        eff.m.q[0] = sm8550_dpu9::kQ32One;
        eff.m.q[4] = (sm8550_dpu9::kQ32One * 820) / 1000;
        eff.m.q[8] = (sm8550_dpu9::kQ32One * 560) / 1000;
    } else if (gPcc.mode == 1) {
        for (unsigned k = 0; k < 9u; ++k) {
            eff.m.q[k] = scaleQ32ByQ16(gPcc.macMatrix.q[k], gPcc.correctionQ16);
        }
    }

    sm8550_dpu9::PccRegs regs{};
    if (!sm8550_dpu9::encodePccRegs(eff, regs)) return;

    const uint32_t ctl0 = sm8550_dpu9::ctlBase(0u);
    const unsigned dsppCount = (st.topo.mixers < 2u ? st.topo.mixers : 2u);
    for (unsigned d = 0; d < dsppCount; ++d) {
        const uint32_t pcc = kShengDsppBase + d * kShengDsppStride + kShengDsppPccOffset;
        if (regs.opMode == 0u) {
            st.io.wrMdp(st.io.cookie, pcc + 0x00u, 0u);
        } else {
            for (unsigned i = 0; i < 33u; ++i) {
                st.io.wrMdp(st.io.cookie, pcc + 0x04u + i * 4u, regs.words[i]);
            }
            st.io.wrMdp(st.io.cookie, pcc + 0x00u, 1u);
        }
        st.io.wrMdp(st.io.cookie, ctl0 + kCtlDsppFlushBase + d * 4u, kCtlDsppPccFlushBit);
    }
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush, kCtlFlushDspp);
    st.io.barrier(st.io.cookie);

    gPcc.active = (regs.opMode != 0u);
    ++gPcc.appliedCount;
    native_dpu9_pcc_diag[1] = gPcc.active ? 1 : 0;
    native_dpu9_pcc_diag[3] = gPcc.appliedCount;
    native_dpu9_pcc_diag[6] = q32ToMilli(eff.m.q[0]);
    native_dpu9_pcc_diag[7] = q32ToMilli(eff.m.q[8]);
}

#ifndef SHENG_DPU9_HOST_TEST
void dpu9InitPccLock() {
    if (!gPccLock) gPccLock = IOLockAlloc();
    unsigned pccArg = 1u;
    if (PE_parse_boot_argn("dpu-pcc", &pccArg, sizeof(pccArg)) && pccArg <= 2u) {
        pccLock();
        gPcc.mode = static_cast<int32_t>(pccArg);
        native_dpu9_pcc_diag[0] = gPcc.mode;
        pccUnlock();
    }
}
#endif

void dpu9ReplayPcc(Dpu9State &st) {
    pccLock();
    applyPccLocked(st);
    pccUnlock();
}
} // namespace

extern "C" {

int native_dpu9_set_matrix(uint32_t location, const uint64_t *raw9) {
    pccLock();
    ++gPcc.setMatrixCalls;
    native_dpu9_pcc_diag[2] = gPcc.setMatrixCalls;
    if (location != 9u) {
        pccUnlock();
        return 0;
    }
    if (!raw9) {
        gPcc.macMatrix = sm8550_dpu9::kUnityMatrix;
        gPcc.correctionQ16 = 65536u;
        applyPccLocked(gDpu9);
        pccUnlock();
        return 0;
    }
    bool allZero = true;
    bool isId = true;
    sm8550_dpu9::Matrix mat{};
    for (unsigned k = 0; k < 9u; ++k) {
        const uint64_t w = raw9[k];
        if (w != 0u) allZero = false;
        if (w != ((k % 4u == 0u) ? (1ull << 32) : 0ull)) isId = false;
        mat.q[k] = static_cast<int64_t>(w);
    }
    // Blanking blackout guard: corebrightnessd emits all-zero matrices around display blank.
    if (allZero) {
        pccUnlock();
        return 0;
    }
    if (!sm8550_dpu9::validMatrix(mat)) {
        pccUnlock();
        return -1;
    }
    if (isId) {
        gPcc.macMatrix = sm8550_dpu9::kUnityMatrix;
        gPcc.correctionQ16 = 65536u;
    } else {
        gPcc.macMatrix = mat;
    }
    applyPccLocked(gDpu9);
    pccUnlock();
    return 0;
}

int native_dpu9_set_brightness_correction(uint32_t gainQ16) {
    pccLock();
    ++gPcc.corrCalls;
    native_dpu9_pcc_diag[4] = gPcc.corrCalls;
    if (gainQ16 == 0u || gainQ16 > 4u * 65536u) {
        pccUnlock();
        return 0;
    }
    gPcc.correctionQ16 = gainQ16;
    applyPccLocked(gDpu9);
    pccUnlock();
    return 0;
}

int32_t native_dpu9_pcc_get_mode(void) {
    pccLock();
    const int32_t m = gPcc.mode;
    pccUnlock();
    return m;
}

int native_dpu9_pcc_set_mode(int32_t mode) {
    if (mode < 0 || mode > 2) return -1;
    pccLock();
    gPcc.mode = mode;
    applyPccLocked(gDpu9);
    pccUnlock();
    return 0;
}
}

namespace {
struct AvrState {
    volatile int32_t mode = 0; // 0=off, 1=auto 120<->60 after 150 ms idle, 2=force-60 diag
    bool prepared = false;
    bool blocked = false;
    bool vidCfgSaved = false;
    uint32_t savedVidCfg0[2] = {};
    uint32_t bootVp = 0u;
    uint32_t avrVtotal = 0u;
    int32_t lastErr = 0;
    volatile uint32_t stretched = 0u;
    volatile uint32_t leaving = 0u;
    volatile uint32_t irqAllowed = 0u;
    volatile uint32_t timerArmed = 0u;
    volatile uint64_t lastPresentAbs = 0u;
    volatile uint32_t stretchCount = 0u;
    volatile uint32_t unstretchCount = 0u;
    volatile uint32_t irqUnstretchCount = 0u;
    uint32_t fallbackUnstretchCount = 0u;
    uint64_t idleAbs = 0u;
#ifndef SHENG_DPU9_HOST_TEST
    IOLock *lock = nullptr;
    thread_call_t idleCall = nullptr;
#endif
};

AvrState gAvr;
} // namespace

extern "C" {
// [0] mode, [1] prepared, [2] stretched, [3] leaving, [4] blocked,
// [5] stretchCount, [6] unstretchCount, [7] irqUnstretchCount, [8] fallbackUnstretchCount,
// [9] bootVp, [10] avrVtotal, [11] lastErr
volatile int32_t native_dpu9_avr_diag[12];
}

namespace {
#ifndef SHENG_DPU9_HOST_TEST
void avrLock() { if (gAvr.lock) IOLockLock(gAvr.lock); }
void avrUnlock() { if (gAvr.lock) IOLockUnlock(gAvr.lock); }
void avrDelayMs(unsigned ms) { IOSleep(ms); }
bool avrMmioReady() { return sheng_display_standby_mmio_ready(); }
bool avrKickVblank() { return sheng_dpu_vblank_avr_kick(); }
uint64_t avrNowAbs() { return mach_absolute_time(); }
void avrScheduleAt(uint64_t deadline) {
    if (gAvr.idleCall) (void)thread_call_enter_delayed(gAvr.idleCall, deadline);
}
void avrCancelTimer() {
    if (gAvr.idleCall) (void)thread_call_cancel(gAvr.idleCall);
}
#else
void avrLock() {}
void avrUnlock() {}
bool avrMmioReady() { return true; }
bool avrKickVblank() { return true; }
uint64_t avrNowAbs() { return gDpu9.io.nowAbs ? gDpu9.io.nowAbs(gDpu9.io.cookie) : 0u; }
void avrScheduleAt(uint64_t) {}
void avrCancelTimer() {}
#endif

void avrSyncDiagLocked() {
    native_dpu9_avr_diag[0] = __atomic_load_n(&gAvr.mode, __ATOMIC_RELAXED);
    native_dpu9_avr_diag[1] = gAvr.prepared ? 1 : 0;
    native_dpu9_avr_diag[2] = static_cast<int32_t>(__atomic_load_n(&gAvr.stretched, __ATOMIC_RELAXED));
    native_dpu9_avr_diag[3] = static_cast<int32_t>(__atomic_load_n(&gAvr.leaving, __ATOMIC_RELAXED));
    native_dpu9_avr_diag[4] = gAvr.blocked ? 1 : 0;
    native_dpu9_avr_diag[5] = static_cast<int32_t>(__atomic_load_n(&gAvr.stretchCount, __ATOMIC_RELAXED));
    native_dpu9_avr_diag[6] = static_cast<int32_t>(__atomic_load_n(&gAvr.unstretchCount, __ATOMIC_RELAXED));
    native_dpu9_avr_diag[7] = static_cast<int32_t>(__atomic_load_n(&gAvr.irqUnstretchCount, __ATOMIC_RELAXED));
    native_dpu9_avr_diag[8] = static_cast<int32_t>(gAvr.fallbackUnstretchCount);
    native_dpu9_avr_diag[9] = static_cast<int32_t>(gAvr.bootVp);
    native_dpu9_avr_diag[10] = static_cast<int32_t>(gAvr.avrVtotal);
    native_dpu9_avr_diag[11] = gAvr.lastErr;
}

void avrRestoreVidCfgLocked(Dpu9State &st) {
    if (!gAvr.vidCfgSaved || !st.io.wrDsi || !avrMmioReady()) return;
    for (unsigned d = 0; d < 2u; ++d) {
        st.io.wrDsi(st.io.cookie, d, kDsiVidCfg0Raw, gAvr.savedVidCfg0[d]);
    }
    st.io.barrier(st.io.cookie);
}

bool prepareAvrLocked(Dpu9State &st) {
    if (!st.started || st.blanked || gAvr.blocked || !avrMmioReady() ||
        !st.io.rdMdp || !st.io.wrMdp || !st.io.rdDsi || !st.io.wrDsi) {
        gAvr.lastErr = -1;
        avrSyncDiagLocked();
        return false;
    }
    const uint32_t vp1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfVsyncPeriodF0);
    const uint32_t vp2 = st.io.rdMdp(st.io.cookie, kShengIntf2Base + kIntfVsyncPeriodF0);
    if (vp1 < kAvrMinVp || vp1 > kAvrMaxVp || vp1 != vp2) {
        gAvr.bootVp = vp1;
        gAvr.lastErr = -2;
        avrSyncDiagLocked();
        return false;
    }
    const uint32_t avrVt = vp1 * 2u;
    if (!gAvr.vidCfgSaved) {
        gAvr.savedVidCfg0[0] = st.io.rdDsi(st.io.cookie, 0u, kDsiVidCfg0Raw);
        gAvr.savedVidCfg0[1] = st.io.rdDsi(st.io.cookie, 1u, kDsiVidCfg0Raw);
        gAvr.vidCfgSaved = true;
    }
    for (unsigned d = 0; d < 2u; ++d) {
        const uint32_t cur = st.io.rdDsi(st.io.cookie, d, kDsiVidCfg0Raw);
        st.io.wrDsi(st.io.cookie, d, kDsiVidCfg0Raw, cur | kDsiVidCfg0Avr);
    }
    st.io.wrMdp(st.io.cookie, kShengIntf1Base + kIntfAvrMode, 0u);
    st.io.wrMdp(st.io.cookie, kShengIntf1Base + kIntfAvrVtotal, avrVt);
    st.io.wrMdp(st.io.cookie, kShengIntf2Base + kIntfAvrMode, 0u);
    st.io.wrMdp(st.io.cookie, kShengIntf2Base + kIntfAvrVtotal, avrVt);
    const uint32_t ctl0 = sm8550_dpu9::ctlBase(0u);
    st.io.wrMdp(st.io.cookie, ctl0 + kCtlIntfFlush, kCtlIntfFlushDsi);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush, kCtlFlushIntf);
    st.io.barrier(st.io.cookie);

    bool latched = false;
#ifndef SHENG_DPU9_HOST_TEST
    for (unsigned ms = 0; ms < 40u; ++ms) {
        if ((st.io.rdMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush) & kCtlFlushIntf) == 0u) {
            latched = true;
            break;
        }
        avrDelayMs(1u);
    }
#else
    latched = ((st.io.rdMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush) & kCtlFlushIntf) == 0u);
#endif
    if (!latched) {
        avrRestoreVidCfgLocked(st);
        gAvr.prepared = false;
        gAvr.lastErr = -3;
        avrSyncDiagLocked();
        return false;
    }
    gAvr.prepared = true;
    gAvr.bootVp = vp1;
    gAvr.avrVtotal = avrVt;
    gAvr.lastErr = 0;
    __atomic_store_n(&gAvr.irqAllowed, 1u, __ATOMIC_RELEASE);
    avrSyncDiagLocked();
    return true;
}

void avrUnstretchSyncLocked(Dpu9State &st) {
    if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) == 0u) return;
    __atomic_store_n(&gAvr.leaving, 1u, __ATOMIC_RELEASE);
    if (avrKickVblank()) {
#ifndef SHENG_DPU9_HOST_TEST
        for (unsigned ms = 0; ms < 25u; ++ms) {
            if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) == 0u) {
                avrSyncDiagLocked();
                return;
            }
            avrDelayMs(1u);
        }
#else
        if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) == 0u) {
            avrSyncDiagLocked();
            return;
        }
#endif
    }
    __atomic_store_n(&gAvr.irqAllowed, 0u, __ATOMIC_RELEASE);
    if (st.io.rdMdp && st.io.wrMdp && avrMmioReady()) {
#ifndef SHENG_DPU9_HOST_TEST
        for (unsigned ms = 0; ms < 18u; ++ms) {
            const uint32_t ln = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfLineCount);
            if (ln >= 16u && ln <= 2032u) break;
            avrDelayMs(1u);
        }
#endif
        st.io.wrMdp(st.io.cookie, kShengIntf1Base + kIntfAvrControl, 0u);
        st.io.wrMdp(st.io.cookie, kShengIntf2Base + kIntfAvrControl, 0u);
        st.io.barrier(st.io.cookie);
    }
    __atomic_store_n(&gAvr.stretched, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAvr.leaving, 0u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gAvr.unstretchCount, 1u, __ATOMIC_RELAXED);
    ++gAvr.fallbackUnstretchCount;
    avrSyncDiagLocked();
}

void avrStretchLocked(Dpu9State &st) {
    if (!gAvr.prepared || !avrMmioReady() || !st.io.wrMdp) return;
    if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) != 0u) return;
    __atomic_store_n(&gAvr.leaving, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAvr.irqAllowed, 1u, __ATOMIC_RELEASE);
    st.io.wrMdp(st.io.cookie, kShengIntf1Base + kIntfAvrControl, 1u);
    st.io.wrMdp(st.io.cookie, kShengIntf2Base + kIntfAvrControl, 1u);
    st.io.barrier(st.io.cookie);
    __atomic_store_n(&gAvr.stretched, 1u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gAvr.stretchCount, 1u, __ATOMIC_RELAXED);
    avrSyncDiagLocked();
}

#ifndef SHENG_DPU9_HOST_TEST
void avrIdleCallback(thread_call_param_t, thread_call_param_t)
#else
void avrIdleCallback(void *, void *)
#endif
{
    avrLock();
    const int32_t mode = __atomic_load_n(&gAvr.mode, __ATOMIC_ACQUIRE);
    if (mode == 0 || gAvr.blocked || !gDpu9.started || gDpu9.blanked || !avrMmioReady()) {
        __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
        avrSyncDiagLocked();
        avrUnlock();
        return;
    }
    if (mode == 1) {
        if (__atomic_load_n(&gAvr.leaving, __ATOMIC_ACQUIRE) != 0u) {
            avrUnstretchSyncLocked(gDpu9);
        }
        const uint64_t now = avrNowAbs();
        const uint64_t last = __atomic_load_n(&gAvr.lastPresentAbs, __ATOMIC_ACQUIRE);
        if (gAvr.idleAbs != 0u && now >= last && (now - last) < gAvr.idleAbs) {
            avrScheduleAt(last + gAvr.idleAbs);
            avrUnlock();
            return;
        }
    }
    if (!gAvr.prepared) (void)prepareAvrLocked(gDpu9);
    if (gAvr.prepared) avrStretchLocked(gDpu9);
    __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
    avrSyncDiagLocked();
    avrUnlock();
}

void avrOnPresent(Dpu9State &, uint64_t nowAbs) {
    __atomic_store_n(&gAvr.lastPresentAbs, nowAbs, __ATOMIC_RELEASE);
    if (__atomic_load_n(&gAvr.mode, __ATOMIC_ACQUIRE) != 1) return;
    if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) != 0u) {
        native_dpu9_avr_diag[3] = 1;
        if (__atomic_exchange_n(&gAvr.leaving, 1u, __ATOMIC_ACQ_REL) == 0u) {
            if (!avrKickVblank()) {
                avrScheduleAt(nowAbs);
                __atomic_store_n(&gAvr.timerArmed, 1u, __ATOMIC_RELEASE);
                return;
            }
        }
    }
    if (__atomic_exchange_n(&gAvr.timerArmed, 1u, __ATOMIC_ACQ_REL) == 0u) {
        avrScheduleAt(nowAbs + gAvr.idleAbs);
    }
}

void avrUnblock() {
    avrLock();
    gAvr.blocked = false;
    if (gDpu9.refreshHz == 120u && __atomic_load_n(&gAvr.mode, __ATOMIC_ACQUIRE) >= 1) {
        const uint64_t now = avrNowAbs();
        __atomic_store_n(&gAvr.lastPresentAbs, now, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&gAvr.timerArmed, 1u, __ATOMIC_ACQ_REL) == 0u) {
            avrScheduleAt(now + gAvr.idleAbs);
        }
    }
    avrSyncDiagLocked();
    avrUnlock();
}

#ifndef SHENG_DPU9_HOST_TEST
void avrInit() {
    if (!gAvr.lock) gAvr.lock = IOLockAlloc();
    if (!gAvr.idleCall) gAvr.idleCall = thread_call_allocate(avrIdleCallback, nullptr);
    nanoseconds_to_absolutetime(uint64_t(kAvrIdleMs) * NSEC_PER_MSEC, &gAvr.idleAbs);
    unsigned avrArg = 0u;
    if (PE_parse_boot_argn("dpu-avr", &avrArg, sizeof(avrArg)) && avrArg <= 2u) {
        __atomic_store_n(&gAvr.mode, static_cast<int32_t>(avrArg), __ATOMIC_RELEASE);
    }
    avrSyncDiagLocked();
}
#endif
} // namespace

extern "C" {
bool sheng_dpu9_avr_on_vsync(void) {
    if (__atomic_load_n(&gAvr.irqAllowed, __ATOMIC_ACQUIRE) == 0u) return false;
    if (__atomic_load_n(&gAvr.leaving, __ATOMIC_ACQUIRE) == 0u) return false;
    if (__atomic_exchange_n(&gAvr.leaving, 0u, __ATOMIC_ACQ_REL) == 0u) return false;
    if (__atomic_load_n(&gAvr.stretched, __ATOMIC_ACQUIRE) == 0u || !gDpu9.io.wrMdp) return false;
    gDpu9.io.wrMdp(gDpu9.io.cookie, kShengIntf1Base + kIntfAvrControl, 0u);
    gDpu9.io.wrMdp(gDpu9.io.cookie, kShengIntf2Base + kIntfAvrControl, 0u);
    gDpu9.io.barrier(gDpu9.io.cookie);
    __atomic_store_n(&gAvr.stretched, 0u, __ATOMIC_RELEASE);
    const uint32_t u = __atomic_fetch_add(&gAvr.unstretchCount, 1u, __ATOMIC_RELAXED) + 1u;
    const uint32_t qi = __atomic_fetch_add(&gAvr.irqUnstretchCount, 1u, __ATOMIC_RELAXED) + 1u;
    native_dpu9_avr_diag[2] = 0;
    native_dpu9_avr_diag[3] = 0;
    native_dpu9_avr_diag[6] = static_cast<int32_t>(u);
    native_dpu9_avr_diag[7] = static_cast<int32_t>(qi);
    return true;
}

void sheng_dpu9_avr_quiesce(void) {
    avrLock();
    gAvr.blocked = true;
    avrCancelTimer();
    __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
    avrUnstretchSyncLocked(gDpu9);
    __atomic_store_n(&gAvr.irqAllowed, 0u, __ATOMIC_RELEASE);
    gAvr.prepared = false;
    avrSyncDiagLocked();
    avrUnlock();
}

void sheng_dpu9_avr_unblock(void) {
    avrUnblock();
}

int32_t native_dpu9_avr_get_mode(void) {
    return __atomic_load_n(&gAvr.mode, __ATOMIC_ACQUIRE);
}

int native_dpu9_avr_set_mode(int32_t mode) {
    if (mode < 0 || mode > 2) return -1;
    avrLock();
    __atomic_store_n(&gAvr.mode, mode, __ATOMIC_RELEASE);
    if (mode == 0) {
        avrCancelTimer();
        __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
        avrUnstretchSyncLocked(gDpu9);
        __atomic_store_n(&gAvr.irqAllowed, 0u, __ATOMIC_RELEASE);
        avrRestoreVidCfgLocked(gDpu9);
        gAvr.prepared = false;
        gAvr.lastErr = 0;
    } else if (mode == 1) {
        avrCancelTimer();
        __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
        if (gDpu9.refreshHz == 120u) {
            if (!gAvr.prepared) (void)prepareAvrLocked(gDpu9);
            const uint64_t now = avrNowAbs();
            __atomic_store_n(&gAvr.lastPresentAbs, now, __ATOMIC_RELEASE);
            __atomic_store_n(&gAvr.timerArmed, 1u, __ATOMIC_RELEASE);
            avrScheduleAt(now + gAvr.idleAbs);
        }
    } else {
        avrCancelTimer();
        __atomic_store_n(&gAvr.timerArmed, 0u, __ATOMIC_RELEASE);
        if (gDpu9.refreshHz == 120u) {
            if (!gAvr.prepared) (void)prepareAvrLocked(gDpu9);
            if (gAvr.prepared) avrStretchLocked(gDpu9);
        }
    }
    avrSyncDiagLocked();
    avrUnlock();
    return 0;
}
}

// ---- Seamless SM8550 DPU 9.0 + Dual-DSI 6G Timing DB + NT36532E HS DCS mode switcher ----
namespace {
struct ModeBaseline {
    bool valid = false;
    uint32_t bootHtotal = 0u;
    uint32_t bootHpw = 0u;
    uint32_t bootVtotal = 0u;
    uint32_t bootVpw = 0u;
    uint32_t bootVstartLines = 0u;
    uint32_t bootVactiveLines = 0u;
    uint32_t bootDispHctl = 0u;
    uint32_t bootDataHctl = 0u;
    bool     bootProgFetchEn = false;
    uint32_t bootFetchLines = 0u;
    uint32_t bootProgFetch = 0u;
    uint32_t bootHsync = 0u;
    uint32_t bootVp = 0u;
    uint32_t bootDsiAh = 0u;
    uint32_t bootDsiAv = 0u;
    uint32_t bootDsiTotal = 0u;
    uint32_t bootDsiHs = 0u;
    uint32_t bootDsiVs = 0u;
};

struct ModeRegs {
    uint32_t htotal = 0u;
    uint32_t vtotal = 0u;
    uint32_t intfHsync = 0u;
    uint32_t intfVp = 0u;
    uint32_t intfVw = 0u;
    uint32_t intfVstart = 0u;
    uint32_t intfVend = 0u;
    uint32_t intfDispHctl = 0u;
    uint32_t intfDataHctl = 0u;
    uint32_t intfProgFetch = 0u;
    uint32_t dsiAh = 0u;
    uint32_t dsiAv = 0u;
    uint32_t dsiTotal = 0u;
    uint32_t dsiHs = 0u;
    uint32_t dsiVs = 0u;
    uint8_t  b2 = 0u;
    uint8_t  b3 = 0u;
};

struct ModeState {
    ModeBaseline base{};
    uint32_t switches = 0u;
    int32_t  lastErr = 0;
    uint32_t lastMs = 0u;
    uint32_t dcsOk = 0u;
    uint32_t dcsFail = 0u;
    uint32_t curHsync = 0u;
    uint32_t curVp = 0u;
#ifndef SHENG_DPU9_HOST_TEST
    IOLock *lock = nullptr;
#endif
};

ModeState gMode;
} // namespace

extern "C" {
// [0] hz, [1] switches, [2] lastErr, [3] lastMs, [4] dcsOk, [5] dcsFail,
// [6] bootHsync, [7] bootVp, [8] bootDispHctl, [9] bootDataHctl,
// [10] bootProgFetch, [11] bootDsiTotal, [12] curHsync, [13] curVp,
// [14] baseValid, [15] bootVtotal
volatile uint32_t native_dpu9_mode_diag[16];
}

namespace {
#ifndef SHENG_DPU9_HOST_TEST
void modeInitLock() { if (!gMode.lock) gMode.lock = IOLockAlloc(); }
void modeLock() { if (gMode.lock) IOLockLock(gMode.lock); }
void modeUnlock() { if (gMode.lock) IOLockUnlock(gMode.lock); }
void modeSleepMs(unsigned ms) { IOSleep(ms); }
void modeDelayUs(unsigned us) { IODelay(us); }
bool modeSendHsDma(const uint8_t *pkt, uint32_t bytes) { return sheng_display_send_hs_dma(pkt, bytes); }
uint32_t modeElapsedMs(uint64_t startAbs) {
    uint64_t ns = 0u;
    const uint64_t now = mach_absolute_time();
    if (now > startAbs) absolutetime_to_nanoseconds(now - startAbs, &ns);
    return static_cast<uint32_t>(ns / 1000000ull);
}
#else
void modeLock() {}
void modeUnlock() {}
void modeSleepMs(unsigned) {}
using HostHsDmaFn = bool (*)(const uint8_t *pkt, uint32_t bytes);
static HostHsDmaFn gHostHsDmaFn = nullptr;
bool modeSendHsDma(const uint8_t *pkt, uint32_t bytes) { return !gHostHsDmaFn || gHostHsDmaFn(pkt, bytes); }
uint32_t modeElapsedMs(uint64_t) { return 0u; }
#endif

void packDcs2LongLocal(uint8_t cmd, uint8_t val, bool lastPkt, uint8_t out[8]) {
    out[0] = 2u;
    out[1] = 0u;
    out[2] = kMipiDsiLongWrite;
    out[3] = static_cast<uint8_t>(kMsmDsiFlagLong | (lastPkt ? kMsmDsiFlagLast : 0u));
    out[4] = cmd;
    out[5] = val;
    out[6] = 0xffu;
    out[7] = 0xffu;
}

bool computeShengModeRegs(const ModeBaseline &base, uint32_t hz, ModeRegs &out) {
    if (!base.valid || !base.bootHtotal || !base.bootVtotal) return false;
    int32_t hfpL = 0;
    int32_t vfp = 0;
    uint8_t b2 = 0u, b3 = 0u;
    switch (hz) {
    case 144u: hfpL = 71;  vfp = 26;   b2 = 0x00u; b3 = 0x00u; break;
    case 120u: hfpL = 196; vfp = 26;   b2 = 0x91u; b3 = 0x40u; break;
    case 90u:  hfpL = 447; vfp = 26;   b2 = 0x00u; b3 = 0x80u; break;
    case 60u:  hfpL = 196; vfp = 2224; b2 = 0x91u; b3 = 0x40u; break;
    default: return false;
    }
    const int64_t newHtotSigned = int64_t(base.bootHtotal) + (int64_t(hfpL) - int64_t(kNt36532eBaseHfpLink));
    const int64_t newVtotSigned = int64_t(base.bootVtotal) + (int64_t(vfp) - int64_t(kNt36532eBaseVfp));
    if (newHtotSigned < 512 || newHtotSigned > 2048 || newVtotSigned < 2040 || newVtotSigned > 8192) return false;
    const uint32_t newHtot = static_cast<uint32_t>(newHtotSigned);
    const uint32_t newVtot = static_cast<uint32_t>(newVtotSigned);
    if (base.bootProgFetchEn && base.bootFetchLines >= newVtot) return false;

    out.htotal = newHtot;
    out.vtotal = newVtot;
    out.intfHsync = (newHtot << 16) | (base.bootHpw & 0xffffu);
    out.intfVp = newVtot * newHtot;
    out.intfVw = base.bootVpw * newHtot;
    out.intfVstart = base.bootVstartLines * newHtot;
    out.intfVend = (base.bootVstartLines + base.bootVactiveLines) * newHtot - 1u;
    out.intfDispHctl = base.bootDispHctl;
    out.intfDataHctl = base.bootDataHctl;
    out.intfProgFetch = base.bootProgFetchEn ? ((newVtot - base.bootFetchLines) * newHtot + 1u) : 0u;
    out.dsiAh = base.bootDsiAh;
    out.dsiAv = base.bootDsiAv;
    out.dsiTotal = ((newVtot - 1u) << 16) | (newHtot - 1u);
    out.dsiHs = base.bootDsiHs;
    out.dsiVs = base.bootDsiVs;
    out.b2 = b2;
    out.b3 = b3;
    return true;
}

void modeSyncDiagLocked(const Dpu9State &st) {
    native_dpu9_mode_diag[0] = st.refreshHz;
    native_dpu9_mode_diag[1] = gMode.switches;
    native_dpu9_mode_diag[2] = static_cast<uint32_t>(gMode.lastErr);
    native_dpu9_mode_diag[3] = gMode.lastMs;
    native_dpu9_mode_diag[4] = gMode.dcsOk;
    native_dpu9_mode_diag[5] = gMode.dcsFail;
    native_dpu9_mode_diag[6] = gMode.base.bootHsync;
    native_dpu9_mode_diag[7] = gMode.base.bootVp;
    native_dpu9_mode_diag[8] = gMode.base.bootDispHctl;
    native_dpu9_mode_diag[9] = gMode.base.bootDataHctl;
    native_dpu9_mode_diag[10] = gMode.base.bootProgFetch;
    native_dpu9_mode_diag[11] = gMode.base.bootDsiTotal;
    native_dpu9_mode_diag[12] = gMode.curHsync;
    native_dpu9_mode_diag[13] = gMode.curVp;
    native_dpu9_mode_diag[14] = gMode.base.valid ? 1u : 0u;
    native_dpu9_mode_diag[15] = gMode.base.bootVtotal;
}

void modeCaptureBaselineLocked(Dpu9State &st) {
    if (!st.io.rdMdp || !st.io.rdDsi || !avrMmioReady()) return;
    if (gMode.base.valid) {
        modeSyncDiagLocked(st);
        return;
    }
    const uint32_t hs1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfHsyncCtl);
    const uint32_t hs2 = st.io.rdMdp(st.io.cookie, kShengIntf2Base + kIntfHsyncCtl);
    const uint32_t vp1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfVsyncPeriodF0);
    const uint32_t vp2 = st.io.rdMdp(st.io.cookie, kShengIntf2Base + kIntfVsyncPeriodF0);
    const uint32_t htot = hs1 >> 16;
    const uint32_t hpw = hs1 & 0xffffu;
    if (hs1 == 0u || hs1 != hs2 || vp1 == 0u || vp1 != vp2 || htot < 512u || htot > 1200u || (vp1 % htot) != 0u) {
        modeSyncDiagLocked(st);
        return;
    }
    const uint32_t vtot = vp1 / htot;
    if (vtot < 2040u || vtot > 2400u) {
        modeSyncDiagLocked(st);
        return;
    }
    const uint32_t vw1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfVsyncWidthF0);
    const uint32_t vs1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfDispVStartF0);
    const uint32_t ve1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfDispVEndF0);
    const uint32_t vstartLines = vs1 / htot;
    const uint32_t vendPlus1Lines = (ve1 + 1u) / htot;
    if (vendPlus1Lines <= vstartLines || vstartLines == 0u || vendPlus1Lines > vtot) {
        modeSyncDiagLocked(st);
        return;
    }
    const uint32_t vactiveLines = vendPlus1Lines - vstartLines;
    if (vactiveLines < 100u) {
        modeSyncDiagLocked(st);
        return;
    }
    const uint32_t cfg1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfConfig);
    const uint32_t pf1 = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfProgFetchStart);
    bool pfEn = (cfg1 & (1u << 31)) != 0u;
    uint32_t fetchLines = 0u;
    if (pfEn && pf1 > 1u) {
        const uint32_t startLine = (pf1 - 1u) / htot;
        if (startLine > 0u && startLine < vtot) {
            fetchLines = vtot - startLine;
        } else {
            pfEn = false;
        }
    } else {
        pfEn = false;
    }

    ModeBaseline b{};
    b.valid = true;
    b.bootHtotal = htot;
    b.bootHpw = hpw;
    b.bootVtotal = vtot;
    b.bootVpw = vw1 / htot;
    b.bootVstartLines = vstartLines;
    b.bootVactiveLines = vactiveLines;
    b.bootDispHctl = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfDispHctl);
    b.bootDataHctl = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfDataHctl);
    b.bootProgFetchEn = pfEn;
    b.bootFetchLines = fetchLines;
    b.bootProgFetch = pf1;
    b.bootHsync = hs1;
    b.bootVp = vp1;
    b.bootDsiAh = st.io.rdDsi(st.io.cookie, 0u, kDsiActiveHRaw);
    b.bootDsiAv = st.io.rdDsi(st.io.cookie, 0u, kDsiActiveVRaw);
    b.bootDsiTotal = st.io.rdDsi(st.io.cookie, 0u, kDsiTotalRaw);
    b.bootDsiHs = st.io.rdDsi(st.io.cookie, 0u, kDsiActiveHsyncRaw);
    b.bootDsiVs = st.io.rdDsi(st.io.cookie, 0u, kDsiVsyncVposRaw);
    gMode.base = b;
    gMode.curHsync = hs1;
    gMode.curVp = vp1;
    modeSyncDiagLocked(st);
}

void writeDsiTiming(Dpu9State &st, const ModeRegs &r) {
    for (unsigned d = 0u; d < 2u; ++d) {
        st.io.wrDsi(st.io.cookie, d, kDsiTimingDbRaw, 1u);
    }
    st.io.barrier(st.io.cookie);
    for (unsigned d = 0u; d < 2u; ++d) {
        st.io.wrDsi(st.io.cookie, d, kDsiActiveHRaw, r.dsiAh);
        st.io.wrDsi(st.io.cookie, d, kDsiActiveVRaw, r.dsiAv);
        st.io.wrDsi(st.io.cookie, d, kDsiTotalRaw, r.dsiTotal);
        st.io.wrDsi(st.io.cookie, d, kDsiActiveHsyncRaw, r.dsiHs);
        st.io.wrDsi(st.io.cookie, d, kDsiVsyncVposRaw, r.dsiVs);
        st.io.wrDsi(st.io.cookie, d, kDsiTimingFlushRaw, 1u);
    }
    st.io.barrier(st.io.cookie);
}

void clearDsiTimingDb(Dpu9State &st) {
    for (unsigned d = 0u; d < 2u; ++d) {
        st.io.wrDsi(st.io.cookie, d, kDsiTimingFlushRaw, 0u);
        st.io.wrDsi(st.io.cookie, d, kDsiTimingDbRaw, 0u);
    }
    st.io.barrier(st.io.cookie);
}

void writeIntfTiming(Dpu9State &st, const ModeRegs &r, bool progFetchEn) {
    const uint32_t bases[2] = {kShengIntf1Base, kShengIntf2Base};
    for (unsigned i = 0u; i < 2u; ++i) {
        const uint32_t b = bases[i];
        st.io.wrMdp(st.io.cookie, b + kIntfHsyncCtl, r.intfHsync);
        st.io.wrMdp(st.io.cookie, b + kIntfVsyncPeriodF0, r.intfVp);
        st.io.wrMdp(st.io.cookie, b + kIntfVsyncWidthF0, r.intfVw);
        st.io.wrMdp(st.io.cookie, b + kIntfDispVStartF0, r.intfVstart);
        st.io.wrMdp(st.io.cookie, b + kIntfDispVEndF0, r.intfVend);
        st.io.wrMdp(st.io.cookie, b + kIntfDispHctl, r.intfDispHctl);
        st.io.wrMdp(st.io.cookie, b + kIntfDataHctl, r.intfDataHctl);
        if (progFetchEn) {
            st.io.wrMdp(st.io.cookie, b + kIntfProgFetchStart, r.intfProgFetch);
        }
    }
    st.io.barrier(st.io.cookie);
}

bool waitActiveScanoutWindow(Dpu9State &st, const ModeBaseline &base) {
    const uint32_t lo = base.bootVstartLines;
    const uint32_t hi = base.bootVstartLines + (base.bootVactiveLines * 3u) / 4u;
#ifndef SHENG_DPU9_HOST_TEST
    for (unsigned i = 0u; i < 60u; ++i) {
        const uint32_t ln = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfLineCount);
        if (ln > lo && ln < hi) return true;
        modeDelayUs(500u);
    }
    return false;
#else
    const uint32_t ln = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfLineCount);
    return (ln == 0u) || (ln > lo && ln < hi);
#endif
}

bool waitNextFrame(Dpu9State &st, uint32_t fcBefore) {
#ifndef SHENG_DPU9_HOST_TEST
    for (unsigned i = 0u; i < 30u; ++i) {
        if (st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfFrameCount) != fcBefore) return true;
        modeSleepMs(1u);
    }
    return false;
#else
    (void)st;
    (void)fcBefore;
    return true;
#endif
}

bool waitCtlFlushClear(Dpu9State &st, uint32_t mask) {
    const uint32_t ctl0 = sm8550_dpu9::ctlBase(0u);
#ifndef SHENG_DPU9_HOST_TEST
    for (unsigned ms = 0u; ms < 40u; ++ms) {
        if ((st.io.rdMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush) & mask) == 0u) return true;
        modeSleepMs(1u);
    }
    return false;
#else
    return (st.io.rdMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush) & mask) == 0u;
#endif
}

int dpu9SwitchRefreshLocked(Dpu9State &st, uint32_t newHz) {
    if (newHz != 60u && newHz != 90u && newHz != 120u && newHz != 144u) return -2;
    if (!st.started || st.blanked || !avrMmioReady() || !st.io.rdMdp || !st.io.wrMdp || !st.io.rdDsi || !st.io.wrDsi) {
        gMode.lastErr = -1;
        modeSyncDiagLocked(st);
        return -1;
    }
    modeCaptureBaselineLocked(st);
    if (!gMode.base.valid) {
        gMode.lastErr = -1;
        modeSyncDiagLocked(st);
        return -1;
    }
    const uint32_t oldHz = st.refreshHz;
    if (oldHz == newHz) {
        gMode.lastErr = 0;
        modeSyncDiagLocked(st);
        return 0;
    }

    ModeRegs oldRegs{}, newRegs{};
    if (!computeShengModeRegs(gMode.base, oldHz, oldRegs) || !computeShengModeRegs(gMode.base, newHz, newRegs)) {
        gMode.lastErr = -2;
        modeSyncDiagLocked(st);
        return -2;
    }

    const uint64_t t0 = st.io.nowAbs ? st.io.nowAbs(st.io.cookie) : 0u;
    // Always quiesce AVR before touching timing registers.
    sheng_dpu9_avr_quiesce();

    const uint32_t ctl0 = sm8550_dpu9::ctlBase(0u);
    if (!waitCtlFlushClear(st, st.pendingFlushMask | kCtlFlushIntf)) {
        gMode.lastErr = -3;
        if (oldHz == 120u) avrUnblock();
        modeSyncDiagLocked(st);
        return -3;
    }

    // Stage DSI0+1 shadow timing registers (TIMING_DB=1 -> regs -> TIMING_FLUSH=1) and DPU INTF1+2.
    writeDsiTiming(st, newRegs);
    writeIntfTiming(st, newRegs, gMode.base.bootProgFetchEn);

    (void)waitActiveScanoutWindow(st, gMode.base);

    // NT36532E seamless pre-kickoff sequence (ianchb/sm8550-mainline 24889bca68):
    // required only when leaving 60 Hz to a mode other than 120 Hz.
    if (oldHz == 60u && newHz != 120u) {
        uint8_t preBatch[24];
        packDcs2LongLocal(0xffu, 0x10u, false, preBatch + 0);
        packDcs2LongLocal(0xfbu, 0x01u, false, preBatch + 8);
        packDcs2LongLocal(0xb2u, 0x80u, true,  preBatch + 16);
        const uint32_t fcBefore = st.io.rdMdp(st.io.cookie, kShengIntf1Base + kIntfFrameCount);
        if (modeSendHsDma(preBatch, sizeof(preBatch))) {
            ++gMode.dcsOk;
        } else {
            ++gMode.dcsFail;
        }
        (void)waitNextFrame(st, fcBefore);
        (void)waitActiveScanoutWindow(st, gMode.base);
    }

    // Kickoff CTL_0 INTF flush for DSI1/DSI2 simultaneously.
    st.io.wrMdp(st.io.cookie, ctl0 + kCtlIntfFlush, kCtlIntfFlushDsi);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl0 + sm8550_dpu9::kCtlFlush, kCtlFlushIntf);
    st.io.barrier(st.io.cookie);

    if (!waitCtlFlushClear(st, kCtlFlushIntf)) {
        // Fail-closed rollback: restore previous DSI & INTF timing words.
        writeDsiTiming(st, oldRegs);
        writeIntfTiming(st, oldRegs, gMode.base.bootProgFetchEn);
        clearDsiTimingDb(st);
        gMode.lastErr = -4;
        if (oldHz == 120u) avrUnblock();
        modeSyncDiagLocked(st);
        return -4;
    }

    // NT36532E seamless post-kickoff frame-rate control batch.
    uint8_t postBatch[24];
    packDcs2LongLocal(0xffu, 0x10u, false, postBatch + 0);
    packDcs2LongLocal(0xb2u, newRegs.b2, false, postBatch + 8);
    packDcs2LongLocal(0xb3u, newRegs.b3, true,  postBatch + 16);
    if (modeSendHsDma(postBatch, sizeof(postBatch))) {
        ++gMode.dcsOk;
    } else {
        ++gMode.dcsFail;
    }

    modeSleepMs(2u);
    clearDsiTimingDb(st);

    st.refreshHz = newHz;
    ++gMode.switches;
    gMode.lastErr = 0;
    gMode.lastMs = modeElapsedMs(t0);
    gMode.curHsync = newRegs.intfHsync;
    gMode.curVp = newRegs.intfVp;
    if (newHz == 120u) {
        avrUnblock();
    }
    modeSyncDiagLocked(st);
    return 0;
}
} // namespace

extern "C" {
int native_dpu9_set_refresh_hz(uint32_t hz) {
    modeLock();
    const int rc = dpu9SwitchRefreshLocked(gDpu9, hz);
    modeUnlock();
    return rc;
}

uint32_t native_dpu9_get_refresh_hz(void) {
    return gDpu9.refreshHz;
}

void sheng_dpu9_post_wake_resync(void) {
    modeLock();
    if (gDpu9.started && !gDpu9.blanked && gMode.base.valid && gDpu9.refreshHz != 120u) {
        const uint32_t target = gDpu9.refreshHz;
        gDpu9.refreshHz = 120u; // cold panel init resets NT36532E to 120 Hz default
        (void)dpu9SwitchRefreshLocked(gDpu9, target);
    }
    modeUnlock();
}
}
