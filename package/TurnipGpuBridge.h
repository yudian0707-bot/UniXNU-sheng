// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SHENG_TURNIP_GPU_BRIDGE_H
#define SHENG_TURNIP_GPU_BRIDGE_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct ShengTurnipBoardOps {
    volatile uint8_t *smmuBase;
    size_t smmuBytes;
    uint32_t (*gpuRd)(uint32_t reg);
    void (*gpuWr)(uint32_t reg, uint32_t val);
    void (*gpuWr64)(uint32_t reg, uint64_t val);
    void (*gmuWr)(uint32_t dword, uint32_t val);
    int (*gmuRd)(uint32_t dword, uint32_t *out);
    void (*setActlr)(void);
    void (*hwInit)(bool restarting, uint64_t sqeIova);
    bool (*zapAuth)(void);
    void (*setRow)(unsigned row, const char *text);
    void (*startHeartbeat)(void);
    void (*startDcvs)(void);
    const uint8_t *sqeImage;
    uint64_t sqeBytes;
    bool ifpcWanted;
    int (*buildIfpcPwrup)(void *buf, size_t cap, size_t *written);
    bool (*oobAcquire)(void *cookie);
    void (*oobRelease)(void *cookie);
    bool (*gxLiveReady)(void);
    bool (*irqEnter)(bool *ifpcOut);
    void (*irqExit)(bool ifpc);
    void (*activateIfpc)(void);
    bool (*keepaliveAcquire)(void *cookie);
    void (*keepaliveRelease)(void *cookie);
};

bool sheng_turnip_gpu_start(const ShengTurnipBoardOps *ops);
bool sheng_turnip_gpu_active(void);
bool sheng_turnip_gpu_ring_pending(void);
uint32_t sheng_turnip_gpu_submit_count(void);
bool sheng_turnip_gpu_query_fences(uint32_t *issued, uint32_t *retired);
bool sheng_turnip_gpu_surfaces_writing(const void *const *surfaces, uint32_t count);
bool sheng_turnip_gpu_any_writing(void);
void sheng_turnip_gpu_register_display_wake(void (*cb)(void *), void *ctx);
size_t sheng_turnip_gpu_describe(char *out, size_t size);

#ifdef __cplusplus
}
#endif
#endif
