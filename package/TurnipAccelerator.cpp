// SPDX-License-Identifier: MIT
// Registry-visible IOAccelerator subclass for TurnipMetal on macOS 27.3 (gpu-turnip=1).
// Reuses the already-linked IOAccelerator base bindings emitted by build-adreno740-accelerator.py
// in libAdreno740.a. Staged out of __mod_init_func so TurnipGpuBridge runs its static initializer
// after com.apple.iokit.IOGraphicsFamily has loaded.
#include "OriginalAcceleratorABI.h"
#include "GpuUserClient.h"
#include <IOKit/IOUserClient.h>

class TurnipAccelerator : public NATIVE_ACCELERATOR_BASE {
    OSDeclareDefaultStructors(TurnipAccelerator)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
        OSDictionary *properties, IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(TurnipAccelerator, NATIVE_ACCELERATOR_BASE)

IOReturn TurnipAccelerator::newUserClient(task_t owningTask, void *securityID, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
    return GpuNewUserClient(this, owningTask, securityID, type, properties, handler);
}

extern "C" IOService *turnip_accelerator_allocate(void) { return new TurnipAccelerator; }
extern "C" unsigned turnip_accelerator_instance_size(void) { return sizeof(TurnipAccelerator); }
