// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU kernel audio service (IOKit class Tb128fuAudio) for the CoreAudio AudioServerPlugIn (hal/Tb128fuAudioPlugIn.c).
// Owns the shared control page and stereo-output / mono-input sample rings, patches CoreAudio's 24 MHz host-clock constant
// to the SM6225 19.2 MHz arch timer, and runs a lightweight 10 ms timeline drainer while output IO is active so iPadOS
// system volume, mute, Control Center, and playback pipelines operate cleanly (and provide the shared-ring boundary ready
// for future Bengal ADSP/APR + AW882xx speaker bring-up).
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSMetaClass.h>
#include <kern/clock.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include "Tb128fuAudioAbi.h"
#include "Tb128fuSpeaker.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
vm_offset_t phystokv(uint64_t pa);
uint64_t pmap_find_pa(void *pmap, uint64_t va);
void tb128fu_audio_static_init(void) __asm__("__GLOBAL__sub_I_Tb128fuAudioService.cpp");

// [0] state (1 published, negative: failed step), [1] opens, [2] closes, [3] requests, [4] refused, [5] maps,
// [6] host-clock patch step (0 done), [7] active output users.
volatile int32_t native_audio_service[8];
}

namespace {
IOBufferMemoryDescriptor *gControlMem;
IOBufferMemoryDescriptor *gOutMem;
IOBufferMemoryDescriptor *gInMem;
TbAudioControl *gControl;
int16_t *gOutRing;
uint64_t gTicksPerSec = 19200000ULL;

// CoreAudio assumes Apple Silicon's 24 MHz host clock; on SM6225's 19.2 MHz arch timer, update the shared-cache
// constant once so CoreAudio's IO clock matches mach_absolute_time() without 25% drift.
IOReturn setHostClock(task_t task, uint64_t address) {
    constexpr uint64_t kApple24MHz = 0x4176e36000000000ULL;   // IEEE-754 double 24000000.0
    native_audio_service[6] = 1;
    if ((address & 7u) || address < 0x180000000ULL || address >= 0x400000000ULL) return kIOReturnBadArgument;
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(address, 8, kIODirectionOut, task);
    if (!memory) return kIOReturnNoMemory;
    native_audio_service[6] = 2;
    IOReturn r = memory->prepare();
    if (r != kIOReturnSuccess) {
        memory->release();
        return r;
    }
    uint64_t seen = 0;
    native_audio_service[6] = 3;
    r = copyin(address, &seen, 8) ? kIOReturnNotReadable : kIOReturnNoResources;
    const uint64_t pa = (r == kIOReturnNoResources) ? pmap_find_pa(get_task_pmap(task), address) : 0ULL;
    if (pa) {
        native_audio_service[6] = 4;
        volatile uint64_t *value = reinterpret_cast<volatile uint64_t *>(phystokv(pa));
        mach_timebase_info_data_t tb = {};
        clock_timebase_info(&tb);
        const uint64_t hz = (tb.numer && tb.denom) ? (1000000000ULL * tb.denom / tb.numer) : 19200000ULL;
        const unsigned top = 63u - (unsigned)__builtin_clzll(hz);
        const uint64_t bits = ((uint64_t)(1023u + top) << 52) | ((hz << (52u - top)) & ((1ULL << 52) - 1ULL));
        r = kIOReturnUnsupported;
        if (*value == seen && (seen == kApple24MHz || seen == bits)) {
            native_audio_service[6] = 5;
            *value = bits;
            __asm__ volatile("dsb sy" ::: "memory");
            native_audio_service[6] = 0;
            r = kIOReturnSuccess;
        }
    }
    memory->complete();
    memory->release();
    return r;
}

bool allocateBuffers(void) {
    if (gControlMem && gOutMem && gInMem && gControl && gOutRing) return true;
    const size_t outBytes = (size_t)TB_AUDIO_RING_FRAMES * TB_AUDIO_OUT_CHANNELS * sizeof(int16_t);
    const size_t inBytes = (size_t)TB_AUDIO_RING_FRAMES * TB_AUDIO_IN_CHANNELS * sizeof(int16_t);
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gControlMem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096);
    gOutMem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, outBytes, 4096);
    gInMem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, inBytes, 4096);
    if (!gControlMem || !gOutMem || !gInMem) return false;
    bzero(gControlMem->getBytesNoCopy(), 4096);
    bzero(gOutMem->getBytesNoCopy(), outBytes);
    bzero(gInMem->getBytesNoCopy(), inBytes);
    gControl = static_cast<TbAudioControl *>(gControlMem->getBytesNoCopy());
    gOutRing = static_cast<int16_t *>(gOutMem->getBytesNoCopy());

    mach_timebase_info_data_t tb = {};
    clock_timebase_info(&tb);
    gTicksPerSec = (tb.numer && tb.denom) ? (1000000000ULL * tb.denom / tb.numer) : 19200000ULL;
    const uint64_t now = mach_absolute_time();

    gControl->magic = TB_AUDIO_MAGIC;
    gControl->version = TB_AUDIO_VERSION;
    gControl->rate = TB_AUDIO_RATE;
    gControl->out_channels = TB_AUDIO_OUT_CHANNELS;
    gControl->in_channels = TB_AUDIO_IN_CHANNELS;
    gControl->period_frames = TB_AUDIO_PERIOD_FRAMES;
    gControl->ring_frames = TB_AUDIO_RING_FRAMES;
    gControl->lead_frames = 2u * TB_AUDIO_PERIOD_FRAMES;
    gControl->in_lead_frames = TB_AUDIO_PERIOD_FRAMES;
    gControl->zero_period_frames = TB_AUDIO_RING_FRAMES;
    gControl->ticks_per_frame_q32 = (gTicksPerSec << 32) / TB_AUDIO_RATE;
    gControl->out_anchor_host = now;
    gControl->in_anchor_host = now;
    gControl->state = TbAudioOutputReady | TbAudioInputReady;
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

IOBufferMemoryDescriptor *memoryForType(uint32_t type) {
    IOBufferMemoryDescriptor *m = nullptr;
    if (type == TbAudioMemoryControl) m = gControlMem;
    else if (type == TbAudioMemoryOutput) m = gOutMem;
    else if (type == TbAudioMemoryInput) m = gInMem;
    if (m) m->retain();
    return m;
}
}  // namespace

struct TbAudioClientState {
    uint32_t outActive;
    uint32_t inActive;
};

class Tb128fuAudio : public IOService {
    OSDeclareDefaultStructors(Tb128fuAudio)
    IOLock *requestLock = nullptr;
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *drainTimer = nullptr;
    uint32_t outUsers = 0;
    uint32_t inUsers = 0;

    static void drainFired(OSObject *owner, IOTimerEventSource *sender) {
        Tb128fuAudio *self = OSDynamicCast(Tb128fuAudio, owner);
        if (!self || !gControl || !gOutRing) return;
        const uint32_t state = __atomic_load_n(&gControl->state, __ATOMIC_ACQUIRE);
        if (!(state & TbAudioOutputRunning)) return;
        const uint64_t now = mach_absolute_time();
        const uint64_t anchor = gControl->out_anchor_host;
        const uint64_t nowFrames = (now > anchor && gTicksPerSec) ? ((now - anchor) * TB_AUDIO_RATE / gTicksPerSec) : 0ULL;
        const uint64_t prev = gControl->out_consumed;
        const TbAudioDiag *diag = reinterpret_cast<const TbAudioDiag *>(
            reinterpret_cast<const uint8_t *>(gControl) + TB_AUDIO_DIAG_OFFSET);
        tb128fu_speaker_sync_volume(diag->volume_milli, diag->muted != 0u);
        if (nowFrames > prev) {
            uint64_t clearCount = nowFrames - prev;
            const bool spkReady = tb128fu_speaker_is_ready();
            if (clearCount >= TB_AUDIO_RING_FRAMES) {
                bzero(gOutRing, (size_t)TB_AUDIO_RING_FRAMES * TB_AUDIO_OUT_CHANNELS * sizeof(int16_t));
            } else {
                const uint64_t startIdx = prev % TB_AUDIO_RING_FRAMES;
                const uint64_t first = (startIdx + clearCount <= TB_AUDIO_RING_FRAMES)
                                           ? clearCount
                                           : (TB_AUDIO_RING_FRAMES - startIdx);
                int16_t *p1 = gOutRing + startIdx * TB_AUDIO_OUT_CHANNELS;
                if (spkReady) tb128fu_speaker_feed_pcm(p1, (uint32_t)first);
                bzero(p1, (size_t)first * TB_AUDIO_OUT_CHANNELS * sizeof(int16_t));
                if (clearCount > first) {
                    if (spkReady) tb128fu_speaker_feed_pcm(gOutRing, (uint32_t)(clearCount - first));
                    bzero(gOutRing, (size_t)(clearCount - first) * TB_AUDIO_OUT_CHANNELS * sizeof(int16_t));
                }
            }
            __atomic_store_n(&gControl->out_consumed, nowFrames, __ATOMIC_RELEASE);
            __atomic_store_n(&gControl->out_frames, nowFrames, __ATOMIC_RELEASE);
        }
        sender->setTimeoutMS(10);
    }

    static IOReturn kickDrainAction(OSObject *owner, void *enable, void *, void *, void *) {
        Tb128fuAudio *self = OSDynamicCast(Tb128fuAudio, owner);
        if (!self || !self->drainTimer) return kIOReturnSuccess;
        if (enable) self->drainTimer->setTimeoutMS(10);
        else self->drainTimer->cancelTimeout();
        return kIOReturnSuccess;
    }

public:
    void free() override {
        if (drainTimer && loop) {
            drainTimer->cancelTimeout();
            loop->removeEventSource(drainTimer);
        }
        OSSafeReleaseNULL(drainTimer);
        OSSafeReleaseNULL(loop);
        if (requestLock) IOLockFree(requestLock);
        IOService::free();
    }

    IOReturn handleRequest(TbAudioClientState &client, uint32_t selector) {
        if (!gControl) return kIOReturnNotReady;
        bool kickOn = false;
        bool kickOff = false;
        IOLockLock(requestLock);
        switch (selector) {
        case TbAudioStartOutput:
            if (!client.outActive) {
                client.outActive = 1;
                if (++outUsers == 1u) {
                    const uint64_t now = mach_absolute_time();
                    const uint64_t anchor = gControl->out_anchor_host;
                    const uint64_t nowFrames = (now > anchor && gTicksPerSec) ? ((now - anchor) * TB_AUDIO_RATE / gTicksPerSec) : 0ULL;
                    __atomic_store_n(&gControl->out_consumed, nowFrames, __ATOMIC_RELEASE);
                    __atomic_or_fetch(&gControl->state, TbAudioOutputRunning, __ATOMIC_ACQ_REL);
                    kickOn = true;
                }
                native_audio_service[7] = (int32_t)outUsers;
            }
            break;
        case TbAudioStopOutput:
            if (client.outActive) {
                client.outActive = 0;
                if (outUsers && --outUsers == 0u) {
                    __atomic_and_fetch(&gControl->state, ~TbAudioOutputRunning, __ATOMIC_ACQ_REL);
                    kickOff = true;
                }
                native_audio_service[7] = (int32_t)outUsers;
            }
            break;
        case TbAudioStartInput:
            if (!client.inActive) {
                client.inActive = 1;
                if (++inUsers == 1u) __atomic_or_fetch(&gControl->state, TbAudioInputRunning, __ATOMIC_ACQ_REL);
            }
            break;
        case TbAudioStopInput:
            if (client.inActive) {
                client.inActive = 0;
                if (inUsers && --inUsers == 0u) __atomic_and_fetch(&gControl->state, ~TbAudioInputRunning, __ATOMIC_ACQ_REL);
            }
            break;
        default:
            IOLockUnlock(requestLock);
            return kIOReturnBadArgument;
        }
        IOLockUnlock(requestLock);
        if (loop && (kickOn || kickOff)) {
            tb128fu_speaker_set_active(kickOn);
            loop->runAction(&Tb128fuAudio::kickDrainAction, this, kickOn ? reinterpret_cast<void *>(1) : nullptr);
        }
        return kIOReturnSuccess;
    }

    void closeClient(TbAudioClientState &client) {
        if (client.outActive) handleRequest(client, TbAudioStopOutput);
        if (client.inActive) handleRequest(client, TbAudioStopInput);
    }

    bool startAudio(void) {
        requestLock = IOLockAlloc();
        loop = IOWorkLoop::workLoop();
        drainTimer = IOTimerEventSource::timerEventSource(this, &Tb128fuAudio::drainFired);
        if (!requestLock || !loop || !drainTimer || loop->addEventSource(drainTimer) != kIOReturnSuccess) return false;
        setProperty("NativeSandboxGrantProcess", "audiomxd,mediaserverd");
        setProperty("IOUserClientClass", "Tb128fuAudioUserClient");
        registerService();
        return true;
    }
};

OSDefineMetaClassAndStructors(Tb128fuAudio, IOService)

class Tb128fuAudioUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Tb128fuAudioUserClient)
    task_t owner = nullptr;
    Tb128fuAudio *audio = nullptr;
    TbAudioClientState client = {};

public:
    bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(task, security, type, properties)) return false;
        owner = task;
        return true;
    }

    bool start(IOService *provider) override {
        audio = OSDynamicCast(Tb128fuAudio, provider);
        if (!audio || !IOUserClient::start(provider)) {
            audio = nullptr;
            return false;
        }
        native_audio_service[1] = native_audio_service[1] + 1;
        IOLog("tb128fu audio: client opened (%d)\n", native_audio_service[1]);
        return true;
    }

    IOReturn clientClose() override {
        if (audio) audio->closeClient(client);
        native_audio_service[2] = native_audio_service[2] + 1;
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        IOBufferMemoryDescriptor *m = memoryForType(type);
        if (!m) return kIOReturnBadArgument;
        *options = 0;
        *memory = m;  // caller consumes retained reference
        native_audio_service[5] = native_audio_service[5] + 1;
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) override {
        (void)dispatch;
        (void)target;
        (void)reference;
        if (!args || !audio) return kIOReturnBadArgument;
        if (selector == TbAudioSetHostClock && args->scalarInputCount == 1 && !args->structureInputSize) {
            return setHostClock(owner, args->scalarInput[0]);
        }
        if (selector > TbAudioStopInput || args->scalarInputCount || args->structureInputSize) {
            return kIOReturnBadArgument;
        }
        native_audio_service[3] = native_audio_service[3] + 1;
        const IOReturn result = audio->handleRequest(client, selector);
        if (result != kIOReturnSuccess) native_audio_service[4] = native_audio_service[4] + 1;
        return result;
    }
};

OSDefineMetaClassAndStructors(Tb128fuAudioUserClient, IOUserClient)

static int loadAudioClasses(void) {
    static int state;
    if (state) return state > 0 ? 0 : state;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        state = -1;
        return state;
    }
    tb128fu_audio_static_init();
    state = OSMetaClass::postModLoad(handle) ? -2 : 1;
    return state > 0 ? 0 : state;
}

extern "C" void tb128fu_audio_diag_copy(uint32_t out[8]) {
    if (!out) return;
    if (!gControl) {
        bzero(out, 8 * sizeof(uint32_t));
        return;
    }
    const TbAudioDiag *diag = reinterpret_cast<const TbAudioDiag *>(reinterpret_cast<const uint8_t *>(gControl) + TB_AUDIO_DIAG_OFFSET);
    out[0] = diag->loads;
    out[1] = diag->volume_milli;
    out[2] = diag->volume_sets;
    out[3] = diag->muted;
    out[4] = diag->writes;
    out[5] = diag->host_clock;
    out[6] = (uint32_t)diag->host_clock_result;
    out[7] = diag->unknown_count;
}

extern "C" uint32_t tb128fu_audio_trace_copy(uint32_t entries[][2], uint32_t maxEntries) {
    if (!gControl || !entries || !maxEntries) return 0;
    const TbAudioTrace *tr = reinterpret_cast<const TbAudioTrace *>(reinterpret_cast<const uint8_t *>(gControl) + TB_AUDIO_TRACE_OFFSET);
    uint32_t n = tr->count;
    if (n > TB_AUDIO_TRACE_SLOTS) n = TB_AUDIO_TRACE_SLOTS;
    if (n > maxEntries) n = maxEntries;
    for (uint32_t i = 0; i < n; ++i) {
        entries[i][0] = tr->entry[i][0];
        entries[i][1] = tr->entry[i][1];
    }
    return n;
}

extern "C" void tb128fu_audio_probe(void) {
    static bool started;
    if (started) return;
    unsigned enabled = 1;
    if (PE_parse_boot_argn("tb128fu-audio", &enabled, sizeof enabled) && !enabled) return;
    started = true;
    if (!allocateBuffers()) {
        native_audio_service[0] = -1;
        IOLog("tb128fu audio: shared buffer allocation failed\n");
        return;
    }
    if (loadAudioClasses()) {
        native_audio_service[0] = -2;
        IOLog("tb128fu audio: class registration failed\n");
        return;
    }
    Tb128fuAudio *audio = new Tb128fuAudio;
    IOService *platform = IOService::getPlatform();
    if (!audio || !platform || !audio->init() || !audio->attach(platform)) {
        if (audio) audio->release();
        native_audio_service[0] = -3;
        return;
    }
    if (!audio->start(platform) || !audio->startAudio()) {
        audio->detach(platform);
        audio->release();
        native_audio_service[0] = -4;
        return;
    }
    native_audio_service[0] = 1;
    audio->release();  // platform attachment retains it
    tb128fu_speaker_probe();
    IOLog("tb128fu audio: published Tb128fuAudio service (ticks/s=%llu)\n", (unsigned long long)gTicksPerSec);
}
