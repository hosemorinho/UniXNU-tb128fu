// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU CoreAudio AudioServerPlugIn for iPadOS 17 (audiomxd):
// Registers an active Speaker output device (48 kHz stereo Float32) + Microphone input stream (48 kHz mono Float32)
// with Output Volume (16-step perceptual -72..0 dB taper), Output Mute, and Input Volume controls, backed by the
// kernel Tb128fuAudio service (package/Tb128fuAudioService.cpp, ABI in Tb128fuAudioAbi.h).
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <math.h>
#include <os/log.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>
#include <sys/mman.h>
#include "Tb128fuAudioAbi.h"

enum {
    kPlugIn = kAudioObjectPlugInObject,
    kDevice = 2,
    kOutStream = 3,
    kInStream = 4,
    kVolume = 5,
    kInVolume = 6,
    kMute = 7,
};

#define kDeviceUID "Tb128fuAudioDevice"
#define kModelUID "Tb128fuAudioModel"

static const Float64 kRate = TB_AUDIO_RATE;
static UInt32 gZeroPeriod = TB_AUDIO_RING_FRAMES;
static uint64_t gZeroOrigin = 0;
static uint64_t gZeroSeed = 0;

static AudioServerPlugInHostRef gHost = NULL;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint gRefs = 1;
static io_connect_t gConnect = 0;
static TbAudioControl *gControl = NULL;
static int16_t *gOut = NULL;
static UInt32 gIoUsers = 0;
static _Atomic(Float32) gVolume = 0.75f;
static _Atomic(Float32) gInVolume = TB_MIC_DEFAULT_SCALAR;
static _Atomic(UInt32) gMuted = 0;
static Float64 gHostTicksPerFrame = 0.0;

static TbAudioDiag *diagPtr(void) {
    return gControl ? (TbAudioDiag *)((uint8_t *)gControl + TB_AUDIO_DIAG_OFFSET) : NULL;
}

static void syncMutedState(void) {
    if (!gControl) return;
    const UInt32 muted = atomic_load_explicit(&gMuted, memory_order_acquire);
    if (muted) __atomic_or_fetch(&gControl->state, TbAudioOutputMuted, __ATOMIC_ACQ_REL);
    else __atomic_and_fetch(&gControl->state, ~TbAudioOutputMuted, __ATOMIC_ACQ_REL);
    TbAudioDiag *diag = diagPtr();
    if (diag) diag->muted = muted;
}

static void setHostClock(void) {
    TbAudioDiag *diag = diagPtr();
    if (!gConnect || !diag) return;
    void *const raw = dlsym(RTLD_DEFAULT, "AudioGetHostClockFrequency");
    const uintptr_t symbol = (uintptr_t)raw & (((uintptr_t)1 << 47) - 1u);
    if (!symbol) {
        diag->host_clock_result = -1;
        return;
    }
    Float64 (*frequency)(void) = (Float64 (*)(void))symbol;
    const uint32_t *code = (const uint32_t *)symbol;
    const uint32_t adrp = code[0];
    const uint32_t ldr = code[1];
    if ((adrp & 0x9f000000u) != 0x90000000u || (ldr & 0xffc00000u) != 0xfd400000u ||
        ((ldr >> 5) & 31u) != (adrp & 31u)) {
        diag->host_clock_result = -1;
        return;
    }
    int64_t page = (int64_t)(((adrp >> 5) & 0x7ffffu) << 2 | ((adrp >> 29) & 3u));
    if (page & (1 << 20)) page -= (1 << 21);
    const uint64_t address = ((uintptr_t)code & ~(uintptr_t)0xfffu) + (uint64_t)(page << 12) +
                             ((ldr >> 10) & 0xfffu) * 8u;
    const kern_return_t r = IOConnectCallScalarMethod(gConnect, TbAudioSetHostClock, &address, 1, NULL, NULL);
    diag->host_clock_result = r;
    diag->host_clock = (uint32_t)frequency();
}

static int mapType(uint32_t type, void **out) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(gConnect, type, mach_task_self(), &address, &size, kIOMapAnywhere) != kIOReturnSuccess) {
        return -1;
    }
    *out = (void *)(uintptr_t)address;
    return 0;
}

static int connectService(void) {
    if (gControl) {
        syncMutedState();
        return 0;
    }
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(TB_AUDIO_CLASS));
    if (!service) return -1;
    kern_return_t kr = IOServiceOpen(service, mach_task_self(), 0, &gConnect);
    IOObjectRelease(service);
    if (kr != KERN_SUCCESS) return -1;
    void *control = NULL;
    void *out = NULL;
    void *in = NULL;
    if (mapType(TbAudioMemoryControl, &control) || mapType(TbAudioMemoryOutput, &out) || mapType(TbAudioMemoryInput, &in)) {
        IOServiceClose(gConnect);
        gConnect = 0;
        return -1;
    }
    TbAudioControl *c = (TbAudioControl *)control;
    if (c->magic != TB_AUDIO_MAGIC || c->version != TB_AUDIO_VERSION) {
        IOServiceClose(gConnect);
        gConnect = 0;
        return -1;
    }
    gOut = (int16_t *)out;
    (void)in;
    gControl = c;
    gZeroPeriod = c->zero_period_frames ? c->zero_period_frames : TB_AUDIO_RING_FRAMES;
    gHostTicksPerFrame = (Float64)c->ticks_per_frame_q32 / 4294967296.0;
    syncMutedState();
    setHostClock();
    return 0;
}

static kern_return_t callKernel(uint32_t selector) {
    return gConnect ? IOConnectCallScalarMethod(gConnect, selector, NULL, 0, NULL, NULL) : KERN_FAILURE;
}

static AudioStreamBasicDescription makeFormat(UInt32 channels) {
    AudioStreamBasicDescription f;
    memset(&f, 0, sizeof f);
    f.mSampleRate = kRate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    f.mBytesPerPacket = 4u * channels;
    f.mFramesPerPacket = 1u;
    f.mBytesPerFrame = 4u * channels;
    f.mChannelsPerFrame = channels;
    f.mBitsPerChannel = 32u;
    return f;
}

#define REPLY(type, value)                                                    \
    do {                                                                      \
        if (inDataSize < sizeof(type)) return kAudioHardwareBadPropertySizeError; \
        *(type *)outData = (value);                                           \
        *outDataSize = (UInt32)sizeof(type);                                  \
        return 0;                                                             \
    } while (0)
#define REPLY_STR(text) REPLY(CFStringRef, CFSTR(text))

static UInt32 periodFrames(void) {
    return (gControl && gControl->period_frames) ? gControl->period_frames : TB_AUDIO_PERIOD_FRAMES;
}
static UInt32 outputLatencyFrames(void) {
    return gControl ? gControl->lead_frames : 2u * periodFrames();
}
static UInt32 outputSafetyOffsetFrames(void) {
    return outputLatencyFrames() + 2u * periodFrames();
}
static UInt32 inputLatencyFrames(void) {
    return periodFrames();
}
static UInt32 inputSafetyOffsetFrames(void) {
    return 2u * periodFrames();
}

static void keepImageResident(void) {
    Dl_info info;
    if (!dladdr((const void *)&keepImageResident, &info) || !info.dli_fbase) return;
    const struct mach_header_64 *header = (const struct mach_header_64 *)info.dli_fbase;
    if (header->magic != MH_MAGIC_64) return;
    intptr_t slide = 0;
    const struct load_command *command = (const struct load_command *)(header + 1);
    const struct load_command *first = command;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd == LC_SEGMENT_64 && !strcmp(segment->segname, "__TEXT")) {
            slide = (intptr_t)header - (intptr_t)segment->vmaddr;
        }
    }
    command = first;
    for (uint32_t i = 0; i < header->ncmds; ++i, command = (const struct load_command *)((const uint8_t *)command + command->cmdsize)) {
        const struct segment_command_64 *segment = (const struct segment_command_64 *)command;
        if (command->cmd != LC_SEGMENT_64 || !segment->vmsize || !strcmp(segment->segname, "__LINKEDIT")) continue;
        (void)mlock((const void *)(uintptr_t)(segment->vmaddr + (uint64_t)slide), (size_t)segment->vmsize);
    }
}

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out);
static ULONG AddRef(void *self) {
    (void)self;
    return atomic_fetch_add(&gRefs, 1) + 1;
}
static ULONG Release(void *self) {
    (void)self;
    UInt32 r = atomic_load(&gRefs);
    if (r) r = atomic_fetch_sub(&gRefs, 1) - 1;
    return r;
}

static OSStatus Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host) {
    (void)d;
    keepImageResident();
    gHost = host;
    pthread_mutex_lock(&gLock);
    const int connected = connectService();
    pthread_mutex_unlock(&gLock);
    os_log_error(OS_LOG_DEFAULT, "Tb128fuAudio: loaded, service %{public}s", connected ? "not connected" : "connected");
    TbAudioDiag *diag = diagPtr();
    if (diag) {
        diag->loads += 1u;
        diag->volume_milli = (UInt32)(atomic_load_explicit(&gVolume, memory_order_acquire) * 1000.0f);
        diag->muted = atomic_load_explicit(&gMuted, memory_order_acquire);
    }
    return 0;
}

static OSStatus CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *c, AudioObjectID *o) {
    (void)d; (void)desc; (void)c; (void)o;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID o) {
    (void)d; (void)o;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {
    (void)d; (void)o; (void)c;
    return 0;
}
static OSStatus RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o, const AudioServerPlugInClientInfo *c) {
    (void)d; (void)o; (void)c;
    return 0;
}
static OSStatus PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {
    (void)d; (void)o; (void)a; (void)i;
    return 0;
}
static OSStatus AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID o, UInt64 a, void *i) {
    (void)d; (void)o; (void)a; (void)i;
    return 0;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a);
static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size);
static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                UInt32 qs, const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData);

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out) {
    *out = ((o == kVolume || o == kInVolume) &&
            (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
           (o == kMute && a->mSelector == kAudioBooleanControlPropertyValue) ||
           ((o == kOutStream || o == kInStream) &&
            (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat ||
             a->mSelector == kAudioStreamPropertyIsActive)) ||
           (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate);
    return HasProperty(d, o, pid, a) ? 0 : kAudioHardwareUnknownPropertyError;
}

static Float32 outputGain(void) {
    if (atomic_load_explicit(&gMuted, memory_order_acquire)) return 0.0f;
    const Float32 v = atomic_load_explicit(&gVolume, memory_order_acquire);
    return v <= 0.0f ? 0.0f : powf(10.0f, tb_volume_to_db(v) / 20.0f);
}

static OSStatus SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                UInt32 qs, const void *q, UInt32 size, const void *data) {
    (void)d; (void)pid; (void)qs; (void)q;
    if (o == kVolume && size >= sizeof(Float32) && data) {
        Float32 v = *(const Float32 *)data;
        if (!isfinite(v)) return kAudioHardwareIllegalOperationError;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = tb_volume_to_scalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        v = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
        atomic_store_explicit(&gVolume, v, memory_order_release);
        TbAudioDiag *diag = diagPtr();
        if (diag) {
            diag->volume_milli = (UInt32)(v * 1000.0f);
            diag->volume_sets += 1u;
        }
        if (gHost) {
            AudioObjectPropertyAddress changed[2] = {
                {kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
            };
            gHost->PropertiesChanged(gHost, kVolume, 2, changed);
        }
        return 0;
    }
    if (o == kMute) {
        if (a->mSelector != kAudioBooleanControlPropertyValue) return kAudioHardwareUnknownPropertyError;
        if (size < sizeof(UInt32) || !data) return kAudioHardwareBadPropertySizeError;
        const UInt32 muted = (*(const UInt32 *)data) ? 1u : 0u;
        const UInt32 prev = atomic_exchange_explicit(&gMuted, muted, memory_order_acq_rel);
        syncMutedState();
        if (prev != muted && gHost) {
            AudioObjectPropertyAddress changed = {kAudioBooleanControlPropertyValue, kAudioObjectPropertyScopeGlobal,
                                                  kAudioObjectPropertyElementMain};
            gHost->PropertiesChanged(gHost, kMute, 1, &changed);
        }
        return 0;
    }
    if (o == kInVolume && size >= sizeof(Float32) && data) {
        Float32 v = *(const Float32 *)data;
        if (!isfinite(v)) return kAudioHardwareIllegalOperationError;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = tb_mic_to_scalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        v = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
        atomic_store_explicit(&gInVolume, v, memory_order_release);
        if (gHost) {
            AudioObjectPropertyAddress changed[2] = {
                {kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
            };
            gHost->PropertiesChanged(gHost, kInVolume, 2, changed);
        }
        return 0;
    }
    if ((o == kOutStream || o == kInStream) &&
        (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat)) {
        const AudioStreamBasicDescription *f = (const AudioStreamBasicDescription *)data;
        return (size >= sizeof *f && f && f->mSampleRate == kRate &&
                f->mChannelsPerFrame == (o == kOutStream ? 2u : 1u))
                   ? 0
                   : kAudioDeviceUnsupportedFormatError;
    }
    if (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate) {
        return (size >= sizeof(Float64) && data && *(const Float64 *)data == kRate) ? 0 : kAudioDeviceUnsupportedFormatError;
    }
    if ((o == kOutStream || o == kInStream) && a->mSelector == kAudioStreamPropertyIsActive) {
        return size >= sizeof(UInt32) ? 0 : kAudioHardwareBadPropertySizeError;
    }
    return kAudioHardwareUnknownPropertyError;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a) {
    UInt32 size = 0;
    return GetPropertyDataSize(d, o, pid, a, 0, NULL, &size) == 0;
}

static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                    UInt32 qs, const void *q, UInt32 *size) {
    UInt8 scratch[1024];
    UInt32 written = 0;
    const OSStatus r = GetPropertyData(d, o, pid, a, qs, q, sizeof scratch, &written, scratch);
    if (r == 0) *size = written;
    return r;
}

static UInt32 listObjects(AudioObjectID o, AudioObjectPropertyScope scope, AudioObjectID *list) {
    UInt32 n = 0;
    if (o == kPlugIn) {
        list[n++] = kDevice;
    } else if (o == kDevice) {
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kOutStream;
        if (scope != kAudioObjectPropertyScopeOutput) list[n++] = kInStream;
        if (scope != kAudioObjectPropertyScopeInput) {
            list[n++] = kVolume;
            list[n++] = kMute;
        }
        if (scope != kAudioObjectPropertyScopeOutput) list[n++] = kInVolume;
    }
    return n;
}

static OSStatus propertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q,
                             UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    // Empty lists required by iPadOS VirtualAudio device manager ('cust', boxes, clocks, stream 'taps').
    if (o <= kMute &&
        (s == kAudioObjectPropertyCustomPropertyInfoList ||
         ((s == kAudioPlugInPropertyBoxList || s == kAudioPlugInPropertyClockDeviceList) && o == kPlugIn) ||
         (s == 0x74617073u /* 'taps' */ && (o == kOutStream || o == kInStream)))) {
        *outDataSize = 0;
        return 0;
    }
    switch (o) {
    case kPlugIn:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioPlugInClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kAudioObjectUnknown);
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList: {
            if (inDataSize < sizeof(AudioObjectID)) {
                *outDataSize = 0;
                return 0;
            }
            ((AudioObjectID *)outData)[0] = kDevice;
            *outDataSize = (UInt32)sizeof(AudioObjectID);
            return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToDevice: {
            CFStringRef uid = (qs >= sizeof(CFStringRef) && q) ? *(const CFStringRef *)q : NULL;
            REPLY(AudioObjectID,
                  (uid && CFStringCompare(uid, CFSTR(kDeviceUID), 0) == kCFCompareEqualTo) ? kDevice : kAudioObjectUnknown);
        }
        case kAudioPlugInPropertyResourceBundle: REPLY_STR("");
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kDevice:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioDeviceClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kPlugIn);
        case kAudioObjectPropertyName: REPLY_STR("Speaker");
        case kAudioObjectPropertyManufacturer: REPLY_STR("UniXNU");
        case kAudioDevicePropertyDeviceUID: REPLY_STR(kDeviceUID);
        case kAudioDevicePropertyModelUID: REPLY_STR(kModelUID);
        case kAudioObjectPropertyModelName: REPLY_STR("Speaker");
        case kAudioObjectPropertySerialNumber: REPLY_STR("0001");
        case kAudioObjectPropertyFirmwareVersion: REPLY_STR("1.0");
        case kAudioObjectPropertyIdentify: REPLY(UInt32, 0);
        case 0x61636373u /* 'accs' */: REPLY(UInt32, 0);
        case 0x6175746fu /* 'auto' */: REPLY(UInt32, 0);
        case kAudioObjectPropertyElementName: REPLY_STR("");
        case kAudioDevicePropertyConfigurationApplication: REPLY_STR("com.apple.Preferences");
        // Thunderbolt transport causes iPadOS VirtualAudio.plugin to adopt this device as an active output/input route.
        case kAudioDevicePropertyTransportType: REPLY(UInt32, kAudioDeviceTransportTypeThunderbolt);
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, kDevice);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, gIoUsers > 0 ? 1u : 0u);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyLatency:
            REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? inputLatencyFrames() : outputLatencyFrames());
        case kAudioDevicePropertySafetyOffset:
            REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? inputSafetyOffsetFrames() : outputSafetyOffsetFrames());
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, gZeroPeriod);
        case kAudioDevicePropertyClockIsStable: REPLY(UInt32, 1);
        case kAudioDevicePropertyClockAlgorithm: REPLY(UInt32, kAudioDeviceClockAlgorithmRaw);
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2u * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            ((UInt32 *)outData)[0] = 1u;
            ((UInt32 *)outData)[1] = (a->mScope == kAudioObjectPropertyScopeInput) ? 1u : 2u;
            *outDataSize = (UInt32)(2u * sizeof(UInt32));
            return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            const UInt32 channels = (a->mScope == kAudioObjectPropertyScopeInput) ? 1u : 2u;
            const UInt32 bytes = (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) +
                                          channels * sizeof(AudioChannelDescription));
            if (inDataSize < bytes) return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = (AudioChannelLayout *)outData;
            memset(l, 0, bytes);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = channels;
            l->mChannelDescriptions[0].mChannelLabel =
                (channels == 1u) ? kAudioChannelLabel_Mono : kAudioChannelLabel_Left;
            if (channels == 2u) l->mChannelDescriptions[1].mChannelLabel = kAudioChannelLabel_Right;
            *outDataSize = bytes;
            return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList: {
            AudioObjectID list[5];
            const UInt32 n = listObjects(kDevice, a->mScope, list);
            UInt32 out = 0;
            for (UInt32 i = 0; i < n; ++i) {
                const Boolean isControl = (list[i] == kVolume || list[i] == kMute || list[i] == kInVolume);
                if (s == kAudioDevicePropertyStreams && isControl) continue;
                if (s == kAudioObjectPropertyControlList && !isControl) continue;
                if ((out + 1u) * sizeof(AudioObjectID) > inDataSize) break;
                ((AudioObjectID *)outData)[out++] = list[i];
            }
            *outDataSize = out * (UInt32)sizeof(AudioObjectID);
            return 0;
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kOutStream:
    case kInStream: {
        const UInt32 channels = (o == kOutStream) ? 2u : 1u;
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioObjectClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioStreamClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyName:
            if (o == kOutStream) REPLY_STR("Speaker");
            REPLY_STR("Microphone");
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioStreamPropertyIsActive: REPLY(UInt32, 1);
        case kAudioStreamPropertyDirection: REPLY(UInt32, o == kInStream ? 1u : 0u);
        case kAudioStreamPropertyTerminalType:
            REPLY(UInt32, o == kOutStream ? kAudioStreamTerminalTypeSpeaker : kAudioStreamTerminalTypeMicrophone);
        case kAudioStreamPropertyStartingChannel: REPLY(UInt32, 1);
        case kAudioStreamPropertyLatency: REPLY(UInt32, 0);
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            REPLY(AudioStreamBasicDescription, makeFormat(channels));
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            AudioStreamRangedDescription r;
            r.mFormat = makeFormat(channels);
            r.mSampleRateRange.mMinimum = kRate;
            r.mSampleRateRange.mMaximum = kRate;
            REPLY(AudioStreamRangedDescription, r);
        }
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kVolume: {
        const Float32 cur = atomic_load_explicit(&gVolume, memory_order_acquire);
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, cur);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, tb_volume_to_db(cur));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){TB_VOLUME_MIN_DB, 0.0}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = tb_volume_to_db(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = tb_volume_to_scalar(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    case kMute:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioBooleanControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioMuteControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioBooleanControlPropertyValue: REPLY(UInt32, atomic_load_explicit(&gMuted, memory_order_acquire));
        default: return kAudioHardwareUnknownPropertyError;
        }
    case kInVolume: {
        const Float32 cur = atomic_load_explicit(&gInVolume, memory_order_acquire);
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeInput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, cur);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, tb_mic_to_db(cur));
        case kAudioLevelControlPropertyDecibelRange:
            REPLY(AudioValueRange, ((AudioValueRange){TB_MIC_MIN_DB, TB_MIC_MAX_DB}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = tb_mic_to_db(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = tb_mic_to_scalar(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        default: return kAudioHardwareUnknownPropertyError;
        }
    }
    default:
        return kAudioHardwareBadObjectError;
    }
}

static OSStatus GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                UInt32 qs, const void *q, UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    (void)d;
    (void)pid;
    const OSStatus r = propertyData(o, a, qs, q, inDataSize, outDataSize, outData);
    if (r == kAudioHardwareUnknownPropertyError) {
        static UInt64 seen[128];
        static atomic_uint count = 0;
        const UInt64 key = ((UInt64)o << 56) ^ ((UInt64)a->mSelector << 24) ^ a->mScope;
        unsigned n = atomic_load(&count);
        for (unsigned i = 0; i < n && i < 128u; ++i) {
            if (seen[i] == key) return r;
        }
        n = atomic_fetch_add(&count, 1);
        if (n < 128u) seen[n] = key;
        TbAudioDiag *diag = diagPtr();
        if (diag && n < TB_AUDIO_DIAG_SLOTS) {
            diag->unknown_selector[n] = a->mSelector;
            diag->unknown_where[n] = ((UInt32)o << 24) | (a->mScope >> 24);
            diag->unknown_count = n + 1u;
        }
    }
    return r;
}

static OSStatus StartIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    OSStatus r = 0;
    if (gIoUsers == 0u) {
        if (connectService() || !gControl) {
            r = kAudioHardwareNotRunningError;
        } else {
            setHostClock();
            if (callKernel(TbAudioStartOutput) != KERN_SUCCESS) {
                r = kAudioHardwareNotRunningError;
            } else {
                callKernel(TbAudioStartInput);
                const uint64_t host = mach_absolute_time();
                const uint64_t anchor = gControl->out_anchor_host;
                gZeroOrigin = (host > anchor) ? (uint64_t)((Float64)(host - anchor) / gHostTicksPerFrame) : 0ULL;
                gZeroSeed++;
            }
        }
    }
    if (!r) gIoUsers++;
    pthread_mutex_unlock(&gLock);
    return r;
}

static OSStatus StopIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client) {
    (void)d; (void)client;
    if (o != kDevice) return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&gLock);
    if (gIoUsers && --gIoUsers == 0u) {
        callKernel(TbAudioStopOutput);
        callKernel(TbAudioStopInput);
    }
    pthread_mutex_unlock(&gLock);
    return 0;
}

static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client,
                                 Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed) {
    (void)d; (void)o; (void)client;
    if (!gControl) return kAudioHardwareNotRunningError;
    uint32_t seq;
    uint64_t anchor;
    do {
        seq = gControl->out_seq;
        anchor = gControl->out_anchor_host;
    } while ((seq & 1u) || seq != gControl->out_seq);
    const uint64_t now = mach_absolute_time();
    const Float64 period = gHostTicksPerFrame * (Float64)gZeroPeriod;
    const uint64_t origin = anchor + (uint64_t)((Float64)gZeroOrigin * gHostTicksPerFrame);
    const uint64_t wraps = (now > origin && period > 0.0) ? (uint64_t)((Float64)(now - origin) / period) : 0ULL;
    *sampleTime = (Float64)(gZeroOrigin + wraps * (uint64_t)gZeroPeriod);
    *hostTime = origin + (uint64_t)((Float64)wraps * period);
    *seed = 1ULL + seq / 2u + gZeroSeed;
    return 0;
}

static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client,
                                  UInt32 op, Boolean *will, Boolean *inPlace) {
    (void)d; (void)o; (void)client;
    *will = (op == kAudioServerPlugInIOOperationWriteMix || op == kAudioServerPlugInIOOperationReadInput);
    *inPlace = true;
    return 0;
}

static OSStatus BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client,
                                 UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info;
    return 0;
}

static OSStatus DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, AudioObjectID stream, UInt32 client,
                              UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info,
                              void *main, void *secondary) {
    (void)d; (void)o; (void)secondary;
    if (!gControl || !main) return 0;
    TbAudioDiag *diag = diagPtr();
    if (op == kAudioServerPlugInIOOperationWriteMix && stream == kOutStream && gOut) {
        const Float32 *src = (const Float32 *)main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 targetGain = outputGain();
        __atomic_store_n(&gControl->volume_gain_q24, (uint32_t)(targetGain * (Float32)(1u << 24)), __ATOMIC_RELEASE);
        static _Thread_local Float32 previousGain = -1.0f;
        if (previousGain < 0.0f) previousGain = targetGain;
        const Float32 startGain = previousGain;
        previousGain = frames >= 480u ? targetGain : startGain + (targetGain - startGain) * (Float32)frames / 480.0f;
        Float32 peak = 0.0f;
        for (UInt32 i = 0; i < 2u * frames; ++i) {
            const Float32 v = fabsf(src[i]);
            if (v > peak) peak = v;
        }
        if (diag) {
            diag->writes += 1u;
            diag->frames_total += frames;
            const UInt32 p = (UInt32)(fminf(peak, 1.0f) * 32767.0f);
            if (p > diag->mix_peak) diag->mix_peak = p;
        }
        const uint64_t consumed = __atomic_load_n(&gControl->out_consumed, __ATOMIC_ACQUIRE);
        uint32_t dropped = 0;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            if (t < consumed) {
                dropped++;
                continue;
            }
            int16_t *dst = gOut + 2u * (t % TB_AUDIO_RING_FRAMES);
            const Float32 ramp = (Float32)(i + 1u) / 480.0f;
            const Float32 g = ramp >= 1.0f ? targetGain : startGain + (targetGain - startGain) * ramp;
            const uint32_t seed = tb_audio_hash((uint32_t)t ^ (uint32_t)(t >> 32) ^ client);
            dst[0] = tb_audio_quantize((Float32)dst[0] / 32767.0f + src[2u * i] * g, seed, src[2u * i] != 0.0f && g > 0.0f);
            dst[1] = tb_audio_quantize((Float32)dst[1] / 32767.0f + src[2u * i + 1u] * g, seed ^ 0x9e3779b9u,
                                       src[2u * i + 1u] != 0.0f && g > 0.0f);
        }
        if (dropped) gControl->late_drops = gControl->late_drops + dropped;
        if (t > gControl->out_written) gControl->out_written = t;
        gControl->out_written_host = mach_absolute_time();
    } else if (op == kAudioServerPlugInIOOperationReadInput && stream == kInStream) {
        memset(main, 0, (size_t)frames * sizeof(Float32));
    }
    return 0;
}

static OSStatus EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 client,
                               UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info) {
    (void)d; (void)o; (void)client; (void)op; (void)frames; (void)info;
    return 0;
}

static AudioServerPlugInDriverInterface gInterface = {
    NULL,
    QueryInterface,
    AddRef,
    Release,
    Initialize,
    CreateDevice,
    DestroyDevice,
    AddDeviceClient,
    RemoveDeviceClient,
    PerformDeviceConfigurationChange,
    AbortDeviceConfigurationChange,
    HasProperty,
    IsPropertySettable,
    GetPropertyDataSize,
    GetPropertyData,
    SetPropertyData,
    StartIO,
    StopIO,
    GetZeroTimeStamp,
    WillDoIOOperation,
    BeginIOOperation,
    DoIOOperation,
    EndIOOperation,
};
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;

static HRESULT QueryInterface(void *self, REFIID uuid, LPVOID *out) {
    CFUUIDRef requested = CFUUIDCreateFromUUIDBytes(NULL, uuid);
    HRESULT r = E_NOINTERFACE;
    if (CFEqual(requested, IUnknownUUID) || CFEqual(requested, kAudioServerPlugInDriverInterfaceUUID)) {
        AddRef(self);
        *out = &gInterfacePtr;
        r = S_OK;
    }
    CFRelease(requested);
    return r;
}

__attribute__((visibility("default"))) void *Tb128fuAudio_Create(CFAllocatorRef allocator, CFUUIDRef type) {
    (void)allocator;
    if (!CFEqual(type, kAudioServerPlugInTypeUUID)) return NULL;
    if (gHostTicksPerFrame == 0.0) {
        mach_timebase_info_data_t tb;
        mach_timebase_info(&tb);
        gHostTicksPerFrame = (1e9 / kRate) * (Float64)tb.denom / (Float64)tb.numer;
    }
    return &gInterfacePtr;
}
