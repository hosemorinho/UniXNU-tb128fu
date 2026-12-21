// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU built-in audio device for iPadOS 17 (21H461) mediaserverd/audiomxd:
// Aligned with UniXNU-sheng@e8a9fdb4 (verified on 21H461): one device with a stereo output stream,
// a mono input stream, and one output volume control (-36..0 dB squared curve). Do NOT add macOS-27
// kMute/kInVolume controls here: iPadOS 17 VirtualAudio.plugin drops devices on unexpected controls.
// Includes VirtualAudio.plugin symbol-rebind hooks so any failing HAL query or C++ throw is recorded
// into TbAudioTrace for [audio-trace] live kernel diagnostics.
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <math.h>
#include <os/log.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include "Tb128fuAudioAbi.h"

enum {
    kPlugIn = kAudioObjectPlugInObject,
    kDevice = 2,
    kOutStream = 3,
    kInStream = 4,
    kVolume = 5,
};

#define kDeviceUID "Tb128fuAudioDevice"
#define kModelUID "Tb128fuAudioModel"

static const Float64 kRate = TB_AUDIO_RATE;
static const UInt32 kZeroPeriod = TB_AUDIO_RING_FRAMES;
static uint64_t gZeroOrigin = 0;
static uint64_t gZeroSeed = 0;

static AudioServerPlugInHostRef gHost = NULL;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint gRefs = 1;
static io_connect_t gConnect = 0;
static TbAudioControl *gControl = NULL;
static int16_t *gOut = NULL;
static int16_t *gIn = NULL;
static UInt32 gIoUsers = 0;
static Float32 gVolume = 1.0f;
static Float64 gHostTicksPerFrame = 0.0;

static TbAudioDiag *diagPtr(void) {
    return gControl ? (TbAudioDiag *)((uint8_t *)gControl + TB_AUDIO_DIAG_OFFSET) : NULL;
}

static TbAudioTrace *tracePtr(void) {
    return gControl ? (TbAudioTrace *)((uint8_t *)gControl + TB_AUDIO_TRACE_OFFSET) : NULL;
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
    if (gControl) return 0;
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
    gIn = (int16_t *)in;
    gControl = c;
    gHostTicksPerFrame = (Float64)c->ticks_per_frame_q32 / 4294967296.0;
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

static UInt32 latencyFrames(void) {
    return gControl ? gControl->lead_frames : 2u * TB_AUDIO_PERIOD_FRAMES;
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

static void startSrzlQueue(void);

static OSStatus Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host) {
    (void)d;
    gHost = host;
    pthread_mutex_lock(&gLock);
    const int connected = connectService();
    pthread_mutex_unlock(&gLock);
    os_log_error(OS_LOG_DEFAULT, "Tb128fuAudio: loaded, service %{public}s", connected ? "not connected" : "connected");
    TbAudioDiag *diag = diagPtr();
    if (diag) {
        diag->loads += 1u;
        diag->volume_milli = (UInt32)(gVolume * 1000.0f);
    }
    startSrzlQueue();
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

static void traceProp(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 kind, OSStatus r) {
    TbAudioTrace *tr = tracePtr();
    if (!tr) return;
    const UInt32 info = ((UInt32)o << 24) | ((a->mScope >> 24) << 16) | kind | (r ? 2u : 0u);
    const UInt32 n = tr->count < TB_AUDIO_TRACE_SLOTS ? tr->count : TB_AUDIO_TRACE_SLOTS;
    for (UInt32 i = 0; i < n; ++i) {
        if (tr->entry[i][0] == a->mSelector && tr->entry[i][1] == info) return;
    }
    if (n < TB_AUDIO_TRACE_SLOTS) {
        tr->entry[n][0] = a->mSelector;
        tr->entry[n][1] = info;
        tr->count = n + 1u;
    }
}

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out) {
    *out = (o == kVolume && (a->mSelector == kAudioLevelControlPropertyScalarValue ||
                             a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
           ((o == kOutStream || o == kInStream) &&
            (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat ||
             a->mSelector == kAudioStreamPropertyIsActive)) ||
           (o == kDevice && a->mSelector == kAudioDevicePropertyNominalSampleRate);
    return HasProperty(d, o, pid, a) ? 0 : kAudioHardwareUnknownPropertyError;
}

static const Float32 kMinDb = -36.0f;
static Float32 toDb(Float32 scalar) {
    const Float32 r = 1.0f - (scalar < 0.0f ? 0.0f : (scalar > 1.0f ? 1.0f : scalar));
    return kMinDb * r * r;
}
static Float32 toScalar(Float32 db) {
    return db <= kMinDb ? 0.0f : (db >= 0.0f ? 1.0f : 1.0f - sqrtf(db / kMinDb));
}
static Float32 outputGain(void) {
    return gVolume <= 0.0f ? 0.0f : powf(10.0f, toDb(gVolume) / 20.0f);
}

static OSStatus setPropertyImpl(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 size, const void *data) {
    if (o == kVolume && size >= sizeof(Float32) && data) {
        Float32 v = *(const Float32 *)data;
        if (!isfinite(v)) return kAudioHardwareIllegalOperationError;
        if (a->mSelector == kAudioLevelControlPropertyDecibelValue) v = toScalar(v);
        else if (a->mSelector != kAudioLevelControlPropertyScalarValue) return kAudioHardwareUnknownPropertyError;
        gVolume = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
        if (gControl) {
            __atomic_store_n(&gControl->volume_gain_q24, (uint32_t)(outputGain() * (Float32)(1u << 24)), __ATOMIC_RELEASE);
        }
        TbAudioDiag *diag = diagPtr();
        if (diag) {
            diag->volume_milli = (UInt32)(gVolume * 1000.0f);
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

static OSStatus SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o, pid_t pid, const AudioObjectPropertyAddress *a,
                                UInt32 qs, const void *q, UInt32 size, const void *data) {
    (void)d; (void)pid; (void)qs; (void)q;
    const OSStatus r = setPropertyImpl(o, a, size, data);
    traceProp(o, a, 1, r);
    return r;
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
        if (scope != kAudioObjectPropertyScopeInput) list[n++] = kVolume;
    }
    return n;
}

static OSStatus propertyData(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q,
                             UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = a->mSelector;
    if (o <= kVolume &&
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
        case kAudioDevicePropertyTransportType: REPLY(UInt32, kAudioDeviceTransportTypeThunderbolt);
        case kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, kDevice);
        case kAudioDevicePropertyClockDomain: REPLY(UInt32, 0);
        case kAudioDevicePropertyDeviceIsAlive: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, gIoUsers > 0 ? 1u : 0u);
        case kAudioDevicePropertyDeviceCanBeDefaultDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 1);
        case kAudioDevicePropertyLatency: REPLY(UInt32, latencyFrames());
        case kAudioDevicePropertySafetyOffset: REPLY(UInt32, latencyFrames() + 2u * TB_AUDIO_PERIOD_FRAMES);
        case kAudioDevicePropertyNominalSampleRate: REPLY(Float64, kRate);
        case kAudioDevicePropertyAvailableNominalSampleRates: REPLY(AudioValueRange, ((AudioValueRange){kRate, kRate}));
        case kAudioDevicePropertyIsHidden: REPLY(UInt32, 0);
        case kAudioDevicePropertyZeroTimeStampPeriod: REPLY(UInt32, kZeroPeriod);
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
            AudioObjectID list[3];
            const UInt32 n = listObjects(kDevice, a->mScope, list);
            UInt32 out = 0;
            for (UInt32 i = 0; i < n; ++i) {
                if (s == kAudioDevicePropertyStreams && list[i] == kVolume) continue;
                if (s == kAudioObjectPropertyControlList && list[i] != kVolume) continue;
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
    case kVolume:
        switch (s) {
        case kAudioObjectPropertyBaseClass: REPLY(AudioClassID, kAudioLevelControlClassID);
        case kAudioObjectPropertyClass: REPLY(AudioClassID, kAudioVolumeControlClassID);
        case kAudioObjectPropertyOwner: REPLY(AudioObjectID, kDevice);
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
        case kAudioControlPropertyElement: REPLY(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
        case kAudioLevelControlPropertyScalarValue: REPLY(Float32, gVolume);
        case kAudioLevelControlPropertyDecibelValue: REPLY(Float32, toDb(gVolume));
        case kAudioLevelControlPropertyDecibelRange: REPLY(AudioValueRange, ((AudioValueRange){kMinDb, 0.0}));
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toDb(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
            *(Float32 *)outData = toScalar(*(Float32 *)outData);
            *outDataSize = (UInt32)sizeof(Float32);
            return 0;
        default: return kAudioHardwareUnknownPropertyError;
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
    traceProp(o, a, 0, r);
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

// VirtualAudio.plugin HAL/throw tracer (arm64 iPadOS 17): records failing HAL calls (kind 4) and C++ throws (kind 8)
// into TbAudioTrace so [audio-trace] explains any route drop immediately.
static OSStatus (*gRealGet)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
static OSStatus (*gRealGetSize)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *);
static Boolean (*gRealHas)(AudioObjectID, const AudioObjectPropertyAddress *);
static void (*gRealThrow)(void *, void *, void (*)(void *));
static uintptr_t gVaBase;
static const struct mach_header_64 *gVaHeader;

static void traceTag(uint32_t tag, uint32_t obj, char sc, int err) {
    AudioObjectPropertyAddress a = {tag, (AudioObjectPropertyScope)((uint32_t)(unsigned char)sc << 24), 0};
    traceProp(obj, &a, 0, err ? -1 : 0);
}

// iPadOS 17.7.11 (21H461) MediaExperience 'srzl' repair (verified in PaganiAudio@3d570b76):
// MediaExperience installs its serialization listener ('srzl') once at the end of FigVAEndpointManagerCreate and ignores
// errors. If that write lands before VirtualAudio finishes deferred init, VirtualAudio rejects all subsequent route
// changes and keeps only its 6 special UIDs (volume HUD missing, CC slider dead, sets=0). Byte-check MXInitialize,
// VirtualAudio LC_UUID, and both listeners before installing 'srzl' and 'rwbu'.
static const struct {
    uint64_t initialize;
    uint8_t initialize_code[16];
    uint64_t va_plugin, serial_done;
    uint64_t serial_listener;
    uint8_t serial_code[32];
    uint64_t receiver_listener;
    uint8_t receiver_code[12];
    uint8_t va_uuid[16];
    uint64_t va_device_manager;
    uint32_t va_listener, va_filter;
} kMx21H461 = {
    .initialize = 0x19886ad24ull,
    .initialize_code = {0xe8, 0xa6, 0x2a, 0xf0, 0x08, 0xb9, 0x47, 0xf9, 0x1f, 0x05, 0x00, 0xb1, 0x41, 0x00, 0x00, 0x54},
    .va_plugin = 0x1edd49a7cull,
    .serial_done = 0x1edd49a4cull,
    .serial_listener = 0x1987aed74ull,
    .serial_code = {0xff, 0x43, 0x01, 0xd1, 0xf4, 0x4f, 0x03, 0xa9, 0xfd, 0x7b, 0x04, 0xa9, 0xfd, 0x03, 0x01, 0x91,
                    0xf3, 0x03, 0x00, 0xaa, 0x29, 0xf8, 0xfe, 0x97, 0xe5, 0x03, 0x00, 0xaa, 0xe8, 0x73, 0x29, 0xb0},
    .receiver_listener = 0x1987ff4e0ull,
    .receiver_code = {0xe0, 0x06, 0x00, 0xb0, 0x00, 0x04, 0x01, 0x91, 0xdd, 0xa3, 0x24, 0x14},
    .va_uuid = {0x23, 0xc2, 0xd0, 0x62, 0x74, 0xb1, 0x3e, 0x5b, 0x81, 0xab, 0x64, 0x5d, 0x16, 0x58, 0xd5, 0x73},
    .va_device_manager = 0x5ced90ull,
    .va_listener = 0x58u,
    .va_filter = 0x88u,
};

static int vaImageMatches(const struct mach_header_64 *h) {
    const struct load_command *lc = (const void *)(h + 1);
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd == LC_UUID) return !memcmp(((const struct uuid_command *)lc)->uuid, kMx21H461.va_uuid, 16);
    }
    return 0;
}

static uint32_t vaFilterMode(void) {
    const struct mach_header_64 *h = __atomic_load_n(&gVaHeader, __ATOMIC_ACQUIRE);
    if (!h || !vaImageMatches(h)) return 0;
    const uint64_t mgr = *(const volatile uint64_t *)((uintptr_t)h + (uintptr_t)kMx21H461.va_device_manager);
    const uint64_t lst = mgr ? *(const volatile uint64_t *)((uintptr_t)mgr + kMx21H461.va_listener) : 0;
    return lst ? (*(const volatile uint32_t *)((uintptr_t)lst + kMx21H461.va_filter) & 3u) : 0;
}

static atomic_int gSrzlDone;
static atomic_int gRouteProbed;
static void probeRouteOnce(void) {
    if (atomic_exchange(&gRouteProbed, 1)) return;
    const uintptr_t mask = ((uintptr_t)1 << 47) - 1u;
    typedef OSStatus (*HalGetFn)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
    typedef Boolean (*HalHasFn)(AudioObjectID, const AudioObjectPropertyAddress *);
    const HalGetFn halGetFn = (HalGetFn)((uintptr_t)dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyData") & mask);
    const HalHasFn halHasFn = (HalHasFn)((uintptr_t)dlsym(RTLD_DEFAULT, "AudioObjectHasProperty") & mask);
    if (!halGetFn || !halHasFn) return;
    AudioObjectID ids[32];
    UInt32 size = sizeof ids;
    const AudioObjectPropertyAddress devsAddr = {0x64657623u /* 'dev#' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    const uint32_t ndevs = halGetFn(1u, &devsAddr, 0, NULL, &size, ids) ? 0u : (size / (UInt32)sizeof(AudioObjectID));
    const AudioObjectPropertyAddress duidAddr = {0x64756964u /* 'duid' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    CFStringRef ourUid = CFSTR(kDeviceUID);
    AudioObjectID ours = kAudioObjectUnknown;
    AudioValueTranslation tr = {&ourUid, sizeof ourUid, &ours, sizeof ours};
    size = sizeof tr;
    if (halGetFn(1u, &duidAddr, 0, NULL, &size, &tr)) ours = kAudioObjectUnknown;
    CFStringRef vadUid = CFSTR("VirtualAudioDevice_Default");
    AudioObjectID vad = kAudioObjectUnknown;
    AudioValueTranslation tr2 = {&vadUid, sizeof vadUid, &vad, sizeof vad};
    size = sizeof tr2;
    if (halGetFn(1u, &duidAddr, 0, NULL, &size, &tr2)) vad = kAudioObjectUnknown;
    CFStringRef vaBid = CFSTR("com.apple.audio.CoreAudio.VirtualAudio");
    AudioObjectID va = kAudioObjectUnknown;
    AudioValueTranslation tr3 = {&vaBid, sizeof vaBid, &va, sizeof va};
    size = sizeof tr3;
    const AudioObjectPropertyAddress pibiAddr = {0x70696269u /* 'pibi' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    if (halGetFn(1u, &pibiAddr, 0, NULL, &size, &tr3)) va = kAudioObjectUnknown;
    char hog = '?';
    if (ours && ours != kAudioObjectUnknown) {
        pid_t owner = 0;
        size = sizeof owner;
        const AudioObjectPropertyAddress hogAddr = {0x6f696e6bu /* 'oink' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
        if (!halGetFn(ours, &hogAddr, 0, NULL, &size, &owner) && size == sizeof owner) {
            hog = (owner == getpid()) ? 'H' : (owner == -1 ? 'h' : 'x');
        }
    }
    int vold = 0;
    if (ours && ours != kAudioObjectUnknown) {
        const AudioObjectPropertyAddress voldAddr = {0x766f6c64u /* 'vold' */, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
        vold = halHasFn(ours, &voldAddr) ? 1 : 0;
    }
    UInt32 vcsp = 0;
    OSStatus vcspR = -1;
    if (vad && vad != kAudioObjectUnknown) {
        size = sizeof vcsp;
        const AudioObjectPropertyAddress vcspAddr = {0x76637370u /* 'vcsp' */, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
        vcspR = halGetFn(vad, &vcspAddr, 0, NULL, &size, &vcsp);
    }
    uint32_t conn = 0, hasPtbo = 0, active = 0;
    if (va && va != kAudioObjectUnknown) {
        CFTypeRef list = NULL;
        size = sizeof list;
        const AudioObjectPropertyAddress prtsAddr = {0x70727473u /* 'prts' */, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
        if (!halGetFn(va, &prtsAddr, 0, NULL, &size, &list) && list) {
            if (CFGetTypeID(list) == CFArrayGetTypeID()) {
                const CFIndex n = CFArrayGetCount(list);
                conn = (uint32_t)n;
                for (CFIndex k = 0; k < n && k < 16; ++k) {
                    CFNumberRef num = CFArrayGetValueAtIndex(list, k);
                    SInt32 port = 0;
                    UInt32 ptype = 0;
                    size = sizeof ptype;
                    const AudioObjectPropertyAddress ptypAddr = {0x70747970u /* 'ptyp' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
                    if (num && CFGetTypeID(num) == CFNumberGetTypeID() && CFNumberGetValue(num, kCFNumberSInt32Type, &port) && port &&
                        !halGetFn((AudioObjectID)port, &ptypAddr, 0, NULL, &size, &ptype) && ptype == 0x7074626fu /* 'ptbo' */) {
                        hasPtbo = 1;
                    }
                }
            }
            CFRelease(list);
        }
        CFTypeRef alist = NULL;
        size = sizeof alist;
        const AudioObjectPropertyAddress aprcAddr = {0x61707263u /* 'aprc' */, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
        if (!halGetFn(va, &aprcAddr, 0, NULL, &size, &alist) && alist) {
            if (CFGetTypeID(alist) == CFArrayGetTypeID()) {
                for (CFIndex i = 0; i < CFArrayGetCount(alist); ++i) {
                    CFDictionaryRef d = CFArrayGetValueAtIndex(alist, i);
                    if (!d || CFGetTypeID(d) != CFDictionaryGetTypeID()) continue;
                    CFStringRef uid = CFDictionaryGetValue(d, CFSTR("device UID"));
                    CFArrayRef ports = CFDictionaryGetValue(d, CFSTR("output ports"));
                    if (uid && CFGetTypeID(uid) == CFStringGetTypeID() && !CFStringCompare(uid, CFSTR("VirtualAudioDevice_Default"), 0) &&
                        ports && CFGetTypeID(ports) == CFArrayGetTypeID()) {
                        active = (uint32_t)CFArrayGetCount(ports);
                        break;
                    }
                }
            }
            CFRelease(alist);
        }
    }
    traceTag(0x50445600u /* 'PDV\0' */ | (uint32_t)((ndevs < 10 ? '0' + ndevs : '+')), (ours && ours != kAudioObjectUnknown) ? 1u : 0u, hog, vold ? 0 : 1);
    traceTag(0x50504300u /* 'PPC\0' */ | (uint32_t)((conn < 10 ? '0' + conn : '+')), active, hasPtbo ? 'T' : 't', (vcspR || !vcsp) ? 1 : 0);
    traceTag(0x50564300u /* 'PVC\0' */ | (uint32_t)('0' + (vcsp ? 1u : 0u)), (vad && vad != kAudioObjectUnknown) ? (vcsp & 0xffu) : 9u, vcspR ? 'E' : 'O', vcspR ? 1 : 0);
    if (va && va != kAudioObjectUnknown) {
        UInt32 rctx = 0, inpm = 0;
        size = sizeof rctx;
        const AudioObjectPropertyAddress rctxA = {0x72637478u /* 'rctx' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
        const OSStatus rr = halGetFn(va, &rctxA, 0, NULL, &size, &rctx);
        size = sizeof inpm;
        const AudioObjectPropertyAddress inpmA = {0x696e706du /* 'inpm' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
        const OSStatus ri = halGetFn(va, &inpmA, 0, NULL, &size, &inpm);
        traceTag(0x50524300u /* 'PRC\0' */ | (uint32_t)('0' + (rctx ? 1u : 0u)), rctx & 0xffu, rr ? 'E' : 'O', rr ? 1 : 0);
        traceTag(0x50494d00u /* 'PIM\0' */ | (uint32_t)('0' + (inpm ? 1u : 0u)), inpm & 0xffu, ri ? 'E' : 'O', ri ? 1 : 0);
    }
}
static void trySrzlRepair(void) {
    if (atomic_load(&gSrzlDone)) { probeRouteOnce(); return; }
    const uintptr_t mask = ((uintptr_t)1 << 47) - 1u;
    typedef OSStatus (*HalGetFn)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
    typedef OSStatus (*HalSetFn)(AudioObjectID, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, const void *);
    const HalGetFn halGetFn = (HalGetFn)((uintptr_t)dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyData") & mask);
    const HalSetFn halSetFn = (HalSetFn)((uintptr_t)dlsym(RTLD_DEFAULT, "AudioObjectSetPropertyData") & mask);
    const uintptr_t mxInit = (uintptr_t)dlsym(RTLD_DEFAULT, "MXInitialize") & mask;
    if (!halGetFn || !halSetFn || !mxInit) { traceTag(0x53525a3fu /* 'SRZ?' */, 0, 'n', 1); return; }
    if (memcmp((const void *)mxInit, kMx21H461.initialize_code, sizeof kMx21H461.initialize_code)) {
        atomic_store(&gSrzlDone, 1);
        traceTag(0x53525a55u /* 'SRZU' */, 0, 'x', 1);
        return;
    }
    const uintptr_t slide = mxInit - (uintptr_t)kMx21H461.initialize;
    CFStringRef bundleId = CFSTR("com.apple.audio.CoreAudio.VirtualAudio");
    AudioObjectID va = kAudioObjectUnknown;
    AudioValueTranslation tr = {&bundleId, sizeof bundleId, &va, sizeof va};
    UInt32 size = sizeof tr;
    const AudioObjectPropertyAddress pibi = {0x70696269u /* 'pibi' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    if (halGetFn(1u, &pibi, 0, NULL, &size, &tr) || !va || va == kAudioObjectUnknown) {
        traceTag(0x53525a57u /* 'SRZW' */, 0, 'v', 0);
        return;
    }
    uint64_t listener[2] = {0, 0};
    size = sizeof listener;
    const AudioObjectPropertyAddress srzlAddr = {0x73727a6cu /* 'srzl' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    if (halGetFn(va, &srzlAddr, 0, NULL, &size, listener) || size != sizeof listener) {
        traceTag(0x53525a57u /* 'SRZW' */, va & 0xffu, 'q', 1);
        return;
    }
    if (listener[0] || listener[1]) {
        atomic_store(&gSrzlDone, 1);
        traceTag(0x53525a50u /* 'SRZP' */, vaFilterMode(), 'o', 0);
        return;
    }
    uint32_t rctx = 0;
    size = sizeof rctx;
    const AudioObjectPropertyAddress rctxAddr = {0x72637478u /* 'rctx' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    const uint32_t vaPlug = *(const volatile uint32_t *)(slide + (uintptr_t)kMx21H461.va_plugin);
    const uint32_t serDone = *(const volatile uint32_t *)(slide + (uintptr_t)kMx21H461.serial_done) ||
                             *(const volatile uint32_t *)(slide + (uintptr_t)kMx21H461.serial_done + 4u);
    if (halGetFn(va, &rctxAddr, 0, NULL, &size, &rctx) || !rctx || !vaPlug || !serDone) {
        traceTag(0x53525a57u /* 'SRZW' */, vaFilterMode(), rctx ? 'm' : 'r', 0);
        return;
    }
    if (memcmp((const void *)(slide + (uintptr_t)kMx21H461.serial_listener), kMx21H461.serial_code, sizeof kMx21H461.serial_code) ||
        memcmp((const void *)(slide + (uintptr_t)kMx21H461.receiver_listener), kMx21H461.receiver_code, sizeof kMx21H461.receiver_code)) {
        atomic_store(&gSrzlDone, 1);
        traceTag(0x53525a52u /* 'SRZR' */, 0, 'c', 1);
        return;
    }
    const uint32_t fBefore = vaFilterMode();
    const AudioObjectPropertyAddress rwbuAddr = {0x72776275u /* 'rwbu' */, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    const uint64_t serVal[2] = {(uint64_t)(slide + (uintptr_t)kMx21H461.serial_listener), 0};
    const uint64_t rcvVal[2] = {(uint64_t)(slide + (uintptr_t)kMx21H461.receiver_listener), 0};
    const OSStatus r1 = halSetFn(va, &srzlAddr, 0, NULL, sizeof serVal, serVal);
    const OSStatus r2 = r1 ? 0 : halSetFn(va, &rwbuAddr, 0, NULL, sizeof rcvVal, rcvVal);
    const uint32_t fAfter = vaFilterMode();
    atomic_store(&gSrzlDone, 1);
    traceTag((!r1 && !r2) ? 0x53525a44u /* 'SRZD' */ : 0x53525a46u /* 'SRZF' */, (fBefore << 4) | fAfter, 'a', (r1 || r2) ? 1 : 0);
    os_log_error(OS_LOG_DEFAULT, "Tb128fuAudio: srzl repair r1=%d r2=%d filter %u->%u", (int)r1, (int)r2, fBefore, fAfter);
}

static void srzlRepairTimer(void *ctx) {
    (void)ctx;
    trySrzlRepair();
}

static void startSrzlQueue(void) {
    static atomic_int started;
    if (atomic_exchange(&started, 1)) return;
    dispatch_queue_t q = dispatch_queue_create("org.unixnu.tb128fu.audio.srzl", DISPATCH_QUEUE_SERIAL);
    if (!q) return;
    static const unsigned kDelays[] = {2, 4, 6, 8, 12, 20, 35, 60};
    for (unsigned i = 0; i < sizeof kDelays / sizeof kDelays[0]; ++i) {
        dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, (int64_t)kDelays[i] * (int64_t)NSEC_PER_SEC), q, NULL, srzlRepairTimer);
    }
}

static void noteCall(AudioObjectID o, const AudioObjectPropertyAddress *a, OSStatus r) {
    const AudioObjectPropertyAddress t = {a->mSelector, a->mScope, 0};
    traceProp(o & 0xffu, &t, 4, r ? r : 1);
}
static OSStatus hookGet(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size, void *data) {
    const OSStatus r = gRealGet(o, a, qs, q, size, data);
    if (r && o) noteCall(o, a, r);
    return r;
}
static OSStatus hookGetSize(AudioObjectID o, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *size) {
    const OSStatus r = gRealGetSize(o, a, qs, q, size);
    if (r && o) noteCall(o, a, r);
    return r;
}
static Boolean hookHas(AudioObjectID o, const AudioObjectPropertyAddress *a) {
    const Boolean r = gRealHas(o, a);
    if (!r && o) noteCall(o, a, 0);
    return r;
}
static void hookThrow(void *thrown, void *type, void (*destroy)(void *)) {
    const uintptr_t at = (uintptr_t)__builtin_return_address(0) - gVaBase;
    const UInt32 first = thrown ? *(const UInt32 *)thrown : 0;
    TbAudioTrace *tr = tracePtr();
    if (tr) {
        const UInt32 n = tr->count;
        if (n + 1u < TB_AUDIO_TRACE_SLOTS) {
            bool dup = false;
            for (UInt32 i = 0; i < n; ++i) {
                if (tr->entry[i][0] == (UInt32)at && tr->entry[i][1] == 8u) { dup = true; break; }
            }
            if (!dup) {
                tr->entry[n][0] = (UInt32)at;
                tr->entry[n][1] = 8u;
                tr->entry[n + 1u][0] = first;
                tr->entry[n + 1u][1] = 10u;
                tr->count = n + 2u;
            }
        }
    }
    __attribute__((musttail)) return gRealThrow(thrown, type, destroy);
}

static void rebindVa(const struct mach_header_64 *h, intptr_t slide) {
    const struct load_command *lc = (const void *)(h + 1);
    const struct segment_command_64 *linkedit = NULL;
    const struct symtab_command *symtab = NULL;
    const struct dysymtab_command *dysymtab = NULL;
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd == LC_SEGMENT_64 && !strcmp(((const struct segment_command_64 *)lc)->segname, SEG_LINKEDIT)) {
            linkedit = (const void *)lc;
        } else if (lc->cmd == LC_SYMTAB) {
            symtab = (const void *)lc;
        } else if (lc->cmd == LC_DYSYMTAB) {
            dysymtab = (const void *)lc;
        }
    }
    if (!linkedit || !symtab || !dysymtab) return;
    const uintptr_t base = (uintptr_t)slide + linkedit->vmaddr - linkedit->fileoff;
    const struct nlist_64 *syms = (const void *)(base + symtab->symoff);
    const char *strs = (const char *)(base + symtab->stroff);
    const uint32_t *indirect = (const void *)(base + dysymtab->indirectsymoff);
    static const char *const names[] = {"_AudioObjectGetPropertyData", "_AudioObjectGetPropertyDataSize", "_AudioObjectHasProperty", "___cxa_throw"};
    void *const hooks[] = {(void *)hookGet, (void *)hookGetSize, (void *)hookHas, (void *)hookThrow};
    void **const reals[] = {(void **)&gRealGet, (void **)&gRealGetSize, (void **)&gRealHas, (void **)&gRealThrow};
    lc = (const void *)(h + 1);
    for (uint32_t i = 0; i < h->ncmds; ++i, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
        if (lc->cmd != LC_SEGMENT_64) continue;
        const struct segment_command_64 *seg = (const void *)lc;
        const struct section_64 *sect = (const void *)(seg + 1);
        for (uint32_t s = 0; s < seg->nsects; ++s, ++sect) {
            const uint32_t type = sect->flags & SECTION_TYPE;
            if (type != S_NON_LAZY_SYMBOL_POINTERS && type != S_LAZY_SYMBOL_POINTERS) continue;
            void **slots = (void **)((uintptr_t)slide + sect->addr);
            for (uint64_t k = 0; k < sect->size / sizeof(void *); ++k) {
                const uint32_t index = indirect[sect->reserved1 + k];
                if (index & (INDIRECT_SYMBOL_ABS | INDIRECT_SYMBOL_LOCAL)) continue;
                const char *name = strs + syms[index].n_un.n_strx;
                for (unsigned n = 0; n < 4u; ++n) {
                    if (strcmp(name, names[n]) || slots[k] == hooks[n]) continue;
                    const uintptr_t page = (uintptr_t)&slots[k] & ~(uintptr_t)(getpagesize() - 1);
                    if (mprotect((void *)page, (size_t)getpagesize(), PROT_READ | PROT_WRITE) &&
                        vm_protect(mach_task_self(), page, (vm_size_t)getpagesize(), false,
                                   VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY)) {
                        continue;
                    }
                    if (!*reals[n]) *reals[n] = slots[k];
                    slots[k] = hooks[n];
                }
            }
        }
    }
}

static void imageAdded(const struct mach_header *h, intptr_t slide) {
    Dl_info info;
    if (h->magic != MH_MAGIC_64 || !dladdr(h, &info) || !info.dli_fname ||
        !strstr(info.dli_fname, "VirtualAudio.plugin/")) {
        return;
    }
    gVaBase = (uintptr_t)h;
    __atomic_store_n(&gVaHeader, (const struct mach_header_64 *)h, __ATOMIC_RELEASE);
    rebindVa((const struct mach_header_64 *)h, slide);
}
__attribute__((constructor)) static void watchAudioServer(void) {
    _dyld_register_func_for_add_image(imageAdded);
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
    const Float64 period = gHostTicksPerFrame * (Float64)kZeroPeriod;
    const uint64_t origin = anchor + (uint64_t)((Float64)gZeroOrigin * gHostTicksPerFrame);
    const uint64_t wraps = (now > origin && period > 0.0) ? (uint64_t)((Float64)(now - origin) / period) : 0ULL;
    *sampleTime = (Float64)(gZeroOrigin + wraps * (uint64_t)kZeroPeriod);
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

static inline int16_t toS16(Float32 v) {
    v *= 32767.0f;
    return (int16_t)(v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : v));
}

static OSStatus DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o, AudioObjectID stream, UInt32 client,
                              UInt32 op, UInt32 frames, const AudioServerPlugInIOCycleInfo *info,
                              void *main, void *secondary) {
    (void)d; (void)o; (void)client; (void)secondary;
    if (!gControl || !main) return 0;
    TbAudioDiag *diag = diagPtr();
    if (op == kAudioServerPlugInIOOperationWriteMix && stream == kOutStream && gOut) {
        const Float32 *src = (const Float32 *)main;
        uint64_t t = (uint64_t)info->mOutputTime.mSampleTime;
        const Float32 g = outputGain();
        __atomic_store_n(&gControl->volume_gain_q24, (uint32_t)(g * (Float32)(1u << 24)), __ATOMIC_RELEASE);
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
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            int16_t *dst = gOut + 2u * (t % TB_AUDIO_RING_FRAMES);
            dst[0] = toS16((Float32)dst[0] / 32767.0f + src[2u * i] * g);
            dst[1] = toS16((Float32)dst[1] / 32767.0f + src[2u * i + 1u] * g);
        }
        if (t > gControl->out_written) gControl->out_written = t;
        gControl->out_written_host = mach_absolute_time();
    } else if (op == kAudioServerPlugInIOOperationReadInput && stream == kInStream && gIn) {
        Float32 *dst = (Float32 *)main;
        uint64_t t = (uint64_t)info->mInputTime.mSampleTime;
        const uint64_t written = gControl->in_written;
        for (UInt32 i = 0; i < frames; ++i, ++t) {
            dst[i] = t < written ? (Float32)gIn[t % TB_AUDIO_RING_FRAMES] / 32768.0f : 0.0f;
        }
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
