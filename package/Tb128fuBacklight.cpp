// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU panel backlight: SGMICRO SGM37604A WLED driver on QUP WRAP0 SE2 I2C (0x04a88000, 7-bit address 0x36),
// hardware enable TLMM SOUTH GPIO 103 (0x00967000), SE2 SDA/SCL TLMM WEST GPIO 6/7 (0x00506000/0x00507000, func qup2 = 1).
//
// Verified against the tablet's live DTB (sgm37604a@36) and stock kernel disassembly (SGM37604A_set_backlight / SGM37604A_init):
//   0x00 Device ID
//   0x10 Enable Control (D0 DEV_EN, D4:1 LED4..LED1_EN; writing 0x00 turns boost + LEDs off while keeping I2C alive)
//   0x11 Brightness Control (D6:5 LED_MOD: 00 = I2C only, 01 = PWM only; D4 RAMP_EN; D3:0 = 0x5 reserved)
//   0x1A Brightness LSB (written FIRST: (level & 0x0F) | 0xF0)
//   0x19 Brightness MSB (written SECOND to latch: (level >> 4) & 0xFF, 12-bit 0..4095)
//   0x1B LED current limit, 0x1F Fault status
//
// Stock ABL/Android may leave reg 0x11 in PWM-only mode (0x35) for DCS CABC PWM. Switching reg 0x11 to I2C-only mode
// (preserving the reserved low nibble, e.g. 0x05) lets I2C 0x1A/0x19 control backlight directly without MDSS/DSI access.
//
// CoreBrightness (backboardd) discovers the built-in display backlight via backlight-control = true and
// IOObjectConformsTo(service, "AppleARMBacklight"). Because AppleARMPlatform already registers AppleARMBacklight,
// this service copies its vtable and overrides slot 7 (getMetaClass) to return AppleARMBacklight's metaclass, matching
// UniXNU-sheng's AppleARMBacklight.cpp pattern.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include "GeniI2c.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
void IOSleep(unsigned milliseconds);
void IODelay(unsigned microseconds);
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
void tb128fu_backlight_static_init(void) __asm__("__GLOBAL__sub_I_Tb128fuBacklight.cpp");
extern volatile uint32_t native_legacy_transfer_calls __attribute__((weak_import));

// [0] stage (1 mapped, 2 I2C ready, 3 published, 4 published as AppleARMBacklight, negative: failed step),
// [1] setProperties requests, [2] last hardware level written, [3] initial level read from SGM37604A,
// [4] initial (reg10 << 8) | reg11, [5] transfer errors, [6] last failed M_IRQ status,
// [7] SE2 config (proto << 24 | M_CLK_CFG), [8] initial (reg00 << 16) | (reg1b << 8) | reg1f,
// [9] last error code, [10] BL_EN disable writes ok, [11] BL_EN enable writes ok,
// [12] live blEnabled, [13] I2C timeouts, [14] displayOff state, [15] I2C transfers done.
volatile int32_t native_backlight_stats[16];
// [0] last requested level, [1] last fade ms, [2] request timer runs, [3] fades started.
volatile int32_t native_backlight_request[4];
}

namespace {
constexpr uint64_t kGccBase = 0x01400000ULL;
constexpr uint64_t kGccVote = 0x01479000ULL;
constexpr uint64_t kGccQup = 0x0141f000ULL;
constexpr uint64_t kTlmmSe2 = 0x00506000ULL;   // WEST tile GPIO 6 (SDA) & GPIO 7 (SCL)
constexpr uint64_t kTlmmEn = 0x00967000ULL;    // SOUTH tile GPIO 103 (sgm,platform-bklight-en-gpio)
constexpr uint64_t kSe2Base = 0x04a88000ULL;   // QUP WRAP0 SE2 I2C
constexpr uint64_t kSe2Size = 0x4000ULL;

constexpr uint8_t kSgmAddr = 0x36u;
constexpr uint8_t kRegDevId = 0x00u;
constexpr uint8_t kRegEnable = 0x10u;
constexpr uint8_t kRegBrtCtrl = 0x11u;
constexpr uint8_t kRegBrtMsb = 0x19u;
constexpr uint8_t kRegBrtLsb = 0x1Au;
constexpr uint8_t kRegLedCur = 0x1Bu;
constexpr uint8_t kRegFault = 0x1Fu;

constexpr uint32_t kMaxLevel = 4095u;
constexpr uint32_t kMinOnLevel = 16u;          // Stock SGM37604A driver clamps nonzero levels to >= 0x10
constexpr uint32_t kDefaultLevel = 2867u;      // ~70% fallback when handing off from PWM-only mode
constexpr uint32_t kMinNits = 2u;
constexpr uint32_t kMidNits = 140u;
constexpr uint32_t kMaxNits = 400u;

constexpr uint32_t kStepMs = 16u;
constexpr uint32_t kPollMs = 1u;
constexpr uint32_t kStepDeadlineMs = 25u;
constexpr uint32_t kWakePollMs = 20u;
constexpr uint32_t kWakeFramesNeeded = 2u;
constexpr uint32_t kWakeTimeoutMs = 500u;

volatile uint32_t *gGccLow, *gGccVote, *gGccQup, *gTlmmSe2, *gTlmmEn, *gSe2;
volatile uint64_t gRequest;
volatile uint32_t gDisplayOff;
volatile uint32_t gDisplayOn = 1u;
volatile uint32_t gWaking;
volatile uint32_t gWakeFrames;
volatile uint64_t gWakeAt;
IOTimerEventSource *volatile gDisplayTimer;
IOTimerEventSource *volatile gWakeTimer;

uint32_t geniRead(void *ctx, uint32_t reg) {
    return *(volatile uint32_t *)((uintptr_t)ctx + reg);
}

void geniWrite(void *ctx, uint32_t reg, uint32_t value) {
    *(volatile uint32_t *)((uintptr_t)ctx + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

void i2cDelayUs(unsigned us) {
    if (us > 0) IODelay(us);
}

void fail(int step, int error) {
    native_backlight_stats[9] = error;
    native_backlight_stats[0] = -step;
}

void bump(int index) {
    native_backlight_stats[index] = native_backlight_stats[index] + 1;
}

bool mapRegisters(void) {
    if (gGccLow && gGccVote && gGccQup && gTlmmSe2 && gTlmmEn && gSe2) return true;
    gGccLow = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccBase, 0x1000);
    gGccVote = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccVote, 0x1000);
    gGccQup = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccQup, 0x1000);
    gTlmmSe2 = (volatile uint32_t *)(uintptr_t)ml_io_map(kTlmmSe2, 0x2000);
    gTlmmEn = (volatile uint32_t *)(uintptr_t)ml_io_map(kTlmmEn, 0x1000);
    gSe2 = (volatile uint32_t *)(uintptr_t)ml_io_map(kSe2Base, kSe2Size);
    return gGccLow && gGccVote && gGccQup && gTlmmSe2 && gTlmmEn && gSe2;
}

void enableClocksAndPins(void) {
    // Vote GPLL0 and QUP WRAP0 + SE0/SE1/SE2 (0x7900c bits 6..12) so concurrent SE users never clear each other's bits.
    gGccVote[0] |= 1u;
    for (unsigned i = 0; i < 2000 && !(gGccLow[0] & (1u << 31)); ++i) IOSleep(1);
    gGccVote[3] |= 0x1fc0u;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t halts[] = {0x004u, 0x008u, 0x00cu, 0x014u, 0x3a4u};
    for (uint32_t off : halts) {
        if (gGccQup[off / 4] & (1u << 1)) continue;  // HW_CTL branch gates off when bus is idle
        for (unsigned i = 0; i < 2000 && (gGccQup[off / 4] & 0x80000000u); ++i) IOSleep(1);
    }
    // TLMM WEST GPIO 6/7 -> function qup2 = 1, 2 mA, pull none.
    const uint32_t i2cCfg = 1u << 2;
    gTlmmSe2[0] = i2cCfg;
    gTlmmSe2[0x1000 / 4] = i2cCfg;
    // TLMM SOUTH GPIO 103 (backlight HW enable): keep HIGH without glitching if ABL already configured it.
    const uint32_t enCtl = gTlmmEn[0];
    const uint32_t enIo = gTlmmEn[1];
    if ((enCtl & 0x3cu) != 0u || !(enCtl & (1u << 9)) || !(enIo & 2u)) {
        gTlmmEn[1] = 2u;
        gTlmmEn[0] = (1u << 9) | (3u << 6);  // gpio func 0, OE=1, 8 mA, pull none
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

int syncReadReg(GeniI2c *bus, uint8_t reg, uint8_t *out) {
    if (geni_i2c_start_read(bus, reg)) return -1;
    int event = GeniPending;
    for (unsigned i = 0; i < 100 && event == GeniPending; ++i) {
        event = geni_i2c_poll(bus);
        if (event == GeniPending) IOSleep(1);
    }
    if (event == GeniPending) {
        event = geni_i2c_timeout(bus);
        for (unsigned i = 0; i < 100 && event == GeniPending; ++i) {
            event = geni_i2c_poll(bus);
            if (event == GeniPending) IOSleep(1);
        }
    }
    if (event != GeniDone) {
        geni_i2c_recover(bus, i2cDelayUs);
        return -1;
    }
    *out = bus->data;
    return 0;
}

int syncWriteReg(GeniI2c *bus, uint8_t reg, uint8_t val) {
    if (geni_i2c_start_write(bus, reg, val)) return -1;
    int event = GeniPending;
    for (unsigned i = 0; i < 100 && event == GeniPending; ++i) {
        event = geni_i2c_poll(bus);
        if (event == GeniPending) IOSleep(1);
    }
    if (event == GeniPending) {
        event = geni_i2c_timeout(bus);
        for (unsigned i = 0; i < 100 && event == GeniPending; ++i) {
            event = geni_i2c_poll(bus);
            if (event == GeniPending) IOSleep(1);
        }
    }
    if (event != GeniDone) {
        geni_i2c_recover(bus, i2cDelayUs);
        return -1;
    }
    return 0;
}

uint32_t currentSwapFrames(bool &counted) {
    counted = (&native_legacy_transfer_calls != nullptr);
    return counted ? native_legacy_transfer_calls : 0u;
}
}  // namespace

class Tb128fuBacklight : public IOService {
    OSDeclareDefaultStructors(Tb128fuBacklight)
    enum Step : uint8_t {StepNone, StepWriteEnPre, StepWriteLsb, StepWriteMsb, StepWriteEnPost};
    GeniI2c bus = {};
    Step step = StepNone;
    uint8_t blEnBase = 0x1Fu;
    bool blEnabled = true;
    bool published = false;
    int32_t written = -1;
    uint32_t sending = 0;
    uint32_t sendingHw = 0;
    uint64_t deadline = 0;

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr;
    IOTimerEventSource *tick = nullptr;
    IOTimerEventSource *request = nullptr;
    IOTimerEventSource *displayTimer = nullptr;
    IOTimerEventSource *wakeTimer = nullptr;

    uint32_t level = kDefaultLevel;
    uint32_t from = kDefaultLevel;
    uint32_t to = kDefaultLevel;
    uint32_t target = kDefaultLevel;
    uint64_t fadeStart = 0;
    uint64_t fadePeriod = 0;

    static uint64_t now(void) {return mach_absolute_time();}
    static uint64_t afterMs(uint32_t ms) {
        uint64_t delta = 0;
        nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &delta);
        return now() + delta;
    }
    static uint32_t clampHwLevel(uint32_t v) {
        if (v == 0u) return 0u;
        if (v < kMinOnLevel) return kMinOnLevel;
        return v > kMaxLevel ? kMaxLevel : v;
    }

    void noteFailure(void) {
        bump(5);
        native_backlight_stats[6] = (int32_t)bus.error_status;
        native_backlight_stats[9] = (int32_t)bus.error;
        native_backlight_stats[13] = (int32_t)bus.timeouts;
    }

    void kick(void) {
        if (geni_i2c_busy(&bus)) return;
        if (written == (int32_t)target) {
            step = StepNone;
            return;
        }
        sending = target;
        sendingHw = clampHwLevel(sending);
        int rc = 0;
        if (sending > 0u && !blEnabled) {
            step = StepWriteEnPre;
            rc = geni_i2c_start_write(&bus, kRegEnable, blEnBase);
        } else {
            step = StepWriteLsb;
            rc = geni_i2c_start_write(&bus, kRegBrtLsb, (uint8_t)((sendingHw & 0x0Fu) | 0xF0u));
        }
        if (rc) {
            noteFailure();
            geni_i2c_recover(&bus, i2cDelayUs);
            step = StepNone;
            written = (int32_t)sending;
            return;
        }
        deadline = afterMs(kStepDeadlineMs);
    }

    void finished(int result) {
        const bool ok = (result == GeniDone);
        if (!ok) {
            noteFailure();
            geni_i2c_recover(&bus, i2cDelayUs);
        } else {
            bump(15);
        }
        int rc = 0;
        switch (step) {
        case StepWriteEnPre:
            if (ok) {
                blEnabled = true;
                bump(11);
                native_backlight_stats[12] = 1;
                step = StepWriteLsb;
                rc = geni_i2c_start_write(&bus, kRegBrtLsb, (uint8_t)((sendingHw & 0x0Fu) | 0xF0u));
                break;
            }
            written = (int32_t)sending;
            break;
        case StepWriteLsb:
            if (ok) {
                step = StepWriteMsb;
                rc = geni_i2c_start_write(&bus, kRegBrtMsb, (uint8_t)((sendingHw >> 4) & 0xFFu));
                break;
            }
            written = (int32_t)sending;
            break;
        case StepWriteMsb:
            written = (int32_t)sending;
            if (ok) native_backlight_stats[2] = (int32_t)sendingHw;
            if (ok && sending == 0u && target == 0u && blEnabled) {
                step = StepWriteEnPost;
                rc = geni_i2c_start_write(&bus, kRegEnable, 0x00u);
                break;
            }
            break;
        case StepWriteEnPost:
            if (ok) {
                blEnabled = false;
                bump(10);
                native_backlight_stats[12] = 0;
            }
            break;
        default:
            break;
        }
        if (rc) {
            noteFailure();
            geni_i2c_recover(&bus, i2cDelayUs);
            step = StepNone;
            written = (int32_t)sending;
        }
        if (geni_i2c_busy(&bus)) {
            deadline = afterMs(kStepDeadlineMs);
            return;
        }
        step = StepNone;
        kick();
    }

    void armTick(void) {
        if (!geni_i2c_busy(&bus)) {
            tick->cancelTimeout();
            return;
        }
        tick->setTimeoutMS(kPollMs);
    }

    void service(void) {
        if (geni_i2c_busy(&bus)) {
            const int result = geni_i2c_poll(&bus);
            if (result != GeniPending) {
                finished(result);
            } else if (now() >= deadline) {
                const int tres = geni_i2c_timeout(&bus);
                native_backlight_stats[13] = (int32_t)bus.timeouts;
                if (tres != GeniPending) finished(tres);
                else deadline = afterMs(kStepDeadlineMs);
            }
        }
        armTick();
    }

    void setLevel(uint32_t value) {
        const bool dark = (__atomic_load_n(&gDisplayOff, __ATOMIC_ACQUIRE) != 0u);
        native_backlight_stats[14] = dark ? 1 : 0;
        target = dark ? 0u : (value > kMaxLevel ? kMaxLevel : value);
        kick();
        armTick();
    }

    static void tickFired(OSObject *owner, IOTimerEventSource *) {
        if (Tb128fuBacklight *self = static_cast<Tb128fuBacklight *>(owner)) self->service();
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        Tb128fuBacklight *self = static_cast<Tb128fuBacklight *>(owner);
        if (!self) return;
        native_backlight_request[2] = native_backlight_request[2] + 1;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ull, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            native_backlight_request[3] = native_backlight_request[3] + 1;
            self->beginFade((uint32_t)((req >> 16) & 0xffffu), (uint32_t)(req & 0xffffu));
        }
    }

    static void displayFired(OSObject *owner, IOTimerEventSource *) {
        Tb128fuBacklight *self = static_cast<Tb128fuBacklight *>(owner);
        if (!self || !self->published) return;
        self->setLevel(self->level);
    }

    static void wakeFired(OSObject *owner, IOTimerEventSource *sender) {
        Tb128fuBacklight *self = static_cast<Tb128fuBacklight *>(owner);
        if (!self || !__atomic_load_n(&gWaking, __ATOMIC_ACQUIRE)) return;
        bool counted = false;
        const uint32_t frames = currentSwapFrames(counted);
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(now() - gWakeAt, &ns);
        const uint64_t ms = ns / NSEC_PER_MSEC;
        const uint32_t delta = (uint32_t)(frames - gWakeFrames);
        const bool ready = counted ? (delta >= kWakeFramesNeeded || ms >= kWakeTimeoutMs) : (ms >= 250u);
        if (!ready) {
            sender->setTimeoutMS(kWakePollMs);
            return;
        }
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        const bool displayOn = (__atomic_load_n(&gDisplayOn, __ATOMIC_ACQUIRE) != 0u);
        if (displayOn) __atomic_store_n(&gDisplayOff, 0u, __ATOMIC_RELEASE);
        IOLog("tb128fu backlight: %s after %llu ms (%u frames), level=%u\n",
              displayOn ? "display on" : "display still off", (unsigned long long)ms, delta, self->level);
        if (self->published) self->setLevel(self->level);
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        Tb128fuBacklight *self = static_cast<Tb128fuBacklight *>(owner);
        if (!self) return;
        const uint64_t elapsed = now() - self->fadeStart;
        uint32_t next = self->to;
        if (elapsed < self->fadePeriod) {
            next = (uint32_t)((int64_t)self->from +
                              ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->fadePeriod);
        }
        if (next != self->level) {
            self->level = next;
            self->setLevel(next);
        } else if (next == self->to) {
            self->setLevel(next);
        }
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }

    void beginFade(uint32_t goal, uint32_t milliseconds) {
        fade->cancelTimeout();
        from = level;
        to = goal > kMaxLevel ? kMaxLevel : goal;
        fadeStart = now();
        nanoseconds_to_absolutetime((uint64_t)milliseconds * NSEC_PER_MSEC, &fadePeriod);
        fadeStep(this, fade);
    }

    static uint32_t milliNitsForLevel(uint32_t value) {
        return (uint32_t)((uint64_t)value * kMaxNits * 1000ULL / kMaxLevel);
    }

    static uint32_t levelForNits(int32_t fixed) {
        if (fixed <= 0) return 0u;
        const uint64_t scale = (uint64_t)kMaxNits << 16;
        const uint64_t scaled = ((uint64_t)(uint32_t)fixed * kMaxLevel + scale / 2) / scale;
        return scaled < 1u ? 1u : (scaled > kMaxLevel ? kMaxLevel : (uint32_t)scaled);
    }

    void publish(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *milliNits = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(kMaxLevel, 32);
        OSNumber *current = OSNumber::withNumber(value, 32);
        OSNumber *minMilli = OSNumber::withNumber(kMinNits * 1000ULL, 32);
        OSNumber *maxMilli = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        OSNumber *currentMilli = OSNumber::withNumber(milliNitsForLevel(value), 32);
        if (brightness && milliNits && parameters && min && max && current && minMilli && maxMilli && currentMilli) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", current);
            milliNits->setObject("min", minMilli);
            milliNits->setObject("max", maxMilli);
            milliNits->setObject("value", currentMilli);
            parameters->setObject("brightness", brightness);
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(current);
        OSSafeReleaseNULL(minMilli);
        OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(currentMilli);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(milliNits);
        OSSafeReleaseNULL(parameters);
    }

    void publishCalibration(void) {
        const int32_t table[] = {(int32_t)(kMinNits << 16), (int32_t)(kMidNits << 16), (int32_t)(kMaxNits << 16)};
        if (OSData *marketing = OSData::withBytes(table, sizeof table)) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        if (OSData *lmax = OSData::withBytes(&table[2], sizeof table[2])) {
            setProperty("LmaxProduct", lmax);
            lmax->release();
        }
        const struct {const char *key; uint32_t nits;} products[] = {{"LminProduct", kMinNits}, {"LmidProduct", kMidNits}};
        for (const auto &product : products) {
            if (OSNumber *value = OSNumber::withNumber(product.nits, 32)) {
                setProperty(product.key, value);
                value->release();
            }
        }
        OSDictionary *calibration = OSDictionary::withCapacity(6);
        if (!calibration) return;
        const struct {const char *key; uint32_t nits;} fields[] = {
            {"lMinProduct", kMinNits << 16}, {"lMidProduct", kMidNits << 16}, {"lMaxProduct", kMaxNits << 16},
            {"lMinPanel", kMinNits << 16}, {"lMidPanel", kMidNits << 16}, {"lMaxPanel", kMaxNits << 16},
        };
        for (const auto &field : fields) {
            if (OSNumber *number = OSNumber::withNumber(field.nits, 32)) {
                calibration->setObject(field.key, number);
                number->release();
            }
        }
        setProperty("backlight-calibration-parameters", calibration);
        calibration->release();
    }

    static inline const OSMetaClass *gAppleClass = nullptr;
    static const OSMetaClass *appleMetaClass(const OSMetaClassBase *) {return gAppleClass;}
    bool impersonate(void) {
        enum {kSlots = 320, kGetMetaClass = 7};
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, *reinterpret_cast<uintptr_t **>(this), kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }

public:
    bool startBacklight(const GeniI2c &preparedBus, uint32_t initLevel, uint8_t enBase) {
        bus = preparedBus;
        blEnBase = enBase ? enBase : 0x1Fu;
        blEnabled = true;
        level = from = to = target = initLevel;
        written = (int32_t)initLevel;
        native_backlight_stats[2] = (int32_t)clampHwLevel(initLevel);
        native_backlight_stats[12] = 1;

        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &Tb128fuBacklight::fadeStep);
        tick = IOTimerEventSource::timerEventSource(this, &Tb128fuBacklight::tickFired);
        request = IOTimerEventSource::timerEventSource(this, &Tb128fuBacklight::requestFired);
        displayTimer = IOTimerEventSource::timerEventSource(this, &Tb128fuBacklight::displayFired);
        wakeTimer = IOTimerEventSource::timerEventSource(this, &Tb128fuBacklight::wakeFired);
        if (!loop || !fade || !tick || !request || !displayTimer || !wakeTimer) return false;
        if (loop->addEventSource(fade) || loop->addEventSource(tick) || loop->addEventSource(request) ||
            loop->addEventSource(displayTimer) || loop->addEventSource(wakeTimer)) return false;

        gDisplayTimer = displayTimer;
        gWakeTimer = wakeTimer;

        uint32_t control = 1;
        PE_parse_boot_argn("backlight-control", &control, sizeof control);
        bool impersonated = false;
        if (control == 1 && impersonate()) {
            impersonated = true;
            setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1;
            if (OSData *data = OSData::withBytes(&force, sizeof force)) {
                setProperty("force-brightness-control", data);
                data->release();
            }
        }
        publishCalibration();
        publish(level);
        published = true;
        registerService();
        native_backlight_stats[0] = impersonated ? 4 : 3;
        IOLog("tb128fu backlight: published stage=%d level=%u enBase=%02x\n",
              native_backlight_stats[0], level, blEnBase);
        if (__atomic_load_n(&gDisplayOff, __ATOMIC_ACQUIRE) != 0u) displayTimer->setTimeoutUS(1);
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
        if (!dictionary) return kIOReturnBadArgument;
        uint32_t goal = 0;
        uint64_t milliseconds = 0;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dictionary->getObject("brightness-nits"))) {
            const int32_t requestedNits = (int32_t)nits->unsigned32BitValue();
            goal = levelForNits(requestedNits);
        } else if (OSNumber *brightness = OSDynamicCast(OSNumber, dictionary->getObject("brightness"))) {
            OSNumber *fadePeriodObj = OSDynamicCast(OSNumber, dictionary->getObject("FadePeriod"));
            const int32_t requested = (int32_t)brightness->unsigned32BitValue();
            goal = requested < 0 ? 0u : ((uint32_t)requested > kMaxLevel ? kMaxLevel : (uint32_t)requested);
            milliseconds = fadePeriodObj ? ((uint64_t)fadePeriodObj->unsigned32BitValue() * 1000ULL) >> 16 : 0ULL;
            if (milliseconds > 5000ULL) milliseconds = 5000ULL;
        } else {
            return kIOReturnSuccess;
        }
        bump(1);
        native_backlight_request[0] = (int32_t)goal;
        native_backlight_request[1] = (int32_t)milliseconds;
        __atomic_store_n(&gRequest, (1ULL << 63) | ((uint64_t)goal << 16) | milliseconds, __ATOMIC_RELEASE);
        request->setTimeoutUS(1);
        publish(goal);
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Tb128fuBacklight, IOService)

static int loadBacklightClass(void) {
    static int state;
    if (state) return state > 0 ? 0 : state;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        state = -1;
        return state;
    }
    tb128fu_backlight_static_init();
    state = OSMetaClass::postModLoad(handle) ? -2 : 1;
    return state > 0 ? 0 : state;
}

static void backlightInitThread(void *, wait_result_t) {
    if (!mapRegisters()) {
        fail(1, -12);
        IOLog("tb128fu backlight: MMIO map failed\n");
        return;
    }
    native_backlight_stats[0] = 1;
    enableClocksAndPins();

    GeniI2c bus = {};
    const GeniIo io = {geniRead, geniWrite, (void *)(uintptr_t)gSe2};
    uint32_t config = 0;
    int rc = geni_i2c_prepare(&bus, &io, kSgmAddr, &config);
    if (rc && (!(geniRead((void *)(uintptr_t)gSe2, GENI_CLK_CFG) & 1u) ||
               !geniRead((void *)(uintptr_t)gSe2, GENI_SCL_COUNTERS))) {
        geniWrite((void *)(uintptr_t)gSe2, 0x7c, 0);
        geniWrite((void *)(uintptr_t)gSe2, GENI_CLK_CFG, (2u << 4) | 1u);
        geniWrite((void *)(uintptr_t)gSe2, GENI_SCL_COUNTERS, (7u << 20) | (10u << 10) | 24u);
        IOLog("tb128fu backlight: applied SE2 clock/timing fallback\n");
        rc = geni_i2c_prepare(&bus, &io, kSgmAddr, &config);
    }
    native_backlight_stats[7] = (int32_t)config;
    if (rc) {
        fail(2, rc);
        IOLog("tb128fu backlight: SE2 I2C prepare failed config=%08x fw=%08x clk=%08x scl=%08x\n", config,
              geniRead((void *)(uintptr_t)gSe2, GENI_FW_REVISION),
              geniRead((void *)(uintptr_t)gSe2, GENI_CLK_CFG),
              geniRead((void *)(uintptr_t)gSe2, GENI_SCL_COUNTERS));
        return;
    }
    native_backlight_stats[0] = 2;

    uint8_t devId = 0, reg10 = 0, reg11 = 0, reg19 = 0, reg1a = 0, reg1b = 0, reg1f = 0;
    int r0 = syncReadReg(&bus, kRegDevId, &devId);
    int r10 = syncReadReg(&bus, kRegEnable, &reg10);
    int r11 = syncReadReg(&bus, kRegBrtCtrl, &reg11);
    int r19 = syncReadReg(&bus, kRegBrtMsb, &reg19);
    int r1a = syncReadReg(&bus, kRegBrtLsb, &reg1a);
    int r1b = syncReadReg(&bus, kRegLedCur, &reg1b);
    int r1f = syncReadReg(&bus, kRegFault, &reg1f);
    if (r10 || r11 || r19 || r1a) {
        fail(3, (int)bus.error);
        native_backlight_stats[6] = (int32_t)bus.error_status;
        IOLog("tb128fu backlight: SGM37604A initial read failed rc=%d/%d/%d/%d err=%u status=%08x\n",
              r10, r11, r19, r1a, bus.error, bus.error_status);
        return;
    }
    (void)r0;
    (void)r1b;
    (void)r1f;
    const uint32_t readLevel = ((uint32_t)reg19 << 4) | (reg1a & 0x0Fu);
    native_backlight_stats[3] = (int32_t)readLevel;
    native_backlight_stats[4] = (int32_t)(((uint32_t)reg10 << 8) | reg11);
    native_backlight_stats[8] = (int32_t)(((uint32_t)devId << 16) | ((uint32_t)reg1b << 8) | reg1f);
    IOLog("tb128fu backlight: SGM37604A id=%02x en=%02x ctrl=%02x msb=%02x lsb=%02x cur=%02x flt=%02x level=%u\n",
          devId, reg10, reg11, reg19, reg1a, reg1b, reg1f, readLevel);

    const uint8_t blEnBase = (reg10 & 0x1Fu) ? (uint8_t)(reg10 & 0x1Fu) : 0x1Fu;
    const uint8_t brtCtrlI2c = (reg11 & 0x0Fu) ? (uint8_t)(reg11 & 0x0Fu) : 0x05u;  // LED_MOD=00 (I2C only), RAMP_EN=0
    uint32_t initLevel = readLevel;
    if ((reg11 & 0x60u) != 0u || initLevel < kMinOnLevel || initLevel > kMaxLevel) {
        initLevel = kDefaultLevel;
    }
    // Program target 12-bit I2C brightness BEFORE clearing PWM mode in reg 0x11 for a glitch-free handoff.
    if (syncWriteReg(&bus, kRegBrtLsb, (uint8_t)((initLevel & 0x0Fu) | 0xF0u)) ||
        syncWriteReg(&bus, kRegBrtMsb, (uint8_t)((initLevel >> 4) & 0xFFu)) ||
        syncWriteReg(&bus, kRegBrtCtrl, brtCtrlI2c) ||
        syncWriteReg(&bus, kRegEnable, blEnBase)) {
        fail(4, (int)bus.error);
        native_backlight_stats[6] = (int32_t)bus.error_status;
        IOLog("tb128fu backlight: SGM37604A I2C mode handoff failed err=%u status=%08x\n", bus.error, bus.error_status);
        return;
    }
    IOLog("tb128fu backlight: switched ctrl %02x->%02x en=%02x level=%u\n", reg11, brtCtrlI2c, blEnBase, initLevel);

    if (loadBacklightClass()) {
        fail(5, -2);
        IOLog("tb128fu backlight: class load failed\n");
        return;
    }
    Tb128fuBacklight *backlight = new Tb128fuBacklight;
    IOService *platform = IOService::getPlatform();
    if (!backlight || !platform || !backlight->init() || !backlight->attach(platform) ||
        !backlight->startBacklight(bus, initLevel, blEnBase)) {
        if (backlight) backlight->release();
        fail(6, -19);
        IOLog("tb128fu backlight: service start failed\n");
        return;
    }
    backlight->release();  // platform attachment retains it
}

extern "C" void tb128fu_backlight_display(bool on) {
    if (!on) {
        __atomic_store_n(&gDisplayOn, 0u, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&gDisplayOff, 1u, __ATOMIC_ACQ_REL)) return;
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        native_backlight_stats[14] = 1;
        IOLog("tb128fu backlight: display off, panel dark\n");
        if (IOTimerEventSource *timer = gDisplayTimer) timer->setTimeoutUS(1);
        return;
    }
    if (__atomic_load_n(&gDisplayOn, __ATOMIC_ACQUIRE)) return;
    if (__atomic_exchange_n(&gDisplayOn, 1u, __ATOMIC_ACQ_REL) || !__atomic_load_n(&gDisplayOff, __ATOMIC_ACQUIRE)) return;
    bool counted = false;
    gWakeFrames = currentSwapFrames(counted);
    gWakeAt = mach_absolute_time();
    __atomic_store_n(&gWaking, 1u, __ATOMIC_RELEASE);
    IOLog("tb128fu backlight: display on, waiting for frames\n");
    if (IOTimerEventSource *timer = gWakeTimer) {
        timer->setTimeoutMS(kWakePollMs);
    } else {
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayOff, 0u, __ATOMIC_RELEASE);
        native_backlight_stats[14] = 0;
        if (IOTimerEventSource *dt = gDisplayTimer) dt->setTimeoutUS(1);
    }
}

extern "C" void tb128fu_backlight_probe(void) {
    static bool started;
    if (started) return;
    unsigned enabled = 1;
    if (PE_parse_boot_argn("tb128fu-backlight", &enabled, sizeof enabled) && !enabled) return;
    started = true;
    IOLog("tb128fu backlight: probe, SE2 I2C 0x4a88000, SGM37604A@36\n");
    thread_t thread = nullptr;
    if (kernel_thread_start(backlightInitThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(7, -12);
}
