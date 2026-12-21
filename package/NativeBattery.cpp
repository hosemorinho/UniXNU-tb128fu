// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU battery: TI bq27541 fuel gauge on QUP SE1 I2C (0x4a84000, 7-bit address 0x55), published as an IOPMPowerSource
// for powerd. Registers (Linux bq27xxx_battery.c bq27541_regs): StateOfCharge 0x2c (1 byte), Voltage 0x08 (2 bytes, mV),
// Temperature 0x06 (2 bytes, 0.1 K), Flags 0x0a (2 bytes: DSC bit 0, FC bit 9), DesignCapacity 0x3c (2 bytes, mAh).
// GeniI2c (sheng) drives the QUP I2C engine; the boot loader leaves the SE1 protocol firmware, clock and timing set.
// Started by LegacyDisplayProbe.cpp's late probe, so the service exists before launchd starts powerd. Reads run in a
// kernel thread and never wait in the late probe itself.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/IOPMPrivate.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include "GeniI2c.h"
#include "GeniI2cBus.h"

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
void IOSleep(unsigned milliseconds);
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
void native_battery_static_init(void) __asm__("__GLOBAL__sub_I_NativeBattery.cpp");
}

#define TB_BATTERY_SE_BASE 0x04a84000ULL
#define TB_BATTERY_SE_SIZE 0x4000ULL
#define TB_BATTERY_GCC_BASE 0x01400000ULL
#define TB_BATTERY_GCC_VOTE 0x01479000ULL
#define TB_BATTERY_GCC_QUP 0x0141f000ULL
#define TB_BATTERY_TLMM_BASE 0x00504000ULL
#define TB_BATTERY_I2C_ADDR 0x55
#define BAT_POLL_MS 5000u
#define BAT_TIME_UNKNOWN 0xffffu
#define BAT_DESIGN_FALLBACK 7700u

struct battery_sample {
    unsigned percent;
    unsigned design_mah;
    int voltage_mv;
    int temp_centi_c;
    unsigned flags;
    bool present, external, charging, full, temp_valid;
};

static volatile uint32_t *gGccLow, *gGccQup, *gGccVote, *gTlmm, *gSe;
static GeniI2c gI2c;
static bool gMapped, gReady, gPreparedLog;
static battery_sample gSample;

static uint32_t geni_read(void *ctx, uint32_t reg) {
    return *(volatile uint32_t *)((uintptr_t)ctx + reg);
}

static void geni_write(void *ctx, uint32_t reg, uint32_t value) {
    *(volatile uint32_t *)((uintptr_t)ctx + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void i2c_delay_us(unsigned us) {
    IOSleep(us >= 1000 ? (us + 999) / 1000 : 1);
}

static bool map_registers(void) {
    if (gMapped) return true;
    gGccLow = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BATTERY_GCC_BASE, 0x1000);
    gGccVote = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BATTERY_GCC_VOTE, 0x1000);
    gGccQup = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BATTERY_GCC_QUP, 0x1000);
    gTlmm = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BATTERY_TLMM_BASE, 0x2000);
    gSe = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BATTERY_SE_BASE, TB_BATTERY_SE_SIZE);
    if (!gGccLow || !gGccVote || !gGccQup || !gTlmm || !gSe) return false;
    gMapped = true;
    return true;
}

// Vote the QUP wrapper and SE1 branch, wait for the branch, and put GPIO4/5 in the qup1 function (deep grep: the SE1 I2C
// pin group is gpio4/gpio5, function qup1, 2 mA, no pull). The touch driver already votes the shared wrapper clocks.
static void enable_i2c(void) {
    if (!map_registers()) return;
    gGccVote[0] |= 1u;                      // GPLL0 enable (0x79000)
    for (unsigned i = 0; i < 2000 && !(gGccLow[0] & (1u << 31)); ++i) IOSleep(1);
    gGccVote[3] |= 0x1fc0u;                 // 0x7900c bits 6..12: wrapper AHB/core, SE0, SE1 and SE2
    for (unsigned i = 0; i < 2000 && (gGccQup[0x274 / 4] & 0x80000000u); ++i) IOSleep(1);
    for (unsigned i = 0; i < 2000 && (gGccQup[0x00c / 4] & 0x80000000u); ++i) IOSleep(1);
    for (unsigned i = 0; i < 2000 && (gGccQup[0x004 / 4] & 0x80000000u); ++i) IOSleep(1);
    for (unsigned i = 0; i < 2000 && (gGccQup[0x008 / 4] & 0x80000000u); ++i) IOSleep(1);
    const uint32_t cfg = 1u << 2;           // function qup1 = 1, drive code 0 (2 mA), pull none
    gTlmm[0] = cfg;
    gTlmm[0x1000 / 4] = cfg;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool battery_i2c_ready(void) {
    if (gReady) return true;
    if (!map_registers()) return false;
    enable_i2c();
    GeniIo io = {geni_read, geni_write, (void *)(uintptr_t)gSe};
    uint32_t config = 0;
    int rc = geni_i2c_prepare(&gI2c, &io, TB_BATTERY_I2C_ADDR, &config);
    if (rc && (!(geni_read((void *)(uintptr_t)gSe, GENI_CLK_CFG) & 1u) ||
               !geni_read((void *)(uintptr_t)gSe, GENI_SCL_COUNTERS))) {
        // The stock boot loader normally leaves SE1 configured. If it did not, use the vendor i2c-geni 400 kHz table
        // (SE_GENI_CLK_SEL at 0x7c, GENI_SER_M_CLK_CFG at 0x48, SCL counters at 0x278; source clock 19.2 MHz) and retry.
        geni_write((void *)(uintptr_t)gSe, 0x7c, 0);
        geni_write((void *)(uintptr_t)gSe, GENI_CLK_CFG, (2u << 4) | 1u);
        geni_write((void *)(uintptr_t)gSe, GENI_SCL_COUNTERS, (7u << 20) | (10u << 10) | 24u);
        IOLog("tb128fu battery: applied SE1 clock/timing fallback\n");
        rc = geni_i2c_prepare(&gI2c, &io, TB_BATTERY_I2C_ADDR, &config);
    }
    if (rc) {
        if (!gPreparedLog) {
            gPreparedLog = true;
            IOLog("tb128fu battery: I2C prepare failed config=%08x fw=%08x clk=%08x scl=%08x\n", config,
                  geni_read((void *)(uintptr_t)gSe, GENI_FW_REVISION), geni_read((void *)(uintptr_t)gSe, GENI_CLK_CFG),
                  geni_read((void *)(uintptr_t)gSe, GENI_SCL_COUNTERS));
        }
        return false;
    }
    gReady = true;
    gPreparedLog = false;
    IOLog("tb128fu battery: I2C ready config=%08x\n", config);
    return true;
}

static int read_reg(uint8_t reg, uint8_t *out, uint32_t length) {
    if (geni_i2c_start_read_buffer(&gI2c, &reg, 1, out, length)) return -1;
    int event = GeniPending;
    for (unsigned i = 0; i < 500 && event == GeniPending; ++i) {
        event = geni_i2c_poll(&gI2c);
        if (event == GeniPending) IOSleep(1);
    }
    if (event == GeniPending) {
        event = geni_i2c_timeout(&gI2c);
        for (unsigned i = 0; i < 500 && event == GeniPending; ++i) {
            event = geni_i2c_poll(&gI2c);
            if (event == GeniPending) IOSleep(1);
        }
    }
    if (event != GeniDone) {
        geni_i2c_recover(&gI2c, i2c_delay_us);
        return -1;
    }
    return 0;
}

static int read16(uint8_t reg, uint16_t *value) {
    uint8_t bytes[2] = {0, 0};
    if (read_reg(reg, bytes, 2)) return -1;
    *value = (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
    return 0;
}

static int read_battery(battery_sample *s) {
    uint8_t soc = 0;
    uint16_t voltage = 0, temperature = 0, flags = 0, design = 0;
    tb128fu_i2c_bus_lock(1u);
    int rc = 0;
    if (read_reg(0x2c, &soc, 1)) rc = -1;
    else if (read16(0x08, &voltage) || read16(0x06, &temperature) || read16(0x0a, &flags)) rc = -1;
    else if (read16(0x3c, &design)) design = 0;
    tb128fu_i2c_bus_unlock(1u);
    if (rc) return -1;
    *s = {};
    s->percent = soc > 100 ? 100 : soc;
    s->voltage_mv = (int)voltage;
    s->flags = flags;
    s->design_mah = (design >= 200 && design <= 20000) ? design : BAT_DESIGN_FALLBACK;
    s->temp_centi_c = (int)temperature * 10 - 27315;
    s->temp_valid = temperature >= 2000 && temperature <= 4000;
    const bool discharging = (flags & 1u) != 0;      // BQ27XXX_FLAG_DSC
    s->full = (flags & (1u << 9)) != 0;              // BQ27XXX_FLAG_FC
    s->external = !discharging;
    s->charging = s->external && !s->full;
    s->present = voltage >= 2500;
    return 0;
}

class NativeBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(NativeBattery)
    const OSSymbol *fFullyCharged = nullptr;
    const OSSymbol *fDesignCapacity = nullptr;
    const OSSymbol *fTemperature = nullptr;
    const OSSymbol *fTransport = nullptr;
    const OSSymbol *fType = nullptr;
    bool fPublished = false;
    bool fHasExternal = false;
    bool fExternal = false;
    void setNumber(const OSSymbol *key, long long value);
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void update(const battery_sample &sample);
};

OSDefineMetaClassAndStructors(NativeBattery, IOPMPowerSource)

static NativeBattery *gBattery;

void NativeBattery::setNumber(const OSSymbol *key, long long value) {
    OSNumber *number = OSNumber::withNumber((unsigned long long)value, 32);
    if (!number) return;
    setPSProperty(key, number);
    number->release();
}

void NativeBattery::update(const battery_sample &s) {
    setBatteryInstalled(s.present);
    setExternalConnected(s.external);
    setExternalChargeCapable(s.external);
    setIsCharging(s.charging);
    setCurrentCapacity(s.present ? s.percent : 0);
    setMaxCapacity(100);
    setVoltage(s.voltage_mv > 0 ? (unsigned)s.voltage_mv : 0);
    setAmperage(0);
    setAtWarnLevel(s.percent <= 20);
    setAtCriticalLevel(s.percent <= 5);
    setTimeRemaining(BAT_TIME_UNKNOWN);
    setNumber(fFullyCharged, s.full ? 1 : 0);
    setNumber(fDesignCapacity, s.design_mah);
    if (s.temp_valid) setNumber(fTemperature, s.temp_centi_c > 0 ? s.temp_centi_c : 0);
    setPSProperty(fTransport, const_cast<OSSymbol *>(fTransport));
    setPSProperty(fType, const_cast<OSSymbol *>(fType));
    if (OSDictionary *bdata = OSDictionary::withCapacity(3)) {
        const auto putNum = [&](const char *key, unsigned value) {
            OSNumber *number = OSNumber::withNumber((unsigned long long)value, 32);
            if (number) { bdata->setObject(key, number); number->release(); }
        };
        putNum("CycleCount", 0);
        putNum("PermanentFailureStatus", 0);
        putNum("StateOfCharge", s.percent);
        const OSSymbol *key = OSSymbol::withCString("BatteryData");
        if (key) { setPSProperty(key, bdata); key->release(); }
        bdata->release();
    }
    updateStatus();
    if (!fPublished) {
        fPublished = true;
        IOLog("tb128fu battery: published %u%% %d mV %d centi-C flags=%04x present=%d external=%d charging=%d full=%d\n",
              s.percent, s.voltage_mv, s.temp_valid ? s.temp_centi_c : 0, s.flags, s.present, s.external, s.charging, s.full);
    }
    if (!fHasExternal || fExternal != s.external) {
        IOPMrootDomain *domain = IOService::getPMRootDomain();
        if (domain) domain->receivePowerNotification(kIOPMSetACAdaptorConnected | (s.external ? kIOPMSetValue : 0));
        fHasExternal = true;
        fExternal = s.external;
    }
}

bool NativeBattery::start(IOService *provider) {
    if (!IOPMPowerSource::start(provider)) return false;
    fFullyCharged = OSSymbol::withCString("FullyCharged");
    fDesignCapacity = OSSymbol::withCString("DesignCapacity");
    fTemperature = OSSymbol::withCString("Temperature");
    fTransport = OSSymbol::withCString("Internal");
    fType = OSSymbol::withCString("InternalBattery");
    return fFullyCharged && fDesignCapacity && fTemperature && fTransport && fType;
}

void NativeBattery::stop(IOService *provider) {
    OSSafeReleaseNULL(fFullyCharged);
    OSSafeReleaseNULL(fDesignCapacity);
    OSSafeReleaseNULL(fTemperature);
    OSSafeReleaseNULL(fTransport);
    OSSafeReleaseNULL(fType);
    IOPMPowerSource::stop(provider);
}

static int load_class(void) {
    static int state;
    if (state) return state > 0 ? 0 : state;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        state = -1;
        return state;
    }
    native_battery_static_init();
    state = OSMetaClass::postModLoad(handle) ? -2 : 1;
    return state > 0 ? 0 : state;
}

static unsigned verify_match(NativeBattery *battery) {
    OSDictionary *matching = IOService::serviceMatching("IOPMPowerSource");
    IOService *found = matching ? IOService::copyMatchingService(matching) : nullptr;
    unsigned result = found == battery ? 1u : (found ? 2u : 0u);
    if (found) found->release();
    OSSafeReleaseNULL(matching);
    return result;
}

static bool attach_battery(const battery_sample &sample) {
    if (load_class()) return false;
    NativeBattery *battery = new NativeBattery;
    if (!battery) return false;
    if (!battery->init()) {
        battery->release();
        return false;
    }
    IOService *domain = IOService::getPMRootDomain();
    if (!domain || !battery->attach(domain) || !battery->start(domain)) {
        battery->release();
        return false;
    }
    battery->setName("NativeBattery");
    battery->update(sample);
    battery->registerService(kIOServiceSynchronous);
    battery->retain();
    gBattery = battery;
    IOLog("tb128fu battery: IOPMPowerSource match %u\n", verify_match(battery));
    return true;
}

static void battery_thread(void *argument, int result) {
    (void)argument;
    (void)result;
    unsigned seconds = 0;
    bool failure_logged = false;
    bool first = true;
    for (;;) {
        if (!battery_i2c_ready()) {
            if (!failure_logged) {
                failure_logged = true;
                IOLog("tb128fu battery: I2C not ready, retrying\n");
            }
            IOSleep(BAT_POLL_MS);
            seconds += BAT_POLL_MS / 1000;
            continue;
        }
        battery_sample sample = {};
        if (read_battery(&sample)) {
            if (!failure_logged) {
                failure_logged = true;
                IOLog("tb128fu battery: gauge read failed error=%u status=%08x\n", gI2c.error, gI2c.error_status);
            }
            IOSleep(BAT_POLL_MS);
            seconds += BAT_POLL_MS / 1000;
            continue;
        }
        failure_logged = false;
        const bool changed = first || sample.percent != gSample.percent || sample.voltage_mv != gSample.voltage_mv ||
                             sample.temp_centi_c != gSample.temp_centi_c || sample.temp_valid != gSample.temp_valid ||
                             sample.flags != gSample.flags || sample.present != gSample.present ||
                             sample.external != gSample.external || sample.charging != gSample.charging ||
                             sample.full != gSample.full;
        first = false;
        if (!gBattery) {
            if (!attach_battery(sample)) {
                IOSleep(BAT_POLL_MS);
                seconds += BAT_POLL_MS / 1000;
                continue;
            }
        } else if (changed || seconds % 60u == 0) {
            gBattery->update(sample);
        }
        if (changed) {
            IOLog("tb128fu battery: %u%% %d mV temp=%d centi-C flags=%04x present=%d external=%d charging=%d full=%d\n",
                  sample.percent, sample.voltage_mv, sample.temp_valid ? sample.temp_centi_c : 0, sample.flags,
                  sample.present, sample.external, sample.charging, sample.full);
        }
        gSample = sample;
        IOSleep(BAT_POLL_MS);
        seconds += BAT_POLL_MS / 1000;
    }
}

extern "C" void tb128fu_battery_probe(void) {
    static bool started;
    if (started) return;
    unsigned enabled = 1;
    if (PE_parse_boot_argn("tb128fu-battery", &enabled, sizeof enabled) && !enabled) return;
    started = true;
    IOLog("tb128fu battery: probe, SE1 I2C 0x4a84000, bq27541@55\n");
    thread_t thread = nullptr;
    if (kernel_thread_start(battery_thread, nullptr, &thread) == kIOReturnSuccess) thread_deallocate(thread);
    else IOLog("tb128fu battery: thread start failed\n");
}
