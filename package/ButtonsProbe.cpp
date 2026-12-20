// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU hard buttons, without a PMIC input driver: poll the PM6125 PON's RT status through the SPMI arbiter and the
// PMIC GPIO5 RT status through the same arbiter, then feed NativeHidInput's report 2 through its button sink.
//   PON KPDPWR_N_SET (PON_RT_STS 0x10 bit 0) = power key -> report 2 bit 1 (0x2)
//   PON RESIN_N_SET  (PON_RT_STS 0x10 bit 1) = volume down -> report 2 bit 3 (0x8)
//   PMIC GPIO5 (PPID 0xc4, PMIC_MPP_REG_RT_STS 0x10 bit 0, active low) = volume up -> report 2 bit 2 (0x4)
// The SPMI v5 arbiter layout and PON status come from BootResetCore.h / vendor qpnp-power-on.c and pinctrl-spmi-gpio.c.
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include "BootResetCore.h"

extern "C" {
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
void IOSleep(unsigned milliseconds);
}

#define TB_BUTTONS_SPMI_CORE 0x1c40000ULL
#define TB_BUTTONS_SPMI_CORE_SIZE 0x2000ULL
#define TB_BUTTONS_SPMI_CNFG 0x1c0a000ULL
#define TB_BUTTONS_SPMI_CNFG_SIZE 0x1000ULL
#define TB_BUTTONS_SPMI_OBSRVR 0x3e00000ULL
#define TB_BUTTONS_PON_PPID 0x008u
#define TB_BUTTONS_GPIO_PPID 0xc4u
#define TB_BUTTONS_RT_STS 0x10u
#define TB_BUTTONS_POLL_MS 20u

static volatile uint32_t *gCore, *gCnfg, *gPon, *gGpio;
static uintptr_t gSink, gSinkContext;

static int find_apid(uint32_t ppid) {
    if (!gCore || !gCnfg) return -1;
    const uint32_t version = gCore[0];
    const uint32_t apids = gCore[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V5_MIN || version >= BR_VERSION_V7_MIN || !apids || apids > BR_MAX_APIDS) return -1;
    int found = -1;
    int owner = -1;
    for (uint32_t i = 0; i < apids; ++i) {
        const uint32_t map = gCore[(BR_APID_MAP + 4 * i) / 4];
        if (!map || ((map >> 8) & 0xfffu) != ppid) continue;
        const int own = (int)(gCnfg[(BR_CNFG_OWNER + 4 * i) / 4] & 7u);
        if (found < 0 || own == 0) {
            found = (int)i;
            owner = own;
        }
    }
    (void)owner;
    return found;
}

static volatile uint32_t *map_observer(uint32_t apid) {
    const uint64_t phys = TB_BUTTONS_SPMI_OBSRVR + (uint64_t)BR_OBS_APID_STRIDE * (uint64_t)apid;   // EE 0
    const uint64_t base = phys & ~(uint64_t)0xfff;
    const uint64_t page = ml_io_map(base, 0x1000);
    if (!page) return nullptr;
    return (volatile uint32_t *)((uintptr_t)page + (uintptr_t)(phys - base));
}

static bool map_buttons(void) {
    if (gCore && gCnfg && gPon && gGpio) return true;
    gCore = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BUTTONS_SPMI_CORE, TB_BUTTONS_SPMI_CORE_SIZE);
    gCnfg = (volatile uint32_t *)(uintptr_t)ml_io_map(TB_BUTTONS_SPMI_CNFG, TB_BUTTONS_SPMI_CNFG_SIZE);
    if (!gCore || !gCnfg) return false;
    const int pon = find_apid(TB_BUTTONS_PON_PPID);
    const int gpio = find_apid(TB_BUTTONS_GPIO_PPID);
    if (pon < 0 || gpio < 0) return false;
    gPon = map_observer((uint32_t)pon);
    gGpio = map_observer((uint32_t)gpio);
    return gPon && gGpio;
}

static bool read_buttons(uint32_t *mask) {
    uint8_t pon = 0, gpio = 0;
    if (br_read8(gPon, TB_BUTTONS_RT_STS, &pon) || br_read8(gGpio, TB_BUTTONS_RT_STS, &gpio)) return false;
    uint32_t m = 0;
    if (pon & 0x1u) m |= 0x2u;                 // KPDPWR_N_SET -> power
    if (pon & 0x2u) m |= 0x8u;                 // RESIN_N_SET -> volume down
    if (!(gpio & 0x1u)) m |= 0x4u;             // PMIC GPIO5 active low -> volume up
    *mask = m;
    return true;
}

extern "C" void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    __atomic_store_n(&gSinkContext, (uintptr_t)context, __ATOMIC_RELEASE);
    __atomic_store_n(&gSink, (uintptr_t)sink, __ATOMIC_RELEASE);
}

static void buttons_thread(void *argument, int result) {
    (void)argument;
    (void)result;
    if (!map_buttons()) {
        IOLog("tb128fu buttons: SPMI arbiter/PON/GPIO5 map failed\n");
        return;
    }
    IOLog("tb128fu buttons: PON ppid %x and PMIC GPIO5 ppid %x ready\n", TB_BUTTONS_PON_PPID, TB_BUTTONS_GPIO_PPID);
    uint32_t raw = 0, stable = 0, last_sent = ~0u;
    unsigned stable_count = 0;
    bool have_raw = false, failure_logged = false;
    uintptr_t last_sink = 0, last_context = 0;
    for (;;) {
        uint32_t mask = 0;
        if (read_buttons(&mask)) {
            if (have_raw && mask == raw) {
                if (stable_count < 100u) ++stable_count;
            } else {
                raw = mask;
                stable_count = 0;
                have_raw = true;
            }
            if (stable_count >= 2u) stable = raw;
            failure_logged = false;
        } else if (!failure_logged) {
            failure_logged = true;
            IOLog("tb128fu buttons: SPMI read failed\n");
        }
        const uintptr_t sink = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
        const uintptr_t context = __atomic_load_n(&gSinkContext, __ATOMIC_ACQUIRE);
        if (sink && (sink != last_sink || context != last_context || stable != last_sent)) {
            ((void (*)(void *, uint32_t))sink)((void *)context, stable);
            IOLog("tb128fu buttons: mask %x\n", stable);
            last_sink = sink;
            last_context = context;
            last_sent = stable;
        }
        IOSleep(TB_BUTTONS_POLL_MS);
    }
}

extern "C" void tb128fu_buttons_probe(void) {
    static bool started;
    if (started) return;
    unsigned enabled = 1;
    if (PE_parse_boot_argn("tb128fu-buttons", &enabled, sizeof enabled) && !enabled) return;
    started = true;
    IOLog("tb128fu buttons: probe (PON power/vol-down, PMIC GPIO5 vol-up)\n");
    thread_t thread = nullptr;
    if (kernel_thread_start(buttons_thread, nullptr, &thread) == kIOReturnSuccess) thread_deallocate(thread);
    else IOLog("tb128fu buttons: thread start failed\n");
}
