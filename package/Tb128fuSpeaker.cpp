// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB128FU (SM6225 "khaje") physical quad-speaker audio backend:
//   1. 4x Awinic AW88266FCR SmartPA (PID 0x2013) on QUPv3 SE1 (0x4a84000 @0x34/0x35) and SE2 (0x4a88000 @0x34/0x35),
//      shared reset TLMM SOUTH GPIO 106 (0x0096a000), Music profile from stock aw882xx_pid_2013_acf.bin.
//   2. ADSP PIL boot from UFS "modem_a" FAT16 (/image/adsp.mdt + /image/adsp.b02..b33) into pil_adsp_region@0x53800000
//      (30 MiB) using RPM proxy rails (rwlc/rwlm = 0x180 via RpmGlink.cpp) and TrustZone PAS SMC (PAS ID 1).
//   3. SMEM (0x46000000) APPS<->ADSP private partition (TCSR hwlock 3 @ 0x00343000) + GLINK SMEM v1 ("apr_audio_svc",
//      APCS IPC 0x0f111008 bit 8).
//   4. LPI Pinctrl (0x0a7c0000) Primary TDM1 GPIO 6/7/8/9 -> func2, Apps SMMU (0x0c600000) Audio SID 0x1c1 bypass,
//      Q6AFE (0x9000, 4ch S32_LE @ 48 kHz / 6.144 MHz) -> Q6ADM (0x10314) -> Q6ASM (0x10be4) DMA playback loop.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "GeniI2c.h"
#include "GeniI2cBus.h"
#include "Aw88266.h"
#include "Fat16Ufs.h"
#include "AdspProto.h"
#include "Tb128fuSpeaker.h"

extern "C" {
char tb128fu_speaker_rows[2][140];
uint64_t ml_io_map(uint64_t phys_addr, uint64_t size);
boolean_t ml_set_interrupts_enabled(boolean_t enable);
void IOSleep(unsigned milliseconds);
void IODelay(unsigned microseconds);
int PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
extern uint64_t vm_first_phys, vm_last_phys;
int tb128fu_rpm_open(void);
int tb128fu_rpm_request(uint32_t set, uint32_t type, uint32_t id, uint32_t key, uint32_t value);
int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kGccBase = 0x01400000ULL;
constexpr uint64_t kGccVote = 0x01479000ULL;
constexpr uint64_t kGccQup = 0x0141f000ULL;
constexpr uint64_t kSe1Base = 0x04a84000ULL;
constexpr uint64_t kSe2Base = 0x04a88000ULL;
constexpr uint64_t kTlmmSe1 = 0x00504000ULL;   // WEST GPIO 4/5 (qup1)
constexpr uint64_t kTlmmSe2 = 0x00506000ULL;   // WEST GPIO 6/7 (qup2)
constexpr uint64_t kTlmmAwRst = 0x0096a000ULL; // SOUTH GPIO 106 (aw882xx reset-gpio)
constexpr uint64_t kLpiTlmm = 0x0a7c0000ULL;   // LPI Pinctrl (size 0x20000, stride 0x1000)
constexpr uint64_t kAppsSmmu = 0x0c600000ULL;  // Apps SMMU v500 (Audio SID 0x1c1 mask 0x0f)
constexpr uint64_t kSmemPhys = 0x46000000ULL;
constexpr uint64_t kSmemSize = 0x00200000ULL;
constexpr uint64_t kTcsrHwlock3 = 0x00343000ULL; // syscon@340000 + 3 * 0x1000
constexpr uint64_t kApcsIpc = 0x0f111000ULL;     // +0x8 doorbell, bit 8 = ADSP SMEM GLINK
constexpr uint64_t kAdspPhys = 0x53800000ULL;    // pil_adsp_region@53800000
constexpr uint64_t kAdspSize = 0x01e00000ULL;    // 30 MiB
constexpr uint32_t kAdspPasId = 1u;
constexpr uint32_t kRpmRwlc = 0x636c7772u;       // "rwlc" (vdd_lpi_cx)
constexpr uint32_t kRpmRwlm = 0x6d6c7772u;       // "rwlm" (vdd_lpi_mx)
constexpr uint32_t kRpmVlvl = 0x6c766c76u;       // "vlvl"

constexpr uint32_t kDmaPeriods = 4u;
constexpr uint32_t kPeriodFrames = 480u;         // 10 ms @ 48 kHz
constexpr uint32_t kPeriodBytes = kPeriodFrames * 4u * 4u; // 7680 B (4ch S32_LE)
constexpr uint32_t kDmaTotalBytes = 32768u;      // 4 * 8192 B (each period aligned to 8 KiB)
constexpr uint32_t kDmaSlotStride = 8192u;

struct ScmRes {
    int64_t a0;
    uint64_t a1;
};

constexpr uint64_t kScmPil(uint32_t cmd) { return 0x42000000u | (0x02u << 8) | cmd; }

uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
uint16_t le16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

void cleanToPoc(const void *p, size_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1u);
         a < reinterpret_cast<uintptr_t>(p) + len; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

// IRQ-masked TrustZone SMC loop matching GpuProbe.cpp (SM6225 takes high IRQ rates).
ScmRes scmCall(uint64_t fn, uint64_t arginfo, uint64_t p0, uint64_t p1, uint64_t p2) {
    const boolean_t was = ml_set_interrupts_enabled(FALSE);
    uint64_t first = fn, a6 = 0;
    ScmRes res = {-1000, 0};
    for (unsigned resume = 0, busy = 0; resume < 10000u; ) {
        register uint64_t x0 asm("x0") = first, x1 asm("x1") = arginfo, x2 asm("x2") = p0, x3 asm("x3") = p1;
        register uint64_t x4 asm("x4") = p2, x5 asm("x5") = 0, x6 asm("x6") = a6, x7 asm("x7") = 0;
        __asm__ volatile("smc #0"
                         : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                         :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        if (x0 == 1u) { first = 1u; a6 = x6; ++resume; continue; }
        if ((int64_t)x0 == -12 && busy++ < 20u) { first = fn; a6 = 0; IODelay(30000); continue; }
        res = ScmRes{(int64_t)x0, x1};
        break;
    }
    ml_set_interrupts_enabled(was);
    return res;
}

struct SpeakerState {
    IOLock *glinkLock = nullptr;
    volatile uint32_t *gccLow = nullptr, *gccVote = nullptr, *gccQup = nullptr;
    volatile uint32_t *se1 = nullptr, *se2 = nullptr;
    volatile uint32_t *tlmmSe1 = nullptr, *tlmmSe2 = nullptr, *tlmmRst = nullptr;
    volatile uint32_t *lpi = nullptr, *apcs = nullptr, *hwlock = nullptr, *smmu = nullptr;
    OSSharedPtr<IOMemoryMap> smemMap;
    uint8_t *smemVa = nullptr;
    IOBufferMemoryDescriptor *dmaDesc = nullptr;
    OSSharedPtr<IOMemoryMap> dmaWcMap;
    uint8_t *dmaVa = nullptr;
    uint64_t dmaPa = 0;

    Aw88266Quad aw = {};
    SmemPart smem = {};
    AdspGlink glink = {};

    int awStage = 0;
    int adspStage = 0;
    int adspErr = 0;
    uint32_t mdtSize = 0;
    uint32_t segsLoaded = 0;
    uint32_t smmuSlot = 0xffffffffu;
    uint16_t coppId = 0;
    uint32_t memMapHandle = 0;
    uint32_t aprToken = 1u;
    volatile bool replyGot = false;
    AprReply lastReply = {};

    volatile uint32_t ready = 0;
    volatile uint32_t streamActive = 0;
    volatile uint32_t targetVolMilli = 500u;
    volatile uint32_t targetMuted = 0u;
    volatile uint32_t volDirty = 0u;
    uint32_t pcmSeq = 0;
    uint32_t pcmSubmitted = 0;
    uint32_t pcmDone = 0;
    uint32_t pcmDropped = 0;
    int16_t stageBuf[kPeriodFrames * 2u] = {};
    uint32_t stageFrames = 0;
} g;

void updateRows(void) {
    snprintf(tb128fu_speaker_rows[0], sizeof tb128fu_speaker_rows[0],
             "[speaker] aw_st=%d found=%x start=%x pid=%04x/%04x/%04x/%04x sysst=%04x vol=%u/%u pcm=%u/%u/%u",
             g.awStage, g.aw.found_mask, g.aw.started_mask,
             g.aw.devs[0].pid, g.aw.devs[1].pid, g.aw.devs[2].pid, g.aw.devs[3].pid,
             g.aw.devs[0].sysst, g.aw.last_vol_step, g.aw.last_muted ? 1u : 0u,
             g.pcmSubmitted, g.pcmDone, g.pcmDropped);
    snprintf(tb128fu_speaker_rows[1], sizeof tb128fu_speaker_rows[1],
             "[adsp] st=%d err=%d mdt=%u seg=%u glk=%u/%u/%u tx=%u rx=%u copp=%x mh=%x smmu=%x",
             g.adspStage, g.adspErr, g.mdtSize, g.segsLoaded,
             g.glink.versioned ? 1u : 0u, g.glink.local_opened ? 1u : 0u, g.glink.remote_opened ? 1u : 0u,
             g.glink.tx_pkts, g.glink.rx_pkts, g.coppId, g.memMapHandle, g.smmuSlot);
}

// ==== GENI I2C 16-bit big-endian transport for AW88266FCR ====
uint32_t geniRead(void *ctx, uint32_t reg) { return *(volatile uint32_t *)((uintptr_t)ctx + reg); }
void geniWrite(void *ctx, uint32_t reg, uint32_t val) {
    *(volatile uint32_t *)((uintptr_t)ctx + reg) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}
void i2cDelayUs(unsigned us) {
    if (us >= 1000u) IOSleep((us + 999u) / 1000u);
    else if (us > 0u) IODelay(us);
}

bool ensureSeReady(unsigned se, volatile uint32_t *seBase, GeniI2c *bus, uint8_t addr) {
    GeniIo io = {geniRead, geniWrite, (void *)(uintptr_t)seBase};
    uint32_t cfg = 0;
    if (geni_i2c_prepare(bus, &io, addr, &cfg) == 0) return true;
    if (!(geniRead((void *)(uintptr_t)seBase, GENI_CLK_CFG) & 1u) ||
        !geniRead((void *)(uintptr_t)seBase, GENI_SCL_COUNTERS)) {
        geniWrite((void *)(uintptr_t)seBase, 0x7cu, 0u);
        geniWrite((void *)(uintptr_t)seBase, GENI_CLK_CFG, (2u << 4) | 1u);
        geniWrite((void *)(uintptr_t)seBase, GENI_SCL_COUNTERS, (7u << 20) | (10u << 10) | 24u);
        if (geni_i2c_prepare(bus, &io, addr, &cfg) == 0) return true;
    }
    (void)se;
    return false;
}

int awRead16(void *, uint8_t se, uint8_t addr, uint8_t reg, uint16_t *out) {
    volatile uint32_t *base = (se == 1u) ? g.se1 : (se == 2u ? g.se2 : nullptr);
    if (!base || !out) return -1;
    tb128fu_i2c_bus_lock(se);
    GeniI2c bus = {};
    int rc = -2;
    if (ensureSeReady(se, base, &bus, addr)) {
        uint8_t rx[2] = {0, 0};
        if (geni_i2c_start_read_buffer(&bus, &reg, 1u, rx, 2u) == 0) {
            int ev = GeniPending;
            for (unsigned i = 0; i < 60u && ev == GeniPending; ++i) {
                ev = geni_i2c_poll(&bus);
                if (ev == GeniPending) IODelay(200);
            }
            if (ev == GeniPending) {
                ev = geni_i2c_timeout(&bus);
                for (unsigned i = 0; i < 60u && ev == GeniPending; ++i) {
                    ev = geni_i2c_poll(&bus);
                    if (ev == GeniPending) IODelay(200);
                }
            }
            if (ev == GeniDone) {
                *out = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
                rc = 0;
            } else {
                geni_i2c_recover(&bus, i2cDelayUs);
                rc = -3;
            }
        }
    }
    tb128fu_i2c_bus_unlock(se);
    return rc;
}

int awWrite16(void *, uint8_t se, uint8_t addr, uint8_t reg, uint16_t val) {
    volatile uint32_t *base = (se == 1u) ? g.se1 : (se == 2u ? g.se2 : nullptr);
    if (!base) return -1;
    tb128fu_i2c_bus_lock(se);
    GeniI2c bus = {};
    int rc = -2;
    if (ensureSeReady(se, base, &bus, addr)) {
        const uint8_t tx[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xffu)};
        if (geni_i2c_start_write_bytes(&bus, tx, 3u) == 0) {
            int ev = GeniPending;
            for (unsigned i = 0; i < 60u && ev == GeniPending; ++i) {
                ev = geni_i2c_poll(&bus);
                if (ev == GeniPending) IODelay(200);
            }
            if (ev == GeniPending) {
                ev = geni_i2c_timeout(&bus);
                for (unsigned i = 0; i < 60u && ev == GeniPending; ++i) {
                    ev = geni_i2c_poll(&bus);
                    if (ev == GeniPending) IODelay(200);
                }
            }
            if (ev == GeniDone) rc = 0;
            else {
                geni_i2c_recover(&bus, i2cDelayUs);
                rc = -3;
            }
        }
    }
    tb128fu_i2c_bus_unlock(se);
    return rc;
}

void awSetReset(void *, bool high) {
    if (!g.tlmmRst) return;
    g.tlmmRst[1] = high ? 2u : 0u;
    g.tlmmRst[0] = (1u << 9) | (3u << 6); // gpio func 0, OE=1, 8 mA, no pull
    __asm__ volatile("dsb sy" ::: "memory");
}

void awDelayUs(void *, uint32_t us) {
    if (us >= 1000u) IOSleep((us + 999u) / 1000u);
    else if (us > 0u) IODelay(us);
}

// ==== SMEM hwlock 3 + GLINK doorbell + APR callback ====
void tcsrLock(void *) {
    if (!g.hwlock) return;
    for (unsigned i = 0; i < 100000u; ++i) {
        g.hwlock[0] = 1u;
        __asm__ volatile("dsb sy" ::: "memory");
        if (g.hwlock[0] == 1u) return;
        IODelay(1);
    }
}
void tcsrUnlock(void *) {
    if (!g.hwlock) return;
    __asm__ volatile("dsb sy" ::: "memory");
    g.hwlock[0] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}
void adspDoorbell(void *) {
    if (!g.apcs) return;
    __asm__ volatile("dsb sy" ::: "memory");
    g.apcs[0x8u / 4u] = (1u << 8); // APCS IPC bit 8 = ADSP SMEM GLINK
    __asm__ volatile("dsb sy" ::: "memory");
}
void onAprRx(void *, const uint8_t *data, uint32_t len) {
    AprReply r = {};
    if (!apr_parse_reply(data, len, &r)) return;
    if (r.opcode == ASM_DATA_EVENT_WRITE_DONE_V2) {
        g.pcmDone++;
        return;
    }
    g.lastReply = r;
    __asm__ volatile("dsb sy" ::: "memory");
    g.replyGot = true;
}

// ==== LPI TDM1 GPIO 6/7/8/9 -> func2 ====
void configLpiTdm1(bool active) {
    if (!g.lpi) return;
    static const uint32_t kPins[4] = {6u, 7u, 8u, 9u};
    for (uint32_t pin : kPins) {
        volatile uint32_t *cfg = &g.lpi[(pin * 0x1000u) / 4u];
        uint32_t v = *cfg & ~0x3ffu;
        if (active) v |= (2u << 2) | (3u << 6); // func2, 8 mA, no pull
        else v |= 1u;                           // gpio, 2 mA, pull-down
        *cfg = v;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

// ==== Apps SMMU Audio SID 0x1c1 (mask 0x0f) bypass ====
void configAudioSmmuBypass(void) {
    if (!g.smmu) return;
    const uint32_t idr0 = g.smmu[0x20u / 4u];
    const uint32_t groups = (idr0 & 0xffu) > 128u ? 128u : (idr0 & 0xffu);
    int freeSlot = -1;
    for (uint32_t i = 0; i < groups; ++i) {
        const uint32_t smr = g.smmu[(0x800u + 4u * i) / 4u];
        if (!(smr & 0x80000000u)) {
            if (freeSlot < 0) freeSlot = (int)i;
            continue;
        }
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        if (((smr ^ 0x1c1u) & 0x7fffu & ~mask) == 0u) {
            // Existing entry covers 0x1c1: switch S2CR to BYPASS (type 1)
            g.smmu[(0xc00u + 4u * i) / 4u] = (1u << 16);
            __asm__ volatile("dsb sy" ::: "memory");
            g.smmuSlot = 0x80000000u | i;
            return;
        }
    }
    if (freeSlot >= 0) {
        const uint32_t i = (uint32_t)freeSlot;
        g.smmu[(0xc00u + 4u * i) / 4u] = (1u << 16); // S2CR TYPE=1 (BYPASS)
        g.smmu[(0x800u + 4u * i) / 4u] = 0x80000000u | (0x0fu << 16) | 0x1c0u;
        __asm__ volatile("dsb sy" ::: "memory");
        g.smmuSlot = 0x40000000u | i;
    }
}

// ==== UFS FAT16 block callback for "modem_a" ====
struct ModemUfsCtx {
    uint32_t lun;
    uint64_t firstLba;
    uint64_t totalBlocks;
};
int modemRead4k(void *ctx, uint64_t rel_lba, uint32_t count, void *dst) {
    const ModemUfsCtx *m = static_cast<const ModemUfsCtx *>(ctx);
    if (!&native_ufs_part_read || rel_lba + count > m->totalBlocks) return -1;
    return native_ufs_part_read(m->lun, m->firstLba + rel_lba, count, dst) ? 0 : -2;
}

bool bootAdspFromModem(void) {
    auto fail = [&](int st, int err) { g.adspStage = -st; g.adspErr = err; updateRows(); return false; };
    g.adspStage = 1;
    if (!&native_ufs_part_find || !&native_ufs_part_read) return fail(1, -1);
    if (kAdspPhys + kAdspSize > vm_first_phys && kAdspPhys < vm_last_phys) return fail(1, -2);

    ModemUfsCtx mctx = {};
    if (!native_ufs_part_find("modem_a", &mctx.lun, &mctx.firstLba, &mctx.totalBlocks)) return fail(2, -1);

    Fat16Vol *vol = static_cast<Fat16Vol *>(IOMalloc(sizeof(Fat16Vol)));
    if (!vol) return fail(2, -12);
    Fat16BlockIo bio = {modemRead4k, &mctx};
    int rc = fat16_mount(vol, &bio);
    if (rc != 0) { IOFree(vol, sizeof(Fat16Vol)); return fail(3, rc); }

    Fat16Entry mdtEnt = {};
    rc = fat16_find(vol, "/image/adsp.mdt", &mdtEnt);
    if (rc != 0 || mdtEnt.size < 52u || mdtEnt.size > 65536u) {
        IOFree(vol, sizeof(Fat16Vol));
        return fail(4, rc ? rc : -2);
    }
    g.mdtSize = mdtEnt.size;
    const size_t metaBytes = (mdtEnt.size + 0xfffu) & ~0xfffu;
    IOBufferMemoryDescriptor *metaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | kIOMemoryPhysicallyContiguous,
        metaBytes, 0xFFFFF000ULL);
    if (!metaDesc || metaDesc->prepare() != kIOReturnSuccess) {
        if (metaDesc) metaDesc->release();
        IOFree(vol, sizeof(Fat16Vol));
        return fail(5, -12);
    }
    uint8_t *meta = static_cast<uint8_t *>(metaDesc->getBytesNoCopy());
    const uint64_t metaPa = metaDesc->getPhysicalSegment(0, nullptr);
    bzero(meta, metaBytes);
    size_t got = 0;
    rc = fat16_read_file(vol, &mdtEnt, meta, mdtEnt.size, &got);
    if (rc != 0 || got != mdtEnt.size || !metaPa || (metaPa >> 32)) {
        metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
        return fail(6, rc ? rc : -3);
    }
    cleanToPoc(meta, metaBytes);

    // Vote RPM LPI CX & MX proxy rails (0x180)
    g.adspStage = 7;
    if (tb128fu_rpm_open() == 0) {
        (void)tb128fu_rpm_request(0u, kRpmRwlc, 0u, kRpmVlvl, 0x180u);
        (void)tb128fu_rpm_request(0u, kRpmRwlm, 0u, kRpmVlvl, 0x180u);
    }

    // Check TZ PAS support & init_image(PAS=1, metaPa)
    g.adspStage = 8;
    ScmRes r = scmCall(kScmPil(0x07u), 1u, kAdspPasId, 0u, 0u);
    if (r.a0) { metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol)); return fail(8, (int)r.a0); }
    r = scmCall(kScmPil(0x01u), 2u | (2u << 6), kAdspPasId, metaPa, 0u);
    if (r.a0 || r.a1) { metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol)); return fail(9, (int)(r.a0 ? r.a0 : r.a1)); }

    // Parse ELF32 phdrs from adsp.mdt
    const uint32_t phoff = le32(meta + 28u);
    const unsigned phent = le16(meta + 42u), phnum = le16(meta + 44u);
    if (phent != 32u || phnum < 2u || phnum > 64u || phoff + (uint64_t)phnum * 32u > mdtEnt.size) {
        metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
        return fail(10, -2);
    }
    auto ph = [&](unsigned i, unsigned f) { return le32(meta + phoff + i * 32u + f * 4u); };
    uint64_t lo = ~0ULL, hi = 0;
    bool reloc = false;
    for (unsigned i = 0; i < phnum; ++i) {
        if (ph(i, 0) != 1u || ((ph(i, 6) >> 24) & 7u) == 2u || !ph(i, 5)) continue;
        if (ph(i, 6) & (1u << 27)) reloc = true;
        if (ph(i, 3) < lo) lo = ph(i, 3);
        const uint64_t end = ((uint64_t)ph(i, 3) + ph(i, 5) + 0xfffu) & ~0xfffu;
        if (end > hi) hi = end;
    }
    if (lo >= hi || hi - lo > kAdspSize) {
        metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
        return fail(10, -3);
    }
    if (reloc) {
        r = scmCall(kScmPil(0x02u), 3u, kAdspPasId, kAdspPhys, hi - lo);
        if (r.a0 || r.a1) { metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol)); return fail(11, (int)(r.a0 ? r.a0 : r.a1)); }
    }

    // Copy all PT_LOAD segments adsp.bXX into WC-mapped 0x53800000, then drop CPU mapping before auth_and_reset
    g.adspStage = 12;
    {
        IODeviceMemory *m = IODeviceMemory::withRange(kAdspPhys, kAdspSize);
        OSSharedPtr<IOMemoryMap> map;
        if (m) { map = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | kIOMapWriteCombineCache), OSNoRetain); m->release(); }
        if (!map) { metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol)); return fail(12, -12); }
        uint8_t *region = reinterpret_cast<uint8_t *>(map->getVirtualAddress());
        const uint64_t base = reloc ? lo : kAdspPhys;
        for (unsigned i = 0; i < phnum; ++i) {
            if (ph(i, 0) != 1u || ((ph(i, 6) >> 24) & 7u) == 2u || !ph(i, 5)) continue;
            const uint64_t at = (uint64_t)ph(i, 3) - base;
            const uint32_t fsz = ph(i, 4), msz = ph(i, 5);
            if (ph(i, 3) < base || at + msz > kAdspSize || fsz > msz) {
                metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
                return fail(12, -4);
            }
            if (fsz > 0u) {
                char segPath[32];
                snprintf(segPath, sizeof segPath, "/image/adsp.b%02u", i);
                Fat16Entry se = {};
                if (fat16_find(vol, segPath, &se) != 0 || se.size != fsz) {
                    metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
                    return fail(13, (int)i);
                }
                size_t sg = 0;
                if (fat16_read_file(vol, &se, region + at, fsz, &sg) != 0 || sg != fsz) {
                    metaDesc->complete(); metaDesc->release(); IOFree(vol, sizeof(Fat16Vol));
                    return fail(14, (int)i);
                }
            }
            if (msz > fsz) memset(region + at + fsz, 0, msz - fsz);
            g.segsLoaded++;
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }

    metaDesc->complete();
    metaDesc->release();
    IOFree(vol, sizeof(Fat16Vol));

    // Pre-allocate SMEM GLINK descriptor (478) & TX FIFO (479) BEFORE releasing ADSP from reset
    g.adspStage = 15;
    if (smem_find_partition(&g.smem, g.smemVa, kSmemSize, SMEM_HOST_ADSP, tcsrLock, tcsrUnlock, nullptr) != 0)
        return fail(15, -1);
    if (adsp_glink_init(&g.glink, &g.smem, adspDoorbell, onAprRx, nullptr) != 0)
        return fail(15, -2);

    // Release Hexagon ADSP from reset: qcom_scm_pas_auth_and_reset(1)
    g.adspStage = 16;
    r = scmCall(kScmPil(0x05u), 1u, kAdspPasId, 0u, 0u);
    if (r.a0 || r.a1) return fail(16, (int)(r.a0 ? r.a0 : r.a1));

    // Wait up to 4000 ms for ADSP to publish FIFO_1 (item 480) and finish GLINK version + "apr_audio_svc" open
    g.adspStage = 17;
    for (unsigned ms = 0; ms < 4000u; ms += 5u) {
        if (adsp_glink_attach_rx(&g.glink, &g.smem)) break;
        IOSleep(5);
    }
    if (!g.glink.rx_fifo) return fail(17, -60);

    (void)adsp_glink_send_version(&g.glink);
    for (unsigned ms = 0; ms < 2000u && !g.glink.versioned; ms += 2u) {
        (void)adsp_glink_poll(&g.glink);
        if (!g.glink.versioned) IOSleep(2);
    }
    if (!g.glink.versioned) return fail(18, -60);

    (void)adsp_glink_open_channel(&g.glink, "apr_audio_svc");
    for (unsigned ms = 0; ms < 3000u && (!g.glink.local_opened || !g.glink.remote_opened); ms += 2u) {
        (void)adsp_glink_poll(&g.glink);
        if (!g.glink.local_opened || !g.glink.remote_opened) IOSleep(2);
    }
    if (!g.glink.local_opened || !g.glink.remote_opened) return fail(19, -60);

    g.adspStage = 20;
    updateRows();
    return true;
}

bool sendAprSync(const uint8_t *pkt, uint32_t len, uint32_t expectOpcode, AprReply *outRep) {
    IOLockLock(g.glinkLock);
    g.replyGot = false;
    int rc = adsp_glink_send(&g.glink, pkt, len);
    if (rc == -2) {
        (void)adsp_glink_request_intent(&g.glink, 512u);
        for (unsigned ms = 0; ms < 500u && rc == -2; ms += 2u) {
            (void)adsp_glink_poll(&g.glink);
            rc = adsp_glink_send(&g.glink, pkt, len);
            if (rc == -2) IOSleep(2);
        }
    }
    if (rc != 0) { IOLockUnlock(g.glinkLock); return false; }

    for (unsigned ms = 0; ms < 1000u && !g.replyGot; ms += 2u) {
        (void)adsp_glink_poll(&g.glink);
        if (!g.replyGot) IOSleep(2);
    }
    const bool ok = g.replyGot && (expectOpcode == 0u || g.lastReply.opcode == expectOpcode);
    if (outRep && g.replyGot) *outRep = g.lastReply;
    IOLockUnlock(g.glinkLock);
    return ok;
}

bool bringupAudioPipeline(void) {
    auto fail = [&](int st, int err) { g.adspStage = -st; g.adspErr = err; updateRows(); return false; };
    configLpiTdm1(true);
    configAudioSmmuBypass();

    // Allocate 32 KiB physically contiguous < 4 GiB WC DMA ring for Q6ASM
    g.dmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | kIOMemoryPhysicallyContiguous,
        kDmaTotalBytes, 0xFFFFF000ULL);
    if (!g.dmaDesc || g.dmaDesc->prepare() != kIOReturnSuccess) return fail(21, -12);
    g.dmaPa = g.dmaDesc->getPhysicalSegment(0, nullptr);
    void *cachedVa = g.dmaDesc->getBytesNoCopy();
    if (!g.dmaPa || (g.dmaPa >> 32) || !cachedVa) return fail(21, -2);
    bzero(cachedVa, kDmaTotalBytes);
    cleanToPoc(cachedVa, kDmaTotalBytes);
    g.dmaWcMap = OSSharedPtr<IOMemoryMap>(
        g.dmaDesc->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache), OSNoRetain);
    g.dmaVa = g.dmaWcMap ? reinterpret_cast<uint8_t *>(g.dmaWcMap->getVirtualAddress())
                         : static_cast<uint8_t *>(cachedVa);

    uint8_t pkt[160];
    AprReply rep = {};

    // 1. Q6AFE Primary TDM1 clock 6.144 MHz -> TDM cfg -> slot map -> PORT_START (0x9000)
    g.adspStage = 22;
    uint32_t n = apr_build_afe_pri_tdm_clk(pkt, g.aprToken++, 6144000u, true);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(22, (int)rep.w1);

    n = apr_build_afe_pri_tdm_cfg(pkt, g.aprToken++);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(23, (int)rep.w1);

    n = apr_build_afe_pri_tdm_slot_map(pkt, g.aprToken++);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(24, (int)rep.w1);

    n = apr_build_afe_port_cmd(pkt, g.aprToken++, AFE_PORT_ID_PRIMARY_TDM_RX, AFE_PORT_CMD_DEVICE_START);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(25, (int)rep.w1);

    // 2. Primary TDM1 6.144 MHz BCLK is now live: start all detected AW88266FCR SmartPAs!
    g.awStage = 2;
    const uint32_t vol = __atomic_load_n(&g.targetVolMilli, __ATOMIC_ACQUIRE);
    const bool muted = __atomic_load_n(&g.targetMuted, __ATOMIC_ACQUIRE) != 0u;
    if (aw88266_start_all(&g.aw, vol, muted) > 0) g.awStage = 3;
    else g.awStage = -3;

    // 3. Q6ADM open (0x9000, 48kHz, 4ch, 32b, default topo 0x10314) + Q6ASM open write v3 + media fmt + matrix map
    g.adspStage = 26;
    n = apr_build_adm_open_v5(pkt, g.aprToken++, AFE_PORT_ID_PRIMARY_TDM_RX, 48000u, 4u, 32u);
    if (!sendAprSync(pkt, n, ADM_CMDRSP_DEVICE_OPEN_V5, &rep) || rep.w0 != 0u) return fail(26, (int)rep.w0);
    g.coppId = (uint16_t)(rep.w1 & 0xffffu);

    n = apr_build_asm_open_write_v3(pkt, g.aprToken++, 1u, 1u, 32u);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(27, (int)rep.w1);

    n = apr_build_asm_media_fmt_pcm(pkt, g.aprToken++, 1u, 1u, 48000u, 4u, 32u);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(28, (int)rep.w1);

    n = apr_build_adm_matrix_map_rx(pkt, g.aprToken++, 1u, g.coppId);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(29, (int)rep.w1);

    n = apr_build_asm_mem_map(pkt, g.aprToken++, g.dmaPa, kDmaTotalBytes);
    if (!sendAprSync(pkt, n, ASM_CMDRSP_SHARED_MEM_MAP, &rep) || rep.w0 == 0u) return fail(30, (int)rep.w0);
    g.memMapHandle = rep.w0;

    n = apr_build_asm_run_v2(pkt, g.aprToken++, 1u);
    if (!sendAprSync(pkt, n, APRV2_IBASIC_RSP_RESULT, &rep) || rep.w1 != 0u) return fail(31, (int)rep.w1);

    g.adspStage = 32;
    __atomic_store_n(&g.ready, 1u, __ATOMIC_RELEASE);
    updateRows();
    return true;
}

bool mapMmio(void) {
    g.gccLow = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccBase, 0x1000);
    g.gccVote = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccVote, 0x1000);
    g.gccQup = (volatile uint32_t *)(uintptr_t)ml_io_map(kGccQup, 0x1000);
    g.se1 = (volatile uint32_t *)(uintptr_t)ml_io_map(kSe1Base, 0x4000);
    g.se2 = (volatile uint32_t *)(uintptr_t)ml_io_map(kSe2Base, 0x4000);
    g.tlmmSe1 = (volatile uint32_t *)(uintptr_t)ml_io_map(kTlmmSe1, 0x2000);
    g.tlmmSe2 = (volatile uint32_t *)(uintptr_t)ml_io_map(kTlmmSe2, 0x2000);
    g.tlmmRst = (volatile uint32_t *)(uintptr_t)ml_io_map(kTlmmAwRst, 0x1000);
    g.lpi = (volatile uint32_t *)(uintptr_t)ml_io_map(kLpiTlmm, 0x20000);
    g.apcs = (volatile uint32_t *)(uintptr_t)ml_io_map(kApcsIpc, 0x1000);
    g.hwlock = (volatile uint32_t *)(uintptr_t)ml_io_map(kTcsrHwlock3, 0x1000);
    g.smmu = (volatile uint32_t *)(uintptr_t)ml_io_map(kAppsSmmu, 0x80000);
    IODeviceMemory *sm = IODeviceMemory::withRange(kSmemPhys, kSmemSize);
    if (sm) {
        g.smemMap = OSSharedPtr<IOMemoryMap>(sm->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
        sm->release();
    }
    g.smemVa = g.smemMap ? reinterpret_cast<uint8_t *>(g.smemMap->getVirtualAddress()) : nullptr;
    return g.gccLow && g.gccVote && g.gccQup && g.se1 && g.se2 && g.tlmmSe1 && g.tlmmSe2 &&
           g.tlmmRst && g.lpi && g.apcs && g.hwlock && g.smmu && g.smemVa;
}

void enableQupClocksAndPins(void) {
    g.gccVote[0] |= 1u;
    for (unsigned i = 0; i < 2000u && !(g.gccLow[0] & (1u << 31)); ++i) IOSleep(1);
    g.gccVote[3] |= 0x1fc0u;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t cfg = 1u << 2;
    g.tlmmSe1[0] = cfg; g.tlmmSe1[0x1000 / 4] = cfg;
    g.tlmmSe2[0] = cfg; g.tlmmSe2[0x1000 / 4] = cfg;
    __asm__ volatile("dsb sy" ::: "memory");
}

void speakerThread(void *, wait_result_t) {
    // Let NativeUfs, GpuProbe, RpmGlink, Battery, and Backlight finish initial setup cleanly.
    IOSleep(2000);
    g.glinkLock = IOLockAlloc();
    if (!g.glinkLock || !mapMmio()) {
        g.awStage = -1;
        g.adspStage = -1;
        updateRows();
        return;
    }
    enableQupClocksAndPins();

    // Phase 1: Probe & load Music profiles on all 4x AW88266FCR SmartPAs
    Aw88266Io awIo = {awRead16, awWrite16, awSetReset, awDelayUs, nullptr};
    const int found = aw88266_init_all(&g.aw, &awIo);
    g.awStage = found > 0 ? 1 : -2;
    IOLog("tb128fu speaker: AW88266 found=%d mask=%x pids=%04x/%04x/%04x/%04x\n",
          found, g.aw.found_mask, g.aw.devs[0].pid, g.aw.devs[1].pid, g.aw.devs[2].pid, g.aw.devs[3].pid);
    updateRows();

    // Phase 2: Boot ADSP from modem_a and open APR/Q6AFE/ADM/ASM playback pipeline
    if (bootAdspFromModem()) {
        (void)bringupAudioPipeline();
    }
    IOLog("tb128fu speaker: init done %s | %s\n", tb128fu_speaker_rows[0], tb128fu_speaker_rows[1]);

    // Phase 3: Background maintenance loop: poll GLINK RX + apply async AW88266 volume updates
    for (;;) {
        if (__atomic_exchange_n(&g.volDirty, 0u, __ATOMIC_ACQ_REL) && g.aw.started_mask) {
            const uint32_t v = __atomic_load_n(&g.targetVolMilli, __ATOMIC_ACQUIRE);
            const bool m = __atomic_load_n(&g.targetMuted, __ATOMIC_ACQUIRE) != 0u;
            (void)aw88266_set_volume_all(&g.aw, v, m);
            updateRows();
        }
        if (__atomic_load_n(&g.ready, __ATOMIC_ACQUIRE)) {
            IOLockLock(g.glinkLock);
            (void)adsp_glink_poll(&g.glink);
            IOLockUnlock(g.glinkLock);
        }
        IOSleep(50);
    }
}
}  // namespace

extern "C" void tb128fu_speaker_probe(void) {
    static bool started;
    if (started) return;
    unsigned enabled = 1u;
    if (PE_parse_boot_argn("tb128fu-speaker", &enabled, sizeof enabled) && !enabled) return;
    started = true;
    thread_t t = nullptr;
    if (kernel_thread_start(speakerThread, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
}

extern "C" bool tb128fu_speaker_is_ready(void) {
    return __atomic_load_n(&g.ready, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" void tb128fu_speaker_sync_volume(uint32_t vol_milli, bool muted) {
    const uint32_t m = muted ? 1u : 0u;
    if (__atomic_load_n(&g.targetVolMilli, __ATOMIC_RELAXED) == vol_milli &&
        __atomic_load_n(&g.targetMuted, __ATOMIC_RELAXED) == m) {
        return;
    }
    __atomic_store_n(&g.targetVolMilli, vol_milli, __ATOMIC_RELEASE);
    __atomic_store_n(&g.targetMuted, m, __ATOMIC_RELEASE);
    __atomic_store_n(&g.volDirty, 1u, __ATOMIC_RELEASE);
}

extern "C" void tb128fu_speaker_set_active(bool active) {
    __atomic_store_n(&g.streamActive, active ? 1u : 0u, __ATOMIC_RELEASE);
    if (!active) g.stageFrames = 0u;
}

extern "C" void tb128fu_speaker_feed_pcm(const int16_t *stereo_frames, uint32_t frame_count) {
    if (!stereo_frames || !frame_count || !__atomic_load_n(&g.ready, __ATOMIC_ACQUIRE) || !g.dmaVa) return;
    while (frame_count > 0u) {
        const uint32_t space = kPeriodFrames - g.stageFrames;
        const uint32_t take = frame_count < space ? frame_count : space;
        memcpy(g.stageBuf + g.stageFrames * 2u, stereo_frames, (size_t)take * 2u * sizeof(int16_t));
        g.stageFrames += take;
        stereo_frames += take * 2u;
        frame_count -= take;
        if (g.stageFrames < kPeriodFrames) break;

        const uint32_t slot = g.pcmSeq % kDmaPeriods;
        int32_t *dst = reinterpret_cast<int32_t *>(g.dmaVa + slot * kDmaSlotStride);
        adsp_expand_s16_2ch_to_s32_4ch(g.stageBuf, dst, kPeriodFrames);
        __asm__ volatile("dsb sy" ::: "memory");

        uint8_t pkt[56];
        const uint32_t n = apr_build_asm_write_v2(pkt, g.aprToken++, 1u, 1u,
                                                  g.dmaPa + (uint64_t)slot * kDmaSlotStride,
                                                  g.memMapHandle, kPeriodBytes, g.pcmSeq);
        IOLockLock(g.glinkLock);
        (void)adsp_glink_poll(&g.glink);
        int rc = adsp_glink_send(&g.glink, pkt, n);
        if (rc == -2) (void)adsp_glink_request_intent(&g.glink, 512u);
        if (rc == 0) g.pcmSubmitted++;
        else g.pcmDropped++;
        IOLockUnlock(g.glinkLock);

        g.pcmSeq++;
        g.stageFrames = 0u;
    }
    if ((g.pcmSubmitted & 63u) == 1u) updateRows();
}
