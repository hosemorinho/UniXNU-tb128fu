/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Awinic AW88266FCR (PID 0x2013) quad SmartPA driver implementation for TB128FU. */
#include "Aw88266.h"

typedef struct {
    uint8_t reg;
    uint16_t val;
} AwRegPair;

/* Decoded from stock aw882xx_pid_2013_acf.bin (dev0 Music profile, 39 register pairs).
 * Chips 1..3 differ only in regs 0x05, 0x06, and 0x07 (TDM slot & L/R channel select). */
static const AwRegPair kMusicBase[39] = {
    {0x26u, 0x0000u}, {0x03u, 0xffffu}, {0x04u, 0xb240u}, {0x05u, 0x600au},
    {0x06u, 0xd4e8u}, {0x07u, 0x3000u}, {0x08u, 0xadc1u}, {0x09u, 0x0030u},
    {0x0au, 0x01e0u}, {0x0bu, 0x1c64u}, {0x0cu, 0x001bu}, {0x0du, 0x4abbu},
    {0x0eu, 0x4500u}, {0x10u, 0x5700u}, {0x11u, 0x2101u}, {0x12u, 0x6003u},
    {0x38u, 0x002cu}, {0x51u, 0x00d8u}, {0x52u, 0x2ce8u}, {0x53u, 0x3f08u},
    {0x54u, 0x0202u}, {0x55u, 0x3024u}, {0x56u, 0x9491u}, {0x57u, 0x1105u},
    {0x58u, 0x9884u}, {0x60u, 0x9b19u}, {0x61u, 0x6b3bu}, {0x62u, 0xfd40u},
    {0x63u, 0x3067u}, {0x64u, 0xa008u}, {0x65u, 0x2abfu}, {0x66u, 0x460cu},
    {0x67u, 0xc989u}, {0x68u, 0x3541u}, {0x69u, 0x4db8u}, {0x6au, 0xd6f9u},
    {0x6bu, 0x7aceu}, {0x6cu, 0xec7cu}, {0x6du, 0x000cu},
};

static const struct {
    uint8_t se;
    uint8_t addr;
    uint16_t reg05;
    uint16_t reg06;
    uint16_t reg07;
} kBoardDevs[AW88266_NUM_DEVS] = {
    {1u, 0x34u, 0x600au, 0xd4e8u, 0x3000u}, /* dev 0: SE1 @0x34, Left,  TDM slot 0 */
    {1u, 0x35u, 0x600au, 0xd4e8u, 0x3111u}, /* dev 1: SE1 @0x35, Left,  TDM slot 1 */
    {2u, 0x34u, 0x700au, 0xd8e8u, 0x3222u}, /* dev 2: SE2 @0x34, Right, TDM slot 2 */
    {2u, 0x35u, 0x700au, 0xd8e8u, 0x3333u}, /* dev 3: SE2 @0x35, Right, TDM slot 3 */
};

/* Perceptual attenuation table (0.125 dB steps) at 17 evenly-spaced scalar points 0..1000 (step 62.5).
 * Index 0 (0%) = -90 dB (720); index 16 (100%) = -1.25 dB (10, matching stock ACF max volume). */
static const uint16_t kVolSteps[17] = {
    720u, 400u, 320u, 264u, 220u, 184u, 152u, 126u,
    102u,  82u,  66u,  52u,  40u,  30u,  22u,  15u, 10u
};

static int dev_read16(Aw88266Quad *q, Aw88266Dev *d, uint8_t reg, uint16_t *out) {
    return q->io.read16(q->io.ctx, d->se, d->addr, reg, out);
}

static int dev_write16(Aw88266Quad *q, Aw88266Dev *d, uint8_t reg, uint16_t val) {
    return q->io.write16(q->io.ctx, d->se, d->addr, reg, val);
}

static int dev_update_bits(Aw88266Quad *q, Aw88266Dev *d, uint8_t reg, uint16_t mask, uint16_t val) {
    uint16_t cur = 0;
    int rc = dev_read16(q, d, reg, &cur);
    if (rc != 0) return rc;
    uint16_t next = (uint16_t)((cur & (uint16_t)(~mask)) | (val & mask));
    if (next == cur) return 0;
    return dev_write16(q, d, reg, next);
}

static void delay_us(Aw88266Quad *q, uint32_t us) {
    if (q->io.delay_us && us > 0u) q->io.delay_us(q->io.ctx, us);
}

uint16_t aw88266_encode_volume(uint32_t step) {
    if (step > AW88266_MUTE_VOL_STEP) step = AW88266_MUTE_VOL_STEP;
    return (uint16_t)(((step / 48u) << 6) | (step % 48u));
}

uint32_t aw88266_milli_to_step(uint32_t vol_milli, bool muted) {
    if (muted || vol_milli == 0u) return AW88266_MUTE_VOL_STEP;
    if (vol_milli >= 1000u) return AW88266_MAX_SAFE_STEP;
    /* Scale 0..1000 onto 16 intervals (scaled by 16/1000 -> num = vol_milli * 16). */
    const uint32_t scaled = vol_milli * 16u;
    const uint32_t idx = scaled / 1000u;
    const uint32_t rem = scaled % 1000u;
    if (idx >= 16u) return AW88266_MAX_SAFE_STEP;
    const uint32_t a = kVolSteps[idx];
    const uint32_t b = kVolSteps[idx + 1u];
    const uint32_t step = a - ((a - b) * rem) / 1000u;
    return step < AW88266_MAX_SAFE_STEP ? AW88266_MAX_SAFE_STEP : step;
}

static int dev_set_vol_step(Aw88266Quad *q, Aw88266Dev *d, uint32_t step) {
    uint16_t cur = 0;
    int rc = dev_read16(q, d, AW88266_REG_SYSCTRL2, &cur);
    if (rc != 0) return rc;
    uint16_t enc = aw88266_encode_volume(step);
    return dev_write16(q, d, AW88266_REG_SYSCTRL2, (uint16_t)((cur & 0xfc00u) | (enc & 0x03ffu)));
}

static bool dev_wait_pll(Aw88266Quad *q, Aw88266Dev *d) {
    for (unsigned i = 0; i < 10u; ++i) {
        uint16_t st = 0;
        if (dev_read16(q, d, AW88266_REG_SYSST, &st) == 0) {
            d->sysst = st;
            if ((st & AW88266_PLL_CHECK) != 0u) return true;
        }
        delay_us(q, 2000u);
    }
    return false;
}

static int init_one(Aw88266Quad *q, Aw88266Dev *d) {
    uint16_t pid = 0;
    if (dev_read16(q, d, AW88266_REG_ID, &pid) != 0) return -1;
    d->pid = pid;
    if (pid != AW88266_PID) return -2;

    uint16_t ef = 0;
    if (dev_read16(q, d, AW88266_REG_EFVER, &ef) == 0) {
        const uint16_t hi = (uint16_t)((~((uint32_t)ef >> 13)) & 0x7u);
        d->efver_wa = !(((ef & 0x1c00u) == 0x1c00u) || (hi == 0u));
    }

    if (dev_write16(q, d, AW88266_REG_ID, 0x55aau) != 0) return -3;
    delay_us(q, 1000u);

    for (unsigned i = 0; i < (sizeof(kMusicBase) / sizeof(kMusicBase[0])); ++i) {
        const uint8_t reg = kMusicBase[i].reg;
        uint16_t val = kMusicBase[i].val;
        if (reg == AW88266_REG_SYSCTRL2) val = d->reg05_init;
        else if (reg == AW88266_REG_I2SCTRL) val = d->reg06_init;
        else if (reg == AW88266_REG_I2SCFG1) val = d->reg07_init;
        else if (reg == AW88266_REG_SYSCTRL) {
            /* Keep muted & powered down until Primary TDM1 BCLK is running. */
            val = (uint16_t)(val | AW88266_HMUTE_BIT | AW88266_AMPPD_BIT | AW88266_PWDN_BIT);
        }
        if (dev_write16(q, d, reg, val) != 0) return -4;
    }

    d->present = true;
    return 0;
}

int aw88266_init_all(Aw88266Quad *q, const Aw88266Io *io) {
    if (!q || !io || !io->read16 || !io->write16) return 0;
    q->io = *io;
    q->found_mask = 0u;
    q->started_mask = 0u;
    q->last_vol_step = AW88266_MUTE_VOL_STEP;
    q->last_muted = true;

    for (unsigned i = 0; i < AW88266_NUM_DEVS; ++i) {
        Aw88266Dev *d = &q->devs[i];
        d->se = kBoardDevs[i].se;
        d->addr = kBoardDevs[i].addr;
        d->pid = 0u;
        d->sysst = 0u;
        d->reg05_init = kBoardDevs[i].reg05;
        d->reg06_init = kBoardDevs[i].reg06;
        d->reg07_init = kBoardDevs[i].reg07;
        d->present = false;
        d->efver_wa = false;
        d->started = false;
    }

    if (q->io.set_reset_gpio) {
        q->io.set_reset_gpio(q->io.ctx, false);
        delay_us(q, 1000u);
        q->io.set_reset_gpio(q->io.ctx, true);
        delay_us(q, 2000u);
    }

    int count = 0;
    for (unsigned i = 0; i < AW88266_NUM_DEVS; ++i) {
        if (init_one(q, &q->devs[i]) == 0) {
            q->found_mask |= (1u << i);
            ++count;
        }
    }
    return count;
}

static int start_one(Aw88266Quad *q, Aw88266Dev *d, uint32_t step, bool muted) {
    if (!d->present) return -1;
    if (d->started) return 0;

    if (d->efver_wa) {
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, 0x0080u, 0x0000u);
        (void)dev_update_bits(q, d, AW88266_REG_EFVER_WA, 0x0030u, 0x0010u);
    }

    if (dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_PWDN_BIT, 0u) != 0) return -2;
    delay_us(q, 2000u);

    if (!dev_wait_pll(q, d)) {
        /* Fallback CCO_MUX recovery matching aw_device_start in audio_aw882xx.ko */
        uint16_t cco = 0;
        bool recovered = false;
        if (dev_read16(q, d, AW88266_REG_CCO_MUX, &cco) == 0 && (cco & 0x0004u) != 0u) {
            (void)dev_update_bits(q, d, AW88266_REG_CCO_MUX, 0x0004u, 0x0004u);
            const bool first_ok = dev_wait_pll(q, d);
            (void)dev_update_bits(q, d, AW88266_REG_CCO_MUX, 0x0004u, 0x0000u);
            if (first_ok) {
                delay_us(q, 2000u);
                recovered = dev_wait_pll(q, d);
            }
        }
        if (!recovered) {
            (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_PWDN_BIT, AW88266_PWDN_BIT);
            return -3;
        }
    }

    if (dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_AMPPD_BIT, 0u) != 0) return -4;
    delay_us(q, 1000u);

    bool sysst_ok = false;
    for (unsigned i = 0; i < 10u; ++i) {
        uint16_t st = 0;
        if (dev_read16(q, d, AW88266_REG_SYSST, &st) == 0) {
            d->sysst = st;
            if (((~(st & AW88266_SYSST_MASK)) & AW88266_SYSST_CHECK) == 0u) {
                sysst_ok = true;
                break;
            }
        }
        delay_us(q, 2000u);
    }
    if (!sysst_ok) {
        (void)dev_update_bits(q, d, AW88266_REG_I2SCTRL, AW88266_I2STXEN_BIT, 0u);
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_AMPPD_BIT | AW88266_PWDN_BIT,
                              AW88266_AMPPD_BIT | AW88266_PWDN_BIT);
        return -5;
    }

    if (d->efver_wa) {
        (void)dev_update_bits(q, d, AW88266_REG_EFVER_WA, 0x0030u, 0x0000u);
        delay_us(q, 5000u);
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, 0x0080u, 0x0000u);
    }

    (void)dev_update_bits(q, d, AW88266_REG_I2SCTRL, AW88266_I2STXEN_BIT, 0u);
    (void)dev_set_vol_step(q, d, step);
    (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_HMUTE_BIT,
                          (muted || step >= AW88266_MUTE_VOL_STEP) ? AW88266_HMUTE_BIT : 0u);

    uint16_t dummy = 0;
    (void)dev_read16(q, d, AW88266_REG_SYSINT, &dummy);
    (void)dev_write16(q, d, AW88266_REG_SYSINTM, 0xffffu);

    d->started = true;
    return 0;
}

int aw88266_start_all(Aw88266Quad *q, uint32_t vol_milli, bool muted) {
    if (!q) return 0;
    const uint32_t step = aw88266_milli_to_step(vol_milli, muted);
    q->last_vol_step = step;
    q->last_muted = muted;
    int count = 0;
    for (unsigned i = 0; i < AW88266_NUM_DEVS; ++i) {
        if (q->devs[i].present && start_one(q, &q->devs[i], step, muted) == 0) {
            q->started_mask |= (1u << i);
            ++count;
        }
    }
    return count;
}

void aw88266_stop_all(Aw88266Quad *q) {
    if (!q) return;
    for (unsigned i = 0; i < AW88266_NUM_DEVS; ++i) {
        Aw88266Dev *d = &q->devs[i];
        if (!d->started) continue;
        d->started = false;
        q->started_mask &= ~(1u << i);
        uint16_t dummy = 0;
        (void)dev_read16(q, d, AW88266_REG_SYSINT, &dummy);
        (void)dev_write16(q, d, AW88266_REG_SYSINTM, 0xffffu);
        (void)dev_set_vol_step(q, d, AW88266_MUTE_VOL_STEP);
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_HMUTE_BIT, AW88266_HMUTE_BIT);
        (void)dev_update_bits(q, d, AW88266_REG_I2SCTRL, AW88266_I2STXEN_BIT, 0u);
        delay_us(q, 1000u);
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_AMPPD_BIT, AW88266_AMPPD_BIT);
        (void)dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_PWDN_BIT, AW88266_PWDN_BIT);
    }
}

int aw88266_set_volume_all(Aw88266Quad *q, uint32_t vol_milli, bool muted) {
    if (!q) return -1;
    const uint32_t step = aw88266_milli_to_step(vol_milli, muted);
    const bool hard_mute = muted || step >= AW88266_MUTE_VOL_STEP;
    q->last_vol_step = step;
    q->last_muted = hard_mute;
    int err = 0;
    for (unsigned i = 0; i < AW88266_NUM_DEVS; ++i) {
        Aw88266Dev *d = &q->devs[i];
        if (!d->started) continue;
        if (dev_set_vol_step(q, d, step) != 0) err = -1;
        if (dev_update_bits(q, d, AW88266_REG_SYSCTRL, AW88266_HMUTE_BIT,
                            hard_mute ? AW88266_HMUTE_BIT : 0u) != 0) {
            err = -1;
        }
    }
    return err;
}
