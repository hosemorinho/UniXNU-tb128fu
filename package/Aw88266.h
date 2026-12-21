/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Awinic AW88266FCR (PID 0x2013) quad SmartPA driver for Lenovo TB128FU (SM6225).
 * Hardware topology & Music profile registers decoded from stock vendor audio_aw882xx.ko
 * and aw882xx_pid_2013_acf.bin (project M10, 4-slot 32-bit Primary TDM1 at 48 kHz / 6.144 MHz).
 *
 * Pure C with callback I/O so the full state machine and register sequences are host-testable.
 */
#ifndef TB128FU_AW88266_H
#define TB128FU_AW88266_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AW88266_NUM_DEVS        4u
#define AW88266_PID             0x2013u
#define AW88266_RESET_GPIO      106u    /* Shared TLMM GPIO 106 (0x6a) */

#define AW88266_REG_ID          0x00u   /* Read: 0x2013; Write 0x55aa: soft reset */
#define AW88266_REG_SYSST       0x01u
#define AW88266_REG_SYSINT      0x02u
#define AW88266_REG_SYSINTM     0x03u
#define AW88266_REG_SYSCTRL     0x04u   /* bit0=PWDN, bit1=AMPPD, bit7=EFVER_WA, bit8=HMUTE */
#define AW88266_REG_SYSCTRL2    0x05u   /* bits[9:0]=VOL (0.125dB), bit12=RX_SLOT_HI */
#define AW88266_REG_I2SCTRL     0x06u   /* bits[11:10]=CHSEL, bit14=I2STXEN */
#define AW88266_REG_I2SCFG1     0x07u   /* TDM slot selection */
#define AW88266_REG_CCO_MUX     0x55u   /* bit2=CCO_MUX PLL recovery */
#define AW88266_REG_EFVER_WA    0x61u   /* bits[5:4]=EFVER WA */
#define AW88266_REG_EFVER       0x7au

#define AW88266_PWDN_BIT        (1u << 0)
#define AW88266_AMPPD_BIT       (1u << 1)
#define AW88266_HMUTE_BIT       (1u << 8)
#define AW88266_I2STXEN_BIT     (1u << 14)

#define AW88266_SYSST_MASK      0x4b3bu
#define AW88266_SYSST_CHECK     0x0311u
#define AW88266_PLL_CHECK       0x0011u
#define AW88266_MUTE_VOL_STEP   0x02d0u /* 720 * 0.125 dB = -90 dB */
#define AW88266_MAX_SAFE_STEP   10u     /* -1.25 dB, matching stock Music reg05 = 0x600a */

typedef struct {
    int (*read16)(void *ctx, uint8_t se, uint8_t addr, uint8_t reg, uint16_t *out);
    int (*write16)(void *ctx, uint8_t se, uint8_t addr, uint8_t reg, uint16_t val);
    void (*set_reset_gpio)(void *ctx, bool high);
    void (*delay_us)(void *ctx, uint32_t us);
    void *ctx;
} Aw88266Io;

typedef struct {
    uint8_t se;         /* QUP SE index: 1 (0x4a84000) or 2 (0x4a88000) */
    uint8_t addr;       /* 7-bit I2C address: 0x34 or 0x35 */
    uint16_t pid;       /* Last read PID (expect 0x2013) */
    uint16_t sysst;     /* Last read SYSST */
    uint16_t reg05_init;
    uint16_t reg06_init;
    uint16_t reg07_init;
    bool present;
    bool efver_wa;
    bool started;
} Aw88266Dev;

typedef struct {
    Aw88266Io io;
    Aw88266Dev devs[AW88266_NUM_DEVS];
    uint32_t found_mask;
    uint32_t started_mask;
    uint32_t last_vol_step;
    bool last_muted;
} Aw88266Quad;

/* Encodes attenuation step (0..720 in 0.125 dB steps) to reg 0x05 bits[9:0]. */
uint16_t aw88266_encode_volume(uint32_t step);
/* Maps CoreAudio 0..1000 scalar + muted flag to safe attenuation step (10..720). */
uint32_t aw88266_milli_to_step(uint32_t vol_milli, bool muted);

/* Resets GPIO 106, probes all 4 chips for PID 0x2013, and writes the Music init table (kept muted/PWDN).
 * Returns the number of chips initialized (0..4). */
int aw88266_init_all(Aw88266Quad *q, const Aw88266Io *io);

/* Starts all detected chips after Primary TDM1 BCLK (6.144 MHz) is running.
 * Returns the number of chips successfully started (0..4). */
int aw88266_start_all(Aw88266Quad *q, uint32_t vol_milli, bool muted);

/* Mutes and powers down all started chips cleanly. */
void aw88266_stop_all(Aw88266Quad *q);

/* Updates hardware attenuation & hard-mute across all started chips. Returns 0 if all succeeded. */
int aw88266_set_volume_all(Aw88266Quad *q, uint32_t vol_milli, bool muted);

#ifdef __cplusplus
}
#endif

#endif
