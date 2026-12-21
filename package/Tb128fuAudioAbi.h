/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared ABI between the TB128FU kernel audio service (package/Tb128fuAudioService.cpp, IOKit class Tb128fuAudio)
 * and the iOS CoreAudio AudioServerPlugIn (hal/Tb128fuAudioPlugIn.c).
 *
 * Memory type 0: 4 KiB control + diagnostics page (TbAudioControl at +0, TbAudioDiag at +2048).
 * Memory type 1: Stereo 48 kHz 16-bit LE output ring (TB_AUDIO_RING_FRAMES * 2 * 2 bytes).
 * Memory type 2: Mono 48 kHz 16-bit LE input ring (TB_AUDIO_RING_FRAMES * 1 * 2 bytes).
 */
#ifndef TB128FU_AUDIO_ABI_H
#define TB128FU_AUDIO_ABI_H

#include <stdint.h>

#define TB_AUDIO_CLASS "Tb128fuAudio"
#define TB_AUDIO_MAGIC 0x54424155u          /* 'TBAU' */
#define TB_AUDIO_VERSION 1u
#define TB_AUDIO_RATE 48000u
#define TB_AUDIO_OUT_CHANNELS 2u
#define TB_AUDIO_IN_CHANNELS 1u
#define TB_AUDIO_PERIOD_FRAMES 480u         /* 10 ms */
#define TB_AUDIO_RING_FRAMES 65536u         /* 1.37 s */

enum {
    TbAudioMemoryControl = 0,
    TbAudioMemoryOutput = 1,
    TbAudioMemoryInput = 2,
};

enum {
    TbAudioStartOutput = 0,
    TbAudioStopOutput = 1,
    TbAudioStartInput = 2,
    TbAudioStopInput = 3,
    TbAudioSetHostClock = 4,
};

enum {
    TbAudioOutputRunning = 1u << 0,
    TbAudioInputRunning = 1u << 1,
    TbAudioOutputReady = 1u << 2,
    TbAudioInputReady = 1u << 3,
    TbAudioOutputMuted = 1u << 4,
};

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t rate;
    uint32_t out_channels;
    uint32_t in_channels;
    uint32_t period_frames;
    uint32_t ring_frames;
    uint32_t lead_frames;
    uint32_t in_lead_frames;
    uint32_t zero_period_frames;
    volatile uint32_t state;
    volatile uint32_t volume_gain_q24;
    uint64_t ticks_per_frame_q32;
    volatile uint64_t out_anchor_host;
    volatile uint64_t in_anchor_host;
    volatile uint64_t out_frames;
    volatile uint64_t in_frames;
    volatile uint32_t out_seq;
    volatile uint32_t in_seq;
    volatile uint64_t out_written;
    volatile uint64_t in_written;
    volatile uint64_t out_written_host;
    volatile uint64_t out_consumed;
    volatile uint32_t late_drops;
    uint32_t reserved0;
} TbAudioControl;

#define TB_AUDIO_DIAG_OFFSET 2048u
#define TB_AUDIO_DIAG_SLOTS 32u

typedef struct {
    volatile uint32_t loads;
    volatile uint32_t volume_milli;         /* output volume scalar * 1000 */
    volatile uint32_t volume_sets;
    volatile uint32_t muted;
    volatile uint32_t writes;
    volatile uint32_t frames_total;
    volatile uint32_t mix_peak;
    volatile uint32_t host_clock;
    volatile int32_t host_clock_result;
    volatile uint32_t unknown_count;
    volatile uint32_t unknown_selector[TB_AUDIO_DIAG_SLOTS];
    volatile uint32_t unknown_where[TB_AUDIO_DIAG_SLOTS];
} TbAudioDiag;

#if defined(__cplusplus)
static_assert(sizeof(TbAudioControl) <= TB_AUDIO_DIAG_OFFSET, "TbAudioControl exceeds 2048 bytes");
static_assert(TB_AUDIO_DIAG_OFFSET + sizeof(TbAudioDiag) <= 4096u, "TbAudioDiag exceeds control page");
#endif

#if !defined(KERNEL) && !defined(XNU_KERNEL_PRIVATE)
#include <math.h>

/* Perceptual 16-step speaker volume curve (-72 dB mute floor to 0 dB unity). */
#define TB_VOLUME_MIN_DB (-72.0f)
#define TB_MIC_MIN_DB (-48.0f)
#define TB_MIC_MAX_DB (12.0f)
#define TB_MIC_DEFAULT_SCALAR (0.75f)

static const float tb_volume_db_steps[17] = {
    -72.0f, -40.0f, -35.0f, -30.5f, -26.5f, -22.5f, -19.0f, -16.0f, -13.0f,
    -10.5f, -8.5f, -6.5f, -5.0f, -3.5f, -2.0f, -1.0f, 0.0f,
};

static inline float tb_volume_to_db(float v) {
    if (!isfinite(v) || v <= 0.0f) return TB_VOLUME_MIN_DB;
    if (v >= 1.0f) return 0.0f;
    const float step = v * 16.0f;
    const unsigned lower = (unsigned)step;
    return tb_volume_db_steps[lower] +
           (tb_volume_db_steps[lower + 1] - tb_volume_db_steps[lower]) * (step - (float)lower);
}

static inline float tb_volume_to_scalar(float db) {
    if (!isfinite(db) || db <= TB_VOLUME_MIN_DB) return 0.0f;
    if (db >= 0.0f) return 1.0f;
    for (unsigned upper = 1; upper < 17; ++upper) {
        if (db <= tb_volume_db_steps[upper]) {
            return ((float)(upper - 1) +
                    (db - tb_volume_db_steps[upper - 1]) /
                        (tb_volume_db_steps[upper] - tb_volume_db_steps[upper - 1])) /
                   16.0f;
        }
    }
    return 1.0f;
}

static inline float tb_mic_to_db(float scalar) {
    if (!isfinite(scalar) || scalar <= 0.0f) return TB_MIC_MIN_DB;
    if (scalar >= 1.0f) return TB_MIC_MAX_DB;
    return TB_MIC_MIN_DB + scalar * (TB_MIC_MAX_DB - TB_MIC_MIN_DB);
}

static inline float tb_mic_to_scalar(float db) {
    if (!isfinite(db) || db <= TB_MIC_MIN_DB) return 0.0f;
    if (db >= TB_MIC_MAX_DB) return 1.0f;
    return (db - TB_MIC_MIN_DB) / (TB_MIC_MAX_DB - TB_MIC_MIN_DB);
}

static inline uint32_t tb_audio_hash(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}

static inline int16_t tb_audio_quantize(float mixed, uint32_t seed, int dither) {
    if (!isfinite(mixed)) return 0;
    float scaled = mixed * 32767.0f;
    if (dither) {
        scaled += ((float)(tb_audio_hash(seed) & 65535u) -
                   (float)(tb_audio_hash(seed ^ 0xa3c59ac3u) & 65535u)) /
                  65536.0f;
    }
    if (scaled >= 32767.0f) return 32767;
    if (scaled <= -32768.0f) return -32768;
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}
#endif

#endif
