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

#define TB_AUDIO_TRACE_OFFSET 2560u
#define TB_AUDIO_TRACE_SLOTS 128u

typedef struct {
    volatile uint32_t count;
    volatile uint32_t entry[TB_AUDIO_TRACE_SLOTS][2];
} TbAudioTrace;

#if defined(__cplusplus)
static_assert(sizeof(TbAudioControl) <= TB_AUDIO_DIAG_OFFSET, "TbAudioControl exceeds 2048 bytes");
static_assert(TB_AUDIO_DIAG_OFFSET + sizeof(TbAudioDiag) <= TB_AUDIO_TRACE_OFFSET, "TbAudioDiag overlaps TbAudioTrace");
static_assert(TB_AUDIO_TRACE_OFFSET + sizeof(TbAudioTrace) <= 4096u, "TbAudioTrace exceeds control page");
#endif

#endif
