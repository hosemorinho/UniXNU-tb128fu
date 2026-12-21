/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* TB128FU physical quad-speaker backend (4x AW88266FCR + SM6225 ADSP PIL/GLINK/APR/Q6). */
#ifndef TB128FU_SPEAKER_H
#define TB128FU_SPEAKER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern char tb128fu_speaker_rows[2][140];

/* Starts asynchronous background bring-up (controlled by boot-arg tb128fu-speaker, default 1). */
void tb128fu_speaker_probe(void);

/* True once ADSP APR pipeline + at least one AW88266FCR are live and accepting PCM frames. */
bool tb128fu_speaker_is_ready(void);

/* Feeds stereo 48 kHz 16-bit LE PCM frames from CoreAudio's shared output ring (non-blocking). */
void tb128fu_speaker_feed_pcm(const int16_t *stereo_frames, uint32_t frame_count);

/* Records latest CoreAudio volume (0..1000) and mute state; applied asynchronously over I2C. */
void tb128fu_speaker_sync_volume(uint32_t vol_milli, bool muted);

/* Notifies output stream start/stop from Tb128fuAudioService. */
void tb128fu_speaker_set_active(bool active);

#ifdef __cplusplus
}
#endif

#endif
