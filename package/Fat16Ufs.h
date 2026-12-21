/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal read-only FAT16 parser over 4 KiB UFS blocks (modem_a / bluetooth_a partitions).
 * Zero heap allocation; supports 8.3 paths such as "/image/adsp.mdt" and "/image/adsp.b00".
 */
#ifndef TB128FU_FAT16_UFS_H
#define TB128FU_FAT16_UFS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Reads `count` contiguous 4096-byte blocks starting at partition-relative block `rel_lba`.
     * Returns 0 on success, non-zero on error. */
    int (*read_4k)(void *ctx, uint64_t rel_lba, uint32_t count, void *dst);
    void *ctx;
} Fat16BlockIo;

typedef struct {
    Fat16BlockIo io;
    uint32_t bytes_per_sector;
    uint32_t sectors_per_cluster;
    uint32_t cluster_bytes;
    uint32_t fat_start_sector;
    uint32_t fat_sectors;
    uint32_t root_start_sector;
    uint32_t root_sectors;
    uint32_t root_entries;
    uint32_t data_start_sector;
    uint32_t total_clusters;
    uint8_t sector_buf[4096];
    uint32_t cached_fat_sector;
    uint8_t fat_buf[4096];
} Fat16Vol;

typedef struct {
    uint16_t start_cluster;
    uint32_t size;
    uint8_t attr;
} Fat16Entry;

/* Parses BPB at block 0. Requires bytes_per_sector <= 4096 and FAT16 layout. Returns 0 on success. */
int fat16_mount(Fat16Vol *v, const Fat16BlockIo *io);

/* Resolves an 8.3 path (case-insensitive, e.g. "/image/adsp.mdt"). Returns 0 on success. */
int fat16_find(Fat16Vol *v, const char *path, Fat16Entry *out);

/* Reads the entire file (up to `max_bytes`) into `dst`. Returns 0 on success and sets *out_read. */
int fat16_read_file(Fat16Vol *v, const Fat16Entry *entry, void *dst, size_t max_bytes, size_t *out_read);

#ifdef __cplusplus
}
#endif

#endif
