/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal read-only FAT16 parser over 4 KiB UFS blocks. */
#include "Fat16Ufs.h"
#include <stdbool.h>
#include <string.h>

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static char upper_ascii(char c) {
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

static int read_sector(Fat16Vol *v, uint32_t sector, uint8_t *dst) {
    if (v->bytes_per_sector == 4096u) {
        return v->io.read_4k(v->io.ctx, (uint64_t)sector, 1u, dst);
    }
    const uint32_t per_blk = 4096u / v->bytes_per_sector;
    const uint64_t blk = (uint64_t)(sector / per_blk);
    const uint32_t off = (sector % per_blk) * v->bytes_per_sector;
    uint8_t tmp[4096];
    if (v->io.read_4k(v->io.ctx, blk, 1u, tmp) != 0) return -1;
    memcpy(dst, tmp + off, v->bytes_per_sector);
    return 0;
}

static int next_cluster(Fat16Vol *v, uint16_t clus, uint16_t *next) {
    if (clus < 2u || (uint32_t)clus >= v->total_clusters + 2u) return -1;
    const uint32_t fat_off = (uint32_t)clus * 2u;
    const uint32_t fat_sec = v->fat_start_sector + (fat_off / v->bytes_per_sector);
    const uint32_t in_sec = fat_off % v->bytes_per_sector;
    if (fat_sec != v->cached_fat_sector) {
        if (read_sector(v, fat_sec, v->fat_buf) != 0) return -2;
        v->cached_fat_sector = fat_sec;
    }
    *next = rd16(v->fat_buf + in_sec);
    return 0;
}

static int format_83(const char *comp, size_t len, uint8_t out[11]) {
    memset(out, ' ', 11u);
    if (len == 0u || len > 12u) return -1;
    size_t i = 0u, pos = 0u;
    while (i < len && comp[i] != '.') {
        if (pos >= 8u) return -1;
        out[pos++] = (uint8_t)upper_ascii(comp[i++]);
    }
    if (i < len && comp[i] == '.') {
        ++i;
        pos = 8u;
        while (i < len) {
            if (pos >= 11u || comp[i] == '.') return -1;
            out[pos++] = (uint8_t)upper_ascii(comp[i++]);
        }
    }
    return 0;
}

static int scan_dir_sector(const uint8_t *sec, uint32_t bytes, const uint8_t name83[11], Fat16Entry *out, int *done) {
    for (uint32_t off = 0u; off + 32u <= bytes; off += 32u) {
        const uint8_t *e = sec + off;
        if (e[0] == 0x00u) {
            *done = 1;
            return 0;
        }
        if (e[0] == 0xe5u) continue;
        const uint8_t attr = e[11];
        if (attr == 0x0fu || (attr & 0x08u) != 0u) continue; /* LFN or volume label */
        if (memcmp(e, name83, 11u) == 0) {
            out->attr = attr;
            out->start_cluster = rd16(e + 26);
            out->size = rd32(e + 28);
            return 1;
        }
    }
    return 0;
}

static int find_in_root(Fat16Vol *v, const uint8_t name83[11], Fat16Entry *out) {
    int done = 0;
    for (uint32_t s = 0u; s < v->root_sectors && !done; ++s) {
        if (read_sector(v, v->root_start_sector + s, v->sector_buf) != 0) return -1;
        int hit = scan_dir_sector(v->sector_buf, v->bytes_per_sector, name83, out, &done);
        if (hit > 0) return 0;
    }
    return -2;
}

static int find_in_dir(Fat16Vol *v, uint16_t start_cluster, const uint8_t name83[11], Fat16Entry *out) {
    uint16_t clus = start_cluster;
    int done = 0;
    for (uint32_t guard = 0u; guard < 1024u && clus >= 2u && clus < 0xfff8u && !done; ++guard) {
        const uint32_t first_sec = v->data_start_sector + (uint32_t)(clus - 2u) * v->sectors_per_cluster;
        for (uint32_t s = 0u; s < v->sectors_per_cluster && !done; ++s) {
            if (read_sector(v, first_sec + s, v->sector_buf) != 0) return -1;
            int hit = scan_dir_sector(v->sector_buf, v->bytes_per_sector, name83, out, &done);
            if (hit > 0) return 0;
        }
        if (next_cluster(v, clus, &clus) != 0) return -1;
    }
    return -2;
}

int fat16_mount(Fat16Vol *v, const Fat16BlockIo *io) {
    if (!v || !io || !io->read_4k) return -1;
    memset(v, 0, sizeof(*v));
    v->io = *io;
    v->cached_fat_sector = 0xffffffffu;

    if (v->io.read_4k(v->io.ctx, 0u, 1u, v->sector_buf) != 0) return -2;
    const uint8_t *b = v->sector_buf;
    const uint32_t bps = rd16(b + 11);
    const uint32_t spc = b[13];
    const uint32_t rsvd = rd16(b + 14);
    const uint32_t nfats = b[16];
    const uint32_t root_ent = rd16(b + 17);
    const uint32_t tot16 = rd16(b + 19);
    const uint32_t fat16 = rd16(b + 22);
    const uint32_t tot32 = rd32(b + 32);
    const uint32_t tot = tot16 ? tot16 : tot32;

    if ((bps != 512u && bps != 1024u && bps != 2048u && bps != 4096u) ||
        spc == 0u || rsvd == 0u || nfats == 0u || fat16 == 0u || root_ent == 0u || tot == 0u) {
        return -3;
    }
    v->bytes_per_sector = bps;
    v->sectors_per_cluster = spc;
    v->cluster_bytes = bps * spc;
    v->fat_start_sector = rsvd;
    v->fat_sectors = fat16;
    v->root_start_sector = rsvd + nfats * fat16;
    v->root_entries = root_ent;
    v->root_sectors = (root_ent * 32u + bps - 1u) / bps;
    v->data_start_sector = v->root_start_sector + v->root_sectors;
    if (tot <= v->data_start_sector) return -4;
    v->total_clusters = (tot - v->data_start_sector) / spc;
    return 0;
}

int fat16_find(Fat16Vol *v, const char *path, Fat16Entry *out) {
    if (!v || !path || !out) return -1;
    const char *p = path;
    while (*p == '/') ++p;
    if (!*p) return -2;

    bool in_root = true;
    Fat16Entry cur = {0u, 0u, 0x10u};
    while (*p) {
        const char *slash = p;
        while (*slash && *slash != '/') ++slash;
        uint8_t name83[11];
        if (format_83(p, (size_t)(slash - p), name83) != 0) return -3;
        int rc = in_root ? find_in_root(v, name83, &cur)
                         : find_in_dir(v, cur.start_cluster, name83, &cur);
        if (rc != 0) return rc;
        in_root = false;
        p = slash;
        while (*p == '/') ++p;
        if (*p && (cur.attr & 0x10u) == 0u) return -4; /* expected directory */
    }
    *out = cur;
    return 0;
}

int fat16_read_file(Fat16Vol *v, const Fat16Entry *entry, void *dst, size_t max_bytes, size_t *out_read) {
    if (!v || !entry || (!dst && entry->size > 0u)) return -1;
    if (entry->size > max_bytes) return -2;
    if (out_read) *out_read = 0u;
    if (entry->size == 0u) return 0;

    uint8_t *out = (uint8_t *)dst;
    size_t remain = entry->size;
    uint16_t clus = entry->start_cluster;

    while (remain > 0u) {
        if (clus < 2u || clus >= 0xfff8u) return -3;
        const uint32_t first_sec = v->data_start_sector + (uint32_t)(clus - 2u) * v->sectors_per_cluster;
        if (v->bytes_per_sector == 4096u && remain >= v->cluster_bytes) {
            /* Fast path: read a whole contiguous 4K-aligned cluster in one UFS call. */
            if (v->io.read_4k(v->io.ctx, (uint64_t)first_sec, v->sectors_per_cluster, out) != 0) return -4;
            out += v->cluster_bytes;
            remain -= v->cluster_bytes;
        } else {
            for (uint32_t s = 0u; s < v->sectors_per_cluster && remain > 0u; ++s) {
                if (read_sector(v, first_sec + s, v->sector_buf) != 0) return -4;
                const size_t n = remain < v->bytes_per_sector ? remain : v->bytes_per_sector;
                memcpy(out, v->sector_buf, n);
                out += n;
                remain -= n;
            }
        }
        if (remain > 0u) {
            if (next_cluster(v, clus, &clus) != 0) return -5;
        }
    }
    if (out_read) *out_read = entry->size;
    return 0;
}
