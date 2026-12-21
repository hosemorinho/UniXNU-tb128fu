/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C SM6225 SMEM private partition, GLINK SMEM v1, and APR/Q6AFE/Q6ADM/Q6ASM implementation. */
#include "AdspProto.h"
#include <string.h>

static inline void dmb_rw(void) {
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#else
    __sync_synchronize();
#endif
}

static inline uint16_t get_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}
static inline void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)(v >> 24);
}
static inline uint32_t align8(uint32_t n) { return (n + 7u) & ~7u; }

/* ==== 1. SMEM private partition (Linux drivers/soc/qcom/smem.c) ==== */

#define SMEM_PRIVATE_CANARY 0xa5a5u

int smem_find_partition(SmemPart *p, void *smem_va, size_t smem_size, uint16_t remote_host,
                        void (*lock_fn)(void *), void (*unlock_fn)(void *), void *lock_ctx) {
    if (!p || !smem_va || smem_size < 8192u) return -1;
    memset(p, 0, sizeof(*p));
    p->smem_base = (uint8_t *)smem_va;
    p->smem_size = smem_size;
    p->hwlock_acquire = lock_fn;
    p->hwlock_release = unlock_fn;
    p->hwlock_ctx = lock_ctx;

    const uint8_t *ptable = p->smem_base + smem_size - 4096u;
    if (memcmp(ptable, "$TOC", 4u) != 0) return -2;
    const uint32_t ver = get_le32(ptable + 4u);
    const uint32_t count = get_le32(ptable + 8u);
    if (ver != 1u || count == 0u || count > 64u) return -3;

    for (uint32_t i = 0u; i < count; ++i) {
        const uint8_t *e = ptable + 32u + (size_t)i * 48u;
        const uint32_t off = get_le32(e + 0u);
        const uint32_t sz = get_le32(e + 4u);
        const uint16_t h0 = get_le16(e + 12u);
        const uint16_t h1 = get_le16(e + 14u);
        const uint32_t cl = get_le32(e + 16u);
        if (sz == 0u || (size_t)off + (size_t)sz > smem_size) continue;
        if ((h0 == SMEM_HOST_APPS && h1 == remote_host) || (h1 == SMEM_HOST_APPS && h0 == remote_host)) {
            uint8_t *pb = p->smem_base + off;
            if (memcmp(pb, "$PRT", 4u) != 0) return -4;
            p->part_base = pb;
            p->part_size = sz;
            p->cacheline = cl ? cl : 64u;
            return 0;
        }
    }
    return -5;
}

void *smem_part_get(const SmemPart *p, uint16_t item, uint32_t *out_size) {
    if (!p || !p->part_base || p->part_size < 64u) return NULL;
    dmb_rw();
    const uint32_t off_uncached = get_le32(p->part_base + 12u);
    const uint32_t off_cached = get_le32(p->part_base + 16u);
    if (off_uncached < 32u || off_uncached > p->part_size || off_cached > p->part_size) return NULL;

    /* 1. Scan uncached region growing upward from +32 */
    uint32_t at = 32u;
    while (at + 16u <= off_uncached) {
        uint8_t *hdr = p->part_base + at;
        if (get_le16(hdr + 0u) != SMEM_PRIVATE_CANARY) break;
        const uint16_t id = get_le16(hdr + 2u);
        const uint32_t sz = get_le32(hdr + 4u);
        const uint16_t pad_data = get_le16(hdr + 8u);
        const uint16_t pad_hdr = get_le16(hdr + 10u);
        const uint32_t step = 16u + (uint32_t)pad_hdr + sz;
        if (step < 16u || at + step > off_uncached) break;
        if (id == item) {
            if (out_size) *out_size = sz >= pad_data ? (sz - pad_data) : sz;
            return hdr + 16u + pad_hdr;
        }
        at += step;
    }

    /* 2. Scan cached region growing downward from part_size */
    uint32_t cat = p->part_size;
    while (cat >= off_cached + 16u && cat >= 32u + 16u) {
        uint8_t *hdr = p->part_base + (cat - 16u);
        if (get_le16(hdr + 0u) != SMEM_PRIVATE_CANARY) break;
        const uint16_t id = get_le16(hdr + 2u);
        const uint32_t sz = get_le32(hdr + 4u);
        const uint16_t pad_data = get_le16(hdr + 8u);
        const uint32_t step = 16u + sz;
        if (step < 16u || step > cat) break;
        if (id == item) {
            if (out_size) *out_size = sz >= pad_data ? (sz - pad_data) : sz;
            return p->part_base + (cat - step);
        }
        cat -= step;
    }
    return NULL;
}

void *smem_part_alloc(SmemPart *p, uint16_t item, uint32_t size, uint32_t *out_size) {
    if (!p || !p->part_base || size == 0u) return NULL;
    if (p->hwlock_acquire) p->hwlock_acquire(p->hwlock_ctx);

    void *existing = smem_part_get(p, item, out_size);
    if (existing) {
        if (p->hwlock_release) p->hwlock_release(p->hwlock_ctx);
        return existing;
    }

    const uint32_t off_uncached = get_le32(p->part_base + 12u);
    const uint32_t off_cached = get_le32(p->part_base + 16u);
    const uint32_t aligned = align8(size);
    const uint32_t alloc_size = 16u + aligned;
    void *result = NULL;

    if (off_uncached >= 32u && off_uncached + alloc_size <= off_cached && off_cached <= p->part_size) {
        uint8_t *hdr = p->part_base + off_uncached;
        put_le16(hdr + 0u, SMEM_PRIVATE_CANARY);
        put_le16(hdr + 2u, item);
        put_le32(hdr + 4u, aligned);
        put_le16(hdr + 8u, (uint16_t)(aligned - size));
        put_le16(hdr + 10u, 0u);
        put_le32(hdr + 12u, 0u);
        memset(hdr + 16u, 0, aligned);
        dmb_rw();
        put_le32(p->part_base + 12u, off_uncached + alloc_size);
        dmb_rw();
        result = hdr + 16u;
        if (out_size) *out_size = size;
    }

    if (p->hwlock_release) p->hwlock_release(p->hwlock_ctx);
    return result;
}

/* ==== 2. GLINK SMEM v1 transport ==== */

static uint32_t glink_tx_free(const AdspGlink *g) {
    const uint32_t head = *g->tx_head;
    const uint32_t tail = *g->tx_tail;
    if (head >= g->tx_len || tail >= g->tx_len) return 0u;
    return tail <= head ? (g->tx_len - head + tail) : (tail - head);
}

static int glink_tx_write(AdspGlink *g, const void *hdr, uint32_t hdr_len, const void *data, uint32_t data_len) {
    const uint32_t total = align8(hdr_len + data_len);
    if (glink_tx_free(g) < total + 8u) return -1;
    uint32_t head = *g->tx_head;

    const uint8_t *h = (const uint8_t *)hdr;
    const uint8_t *d = (const uint8_t *)data;
    for (uint32_t i = 0u; i < total; ++i) {
        uint8_t b = 0u;
        if (i < hdr_len) b = h[i];
        else if (i < hdr_len + data_len && d) b = d[i - hdr_len];
        g->tx_fifo[head] = b;
        if (++head >= g->tx_len) head = 0u;
    }
    dmb_rw();
    *g->tx_head = head;
    dmb_rw();
    if (g->doorbell) g->doorbell(g->ctx);
    return 0;
}

static int glink_tx_cmd(AdspGlink *g, uint16_t cmd, uint16_t p1, uint32_t p2) {
    uint8_t msg[8];
    put_le16(msg + 0u, cmd);
    put_le16(msg + 2u, p1);
    put_le32(msg + 4u, p2);
    return glink_tx_write(g, msg, 8u, NULL, 0u);
}

static uint32_t glink_rx_avail(const AdspGlink *g) {
    if (!g->rx_fifo || !g->rx_len) return 0u;
    dmb_rw();
    const uint32_t head = *g->rx_head;
    const uint32_t tail = *g->rx_tail;
    if (head >= g->rx_len || tail >= g->rx_len) return 0u;
    return head < tail ? (g->rx_len - tail + head) : (head - tail);
}

static void glink_rx_peek(const AdspGlink *g, uint32_t offset, uint8_t *out, uint32_t len) {
    uint32_t at = (*g->rx_tail + offset) % g->rx_len;
    for (uint32_t i = 0u; i < len; ++i) {
        out[i] = g->rx_fifo[at];
        if (++at >= g->rx_len) at = 0u;
    }
}

static void glink_rx_advance(AdspGlink *g, uint32_t bytes) {
    const uint32_t tail = (*g->rx_tail + bytes) % g->rx_len;
    dmb_rw();
    *g->rx_tail = tail;
    dmb_rw();
}

static int glink_advertise_intent(AdspGlink *g, uint32_t size, uint32_t liid) {
    uint8_t cmd[16];
    put_le16(cmd + 0u, GLINK_CMD_INTENT);
    put_le16(cmd + 2u, g->lcid);
    put_le32(cmd + 4u, 1u);
    put_le32(cmd + 8u, size);
    put_le32(cmd + 12u, liid);
    return glink_tx_write(g, cmd, 16u, NULL, 0u);
}

int adsp_glink_init(AdspGlink *g, SmemPart *part, void (*doorbell)(void *),
                    void (*on_rx)(void *, const uint8_t *, uint32_t), void *ctx) {
    if (!g || !part) return -1;
    memset(g, 0, sizeof(*g));
    g->doorbell = doorbell;
    g->on_rx = on_rx;
    g->ctx = ctx;
    g->lcid = 1u;
    g->next_liid = 1u;

    uint32_t desc_sz = 0u, fifo_sz = 0u;
    uint32_t *descs = (uint32_t *)smem_part_alloc(part, SMEM_GLINK_XPRT_DESC, 16u, &desc_sz);
    if (!descs || desc_sz < 16u) return -2;
    uint8_t *tx_fifo = (uint8_t *)smem_part_alloc(part, SMEM_GLINK_XPRT_FIFO_0, SMEM_GLINK_TX_FIFO_SIZE, &fifo_sz);
    if (!tx_fifo || fifo_sz < 64u) return -3;

    g->tx_tail = &descs[0];
    g->tx_head = &descs[1];
    g->rx_tail = &descs[2];
    g->rx_head = &descs[3];
    *g->tx_head = 0u;
    *g->rx_tail = 0u;
    dmb_rw();
    g->tx_fifo = tx_fifo;
    g->tx_len = fifo_sz;
    return 0;
}

int adsp_glink_attach_rx(AdspGlink *g, const SmemPart *part) {
    if (!g || !part) return 0;
    if (g->rx_fifo && g->rx_len) return 1;
    uint32_t rx_sz = 0u;
    uint8_t *rx = (uint8_t *)smem_part_get(part, SMEM_GLINK_XPRT_FIFO_1, &rx_sz);
    if (!rx || rx_sz < 64u) return 0;
    g->rx_fifo = rx;
    g->rx_len = rx_sz;
    return 1;
}

int adsp_glink_send_version(AdspGlink *g) {
    return glink_tx_cmd(g, GLINK_CMD_VERSION, 1u, 0u);
}

int adsp_glink_open_channel(AdspGlink *g, const char *name) {
    if (!g || !name) return -1;
    const uint32_t nlen = (uint32_t)strlen(name) + 1u;
    if (nlen > 32u) return -2;
    uint8_t hdr[8];
    put_le16(hdr + 0u, GLINK_CMD_OPEN);
    put_le16(hdr + 2u, g->lcid);
    put_le32(hdr + 4u, nlen);
    if (glink_tx_write(g, hdr, 8u, name, nlen) != 0) return -3;
    /* Advertise 8 reusable 512-byte RX intents for APR responses */
    for (uint32_t i = 0u; i < 8u; ++i) {
        (void)glink_advertise_intent(g, 512u, g->next_liid++);
    }
    return 0;
}

int adsp_glink_request_intent(AdspGlink *g, uint32_t size) {
    if (!g) return -1;
    return glink_tx_cmd(g, GLINK_CMD_RX_INTENT_REQ, g->lcid, size);
}

int adsp_glink_send(AdspGlink *g, const void *payload, uint32_t len) {
    if (!g || !payload || len == 0u || !g->local_opened) return -1;
    int slot = -1;
    for (uint32_t i = 0u; i < ADSP_GLINK_MAX_REMOTE_INTENTS; ++i) {
        if (g->rintents[i].valid && !g->rintents[i].in_use && g->rintents[i].size >= len) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) return -2;

    g->rintents[slot].in_use = true;
    uint8_t hdr[16];
    put_le16(hdr + 0u, GLINK_CMD_TX_DATA);
    put_le16(hdr + 2u, g->lcid);
    put_le32(hdr + 4u, g->rintents[slot].riid);
    put_le32(hdr + 8u, len);
    put_le32(hdr + 12u, 0u);
    if (glink_tx_write(g, hdr, 16u, payload, len) != 0) {
        g->rintents[slot].in_use = false;
        return -3;
    }
    g->tx_pkts++;
    return 0;
}

int adsp_glink_poll(AdspGlink *g) {
    if (!g || !g->rx_fifo) return 0;
    int handled = 0;
    for (unsigned guard = 0u; guard < 64u && glink_rx_avail(g) >= 8u; ++guard) {
        uint8_t hdr[8];
        glink_rx_peek(g, 0u, hdr, 8u);
        const uint16_t cmd = get_le16(hdr + 0u);
        const uint16_t p1 = get_le16(hdr + 2u);
        const uint32_t p2 = get_le32(hdr + 4u);

        switch (cmd) {
        case GLINK_CMD_VERSION:
            glink_rx_advance(g, 8u);
            (void)glink_tx_cmd(g, GLINK_CMD_VERSION_ACK, 1u, 0u);
            if (p1 == 1u) g->versioned = true;
            break;
        case GLINK_CMD_VERSION_ACK:
            glink_rx_advance(g, 8u);
            if (p1 == 1u) g->versioned = true;
            else if (p1 > 1u) (void)glink_tx_cmd(g, GLINK_CMD_VERSION, 1u, 0u);
            break;
        case GLINK_CMD_OPEN: {
            const uint32_t nlen = p2 & 0xffffu;
            const uint32_t total = 8u + align8(nlen);
            if (glink_rx_avail(g) < total) return handled;
            char name[36];
            memset(name, 0, sizeof(name));
            const uint32_t cpy = nlen < sizeof(name) - 1u ? nlen : (uint32_t)(sizeof(name) - 1u);
            glink_rx_peek(g, 8u, (uint8_t *)name, cpy);
            glink_rx_advance(g, total);
            if (strcmp(name, "apr_audio_svc") == 0) {
                g->rcid = p1;
                g->remote_opened = true;
                (void)glink_tx_cmd(g, GLINK_CMD_OPEN_ACK, p1, 0u);
            }
            break;
        }
        case GLINK_CMD_OPEN_ACK:
            glink_rx_advance(g, 8u);
            if (p1 == g->lcid) g->local_opened = true;
            break;
        case GLINK_CMD_CLOSE:
            glink_rx_advance(g, 8u);
            if (p1 == g->rcid) g->remote_opened = false;
            (void)glink_tx_cmd(g, GLINK_CMD_CLOSE_ACK, p1, 0u);
            break;
        case GLINK_CMD_CLOSE_ACK:
            glink_rx_advance(g, 8u);
            break;
        case GLINK_CMD_INTENT: {
            const uint32_t count = p2;
            const uint32_t total = 8u + count * 8u;
            if (count > 64u) { g->unknown_cmds++; return handled; }
            if (glink_rx_avail(g) < total) return handled;
            for (uint32_t i = 0u; i < count; ++i) {
                uint8_t pair[8];
                glink_rx_peek(g, 8u + i * 8u, pair, 8u);
                const uint32_t sz = get_le32(pair + 0u);
                const uint32_t riid = get_le32(pair + 4u);
                if (p1 == g->rcid || !g->remote_opened) {
                    for (uint32_t s = 0u; s < ADSP_GLINK_MAX_REMOTE_INTENTS; ++s) {
                        if (!g->rintents[s].valid) {
                            g->rintents[s].riid = riid;
                            g->rintents[s].size = sz;
                            g->rintents[s].valid = true;
                            g->rintents[s].in_use = false;
                            break;
                        }
                    }
                }
            }
            glink_rx_advance(g, total);
            break;
        }
        case GLINK_CMD_RX_DONE:
        case GLINK_CMD_RX_DONE_W_REUSE:
            glink_rx_advance(g, 8u);
            for (uint32_t s = 0u; s < ADSP_GLINK_MAX_REMOTE_INTENTS; ++s) {
                if (g->rintents[s].valid && g->rintents[s].riid == p2) {
                    if (cmd == GLINK_CMD_RX_DONE_W_REUSE) g->rintents[s].in_use = false;
                    else g->rintents[s].valid = false;
                    break;
                }
            }
            break;
        case GLINK_CMD_RX_INTENT_REQ:
            glink_rx_advance(g, 8u);
            if (p1 == g->rcid) {
                const uint32_t req_sz = p2 > 512u ? p2 : 512u;
                (void)glink_advertise_intent(g, req_sz, g->next_liid++);
                (void)glink_tx_cmd(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->lcid, 1u);
            } else {
                (void)glink_tx_cmd(g, GLINK_CMD_RX_INTENT_REQ_ACK, p1, 0u);
            }
            break;
        case GLINK_CMD_RX_INTENT_REQ_ACK:
        case GLINK_CMD_SIGNALS:
            glink_rx_advance(g, 8u);
            break;
        case GLINK_CMD_READ_NOTIF:
            glink_rx_advance(g, 8u);
            if (g->doorbell) g->doorbell(g->ctx);
            break;
        case GLINK_CMD_TX_DATA:
        case GLINK_CMD_TX_DATA_CONT: {
            if (glink_rx_avail(g) < 16u) return handled;
            uint8_t sizes[8];
            glink_rx_peek(g, 8u, sizes, 8u);
            const uint32_t chunk = get_le32(sizes + 0u);
            const uint32_t left = get_le32(sizes + 4u);
            const uint32_t total = align8(16u + chunk);
            if (glink_rx_avail(g) < total) return handled;
            if (cmd == GLINK_CMD_TX_DATA) {
                g->rx_buf_len = 0u;
                g->rx_cur_liid = p2;
                g->rx_in_progress = true;
            }
            if (g->rx_in_progress && g->rx_buf_len + chunk <= ADSP_GLINK_MAX_RX_PKT) {
                glink_rx_peek(g, 16u, g->rx_buf + g->rx_buf_len, chunk);
                g->rx_buf_len += chunk;
            }
            glink_rx_advance(g, total);
            if (left == 0u) {
                g->rx_in_progress = false;
                if (p1 == g->rcid) {
                    g->rx_pkts++;
                    if (g->on_rx) g->on_rx(g->ctx, g->rx_buf, g->rx_buf_len);
                    (void)glink_tx_cmd(g, GLINK_CMD_RX_DONE_W_REUSE, g->lcid, g->rx_cur_liid);
                }
            }
            break;
        }
        default:
            g->unknown_cmds++;
            return handled;
        }
        g->cmds_rx++;
        ++handled;
    }
    return handled;
}

/* ==== 3. APR v2 / Q6AFE / Q6ADM / Q6ASM packet builders ==== */

static void put_apr_hdr(uint8_t *b, uint16_t size, uint8_t svc, uint16_t sport,
                        uint16_t dport, uint32_t token, uint32_t opcode) {
    put_le16(b + 0u, APR_HDR_FIELD_20B);
    put_le16(b + 2u, size);
    b[4] = svc;
    b[5] = APR_DOMAIN_APPS;
    put_le16(b + 6u, sport);
    b[8] = svc;
    b[9] = APR_DOMAIN_ADSP;
    put_le16(b + 10u, dport);
    put_le32(b + 12u, token);
    put_le32(b + 16u, opcode);
}

uint32_t apr_build_afe_pri_tdm_clk(uint8_t *buf, uint32_t token, uint32_t freq_hz, bool enable) {
    /* 20B APR + 16B afe_svc_cmd_set_param + 12B param_hdr + 20B clk_cfg = 68B */
    memset(buf, 0, 68u);
    put_apr_hdr(buf, 68u, APR_SVC_AFE, 0u, 0u, token, AFE_SVC_CMD_SET_PARAM);
    put_le32(buf + 20u, 32u); /* payload_size = 12 + 20 */
    put_le32(buf + 36u, AFE_MODULE_CLOCK_SET);
    put_le32(buf + 40u, AFE_PARAM_ID_CLOCK_SET);
    put_le16(buf + 44u, 20u);
    put_le32(buf + 48u, 1u);                    /* minor_version */
    put_le32(buf + 52u, AFE_CLK_ID_PRI_TDM_IBIT);
    put_le32(buf + 56u, freq_hz);               /* 6144000 Hz */
    put_le16(buf + 60u, 1u);                    /* COUPLE_NO */
    put_le16(buf + 62u, 0u);                    /* DEFAULT root */
    put_le32(buf + 64u, enable ? 1u : 0u);
    return 68u;
}

uint32_t apr_build_afe_pri_tdm_cfg(uint8_t *buf, uint32_t token) {
    /* 20B APR + 16B afe_port_cmd_set_param_v2 + 12B param_hdr + 36B tdm_cfg = 84B */
    memset(buf, 0, 84u);
    put_apr_hdr(buf, 84u, APR_SVC_AFE, 0u, 0u, token, AFE_PORT_CMD_SET_PARAM_V2);
    put_le16(buf + 20u, AFE_PORT_ID_PRIMARY_TDM_RX);
    put_le16(buf + 22u, 48u); /* 12 + 36 */
    put_le32(buf + 36u, AFE_MODULE_AUDIO_DEV_INTERFACE);
    put_le32(buf + 40u, AFE_PARAM_ID_TDM_CONFIG);
    put_le16(buf + 44u, 36u);
    /* tdm_cfg (machine_bengal.c + tb128fu.dts): 4ch 48kHz S32_LE, 4 slots x 32b, slot_mask 0x0f */
    put_le32(buf + 48u, 1u);        /* minor_version */
    put_le32(buf + 52u, 4u);        /* num_channels */
    put_le32(buf + 56u, 48000u);    /* sample_rate */
    put_le32(buf + 60u, 32u);       /* bit_width */
    put_le16(buf + 64u, 0u);        /* LINEAR_PCM */
    put_le16(buf + 66u, 2u);        /* sync_mode = 2 (dts) */
    put_le16(buf + 68u, 1u);        /* sync_src = 1 internal (dts) */
    put_le16(buf + 70u, 4u);        /* nslots_per_frame */
    put_le16(buf + 72u, 0u);        /* ctrl_data_out_enable */
    put_le16(buf + 74u, 1u);        /* ctrl_invert_sync_pulse (dts) */
    put_le16(buf + 76u, 1u);        /* ctrl_sync_data_delay (dts) */
    put_le16(buf + 78u, 32u);       /* slot_width */
    put_le32(buf + 80u, 0x000fu);   /* slot_mask */
    return 84u;
}

uint32_t apr_build_afe_pri_tdm_slot_map(uint8_t *buf, uint32_t token) {
    /* 20B APR + 16B set_param_v2 + 12B param_hdr + 76B slot_map (0x4c) = 124B */
    memset(buf, 0, 124u);
    put_apr_hdr(buf, 124u, APR_SVC_AFE, 0u, 0u, token, AFE_PORT_CMD_SET_PARAM_V2);
    put_le16(buf + 20u, AFE_PORT_ID_PRIMARY_TDM_RX);
    put_le16(buf + 22u, 88u); /* 12 + 76 */
    put_le32(buf + 36u, AFE_MODULE_TDM);
    put_le32(buf + 40u, AFE_PARAM_ID_PORT_SLOT_MAP_CFG);
    put_le16(buf + 44u, 76u);
    put_le32(buf + 48u, 1u);  /* minor_version */
    put_le16(buf + 52u, 4u);  /* num_channel */
    put_le16(buf + 54u, 32u); /* bitwidth */
    put_le32(buf + 56u, 0u);  /* data_align_type = MSB */
    put_le16(buf + 60u, 0u);
    put_le16(buf + 62u, 4u);
    put_le16(buf + 64u, 8u);
    put_le16(buf + 66u, 12u);
    return 124u;
}

uint32_t apr_build_afe_port_cmd(uint8_t *buf, uint32_t token, uint16_t port_id, uint32_t opcode) {
    /* 24B (0x18), matching audio_q6_part2.c:914 */
    memset(buf, 0, 24u);
    put_apr_hdr(buf, 24u, APR_SVC_AFE, 0u, 0u, token, opcode);
    put_le16(buf + 20u, port_id);
    return 24u;
}

uint32_t apr_build_adm_open_v5(uint8_t *buf, uint32_t token, uint16_t port_id, uint32_t rate, uint16_t ch, uint16_t bits) {
    /* 48B (0x30), matching audio_q6_part2.c:596 */
    memset(buf, 0, 48u);
    put_apr_hdr(buf, 48u, APR_SVC_ADM, port_id, port_id, token, ADM_CMD_DEVICE_OPEN_V5);
    put_le16(buf + 20u, 0u);                        /* flags */
    put_le16(buf + 22u, 1u);                        /* mode_of_operation = RX (1) */
    put_le16(buf + 24u, port_id);                   /* endpoint_id_1 */
    put_le16(buf + 26u, 0xffffu);                   /* endpoint_id_2 unused */
    put_le32(buf + 28u, ADM_TOPOLOGY_ID_DEFAULT);   /* 0x10314 */
    put_le16(buf + 32u, ch);
    put_le16(buf + 34u, bits);
    put_le32(buf + 36u, rate);
    for (uint16_t i = 0u; i < ch && i < 8u; ++i) buf[40u + i] = (uint8_t)(i + 1u);
    return 48u;
}

uint32_t apr_build_adm_matrix_map_rx(uint8_t *buf, uint32_t token, uint16_t session_id, uint16_t copp_id) {
    /* 36B (0x24), matching audio_q6_part2.c:760 */
    memset(buf, 0, 36u);
    put_apr_hdr(buf, 36u, APR_SVC_ADM, 0u, 0u, token, ADM_CMD_MATRIX_MAP_ROUTINGS_V5);
    put_le32(buf + 20u, 0u); /* matrix_id = 0 (RX) */
    put_le32(buf + 24u, 1u); /* num_sessions = 1 */
    put_le16(buf + 28u, session_id);
    put_le16(buf + 30u, 1u); /* num_copps = 1 */
    put_le16(buf + 32u, copp_id);
    return 36u;
}

uint32_t apr_build_asm_open_write_v3(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id, uint16_t bits) {
    /* 36B (0x24), matching audio_q6.c:1460 */
    memset(buf, 0, 36u);
    const uint16_t port = (uint16_t)(((uint16_t)session_id << 8) | stream_id);
    put_apr_hdr(buf, 36u, APR_SVC_ASM, port, port, token, ASM_STREAM_CMD_OPEN_WRITE_V3);
    put_le32(buf + 20u, 0u); /* mode_flags: legacy sync stream */
    put_le16(buf + 24u, 0u); /* sink_endpointype = matrix */
    put_le16(buf + 26u, bits);
    put_le32(buf + 28u, ASM_TOPOLOGY_ID_NONE);
    put_le32(buf + 32u, ASM_MEDIA_FMT_MULTI_CH_PCM_V2);
    return 36u;
}

uint32_t apr_build_asm_media_fmt_pcm(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                     uint32_t rate, uint16_t ch, uint16_t bits) {
    /* 20B APR + 4B fmt_blk_size + 20B multi_ch_pcm_v2 = 44B */
    memset(buf, 0, 44u);
    const uint16_t port = (uint16_t)(((uint16_t)session_id << 8) | stream_id);
    put_apr_hdr(buf, 44u, APR_SVC_ASM, port, port, token, ASM_DATA_CMD_MEDIA_FMT_UPD_V2);
    put_le32(buf + 20u, 20u); /* fmt_blk_size */
    put_le16(buf + 24u, ch);
    put_le16(buf + 26u, bits);
    put_le32(buf + 28u, rate);
    put_le16(buf + 32u, 1u);  /* is_signed = 1 */
    put_le16(buf + 34u, 0u);
    for (uint16_t i = 0u; i < ch && i < 8u; ++i) buf[36u + i] = (uint8_t)(i + 1u);
    return 44u;
}

uint32_t apr_build_asm_mem_map(uint8_t *buf, uint32_t token, uint64_t phys_or_iova, uint32_t size_bytes) {
    /* 20B APR + 8B header + 12B region = 40B */
    memset(buf, 0, 40u);
    put_apr_hdr(buf, 40u, APR_SVC_ASM, 0u, 0u, token, ASM_CMD_SHARED_MEM_MAP_REGIONS);
    put_le16(buf + 20u, ADSP_MEM_MAP_SHMEM8_4K_POOL);
    put_le16(buf + 22u, 1u); /* num_regions */
    put_le32(buf + 24u, 0u); /* property_flag = physical/direct */
    put_le32(buf + 28u, (uint32_t)(phys_or_iova & 0xffffffffu));
    put_le32(buf + 32u, (uint32_t)(phys_or_iova >> 32));
    put_le32(buf + 36u, size_bytes);
    return 40u;
}

uint32_t apr_build_asm_run_v2(uint8_t *buf, uint32_t token, uint8_t session_id) {
    /* 20B APR + 12B run_v2 = 32B */
    memset(buf, 0, 32u);
    const uint16_t port = (uint16_t)((uint16_t)session_id << 8);
    put_apr_hdr(buf, 32u, APR_SVC_ASM, port, port, token, ASM_SESSION_CMD_RUN_V2);
    return 32u;
}

uint32_t apr_build_asm_write_v2(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint64_t addr, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id) {
    /* 52B (0x34), matching audio_q6.c:1665 */
    memset(buf, 0, 52u);
    const uint16_t port = (uint16_t)(((uint16_t)session_id << 8) | stream_id);
    put_apr_hdr(buf, 52u, APR_SVC_ASM, port, port, token, ASM_DATA_CMD_WRITE_V2);
    put_le32(buf + 20u, (uint32_t)(addr & 0xffffffffu));
    put_le32(buf + 24u, (uint32_t)(addr >> 32));
    put_le32(buf + 28u, mem_map_handle);
    put_le32(buf + 32u, size_bytes);
    put_le32(buf + 36u, seq_id);
    put_le32(buf + 40u, 0u);          /* timestamp_lsw */
    put_le32(buf + 44u, 0u);          /* timestamp_msw */
    put_le32(buf + 48u, 0x80000000u); /* NO_TIMESTAMP flag (audio_q6.c:1674) */
    return 52u;
}

bool apr_parse_reply(const uint8_t *pkt, uint32_t len, AprReply *out) {
    if (!pkt || !out || len < 20u) return false;
    memset(out, 0, sizeof(*out));
    out->src_svc = pkt[4];
    out->src_port = get_le16(pkt + 6u);
    out->token = get_le32(pkt + 12u);
    out->opcode = get_le32(pkt + 16u);
    if (len >= 24u) out->w0 = get_le32(pkt + 20u);
    if (len >= 28u) out->w1 = get_le32(pkt + 24u);
    return true;
}

void adsp_expand_s16_2ch_to_s32_4ch(const int16_t *src, int32_t *dst, uint32_t frames) {
    for (uint32_t i = 0u; i < frames; ++i) {
        const int32_t l = (int32_t)((uint32_t)(uint16_t)src[i * 2u + 0u] << 16);
        const int32_t r = (int32_t)((uint32_t)(uint16_t)src[i * 2u + 1u] << 16);
        dst[i * 4u + 0u] = l;
        dst[i * 4u + 1u] = l;
        dst[i * 4u + 2u] = r;
        dst[i * 4u + 3u] = r;
    }
}
