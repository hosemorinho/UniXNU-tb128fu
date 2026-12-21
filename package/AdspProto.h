/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C SM6225 SMEM private partition, GLINK SMEM v1 (intent-based), APR v2,
 * and Q6AFE / Q6ADM / Q6ASM audio packet protocol implementation for TB128FU.
 *
 * All packet sizes, opcodes, and field offsets match stock audio_apr.ko and audio_q6.ko
 * Ghidra decompilations (Primary TDM1 RX port 0x9000, 4ch S32_LE @ 48 kHz / 6.144 MHz).
 */
#ifndef TB128FU_ADSP_PROTO_H
#define TB128FU_ADSP_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==== SMEM private partition constants (Linux drivers/soc/qcom/smem.c) ==== */
#define SMEM_HOST_APPS                  0u
#define SMEM_HOST_ADSP                  2u
#define SMEM_GLINK_XPRT_DESC            478u
#define SMEM_GLINK_XPRT_FIFO_0          479u    /* APPS -> ADSP TX FIFO (16 KiB) */
#define SMEM_GLINK_XPRT_FIFO_1          480u    /* ADSP -> APPS RX FIFO */
#define SMEM_GLINK_TX_FIFO_SIZE         16384u

/* ==== GLINK native v1 commands (Linux drivers/rpmsg/qcom_glink_native.c) ==== */
#define GLINK_CMD_VERSION               0u
#define GLINK_CMD_VERSION_ACK           1u
#define GLINK_CMD_OPEN                  2u
#define GLINK_CMD_CLOSE                 3u
#define GLINK_CMD_OPEN_ACK              4u
#define GLINK_CMD_INTENT                5u
#define GLINK_CMD_RX_DONE               6u
#define GLINK_CMD_RX_INTENT_REQ         7u
#define GLINK_CMD_RX_INTENT_REQ_ACK     8u
#define GLINK_CMD_TX_DATA               9u
#define GLINK_CMD_CLOSE_ACK             11u
#define GLINK_CMD_TX_DATA_CONT          12u
#define GLINK_CMD_READ_NOTIF            13u
#define GLINK_CMD_RX_DONE_W_REUSE       14u
#define GLINK_CMD_SIGNALS               15u

/* ==== APR v2 & Q6AFE/ADM/ASM opcodes (verified from stock audio_apr.ko / audio_q6.ko) ==== */
#define APR_HDR_FIELD_20B               0x0250u
#define APR_DOMAIN_ADSP                 0x04u
#define APR_DOMAIN_APPS                 0x05u
#define APR_SVC_AFE                     0x04u
#define APR_SVC_ASM                     0x07u
#define APR_SVC_ADM                     0x08u
#define APRV2_IBASIC_RSP_RESULT         0x000110e8u

#define AFE_PORT_ID_PRIMARY_TDM_RX      0x9000u
#define AFE_PORT_CMD_DEVICE_START       0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP        0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2       0x000100efu
#define AFE_SVC_CMD_SET_PARAM           0x000100f3u
#define AFE_MODULE_AUDIO_DEV_INTERFACE  0x0001020cu
#define AFE_PARAM_ID_TDM_CONFIG         0x0001029du
#define AFE_MODULE_TDM                  0x0001028au
#define AFE_PARAM_ID_PORT_SLOT_MAP_CFG  0x00010297u
#define AFE_MODULE_CLOCK_SET            0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET          0x00010290u
#define AFE_CLK_ID_PRI_TDM_IBIT         0x00000100u

#define ADM_CMD_DEVICE_OPEN_V5          0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5       0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5         0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5  0x00010325u
#define ADM_TOPOLOGY_ID_DEFAULT         0x00010314u

#define ASM_STREAM_CMD_OPEN_WRITE_V3    0x00010db3u
#define ASM_STREAM_CMD_CLOSE            0x00010bcdu
#define ASM_DATA_CMD_MEDIA_FMT_UPD_V2   0x00010d98u
#define ASM_MEDIA_FMT_MULTI_CH_PCM_V2   0x00010da5u
#define ASM_TOPOLOGY_ID_NONE            0x00010be4u
#define ASM_CMD_SHARED_MEM_MAP_REGIONS  0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP       0x00010d93u
#define ASM_SESSION_CMD_RUN_V2          0x00010daau
#define ASM_DATA_CMD_WRITE_V2           0x00010dabu
#define ASM_DATA_EVENT_WRITE_DONE_V2    0x00010d99u
#define ADSP_MEM_MAP_SHMEM8_4K_POOL     3u

typedef struct {
    uint8_t *smem_base;
    size_t smem_size;
    uint8_t *part_base;
    uint32_t part_size;
    uint32_t cacheline;
    void (*hwlock_acquire)(void *ctx);
    void (*hwlock_release)(void *ctx);
    void *hwlock_ctx;
} SmemPart;

/* Locates the SMEM private partition between SMEM_HOST_APPS (0) and remote_host (2 for ADSP). */
int smem_find_partition(SmemPart *p, void *smem_va, size_t smem_size, uint16_t remote_host,
                        void (*lock_fn)(void *), void (*unlock_fn)(void *), void *lock_ctx);

/* Looks up an item (checks both uncached and cached areas of the private partition). */
void *smem_part_get(const SmemPart *p, uint16_t item, uint32_t *out_size);

/* Allocates an uncached item in the private partition (or returns existing item if already allocated). */
void *smem_part_alloc(SmemPart *p, uint16_t item, uint32_t size, uint32_t *out_size);

/* ==== GLINK SMEM transport state ==== */
#define ADSP_GLINK_MAX_REMOTE_INTENTS   32u
#define ADSP_GLINK_MAX_RX_PKT           1024u

typedef struct {
    uint32_t riid;
    uint32_t size;
    bool valid;
    bool in_use;
} AdspRemoteIntent;

typedef struct {
    volatile uint32_t *tx_tail;
    volatile uint32_t *tx_head;
    volatile uint32_t *rx_tail;
    volatile uint32_t *rx_head;
    uint8_t *tx_fifo;
    uint32_t tx_len;
    uint8_t *rx_fifo;
    uint32_t rx_len;
    void (*doorbell)(void *ctx);
    void (*on_rx)(void *ctx, const uint8_t *data, uint32_t len);
    void *ctx;

    bool versioned;
    bool local_opened;
    bool remote_opened;
    uint16_t lcid;
    uint16_t rcid;
    uint32_t next_liid;
    AdspRemoteIntent rintents[ADSP_GLINK_MAX_REMOTE_INTENTS];

    /* Reassembly buffer for multi-chunk TX_DATA / TX_DATA_CONT */
    uint8_t rx_buf[ADSP_GLINK_MAX_RX_PKT];
    uint32_t rx_buf_len;
    uint32_t rx_cur_liid;
    bool rx_in_progress;

    uint32_t cmds_rx;
    uint32_t tx_pkts;
    uint32_t rx_pkts;
    uint32_t unknown_cmds;
} AdspGlink;

/* Initializes GLINK over SMEM items 478 (desc) & 479 (TX FIFO 16 KiB). */
int adsp_glink_init(AdspGlink *g, SmemPart *part, void (*doorbell)(void *),
                    void (*on_rx)(void *, const uint8_t *, uint32_t), void *ctx);

/* Attaches ADSP's RX FIFO (item 480) once ADSP allocates it after boot. Returns 1 if ready, 0 if not yet. */
int adsp_glink_attach_rx(AdspGlink *g, const SmemPart *part);

/* Initiates GLINK VERSION handshake. */
int adsp_glink_send_version(AdspGlink *g);

/* Opens channel (e.g. "apr_audio_svc") and advertises initial RX intents. */
int adsp_glink_open_channel(AdspGlink *g, const char *name);

/* Requests remote RX intents so host can send packets of `size` bytes. */
int adsp_glink_request_intent(AdspGlink *g, uint32_t size);

/* Sends an APR packet payload over the opened channel using an advertised remote intent.
 * Returns 0 on success, -2 if no free remote intent is available yet. */
int adsp_glink_send(AdspGlink *g, const void *payload, uint32_t len);

/* Polls and dispatches all complete GLINK commands in the RX FIFO. Returns number of commands processed. */
int adsp_glink_poll(AdspGlink *g);

/* ==== APR / Q6AFE / Q6ADM / Q6ASM packet builders (return packet byte length) ==== */
uint32_t apr_build_afe_pri_tdm_clk(uint8_t *buf, uint32_t token, uint32_t freq_hz, bool enable);
uint32_t apr_build_afe_pri_tdm_cfg(uint8_t *buf, uint32_t token);
uint32_t apr_build_afe_pri_tdm_slot_map(uint8_t *buf, uint32_t token);
uint32_t apr_build_afe_port_cmd(uint8_t *buf, uint32_t token, uint16_t port_id, uint32_t opcode);
uint32_t apr_build_adm_open_v5(uint8_t *buf, uint32_t token, uint16_t port_id, uint32_t rate, uint16_t ch, uint16_t bits);
uint32_t apr_build_adm_matrix_map_rx(uint8_t *buf, uint32_t token, uint16_t session_id, uint16_t copp_id);
uint32_t apr_build_asm_open_write_v3(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id, uint16_t bits);
uint32_t apr_build_asm_media_fmt_pcm(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                     uint32_t rate, uint16_t ch, uint16_t bits);
uint32_t apr_build_asm_mem_map(uint8_t *buf, uint32_t token, uint64_t phys_or_iova, uint32_t size_bytes);
uint32_t apr_build_asm_run_v2(uint8_t *buf, uint32_t token, uint8_t session_id);
uint32_t apr_build_asm_write_v2(uint8_t *buf, uint32_t token, uint8_t session_id, uint8_t stream_id,
                                uint64_t addr, uint32_t mem_map_handle, uint32_t size_bytes, uint32_t seq_id);

/* Parsed APR v2 reply summary */
typedef struct {
    uint8_t src_svc;
    uint16_t src_port;
    uint32_t token;
    uint32_t opcode;
    uint32_t w0;    /* IBASIC: cmd_opcode; ADM_OPEN_RSP: status; ASM_MAP_RSP: mem_map_handle */
    uint32_t w1;    /* IBASIC: status;     ADM_OPEN_RSP: copp_id (low 16) */
} AprReply;

bool apr_parse_reply(const uint8_t *pkt, uint32_t len, AprReply *out);

/* Expands stereo S16_LE PCM frames (CoreAudio ring) to 4-slot S32_LE Primary TDM frames (L, L, R, R). */
void adsp_expand_s16_2ch_to_s32_4ch(const int16_t *src, int32_t *dst, uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif
