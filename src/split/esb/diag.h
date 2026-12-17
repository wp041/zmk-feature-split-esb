/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * ESB split diagnostics (CONFIG_ZMK_SPLIT_ESB_DIAG).
 *
 * Counts what the transport does, stamps a per-peripheral sequence number
 * into bytes that ZMK does not use, relays the peripheral counters to the
 * central as "stats pages" and logs on the central.
 * Two things change behaviour on the central: a message that arrives a
 * second time (same sequence number and same bytes) is dropped, and the
 * auto-heal re-press is skipped when no message from that half went missing
 * since the key was pressed (see ESB_DIAG_RX_*).
 */

#pragma once

#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)

/* Event type bytes ESB_DIAG_TYPE_BASE.. carry peripheral stats pages. */
#define ESB_DIAG_TYPE_BASE 0xD0
#define ESB_DIAG_PAGES 12
#define ESB_DIAG_PAGE_VALUES 5
/* A stats page uses the same data size as an input event (12 bytes):
 * 5 x u16 values, then the u16 sequence number. */
#define ESB_DIAG_PAGE_DATA_SIZE 12

/* Sequence numbers are the meta msg_id: 1..ESB_DIAG_SEQ_MOD, then 1 again. */
#define ESB_DIAG_SEQ_MOD (UINT16_MAX - 1001)

enum esb_diag_ctr {
    /* page 0: link */
    DIAG_TX_OK,
    DIAG_TX_FAIL,
    DIAG_HOP_OK,
    DIAG_HOP_EBUSY,
    DIAG_OUTAGE_GT10MS,
    /* page 1: attempts needed for a successful TX */
    DIAG_ATT_1,
    DIAG_ATT_2,
    DIAG_ATT_3_4,
    DIAG_ATT_5_7,
    DIAG_ATT_8P,
    /* page 2: app level retry after TX_FAILED (app_esb.c) */
    DIAG_REQUEUE, /* the failed packet was sent again as it is */
    DIAG_FAIL_WRONG_ID,
    DIAG_DISPOSE,
    DIAG_LOST_INFLIGHT_KEY,
    DIAG_DUP_KEY_REQUEUE,
    /* page 3: producer/consumer races on the TX ring */
    DIAG_RACE_A,
    DIAG_RACE_B,
    DIAG_PROD_INTERLEAVE,
    DIAG_CONSUMER_NESTED,
    DIAG_ISR_CONSUME,
    /* page 4: shape of what is handed to the radio */
    DIAG_MULTI_ENV,
    DIAG_BAD_START,
    DIAG_FAKE_META,
    DIAG_SKIP_GT48,
    DIAG_SKIP_LT12, /* the TX ring held only part of a message */
    /* page 5: drops before the radio */
    DIAG_NOROOM_RESET, /* an event was dropped: the TX ring was full */
    DIAG_MSGQ_FULL,
    DIAG_MSGQ_FULL_KEY, /* a key event was dropped: the msgq or the TX ring was full */
    DIAG_MSGQ_PURGE,    /* an input event was dropped to keep TX ring room for keys */
    DIAG_PEEK_GET_MISMATCH,
    /* page 6: events issued on this half */
    DIAG_ISSUED_KEY,
    DIAG_ISSUED_INPUT,
    DIAG_ISSUED_SENSOR,
    DIAG_ISSUED_BATT,
    DIAG_ISSUED_PAGE,
    /* page 7: per channel (index 0 is the channel the central listens on) */
    DIAG_OK_CH0,
    DIAG_OK_CH_OTHER,
    DIAG_FAIL_CH0,
    DIAG_FAIL_CH_OTHER,
    DIAG_OUTAGE_GT50MS,
    /* page 8: ESB FIFO and retry table bookkeeping */
    DIAG_WRITE_ENOMEM,
    DIAG_WRITE_BUSY,
    DIAG_OK_WRONG_ID,
    DIAG_RETRY_ADD_FAIL,
    DIAG_TX_ERR_OTHER,
    /* page 9: gauges (not counters) */
    DIAG_G_RETRY_USED, /* most times one message was sent again */
    DIAG_G_MSGQ_HWM,
    DIAG_G_OUTAGE_MAX_MS,
    DIAG_G_RING_HWM,
    DIAG_G_UPTIME_S,
    /* page 10: key state reports, trackball motion added up */
    DIAG_KS_SENT,   /* key state reports queued */
    DIAG_KS_ACKED,  /* key state reports the central acknowledged */
    DIAG_IN_SENT,   /* trackball messages queued */
    DIAG_IN_MERGED, /* trackball reports added to the motion of a message not queued yet */
    DIAG_IN_LOST,   /* trackball messages the radio gave up on or never sent */
    /* page 11: heartbeats (CONFIG_ZMK_SPLIT_ESB_ORDER) */
    DIAG_HB_SENT,    /* heartbeats queued */
    DIAG_HB_URGENT,  /* of those, sent at once because a message was delivered late */
    DIAG_HB_BUSY,    /* heartbeat due but a message was on its way, so none was sent */
    DIAG_HB_QFAIL,   /* a heartbeat could not be queued */
    DIAG_ORD_STARTS, /* times this half went from idle to in use */
    DIAG_CTR_COUNT
};

BUILD_ASSERT(DIAG_CTR_COUNT == ESB_DIAG_PAGES * ESB_DIAG_PAGE_VALUES,
             "diag values must fill the stats pages exactly");

void zmk_split_esb_diag_inc(enum esb_diag_ctr ctr);

/* ---- peripheral: producer (peripheral.c) ---- */
bool zmk_split_esb_diag_is_page_type(uint8_t type);
size_t zmk_split_esb_diag_trailer_len(uint8_t type);
void zmk_split_esb_diag_count_issued(uint8_t type);
uint16_t zmk_split_esb_diag_next_seq(void);
void zmk_split_esb_diag_stamp_seq(uint8_t *env, uint16_t seq);
int zmk_split_esb_diag_prod_enter(void);
void zmk_split_esb_diag_prod_stage(int slot, uint8_t stage);
void zmk_split_esb_diag_prod_exit(int slot, uint32_t ring_used);
void zmk_split_esb_diag_fill_page(uint8_t page, uint8_t *data);

#define DIAG_STAGE_IDLE 0
#define DIAG_STAGE_IN_ENV 1
#define DIAG_STAGE_AFTER_ENV 2
#define DIAG_STAGE_AFTER_CRC 3

/* ---- both roles: TX ring consumer (common.c) ---- */
void zmk_split_esb_diag_consumer_enter(void);
void zmk_split_esb_diag_consumer_exit(void);
void zmk_split_esb_diag_on_consume(const uint8_t *buf, size_t len, uint16_t msg_id,
                                   uint8_t max_retry);

/* ---- both roles: radio wrapper (app_esb.c) ---- */
void zmk_split_esb_diag_tx_success(uint32_t tx_attempts, uint8_t ch_idx, uint16_t cur_msg_id);
void zmk_split_esb_diag_tx_failed(uint8_t ch_idx, uint16_t cur_msg_id);
void zmk_split_esb_diag_set_inflight(const uint8_t *data, size_t len, uint16_t msg_id);
void zmk_split_esb_diag_requeue(const uint8_t *data, size_t len, uint16_t msg_id);
void zmk_split_esb_diag_dispose(void);
void zmk_split_esb_diag_msgq_level(uint32_t used);
void zmk_split_esb_diag_msgq_full(const uint8_t *data, size_t len);
void zmk_split_esb_diag_hop(int set_channel_ret);
/* Implemented in app_esb.c (they need its private state). */
uint16_t zmk_split_esb_diag_retry_used(void);
bool zmk_split_esb_diag_radio_quiet(void);

/* ---- central: RX side (app_esb.c / common.c / central.c) ---- */
void zmk_split_esb_diag_rx(uint8_t pipe, int8_t rssi, const uint8_t *data, size_t len);
void zmk_split_esb_diag_rx_put(uint8_t pipe, struct ring_buf *rx_buf);
void zmk_split_esb_diag_rx_noroom(uint8_t pipe, uint32_t len);
void zmk_split_esb_diag_central_init(struct ring_buf *rx_bufs, size_t count);
void zmk_split_esb_diag_set_pipe(uint8_t pipe);
void zmk_split_esb_diag_rx_prefix_err(struct ring_buf *rx_buf);
void zmk_split_esb_diag_rx_size_err(size_t payload_to_read, size_t env_size);
void zmk_split_esb_diag_rx_crc_err(const uint8_t *env, size_t env_len, uint32_t crc,
                                   const uint8_t *postfix);
void zmk_split_esb_diag_item_result(uint8_t pipe, int err, struct ring_buf *rx_buf);
void zmk_split_esb_diag_pipe_done(uint8_t pipe, struct ring_buf *rx_buf);
/* zmk_split_esb_diag_on_rx_item() result bits */
/* A diag stats page, or a copy of a message already handled: must not reach ZMK. */
#define ESB_DIAG_RX_CONSUMED BIT(0)
/* A press of a key that is already down, and every message from that half
 * since that key went down has arrived: its release was not lost. */
#define ESB_DIAG_RX_REPRESS_REDUNDANT BIT(1)
/* The message came after a later one from the same half (or again): it is
 * not the newest word from that half. */
#define ESB_DIAG_RX_OUT_OF_ORDER BIT(2)
int zmk_split_esb_diag_on_rx_item(uint8_t pipe, const uint8_t *env);
/* central.c released a key because the key state report of its half has it up. */
void zmk_split_esb_diag_key_synced_release(uint8_t src, uint8_t pos);
/* A key state report has a key down that the central has up (its press was
 * lost; logged once until the key goes up or is pressed). */
void zmk_split_esb_diag_key_state_miss(uint8_t src, uint8_t pos);

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG) */
