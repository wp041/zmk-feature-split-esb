/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <sys/types.h>

#include <zephyr/sys/ring_buffer.h>
#include <zephyr/device.h>

#include <zmk/split/transport/types.h>
#include "app_esb.h"

#define ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX "ZmKe"

/* Event type of a key state report (CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC): the
 * keys of a peripheral that are down, one bit per key position. It is not a
 * ZMK event type: the central handles it and never passes it on to ZMK. */
#define ZMK_SPLIT_ESB_KEY_STATE_TYPE 0xC0
/* The bits cover key positions 0..79. */
#define ZMK_SPLIT_ESB_KEY_STATE_BYTES 10
#define ZMK_SPLIT_ESB_KEY_STATE_POSITIONS (ZMK_SPLIT_ESB_KEY_STATE_BYTES * 8)
/* Event data size on the air: the bits, then 2 bytes the diagnostics stamp
 * the sequence number into (the same size as an input event). */
#define ZMK_SPLIT_ESB_KEY_STATE_DATA_SIZE 12

/* Event type of a heartbeat (CONFIG_ZMK_SPLIT_ESB_ORDER): no data, only the
 * trailers. It tells the central how far that peripheral's messages have got;
 * the central never passes it on to ZMK. */
#define ZMK_SPLIT_ESB_HEARTBEAT_TYPE 0xC1

/* Time trailer (CONFIG_ZMK_SPLIT_ESB_ORDER): the last bytes of every event a
 * peripheral sends, after the event data and the diag sequence trailer:
 * - u32 (LE): the peripheral's k_uptime_get_32() when it queued the event,
 * - u8: how much longer the peripheral promises to send something at least
 *   every heartbeat interval, in ZMK_SPLIT_ESB_ORDER_ACTIVE_UNIT_MS (rounded
 *   down; 0: no promise). */
#define ZMK_SPLIT_ESB_TIME_TRAILER_LEN 5
#define ZMK_SPLIT_ESB_ORDER_ACTIVE_UNIT_MS 16

struct esb_msg_prefix {
    uint8_t magic_prefix[sizeof(ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX) - 1];
    uint8_t payload_size;
} __packed;

struct esb_command_payload {
    uint8_t source;
    struct zmk_split_transport_central_command cmd;
} __packed;

struct esb_command_envelope {
    struct esb_msg_prefix prefix;
    struct esb_command_payload payload;
} __packed;

struct esb_event_payload {
    uint8_t source;
    struct zmk_split_transport_peripheral_event event;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    /* The time trailer goes right after the event data, so it lands in the
     * unused part of the event for small events and here for the largest. */
    uint8_t trailer_room[ZMK_SPLIT_ESB_TIME_TRAILER_LEN];
#endif
} __packed;

struct esb_event_envelope {
    struct esb_msg_prefix prefix;
    struct esb_event_payload payload;
} __packed;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
struct esb_msg_postfix {
    uint32_t crc;
} __packed;
#endif

struct esb_msg_meta {
    uint16_t msg_id;
    uint8_t max_retry;
} __packed;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
#define ESB_MSG_EXTRA_SIZE (sizeof(struct esb_msg_prefix) + sizeof(struct esb_msg_postfix) + sizeof(struct esb_msg_meta))
#else
#define ESB_MSG_EXTRA_SIZE (sizeof(struct esb_msg_prefix) + sizeof(struct esb_msg_meta))
#endif

typedef void (*zmk_split_esb_process_rx_callback_t)(uint8_t pipe);

struct zmk_split_esb_state {
    uint8_t tx_pipe;
    zmk_split_esb_process_rx_callback_t process_rx_callback;
    struct ring_buf *tx_buf;
    struct ring_buf *rx_bufs;
    /* Peripheral (CONFIG_ZMK_SPLIT_ESB_ORDER), NULL on the central: if set,
     * zmk_split_esb_tx_put() writes the time trailer into the last
     * ZMK_SPLIT_ESB_TIME_TRAILER_LEN bytes of every envelope, and calls it
     * with the TX ring locked and the time stamped, for the promise byte.
     * Keep it short. */
    uint8_t (*stamp_promise)(uint32_t now);
};

/* Bytes of data an event of this type carries before any trailer, or
 * -ENOTSUP. */
ssize_t zmk_split_esb_event_data_size(uint8_t type);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
/* Reads the time trailer of a raw event envelope (avail bytes). False if the
 * message has none (a peripheral without CONFIG_ZMK_SPLIT_ESB_ORDER). */
bool zmk_split_esb_read_time_trailer(const uint8_t *env, size_t avail, uint32_t *time,
                                     uint8_t *promise);
#endif

/* Puts one message (the envelope, its postfix and the meta) into the TX ring
 * in one piece. Returns -ENOSPC, without touching the ring, if it is full.
 * With CONFIG_ZMK_SPLIT_ESB_DIAG, msg_id 0 means: take the next sequence
 * number as msg_id and stamp it into the (event) envelope. If put_msg_id is
 * not NULL, it gets the msg_id the message was put with. */
int zmk_split_esb_tx_put(struct zmk_split_esb_state *state, uint8_t *env, size_t env_len,
                         uint16_t msg_id, uint8_t max_retry, uint16_t *put_msg_id);

/* Moves whole messages from the TX ring to the radio queue. */
void zmk_split_esb_tx(struct zmk_split_esb_state *state);

void zmk_split_esb_cb(app_esb_event_t *event, struct zmk_split_esb_state *state);

int zmk_split_esb_get_item(struct ring_buf *rx_buf, uint8_t *env, size_t env_size);
