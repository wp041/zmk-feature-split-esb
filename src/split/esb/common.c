/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include "common.h"
#include "app_esb.h"
#include "diag.h"

#include <zephyr/sys/crc.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
#define ESB_MSG_POSTFIX_SIZE sizeof(struct esb_msg_postfix)
#else
#define ESB_MSG_POSTFIX_SIZE 0
#endif

/* Largest message in a TX ring: what goes over the air, then the meta. */
#define ESB_TX_MSG_MAX (CONFIG_ESB_MAX_PAYLOAD_LENGTH + sizeof(struct esb_msg_meta))

/* Guards every TX ring. A message is put in whole and taken out whole under
 * it, so the ESB event ISR can never see a message that is half written. */
static struct k_spinlock tx_ring_lock;

int zmk_split_esb_tx_put(struct zmk_split_esb_state *state, uint8_t *env, size_t env_len,
                         uint16_t msg_id, uint8_t max_retry, uint16_t *put_msg_id) {
    uint8_t msg[ESB_TX_MSG_MAX];
    size_t len = env_len + ESB_MSG_POSTFIX_SIZE + sizeof(struct esb_msg_meta);

    if (env_len < sizeof(struct esb_msg_prefix) || len > sizeof(msg)) {
        LOG_WRN("Message too large to send (%u)", (unsigned int)len);
        return -EMSGSIZE;
    }

    int ret = 0;
    k_spinlock_key_t key = k_spin_lock(&tx_ring_lock);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    if (msg_id == 0) {
        /* Number the message here, under the lock, so the numbers enter the
         * ring in order even when two threads send at once. A message
         * dropped below keeps its number, so the central sees the gap. */
        msg_id = zmk_split_esb_diag_next_seq();
        zmk_split_esb_diag_stamp_seq(env, msg_id);
    }
#endif
    if (ring_buf_space_get(state->tx_buf) < len) {
        ret = -ENOSPC;
    } else {
        memcpy(msg, env, env_len);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
        struct esb_msg_postfix postfix = {.crc = crc32_ieee(env, env_len)};
        memcpy(&msg[env_len], &postfix, sizeof(postfix));
#endif
        struct esb_msg_meta meta = {.msg_id = msg_id, .max_retry = max_retry};
        memcpy(&msg[env_len + ESB_MSG_POSTFIX_SIZE], &meta, sizeof(meta));
        ring_buf_put(state->tx_buf, msg, len);
        if (put_msg_id) {
            *put_msg_id = msg_id;
        }
    }
    k_spin_unlock(&tx_ring_lock, key);
    return ret;
}

/* Takes the message at the head of the TX ring into buf. Returns its length
 * (envelope, postfix and meta), 0 if the ring holds no whole message, or
 * -EINVAL if the ring does not start with a message (the ring is then
 * emptied). Called with tx_ring_lock held. */
static int take_message_locked(struct ring_buf *tx_buf, uint8_t *buf, size_t buf_size) {
    uint32_t used = ring_buf_size_get(tx_buf);
    struct esb_msg_prefix prefix;

    if (used == 0) {
        return 0;
    }
    if (used < sizeof(prefix)) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_SKIP_LT12);
#endif
        return 0;
    }
    ring_buf_peek(tx_buf, (uint8_t *)&prefix, sizeof(prefix));
    if (memcmp(prefix.magic_prefix, ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
               sizeof(prefix.magic_prefix)) != 0) {
        LOG_WRN("TX ring does not start with a message, resetting it");
        ring_buf_reset(tx_buf);
        return -EINVAL;
    }
    size_t len = sizeof(prefix) + prefix.payload_size + ESB_MSG_POSTFIX_SIZE +
                 sizeof(struct esb_msg_meta);
    if (len > buf_size) {
        LOG_WRN("TX ring message too large (%u), resetting it", (unsigned int)len);
        ring_buf_reset(tx_buf);
        return -EINVAL;
    }
    if (used < len) {
        /* puts are whole messages, so this is not expected */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_SKIP_LT12);
#endif
        return 0;
    }
    ring_buf_get(tx_buf, buf, len);
    return len;
}

void zmk_split_esb_tx(struct zmk_split_esb_state *state) {
    uint8_t buf[ESB_TX_MSG_MAX];
    k_spinlock_key_t key = k_spin_lock(&tx_ring_lock);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_consumer_enter();
#endif

    /* Move whole messages, oldest first, while the radio queue has room. One
     * message becomes one ESB payload. At most a few per call, to keep the
     * time with interrupts locked short: every TX result calls this again. */
    for (int n = 0; n < 8 && zmk_split_esb_tx_room() > 0; n++) {
        int len = take_message_locked(state->tx_buf, buf, sizeof(buf));
        if (len <= 0) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            if (len < 0) {
                zmk_split_esb_diag_inc(DIAG_BAD_START);
            }
#endif
            break;
        }

        size_t meta_offset = len - sizeof(struct esb_msg_meta);
        struct esb_msg_meta meta;
        memcpy(&meta, &buf[meta_offset], sizeof(meta));
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_on_consume(buf, meta_offset, meta.msg_id, meta.max_retry);
#endif

        app_esb_data_t tx_data = {
            .pipe = state->tx_pipe,
            .data = buf,
            .len = meta_offset,
            .msg_id = meta.msg_id,
            .max_retry = meta.max_retry
        };
        zmk_split_esb_send(&tx_data);
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_consumer_exit();
#endif
    k_spin_unlock(&tx_ring_lock, key);
}

static K_SEM_DEFINE(esb_cb_sem, 1, 1);

void zmk_split_esb_cb(app_esb_event_t *event, struct zmk_split_esb_state *state) {
    switch(event->evt_type) {
        case APP_ESB_EVT_TX_SUCCESS:
            // LOG_DBG("ESB TX sent");
            if (!ring_buf_is_empty(state->tx_buf)) {
                zmk_split_esb_tx(state);
            }
            break;
        case APP_ESB_EVT_TX_FAIL:
            // LOG_WRN("ESB TX failed");
            if (!ring_buf_is_empty(state->tx_buf)) {
                zmk_split_esb_tx(state);
            }
            break;
        case APP_ESB_EVT_RX:
            // LOG_DBG("ESB RX received: {%d} %d", event->pipe, event->data_length);

            struct ring_buf *rx_buf = &state->rx_bufs[event->pipe];

            if (ring_buf_space_get(rx_buf) < event->data_length) {
                LOG_WRN("No room to receive (have %d but only space for %d/%d)",
                        event->data_length, ring_buf_space_get(rx_buf), 
                        ring_buf_capacity_get(rx_buf));
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                zmk_split_esb_diag_rx_noroom(event->pipe, event->data_length);
#endif
                break;
            }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_rx_put(event->pipe, rx_buf);
#endif

            size_t received = ring_buf_put(rx_buf, event->buf, event->data_length);
            if (received < event->data_length) {
                LOG_ERR("RX overrun! %d < %d", received, event->data_length);
                break;
            }

            // LOG_DBG("RX + %3d and now buffer is %3d", received, ring_buf_size_get(&rx_buf));
            if (state->process_rx_callback) {
                state->process_rx_callback(event->pipe);
            }

            break;
        default:
            LOG_ERR("Unknown APP ESB event!");
            break;
    }
}

int zmk_split_esb_get_item(struct ring_buf *rx_buf, uint8_t *env, size_t env_size) {
    // RX buffer only has prefix + postfix
    while (ring_buf_size_get(rx_buf) > (sizeof(struct esb_msg_prefix) 
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
            + sizeof(struct esb_msg_postfix)
#endif
    )) {
        struct esb_msg_prefix prefix;

        __ASSERT_EVAL(
            (void)ring_buf_peek(rx_buf, (uint8_t *)&prefix, sizeof(prefix)),
            uint32_t peek_read = ring_buf_peek(rx_buf, (uint8_t *)&prefix, sizeof(prefix)),
            peek_read == sizeof(prefix), "Somehow read less than we expect from the RX buffer");

        if (memcmp(&prefix.magic_prefix, &ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                   sizeof(prefix.magic_prefix)) != 0) {
            LOG_WRN("Multiple prefix mismatches, resetting buffer");
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_rx_prefix_err(rx_buf);
#endif
            ring_buf_reset(rx_buf);

            // // LOG_WRN("Prefix mismatch, skipping 1 byte to realign");
            // // Drop a single byte to let the stream re-align
            // uint8_t dummy;
            // ring_buf_get(rx_buf, &dummy, 1);

            return -EINVAL;
        }

        size_t payload_to_read = sizeof(prefix) + prefix.payload_size;

        if (payload_to_read > env_size) {
            LOG_WRN("Invalid message with payload %d bigger than expected max %d", 
                payload_to_read, env_size);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_rx_size_err(payload_to_read, env_size);
#endif
            ring_buf_reset(rx_buf);
            return -EINVAL;
        }

        if (ring_buf_size_get(rx_buf) < (payload_to_read 
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
            + sizeof(struct esb_msg_postfix)
#endif
        )) {
            return -EAGAIN;
        }

        // Now that prefix matches, read it out so we can read the rest of the payload.
        __ASSERT_EVAL((void)ring_buf_get(rx_buf, env, payload_to_read),
                      uint32_t read = ring_buf_get(rx_buf, env, payload_to_read),
                      read == payload_to_read,
                      "Somehow read less than we expect from the RX buffer");

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
        struct esb_msg_postfix postfix;
        __ASSERT_EVAL((void)ring_buf_get(rx_buf, (uint8_t *)&postfix, sizeof(postfix)),
                      uint32_t read = ring_buf_get(rx_buf, (uint8_t *)&postfix, sizeof(postfix)),
                      read == sizeof(postfix),
                      "Somehow read less of the postfix than we expect from the RX buffer");

        // LOG_HEXDUMP_DBG(&postfix, sizeof(postfix), "postfix");

        uint32_t crc = crc32_ieee(env, payload_to_read);

        if (crc != postfix.crc) {
            LOG_WRN("Data corruption in received peripheral event, resetting buffer (%d vs %d)",
                    crc, postfix.crc);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_rx_crc_err(env, payload_to_read, crc, (const uint8_t *)&postfix);
#endif
            return -EINVAL;
        }
#endif

        return 0;
    }

    return -EAGAIN;
}
