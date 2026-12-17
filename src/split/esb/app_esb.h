/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#ifndef __APP_ESB_H
#define __APP_ESB_H

#include <zephyr/kernel.h>

typedef enum {
    APP_ESB_EVT_TX_SUCCESS,
    APP_ESB_EVT_TX_FAIL,
    APP_ESB_EVT_RX
} app_esb_event_type_t;

typedef enum {
    APP_ESB_MODE_PTX,
    APP_ESB_MODE_PRX
} app_esb_mode_t;

typedef struct {
    app_esb_event_type_t evt_type;
    uint8_t pipe;
    uint8_t *buf;
    uint32_t data_length;
} app_esb_event_t;

typedef struct {
    uint8_t pipe;
    uint8_t *data;
    uint32_t len;
    uint16_t msg_id;
    uint8_t max_retry;
} app_esb_data_t;

typedef struct {
    app_esb_mode_t mode;
} app_esb_config_t;

typedef void (*app_esb_callback_t)(app_esb_event_t *event);

/* PTX: what the radio did with one message. */
typedef enum {
    APP_ESB_TX_STARTED,   /* it went on the air (first attempt) */
    APP_ESB_TX_DELIVERED, /* the central acknowledged it */
    APP_ESB_TX_DROPPED,   /* given up on after its retries, or never sent */
} app_esb_tx_result_t;

/* Called from the ESB event ISR, or from a thread with the TX path locked:
 * keep it short and do not send anything from it. data is the message as it
 * goes on the air (one message per payload). */
typedef void (*app_esb_tx_hook_t)(app_esb_tx_result_t result, uint16_t msg_id,
                                  const uint8_t *data, uint32_t len);

/* PTX: sets the hook told about every message (NULL: none). */
void zmk_split_esb_set_tx_hook(app_esb_tx_hook_t hook);

struct esb_simple_addr {
    uint8_t base_0[4];
    uint8_t base_1[4];
    uint8_t prefix[8];
};

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
uint8_t esb_rf_ch_hop();
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

int zmk_split_esb_init(app_esb_mode_t mode, app_esb_callback_t callback);

int zmk_split_esb_set_enable(bool enabled);

int zmk_split_esb_send(app_esb_data_t *tx_packet);

/* Free slots in the queue zmk_split_esb_send() puts messages into. */
uint32_t zmk_split_esb_tx_room(void);

/* Nothing queued for the radio and nothing in the air. */
bool zmk_split_esb_radio_quiet(void);

#endif
