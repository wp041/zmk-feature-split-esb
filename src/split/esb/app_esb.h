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

/* PRX: k_uptime_get_32() when the radio last received a packet on this pipe
 * (0: never). Updated as packets come in, before their messages are handled. */
uint32_t zmk_split_esb_last_rx_ms(uint8_t pipe);

#if defined(CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2) && (CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2 >= 0)
#define ZMK_SPLIT_ESB_RX_CH_SWITCH 1
/* Pipes counted per channel in struct zmk_split_esb_rx_ch_stats. */
#define ZMK_SPLIT_ESB_RX_CH_PIPES 3

/* PRX: how taking turns on the two channels went (counts since start). */
struct zmk_split_esb_rx_ch_stats {
    uint32_t switches; /* moves to the other channel */
    uint32_t waits;    /* looks again later: a packet or its ACK was on the air */
    uint32_t forced;   /* moves made although the radio still looked busy */
    uint32_t errors;   /* the ESB driver would not stop or start receiving */
    /* packets received per channel (0: ZMK_SPLIT_ESB_RF_CH, 1: the second one)
     * and pipe (pipes above ZMK_SPLIT_ESB_RX_CH_PIPES - 1 counted in the last) */
    uint32_t rx[2][ZMK_SPLIT_ESB_RX_CH_PIPES];
};

void zmk_split_esb_rx_ch_stats_get(struct zmk_split_esb_rx_ch_stats *out);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CENTRAL_NOISE)
#define ZMK_SPLIT_ESB_NOISE 1
/* RSSI samples are kept as the radio gives them: x is -x dBm. Bin b of a
 * histogram holds -(ZMK_SPLIT_ESB_NOISE_HIST_MIN + b) dBm, the first bin also
 * everything louder and the last everything quieter. */
#define ZMK_SPLIT_ESB_NOISE_HIST_MIN 30
#define ZMK_SPLIT_ESB_NOISE_HIST_BINS 90
/* Scanned channels: 0..80, 2400..2480 MHz. */
#define ZMK_SPLIT_ESB_NOISE_SCAN_CHS 81
/* RSSI samples taken in one visit to a scanned channel. */
#define ZMK_SPLIT_ESB_NOISE_SCAN_SAMPLES 8

/* PRX: one of the two channels listened to in turn. */
struct zmk_split_esb_noise_listen {
    uint16_t windows; /* windows that ended on this channel */
    uint16_t crc_err; /* ... in which a packet came with a bad CRC */
    uint16_t crc_ok;  /* ... in which a packet came with a good CRC */
    /* one sample as each window ended, taken while no packet was on the air */
    uint16_t hist[ZMK_SPLIT_ESB_NOISE_HIST_BINS];
};

/* PRX: the visits to one scanned channel. */
struct zmk_split_esb_noise_scan {
    uint32_t mean_sum; /* sum over the visits of their mean sample (x) */
    uint16_t visits;   /* visits with at least one sample */
    /* visits whose loudest sample was -90, -80, -70 dBm or louder */
    uint16_t ge90, ge80, ge70;
    uint16_t loudest; /* loudest sample of all visits (x; 0: no visit) */
};

/* PRX: counts since they were last taken. */
struct zmk_split_esb_noise {
    /* 0: ZMK_SPLIT_ESB_RF_CH, 1: ZMK_SPLIT_ESB_CENTRAL_RF_CH_2 */
    struct zmk_split_esb_noise_listen listen[2];
    struct zmk_split_esb_noise_scan scan[ZMK_SPLIT_ESB_NOISE_SCAN_CHS];
    uint16_t scan_visits; /* visits begun */
    uint16_t scan_missed; /* ... that got no sample */
};

/* Copies the counts of the two channels out and starts them again from zero;
 * with scan, those of the scan too (else out->scan and the scan_ fields are
 * left as they are). */
void zmk_split_esb_noise_take(struct zmk_split_esb_noise *out, bool scan);
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CENTRAL_NOISE) */
#elif IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CENTRAL_NOISE)
#error "ZMK_SPLIT_ESB_CENTRAL_NOISE needs ZMK_SPLIT_ESB_CENTRAL_RF_CH_2 (it measures as the windows end)"
#endif

#endif
