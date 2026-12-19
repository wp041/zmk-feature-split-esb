/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "app_esb.h"
#include "diag.h"
#include <string.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <esb.h>
#include <hal/nrf_radio.h>

#include <zmk/events/activity_state_changed.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app_esb, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
#include "timeslot.h"
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type);
#endif

#define DT_DRV_COMPAT zmk_esb_split
#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define HAS_BASE_ADDR_0 (DT_INST_NODE_HAS_PROP(0, base_addr_0))
#define HAS_BASE_ADDR_1 (DT_INST_NODE_HAS_PROP(0, base_addr_1))
#define HAS_ADDR_PREFIX (DT_INST_NODE_HAS_PROP(0, addr_prefix))

#define BASE_ADDR_0_LEN (DT_INST_PROP_LEN(0, base_addr_0))
#define BASE_ADDR_1_LEN (DT_INST_PROP_LEN(0, base_addr_1))
#define ADDR_PREFIX_LEN (DT_INST_PROP_LEN(0, addr_prefix))

#if (!HAS_BASE_ADDR_0 || BASE_ADDR_0_LEN != 4)
#error "zmk,esb-split :: base-addr-0 must include 4 bytes"
#endif

#if (!HAS_BASE_ADDR_1 || BASE_ADDR_1_LEN != 4)
#error "zmk,esb-split :: base-addr-1 must include 4 bytes"
#endif

#if (!HAS_ADDR_PREFIX || ADDR_PREFIX_LEN > CONFIG_ESB_PIPE_COUNT)
#error "zmk,esb-split :: base-addr-0 must include 8 bytes"
#endif

uint8_t esb_base_addr_0[BASE_ADDR_0_LEN] = DT_INST_PROP(0, base_addr_0);
uint8_t esb_base_addr_1[BASE_ADDR_1_LEN] = DT_INST_PROP(0, base_addr_1);
uint8_t esb_addr_prefix[ADDR_PREFIX_LEN] = DT_INST_PROP(0, addr_prefix);

#else
#error "Need to create a node with compatible of 'zmk,esb-split` with `all `address` property set."
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)

#include <zephyr/sys/util_macro.h>

#define RF_CH_IDX(n, _) (CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_MIN + (n) * CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_STEP)
static uint8_t esb_rf_ch[CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT] = {
    LISTIFY(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT, RF_CH_IDX, (,))
};

static uint8_t esb_rf_ch_idx;

uint8_t esb_rf_ch_hop() {
    esb_rf_ch_idx = ++esb_rf_ch_idx % ARRAY_SIZE(esb_rf_ch);
    LOG_DBG("rf ch: %d", esb_rf_ch[esb_rf_ch_idx]);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    int set_ret = esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
    zmk_split_esb_diag_hop(set_ret);
#else
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
#endif
    return esb_rf_ch[esb_rf_ch_idx];
}

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
/* Index of the channel in use; 0 is the one the central listens on. */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
#define DIAG_CH_IDX() (esb_rf_ch_idx)
#else
#define DIAG_CH_IDX() 0
#endif
#endif

static app_esb_callback_t m_callback;

/* One message waiting for the radio, with the number of times it may be sent
 * again after the radio gave up on it (ESB_EVENT_TX_FAILED). */
struct tx_item {
    struct esb_payload payload;
    uint16_t msg_id;
    uint8_t max_retry;
};

// Define a buffer of payloads to store TX payloads in between timeslots
K_MSGQ_DEFINE(m_msgq_tx_payloads, sizeof(struct tx_item),
              CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS, 4);

/* Serializes the TX path: threads queue messages, the ESB event ISR reports
 * their results, and both start the next message. */
static struct k_spinlock m_tx_lock;

/* PTX: the one message the radio is sending. Only this message is ever in the
 * ESB TX FIFO, so every TX_SUCCESS or TX_FAILED event is about it. */
static bool m_tx_busy;
static uint16_t m_tx_msg_id;
static uint8_t m_tx_retry_left;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
static uint8_t m_tx_retry_max;
static uint16_t m_tx_retry_hwm;
#endif

static app_esb_mode_t m_mode;
static bool m_active = false;
static bool m_enabled = false;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
/* PRX: k_uptime_get_32() of the last packet received on each pipe. */
static uint32_t m_last_rx_ms[CONFIG_ESB_PIPE_COUNT];

uint32_t zmk_split_esb_last_rx_ms(uint8_t pipe) {
    return pipe < ARRAY_SIZE(m_last_rx_ms) ? m_last_rx_ms[pipe] : 0;
}
#endif

#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
/*
 * PRX: listen on two channels in turn, one per peripheral
 * (CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2). On one shared channel, the two
 * peripherals' messages run into each other whenever both send, and one
 * that sends right next to the other drowns out the ACKs the other one
 * waits for. On channels of their own neither can happen.
 *
 * A k_timer moves the radio to the other channel at the end of each window.
 * The RADIO IRQ runs at priority 0, which irq_lock() does not hold off, so it
 * is disabled while the radio is looked at and moved. The move waits while a
 * packet or its ACK is on the air: the peripheral would only have to send
 * that message again.
 */
BUILD_ASSERT(CONFIG_ZMK_SPLIT_ESB_RF_CH >= 0,
             "ZMK_SPLIT_ESB_CENTRAL_RF_CH_2 needs ZMK_SPLIT_ESB_RF_CH set to a channel");
BUILD_ASSERT(CONFIG_ZMK_SPLIT_ESB_RF_CH != CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2,
             "ZMK_SPLIT_ESB_CENTRAL_RF_CH_2 must differ from ZMK_SPLIT_ESB_RF_CH");

static const uint8_t rx_chs[2] = {CONFIG_ZMK_SPLIT_ESB_RF_CH, CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2};
/* Index in rx_chs of the channel the radio listens on. */
static volatile uint8_t rx_ch_idx;
/* Looks taken so far at the end of this window. */
static uint8_t rx_ch_waits;
static struct zmk_split_esb_rx_ch_stats rx_ch_stats;

/* While the radio is busy, look again this many ticks later (a tick is
 * 1/32768 s) ... */
#define RX_CH_WAIT_TICKS 1
/* ... up to this many times (about 0.7 ms, more than the longest packet with
 * its ACK), then move anyway. */
#define RX_CH_WAIT_MAX 24

static struct k_timer rx_ch_timer;
static bool rx_ch_timer_ready;

/* With the RADIO IRQ disabled: a packet or its ACK is on the air, or a packet
 * that has just ended still waits for the ESB driver. */
static bool rx_ch_radio_busy(void) {
    switch (nrf_radio_state_get(NRF_RADIO)) {
    case NRF_RADIO_STATE_RXDISABLE: /* a packet ended, the ACK comes next */
    case NRF_RADIO_STATE_TXRU:
    case NRF_RADIO_STATE_TXIDLE:
    case NRF_RADIO_STATE_TX:
    case NRF_RADIO_STATE_TXDISABLE:
        return true;
    default:
        break;
    }
    if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
        return true;
    }
    /* Receiving: its address has come, its end not yet. Both marks are
     * cleared once a packet has been handled (rx_ch_packet_handled()). */
    return nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS) &&
           !nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_END);
}

/* From the ESB event handler, right after a packet came in: it has ended and
 * its ACK is on its way. A newer packet cannot have started yet (the ACK and
 * the ramp-up back to RX take about 0.2 ms), so clear the marks
 * rx_ch_radio_busy() reads, for the next packet. Neither is read by the ESB
 * driver while it receives. */
static void rx_ch_packet_handled(void) {
    nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
    nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_END);
}

static void rx_ch_count(uint8_t pipe) {
    rx_ch_stats.rx[rx_ch_idx & 1][MIN(pipe, ZMK_SPLIT_ESB_RX_CH_PIPES - 1)]++;
}

static void rx_ch_timer_cb(struct k_timer *timer) {
    if (!m_active || m_mode != APP_ESB_MODE_PRX) {
        return; /* zmk_split_esb_set_enable() starts it again */
    }
    irq_disable(RADIO_IRQn);
    if (rx_ch_radio_busy()) {
        if (rx_ch_waits < RX_CH_WAIT_MAX) {
            rx_ch_waits++;
            rx_ch_stats.waits++;
            irq_enable(RADIO_IRQn);
            k_timer_start(timer, K_TICKS(RX_CH_WAIT_TICKS), K_NO_WAIT);
            return;
        }
        rx_ch_stats.forced++;
    }
    rx_ch_waits = 0;

    uint8_t next = rx_ch_idx ^ 1;
    int err = esb_stop_rx();
    if (err == -EINVAL && esb_is_idle()) {
        err = 0; /* not receiving (a start failed before): start on the next channel */
    }
    if (err == 0) {
        err = esb_set_rf_channel(rx_chs[next]);
    }
    if (err == 0) {
        rx_ch_idx = next;
        /* left over from the last packet (esb_start_rx() clears ADDRESS) */
        nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_END);
        err = esb_start_rx(); /* enables the RADIO IRQ again */
    }
    if (err == 0) {
        rx_ch_stats.switches++;
    } else {
        rx_ch_stats.errors++;
        if (esb_is_idle()) {
            esb_start_rx(); /* keep listening, on whichever channel is set */
        }
        irq_enable(RADIO_IRQn);
    }
    k_timer_start(timer, K_USEC(CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_WINDOW_US), K_NO_WAIT);
}

static void rx_ch_start(void) {
    if (m_mode != APP_ESB_MODE_PRX) {
        return;
    }
    if (!rx_ch_timer_ready) {
        k_timer_init(&rx_ch_timer, rx_ch_timer_cb, NULL);
        rx_ch_timer_ready = true;
    }
    rx_ch_idx = 0; /* esb_initialize() set CONFIG_ZMK_SPLIT_ESB_RF_CH */
    rx_ch_waits = 0;
    k_timer_start(&rx_ch_timer, K_USEC(CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_WINDOW_US), K_NO_WAIT);
}

void zmk_split_esb_rx_ch_stats_get(struct zmk_split_esb_rx_ch_stats *out) {
    unsigned int key = irq_lock(); /* holds off the timer and the ESB event ISR */
    *out = rx_ch_stats;
    irq_unlock(key);
}
#endif /* defined(ZMK_SPLIT_ESB_RX_CH_SWITCH) */

/* PTX: told what happens to each message (zmk_split_esb_set_tx_hook). */
static app_esb_tx_hook_t m_tx_hook;
/* PTX: a copy of the message in flight, for the hook. */
static uint8_t m_tx_data[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
static uint32_t m_tx_len;

static void tx_hook_call(app_esb_tx_result_t result, uint16_t msg_id, const uint8_t *data,
                         uint32_t len) {
    if (m_tx_hook) {
        m_tx_hook(result, msg_id, data, len);
    }
}

void zmk_split_esb_set_tx_hook(app_esb_tx_hook_t hook) { m_tx_hook = hook; }

static void pull_packet_from_tx_msgq(void);

/* Forget the message in flight: the radio was stopped or restarted under it. */
static void tx_inflight_reset(void) {
    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    if (m_tx_busy) {
        tx_hook_call(APP_ESB_TX_DROPPED, m_tx_msg_id, m_tx_data, m_tx_len);
    }
    m_tx_busy = false;
    m_tx_msg_id = 0;
    m_tx_retry_left = 0;
    k_spin_unlock(&m_tx_lock, key);
}

static void event_handler(struct esb_evt const *event) {
    app_esb_event_t m_event;
    switch (event->evt_id) {
        case ESB_EVENT_TX_SUCCESS: {
            // LOG_DBG("TX SUCCESS, tx_attempts: %d", event->tx_attempts);
            k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_tx_success(event->tx_attempts, DIAG_CH_IDX(), m_tx_msg_id);
            if (m_tx_busy && m_tx_retry_max - m_tx_retry_left > m_tx_retry_hwm) {
                m_tx_retry_hwm = m_tx_retry_max - m_tx_retry_left;
            }
#endif
            if (m_tx_busy) {
                tx_hook_call(APP_ESB_TX_DELIVERED, m_tx_msg_id, m_tx_data, m_tx_len);
            }
            m_tx_busy = false;
            m_tx_msg_id = 0;
            k_spin_unlock(&m_tx_lock, key);
            // Forward an event to the application
            m_event.evt_type = APP_ESB_EVT_TX_SUCCESS;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        }
        case ESB_EVENT_TX_FAILED: {
            // LOG_WRN("TX FAILED, tx_attempts: %d", event->tx_attempts);
            bool resent = false;
            k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_tx_failed(DIAG_CH_IDX(), m_tx_msg_id);
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
            esb_rf_ch_hop();
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

            if (m_tx_busy && m_tx_retry_left > 0) {
                /* The radio keeps a failed payload at the head of its TX FIFO.
                 * Send that same payload again: it keeps its PID, so if the
                 * central did receive it and only the ACK was lost, the central
                 * drops the copy. Nothing else is sent before it, so the order
                 * of the messages is kept. */
                m_tx_retry_left--;
                int ret = esb_start_tx();
                if (ret == 0) {
                    resent = true;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                    zmk_split_esb_diag_inc(DIAG_REQUEUE);
#endif
                } else {
                    LOG_WRN("esb_start_tx for a retry failed (%d)", ret);
                }
            }
            if (!resent) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                zmk_split_esb_diag_dispose();
                if (m_tx_busy && m_tx_retry_max > m_tx_retry_hwm) {
                    m_tx_retry_hwm = m_tx_retry_max;
                }
#endif
                /* give up on this message: take it out of the ESB TX FIFO */
                esb_flush_tx();
                if (m_tx_busy) {
                    tx_hook_call(APP_ESB_TX_DROPPED, m_tx_msg_id, m_tx_data, m_tx_len);
                }
                m_tx_busy = false;
                m_tx_msg_id = 0;
            }
            k_spin_unlock(&m_tx_lock, key);

            // Forward an event to the application
            m_event.evt_type = APP_ESB_EVT_TX_FAIL;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        }
        case ESB_EVENT_RX_RECEIVED:
            // LOG_DBG("RX SUCCESS");
#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
            if (m_mode == APP_ESB_MODE_PRX) {
                rx_ch_packet_handled();
            }
#endif
            struct esb_payload rx_payload;
            while (esb_read_rx_payload(&rx_payload) == 0) {
                // LOG_DBG("Chunk %d, pipe: %d, len: %d",
                //     rx_payload.pid, rx_payload.pipe, rx_payload.length);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
                if (rx_payload.pipe < ARRAY_SIZE(m_last_rx_ms)) {
                    m_last_rx_ms[rx_payload.pipe] = k_uptime_get_32();
                }
#endif
#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
                if (m_mode == APP_ESB_MODE_PRX) {
                    rx_ch_count(rx_payload.pipe);
                }
#endif
                uint8_t buf[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
                memcpy(buf, rx_payload.data, rx_payload.length);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                zmk_split_esb_diag_rx(rx_payload.pipe, rx_payload.rssi, rx_payload.data,
                                      rx_payload.length);
#endif
                // LOG_DBG("Packet len: %d", rx_payload.length);
                // LOG_HEXDUMP_INF(buf, rx_payload.length, "rx_payload");
                m_event.evt_type = APP_ESB_EVT_RX;
                m_event.pipe = rx_payload.pipe;
                m_event.buf = buf;
                m_event.data_length = rx_payload.length;
                m_callback(&m_event);
            }
            if (m_mode == APP_ESB_MODE_PRX) {
              pull_packet_from_tx_msgq();
            }
            break;
    }
}

static int clocks_start(void) {
    int err;
    int res;
    struct onoff_manager *clk_mgr;
    struct onoff_client clk_cli;

    clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!clk_mgr) {
        LOG_ERR("Unable to get the Clock manager");
        return -ENXIO;
    }

    sys_notify_init_spinwait(&clk_cli.notify);

    err = onoff_request(clk_mgr, &clk_cli);
    if (err < 0) {
        LOG_ERR("Clock request failed: %d", err);
        return err;
    }

    do {
        err = sys_notify_fetch_result(&clk_cli.notify, &res);
        if (!err && res) {
            LOG_ERR("Clock could not be started: %d", res);
            return res;
        }
    } while (err);

    LOG_DBG("HF clock started");
    return 0;
}

static int esb_initialize(app_esb_mode_t mode) {
    int err;
    struct esb_config config = ESB_DEFAULT_CONFIG;

    config.protocol = ESB_PROTOCOL_ESB_DPL;
    config.retransmit_delay = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_DELAY;
    config.retransmit_count = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_BITRATE_1MBPS)
    config.bitrate = ESB_BITRATE_1MBPS;
#else
    config.bitrate = ESB_BITRATE_2MBPS;
#endif
    config.use_fast_ramp_up = true;
    config.event_handler = event_handler;
    config.mode = (mode == APP_ESB_MODE_PTX) ? ESB_MODE_PTX : ESB_MODE_PRX;
    config.tx_mode = ESB_TXMODE_MANUAL_START;
    config.selective_auto_ack = true;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CTLR_TX_PWR_PLUS_8)
    config.tx_output_power = ESB_TX_POWER_8DBM;
#endif

    err = esb_init(&config);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
#else
    if (CONFIG_ZMK_SPLIT_ESB_RF_CH >= 0) {
        esb_set_rf_channel(CONFIG_ZMK_SPLIT_ESB_RF_CH);
    }
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

    if (err) {
        return err;
    }

    err = esb_set_base_address_0(esb_base_addr_0);
    if (err) {
        return err;
    }

    err = esb_set_base_address_1(esb_base_addr_1);
    if (err) {
        return err;
    }

    err = esb_set_prefixes(esb_addr_prefix, ARRAY_SIZE(esb_addr_prefix));
    if (err) {
        return err;
    }

    NVIC_SetPriority(RADIO_IRQn, 0);

    if (mode == APP_ESB_MODE_PRX) {
        esb_start_rx();
    }

    return 0;
}

#define ESB_TX_FIFO_REQUE_MAX (CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS \
                               * CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT)

/* PTX: hand the next queued message to the radio, unless one is in flight.
 * Called with m_tx_lock held. */
static void ptx_start_next_locked(void) {
    struct tx_item item;

    if (m_tx_busy) {
        return;
    }
    if (!esb_is_idle()) {
        /* Nothing of ours is in flight, yet the radio is not idle: wait for
         * the next event instead of taking a message it cannot send now. */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_WRITE_BUSY);
#endif
        return;
    }
    while (k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT) == 0) {
        int ret = esb_write_payload(&item.payload);
        if (ret == 0) {
            ret = esb_start_tx();
            if (ret == 0) {
                m_tx_busy = true;
                m_tx_msg_id = item.msg_id;
                m_tx_retry_left = item.max_retry;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                m_tx_retry_max = item.max_retry;
                zmk_split_esb_diag_set_inflight(item.payload.data, item.payload.length,
                                                item.msg_id);
#endif
                m_tx_len = MIN(item.payload.length, sizeof(m_tx_data));
                memcpy(m_tx_data, item.payload.data, m_tx_len);
                tx_hook_call(APP_ESB_TX_STARTED, item.msg_id, m_tx_data, m_tx_len);
                return;
            }
            esb_flush_tx();
        }
        /* The radio would not take it: drop it and try the next one. */
        LOG_WRN("esb tx of msg %d failed (%d), dropped", item.msg_id, ret);
        tx_hook_call(APP_ESB_TX_DROPPED, item.msg_id, item.payload.data, item.payload.length);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(ret == -ENOMEM ? DIAG_WRITE_ENOMEM : DIAG_TX_ERR_OTHER);
#endif
    }
}

/* PRX: queue the next message as an ACK payload. Called with m_tx_lock held. */
static void prx_write_next_locked(void) {
    struct tx_item item;
    static uint8_t que_was_fulled = 0;

    if (k_msgq_peek(&m_msgq_tx_payloads, &item) != 0) {
        return;
    }
    int ret = esb_write_payload(&item.payload);

    if (ret == -ENOMEM) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_WRITE_ENOMEM);
#endif
        // LOG_WRN("esb_tx_fifo: queue full %d", que_was_fulled);
        // force dequeue, guarding for phantom PRX.
        que_was_fulled++;
        esb_flush_tx();
        if (que_was_fulled >= ESB_TX_FIFO_REQUE_MAX) {
            // dequeue FIFO msg
            k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
        }
    } else if (ret) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_TX_ERR_OTHER);
#endif
        LOG_WRN("esb_write_payload failed (%d)", ret);
        // dequeue FIFO msg
        k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
    } else {
        k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
        que_was_fulled = 0;
    }
}

static void pull_packet_from_tx_msgq(void) {
    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    if (m_active) {
        if (m_mode == APP_ESB_MODE_PTX) {
            ptx_start_next_locked();
        } else {
            prx_write_next_locked();
        }
    }
    k_spin_unlock(&m_tx_lock, key);
}

int zmk_split_esb_init(app_esb_mode_t mode, app_esb_callback_t callback) {
    int ret;
    m_callback = callback;
    m_mode = mode;
    ret = clocks_start();
    if (ret < 0) {
        return ret;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    LOG_INF("Timeslothandler init");
    zmk_split_esb_timeslot_init(on_timeslot_start_stop);
#else
    ret = zmk_split_esb_set_enable(true);
    if (ret) {
        LOG_ERR("esb enable failed: %d", ret);
    }
#endif
    return 0;
}

int zmk_split_esb_set_enable(bool enabled) {
    m_enabled = enabled;
    if (enabled) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        zmk_split_esb_timeslot_open_session();
#else
        int ret = esb_initialize(m_mode);
        if (ret) {
            LOG_ERR("set_enable: esb_initialize failed: %d", ret);
            return ret;
        }
        tx_inflight_reset();
        m_active = true;
        pull_packet_from_tx_msgq();
#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
        rx_ch_start();
#endif
#endif
        return 0;
    } else {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        zmk_split_esb_timeslot_close_session();
#else
        m_active = false;
#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
        if (rx_ch_timer_ready) {
            k_timer_stop(&rx_ch_timer);
        }
#endif
        esb_disable();
        tx_inflight_reset();
#endif
        return 0;
    }
}

uint32_t zmk_split_esb_tx_room(void) {
    return k_msgq_num_free_get(&m_msgq_tx_payloads);
}

int zmk_split_esb_send(app_esb_data_t *tx_packet) {
    int ret = 0;
    struct tx_item item = {0};
    item.payload.pipe = tx_packet->pipe;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_PROTO_TX_ACK)
    item.payload.noack = false;
#else
    item.payload.noack = true;
#endif
    if (tx_packet->len > sizeof(item.payload.data)) {
        LOG_WRN("tx payload size too large (%d) > CONFIG_ESB_MAX_PAYLOAD_LENGTH (%d)",
                tx_packet->len, CONFIG_ESB_MAX_PAYLOAD_LENGTH);
        return -EMSGSIZE;
    }
    memcpy(item.payload.data, tx_packet->data, tx_packet->len);
    item.payload.length = tx_packet->len;
    item.msg_id = tx_packet->msg_id;
    item.max_retry = tx_packet->max_retry;
    if (!item.payload.length) {
        LOG_WRN("bypass queuing null payload");
        return 0;
    }
    ret = k_msgq_put(&m_msgq_tx_payloads, &item, K_NO_WAIT);

    if (ret == 0) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_msgq_level(k_msgq_num_used_get(&m_msgq_tx_payloads));
#endif
    } else {
        /* zmk_split_esb_tx() checks zmk_split_esb_tx_room() first, so this
         * is not expected */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_msgq_full(item.payload.data, item.payload.length);
#endif
        LOG_WRN("Failed to queue esb tx_payload_q (%d)", ret);
        if (m_mode == APP_ESB_MODE_PTX) {
            k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
            tx_hook_call(APP_ESB_TX_DROPPED, item.msg_id, item.payload.data, item.payload.length);
            k_spin_unlock(&m_tx_lock, key);
        }
    }
    pull_packet_from_tx_msgq();
    return ret;
}

bool zmk_split_esb_radio_quiet(void) {
    return m_active && k_msgq_num_used_get(&m_msgq_tx_payloads) == 0 && !m_tx_busy &&
           esb_is_idle();
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
/* Most times one message was sent again after TX_FAILED (gauge). */
uint16_t zmk_split_esb_diag_retry_used(void) {
    return m_tx_retry_hwm;
}

/* Nothing queued for the radio and nothing in the air. */
bool zmk_split_esb_diag_radio_quiet(void) { return zmk_split_esb_radio_quiet(); }
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
static int app_esb_suspend(void) {
    m_active = false;
    if (m_mode == APP_ESB_MODE_PTX) {
        uint32_t irq_key = irq_lock();

        irq_disable(RADIO_IRQn);
        NVIC_DisableIRQ(RADIO_IRQn);

        NRF_RADIO->SHORTS = 0;

        NRF_RADIO->EVENTS_DISABLED = 0;
        NRF_RADIO->TASKS_DISABLE = 1;
        while (NRF_RADIO->EVENTS_DISABLED == 0);

        NRF_TIMER2->TASKS_STOP = 1;
        NRF_RADIO->INTENCLR = 0xFFFFFFFF;
        
        esb_disable();

        NVIC_ClearPendingIRQ(RADIO_IRQn);

        irq_unlock(irq_key);
        tx_inflight_reset();
    }
    else {
        esb_stop_rx();
    }

    // Todo: Figure out how to use the esb_suspend() function 
    // rather than having to disable at the end of every timeslot
    //esb_suspend();
    return 0;
}

static int app_esb_resume(void) {
    if (m_mode == APP_ESB_MODE_PTX) {
        int err = esb_initialize(m_mode);
        tx_inflight_reset();
        m_active = true;
        pull_packet_from_tx_msgq();
        return err;
    }
    else {
        int err = esb_initialize(m_mode);
        m_active = true;
        pull_packet_from_tx_msgq();
        return err;
    }
}

/* Callback function signalling that a timeslot is started or stopped */
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type) {
    switch (type) {
        case APP_TS_STARTED:
            app_esb_resume();
            break;
        case APP_TS_STOPPED:
            app_esb_suspend();
            break;
    }
}
#endif

static int on_activity_state(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *state_ev = as_zmk_activity_state_changed(eh);
    if (!state_ev) {
        return 0;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    if (m_mode == APP_ESB_MODE_PTX) {
        if (state_ev->state != ZMK_ACTIVITY_ACTIVE && m_enabled) {
            zmk_split_esb_set_enable(false);
        }
        else if (state_ev->state == ZMK_ACTIVITY_ACTIVE && !m_enabled) {
            zmk_split_esb_set_enable(true);
        }
    }
#endif

    return 0;
}

ZMK_LISTENER(zmk_split_esb_idle_sleeper, on_activity_state);
ZMK_SUBSCRIPTION(zmk_split_esb_idle_sleeper, zmk_activity_state_changed);
