/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <string.h>

#include <zephyr/types.h>
#include <zephyr/init.h>

#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#include <zmk/stdlib.h>
#include <zmk/behavior.h>
#include <zmk/sensors.h>
#include <zmk/split/transport/peripheral.h>
#include <zmk/split/transport/types.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/sensor_event.h>
#include <zmk/pointing/input_split.h>
#include <zmk/hid_indicators_types.h>
#include <zmk/physical_layouts.h>

#include "app_esb.h"
#include "common.h"
#include "diag.h"

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
#define TX_BUFFER_SIZE (sizeof(struct esb_event_envelope) + sizeof(struct esb_msg_postfix) + sizeof(struct esb_msg_meta))
#define RX_BUFFER_SIZE (sizeof(struct esb_command_envelope) + sizeof(struct esb_msg_postfix))
#else
#define TX_BUFFER_SIZE (sizeof(struct esb_event_envelope) + sizeof(struct esb_msg_meta))
#define RX_BUFFER_SIZE (sizeof(struct esb_command_envelope))
#endif

RING_BUF_DECLARE(tx_buf, TX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_EVENT_BUFFER_ITEMS);

#define RX_RING_BUF_SIZE (RX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_CMD_BUFFER_ITEMS)
struct ring_buf rx_bufs[CONFIG_ESB_PIPE_COUNT];
uint8_t rx_bufs_data[CONFIG_ESB_PIPE_COUNT][RX_RING_BUF_SIZE];

static const uint8_t peripheral_id = CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID;

static void process_rx_cb(uint8_t pipe);

static struct zmk_split_esb_state state = {
    .tx_pipe = CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID % CONFIG_ESB_PIPE_COUNT,
    .process_rx_callback = process_rx_cb,
    .tx_buf = &tx_buf,
    .rx_bufs = rx_bufs,
};

static void begin_tx(void) {
    zmk_split_esb_tx(&state);
}

void zmk_split_esb_on_ptx_esb_callback(app_esb_event_t *event) {
    zmk_split_esb_cb(event, &state);
}

static ssize_t get_payload_data_size(const struct zmk_split_transport_peripheral_event *evt) {
    switch (evt->type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return sizeof(evt->data.input_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT:
        return sizeof(evt->data.key_position_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return sizeof(evt->data.sensor_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT:
        return sizeof(evt->data.battery_event);
    default:
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        if (zmk_split_esb_diag_is_page_type(evt->type)) {
            return ESB_DIAG_PAGE_DATA_SIZE;
        }
#endif
        return -ENOTSUP;
    }
}

static uint8_t get_retry_count(const struct zmk_split_transport_peripheral_event *evt) {
    switch (evt->type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_INPUT_EVENT;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_POSITION;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_SENSOR_EVENT;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_BATTERY_EVENT;
    default:
        return 0;
    }
}

static int
split_peripheral_esb_report_event(const struct zmk_split_transport_peripheral_event *event) {
    ssize_t data_size = get_payload_data_size(event);
    if (data_size < 0) {
        LOG_WRN("Failed to determine payload data size %d", data_size);
        return data_size;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_count_issued(event->type);
    /* key and battery events get a 2 byte sequence number trailer */
    data_size += zmk_split_esb_diag_trailer_len(event->type);
#endif

    size_t payload_size = data_size
                        + sizeof(peripheral_id)
                        + sizeof(enum zmk_split_transport_peripheral_event_type);

    if (ring_buf_space_get(&tx_buf) < ESB_MSG_EXTRA_SIZE + payload_size) {
        LOG_WRN("No room to send event to the central (have %d but only space for %d/%d)",
                ESB_MSG_EXTRA_SIZE + payload_size, ring_buf_space_get(&tx_buf),
                ring_buf_capacity_get(&tx_buf));
        ring_buf_reset(&tx_buf);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_NOROOM_RESET);
#endif
        return -ENOSPC;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    /* same numbering as below, taken before the envelope so it can be stamped in */
    uint16_t evt_msg_id = zmk_split_esb_diag_next_seq();
#endif

    struct esb_event_envelope env = {.prefix = {
                                        .magic_prefix = ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                                        .payload_size = payload_size,
                                    },
                                    .payload = {
                                        .source = peripheral_id,
                                        .event = *event,
                                    }};

    size_t evt_env_len = sizeof(env.prefix) + payload_size;
    // LOG_HEXDUMP_DBG(&env, evt_env_len, "ota payload");

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_stamp_seq((uint8_t *)&env, evt_msg_id);
    int diag_slot = zmk_split_esb_diag_prod_enter();
#endif

    size_t put = ring_buf_put(&tx_buf, (uint8_t *)&env, evt_env_len);
    if (put != evt_env_len) {
        LOG_WRN("Failed to put the whole message (%d vs %d)", put, evt_env_len);
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_prod_stage(diag_slot, DIAG_STAGE_AFTER_ENV);
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
    struct esb_msg_postfix postfix = {.crc = crc32_ieee((void *)&env, evt_env_len)};

    put = ring_buf_put(&tx_buf, (uint8_t *)&postfix, sizeof(postfix));
    if (put != sizeof(postfix)) {
        LOG_WRN("Failed to put the postfix (%d vs %d)", put, sizeof(postfix));
    }
    // LOG_HEXDUMP_DBG(&postfix, sizeof(postfix), "postfix");
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_prod_stage(diag_slot, DIAG_STAGE_AFTER_CRC);
#endif
#endif

#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    static uint16_t evt_msg_id = 0;
    if (++evt_msg_id >= UINT16_MAX - 1000) {
        evt_msg_id = 1;
    }
#endif
    // LOG_INF("evt_msg_id: %d", evt_msg_id);

    uint8_t max_retry = get_retry_count(event);
    struct esb_msg_meta meta = {.msg_id = evt_msg_id, .max_retry = max_retry};

    put = ring_buf_put(&tx_buf, (uint8_t *)&meta, sizeof(meta));
    if (put != sizeof(meta)) {
        LOG_WRN("Failed to put the meta (%d vs %d)", put, sizeof(meta));
    }
    // LOG_HEXDUMP_DBG(&meta, sizeof(meta), "meta");
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_prod_exit(diag_slot, ring_buf_size_get(&tx_buf));
#endif

    begin_tx();

    return 0;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
/* Sends one page of this half's diag counters to the central, through the
 * same path as every other event. Waits for a moment with nothing queued for
 * the radio, so a page never lands in the middle of a retry. */
static uint8_t diag_next_page;

static void diag_page_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(diag_page_work, diag_page_work_cb);

static void diag_page_work_cb(struct k_work *work) {
    if (!zmk_split_esb_diag_radio_quiet()) {
        k_work_schedule(&diag_page_work, K_MSEC(20));
        return;
    }
    struct zmk_split_transport_peripheral_event ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = (enum zmk_split_transport_peripheral_event_type)(ESB_DIAG_TYPE_BASE + diag_next_page);
    zmk_split_esb_diag_fill_page(diag_next_page, (uint8_t *)&ev.data);
    split_peripheral_esb_report_event(&ev);
    diag_next_page = (diag_next_page + 1) % ESB_DIAG_PAGES;
    k_work_schedule(&diag_page_work, K_MSEC(CONFIG_ZMK_SPLIT_ESB_DIAG_PAGE_INTERVAL_MS));
}
#endif

static zmk_split_transport_peripheral_status_changed_cb_t transport_status_cb;
static bool is_enabled = false;

static int split_peripheral_esb_set_enabled(bool enabled) {
    is_enabled = enabled;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT) 
    return zmk_split_esb_set_enable(enabled);
#else
    return 0;
#endif
}

static int
split_peripheral_esb_set_status_callback(zmk_split_transport_peripheral_status_changed_cb_t cb) {
    transport_status_cb = cb;
    return 0;
}

static struct zmk_split_transport_status split_peripheral_esb_get_status(void) {
    return (struct zmk_split_transport_status){
        .available = true,
        .enabled = is_enabled,
        .connections = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_ALL_CONNECTED,
    };
}

static const struct zmk_split_transport_peripheral_api peripheral_api = {
    .report_event = split_peripheral_esb_report_event,
    .set_enabled = split_peripheral_esb_set_enabled,
    .set_status_callback = split_peripheral_esb_set_status_callback,
    .get_status = split_peripheral_esb_get_status,
};

ZMK_SPLIT_TRANSPORT_PERIPHERAL_REGISTER(esb_peripheral, &peripheral_api,
                                        CONFIG_ZMK_SPLIT_ESB_PRIORITY);

static void notify_transport_status(void) {
    if (transport_status_cb) {
        transport_status_cb(&esb_peripheral, split_peripheral_esb_get_status());
    }
}

static void notify_status_work_cb(struct k_work *_work) { notify_transport_status(); }

static K_WORK_DEFINE(notify_status_work, notify_status_work_cb);

static int zmk_split_esb_peripheral_init(void) {
    for (int i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
        ring_buf_init(&rx_bufs[i], RX_RING_BUF_SIZE, rx_bufs_data[i]);
    }
    int ret = zmk_split_esb_init(APP_ESB_MODE_PTX, zmk_split_esb_on_ptx_esb_callback);
    if (ret < 0) {
        LOG_ERR("zmk_split_esb_init failed (ret %d)", ret);
        return ret;
    }
    k_work_submit(&notify_status_work);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    k_work_schedule(&diag_page_work, K_SECONDS(3));
#endif
    return 0;
}

SYS_INIT(zmk_split_esb_peripheral_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

static void process_rx_work_cb(struct k_work *work) {
    for (int pipe = 0; pipe < CONFIG_ESB_PIPE_COUNT; pipe++) {
        struct ring_buf *rx_buf = &state.rx_bufs[pipe];
        while (ring_buf_size_get(rx_buf) > ESB_MSG_EXTRA_SIZE) {
            struct esb_command_envelope env;
            int item_err = zmk_split_esb_get_item(rx_buf, (uint8_t *)&env,
                                                  sizeof(struct esb_command_envelope));
            switch (item_err) {
            case 0:
                if (env.payload.cmd.type == ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_POLL_EVENTS) {
                    // begin_tx(); // NOTE: Shall NOT be called from central due to ESB natural.
                    break;
                }
                if (env.payload.source != peripheral_id) {
                    LOG_WRN("Ignoring command type %d for source %d (expect %d)", 
                            env.payload.cmd.type, env.payload.source, peripheral_id);
                    break;
                }
                zmk_split_transport_peripheral_command_handler(&esb_peripheral, env.payload.cmd);
                break;
            case -EAGAIN:
                break;
            default:
                // LOG_WRN("Issue fetching an item from the RX buffer: %d", item_err);
                break;
            }
        }
    }
}

K_WORK_DEFINE(process_rx_work, process_rx_work_cb);

static void process_rx_cb(uint8_t pipe) {
    k_work_submit(&process_rx_work);
}
