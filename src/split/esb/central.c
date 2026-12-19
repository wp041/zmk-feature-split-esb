/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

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
#include <zmk/split/transport/central.h>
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
#include "order.h"

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
#define TX_BUFFER_SIZE (sizeof(struct esb_command_envelope) + sizeof(struct esb_msg_postfix))
#define RX_BUFFER_SIZE (sizeof(struct esb_event_envelope) + sizeof(struct esb_msg_postfix))
#else
#define TX_BUFFER_SIZE (sizeof(struct esb_command_envelope))
#define RX_BUFFER_SIZE (sizeof(struct esb_event_envelope))
#endif

RING_BUF_DECLARE(tx_buf, TX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_CMD_BUFFER_ITEMS);

#define RX_RING_BUF_SIZE (RX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_EVENT_BUFFER_ITEMS)
struct ring_buf rx_bufs[CONFIG_ESB_PIPE_COUNT];
uint8_t rx_bufs_data[CONFIG_ESB_PIPE_COUNT][RX_RING_BUF_SIZE];

static void process_rx_cb(uint8_t pipe);
#if defined(CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS) &&                                     \
    (CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS > 0)
/* How often the keys held down from the peripherals are looked at. */
#define SILENT_CHECK_MS 100
static struct k_work_delayable silent_release_work; /* defined below */
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
static void deliver_event(uint8_t source, const struct zmk_split_transport_peripheral_event *ev,
                          int diag_rx);
#endif

static struct zmk_split_esb_state state = {
    .tx_pipe = 0,
    .process_rx_callback = process_rx_cb,
    .tx_buf = &tx_buf,
    .rx_bufs = rx_bufs,
};

static void begin_tx(void) {
    zmk_split_esb_tx(&state);
}

static ssize_t get_payload_data_size(const struct zmk_split_transport_central_command *cmd) {
    switch (cmd->type) {
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_POLL_EVENTS:
        return 0;
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_INVOKE_BEHAVIOR:
        return sizeof(cmd->data.invoke_behavior);
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_SET_PHYSICAL_LAYOUT:
        return sizeof(cmd->data.set_physical_layout);
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_SET_HID_INDICATORS:
        return sizeof(cmd->data.set_hid_indicators);
    default:
        return -ENOTSUP;
    }
}

static int split_central_esb_send_command(uint8_t source,
                                          struct zmk_split_transport_central_command cmd) {

    ssize_t data_size = get_payload_data_size(&cmd);
    if (data_size < 0) {
        LOG_WRN("Failed to determine payload data size %d", data_size);
        return data_size;
    }

    size_t payload_size = data_size
                        + sizeof(source)
                        + sizeof(enum zmk_split_transport_central_command_type);

    struct esb_command_envelope env = {.prefix = {
                                            .magic_prefix = ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                                            .payload_size = payload_size,
                                        },
                                        .payload = {
                                            .source = source,
                                            .cmd = cmd,
                                        }};

    size_t cmd_env_len = sizeof(env.prefix) + payload_size;
    // LOG_HEXDUMP_DBG(&env, cmd_env_len, "Payload");

    static uint16_t cmd_msg_id = 0;
    if (++cmd_msg_id >= UINT16_MAX - 1000) {
        cmd_msg_id = 1;
    }
    // LOG_INF("cmd_msg_id: %d", cmd_msg_id);

    uint8_t max_retry = CONFIG_ZMK_SPLIT_ESB_RETRY_CMD;
    int ret = zmk_split_esb_tx_put(&state, (uint8_t *)&env, cmd_env_len, cmd_msg_id, max_retry,
                                   NULL);
    if (ret == -ENOSPC) {
        /* drop only this command; the ones already waiting stay */
        LOG_WRN("No room to send command to the peripheral %d (have %d but only space for %d/%d)",
                source, ESB_MSG_EXTRA_SIZE + payload_size, ring_buf_space_get(&tx_buf),
                ring_buf_capacity_get(&tx_buf));
    }

    state.tx_pipe = source % CONFIG_ESB_PIPE_COUNT;

    begin_tx();

    return ret;
}

void zmk_split_esb_on_prx_esb_callback(app_esb_event_t *event) {
    zmk_split_esb_cb(event, &state);
}

static int split_central_esb_get_available_source_ids(uint8_t *sources) {
    sources[0] = 0;

    return 1;
}

static zmk_split_transport_central_status_changed_cb_t transport_status_cb;
static bool is_enabled;

static int split_central_esb_set_enabled(bool enabled) {
    is_enabled = enabled;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    return zmk_split_esb_set_enable(enabled);
#else
    return 0;
#endif
}

static int
split_central_esb_set_status_callback(zmk_split_transport_central_status_changed_cb_t cb) {
    transport_status_cb = cb;
    return 0;
}

static struct zmk_split_transport_status split_central_esb_get_status() {
    return (struct zmk_split_transport_status){
        .available = true,
        .enabled = is_enabled,
        .connections = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_ALL_CONNECTED,
    };
}

static const struct zmk_split_transport_central_api central_api = {
    .send_command = split_central_esb_send_command,
    .get_available_source_ids = split_central_esb_get_available_source_ids,
    .set_enabled = split_central_esb_set_enabled,
    .set_status_callback = split_central_esb_set_status_callback,
    .get_status = split_central_esb_get_status,
};

ZMK_SPLIT_TRANSPORT_CENTRAL_REGISTER(esb_central, &central_api, CONFIG_ZMK_SPLIT_ESB_PRIORITY);

static void notify_transport_status(void) {
    if (transport_status_cb) {
        transport_status_cb(&esb_central, split_central_esb_get_status());
    }
}

static void notify_status_work_cb(struct k_work *_work) { notify_transport_status(); }

static K_WORK_DEFINE(notify_status_work, notify_status_work_cb);

static int zmk_split_esb_central_init(void) {
    for (int i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
        ring_buf_init(&rx_bufs[i], RX_RING_BUF_SIZE, rx_bufs_data[i]);
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_central_init(rx_bufs, CONFIG_ESB_PIPE_COUNT);
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    zmk_split_esb_order_init(deliver_event);
#endif
    int ret = zmk_split_esb_init(APP_ESB_MODE_PRX, zmk_split_esb_on_prx_esb_callback);
    if (ret) {
        LOG_ERR("zmk_split_esb_init failed (err %d)", ret);
        return ret;
    }
    k_work_submit(&notify_status_work);
#if defined(CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS) &&                                     \
    (CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS > 0)
    k_work_schedule(&silent_release_work, K_MSEC(SILENT_CHECK_MS));
#endif
    return 0;
}

SYS_INIT(zmk_split_esb_central_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

extern const struct zmk_split_transport_central *active_transport;

/* The keys ZMK has down from the peripherals, as far as this transport told it. */
static uint8_t key_pos_states[(CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX + 8) / 8];

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
/* The peripheral whose press holds each key down. */
static uint8_t key_pos_src[CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX];
/* The peripheral whose key state report showed this key down while ZMK has
 * it up (logged once), 0 if none. */
static uint8_t key_miss_src[CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX];
#endif

static bool key_down(uint8_t position) {
    return (key_pos_states[position / 8] >> (position % 8)) & 1;
}

/* Handles a key position event before it reaches ZMK. Returns false if the
 * event must not reach ZMK. diag_rx is what the diagnostics found (0 without
 * them). */
static bool auto_heal_key_event(uint8_t source, const struct zmk_split_transport_peripheral_event *ev,
                                int diag_rx) {
    uint8_t pressed = ev->data.key_position_event.pressed;
    uint8_t position = ev->data.key_position_event.position;

    if (position >= CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX) {
        return true;
    }
    if (!pressed) {
        key_pos_states[position / 8] &= ~(1 << (position % 8));
        return true;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    key_pos_src[position] = source;
    key_miss_src[position] = 0;
#endif
    if ((key_pos_states[position / 8] >> (position % 8)) & 1) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        if (diag_rx & ESB_DIAG_RX_REPRESS_REDUNDANT) {
            /* Every message from this half since this key went down has
             * arrived, so its release was not lost: the key is still down and
             * this press adds nothing. Releasing and pressing it again here
             * would type the key twice. */
            LOG_WRN("re-pressing ignored (nothing lost since the press), key %d", position);
            return false;
        }
#endif
        LOG_WRN("re-pressing detected, inject release event");
        struct zmk_position_state_changed state_ev = {
            .source = source,
            .position = position,
            .state = false,
            .timestamp = k_uptime_get()
        };
        raise_zmk_position_state_changed(state_ev);
        k_sleep(K_MSEC(1));
    }
    key_pos_states[position / 8] |= 1 << (position % 8);
    return true;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
/* A key state report from source: the keys that half has down. A half sends
 * its messages in the order it queued them, and a later message only goes
 * out once the radio is done with the ones before it. So when the report has
 * a key up that ZMK still holds down from that half, the release was sent
 * before the report and never arrived: release the key now. A key the report
 * has down that ZMK has up lost its press: that is only logged, a late press
 * could type keys out of order. */
static void key_state_sync(uint8_t source, const struct zmk_split_transport_peripheral_event *ev,
                           int diag_rx) {
    const uint8_t *bits = (const uint8_t *)&ev->data;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    if (diag_rx & ESB_DIAG_RX_OUT_OF_ORDER) {
        /* a newer message from that half has already been handled */
        return;
    }
#endif
    for (int pos = 0; pos < MIN(CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX,
                                ZMK_SPLIT_ESB_KEY_STATE_POSITIONS);
         pos++) {
        bool half_down = (bits[pos / 8] >> (pos % 8)) & 1;

        if (half_down) {
            if (!key_down(pos) && key_miss_src[pos] != source) {
                key_miss_src[pos] = source;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                zmk_split_esb_diag_key_state_miss(source, pos);
#endif
            }
            continue;
        }
        if (key_miss_src[pos] == source) {
            key_miss_src[pos] = 0;
        }
        if (!key_down(pos) || key_pos_src[pos] != source) {
            continue;
        }
        key_pos_states[pos / 8] &= ~(1 << (pos % 8));
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_key_synced_release(source, pos);
#else
        LOG_WRN("key %d released: its release was lost", pos);
#endif
        struct zmk_split_transport_peripheral_event rel = {
            .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT,
            .data = {.key_position_event = {.position = pos, .pressed = 0}},
        };
        zmk_split_transport_central_peripheral_event_handler(&esb_central, source, rel);
    }
}
#endif

#if defined(CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS) &&                                     \
    (CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS > 0)
static void silent_release_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(silent_release_work, silent_release_work_cb);

/* Releases the keys ZMK has down from a peripheral that nothing has come from
 * for CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS: it was switched off, ran
 * flat or lost its link, and the releases of those keys would never come. The
 * time is when the radio last received a packet from it, so a busy work
 * queue does not make a peripheral look silent. Runs on the system work
 * queue, like the handling of received messages. */
static void silent_release_work_cb(struct k_work *work) {
    uint32_t now = k_uptime_get_32();

    if (&esb_central == active_transport) {
        for (int pos = 0; pos < CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX; pos++) {
            if (!key_down(pos)) {
                continue;
            }
            uint8_t source = key_pos_src[pos];
            /* signed: a packet that came in after `now` was read is not silence */
            int32_t silent =
                (int32_t)(now - zmk_split_esb_last_rx_ms(source % CONFIG_ESB_PIPE_COUNT));

            if (silent < CONFIG_ZMK_SPLIT_ESB_CENTRAL_SILENT_RELEASE_MS) {
                continue;
            }
            key_pos_states[pos / 8] &= ~(1 << (pos % 8));
            LOG_WRN("SILENT_REL t=%u s=%u p=%u silent=%d", now, source, pos, silent);
            struct zmk_split_transport_peripheral_event rel = {
                .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT,
                .data = {.key_position_event = {.position = pos, .pressed = 0}},
            };
            zmk_split_transport_central_peripheral_event_handler(&esb_central, source, rel);
        }
    }
    k_work_schedule(&silent_release_work, K_MSEC(SILENT_CHECK_MS));
}
#endif

/* Passes one event from a peripheral on to ZMK (key state reports are handled
 * here and never reach ZMK). diag_rx is what the diagnostics found. */
static void deliver_event(uint8_t source, const struct zmk_split_transport_peripheral_event *ev,
                          int diag_rx) {
    if ((uint8_t)ev->type == ZMK_SPLIT_ESB_KEY_STATE_TYPE) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
        if (&esb_central == active_transport) {
            key_state_sync(source, ev, diag_rx);
        }
#endif
        return;
    }
    if (&esb_central == active_transport &&
        ev->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT &&
        !auto_heal_key_event(source, ev, diag_rx)) {
        return;
    }
    zmk_split_transport_central_peripheral_event_handler(&esb_central, source, *ev);
}

static void process_rx_work_cb(struct k_work *work) {
    for (int pipe = 0; pipe < CONFIG_ESB_PIPE_COUNT; pipe++) {
        struct ring_buf *rx_buf = &state.rx_bufs[pipe];
        while (!ring_buf_is_empty(rx_buf)) {
            struct esb_event_envelope env;
            int diag_rx = 0;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_set_pipe(pipe);
#endif
            int item_err = zmk_split_esb_get_item(rx_buf, (uint8_t *)&env, 
                                                  sizeof(struct esb_event_envelope));
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
            uint32_t ord_t = 0;
            if (item_err == 0) {
                /* first, so the diagnostics can log how late it came */
                ord_t = zmk_split_esb_order_on_rx(env.payload.source, (uint8_t *)&env,
                                                  sizeof(env));
            }
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_item_result(pipe, item_err, rx_buf);
            if (item_err == 0) {
                diag_rx = zmk_split_esb_diag_on_rx_item(pipe, (uint8_t *)&env);
                if (diag_rx & ESB_DIAG_RX_CONSUMED) {
                    continue; /* a diag stats page, or a copy of a message already handled */
                }
            }
#endif
            if (item_err == -EAGAIN) {
                /* The rest of this message has not arrived yet. Leave it in the
                 * ring: the next RX submits this work again. */
                break;
            }
            switch (item_err) {
            case 0:
                if ((uint8_t)env.payload.event.type == ZMK_SPLIT_ESB_HEARTBEAT_TYPE) {
                    /* not a ZMK event: only its time trailer matters (taken above) */
                    break;
                }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
                if (&esb_central == active_transport) {
                    /* passed on in the order the events happened, see order.c */
                    zmk_split_esb_order_push(env.payload.source, ord_t, &env.payload.event,
                                             diag_rx);
                    break;
                }
#endif
                deliver_event(env.payload.source, &env.payload.event, diag_rx);
                break;
            case -EINVAL:
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
                esb_rf_ch_hop();
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */
                break;
            default:
                // LOG_WRN("Issue fetching an item from the RX buffer: %d", item_err);
                break;
            }
        }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_pipe_done(pipe, rx_buf);
#endif
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    zmk_split_esb_order_run();
#endif
}

K_WORK_DEFINE(process_rx_work, process_rx_work_cb);

static void process_rx_cb(uint8_t pipe) {
    k_work_submit(&process_rx_work);
}
