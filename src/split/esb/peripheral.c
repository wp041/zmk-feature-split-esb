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
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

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

/* Room at the end of the TX ring that input events (the trackball) may not use.
 * Input comes up to about a thousand times a second and is never sent again.
 * While the radio keeps sending one message again (a key, up to
 * CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_POSITION times), nothing leaves the queue, and
 * input fills the ring in a fraction of a second. Without this room every event
 * after that is dropped, keys included. */
#define TX_INPUT_RESERVE_ITEMS MIN(16, CONFIG_ZMK_SPLIT_ESB_EVENT_BUFFER_ITEMS / 4)
#define TX_INPUT_RESERVE_BYTES (TX_BUFFER_SIZE * TX_INPUT_RESERVE_ITEMS)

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
        if ((uint8_t)evt->type == ZMK_SPLIT_ESB_KEY_STATE_TYPE) {
            return ZMK_SPLIT_ESB_KEY_STATE_DATA_SIZE;
        }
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
        if ((uint8_t)evt->type == ZMK_SPLIT_ESB_KEY_STATE_TYPE) {
            return CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_STATE;
        }
        return 0;
    }
}

/* Input events may only use the TX ring up to the reserve. */
static bool input_has_room(void) {
    return ring_buf_space_get(&tx_buf) >= TX_INPUT_RESERVE_BYTES + TX_BUFFER_SIZE;
}

/* Puts one event into the TX ring as one message; put_id (if not NULL) gets
 * its msg_id. Does not start the radio. */
static int queue_event(const struct zmk_split_transport_peripheral_event *event,
                       uint16_t *put_id) {
    ssize_t data_size = get_payload_data_size(event);
    if (data_size < 0) {
        LOG_WRN("Failed to determine payload data size %d", data_size);
        return data_size;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    /* key and battery events get a 2 byte sequence number trailer */
    data_size += zmk_split_esb_diag_trailer_len(event->type);
#endif

    size_t payload_size = data_size
                        + sizeof(peripheral_id)
                        + sizeof(enum zmk_split_transport_peripheral_event_type);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    /* 0: zmk_split_esb_tx_put() takes the next sequence number as the msg_id
     * and stamps it into the envelope */
    uint16_t evt_msg_id = 0;
#else
    static uint16_t evt_msg_id = 0;
    if (++evt_msg_id >= UINT16_MAX - 1000) {
        evt_msg_id = 1;
    }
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
    int diag_slot = zmk_split_esb_diag_prod_enter();
#endif

    uint8_t max_retry = get_retry_count(event);
    int ret = zmk_split_esb_tx_put(&state, (uint8_t *)&env, evt_env_len, evt_msg_id, max_retry,
                                   put_id);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_prod_exit(diag_slot, ring_buf_size_get(&tx_buf));
#endif

    if (ret == -ENOSPC) {
        /* drop only this event; the ones already waiting stay */
        LOG_WRN("No room to send event to the central (have %d but only space for %d/%d)",
                ESB_MSG_EXTRA_SIZE + payload_size, ring_buf_space_get(&tx_buf),
                ring_buf_capacity_get(&tx_buf));
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_NOROOM_RESET);
        if (event->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT) {
            zmk_split_esb_diag_inc(DIAG_MSGQ_FULL_KEY);
        }
#endif
    }

    return ret;
}

/* Message ids count up and wrap: true if id is target or a later one. */
__maybe_unused static bool id_reached(uint16_t id, uint16_t target) {
    return (uint16_t)(id - target) < 0x8000;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE)
/* Trackball motion. At most one trackball message waits for the radio (is
 * queued but not on the air yet); the motion of the reports that come in
 * meanwhile is added up here and queued as one message when that one goes
 * on the air. When the radio has to send messages again and again, the
 * motion piles up here instead of in a queue of small messages that every
 * key would have to wait behind, and none of it is dropped. */

/* A waiting message that is never seen leaving (it cannot happen: every way
 * out tells the TX hook) stops holding back new ones after this long. */
#define IN_WAIT_STALE_MS 1000
/* While motion is left over, look again this often. */
#define IN_RETRY_MS 20

static struct k_spinlock in_lock;
static int32_t in_acc_x, in_acc_y;
static uint8_t in_acc_reg;
static bool in_acc_has;
static bool in_waiting;
static uint16_t in_waiting_id;
static uint32_t in_waiting_since;

static void in_flush_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(in_flush_work, in_flush_work_cb);

static bool is_xy_event(const struct zmk_split_transport_peripheral_event *ev) {
    return ev->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT &&
           ev->data.input_event.type == INPUT_EV_REL &&
           ev->data.input_event.code == CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE_XY_CODE &&
           ev->data.input_event.sync;
}

/* Queues the motion added up so far as one message: with force even while
 * another one waits for the radio, never into the room kept for keys.
 * Returns -EBUSY if the motion has to wait. Called with in_lock held. */
static int in_flush_locked(bool force) {
    if (!in_acc_has) {
        return 0;
    }
    if ((in_waiting && !force) || !input_has_room()) {
        return -EBUSY;
    }

    int16_t x = (int16_t)CLAMP(in_acc_x, -INT16_MAX, INT16_MAX);
    int16_t y = (int16_t)CLAMP(in_acc_y, -INT16_MAX, INT16_MAX);
    struct zmk_split_transport_peripheral_event ev;

    memset(&ev, 0, sizeof(ev));
    ev.type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT;
    ev.data.input_event.reg = in_acc_reg;
    ev.data.input_event.sync = 1;
    ev.data.input_event.type = INPUT_EV_REL;
    ev.data.input_event.code = CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE_XY_CODE;
    /* the packing of &zip_xyz: X in the high, Y in the low 16 bits */
    ev.data.input_event.value = (int32_t)(((uint32_t)(uint16_t)x << 16) | (uint16_t)y);

    uint16_t id = 0;
    int ret = queue_event(&ev, &id);
    if (ret == 0) {
        in_acc_x -= x;
        in_acc_y -= y;
        in_acc_has = in_acc_x != 0 || in_acc_y != 0;
        in_waiting = true;
        in_waiting_id = id;
        in_waiting_since = k_uptime_get_32();
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_IN_SENT);
#endif
    }
    return ret;
}

static void in_flush_work_cb(struct k_work *work) {
    k_spinlock_key_t key = k_spin_lock(&in_lock);
    if (in_waiting && k_uptime_get_32() - in_waiting_since > IN_WAIT_STALE_MS) {
        in_waiting = false;
    }
    in_flush_locked(false);
    bool left = in_acc_has;
    k_spin_unlock(&in_lock, key);

    begin_tx();
    if (left) {
        k_work_schedule(&in_flush_work, K_MSEC(IN_RETRY_MS));
    }
}

static int report_xy_event(const struct zmk_split_transport_peripheral_event *event) {
    uint32_t v = (uint32_t)event->data.input_event.value;
    int16_t x = (int16_t)(v >> 16);
    int16_t y = (int16_t)(v & 0xFFFF);

    k_spinlock_key_t key = k_spin_lock(&in_lock);
    if (in_acc_has && in_acc_reg != event->data.input_event.reg && in_flush_locked(true) != 0) {
        /* another device and no room for the motion of the first one */
        in_acc_x = 0;
        in_acc_y = 0;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_IN_LOST);
#endif
    }
    in_acc_reg = event->data.input_event.reg;
    /* saturate: a long outage must not wrap the sum */
    in_acc_x = CLAMP(in_acc_x + x, -INT16_MAX, INT16_MAX);
    in_acc_y = CLAMP(in_acc_y + y, -INT16_MAX, INT16_MAX);
    in_acc_has = in_acc_x != 0 || in_acc_y != 0;
    int ret = in_flush_locked(false);
    k_spin_unlock(&in_lock, key);

    if (ret == -EBUSY) {
        /* sent with the next message; look again in a moment in case no
         * hook call comes first */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_IN_MERGED);
#endif
        k_work_schedule(&in_flush_work, K_MSEC(IN_RETRY_MS));
        ret = 0;
    }
    return ret;
}
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE) */

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
/* Key state reports. After every key event, and every interval while a key
 * is down or the central has not acknowledged the latest state, this half
 * sends which of its keys are down. The report is queued behind every event
 * queued before it, so the central can trust it: a key it has down that the
 * report has up lost its release (see central.c). */

/* A report that is never seen going on the air stops holding back new ones
 * after this long. */
#define KS_WAIT_STALE_MS 1000
/* While reports go unacknowledged (the central is off or out of reach), the
 * time between them doubles up to this. A key event starts over, and so does
 * the first message the central acknowledges again (see tx_hook). */
#define KS_INTERVAL_MAX_MS 5000

static struct k_spinlock ks_lock;
static uint8_t ks_down[ZMK_SPLIT_ESB_KEY_STATE_BYTES];
/* Counts key events. Starts ahead of ks_acked_gen, so that the state goes
 * out once after boot (keys the central holds from before a reset). */
static uint32_t ks_gen = 1;
/* ks_gen when the newest report the central acknowledged was taken. */
static uint32_t ks_acked_gen;
/* A report queued and not on the air yet. */
static bool ks_waiting;
static uint16_t ks_waiting_id;
static uint32_t ks_waiting_gen;
static uint32_t ks_waiting_since;
/* The report on the air. */
static bool ks_air;
static uint16_t ks_air_id;
static uint32_t ks_air_gen;
/* Reports queued since the last acknowledged one or key event. */
static uint8_t ks_unacked;

/* Called with ks_lock held. */
static uint32_t ks_interval_ms_locked(void) {
    uint32_t ms = CONFIG_ZMK_SPLIT_ESB_KEY_STATE_INTERVAL_MS << MIN(ks_unacked, 5);
    return MIN(ms, MAX(KS_INTERVAL_MAX_MS, CONFIG_ZMK_SPLIT_ESB_KEY_STATE_INTERVAL_MS));
}

static void ks_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(ks_work, ks_work_cb);

static void ks_work_cb(struct k_work *work) {
    uint32_t now = k_uptime_get_32();
    bool down = false;
    uint32_t next_ms;

    k_spinlock_key_t key = k_spin_lock(&ks_lock);
    for (int i = 0; i < ZMK_SPLIT_ESB_KEY_STATE_BYTES; i++) {
        down = down || ks_down[i] != 0;
    }
    bool news = ks_gen != ks_acked_gen;
    if (ks_waiting && now - ks_waiting_since > KS_WAIT_STALE_MS) {
        ks_waiting = false;
    }
    /* the base interval after a key event or an acknowledged report, then
     * longer with every report that goes unacknowledged */
    next_ms = ks_interval_ms_locked();
    if ((news || down) && !ks_waiting) {
        struct zmk_split_transport_peripheral_event ev;
        uint16_t id = 0;

        memset(&ev, 0, sizeof(ev));
        ev.type = (enum zmk_split_transport_peripheral_event_type)ZMK_SPLIT_ESB_KEY_STATE_TYPE;
        memcpy(&ev.data, ks_down, sizeof(ks_down));
        if (queue_event(&ev, &id) == 0) {
            ks_waiting = true;
            ks_waiting_id = id;
            ks_waiting_gen = ks_gen;
            ks_waiting_since = now;
            if (ks_unacked < UINT8_MAX) {
                ks_unacked++;
            }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
            zmk_split_esb_diag_inc(DIAG_KS_SENT);
#endif
        }
    }
    k_spin_unlock(&ks_lock, key);

    begin_tx();
    if (news || down) {
        k_work_schedule(&ks_work, K_MSEC(next_ms));
    }
}
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC) */

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE) || IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
#define ENV_TYPE_OFFSET offsetof(struct esb_event_envelope, payload.event)

/* Told by app_esb.c what the radio does with each message: from the ESB
 * event ISR or with the TX path locked, so only bookkeeping here. */
static void tx_hook(app_esb_tx_result_t result, uint16_t msg_id, const uint8_t *data,
                    uint32_t len) {
    if (len <= ENV_TYPE_OFFSET) {
        return;
    }
    uint8_t type = data[ENV_TYPE_OFFSET];
    /* STARTED or DROPPED: the message is no longer waiting */
    bool left_queue = result != APP_ESB_TX_DELIVERED;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    if (type == ZMK_SPLIT_ESB_KEY_STATE_TYPE || (left_queue && ks_waiting) ||
        (result == APP_ESB_TX_DELIVERED && ks_unacked > 1)) {
        bool kick = false;
        k_spinlock_key_t key = k_spin_lock(&ks_lock);
        if (type == ZMK_SPLIT_ESB_KEY_STATE_TYPE) {
            if (result == APP_ESB_TX_STARTED) {
                if (ks_waiting && msg_id == ks_waiting_id) {
                    ks_air = true;
                    ks_air_id = msg_id;
                    ks_air_gen = ks_waiting_gen;
                }
            } else if (ks_air && msg_id == ks_air_id) {
                ks_air = false;
                if (result == APP_ESB_TX_DELIVERED) {
                    ks_acked_gen = ks_air_gen;
                    ks_unacked = 0;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
                    zmk_split_esb_diag_inc(DIAG_KS_ACKED);
#endif
                }
            }
        }
        if (left_queue && ks_waiting && id_reached(msg_id, ks_waiting_id)) {
            ks_waiting = false;
        }
        if (result == APP_ESB_TX_DELIVERED && ks_unacked > 1) {
            /* the central hears this half again: report now, not after the
             * long wait the unacknowledged reports built up */
            ks_unacked = 0;
            kick = true;
        }
        k_spin_unlock(&ks_lock, key);
        if (kick) {
            k_work_reschedule(&ks_work, K_NO_WAIT);
        }
    }
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE)
    if (type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT &&
        result == APP_ESB_TX_DROPPED) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_IN_LOST);
#endif
    }
    if (left_queue && in_waiting) {
        bool flush = false;
        k_spinlock_key_t key = k_spin_lock(&in_lock);
        if (in_waiting && id_reached(msg_id, in_waiting_id)) {
            in_waiting = false;
            flush = in_acc_has;
        }
        k_spin_unlock(&in_lock, key);
        if (flush) {
            k_work_reschedule(&in_flush_work, K_NO_WAIT);
        }
    }
#endif
}
#endif

/* A key event. In one step: the motion added up before it is queued first,
 * the key state changes, and the event is queued. So no key state report
 * ever shows a state that differs from the events queued before it. */
static int report_key_event(const struct zmk_split_transport_peripheral_event *event) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    k_spinlock_key_t ks_key = k_spin_lock(&ks_lock);
    uint8_t pos = event->data.key_position_event.position;
    if (pos < ZMK_SPLIT_ESB_KEY_STATE_POSITIONS) {
        if (event->data.key_position_event.pressed) {
            ks_down[pos / 8] |= BIT(pos % 8);
        } else {
            ks_down[pos / 8] &= ~BIT(pos % 8);
        }
    }
    ks_gen++;
    ks_unacked = 0;
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE)
    k_spinlock_key_t in_key = k_spin_lock(&in_lock);
    in_flush_locked(true);
    k_spin_unlock(&in_lock, in_key);
#endif

    int ret = queue_event(event, NULL);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    k_spin_unlock(&ks_lock, ks_key);
    k_work_schedule(&ks_work, K_MSEC(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_INTERVAL_MS));
#endif
    return ret;
}

static int
split_peripheral_esb_report_event(const struct zmk_split_transport_peripheral_event *event) {
    int ret;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    zmk_split_esb_diag_count_issued(event->type);
#endif

    if (event->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT) {
        ret = report_key_event(event);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE)
    } else if (is_xy_event(event)) {
        ret = report_xy_event(event);
#endif
    } else if (event->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT &&
               !input_has_room()) {
        /* Keep the reserve for keys and the rest: drop this input event. It takes
         * no sequence number, so the central sees no gap for it. */
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
        zmk_split_esb_diag_inc(DIAG_MSGQ_PURGE);
#endif
        ret = -ENOSPC;
    } else {
        ret = queue_event(event, NULL);
    }

    begin_tx();

    return ret;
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
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE) || IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    zmk_split_esb_set_tx_hook(tx_hook);
#endif
    int ret = zmk_split_esb_init(APP_ESB_MODE_PTX, zmk_split_esb_on_ptx_esb_callback);
    if (ret < 0) {
        LOG_ERR("zmk_split_esb_init failed (ret %d)", ret);
        return ret;
    }
    k_work_submit(&notify_status_work);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_DIAG)
    k_work_schedule(&diag_page_work, K_SECONDS(3));
#endif
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC)
    k_work_schedule(&ks_work, K_SECONDS(2));
#endif
    return 0;
}

SYS_INIT(zmk_split_esb_peripheral_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

static void process_rx_work_cb(struct k_work *work) {
    for (int pipe = 0; pipe < CONFIG_ESB_PIPE_COUNT; pipe++) {
        struct ring_buf *rx_buf = &state.rx_bufs[pipe];
        while (!ring_buf_is_empty(rx_buf)) {
            struct esb_command_envelope env;
            int item_err = zmk_split_esb_get_item(rx_buf, (uint8_t *)&env,
                                                  sizeof(struct esb_command_envelope));
            if (item_err == -EAGAIN) {
                /* the rest has not arrived yet; the next RX submits this work again */
                break;
            }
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
