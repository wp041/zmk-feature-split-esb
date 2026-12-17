/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * ESB split, central: pass the events of all peripherals on in the order they
 * happened (CONFIG_ZMK_SPLIT_ESB_ORDER).
 *
 * Every message of a peripheral carries its clock (the time trailer, see
 * common.h). Per peripheral the central keeps the offset between that clock
 * and its own: the smallest difference seen, which belongs to the messages
 * that arrived fastest. It may grow slowly with time, as the two crystals
 * drift apart. A message's time on the central clock is its stamp plus the
 * offset, and its delay is how much later than that it arrived.
 *
 * A peripheral sends its messages strictly in the order it queued them. So
 * once the central has a message stamped at t from it, it has everything that
 * peripheral queued before t (or that is lost for good): t is that
 * peripheral's watermark.
 *
 * Events wait in one queue per peripheral and are passed on oldest first
 * across all queues. The oldest event x (from A) goes when, for every other
 * peripheral B that was in use at x's time (its newest message promised
 * heartbeats until after x):
 * - B's watermark has reached x's time, or
 * - B's messages arrive on time and ORDER_GUARD_MS have passed since x, or
 * - ORDER_MAX_WAIT_MS (keys, sensors) or ORDER_MAX_WAIT_INPUT_MS (pointer
 *   input) have passed since x. B is then not waited for again for a while,
 *   unless a message from it arrives on time: by any event after a key or
 *   sensor event gave up on it, by pointer input only after pointer input
 *   gave up on it.
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <zmk/split/transport/types.h>

#include "common.h"
#include "order.h"

LOG_MODULE_REGISTER(esb_order, LOG_LEVEL_INF);

#define NSRC 4
#define QLEN CONFIG_ZMK_SPLIT_ESB_ORDER_QUEUE_ITEMS
#define HB_MS CONFIG_ZMK_SPLIT_ESB_ORDER_HEARTBEAT_MS
/* How late a peripheral's next message may be, past its heartbeat interval,
 * before its link counts as bad. */
#define HB_SLACK_MS 10
#define GUARD_MS CONFIG_ZMK_SPLIT_ESB_ORDER_GUARD_MS
#define WAIT_KEY_MS CONFIG_ZMK_SPLIT_ESB_ORDER_MAX_WAIT_MS
#define WAIT_INPUT_MS CONFIG_ZMK_SPLIT_ESB_ORDER_MAX_WAIT_INPUT_MS
/* A message that arrives later than this: the link of its peripheral is bad
 * ... */
#define LATE_MS 10
/* ... and counts as bad for this long after the last late message. */
#define LATE_HOLD_MS 1000
/* After waiting the longest for a peripheral, do not wait for it again for
 * this long, unless a message from it arrives on time. */
#define GIVE_UP_MS 2000
/* The peripheral clock going back by more than BACK_MS: that peripheral
 * restarted (its messages arrive in the order they were stamped). A delay
 * above JUMP_MS: start over with the offset (far past any wait, so the
 * order is lost anyway). */
#define BACK_MS 200
#define JUMP_MS 1000
/* The offset may grow by 1 ms per DRIFT_PER_MS ms (100 ppm; both crystals
 * are 50 ppm or better). */
#define DRIFT_PER_MS 10000
/* Queued pointer motion events from one peripheral this close together are
 * added up into one. */
#define MERGE_MS 8
/* Event lines logged per summary interval. */
#define LOG_BUDGET 20

BUILD_ASSERT(QLEN >= 4 && QLEN <= 255, "ORDER_QUEUE_ITEMS must be 4..255");

enum { KIND_KEY, KIND_INPUT, KIND_OTHER };
/* given_up_until[] slots */
enum { GU_KEY, GU_INPUT, GU_COUNT };

struct ord_item {
    uint32_t t;       /* when it happened, central clock */
    uint32_t arrived; /* when it arrived */
    uint32_t seq;     /* arrival order across all peripherals */
    int16_t diag_rx;
    uint8_t src;
    uint8_t kind;
    struct zmk_split_transport_peripheral_event ev;
};

struct ord_src {
    struct ord_item q[QLEN];
    uint8_t head;
    uint8_t n;
    bool stamped;            /* its newest message had a time trailer */
    bool clock;              /* ofs is known */
    int32_t ofs;             /* central ms minus peripheral ms */
    uint32_t drift_at;       /* when ofs last grew by the drift allowance */
    uint32_t last_pt;        /* newest stamp, peripheral clock */
    uint32_t wm;             /* newest stamp, central clock: the watermark */
    uint32_t last_rx;        /* when its newest message arrived */
    int32_t last_d;          /* delay of its newest message, -1: not stamped */
    uint32_t promise_until;  /* it sends at least every HB_MS until then */
    uint32_t late_until;               /* its link counts as bad until then */
    uint32_t given_up_until[GU_COUNT]; /* not waited for until then: by keys, by input */
    bool out_valid;
    uint32_t out_t; /* time of the newest event passed on from it */
    /* since the last summary */
    uint32_t c_msgs, c_late, c_dmax, c_resets;
    uint32_t c_hist[5]; /* delays 0-2, 3-10, 11-50, 51-200, >200 ms */
};

static struct ord_src srcs[NSRC];
static uint32_t arrival_seq;
static zmk_split_esb_order_deliver_t deliver_cb;
static uint32_t log_budget = LOG_BUDGET;

static struct {
    uint32_t pushed, merged, waited, wait_sum, wait_max, swaps, gave_up, slips, slip_max, full;
} st;

static void order_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(order_work, order_work_cb);

static inline bool before(uint32_t a, uint32_t b) { return (int32_t)(a - b) < 0; }
static inline bool after(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

static uint8_t kind_of(const struct zmk_split_transport_peripheral_event *ev) {
    switch (ev->type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT:
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return KIND_KEY;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return KIND_INPUT;
    default:
        return KIND_OTHER;
    }
}

static bool is_key(const struct ord_item *it) {
    return it->ev.type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT;
}

void zmk_split_esb_order_init(zmk_split_esb_order_deliver_t deliver) { deliver_cb = deliver; }

int32_t zmk_split_esb_order_rx_delay(uint8_t source) {
    const struct ord_src *s = &srcs[source % NSRC];
    return s->stamped ? s->last_d : -1;
}

uint32_t zmk_split_esb_order_on_rx(uint8_t source, const uint8_t *env, size_t avail) {
    struct ord_src *s = &srcs[source % NSRC];
    uint32_t now = k_uptime_get_32();
    uint32_t pt;
    uint8_t promise;

    s->last_rx = now;
    s->c_msgs++;
    if (!zmk_split_esb_read_time_trailer(env, avail, &pt, &promise)) {
        /* no time trailer: never waited for, its events count as happening now */
        s->stamped = false;
        s->last_d = -1;
        s->wm = now;
        s->promise_until = now;
        return now;
    }

    if (!s->stamped || !s->clock || (int32_t)(pt - s->last_pt) < -BACK_MS) {
        /* the first stamped message, or the peripheral restarted */
        if (s->clock) {
            s->c_resets++;
        }
        s->ofs = (int32_t)(now - pt);
        s->drift_at = now;
        s->clock = true;
        s->last_pt = pt;
        s->wm = now;
    }
    s->stamped = true;

    /* the crystals drift apart: let the offset grow a little with time (it
     * shrinks at once below whenever a faster message shows it is too big) */
    uint32_t el = now - s->drift_at;
    if (el >= DRIFT_PER_MS) {
        s->ofs += (int32_t)(el / DRIFT_PER_MS);
        s->drift_at += (el / DRIFT_PER_MS) * DRIFT_PER_MS;
    }

    int32_t d = (int32_t)(now - pt) - s->ofs;
    if (d < 0) {
        s->ofs += d;
        d = 0;
    } else if (d > JUMP_MS) {
        /* far too late to be a delay: the peripheral clock jumped */
        s->ofs += d;
        d = 0;
        s->c_resets++;
    }
    if (after(pt, s->last_pt)) {
        s->last_pt = pt;
    }

    uint32_t t = now - (uint32_t)d;
    if (!before(t, s->wm)) {
        s->wm = t;
    }
    s->last_d = d;
    if (d > LATE_MS) {
        s->late_until = now + LATE_HOLD_MS;
        s->c_late++;
    } else {
        if (!after(s->late_until, now)) {
            /* keep it near now: after 24 days the clock comparison would see
             * a time left this long ago as ahead */
            s->late_until = now;
        }
        /* on time again: wait for it again */
        for (int k = 0; k < GU_COUNT; k++) {
            s->given_up_until[k] = now;
        }
    }
    if ((uint32_t)d > s->c_dmax) {
        s->c_dmax = (uint32_t)d;
    }
    s->c_hist[d <= 2 ? 0 : d <= 10 ? 1 : d <= 50 ? 2 : d <= 200 ? 3 : 4]++;
    s->promise_until = t + (uint32_t)promise * ZMK_SPLIT_ESB_ORDER_ACTIVE_UNIT_MS;
    return t;
}

/* Can x, the oldest queued event (from queue a), be passed on now? If not,
 * *wake is when to look again. *gave_up gets the peripherals (bits) that x
 * stops waiting for because it has waited the longest. */
static bool may_go(const struct ord_item *x, int a, uint32_t now, uint32_t *wake,
                   uint8_t *gave_up) {
    uint32_t longest = x->kind == KIND_KEY ? WAIT_KEY_MS : x->kind == KIND_INPUT ? WAIT_INPUT_MS : 0;
    int gu = x->kind == KIND_INPUT ? GU_INPUT : GU_KEY;
    bool ok = true;

    *gave_up = 0;
    for (int b = 0; b < NSRC; b++) {
        const struct ord_src *o = &srcs[b];

        if (b == a || !o->stamped || before(now, o->given_up_until[gu])) {
            continue;
        }
        if (!before(x->t + HB_MS + HB_SLACK_MS, o->promise_until)) {
            continue; /* b was not in use at x's time (or stops before it must send again) */
        }
        if (!before(o->wm, x->t)) {
            continue; /* b has nothing older than x left to send */
        }
        uint32_t overdue_at = o->last_rx + HB_MS + HB_SLACK_MS;
        bool on_time = !before(now, o->late_until) && !after(now, overdue_at);
        uint32_t limit = on_time ? MIN((uint32_t)GUARD_MS, longest) : longest;
        uint32_t deadline = x->t + limit;

        if (!before(now, deadline)) {
            if (!on_time && longest > 0) {
                *gave_up |= BIT(b);
            }
            continue;
        }
        ok = false;
        uint32_t w = deadline;
        if (!on_time && after(o->late_until, now) && before(o->late_until, w)) {
            w = o->late_until; /* b's link may count as good again from then on */
        }
        if (before(w, *wake)) {
            *wake = w;
        }
    }
    return ok;
}

/* Index of the queue whose head is the oldest event, or -1 if all are empty. */
static int oldest_queue(void) {
    int best = -1;
    const struct ord_item *bx = NULL;

    for (int i = 0; i < NSRC; i++) {
        const struct ord_src *s = &srcs[i];
        if (!s->n) {
            continue;
        }
        const struct ord_item *h = &s->q[s->head];
        if (!bx || before(h->t, bx->t) || (h->t == bx->t && before(h->seq, bx->seq))) {
            bx = h;
            best = i;
        }
    }
    return best;
}

static void pass_on(int a, uint32_t now) {
    struct ord_src *s = &srcs[a];
    struct ord_item it = s->q[s->head];

    s->head = (s->head + 1) % QLEN;
    s->n--;

    uint32_t waited = now - it.arrived;
    if (waited > 0) {
        st.waited++;
        st.wait_sum += waited;
        st.wait_max = MAX(st.wait_max, waited);
    }
    /* An event from another peripheral arrived before this one and still
     * waits: this one happened first and goes first. */
    for (int b = 0; b < NSRC; b++) {
        const struct ord_src *o = &srcs[b];
        if (b == a || !o->n) {
            continue;
        }
        const struct ord_item *y = &o->q[o->head];
        if (before(y->seq, it.seq)) {
            st.swaps++;
            if (log_budget && is_key(&it)) {
                log_budget--;
                LOG_WRN("ORDSWAP t=%u s=%u p=%u %c d=%u, then s=%u p=%u %c dt=%d", now, it.src,
                        it.ev.data.key_position_event.position,
                        it.ev.data.key_position_event.pressed ? 'D' : 'U', it.arrived - it.t, y->src,
                        is_key(y) ? y->ev.data.key_position_event.position : 255,
                        is_key(y) ? (y->ev.data.key_position_event.pressed ? 'D' : 'U') : '-',
                        (int32_t)(y->t - it.t));
            }
            break;
        }
    }
    s->out_valid = true;
    s->out_t = it.t;
    if (deliver_cb) {
        deliver_cb(it.src, &it.ev, it.diag_rx);
    }
}

static void run(uint32_t now) {
    for (int guard = 0; guard <= NSRC * QLEN; guard++) {
        int a = oldest_queue();
        if (a < 0) {
            return;
        }
        const struct ord_item *x = &srcs[a].q[srcs[a].head];
        uint32_t wake = now + 60000;
        uint8_t gave_up;

        if (!may_go(x, a, now, &wake, &gave_up)) {
            int32_t delay = (int32_t)(wake - now);
            k_work_reschedule(&order_work, K_MSEC(MAX(delay, 1)));
            return;
        }
        for (int b = 0; b < NSRC; b++) {
            if (!(gave_up & BIT(b))) {
                continue;
            }
            /* after a key gave up, input does not wait either; not the other way */
            srcs[b].given_up_until[GU_INPUT] = now + GIVE_UP_MS;
            if (x->kind == KIND_KEY) {
                srcs[b].given_up_until[GU_KEY] = now + GIVE_UP_MS;
            }
            st.gave_up++;
            if (log_budget) {
                log_budget--;
                LOG_WRN("ORDCAP t=%u s=%u p=%u k=%u waited=%u for s=%u last=%u", now, x->src,
                        is_key(x) ? x->ev.data.key_position_event.position : 255, x->kind,
                        now - x->t, b, now - srcs[b].last_rx);
            }
        }
        pass_on(a, now);
    }
}

static void order_work_cb(struct k_work *work) { run(k_uptime_get_32()); }

void zmk_split_esb_order_run(void) { run(k_uptime_get_32()); }

static bool xy_motion(const struct zmk_split_transport_peripheral_event *ev) {
    return ev->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT &&
           ev->data.input_event.type == INPUT_EV_REL &&
           ev->data.input_event.code == CONFIG_ZMK_SPLIT_ESB_INPUT_COALESCE_XY_CODE &&
           ev->data.input_event.sync;
}

/* Adds the motion of b to a (the packing of &zip_xyz: X in the high, Y in the
 * low 16 bits, both saturating). */
static void add_motion(struct zmk_split_transport_peripheral_event *a,
                       const struct zmk_split_transport_peripheral_event *b) {
    uint32_t va = (uint32_t)a->data.input_event.value;
    uint32_t vb = (uint32_t)b->data.input_event.value;
    int32_t x = (int32_t)(int16_t)(va >> 16) + (int16_t)(vb >> 16);
    int32_t y = (int32_t)(int16_t)(va & 0xFFFF) + (int16_t)(vb & 0xFFFF);

    x = CLAMP(x, -INT16_MAX, INT16_MAX);
    y = CLAMP(y, -INT16_MAX, INT16_MAX);
    a->data.input_event.value = (int32_t)(((uint32_t)(uint16_t)x << 16) | (uint16_t)y);
}

void zmk_split_esb_order_push(uint8_t source, uint32_t t,
                              const struct zmk_split_transport_peripheral_event *ev, int diag_rx) {
    uint32_t now = k_uptime_get_32();
    int a = source % NSRC;
    struct ord_src *s = &srcs[a];
    uint8_t kind = kind_of(ev);

    st.pushed++;

    /* Already out of order: something from another peripheral that happened
     * after this event was passed on before it arrived. */
    if (kind != KIND_OTHER) {
        for (int b = 0; b < NSRC; b++) {
            const struct ord_src *o = &srcs[b];
            if (b == a || !o->out_valid || !after(o->out_t, t)) {
                continue;
            }
            uint32_t late = o->out_t - t;
            st.slips++;
            st.slip_max = MAX(st.slip_max, late);
            if (log_budget && ev->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT) {
                log_budget--;
                LOG_WRN("ORDSLIP t=%u s=%u p=%u %c d=%u behind s=%u by=%u", now, source,
                        ev->data.key_position_event.position,
                        ev->data.key_position_event.pressed ? 'D' : 'U', now - t, b, late);
            }
            break;
        }
    }

    if (xy_motion(ev) && s->n > 0) {
        struct ord_item *tail = &s->q[(s->head + s->n - 1) % QLEN];
        if (xy_motion(&tail->ev) && tail->ev.data.input_event.reg == ev->data.input_event.reg &&
            !before(t, tail->t) && !after(t, tail->t + MERGE_MS)) {
            add_motion(&tail->ev, ev);
            st.merged++;
            return;
        }
    }

    while (s->n >= QLEN) {
        /* full: pass the oldest events on now, whatever may still come */
        int o = oldest_queue();
        if (o < 0) {
            break;
        }
        st.full++;
        pass_on(o, now);
    }

    struct ord_item *it = &s->q[(s->head + s->n) % QLEN];
    it->t = t;
    it->arrived = now;
    it->seq = arrival_seq++;
    it->diag_rx = (int16_t)diag_rx;
    it->src = source;
    it->kind = kind;
    it->ev = *ev;
    s->n++;
}

void zmk_split_esb_order_log_summary(void) {
    uint32_t now = k_uptime_get_32();

    LOG_INF("ORD q=%u mg=%u wt=%u/%u/%u sw=%u cap=%u slip=%u/%u full=%u", st.pushed, st.merged,
            st.waited, st.wait_sum, st.wait_max, st.swaps, st.gave_up, st.slips, st.slip_max,
            st.full);
    memset(&st, 0, sizeof(st));
    for (int i = 0; i < NSRC; i++) {
        struct ord_src *s = &srcs[i];
        if (!s->c_msgs && !s->stamped) {
            continue;
        }
        LOG_INF("ORDS s=%d st=%u ofs=%d n=%u late=%u dmax=%u rs=%u pr=%d gu=%d/%d", i,
                (unsigned int)s->stamped, s->ofs, s->c_msgs, s->c_late, s->c_dmax, s->c_resets,
                (int32_t)(s->promise_until - now), (int32_t)(s->given_up_until[GU_KEY] - now),
                (int32_t)(s->given_up_until[GU_INPUT] - now));
        /* how late the messages came: 0-2, 3-10, 11-50, 51-200, over 200 ms */
        LOG_INF("ORDH s=%d h=%u/%u/%u/%u/%u", i, s->c_hist[0], s->c_hist[1], s->c_hist[2],
                s->c_hist[3], s->c_hist[4]);
        s->c_msgs = 0;
        s->c_late = 0;
        s->c_dmax = 0;
        s->c_resets = 0;
        memset(s->c_hist, 0, sizeof(s->c_hist));
    }
    log_budget = LOG_BUDGET;
}
