/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * ESB split diagnostics. See diag.h.
 */

#include <stddef.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

#include <zmk/split/transport/types.h>

#include "app_esb.h"
#include "common.h"
#include "diag.h"
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include "order.h"
#endif

LOG_MODULE_REGISTER(esb_diag, LOG_LEVEL_INF);

#define TYPE_KEY ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT
#define TYPE_SENSOR ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT
#define TYPE_INPUT ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT
#define TYPE_BATT ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT
#define TYPE_KSTATE ZMK_SPLIT_ESB_KEY_STATE_TYPE
#define TYPE_HB ZMK_SPLIT_ESB_HEARTBEAT_TYPE

/* Raw envelope layout: "ZmKe" | payload_size | source | type | data... */
#define ENV_SIZE_OFS 4
#define ENV_SRC_OFS 5
#define ENV_TYPE_OFS 6
#define ENV_DATA_OFS 7

static const uint8_t magic[4] = {'Z', 'm', 'K', 'e'};

/* Wire layout assumptions the sequence stamping relies on. */
typedef struct zmk_split_transport_peripheral_event zpe_t;
BUILD_ASSERT(sizeof(((zpe_t *)0)->type) == 1, "event type must be 1 byte");
BUILD_ASSERT(offsetof(zpe_t, data) == 1, "event data must follow the type byte");
BUILD_ASSERT(sizeof(((zpe_t *)0)->data) >= ESB_DIAG_PAGE_DATA_SIZE,
             "event data too small for a stats page");
BUILD_ASSERT(sizeof(((zpe_t *)0)->data.input_event) == 12, "input_event must be 12 bytes");
BUILD_ASSERT(offsetof(zpe_t, data.input_event.code) == 1 + 4, "input_event.code at data+4");
BUILD_ASSERT(offsetof(zpe_t, data.input_event.value) == 1 + 8, "input_event.value at data+8");
BUILD_ASSERT(sizeof(((zpe_t *)0)->data.key_position_event) == 2, "key event must be 2 bytes");
BUILD_ASSERT(sizeof(((zpe_t *)0)->data.battery_event) == 1, "battery event must be 1 byte");
BUILD_ASSERT(sizeof(struct esb_msg_prefix) == 5, "prefix must be 5 bytes");
BUILD_ASSERT(offsetof(struct esb_event_envelope, payload.event) == ENV_TYPE_OFS,
             "event type must be at envelope offset 6");
BUILD_ASSERT(sizeof(struct esb_event_envelope) >= ENV_DATA_OFS + ESB_DIAG_PAGE_DATA_SIZE,
             "envelope must hold a stats page");
BUILD_ASSERT(sizeof(((zpe_t *)0)->data) >= ZMK_SPLIT_ESB_KEY_STATE_DATA_SIZE,
             "event data too small for a key state report");
BUILD_ASSERT(ZMK_SPLIT_ESB_KEY_STATE_BYTES + 2 <= ZMK_SPLIT_ESB_KEY_STATE_DATA_SIZE,
             "no room for the sequence number in a key state report");
BUILD_ASSERT(TYPE_KSTATE < ESB_DIAG_TYPE_BASE || TYPE_KSTATE >= ESB_DIAG_TYPE_BASE + ESB_DIAG_PAGES,
             "the key state type must not be a stats page type");
BUILD_ASSERT(TYPE_HB < ESB_DIAG_TYPE_BASE || TYPE_HB >= ESB_DIAG_TYPE_BASE + ESB_DIAG_PAGES,
             "the heartbeat type must not be a stats page type");
BUILD_ASSERT(TYPE_HB != TYPE_KSTATE, "the heartbeat and key state types must differ");

static atomic_t ctrs[DIAG_CTR_COUNT];

void zmk_split_esb_diag_inc(enum esb_diag_ctr ctr) {
    if ((unsigned)ctr < DIAG_CTR_COUNT) {
        atomic_inc(&ctrs[ctr]);
    }
}

static void gauge_max(enum esb_diag_ctr g, uint32_t v) {
    atomic_val_t cur = atomic_get(&ctrs[g]);
    while ((uint32_t)cur < v) {
        if (atomic_cas(&ctrs[g], cur, (atomic_val_t)v)) {
            break;
        }
        cur = atomic_get(&ctrs[g]);
    }
}

/* Milliseconds from stamp to now. Stamps are taken as k_uptime_get_32() | 1
 * (nonzero means "set"), which can put them 1 ms after now. */
static uint32_t ms_between(uint32_t now, uint32_t stamp) {
    int32_t d = (int32_t)(now - stamp);
    return d > 0 ? (uint32_t)d : 0;
}

static bool has_magic(const uint8_t *b, size_t len) {
    return len >= sizeof(magic) && memcmp(b, magic, sizeof(magic)) == 0;
}

bool zmk_split_esb_diag_is_page_type(uint8_t type) {
    return type >= ESB_DIAG_TYPE_BASE && type < ESB_DIAG_TYPE_BASE + ESB_DIAG_PAGES;
}

/* Offset of the 16-bit sequence stamp inside a raw envelope, or -1. */
static int seq_offset(const uint8_t *env, size_t avail) {
    if (avail <= ENV_TYPE_OFS) {
        return -1;
    }
    uint8_t psize = env[ENV_SIZE_OFS];
    uint8_t type = env[ENV_TYPE_OFS];
    int ofs;

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    {
        /* with a time trailer at the end, the sequence number is where it is without */
        ssize_t data = zmk_split_esb_event_data_size(type);
        if (data >= 0 && (size_t)psize == 2 + (size_t)data + zmk_split_esb_diag_trailer_len(type) +
                                             ZMK_SPLIT_ESB_TIME_TRAILER_LEN) {
            psize -= ZMK_SPLIT_ESB_TIME_TRAILER_LEN;
        }
    }
#endif
    if (type == TYPE_HB && psize == 2 + 2) {
        ofs = ENV_DATA_OFS; /* the sequence trailer is all a heartbeat has */
    } else if (type == TYPE_KEY && psize == 2 + 2 + 2) {
        ofs = ENV_DATA_OFS + 2; /* trailer after position, pressed */
    } else if (type == TYPE_BATT && psize == 2 + 1 + 2) {
        ofs = ENV_DATA_OFS + 1; /* trailer after level */
    } else if (type == TYPE_INPUT && psize == 2 + 12) {
        ofs = ENV_DATA_OFS + 6; /* padding between code and value */
    } else if (zmk_split_esb_diag_is_page_type(type) && psize == 2 + ESB_DIAG_PAGE_DATA_SIZE) {
        ofs = ENV_DATA_OFS + 2 * ESB_DIAG_PAGE_VALUES;
    } else if (type == TYPE_KSTATE && psize == 2 + ZMK_SPLIT_ESB_KEY_STATE_DATA_SIZE) {
        ofs = ENV_DATA_OFS + ZMK_SPLIT_ESB_KEY_STATE_BYTES; /* after the key bits */
    } else {
        return -1;
    }
    if ((size_t)ofs + 2 > avail) {
        return -1;
    }
    return ofs;
}

__maybe_unused static uint16_t read_seq(const uint8_t *env, size_t avail) {
    if (!has_magic(env, avail)) {
        return 0;
    }
    int ofs = seq_offset(env, avail);
    return ofs < 0 ? 0 : sys_get_le16(&env[ofs]);
}

static bool legit_retry(uint8_t r) {
    return r == 0 || r == CONFIG_ZMK_SPLIT_ESB_RETRY_INPUT_EVENT ||
           r == CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_POSITION ||
           r == CONFIG_ZMK_SPLIT_ESB_RETRY_SENSOR_EVENT ||
           r == CONFIG_ZMK_SPLIT_ESB_RETRY_BATTERY_EVENT ||
           r == CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_STATE;
}

/* True if the packet holds the start of a key position envelope anywhere. */
static bool packet_has_key(const uint8_t *b, size_t len) {
    for (size_t i = 0; i + ENV_TYPE_OFS < len; i++) {
        if (b[i] == magic[0] && i + sizeof(magic) <= len &&
            memcmp(&b[i], magic, sizeof(magic)) == 0 && b[i + ENV_TYPE_OFS] == TYPE_KEY) {
            return true;
        }
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* Peripheral: producer                                                 */
/* ------------------------------------------------------------------ */

#define PROD_SLOTS 4

static atomic_t seq_ctr;
static atomic_t last_issued_seq;
static atomic_t prod_depth;
static volatile uint8_t prod_stage[PROD_SLOTS];

size_t zmk_split_esb_diag_trailer_len(uint8_t type) {
    return (type == TYPE_KEY || type == TYPE_BATT || type == TYPE_HB) ? 2 : 0;
}

void zmk_split_esb_diag_count_issued(uint8_t type) {
    if (type == TYPE_KEY) {
        zmk_split_esb_diag_inc(DIAG_ISSUED_KEY);
    } else if (type == TYPE_INPUT) {
        zmk_split_esb_diag_inc(DIAG_ISSUED_INPUT);
    } else if (type == TYPE_SENSOR) {
        zmk_split_esb_diag_inc(DIAG_ISSUED_SENSOR);
    } else if (type == TYPE_BATT) {
        zmk_split_esb_diag_inc(DIAG_ISSUED_BATT);
    } else if (zmk_split_esb_diag_is_page_type(type)) {
        zmk_split_esb_diag_inc(DIAG_ISSUED_PAGE);
    }
}

/* Same sequence as the original evt_msg_id (1..SEQ_MOD), but atomic so two
 * producer contexts can never get the same id. */
uint16_t zmk_split_esb_diag_next_seq(void) {
    atomic_val_t v = atomic_inc(&seq_ctr);
    uint16_t seq = (uint16_t)(((uint32_t)v % ESB_DIAG_SEQ_MOD) + 1);
    atomic_set(&last_issued_seq, seq);
    return seq;
}

void zmk_split_esb_diag_stamp_seq(uint8_t *env, uint16_t seq) {
    int ofs = seq_offset(env, sizeof(struct esb_event_envelope));
    if (ofs >= 0) {
        sys_put_le16(seq, &env[ofs]);
    }
}

/* Producers nest strictly (a preempting producer finishes before the one it
 * preempted resumes), so the nesting depth is a stable slot index. */
int zmk_split_esb_diag_prod_enter(void) {
    atomic_val_t d = atomic_inc(&prod_depth);
    for (int i = 0; i < MIN((int)d, PROD_SLOTS); i++) {
        if (prod_stage[i] != DIAG_STAGE_IDLE) {
            zmk_split_esb_diag_inc(DIAG_PROD_INTERLEAVE);
            break;
        }
    }
    int slot = MIN((int)d, PROD_SLOTS - 1);
    prod_stage[slot] = DIAG_STAGE_IN_ENV;
    return slot;
}

void zmk_split_esb_diag_prod_stage(int slot, uint8_t stage) { prod_stage[slot] = stage; }

void zmk_split_esb_diag_prod_exit(int slot, uint32_t ring_used) {
    prod_stage[slot] = DIAG_STAGE_IDLE;
    atomic_dec(&prod_depth);
    gauge_max(DIAG_G_RING_HWM, ring_used);
}

void zmk_split_esb_diag_fill_page(uint8_t page, uint8_t *data) {
    for (int i = 0; i < ESB_DIAG_PAGE_VALUES; i++) {
        int idx = page * ESB_DIAG_PAGE_VALUES + i;
        uint32_t v = 0;

        if (idx == DIAG_G_RETRY_USED) {
            v = zmk_split_esb_diag_retry_used();
        } else if (idx == DIAG_G_UPTIME_S) {
            v = k_uptime_get_32() / 1000;
        } else if (idx == DIAG_G_OUTAGE_MAX_MS) {
            v = MIN((uint32_t)atomic_get(&ctrs[idx]), UINT16_MAX);
        } else if (idx < DIAG_CTR_COUNT) {
            v = (uint32_t)atomic_get(&ctrs[idx]);
        }
        /* counters wrap at 16 bits, the analysis unwraps them */
        sys_put_le16((uint16_t)v, &data[i * 2]);
    }
}

/* ------------------------------------------------------------------ */
/* Both roles: TX ring consumer                                         */
/* ------------------------------------------------------------------ */

static atomic_t consumer_depth;

void zmk_split_esb_diag_consumer_enter(void) { atomic_inc(&consumer_depth); }

void zmk_split_esb_diag_consumer_exit(void) { atomic_dec(&consumer_depth); }

void zmk_split_esb_diag_on_consume(const uint8_t *buf, size_t len, uint16_t msg_id,
                                   uint8_t max_retry) {
    if (IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)) {
        return;
    }
    if (atomic_get(&consumer_depth) > 1) {
        zmk_split_esb_diag_inc(DIAG_CONSUMER_NESTED);
    }
    if (k_is_in_isr()) {
        zmk_split_esb_diag_inc(DIAG_ISR_CONSUME);
    }
    for (int i = 0; i < PROD_SLOTS; i++) {
        if (prod_stage[i] == DIAG_STAGE_AFTER_ENV) {
            zmk_split_esb_diag_inc(DIAG_RACE_A);
        } else if (prod_stage[i] == DIAG_STAGE_AFTER_CRC) {
            zmk_split_esb_diag_inc(DIAG_RACE_B);
        }
    }
    if (!has_magic(buf, len)) {
        zmk_split_esb_diag_inc(DIAG_BAD_START);
    }
    for (size_t i = 1; i + sizeof(magic) <= len; i++) {
        if (buf[i] == magic[0] && memcmp(&buf[i], magic, sizeof(magic)) == 0) {
            zmk_split_esb_diag_inc(DIAG_MULTI_ENV);
            break;
        }
    }
    uint16_t last = (uint16_t)atomic_get(&last_issued_seq);
    uint32_t behind = ((uint32_t)last + ESB_DIAG_SEQ_MOD - msg_id) % ESB_DIAG_SEQ_MOD;
    /* the TX ring and the radio queue hold up to ~130 messages between them */
    if (!legit_retry(max_retry) || msg_id == 0 || msg_id > ESB_DIAG_SEQ_MOD || behind > 1024) {
        zmk_split_esb_diag_inc(DIAG_FAKE_META);
    }
}

/* ------------------------------------------------------------------ */
/* Both roles: radio wrapper                                            */
/* ------------------------------------------------------------------ */

static volatile uint16_t inflight_id;
static volatile bool inflight_key;
static uint32_t outage_start;

void zmk_split_esb_diag_set_inflight(const uint8_t *data, size_t len, uint16_t msg_id) {
    inflight_id = msg_id;
    inflight_key = packet_has_key(data, len);
}

void zmk_split_esb_diag_tx_success(uint32_t tx_attempts, uint8_t ch_idx, uint16_t cur_msg_id) {
    zmk_split_esb_diag_inc(DIAG_TX_OK);
    if (tx_attempts <= 1) {
        zmk_split_esb_diag_inc(DIAG_ATT_1);
    } else if (tx_attempts == 2) {
        zmk_split_esb_diag_inc(DIAG_ATT_2);
    } else if (tx_attempts <= 4) {
        zmk_split_esb_diag_inc(DIAG_ATT_3_4);
    } else if (tx_attempts <= 7) {
        zmk_split_esb_diag_inc(DIAG_ATT_5_7);
    } else {
        zmk_split_esb_diag_inc(DIAG_ATT_8P);
    }
    zmk_split_esb_diag_inc(ch_idx == 0 ? DIAG_OK_CH0 : DIAG_OK_CH_OTHER);
    /* The retry entry that gets removed is cur_msg_id, not the one that was sent. */
    if (inflight_id != 0 && cur_msg_id != inflight_id) {
        zmk_split_esb_diag_inc(DIAG_OK_WRONG_ID);
    }
    if (outage_start) {
        uint32_t dur = ms_between(k_uptime_get_32(), outage_start);
        if (dur > 10) {
            zmk_split_esb_diag_inc(DIAG_OUTAGE_GT10MS);
        }
        if (dur > 50) {
            zmk_split_esb_diag_inc(DIAG_OUTAGE_GT50MS);
        }
        gauge_max(DIAG_G_OUTAGE_MAX_MS, dur);
        outage_start = 0;
    }
    inflight_id = 0;
    inflight_key = false;
}

void zmk_split_esb_diag_tx_failed(uint8_t ch_idx, uint16_t cur_msg_id) {
    zmk_split_esb_diag_inc(DIAG_TX_FAIL);
    zmk_split_esb_diag_inc(ch_idx == 0 ? DIAG_FAIL_CH0 : DIAG_FAIL_CH_OTHER);
    /* The retry logic is about to act on cur_msg_id, not on the one that failed. */
    if (inflight_id != 0 && cur_msg_id != inflight_id) {
        zmk_split_esb_diag_inc(DIAG_FAIL_WRONG_ID);
    }
    if (!outage_start) {
        outage_start = k_uptime_get_32() | 1;
    }
}

void zmk_split_esb_diag_requeue(const uint8_t *data, size_t len, uint16_t msg_id) {
    zmk_split_esb_diag_inc(DIAG_REQUEUE);
    if (msg_id != inflight_id) {
        /* The packet that failed is dropped and a copy of another one is sent again. */
        if (inflight_key) {
            zmk_split_esb_diag_inc(DIAG_LOST_INFLIGHT_KEY);
        }
        if (packet_has_key(data, len)) {
            zmk_split_esb_diag_inc(DIAG_DUP_KEY_REQUEUE);
        }
    }
}

void zmk_split_esb_diag_dispose(void) {
    zmk_split_esb_diag_inc(DIAG_DISPOSE);
    if (inflight_key) {
        zmk_split_esb_diag_inc(DIAG_LOST_INFLIGHT_KEY);
    }
}

void zmk_split_esb_diag_msgq_level(uint32_t used) { gauge_max(DIAG_G_MSGQ_HWM, used); }

void zmk_split_esb_diag_msgq_full(const uint8_t *data, size_t len) {
    zmk_split_esb_diag_inc(DIAG_MSGQ_FULL);
    if (packet_has_key(data, len)) {
        zmk_split_esb_diag_inc(DIAG_MSGQ_FULL_KEY);
    }
}

void zmk_split_esb_diag_hop(int set_channel_ret) {
    zmk_split_esb_diag_inc(set_channel_ret == 0 ? DIAG_HOP_OK : DIAG_HOP_EBUSY);
}

/* ------------------------------------------------------------------ */
/* Central                                                              */
/* ------------------------------------------------------------------ */

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)

#define NPIPE CONFIG_ESB_PIPE_COUNT
#define NSRC 4
#define NKEY 128
#define HOLD_MS 500
#define SPIN_LOG_MS 20

struct pipe_rx {
    uint32_t pkts;
    uint32_t badstart;
    uint32_t rssi_n;
    uint32_t rssi_sum;
    uint8_t rssi_min;
    uint8_t rssi_max;
    uint8_t rssi_last;
};

struct pipe_err {
    uint32_t crc_a, crc_b, crc_al, crc_bl, crc_il, crc_other;
    uint32_t prefix, prefix_bytes, size, noroom;
};

struct seq_state {
    bool init;
    uint8_t stale_run;
    uint16_t last0;
    uint32_t seen[8];
    uint32_t inorder, gap_msgs, gap_events, late, dup, stale, resets, drop;
};

/* The last stamped messages of a half: a message whose sequence number and
 * bytes both match one of these is a copy. */
#define HIST_LEN 32
struct seq_hist {
    uint8_t next;
    uint16_t seq[HIST_LEN];
    uint32_t crc[HIST_LEN];
};

struct src_cnt {
    uint32_t msgs, key, input, sensor, batt, other, pages;
    uint32_t ks, ks_rel, ks_miss; /* key state reports, keys they released, presses they show lost */
    uint32_t hb;                  /* heartbeats */
};

struct key_state {
    uint8_t pressed;
    uint8_t press_was_late;
    uint16_t press_seq;
    uint32_t press_ms;
    uint32_t press_spin_ms;
    uint32_t press_gap_ev;
    uint32_t press_resets;
};

static struct pipe_rx prx[NPIPE];
static struct pipe_err perr[NPIPE];
static struct seq_state sst[NSRC];
static struct seq_hist shist[NSRC];
static struct src_cnt scnt[NSRC];
static struct key_state kst[NKEY];
static volatile uint32_t pending_since[NPIPE];

static struct ring_buf *c_rx_bufs;
static size_t c_rx_count;
static uint8_t cur_pipe;
static uint32_t spin_start[NPIPE];
static uint32_t spin_hist[4];
static uint32_t spin_max;
static uint32_t spin_total_ms;
static uint32_t log_budget = 20;
static uint32_t dump_budget = 5;
static uint32_t drop_budget = 10;

enum { SEQ_OK, SEQ_GAP, SEQ_LATE, SEQ_DUP, SEQ_STALE, SEQ_NONE };
static const char *const seq_names[] = {"", "GAP", "LATE", "DUP", "STALE", "NOSEQ"};

static void hex_line(char *out, size_t out_len, const uint8_t *b, size_t n) {
    static const char hx[] = "0123456789abcdef";
    size_t o = 0;
    for (size_t i = 0; i < n && o + 3 < out_len; i++) {
        out[o++] = hx[b[i] >> 4];
        out[o++] = hx[b[i] & 0xF];
        out[o++] = ' ';
    }
    out[o] = '\0';
}

/* ESB event ISR, for every packet received by the central. */
void zmk_split_esb_diag_rx(uint8_t pipe, int8_t rssi, const uint8_t *data, size_t len) {
    if (pipe >= NPIPE) {
        return;
    }
    struct pipe_rx *p = &prx[pipe];
    uint8_t mag = (uint8_t)(rssi < 0 ? -rssi : rssi);
    p->pkts++;
    p->rssi_n++;
    p->rssi_sum += mag;
    if (!p->rssi_min || mag < p->rssi_min) {
        p->rssi_min = mag;
    }
    if (mag > p->rssi_max) {
        p->rssi_max = mag;
    }
    p->rssi_last = mag;
    if (!has_magic(data, len)) {
        p->badstart++;
    }
}

/* ESB event ISR, right before a received packet is put into the pipe's RX ring. */
void zmk_split_esb_diag_rx_put(uint8_t pipe, struct ring_buf *rx_buf) {
    if (pipe < NPIPE && ring_buf_is_empty(rx_buf)) {
        pending_since[pipe] = k_uptime_get_32() | 1;
    }
}

/* ESB event ISR, when a received packet is dropped because the RX ring is full. */
void zmk_split_esb_diag_rx_noroom(uint8_t pipe, uint32_t len) {
    ARG_UNUSED(len);
    if (pipe < NPIPE) {
        perr[pipe].noroom++;
    }
}

void zmk_split_esb_diag_set_pipe(uint8_t pipe) { cur_pipe = pipe < NPIPE ? pipe : 0; }

void zmk_split_esb_diag_rx_prefix_err(struct ring_buf *rx_buf) {
    struct pipe_err *e = &perr[cur_pipe];
    uint32_t sz = ring_buf_size_get(rx_buf);
    e->prefix++;
    e->prefix_bytes += sz;
    if (dump_budget) {
        dump_budget--;
        uint8_t b[24];
        uint32_t n = ring_buf_peek(rx_buf, b, MIN(sz, sizeof(b)));
        char hex[3 * sizeof(b) + 1];
        hex_line(hex, sizeof(hex), b, n);
        LOG_WRN("PREFIX p=%u lost=%u b=%s", cur_pipe, sz, hex);
    }
}

void zmk_split_esb_diag_rx_size_err(size_t payload_to_read, size_t env_size) {
    perr[cur_pipe].size++;
    if (log_budget) {
        log_budget--;
        LOG_WRN("SIZE p=%u need=%u max=%u", cur_pipe, (unsigned)payload_to_read,
                (unsigned)env_size);
    }
}

void zmk_split_esb_diag_rx_crc_err(const uint8_t *env, size_t env_len, uint32_t crc,
                                   const uint8_t *pf) {
    struct pipe_err *e = &perr[cur_pipe];
    const char *cls;

    if (memcmp(pf, magic, sizeof(magic)) == 0) {
        /* the envelope was directly followed by another envelope */
        e->crc_il++;
        cls = "IL";
    } else if (pf[1] == 'Z' && pf[2] == 'm' && pf[3] == 'K') {
        /* B, and the packet with the meta and the next message never came */
        e->crc_bl++;
        cls = "BL";
    } else if (pf[0] == 'e' && pf[1] >= 4 && pf[1] <= 18) {
        /* A, and the packet with the rest never came */
        e->crc_al++;
        cls = "AL";
    } else if (pf[0] == (uint8_t)(crc & 0xFF)) {
        /* first CRC byte right, then the 3 meta bytes */
        e->crc_b++;
        cls = "B";
    } else if (legit_retry(pf[3])) {
        /* envelope cut 3 bytes short, then the CRC and meta of the same message */
        e->crc_a++;
        cls = "A";
    } else {
        e->crc_other++;
        cls = "O";
    }

    uint8_t src = env_len > ENV_SRC_OFS ? env[ENV_SRC_OFS] : 0xFF;
    uint8_t type = env_len > ENV_TYPE_OFS ? env[ENV_TYPE_OFS] : 0xFF;

    if (type == TYPE_KEY && env_len >= ENV_DATA_OFS + 2) {
        LOG_WRN("KLOST-FRAME s=%u p=%u st=%u cls=%s", src, env[ENV_DATA_OFS],
                env[ENV_DATA_OFS + 1], cls);
    }
    if (cls[0] == 'O' && dump_budget) {
        dump_budget--;
        char hex[3 * 20 + 1];
        hex_line(hex, sizeof(hex), env, MIN(env_len, 20));
        LOG_WRN("CRC_O p=%u pf=%02x%02x%02x%02x env=%s", cur_pipe, pf[0], pf[1], pf[2], pf[3],
                hex);
    } else if (log_budget) {
        log_budget--;
        LOG_INF("CRC p=%u s=%u t=%u cls=%s id=%u r=%u", cur_pipe, src, type, cls,
                sys_get_le16(&pf[1]), pf[3]);
    }
}

static void record_spin(uint8_t pipe, uint32_t dur, int end_err) {
    spin_hist[dur < 2 ? 0 : dur < 20 ? 1 : dur < 200 ? 2 : 3]++;
    spin_total_ms += dur;
    if (dur > spin_max) {
        spin_max = dur;
    }
    if (dur > SPIN_LOG_MS) {
        uint32_t pend = 0;
        for (size_t i = 0; c_rx_bufs && i < c_rx_count; i++) {
            if (i != pipe) {
                pend += ring_buf_size_get(&c_rx_bufs[i]);
            }
        }
        LOG_WRN("SPIN t=%u p=%u dur=%u pend=%u end=%d", k_uptime_get_32(), pipe, dur, pend,
                end_err);
    }
}

/* Called after every get_item() in the central's RX loop. An -EAGAIN there
 * makes the loop spin until more bytes arrive for that pipe. */
void zmk_split_esb_diag_item_result(uint8_t pipe, int err, struct ring_buf *rx_buf) {
    ARG_UNUSED(rx_buf);
    if (pipe >= NPIPE) {
        return;
    }
    if (err == -EAGAIN) {
        if (!spin_start[pipe]) {
            spin_start[pipe] = k_uptime_get_32() | 1;
        }
        return;
    }
    if (spin_start[pipe]) {
        uint32_t dur = ms_between(k_uptime_get_32(), spin_start[pipe]);
        spin_start[pipe] = 0;
        record_spin(pipe, dur, err);
    }
}

void zmk_split_esb_diag_pipe_done(uint8_t pipe, struct ring_buf *rx_buf) {
    if (pipe >= NPIPE) {
        return;
    }
    unsigned int key = irq_lock();
    if (ring_buf_is_empty(rx_buf)) {
        pending_since[pipe] = 0;
    }
    irq_unlock(key);
}

static void seen_set(struct seq_state *s, uint16_t v0, bool on) {
    uint16_t b = v0 % 256;
    if (on) {
        s->seen[b / 32] |= BIT(b % 32);
    } else {
        s->seen[b / 32] &= ~BIT(b % 32);
    }
}

static bool seen_get(struct seq_state *s, uint16_t v0) {
    uint16_t b = v0 % 256;
    return (s->seen[b / 32] & BIT(b % 32)) != 0;
}

static void seq_init(struct seq_state *s, uint16_t v0) {
    s->init = true;
    s->stale_run = 0;
    s->last0 = v0;
    memset(s->seen, 0, sizeof(s->seen));
    seen_set(s, v0, true);
}

static int seq_track(uint8_t src, struct seq_state *s, uint16_t seq, uint32_t *gap) {
    *gap = 0;
    if (seq == 0 || seq > ESB_DIAG_SEQ_MOD) {
        return SEQ_NONE;
    }
    uint16_t v0 = seq - 1;
    if (!s->init) {
        seq_init(s, v0);
        s->inorder++;
        return SEQ_OK;
    }
    uint32_t delta = ((uint32_t)v0 + ESB_DIAG_SEQ_MOD - s->last0) % ESB_DIAG_SEQ_MOD;
    if (delta == 0) {
        s->dup++;
        return SEQ_DUP;
    }
    if (delta < ESB_DIAG_SEQ_MOD / 2) {
        s->stale_run = 0;
        uint32_t steps = MIN(delta, 256U);
        for (uint32_t k = 1; k < steps; k++) {
            seen_set(s, (uint16_t)((s->last0 + k) % ESB_DIAG_SEQ_MOD), false);
        }
        seen_set(s, v0, true);
        s->last0 = v0;
        if (delta > 1) {
            *gap = delta - 1;
            s->gap_msgs += delta - 1;
            s->gap_events++;
            return SEQ_GAP;
        }
        s->inorder++;
        return SEQ_OK;
    }
    uint32_t back = ESB_DIAG_SEQ_MOD - delta;
    if (back < 256) {
        s->stale_run = 0;
        if (seen_get(s, v0)) {
            s->dup++;
            return SEQ_DUP;
        }
        seen_set(s, v0, true);
        s->late++;
        return SEQ_LATE;
    }
    s->stale++;
    if (++s->stale_run >= 3) {
        /* the peripheral restarted its numbering (reboot) */
        LOG_WRN("SEQRESET s=%u from=%u to=%u", src, s->last0 + 1, seq);
        s->resets++;
        seq_init(s, v0);
    }
    return SEQ_STALE;
}

static void seq_advance_unstamped(struct seq_state *s) {
    if (!s->init) {
        return;
    }
    s->last0 = (uint16_t)((s->last0 + 1) % ESB_DIAG_SEQ_MOD);
    seen_set(s, s->last0, true);
}

/* Returns true for a press of a key that is already down when nothing from
 * that half went missing since that key went down (the press adds nothing). */
static bool handle_key(uint8_t pipe, uint8_t src, uint16_t seq, int r, uint32_t gap,
                       uint8_t pos, uint8_t pressed) {
    uint32_t now = k_uptime_get_32();
    uint32_t since = pending_since[pipe];
    uint32_t w = since ? ms_between(now, since) : 0;
    bool redundant = false;
    uint8_t rssi = prx[pipe].rssi_last;
    struct seq_state *s = &sst[src % NSRC];

    if (pos < NKEY) {
        struct key_state *k = &kst[pos];
        if (pressed) {
            if (k->pressed) {
                const char *cls;
                if (seq != 0 && seq == k->press_seq) {
                    cls = "DUP"; /* the same press message arrived again */
                } else if (r == SEQ_DUP) {
                    cls = "DUPX"; /* an older copy of some press arrived again */
                } else if (r == SEQ_LATE || r == SEQ_STALE) {
                    cls = "LATE";
                } else if (k->press_was_late) {
                    cls = "AFTER_LATE";
                } else if (s->gap_events != k->press_gap_ev) {
                    cls = "LOST_REL"; /* messages went missing since the press */
                } else {
                    cls = "NOREL"; /* nothing missing: the half never sent the release */
                }
                /* Only when this press and the previous one were both in order and
                 * no message from this half has gone missing in between. */
                redundant = r == SEQ_OK && seq != 0 && k->press_seq != 0 && !k->press_was_late &&
                            s->gap_events == k->press_gap_ev && s->resets == k->press_resets;
                LOG_WRN("REPRESS t=%u s=%u p=%u cls=%s q=%u pq=%u dt=%u", now, src, pos, cls,
                        seq, k->press_seq, now - k->press_ms);
            } else if (r == SEQ_DUP || r == SEQ_STALE) {
                /* ZMK will now hold this key down until it is pressed again */
                LOG_WRN("PRESS_AFTER_REL t=%u s=%u p=%u q=%u %s", now, src, pos, seq,
                        seq_names[r]);
            }
            k->pressed = 1;
            k->press_seq = seq;
            k->press_ms = now;
            k->press_spin_ms = spin_total_ms;
            k->press_gap_ev = s->gap_events;
            k->press_resets = s->resets;
            k->press_was_late = (r == SEQ_LATE || r == SEQ_STALE);
        } else {
            if (!k->pressed) {
                LOG_WRN("ORPHAN_REL t=%u s=%u p=%u q=%u %s", now, src, pos, seq, seq_names[r]);
            } else {
                uint32_t held = now - k->press_ms;
                if (held > HOLD_MS) {
                    LOG_WRN("HOLD t=%u s=%u p=%u held=%u spin=%u w=%u", now, src, pos, held,
                            spin_total_ms - k->press_spin_ms, w);
                }
            }
            k->pressed = 0;
        }
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    /* d: how long after it happened the event arrived (-1: not stamped) */
    LOG_INF("K t=%u s=%u q=%u p=%u %c r=-%u w=%u c=%s g=%u d=%d", now, src, seq, pos,
            pressed ? 'D' : 'U', rssi, w, seq_names[r], gap, zmk_split_esb_order_rx_delay(src));
#else
    LOG_INF("K t=%u s=%u q=%u p=%u %c r=-%u w=%u c=%s g=%u", now, src, seq, pos,
            pressed ? 'D' : 'U', rssi, w, seq_names[r], gap);
#endif
    return redundant;
}

static bool hist_has(const struct seq_hist *h, uint16_t seq, uint32_t crc) {
    for (int i = 0; i < HIST_LEN; i++) {
        if (h->seq[i] == seq && h->crc[i] == crc) {
            return true;
        }
    }
    return false;
}

static void hist_add(struct seq_hist *h, uint16_t seq, uint32_t crc) {
    h->seq[h->next] = seq;
    h->crc[h->next] = crc;
    h->next = (h->next + 1) % HIST_LEN;
}

int zmk_split_esb_diag_on_rx_item(uint8_t pipe, const uint8_t *env) {
    const size_t avail = sizeof(struct esb_event_envelope);
    uint8_t src = env[ENV_SRC_OFS];
    uint8_t type = env[ENV_TYPE_OFS];
    struct seq_state *s = &sst[src % NSRC];
    struct src_cnt *c = &scnt[src % NSRC];
    uint32_t gap = 0;
    uint16_t seq;
    int r;

    if (zmk_split_esb_diag_is_page_type(type)) {
        const uint8_t *d = &env[ENV_DATA_OFS];
        seq = read_seq(env, avail);
        r = seq_track(src, s, seq, &gap);
        c->pages++;
        LOG_INF("PG s=%u g=%u q=%u v=%u,%u,%u,%u,%u", src, type - ESB_DIAG_TYPE_BASE, seq,
                sys_get_le16(&d[0]), sys_get_le16(&d[2]), sys_get_le16(&d[4]),
                sys_get_le16(&d[6]), sys_get_le16(&d[8]));
        return ESB_DIAG_RX_CONSUMED;
    }

    c->msgs++;
    if (type == TYPE_SENSOR) {
        /* no room for a stamp: assume it took the next number */
        c->sensor++;
        seq_advance_unstamped(s);
        return 0;
    }

    seq = read_seq(env, avail);
    r = seq_track(src, s, seq, &gap);

    if (seq != 0) {
        struct seq_hist *h = &shist[src % NSRC];
        uint32_t crc = crc32_ieee(env, MIN((size_t)sizeof(struct esb_msg_prefix) + env[ENV_SIZE_OFS],
                                           avail));
        if (r == SEQ_DUP && hist_has(h, seq, crc)) {
            /* The same message again (sent twice by the half): handle it once. */
            s->drop++;
            if (drop_budget) {
                drop_budget--;
                LOG_WRN("DROP t=%u s=%u q=%u ty=%u", k_uptime_get_32(), src, seq, type);
            }
            return ESB_DIAG_RX_CONSUMED;
        }
        hist_add(h, seq, crc);
    }

    int res = 0;
    if (r == SEQ_LATE || r == SEQ_DUP) {
        res |= ESB_DIAG_RX_OUT_OF_ORDER;
    }
    if (type == TYPE_KEY) {
        c->key++;
        if (handle_key(pipe, src, seq, r, gap, env[ENV_DATA_OFS], env[ENV_DATA_OFS + 1])) {
            res |= ESB_DIAG_RX_REPRESS_REDUNDANT;
        }
    } else if (type == TYPE_INPUT) {
        c->input++;
    } else if (type == TYPE_BATT) {
        c->batt++;
        LOG_INF("BATT s=%u q=%u lvl=%u %s", src, seq, env[ENV_DATA_OFS], seq_names[r]);
    } else if (type == TYPE_HB) {
        c->hb++;
    } else if (type == TYPE_KSTATE) {
        c->ks++;
        if (r != SEQ_OK && r != SEQ_GAP) {
            LOG_WRN("KSSEQ t=%u s=%u q=%u %s", k_uptime_get_32(), src, seq, seq_names[r]);
        }
    } else {
        c->other++;
    }
    return res;
}

void zmk_split_esb_diag_key_synced_release(uint8_t src, uint8_t pos) {
    uint32_t now = k_uptime_get_32();
    uint32_t held = 0;
    uint16_t pq = 0;

    scnt[src % NSRC].ks_rel++;
    if (pos < NKEY) {
        struct key_state *k = &kst[pos];
        if (k->pressed) {
            held = now - k->press_ms;
            pq = k->press_seq;
        }
        k->pressed = 0;
    }
    LOG_WRN("KSREL t=%u s=%u p=%u held=%u pq=%u", now, src, pos, held, pq);
}

void zmk_split_esb_diag_key_state_miss(uint8_t src, uint8_t pos) {
    scnt[src % NSRC].ks_miss++;
    LOG_WRN("KSMISS t=%u s=%u p=%u", k_uptime_get_32(), src, pos);
}

#if defined(ZMK_SPLIT_ESB_NOISE)
/* The scan is logged with every this many summaries. */
#define NOISE_SCAN_SUMMARIES 6
/* Scanned channels per SCAN line. */
#define NOISE_SCAN_PER_LINE 9

static struct zmk_split_esb_noise noise_snap;
static uint8_t noise_turn;

static int noise_dbm(int bin) { return -(ZMK_SPLIT_ESB_NOISE_HIST_MIN + bin); }

/* The level that pct percent of the n samples are at or below (dBm). */
static int noise_pct(const uint16_t *hist, uint32_t n, uint32_t pct) {
    uint32_t need = (n * pct + 99) / 100;
    uint32_t acc = 0;

    for (int b = ZMK_SPLIT_ESB_NOISE_HIST_BINS - 1; b > 0; b--) {
        acc += hist[b];
        if (acc >= need) {
            return noise_dbm(b);
        }
    }
    return noise_dbm(0);
}

/* Appends v in decimal, with sep before it if sep is not 0; returns the new
 * length (unchanged if it would not fit with its terminating 0). */
static size_t noise_put(char *buf, size_t len, size_t size, char sep, int v) {
    char tmp[12];
    size_t n = 0;
    unsigned int u = v < 0 ? (unsigned int)-v : (unsigned int)v;

    do {
        tmp[n++] = '0' + u % 10;
        u /= 10;
    } while (u > 0);
    if (v < 0) {
        tmp[n++] = '-';
    }
    if (sep) {
        tmp[n++] = sep;
    }
    if (len + n + 1 > size) {
        return len;
    }
    while (n > 0) {
        buf[len++] = tmp[--n];
    }
    buf[len] = '\0';
    return len;
}

static size_t noise_put_str(char *buf, size_t len, size_t size, const char *s) {
    size_t n = strlen(s);

    if (len + n + 1 > size) {
        return len;
    }
    memcpy(buf + len, s, n + 1);
    return len + n;
}

/* Field f of a scanned channel, as logged: v= a= top= g90= g80= g70= */
static int noise_scan_field(const struct zmk_split_esb_noise_scan *s, int f) {
    switch (f) {
    case 0:
        return s->visits;
    case 1:
        return s->visits ? -(int)((s->mean_sum + s->visits / 2) / s->visits) : 0;
    case 2:
        return s->loudest ? -(int)s->loudest : 0;
    case 3:
        return s->ge90;
    case 4:
        return s->ge80;
    default:
        return s->ge70;
    }
}

static void noise_log(void) {
    static const char *const names[] = {"v=", " a=", " top=", " g90=", " g80=", " g70="};
    static const uint8_t chs[2] = {CONFIG_ZMK_SPLIT_ESB_RF_CH,
                                   CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2};
    bool scan = ++noise_turn >= NOISE_SCAN_SUMMARIES;

    if (scan) {
        noise_turn = 0;
    }
    zmk_split_esb_noise_take(&noise_snap, scan);

    /* per channel: windows, windows with a bad / a good CRC, samples, the
     * levels 10/50/90/99 % of them are at or below, the loudest, and how
     * many were -90, -80, -70 dBm or louder */
    for (int i = 0; i < 2; i++) {
        const struct zmk_split_esb_noise_listen *l = &noise_snap.listen[i];
        uint32_t n = 0, ge90 = 0, ge80 = 0, ge70 = 0;
        int top = 0;

        for (int b = 0; b < ZMK_SPLIT_ESB_NOISE_HIST_BINS; b++) {
            uint32_t c = l->hist[b];

            if (c == 0) {
                continue;
            }
            if (n == 0) {
                top = noise_dbm(b);
            }
            n += c;
            ge90 += noise_dbm(b) >= -90 ? c : 0;
            ge80 += noise_dbm(b) >= -80 ? c : 0;
            ge70 += noise_dbm(b) >= -70 ? c : 0;
        }
        LOG_INF("NOISE ch=%u w=%u ce=%u ok=%u n=%u p10=%d p50=%d p90=%d p99=%d top=%d "
                "ge90=%u ge80=%u ge70=%u",
                chs[i], l->windows, l->crc_err, l->crc_ok, n,
                n ? noise_pct(l->hist, n, 10) : 0, n ? noise_pct(l->hist, n, 50) : 0,
                n ? noise_pct(l->hist, n, 90) : 0, n ? noise_pct(l->hist, n, 99) : 0, top, ge90,
                ge80, ge70);
    }
    if (!scan) {
        return;
    }

    /* per scanned channel: visits, the mean level, the loudest sample, and
     * the visits whose loudest sample was -90, -80, -70 dBm or louder */
    LOG_INF("SCANC visits=%u missed=%u every=%u samples=%u", noise_snap.scan_visits,
            noise_snap.scan_missed, CONFIG_ZMK_SPLIT_ESB_CENTRAL_NOISE_SCAN_EVERY,
            ZMK_SPLIT_ESB_NOISE_SCAN_SAMPLES);
    for (int c0 = 0; c0 < ZMK_SPLIT_ESB_NOISE_SCAN_CHS; c0 += NOISE_SCAN_PER_LINE) {
        int cn = MIN(NOISE_SCAN_PER_LINE, ZMK_SPLIT_ESB_NOISE_SCAN_CHS - c0);
        char line[240];
        size_t len = 0;

        line[0] = '\0';
        for (int f = 0; f < (int)ARRAY_SIZE(names); f++) {
            len = noise_put_str(line, len, sizeof(line), names[f]);
            for (int c = 0; c < cn; c++) {
                len = noise_put(line, len, sizeof(line), c ? ',' : 0,
                                noise_scan_field(&noise_snap.scan[c0 + c], f));
            }
        }
        LOG_INF("SCAN c=%d-%d %s", c0, c0 + cn - 1, line);
    }
}
#endif /* defined(ZMK_SPLIT_ESB_NOISE) */

static void summary_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(summary_work, summary_work_cb);

static void summary_work_cb(struct k_work *work) {
    uint32_t now = k_uptime_get_32();

    for (uint8_t src = 1; src <= 2; src++) {
        uint8_t pipe = src % NPIPE;
        struct pipe_rx r;
        unsigned int key = irq_lock();
        r = prx[pipe];
        prx[pipe].rssi_n = 0;
        prx[pipe].rssi_sum = 0;
        prx[pipe].rssi_min = 0;
        prx[pipe].rssi_max = 0;
        irq_unlock(key);

        struct pipe_err *e = &perr[pipe];
        struct seq_state *s = &sst[src];
        struct src_cnt *c = &scnt[src];
        unsigned int avg = r.rssi_n ? (unsigned int)(r.rssi_sum / r.rssi_n) : 0;

        LOG_INF("SUM t=%u s=%u pk=%u bad=%u rssi=-%u/-%u/-%u n=%u", now, src, r.pkts,
                r.badstart, r.rssi_min, avg, r.rssi_max, r.rssi_n);
        LOG_INF("CNT s=%u msg=%u k=%u i=%u se=%u b=%u o=%u pg=%u ks=%u ksrel=%u ksmiss=%u hb=%u",
                src, c->msgs, c->key, c->input, c->sensor, c->batt, c->other, c->pages, c->ks,
                c->ks_rel, c->ks_miss, c->hb);
        LOG_INF("SEQ s=%u ok=%u gap=%u/%u late=%u dup=%u stale=%u rs=%u drop=%u", src,
                s->inorder, s->gap_msgs, s->gap_events, s->late, s->dup, s->stale, s->resets,
                s->drop);
        LOG_INF("ERR s=%u A=%u B=%u AL=%u BL=%u IL=%u O=%u", src, e->crc_a, e->crc_b,
                e->crc_al, e->crc_bl, e->crc_il, e->crc_other);
        LOG_INF("ERR2 s=%u pre=%u/%u sz=%u nr=%u", src, e->prefix, e->prefix_bytes, e->size,
                e->noroom);
    }
    LOG_INF("SUMC t=%u spin=%u/%u/%u/%u max=%u tot=%u hop=%u/%u", now, spin_hist[0],
            spin_hist[1], spin_hist[2], spin_hist[3], spin_max, spin_total_ms,
            (uint32_t)atomic_get(&ctrs[DIAG_HOP_OK]),
            (uint32_t)atomic_get(&ctrs[DIAG_HOP_EBUSY]));
#if defined(ZMK_SPLIT_ESB_RX_CH_SWITCH)
    {
        /* taking turns on two channels: moves, looks again later, moves while
         * still busy, driver errors, packets per channel (a, b) and pipe 0,1,2 */
        struct zmk_split_esb_rx_ch_stats st;

        zmk_split_esb_rx_ch_stats_get(&st);
        LOG_INF("CHSW ch=%u/%u sw=%u wait=%u force=%u err=%u a=%u,%u,%u b=%u,%u,%u",
                CONFIG_ZMK_SPLIT_ESB_RF_CH, CONFIG_ZMK_SPLIT_ESB_CENTRAL_RF_CH_2, st.switches,
                st.waits, st.forced, st.errors, st.rx[0][0], st.rx[0][1], st.rx[0][2],
                st.rx[1][0], st.rx[1][1], st.rx[1][2]);
    }
#endif
#if defined(ZMK_SPLIT_ESB_NOISE)
    noise_log();
#endif
    LOG_INF("LAY env=%u ev=%u data=%u extra=%u br=%u ks=%u ord=%u",
            (unsigned int)sizeof(struct esb_event_envelope), (unsigned int)sizeof(zpe_t),
            (unsigned int)sizeof(((zpe_t *)0)->data), (unsigned int)ESB_MSG_EXTRA_SIZE,
            IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_BITRATE_1MBPS) ? 1 : 2,
            IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_KEY_STATE_SYNC) ? 1 : 0,
            IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER) ? 1 : 0);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)
    zmk_split_esb_order_log_summary();
#endif
    log_budget = 20;
    dump_budget = 5;
    drop_budget = 10;
    k_work_schedule(&summary_work, K_MSEC(CONFIG_ZMK_SPLIT_ESB_DIAG_SUMMARY_INTERVAL_MS));
}

void zmk_split_esb_diag_central_init(struct ring_buf *rx_bufs, size_t count) {
    c_rx_bufs = rx_bufs;
    c_rx_count = count;
    k_work_schedule(&summary_work, K_MSEC(CONFIG_ZMK_SPLIT_ESB_DIAG_SUMMARY_INTERVAL_MS));
}

#else /* peripheral: the RX side hooks are not used */

void zmk_split_esb_diag_rx(uint8_t pipe, int8_t rssi, const uint8_t *data, size_t len) {}
void zmk_split_esb_diag_rx_put(uint8_t pipe, struct ring_buf *rx_buf) {}
void zmk_split_esb_diag_rx_noroom(uint8_t pipe, uint32_t len) {}
void zmk_split_esb_diag_set_pipe(uint8_t pipe) {}
void zmk_split_esb_diag_rx_prefix_err(struct ring_buf *rx_buf) {}
void zmk_split_esb_diag_rx_size_err(size_t payload_to_read, size_t env_size) {}
void zmk_split_esb_diag_rx_crc_err(const uint8_t *env, size_t env_len, uint32_t crc,
                                   const uint8_t *postfix) {}
void zmk_split_esb_diag_item_result(uint8_t pipe, int err, struct ring_buf *rx_buf) {}
void zmk_split_esb_diag_pipe_done(uint8_t pipe, struct ring_buf *rx_buf) {}
int zmk_split_esb_diag_on_rx_item(uint8_t pipe, const uint8_t *env) { return 0; }
void zmk_split_esb_diag_central_init(struct ring_buf *rx_bufs, size_t count) {}

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) */
