/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * ESB split, central: pass the events of all peripherals on in the order they
 * happened (CONFIG_ZMK_SPLIT_ESB_ORDER). See order.c.
 */

#pragma once

#include <zephyr/kernel.h>
#include <zmk/split/transport/types.h>

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER)

/* Passes one event on to ZMK (central.c). */
typedef void (*zmk_split_esb_order_deliver_t)(uint8_t source,
                                              const struct zmk_split_transport_peripheral_event *ev,
                                              int diag_rx);

void zmk_split_esb_order_init(zmk_split_esb_order_deliver_t deliver);

/* For every whole message taken from an RX ring, before anything else looks
 * at it: learns from its time trailer. Returns when the message was stamped,
 * on the central clock (now if it has no time trailer). */
uint32_t zmk_split_esb_order_on_rx(uint8_t source, const uint8_t *env, size_t avail);

/* Queues an event stamped at t (from zmk_split_esb_order_on_rx()) until its
 * turn comes. */
void zmk_split_esb_order_push(uint8_t source, uint32_t t,
                              const struct zmk_split_transport_peripheral_event *ev, int diag_rx);

/* Passes on every queued event whose turn has come, and looks again later
 * for the rest. */
void zmk_split_esb_order_run(void);

/* How many ms after it was stamped the newest message from source arrived,
 * or -1 if it had no time trailer. */
int32_t zmk_split_esb_order_rx_delay(uint8_t source);

/* Logs the counters since the last call, then clears them. */
void zmk_split_esb_order_log_summary(void);

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_ORDER) */
