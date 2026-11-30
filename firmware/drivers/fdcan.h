/**
 * @file fdcan.h
 * @brief FDCAN1: 1 Mbit/s nominal, 5 Mbit/s data phase, RX FIFO0 interrupt.
 *
 * All standard-ID frames are accepted into RX FIFO0 (the CANopen stack
 * filters in software). The RX interrupt only copies frames into a callback
 * (an RTOS queue in the application), keeping it under ~2 us.
 */
#ifndef FDCAN_H
#define FDCAN_H

#include <stdbool.h>
#include <stdint.h>
#include "co_core.h"

typedef void (*fdcan_rx_cb)(const co_frame_t *f);

/** @param brs  Send with CAN-FD + bit-rate switching (else classic CAN). */
void fdcan_init(fdcan_rx_cb cb, bool brs);

/** Queue a frame for transmission. Returns false if the TX FIFO is full. */
bool fdcan_send(const co_frame_t *f);

/** Bus-off / error-passive state. */
bool fdcan_bus_off(void);

/** Recover from bus-off (restart the controller). */
void fdcan_recover(void);

#endif /* FDCAN_H */
