/**
 * @file    motor_can.h
 * @brief   CAN1 (bxCAN, classic CAN) transport to the motor board.
 *
 * Knows nothing about the frame contents: received frames are handed to a
 * callback, frames to send come in ready-made (motor_protocol.c).
 */
#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "motor_types.h"

/* Called from the CAN1 RX0 interrupt for every received data frame. */
typedef void (*motor_can_rx_cb_t)(const motor_can_frame_t * frame);

typedef struct
{
   uint32_t tx_frames;    /* frames queued for transmission              */
   uint32_t tx_dropped;   /* new frames refused: no free mailbox         */
   uint32_t tx_aborted;   /* queued (stale) frames aborted to make room  */
   uint32_t rx_frames;
   uint32_t errors;       /* error callbacks (warning/passive/bus-off) */
} motor_can_stats_t;

/* Accept-all filter into FIFO0, start CAN1, enable RX and error IRQs. */
bool motor_can_init(CAN_HandleTypeDef * hcan, motor_can_rx_cb_t rx_cb);

/* Queue frames; callable from the main loop and the EtherCAT interrupts. */
bool motor_can_send(const motor_can_frame_t * frames, uint32_t count);

/* true while the controller is error passive or bus-off */
bool motor_can_bus_error(void);

void motor_can_get_stats(motor_can_stats_t * out);

#endif /* MOTOR_CAN_H */
