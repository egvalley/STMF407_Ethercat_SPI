/**
 * @file    motor_cmd.h
 * @brief   Command and feedback buffers between EtherCAT and the motor board.
 *
 * Data flow (see README):
 *
 *   SM2 event  -> cb_set_outputs()  -> motor_cmd_latch()      command buffer
 *   app hook   -> motor_cmd_dispatch(): validity check -> CAN command frames
 *   CAN RX IRQ -> motor_protocol decode -> feedback buffer
 *   SM3 write  <- cb_get_inputs()   <- motor_fb_snapshot() + status word
 *
 * Contexts: latch/dispatch run in the EtherCAT interrupts (EXTI0/EXTI3,
 * same priority, never nested); the feedback buffer is written by the
 * CAN RX interrupt (higher priority); supervise runs in the main loop.
 */
#ifndef MOTOR_CMD_H
#define MOTOR_CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "motor_types.h"

typedef struct
{
   uint32_t commands_sent;
   uint32_t commands_rejected;
   uint32_t feedback_timeouts;
} motor_cmd_stats_t;

/* Start the CAN link. false if CAN1 could not be started. */
bool motor_cmd_init(CAN_HandleTypeDef * hcan, uint8_t node_id);

/* CAN node of the motor board (0x8000:06). */
void motor_cmd_set_node(uint8_t node_id);

/* SM2 path: store the setpoint unpacked from the RxPDO. */
void motor_cmd_latch(const motor_setpoint_t * sp);

/* Command validity check and CAN transmission, once per EtherCAT cycle.
 * outputs_active: slave is in OP (SOES APPSTATE_OUTPUT). */
void motor_cmd_dispatch(const motor_limits_t * limits, bool outputs_active);

/* Outputs stopped (leaving OP, watchdog, sync error): send a disable. */
void motor_cmd_safe_stop(void);

/* Copy of the latest feedback, consistent even against the CAN IRQ. */
void motor_fb_snapshot(motor_feedback_t * out);

/* StatusWord for 0x6000:01 */
uint16_t motor_status_word(void);

/* Main loop, every 1 ms: feedback freshness and link state. */
void motor_supervise(uint32_t now_ms, uint32_t fb_timeout_ms);

void motor_cmd_get_stats(motor_cmd_stats_t * out);

#endif /* MOTOR_CMD_H */
