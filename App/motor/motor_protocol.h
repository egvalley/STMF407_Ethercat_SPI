/**
 * @file    motor_protocol.h
 * @brief   Frame layout between this board and the motor board.
 *
 * PLACEHOLDER. The motor board firmware defines the real format; this one
 * only exists so the data path can be built and tested end to end. All
 * knowledge of IDs and byte layout is confined to motor_protocol.c.
 *
 * Classic CAN, 11-bit IDs, little endian, IEEE-754 float:
 *
 *   ID 0x200+node  command, setpoint   [0..3] position  [4..7] velocity
 *   ID 0x300+node  command, control    [0..3] torque    [4..5] control word
 *                                      [6] sequence     [7] 0
 *   ID 0x180+node  feedback, motion    [0..3] position  [4..7] velocity
 *   ID 0x280+node  feedback, status    [0..3] info word [4..7] torque
 *                  info word: bits 31..24 state, bits 23..0 error
 *
 * The control frame is sent after the setpoint frame and is meant as the
 * "apply" trigger; the sequence number lets the board pair the two.
 */
#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "motor_types.h"

#define MOTOR_PROTO_CMD_FRAMES   2U

/* Encode one command; returns the number of frames written to out[]. */
uint32_t motor_proto_encode_cmd(uint8_t node, const motor_setpoint_t * sp,
                                uint8_t seq,
                                motor_can_frame_t out[MOTOR_PROTO_CMD_FRAMES]);

/* Decode one received frame. Returns false if it is not feedback from
 * 'node' (other traffic on the bus is ignored). */
bool motor_proto_decode_fb(uint8_t node, const motor_can_frame_t * frame,
                           motor_fb_update_t * update);

#endif /* MOTOR_PROTOCOL_H */
