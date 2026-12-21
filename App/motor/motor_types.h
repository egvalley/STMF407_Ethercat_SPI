/**
 * @file    motor_types.h
 * @brief   Data types shared by the motor command, protocol and CAN layers.
 *
 * Units follow the existing motor firmware (output side of the gearbox):
 * position rad, velocity rad/s, torque mNm.
 */
#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* ControlWord (EtherCAT 0x7000:01), passed through to the motor board */
#define MOTOR_CW_ENABLE          0x0001U  /* 1 = follow the setpoints, 0 = disable     */
#define MOTOR_CW_FAULT_RESET     0x0002U  /* edge 0 -> 1: clear faults on the board    */

/* StatusWord (EtherCAT 0x6000:01), produced by this bridge */
#define MOTOR_SW_OP              0x0001U  /* slave in OP, commands are forwarded       */
#define MOTOR_SW_CMD_VALID       0x0002U  /* last command passed the validity check    */
#define MOTOR_SW_ENABLED         0x0004U  /* enable bit is being sent to the board     */
#define MOTOR_SW_LIMITED         0x0008U  /* last setpoint was clamped (0x8000 limits) */
#define MOTOR_SW_CMD_REJECTED    0x0010U  /* last command not finite: holding instead  */
#define MOTOR_SW_FB_VALID        0x0020U  /* feedback younger than 0x8000:05           */
#define MOTOR_SW_MOTOR_FAULT     0x0040U  /* board reports error bits (0x6000:04 != 0) */
#define MOTOR_SW_CAN_ERROR       0x0080U  /* CAN error passive / bus-off / TX dropped  */

/* One command for the motor board */
typedef struct
{
   uint16_t control_word;
   float    position;
   float    velocity;
   float    torque;
} motor_setpoint_t;

/* Limits for the validity check */
typedef struct
{
   float pos_min;   /* position limit disabled if pos_min >= pos_max */
   float pos_max;
   float vel_max;
   float trq_max;
} motor_limits_t;

/* Latest feedback from the motor board */
typedef struct
{
   uint32_t rx_tick_ms;   /* HAL tick of the last complete feedback set */
   uint32_t error;        /* error bits 0..23                           */
   float    position;
   float    velocity;
   float    torque;
   uint8_t  state;        /* motor state machine code                   */
   uint8_t  counter;      /* +1 per complete feedback set               */
   bool     valid;        /* at least one complete set received         */
} motor_feedback_t;

/* Partial feedback decoded from one CAN frame */
#define MOTOR_FB_HAS_MOTION      0x01U    /* position, velocity    */
#define MOTOR_FB_HAS_STATUS      0x02U    /* state, error, torque  */

typedef struct
{
   uint8_t  fields;
   uint8_t  state;
   uint32_t error;
   float    position;
   float    velocity;
   float    torque;
} motor_fb_update_t;

/* Classic CAN frame, standard identifier */
typedef struct
{
   uint32_t id;
   uint8_t  dlc;
   uint8_t  data[8];
} motor_can_frame_t;

#endif /* MOTOR_TYPES_H */
