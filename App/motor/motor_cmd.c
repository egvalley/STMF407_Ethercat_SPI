/**
 * @file    motor_cmd.c
 * @brief   Command / feedback buffers and the command validity check.
 */
#include "motor_cmd.h"

#include <math.h>
#include <string.h>

#include "app_config.h"
#include "bsp.h"
#include "motor_can.h"
#include "motor_protocol.h"

/* Command buffer. Written by motor_cmd_latch() and read by
 * motor_cmd_dispatch(), both in the EtherCAT interrupts (one priority
 * level, never nested). motor_cmd_safe_stop() can also run in the main
 * loop and masks that level while it touches the buffer. */
static motor_setpoint_t s_cmd;
static motor_setpoint_t s_last_valid;
static bool s_have_last_valid;
static uint8_t s_seq;
static volatile uint8_t s_node;

/* Feedback buffer. Written only by the CAN RX interrupt. */
static motor_feedback_t s_fb;

/* StatusWord bits, split by writer so no read-modify-write is shared */
static volatile uint16_t s_cmd_status;    /* EtherCAT interrupts */
static volatile uint16_t s_link_status;   /* main loop           */

static motor_cmd_stats_t s_stats;
static bool s_fb_was_fresh;
static uint32_t s_can_dropped_seen;

static void on_can_frame(const motor_can_frame_t * frame);

bool motor_cmd_init(CAN_HandleTypeDef * hcan, uint8_t node_id)
{
   s_node = node_id;
   return motor_can_init(hcan, on_can_frame);
}

void motor_cmd_set_node(uint8_t node_id)
{
   s_node = node_id;
}

void motor_cmd_latch(const motor_setpoint_t * sp)
{
   s_cmd = *sp;
}

/* Clamp *v into [lo, hi]; true if it had to be changed. */
static bool clamp(float * v, float lo, float hi)
{
   if (*v < lo)
   {
      *v = lo;
      return true;
   }
   if (*v > hi)
   {
      *v = hi;
      return true;
   }
   return false;
}

static void send_command(const motor_setpoint_t * sp)
{
   motor_can_frame_t frames[MOTOR_PROTO_CMD_FRAMES];
   uint32_t n = motor_proto_encode_cmd(s_node, sp, s_seq++, frames);

   if (motor_can_send(frames, n))
   {
      s_stats.commands_sent++;
   }
}

void motor_cmd_dispatch(const motor_limits_t * limits, bool outputs_active)
{
   motor_setpoint_t sp;
   uint16_t status;

   if (!outputs_active)
   {
      /* Not in OP: nothing is forwarded. Leaving OP already sent a
       * disable through motor_cmd_safe_stop(). */
      s_cmd_status = 0U;
      return;
   }

   sp = s_cmd;
   status = MOTOR_SW_OP;

   if (isfinite(sp.position) && isfinite(sp.velocity) && isfinite(sp.torque))
   {
      bool limited = false;

      if (limits->pos_min < limits->pos_max)
      {
         limited |= clamp(&sp.position, limits->pos_min, limits->pos_max);
      }
      /* VelocityMax / TorqueMax are always applied; 0 means no motion. */
      limited |= clamp(&sp.velocity, -limits->vel_max, limits->vel_max);
      limited |= clamp(&sp.torque, -limits->trq_max, limits->trq_max);

      if (limited)
      {
         status |= MOTOR_SW_LIMITED;
      }
      status |= MOTOR_SW_CMD_VALID;
      s_last_valid = sp;
      s_have_last_valid = true;
   }
   else
   {
      /* NaN/Inf from the master: hold the last good command, or disable
       * if there has not been one yet. */
      s_stats.commands_rejected++;
      status |= MOTOR_SW_CMD_REJECTED;
      if (s_have_last_valid)
      {
         sp = s_last_valid;
      }
      else
      {
         memset(&sp, 0, sizeof(sp));
      }
   }

   if ((sp.control_word & MOTOR_CW_ENABLE) != 0U)
   {
      status |= MOTOR_SW_ENABLED;
   }

   send_command(&sp);
   s_cmd_status = status;
}

void motor_cmd_safe_stop(void)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
   motor_setpoint_t sp;

   memset(&sp, 0, sizeof(sp));
   /* Enable bit cleared; keep the last target position so a board that
    * reacts to the setpoint before the enable bit does not move. */
   if (s_have_last_valid)
   {
      sp.position = s_last_valid.position;
   }

   s_cmd = sp;
   s_have_last_valid = false;
   s_cmd_status = 0U;
   send_command(&sp);

   bsp_irq_unlock(key);
}

/* CAN RX interrupt */
static void on_can_frame(const motor_can_frame_t * frame)
{
   motor_fb_update_t update;

   if (!motor_proto_decode_fb(s_node, frame, &update))
   {
      return;
   }

   if ((update.fields & MOTOR_FB_HAS_MOTION) != 0U)
   {
      s_fb.position = update.position;
      s_fb.velocity = update.velocity;
   }
   if ((update.fields & MOTOR_FB_HAS_STATUS) != 0U)
   {
      s_fb.state = update.state;
      s_fb.error = update.error;
      s_fb.torque = update.torque;
      /* The status frame closes one feedback set */
      s_fb.counter++;
      s_fb.rx_tick_ms = HAL_GetTick();
      s_fb.valid = true;
   }
}

void motor_fb_snapshot(motor_feedback_t * out)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_CAN_RX);
   *out = s_fb;
   bsp_irq_unlock(key);
}

uint16_t motor_status_word(void)
{
   return (uint16_t)(s_cmd_status | s_link_status);
}

void motor_supervise(uint32_t now_ms, uint32_t fb_timeout_ms)
{
   motor_feedback_t fb;
   motor_can_stats_t can;
   uint16_t status = 0U;
   bool fresh;

   motor_fb_snapshot(&fb);
   motor_can_get_stats(&can);

   fresh = fb.valid && ((now_ms - fb.rx_tick_ms) <= fb_timeout_ms);
   if (fresh)
   {
      status |= MOTOR_SW_FB_VALID;
   }
   else if (s_fb_was_fresh)
   {
      s_stats.feedback_timeouts++;
   }
   s_fb_was_fresh = fresh;

   if (fb.valid && (fb.error != 0U))
   {
      status |= MOTOR_SW_MOTOR_FAULT;
   }
   if (motor_can_bus_error() || (can.tx_dropped != s_can_dropped_seen))
   {
      status |= MOTOR_SW_CAN_ERROR;
   }
   s_can_dropped_seen = can.tx_dropped;

   s_link_status = status;
}

void motor_cmd_get_stats(motor_cmd_stats_t * out)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
   *out = s_stats;
   bsp_irq_unlock(key);
}
