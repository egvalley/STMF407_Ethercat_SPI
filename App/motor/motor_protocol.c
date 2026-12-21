/**
 * @file    motor_protocol.c
 * @brief   Placeholder frame layout, see motor_protocol.h.
 */
#include "motor_protocol.h"

#include <string.h>

#define ID_CMD_SETPOINT(node)   (0x200U + (uint32_t)(node))
#define ID_CMD_CONTROL(node)    (0x300U + (uint32_t)(node))
#define ID_FB_MOTION(node)      (0x180U + (uint32_t)(node))
#define ID_FB_STATUS(node)      (0x280U + (uint32_t)(node))

#define INFO_STATE_SHIFT        24U
#define INFO_ERROR_MASK         0x00FFFFFFUL

static void put_f32(uint8_t * dst, float v)
{
   memcpy(dst, &v, sizeof(v));   /* Cortex-M4 is little endian */
}

static float get_f32(const uint8_t * src)
{
   float v;
   memcpy(&v, src, sizeof(v));
   return v;
}

static void put_u16(uint8_t * dst, uint16_t v)
{
   dst[0] = (uint8_t)v;
   dst[1] = (uint8_t)(v >> 8);
}

static uint32_t get_u32(const uint8_t * src)
{
   return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
          ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

uint32_t motor_proto_encode_cmd(uint8_t node, const motor_setpoint_t * sp,
                                uint8_t seq,
                                motor_can_frame_t out[MOTOR_PROTO_CMD_FRAMES])
{
   memset(out, 0, MOTOR_PROTO_CMD_FRAMES * sizeof(out[0]));

   out[0].id = ID_CMD_SETPOINT(node);
   out[0].dlc = 8U;
   put_f32(&out[0].data[0], sp->position);
   put_f32(&out[0].data[4], sp->velocity);

   out[1].id = ID_CMD_CONTROL(node);
   out[1].dlc = 8U;
   put_f32(&out[1].data[0], sp->torque);
   put_u16(&out[1].data[4], sp->control_word);
   out[1].data[6] = seq;

   return MOTOR_PROTO_CMD_FRAMES;
}

bool motor_proto_decode_fb(uint8_t node, const motor_can_frame_t * frame,
                           motor_fb_update_t * update)
{
   if (frame->dlc != 8U)
   {
      return false;
   }

   if (frame->id == ID_FB_MOTION(node))
   {
      update->fields = MOTOR_FB_HAS_MOTION;
      update->position = get_f32(&frame->data[0]);
      update->velocity = get_f32(&frame->data[4]);
      return true;
   }

   if (frame->id == ID_FB_STATUS(node))
   {
      uint32_t info = get_u32(&frame->data[0]);

      update->fields = MOTOR_FB_HAS_STATUS;
      update->state = (uint8_t)(info >> INFO_STATE_SHIFT);
      update->error = info & INFO_ERROR_MASK;
      update->torque = get_f32(&frame->data[4]);
      return true;
   }

   return false;
}
