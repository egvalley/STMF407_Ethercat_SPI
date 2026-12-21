/**
 * @file    motor_can.c
 * @brief   CAN1 transport, see motor_can.h.
 *
 * CAN1 runs at 1 Mbit/s (MX_CAN1_Init), automatic retransmission and
 * automatic bus-off recovery on, TX mailboxes served in request order.
 */
#include "motor_can.h"

#include <string.h>

#include "app_config.h"
#include "bsp.h"

static CAN_HandleTypeDef * s_hcan;
static motor_can_rx_cb_t s_rx_cb;
static motor_can_stats_t s_stats;

bool motor_can_init(CAN_HandleTypeDef * hcan, motor_can_rx_cb_t rx_cb)
{
   CAN_FilterTypeDef filter;

   s_hcan = hcan;
   s_rx_cb = rx_cb;

   /* Accept every frame into FIFO0; motor_protocol.c picks its own IDs.
    * TODO: narrow down to the feedback IDs once the protocol is fixed. */
   memset(&filter, 0, sizeof(filter));
   filter.FilterBank = 0U;
   filter.FilterMode = CAN_FILTERMODE_IDMASK;
   filter.FilterScale = CAN_FILTERSCALE_32BIT;
   filter.FilterFIFOAssignment = CAN_RX_FIFO0;
   filter.FilterActivation = ENABLE;
   filter.SlaveStartFilterBank = 14U;
   if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
   {
      return false;
   }

   if (HAL_CAN_Start(hcan) != HAL_OK)
   {
      return false;
   }

   /* State changes only: a per-frame error interrupt (LEC) would fire on
    * every retransmission while the motor board is absent. */
   if (HAL_CAN_ActivateNotification(hcan,
                                    CAN_IT_RX_FIFO0_MSG_PENDING |
                                    CAN_IT_RX_FIFO0_OVERRUN |
                                    CAN_IT_ERROR_WARNING |
                                    CAN_IT_ERROR_PASSIVE |
                                    CAN_IT_BUSOFF |
                                    CAN_IT_ERROR) != HAL_OK)
   {
      return false;
   }

   return true;
}

bool motor_can_send(const motor_can_frame_t * frames, uint32_t count)
{
   bool ok = true;
   uint32_t key;

   if (s_hcan == NULL)
   {
      return false;
   }

   /* The main loop (safe stop) and the EtherCAT interrupts both send:
    * keep the mailbox selection and fill atomic between them. */
   key = bsp_irq_lock(APP_IRQ_PRIO_ESC);

   uint32_t free_mailboxes = HAL_CAN_GetTxMailboxesFreeLevel(s_hcan);
   if (free_mailboxes < count)
   {
      /* Frames still queued from an earlier cycle are stale (board absent
       * or bus overloaded). Drop them so the newest command goes first.
       * A frame already on the wire finishes first, so the mailboxes may
       * not all be free immediately: what does not fit counts as dropped. */
      (void)HAL_CAN_AbortTxRequest(s_hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
      s_stats.tx_aborted += 3U - free_mailboxes;
   }

   for (uint32_t i = 0U; i < count; i++)
   {
      CAN_TxHeaderTypeDef header;
      uint32_t mailbox;

      header.StdId = frames[i].id;
      header.ExtId = 0U;
      header.IDE = CAN_ID_STD;
      header.RTR = CAN_RTR_DATA;
      header.DLC = frames[i].dlc;
      header.TransmitGlobalTime = DISABLE;

      if (HAL_CAN_AddTxMessage(s_hcan, &header, (uint8_t *)frames[i].data, &mailbox) == HAL_OK)
      {
         s_stats.tx_frames++;
      }
      else
      {
         s_stats.tx_dropped++;
         ok = false;
      }
   }

   bsp_irq_unlock(key);
   return ok;
}

bool motor_can_bus_error(void)
{
   if (s_hcan == NULL)
   {
      return true;
   }
   return (s_hcan->Instance->ESR & (CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0U;
}

void motor_can_get_stats(motor_can_stats_t * out)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_CAN_RX);
   *out = s_stats;
   bsp_irq_unlock(key);
}

/* ---- HAL callbacks (weak in stm32f4xx_hal_can.c) ----------------------- */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef * hcan)
{
   CAN_RxHeaderTypeDef header;
   motor_can_frame_t frame;

   while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
   {
      if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, frame.data) != HAL_OK)
      {
         break;
      }
      s_stats.rx_frames++;

      if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA))
      {
         continue;
      }
      frame.id = header.StdId;
      frame.dlc = (uint8_t)header.DLC;

      if (s_rx_cb != NULL)
      {
         s_rx_cb(&frame);
      }
   }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef * hcan)
{
   s_stats.errors++;
   (void)HAL_CAN_ResetError(hcan);
}
