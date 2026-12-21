/**
 * @file    ecat_app.c
 * @brief   SOES integration for the LAN9252 motor bridge.
 *
 * Execution model (use_interrupt = 1, pattern of the SOES XMC4 port):
 *
 *  EXTI0, LAN9252 IRQ (prio 2) - SM2 event, i.e. new outputs:
 *    SM-synchronous: read RxPDO -> check + send command -> write TxPDO
 *    DC mode:        read RxPDO only (sync counter +1)
 *  EXTI3, SYNC0 (prio 2) - DC mode only:
 *    check + send command -> write TxPDO (sync counter -1)
 *  Main loop, every 1 ms:
 *    ecat_slv_poll(): AL control, SM changes, mailbox (SDO), plus the
 *    SAFEOP input refresh and housekeeping below.
 *
 *  The AL event mask only lets SM2 (SM3 without outputs) and the process
 *  data watchdog reach the IRQ pin; everything else is polled.
 */
#include "ecat_app.h"

#include <math.h>
#include <string.h>

#include "ecat_slv.h"
#include "esc.h"
#include "esc_coe.h"
#include "esc_hw.h"
#include "utypes.h"

#include "app_config.h"
#include "bsp.h"
#include "main.h"
#include "motor_can.h"
#include "motor_cmd.h"

#define DL_STATUS_PDI_OPERATIONAL  0x0001U  /* 0x0110 bit 0: EEPROM loaded      */
#define WD_STATUS_PD_ACTIVE        0x01U    /* 0x0440 bit 0: 0 = watchdog expired */
#define PDI_ISR_MAX_PASSES         4U

#define SYNC_MODE_SM2_EVENT        1U
#define SYNC_MODE_DC_SYNC0         2U

/* Defined in soes/esc.c but not declared in esc.h */
uint8_t ESC_SYNCactivation(void);
uint32_t ESC_SYNC0cycletime(void);

/* Object dictionary storage, see utypes.h / objectlist.c */
_Objects Obj;

static SPI_HandleTypeDef * s_hspi;
static volatile ecat_app_state_t s_state = ECAT_APP_OFF;
static uint32_t s_retry_ms;
static bool s_irq_low_seen;
static uint32_t s_irq_low_since;
static uint32_t s_irq_kicks;          /* debugger only: stuck IRQ re-triggers */
static uint8_t s_node_applied;

/* ======================================================================= */
/* Process data callbacks (called by SOES DIG_process)                      */
/* ======================================================================= */

/** SM2 data arrived and was unpacked into Obj.Command: parse it into the
 *  command buffer. */
void cb_set_outputs(void)
{
   motor_setpoint_t sp;

   sp.control_word = Obj.Command.ControlWord;
   sp.position = Obj.Command.TargetPosition;
   sp.velocity = Obj.Command.TargetVelocity;
   sp.torque = Obj.Command.TargetTorque;
   motor_cmd_latch(&sp);
}

/** Fill Obj.Feedback from the feedback buffer; SOES then packs it into
 *  the TxPDO and writes SM3. */
void cb_get_inputs(void)
{
   motor_feedback_t fb;

   motor_fb_snapshot(&fb);
   Obj.Feedback.StatusWord = motor_status_word();
   Obj.Feedback.MotorState = fb.state;
   Obj.Feedback.FeedbackCounter = fb.counter;
   Obj.Feedback.MotorError = fb.error;
   Obj.Feedback.ActualPosition = fb.position;
   Obj.Feedback.ActualVelocity = fb.velocity;
   Obj.Feedback.ActualTorque = fb.torque;
}

/** Application hook: command validity check and CAN transmission. */
static void app_hook(void)
{
   const motor_limits_t limits =
   {
      .pos_min = Obj.Settings.PositionMin,
      .pos_max = Obj.Settings.PositionMax,
      .vel_max = Obj.Settings.VelocityMax,
      .trq_max = Obj.Settings.TorqueMax,
   };

   motor_cmd_dispatch(&limits,
                      (CC_ATOMIC_GET(ESCvar.App.state) & APPSTATE_OUTPUT) != 0U);
}

/** Outputs stopped by the stack (leaving OP, watchdog, sync error). */
static void safe_output(void)
{
   motor_cmd_safe_stop();
}

/** Runs at the end of COE_initDefaultValues(): values the uint32 default
 *  column of the object table cannot express. */
static void set_defaults(void)
{
   Obj.serial = bsp_serial_number();
   Obj.Settings.PositionMin = APP_MOTOR_POS_MIN_DEFAULT;
   Obj.Settings.PositionMax = APP_MOTOR_POS_MAX_DEFAULT;
   Obj.Settings.VelocityMax = APP_MOTOR_VEL_MAX_DEFAULT;
   Obj.Settings.TorqueMax = APP_MOTOR_TRQ_MAX_DEFAULT;
}

static void set_sync_params(uint16_t mode, uint32_t cycle_ns)
{
   Obj.SyncMgrOut.SyncMode = mode;
   Obj.SyncMgrOut.CycleTime = cycle_ns;
   Obj.SyncMgrOut.Sync0CycleTime = (mode == SYNC_MODE_DC_SYNC0) ? cycle_ns : 0U;
   Obj.SyncMgrIn.SyncMode = mode;
   Obj.SyncMgrIn.CycleTime = cycle_ns;
   Obj.SyncMgrIn.Sync0CycleTime = Obj.SyncMgrOut.Sync0CycleTime;
}

static void post_state_change(uint8_t * as, uint8_t * an)
{
   if ((*as == PREOP_TO_SAFEOP) && (*an == ESCsafeop))
   {
      uint32_t key;

      if (ESCvar.dcsync == 0U)
      {
         set_sync_params(SYNC_MODE_SM2_EVENT, 0U);
      }
      Obj.SyncMgrOut.SyncError = 0U;

      /* Valid inputs before the master reads SM3 for the first time */
      key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
      DIG_process(DIG_PROCESS_INPUTS_FLAG);
      bsp_irq_unlock(key);
   }
}

/** Called by ESC_startinput() (PREOP -> SAFEOP) when the master has
 *  activated the SYNC unit (0x0981). */
static uint16_t dc_check(void)
{
   uint8_t activation = ESC_SYNCactivation();
   uint32_t cycle_ns = ESC_SYNC0cycletime();

   ESCvar.dcsync = 0U;
   if ((activation & ESCREG_SYNC_SYNC0_EN) == 0U)
   {
      return ALERR_DCINVALIDSYNCCFG;     /* only SYNC0 is wired to an interrupt */
   }
   if ((cycle_ns < APP_DC_MIN_CYCLE_NS) || (cycle_ns > APP_DC_MAX_CYCLE_NS))
   {
      return ALERR_DCSYNC0CYCLETIME;
   }

   ESCvar.dcsync = 1U;
   ESCvar.synccounterlimit = Obj.ErrorSettings.SyncErrorCounterLimit;
   CC_ATOMIC_SET(ESCvar.synccounter, 0);
   set_sync_params(SYNC_MODE_DC_SYNC0, cycle_ns);
   return 0U;
}

/** Plausibility check of SDO writes to the settings object. */
static uint32_t pre_download(uint16_t index, uint8_t subindex, void * data,
                             size_t size, uint16_t flags)
{
   if (index != 0x8000U)
   {
      return 0U;
   }
   if ((flags & COMPLETE_ACCESS_FLAG) != 0U)
   {
      return ABORT_CA_NOT_SUPPORTED;
   }

   switch (subindex)
   {
      case 1U:   /* PositionMin */
      case 2U:   /* PositionMax */
      case 3U:   /* VelocityMax */
      case 4U:   /* TorqueMax   */
      {
         float value;

         if (size < sizeof(value))
         {
            return ABORT_TYPEMISMATCH;
         }
         memcpy(&value, data, sizeof(value));
         if (!isfinite(value))
         {
            return ABORT_VALUE_EXCEEDED;
         }
         if ((subindex >= 3U) && (value < 0.0f))
         {
            return ABORT_VALUE_TOO_LOW;
         }
         break;
      }
      case 5U:   /* FeedbackTimeout, ms */
      {
         uint16_t value;

         if (size < sizeof(value))
         {
            return ABORT_TYPEMISMATCH;
         }
         memcpy(&value, data, sizeof(value));
         if (value == 0U)
         {
            return ABORT_VALUE_TOO_LOW;
         }
         break;
      }
      case 6U:   /* CanNodeId */
      {
         uint8_t value = *(const uint8_t *)data;

         if ((value == 0U) || (value > 0x7FU))
         {
            return ABORT_VALUE_EXCEEDED;
         }
         break;
      }
      default:
         break;
   }
   return 0U;
}

/* ======================================================================= */
/* Bring-up                                                                 */
/* ======================================================================= */

static bool eeprom_loaded(void)
{
   uint16_t dl_status = 0U;

   ESC_read(ESCREG_DLSTATUS, &dl_status, sizeof(dl_status));
   return (etohs(dl_status) & DL_STATUS_PDI_OPERATIONAL) != 0U;
}

static void start_soes(void)
{
   esc_cfg_t cfg;

   memset(&cfg, 0, sizeof(cfg));
   cfg.user_arg = s_hspi;
   cfg.use_interrupt = 1;
   /* SOES software watchdog unused; the ESC SM2 watchdog (ESI ControlByte
    * 0x64, timeout set by the master) raises the WD event instead. */
   cfg.watchdog_cnt = INT32_MAX;
   cfg.skip_default_initialization = false;
   cfg.set_defaults_hook = set_defaults;
   cfg.post_state_change_hook = post_state_change;
   cfg.application_hook = app_hook;
   cfg.safeoutput_override = safe_output;
   cfg.pre_object_download_hook = pre_download;
   cfg.esc_hw_interrupt_enable = ESC_interrupt_enable;
   cfg.esc_hw_interrupt_disable = ESC_interrupt_disable;
   cfg.esc_check_dc_handler = dc_check;

   /* Returns at once: the EEPROM-loaded check it would spin on has
    * already passed. Ends with INIT state and default OD values. */
   ecat_slv_init(&cfg);

   s_node_applied = Obj.Settings.CanNodeId;
   motor_cmd_set_node(s_node_applied);

   /* PDI interrupt: drop edges latched during reset/init, then enable */
   __HAL_GPIO_EXTI_CLEAR_IT(Ethercat_IRQ_Pin);
   HAL_NVIC_ClearPendingIRQ(Ethercat_IRQ_EXTI_IRQn);
   s_state = ECAT_APP_RUNNING;
   HAL_NVIC_EnableIRQ(Ethercat_IRQ_EXTI_IRQn);
}

void ecat_app_init(SPI_HandleTypeDef * hspi)
{
   uint32_t start;

   s_hspi = hspi;
   s_retry_ms = HAL_GetTick();

   /* MX_GPIO_Init() enabled both lines; keep them off until SOES runs */
   HAL_NVIC_DisableIRQ(Ethercat_IRQ_EXTI_IRQn);
   HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);

   if (!lan9252_hw_init(hspi))
   {
      s_state = ECAT_APP_NO_ESC;
      return;
   }

   /* After reset the ESC loads its configuration from the EEPROM.
    * ecat_slv_init() would wait for that forever; wait here with a timeout
    * so a blank EEPROM does not hang the board. */
   s_state = ECAT_APP_NO_EEPROM;
   start = HAL_GetTick();
   while (!eeprom_loaded())
   {
      if ((HAL_GetTick() - start) >= APP_ESC_EEPROM_TIMEOUT_MS)
      {
         return;
      }
      HAL_Delay(1U);
   }

   start_soes();
}

/* ======================================================================= */
/* Main loop service                                                        */
/* ======================================================================= */

/* SAFEOP without DC: SM2 stays off until OP and there is no SYNC0, so
 * nothing would update the inputs. Refresh them here so the master sees
 * live feedback before it switches to OP. */
static void refresh_safeop_inputs(void)
{
   if ((ESCvar.dcsync == 0U) &&
       (CC_ATOMIC_GET(ESCvar.App.state) == APPSTATE_INPUT))
   {
      uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
      DIG_process(DIG_PROCESS_INPUTS_FLAG);
      bsp_irq_unlock(key);
   }
}

/* EXTI0 is edge triggered but the LAN9252 IRQ is a level. If the line is
 * still low a while after the handler ran, an event slipped in without a
 * new edge: trigger the line by software. */
static void kick_stuck_irq(void)
{
   if (!lan9252_irq_asserted())
   {
      s_irq_low_seen = false;
      return;
   }
   if (!s_irq_low_seen)
   {
      s_irq_low_seen = true;
      s_irq_low_since = bsp_cycles();
      return;
   }
   if (bsp_elapsed(s_irq_low_since, bsp_us_to_cycles(APP_IRQ_STUCK_US)))
   {
      s_irq_low_seen = false;
      s_irq_kicks++;
      __HAL_GPIO_EXTI_GENERATE_SWIT(Ethercat_IRQ_Pin);
   }
}

static void apply_settings(void)
{
   if (Obj.Settings.CanNodeId != s_node_applied)
   {
      s_node_applied = Obj.Settings.CanNodeId;
      motor_cmd_set_node(s_node_applied);
   }
}

static void update_diagnostics(void)
{
   motor_can_stats_t can;
   motor_cmd_stats_t cmd;

   motor_can_get_stats(&can);
   motor_cmd_get_stats(&cmd);

   Obj.Diagnostics.CanTxFrames = can.tx_frames;
   Obj.Diagnostics.CanTxDropped = can.tx_dropped + can.tx_aborted;
   Obj.Diagnostics.CanRxFrames = can.rx_frames;
   Obj.Diagnostics.CanErrors = can.errors;
   Obj.Diagnostics.EscSpiTimeouts = lan9252_info()->spi_timeouts;
   Obj.Diagnostics.CommandsRejected = cmd.commands_rejected;
   Obj.Diagnostics.FeedbackTimeouts = cmd.feedback_timeouts;
}

void ecat_app_poll(uint32_t now_ms)
{
   switch (s_state)
   {
      case ECAT_APP_RUNNING:
         ecat_slv_poll();
         refresh_safeop_inputs();
         kick_stuck_irq();
         apply_settings();
         update_diagnostics();
         break;

      case ECAT_APP_NO_EEPROM:
         /* Only re-check, never reset the chip here: the master may be
          * writing the EEPROM through it. New EEPROM content takes effect
          * after an EEPROM reload by the master or a power cycle. */
         if ((now_ms - s_retry_ms) >= APP_ESC_RETRY_PERIOD_MS)
         {
            s_retry_ms = now_ms;
            if (eeprom_loaded())
            {
               start_soes();
            }
         }
         break;

      case ECAT_APP_NO_ESC:
         if ((now_ms - s_retry_ms) >= APP_ESC_RETRY_PERIOD_MS)
         {
            ecat_app_init(s_hspi);
         }
         break;

      case ECAT_APP_OFF:
      default:
         break;
   }
}

ecat_app_state_t ecat_app_state(void)
{
   return s_state;
}

uint8_t ecat_app_al_status(void)
{
   return (uint8_t)ESCvar.ALstatus;
}

uint32_t ecat_app_feedback_timeout_ms(void)
{
   return (s_state == ECAT_APP_RUNNING) ? Obj.Settings.FeedbackTimeout
                                        : APP_MOTOR_FB_TIMEOUT_MS_DEFAULT;
}

/* ======================================================================= */
/* Interrupts                                                               */
/* ======================================================================= */

void ecat_app_pdi_isr(void)
{
   if (s_state != ECAT_APP_RUNNING)
   {
      return;
   }

   /* The IRQ is a level but EXTI0 only sees edges: keep serving until the
    * line is released, so an event arriving meanwhile is not lost. The
    * bound protects the CPU from a source that does not clear;
    * kick_stuck_irq() picks such a line up again. */
   for (uint32_t pass = 0U; pass < PDI_ISR_MAX_PASSES; pass++)
   {
      /* ESC_ALeventread() also refreshes ESCvar.ALevent for DIG_process() */
      uint32_t events = ESC_ALeventread() & lan9252_alevent_mask();

      if ((events & (ESCREG_ALEVENT_SM2 | ESCREG_ALEVENT_SM3)) != 0U)
      {
         if (ESCvar.dcsync == 0U)
         {
            /* SM-synchronous: the whole cycle runs on the SM2 event */
            DIG_process(DIG_PROCESS_OUTPUTS_FLAG | DIG_PROCESS_APP_HOOK_FLAG |
                        DIG_PROCESS_INPUTS_FLAG);
         }
         else
         {
            /* DC: only take the outputs, SYNC0 does the rest */
            if ((CC_ATOMIC_GET(ESCvar.App.state) & APPSTATE_OUTPUT) != 0U)
            {
               int8_t count = CC_ATOMIC_ADD(ESCvar.synccounter, 1);

               /* The SYNC0 handler only sees the counter when SYNC0
                * pulses arrive; catch "SM2 events but no SYNC0" here
                * (ConfigData 0x0151 not set to SYNC0 output, PC3). */
               if (count > (int32_t)ESCvar.synccounterlimit)
               {
                  Obj.SyncMgrOut.SyncError = 1U;
                  ESC_ALstatusgotoerror((ESCsafeop | ESCerror), ALERR_SYNCERROR);
                  CC_ATOMIC_SET(ESCvar.synccounter, 0);
               }
            }
            DIG_process(DIG_PROCESS_OUTPUTS_FLAG);
         }
      }

      if ((events & ESCREG_ALEVENT_WD) != 0U)
      {
         /* Reading 0x0440 acknowledges the event */
         uint8_t wd_status = ESC_WDstatus();

         if (((wd_status & WD_STATUS_PD_ACTIVE) == 0U) &&
             ((CC_ATOMIC_GET(ESCvar.App.state) & APPSTATE_OUTPUT) != 0U))
         {
            ESC_ALstatusgotoerror((ESCsafeop | ESCerror), ALERR_WATCHDOG);
         }
      }

      if (!lan9252_irq_asserted())
      {
         break;
      }
   }
}

void ecat_app_sync0_isr(void)
{
   if (s_state != ECAT_APP_RUNNING)
   {
      return;
   }

   if ((CC_ATOMIC_GET(ESCvar.App.state) & APPSTATE_OUTPUT) != 0U)
   {
      /* +1 per SM2 event, -1 per SYNC0: drifting away means frames are
       * missing or the master's timing is off. */
      int8_t count = CC_ATOMIC_SUB(ESCvar.synccounter, 1);

      if (count < 0)
      {
         Obj.SyncMgrOut.SmEventMissedCnt++;
      }
      if ((count < -(int32_t)ESCvar.synccounterlimit) ||
          (count > (int32_t)ESCvar.synccounterlimit))
      {
         Obj.SyncMgrOut.SyncError = 1U;
         ESC_ALstatusgotoerror((ESCsafeop | ESCerror), ALERR_SYNCERROR);
         CC_ATOMIC_SET(ESCvar.synccounter, 0);
      }
   }

   /* Check + send the command latched by the SM2 interrupt, then inputs */
   DIG_process(DIG_PROCESS_APP_HOOK_FLAG | DIG_PROCESS_INPUTS_FLAG);
}

/* HAL EXTI callback (weak in stm32f4xx_hal_gpio.c) */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
   if (GPIO_Pin == Ethercat_IRQ_Pin)
   {
      ecat_app_pdi_isr();
   }
   else if (GPIO_Pin == Ethercat_SYNC0_Pin)
   {
      ecat_app_sync0_isr();
   }
   else
   {
      /* not used */
   }
}
