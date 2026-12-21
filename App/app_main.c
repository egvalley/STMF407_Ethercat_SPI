/**
 * @file    app_main.c
 * @brief   Start-up sequence, 1 ms main-loop scheduler and status LEDs.
 */
#include "app_main.h"

#include "app_config.h"
#include "bsp.h"
#include "ecat_app.h"
#include "esc.h"
#include "motor_cmd.h"

static uint32_t s_last_ms;

static bool pattern_blink(uint32_t now)        /* 2.5 Hz, 50 % */
{
   return ((now / 200U) & 1U) == 0U;
}

static bool pattern_flicker(uint32_t now)      /* 10 Hz, 50 % */
{
   return ((now / 50U) & 1U) == 0U;
}

static bool pattern_single_flash(uint32_t now) /* 200 ms on, 1 s off */
{
   return (now % 1200U) < 200U;
}

/* RUN / ERR follow the EtherCAT indicator conventions (ETG.1300). */
static void update_leds(uint32_t now)
{
   ecat_app_state_t state = ecat_app_state();
   uint8_t al = ecat_app_al_status();
   uint16_t sw = motor_status_word();
   bool run = false;
   bool err = false;

   switch (state)
   {
      case ECAT_APP_RUNNING:
         switch (al & 0x0FU)
         {
            case ESCpreop:  run = pattern_blink(now);        break;
            case ESCboot:   run = pattern_flicker(now);      break;
            case ESCsafeop: run = pattern_single_flash(now); break;
            case ESCop:     run = true;                      break;
            case ESCinit:
            default:        run = false;                     break;
         }
         err = ((al & ESCerror) != 0U) && pattern_blink(now);
         break;

      case ECAT_APP_NO_EEPROM:     /* ESC up, configuration missing */
         err = pattern_flicker(now);
         break;

      case ECAT_APP_NO_ESC:        /* LAN9252 not answering on SPI */
      case ECAT_APP_OFF:
      default:
         err = true;
         break;
   }

   bsp_led_set(BSP_LED_RUN, run);
   bsp_led_set(BSP_LED_ERR, err);

   if ((sw & MOTOR_SW_CAN_ERROR) != 0U)
   {
      bsp_led_set(BSP_LED_CAN, pattern_flicker(now));
   }
   else
   {
      bsp_led_set(BSP_LED_CAN, (sw & MOTOR_SW_FB_VALID) != 0U);
   }
   bsp_led_set(BSP_LED_CMD, (sw & MOTOR_SW_ENABLED) != 0U);
   bsp_led_set(BSP_LED_HEARTBEAT, ((now / 500U) & 1U) == 0U);
}

void App_Init(SPI_HandleTypeDef * hspi, CAN_HandleTypeDef * hcan)
{
   bsp_init();

   /* CAN first: while initialising, SOES stops the outputs, which sends
    * a disable to the motor board. A CAN start failure shows up as
    * MOTOR_SW_CAN_ERROR; EtherCAT comes up regardless. */
   (void)motor_cmd_init(hcan, APP_MOTOR_NODE_ID_DEFAULT);

   ecat_app_init(hspi);

   s_last_ms = HAL_GetTick();
}

void App_Run(void)
{
   uint32_t now = HAL_GetTick();

   if ((now - s_last_ms) < APP_ECAT_POLL_PERIOD_MS)
   {
      return;
   }
   s_last_ms = now;

   ecat_app_poll(now);
   motor_supervise(now, ecat_app_feedback_timeout_ms());
   update_leds(now);
}
