/**
 * @file    bsp.c
 * @brief   Board support: time base, LEDs, LAN9252 reset, serial number.
 */
#include "bsp.h"

#include "main.h"

typedef struct
{
   GPIO_TypeDef * port;
   uint16_t pin;
} bsp_pin_t;

static const bsp_pin_t s_leds[BSP_LED_COUNT] =
{
   [BSP_LED_RUN]       = { LED_1_GPIO_Port, LED_1_Pin },
   [BSP_LED_ERR]       = { LED_2_GPIO_Port, LED_2_Pin },
   [BSP_LED_CAN]       = { LED_3_GPIO_Port, LED_3_Pin },
   [BSP_LED_CMD]       = { LED_4_GPIO_Port, LED_4_Pin },
   [BSP_LED_HEARTBEAT] = { LED_5_GPIO_Port, LED_5_Pin },
};

void bsp_init(void)
{
   /* Free-running cycle counter used for timeouts inside interrupts */
   CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
   DWT->CYCCNT = 0U;
   DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

   for (uint32_t i = 0U; i < (uint32_t)BSP_LED_COUNT; i++)
   {
      bsp_led_set((bsp_led_t)i, false);
   }
}

uint32_t bsp_us_to_cycles(uint32_t us)
{
   return us * (SystemCoreClock / 1000000U);
}

void bsp_delay_us(uint32_t us)
{
   uint32_t start = bsp_cycles();
   uint32_t cycles = bsp_us_to_cycles(us);

   while (!bsp_elapsed(start, cycles))
   {
   }
}

void bsp_led_set(bsp_led_t led, bool on)
{
   if ((uint32_t)led < (uint32_t)BSP_LED_COUNT)
   {
      /* LEDs are wired to 3V3 through 1k: low = on */
      HAL_GPIO_WritePin(s_leds[led].port, s_leds[led].pin,
                        on ? GPIO_PIN_RESET : GPIO_PIN_SET);
   }
}

void bsp_esc_reset_assert(void)
{
   HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_RESET);
}

void bsp_esc_reset_release(void)
{
   /* Open drain: releasing lets the board pull-up take RST# high */
   HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_SET);
}

uint32_t bsp_serial_number(void)
{
   /* FNV-1a over the 96-bit unique device ID */
   const uint32_t uid[3] = { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };
   uint32_t hash = 2166136261UL;

   for (uint32_t w = 0U; w < 3U; w++)
   {
      for (uint32_t b = 0U; b < 4U; b++)
      {
         hash ^= (uid[w] >> (8U * b)) & 0xFFU;
         hash *= 16777619UL;
      }
   }
   return hash;
}

/* SOES checks its invariants with assert(). Newlib's handler would pull
 * in printf and abort(); stop here instead so a debugger shows the caller. */
void __assert_func(const char * file, int line, const char * func,
                   const char * expr)
{
   (void)file;
   (void)line;
   (void)func;
   (void)expr;
   __disable_irq();
   for (;;)
   {
   }
}
