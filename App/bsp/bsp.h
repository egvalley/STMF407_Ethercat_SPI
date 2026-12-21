/**
 * @file    bsp.h
 * @brief   Board support: time base, interrupt masking, LEDs, LAN9252 reset.
 */
#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

typedef enum
{
   BSP_LED_RUN = 0,   /* LED_1 PB12: EtherCAT RUN indicator             */
   BSP_LED_ERR,       /* LED_2 PB13: EtherCAT ERR indicator             */
   BSP_LED_CAN,       /* LED_3 PB14: motor feedback / CAN state         */
   BSP_LED_CMD,       /* LED_4 PB15: enable is forwarded to the motor   */
   BSP_LED_HEARTBEAT, /* LED_5 PB11: main loop alive                    */
   BSP_LED_COUNT
} bsp_led_t;

void bsp_init(void);

/* ---- Time base: DWT cycle counter (168 MHz, wraps after ~25 s) --------
 * Usable in any context, including with interrupts masked, unlike
 * HAL_GetTick() which depends on SysTick (lowest priority). */
static inline uint32_t bsp_cycles(void)
{
   return DWT->CYCCNT;
}

static inline bool bsp_elapsed(uint32_t start, uint32_t cycles)
{
   return (uint32_t)(DWT->CYCCNT - start) >= cycles;
}

uint32_t bsp_us_to_cycles(uint32_t us);
void bsp_delay_us(uint32_t us);

/* ---- Interrupt masking by priority (BASEPRI) ---------------------------
 * bsp_irq_lock(p) blocks every interrupt whose priority value is >= p
 * (p = 1 .. 15) and never lowers an already raised mask, so it nests.
 * Interrupts more urgent than p keep running. */
static inline uint32_t bsp_irq_lock(uint32_t prio)
{
   uint32_t prev = __get_BASEPRI();
   __set_BASEPRI_MAX((prio << (8U - __NVIC_PRIO_BITS)) & 0xFFU);
   __ISB();
   return prev;
}

static inline void bsp_irq_unlock(uint32_t prev)
{
   __set_BASEPRI(prev);
}

/* ---- LEDs (active low on the board) ----------------------------------- */
void bsp_led_set(bsp_led_t led, bool on);

/* ---- LAN9252 RST# (PF8, open drain, 10k pull-up + 100 nF on the board) - */
void bsp_esc_reset_assert(void);
void bsp_esc_reset_release(void);

/* ---- Identity ----------------------------------------------------------- */
uint32_t bsp_serial_number(void);   /* 32-bit hash of the 96-bit MCU UID */

#endif /* BSP_H */
