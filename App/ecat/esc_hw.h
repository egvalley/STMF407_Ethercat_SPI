/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * Middlewares/SOES-3.2.1/LICENSE for full license information.
 */

/**
 * @file    esc_hw.h
 * @brief   SOES hardware layer for the LAN9252 on SPI1 (see esc_hw_lan9252.c).
 */
#ifndef ESC_HW_H
#define ESC_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

typedef struct
{
   bool     present;       /* BYTE_TEST and HW_CFG.READY passed            */
   uint32_t id_rev;        /* ID_REV register, 0x9252xxxx                  */
   uint32_t spi_timeouts;  /* CSR / PRAM busy-polls that ran into timeout  */
} lan9252_info_t;

/* Reset the LAN9252 through RST#, check that it answers on SPI and leave
 * its IRQ pin configured but silent (AL event mask 0). Main context only. */
bool lan9252_hw_init(SPI_HandleTypeDef * hspi);

const lan9252_info_t * lan9252_info(void);

/* Level of the IRQ pin: true while the LAN9252 requests service. */
bool lan9252_irq_asserted(void);

/* AL event mask (0x0204) as last written by this driver. */
uint32_t lan9252_alevent_mask(void);

/* Hooks for esc_cfg_t.esc_hw_interrupt_enable / _disable. */
void ESC_interrupt_enable(uint32_t mask);
void ESC_interrupt_disable(uint32_t mask);

#endif /* ESC_HW_H */
