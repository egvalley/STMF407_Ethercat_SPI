/**
 * @file    ecat_app.h
 * @brief   SOES integration: stack configuration, process data callbacks,
 *          EtherCAT interrupt handling and the main-loop service.
 */
#ifndef ECAT_APP_H
#define ECAT_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

typedef enum
{
   ECAT_APP_OFF = 0,      /* not started                                     */
   ECAT_APP_NO_ESC,       /* LAN9252 does not answer on SPI                  */
   ECAT_APP_NO_EEPROM,    /* LAN9252 up, EEPROM not loaded (DL status bit 0) */
   ECAT_APP_RUNNING       /* SOES running                                    */
} ecat_app_state_t;

/* Bring up the LAN9252 and SOES. If either is not ready, ecat_app_poll()
 * keeps retrying; the rest of the firmware runs regardless. */
void ecat_app_init(SPI_HandleTypeDef * hspi);

/* Main loop, every APP_ECAT_POLL_PERIOD_MS. */
void ecat_app_poll(uint32_t now_ms);

ecat_app_state_t ecat_app_state(void);

/* AL status (0x0130): state in bits 3..0, error flag 0x10. */
uint8_t ecat_app_al_status(void);

/* 0x8000:05 while SOES runs, the default otherwise. */
uint32_t ecat_app_feedback_timeout_ms(void);

/* Called from the EXTI handlers (HAL_GPIO_EXTI_Callback). */
void ecat_app_pdi_isr(void);
void ecat_app_sync0_isr(void);

#endif /* ECAT_APP_H */
