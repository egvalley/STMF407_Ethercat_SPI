/**
 * @file    app_main.h
 * @brief   Application entry points, called from main.c (USER CODE sections).
 */
#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "stm32f4xx_hal.h"

/* After all MX_xxx_Init(): starts the CAN link, the LAN9252 and SOES. */
void App_Init(SPI_HandleTypeDef * hspi, CAN_HandleTypeDef * hcan);

/* Call continuously from the main loop. */
void App_Run(void);

#endif /* APP_MAIN_H */
