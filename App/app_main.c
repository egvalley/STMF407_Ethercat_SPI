/**
*********************************************************************************************************
* Copyright (C) 2015-2026 by Tether - All Rights Reserved. *
*                                                                                                       *
* This file is part of the project. *
*                                                                                                       *
* This file can not be copied and/or distributed without the express permission of the project owner.   *
*********************************************************************************************************/

/**
*********************************************************************************************************
* @file   : app_main.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 状态指示灯，闪烁规则参考ETG.1300
*           LED_1 RUN灯  LED_2 ERR灯  LED_5 心跳  LED_3/LED_4未用，保持熄灭
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "app_main.h"

#include <stdbool.h>

#include "ecat_app.h"
#include "esc.h"
#include "main.h"

/**
*********************************************************************************************************
*                                     GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 刷新状态指示灯
*********************************************************************************************************
*/
void App_Frequency1kHzCallBack(void)
{
    // step1: 三种闪烁波形，由系统时间直接算出
    const uint32_t now          = HAL_GetTick();
    const bool     blink        = (now % 400u) < 200u;   // 2.5Hz
    const bool     flicker      = (now % 100u) < 50u;    // 10Hz
    const bool     single_flash = (now % 1200u) < 200u;  // 亮200ms灭1s

    // step2: 按协议栈状态选波形
    bool run_led = false;
    bool err_led = false;
    if (ecat_app.state == ECAT_APP_NO_ESC)
    {
        err_led = true;
    }
    else if (ecat_app.state == ECAT_APP_NO_EEPROM)
    {
        err_led = flicker;
    }
    else
    {
        switch (ESCvar.ALstatus & ESCREG_AL_ERRACKMASK)
        {
            case ESCpreop:
                run_led = blink;
                break;

            case ESCsafeop:
                run_led = single_flash;
                break;

            case ESCop:
                run_led = true;
                break;

            case ESCboot:
                run_led = flicker;
                break;

            default:
                // INIT，熄灭
                break;
        }
        err_led = ((ESCvar.ALstatus & ESCerror) != 0u) && blink;
    }

    // step3: LED低电平点亮；LED_5每500ms翻转，停住说明Freq1kHzTask没在运行
    HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, run_led ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_2_GPIO_Port, LED_2_Pin, err_led ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_5_GPIO_Port, LED_5_Pin, ((now % 1000u) < 500u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
