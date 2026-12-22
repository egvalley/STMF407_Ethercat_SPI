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
* @file   : rtos_app_service.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : FreeRTOS应用服务：创建Freq1kHzTask，维护EtherCAT协议栈
*           CubeMX的main.c只在USER CODE区里调RtosApp_Init()，重新生成代码不影响本文件
*           USB由CubeMX生成的defaultTask启动，与本文件无关
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "rtos_app_service.h"

#include "FreeRTOS.h"
#include "app_main.h"
#include "cmsis_os.h"
#include "ecat_app.h"
#include "main.h"

/* Definitions for Freq1kHzTask */
osThreadId_t         Freq1kHzTaskHandle;
const osThreadAttr_t Freq1kHzTask_attributes = {.name = "Freq1kHzTask", .priority = (osPriority_t)osPriorityRealtime, .stack_size = 2048};

void RTOS_Freq1kHzTask(void *argument);

/**
*********************************************************************************************************
* @brief 创建全部应用任务
* @note  osThreadNew失败只返回NULL，不检查的话现象是EtherCAT毫无反应，故启动时即停
*********************************************************************************************************
*/
void RtosApp_Init(void)
{
    /* creation of Freq1kHzTask */
    Freq1kHzTaskHandle = osThreadNew(RTOS_Freq1kHzTask, NULL, &Freq1kHzTask_attributes);
    if (Freq1kHzTaskHandle == NULL)
    {
        Error_Handler();
    }
}

/**
 * @brief  Function implementing the Freq1kHzTask thread.
 * @param  argument: Not used
 * @retval None
 */
void RTOS_Freq1kHzTask(void *argument)
{
    (void)argument;

    // step1: 复位并检查LAN9252，芯片无应答也继续往下走，由1kHz回调定期重试
    EcatApp_Init();

    // step2: 按1ms绝对周期维护EtherCAT协议栈，再刷新指示灯
    TickType_t wake_time = osKernelGetTickCount();
    for (;;)
    {
        wake_time += pdMS_TO_TICKS(1);
        if (osDelayUntil(wake_time) != osOK)
        {
            // 上一拍超过了1ms(重新复位LAN9252约0.1s)，从现在重新计周期，不连续补跑
            wake_time = osKernelGetTickCount();
        }

        EcatApp_Frequency1kHzCallBack();
        App_Frequency1kHzCallBack();
    }
}
