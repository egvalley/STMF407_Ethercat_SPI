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
* @file   : bsp.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 板级实现：LAN9252的SPI1读写、EXTI回调分发、断言停机
*           SPI收发用HAL库函数，与ecat/hal/esc_hw.c一致
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "bsp.h"

#include <assert.h>

#include "main.h"

/**
*********************************************************************************************************
*                                            LOCAL DEFINES
*********************************************************************************************************
*/

// LAN9252的SPI指令，READ在SCK<=30MHz时不需要空字节
#define BSP_SPI_ESC_CMD_WRITE 0x02u
#define BSP_SPI_ESC_CMD_READ  0x03u

// HAL收发超时 [ms]；关中断期间HAL的节拍可能不走，这个超时不能当作保护
#define BSP_SPI_TIMEOUT_MS 10u

/**
*********************************************************************************************************
*                                          GLOBAL VARIABLES
*********************************************************************************************************
*/

// CubeMX生成在main.c里
extern SPI_HandleTypeDef hspi1;

/**
*********************************************************************************************************
*                                     GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief SPI1写LAN9252
* @note  头和数据分两次发送，中间CS保持低电平，时钟停顿不影响LAN9252
*        出错时也要释放CS，否则下一次访问的指令会被当成数据
*********************************************************************************************************
*/
ErrorCode BspSpi_EscWrite(uint16_t addr, const void *buf, uint16_t len)
{
    uint8_t head[3];

    // [0] 指令 [1..2] 地址，高字节在前
    head[0] = BSP_SPI_ESC_CMD_WRITE;
    head[1] = (uint8_t)(addr >> 8);
    head[2] = (uint8_t)addr;

    // step1: 拉低CS，发3字节头
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    if (HAL_SPI_Transmit(&hspi1, head, 3u, BSP_SPI_TIMEOUT_MS) != HAL_OK)
    {
        HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
        return ERR_FAILURE;
    }

    // step2: 发数据，HAL返回前已等到BSY清零，可以直接释放CS
    if (HAL_SPI_Transmit(&hspi1, buf, len, BSP_SPI_TIMEOUT_MS) != HAL_OK)
    {
        HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
        return ERR_FAILURE;
    }
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief SPI1读LAN9252，时序同BspSpi_EscWrite
*********************************************************************************************************
*/
ErrorCode BspSpi_EscRead(uint16_t addr, void *buf, uint16_t len)
{
    uint8_t head[3];

    // [0] 指令 [1..2] 地址，高字节在前
    head[0] = BSP_SPI_ESC_CMD_READ;
    head[1] = (uint8_t)(addr >> 8);
    head[2] = (uint8_t)addr;

    // step1: 拉低CS，发3字节头
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    if (HAL_SPI_Transmit(&hspi1, head, 3u, BSP_SPI_TIMEOUT_MS) != HAL_OK)
    {
        HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
        return ERR_FAILURE;
    }

    // step2: 收数据，HAL会把buf原来的内容发出去换时钟，读数据阶段LAN9252不看MOSI
    if (HAL_SPI_Receive(&hspi1, buf, len, BSP_SPI_TIMEOUT_MS) != HAL_OK)
    {
        HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
        return ERR_FAILURE;
    }
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief ecat层钩子空实现，轮询方式下不会被调用，改回中断方式时在ecat_app.c里重写
*********************************************************************************************************
*/
__weak void EcatApp_Sm2CallBack(void)
{
    (void)0;
}

__weak void EcatApp_Sync0CallBack(void)
{
    (void)0;
}

/**
*********************************************************************************************************
* @brief HAL的EXTI回调，按引脚分发
* @note  HAL_GPIO_EXTI_IRQHandler进来前已清挂起位，处理期间的新边沿会再触发一次中断
*********************************************************************************************************
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == Ethercat_IRQ_Pin)
    {
        EcatApp_Sm2CallBack();
    }
    else if (GPIO_Pin == Ethercat_SYNC0_Pin)
    {
        EcatApp_Sync0CallBack();
    }
}

/**
*********************************************************************************************************
* @brief SOES用assert检查内部状态，重写newlib的处理函数
* @note  newlib默认实现会带进printf和abort；这里关中断停住，调试器里看调用栈即可定位
*********************************************************************************************************
*/
void __assert_func(const char *file, int line, const char *func, const char *expr)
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
