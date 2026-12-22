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
*           SPI直接操作寄存器，一次ESC寄存器访问要3次以上短传输，HAL每次调用的开销比传输本身还长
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

/**
*********************************************************************************************************
*                                     GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief SPI1写LAN9252
* @note  每次只有1个字节在途，字节之间被SYNC0中断打断也只是时钟停顿，不会丢数据
*        SPI1是主机，写DR后RXNE必然置位，等待不设超时
*********************************************************************************************************
*/
void BspSpi_EscWrite(uint16_t addr, const void *buf, uint16_t len)
{
    const uint8_t *tx = buf;

    // step1: 拉低CS，发3字节头：指令、地址高字节、地址低字节，收到的字节读走丢弃
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    SPI1->DR = BSP_SPI_ESC_CMD_WRITE;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;
    SPI1->DR = addr >> 8;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;
    SPI1->DR = addr & 0xFFu;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;

    // step2: 发数据
    for (uint16_t i = 0u; i < len; i++)
    {
        SPI1->DR = tx[i];
        while ((SPI1->SR & SPI_SR_RXNE) == 0u)
        {
        }
        (void)SPI1->DR;
    }

    // step3: 最后一个时钟结束后释放CS，手册要求两次传输之间CS保持高电平>=50ns(9个周期)，这里约150ns
    while ((SPI1->SR & SPI_SR_BSY) != 0u)
    {
    }
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    for (volatile uint32_t i = 0u; i < 3u; i++)
    {
    }
}

/**
*********************************************************************************************************
* @brief SPI1读LAN9252，时序同BspSpi_EscWrite
*********************************************************************************************************
*/
void BspSpi_EscRead(uint16_t addr, void *buf, uint16_t len)
{
    uint8_t *rx = buf;

    // step1: 拉低CS，发3字节头：指令、地址高字节、地址低字节，收到的字节读走丢弃
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    SPI1->DR = BSP_SPI_ESC_CMD_READ;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;
    SPI1->DR = addr >> 8;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;
    SPI1->DR = addr & 0xFFu;
    while ((SPI1->SR & SPI_SR_RXNE) == 0u)
    {
    }
    (void)SPI1->DR;

    // step2: 发0换数据
    for (uint16_t i = 0u; i < len; i++)
    {
        SPI1->DR = 0u;
        while ((SPI1->SR & SPI_SR_RXNE) == 0u)
        {
        }
        rx[i] = (uint8_t)SPI1->DR;
    }

    // step3: 最后一个时钟结束后释放CS，并保持高电平>=50ns
    while ((SPI1->SR & SPI_SR_BSY) != 0u)
    {
    }
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    for (volatile uint32_t i = 0u; i < 3u; i++)
    {
    }
}

/**
*********************************************************************************************************
* @brief ecat层钩子空实现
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
