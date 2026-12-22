/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * Middlewares/SOES-3.2.1/LICENSE for full license information.
 */

/**
*********************************************************************************************************
* @file   : esc_hw_lan9252.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : SOES硬件层：LAN9252经SPI1访问，由SOES的raspberrypi-lan9252移植改写
*           ESC寄存器(<0x1000)走CSR_CMD/CSR_DATA间接访问，邮箱和PDO(>=0x1000)走PRAM FIFO
*           1kHz任务和SM2中断共用SPI1，每次CSR访问、每块PRAM访问各自关一次中断，互不插入
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include <string.h>

#include "FreeRTOS.h"
#include "app_config.h"
#include "bsp.h"
#include "cmsis_os.h"
#include "esc.h"
#include "esc_hw.h"
#include "main.h"
#include "task.h"

/**
*********************************************************************************************************
*                                            LOCAL DEFINES
*********************************************************************************************************
*/

// 过程RAM起始地址，低于它的是ESC寄存器
#define ESC_HW_PRAM_START 0x1000u
// 查询BUSY/FIFO计数的次数上限，每次约7us，即超时约70us；芯片正常时几us就完成
// SM2中断里最多连续超时3次，合计须远小于SYNC0周期，否则SPI断线时中断占满CPU，1kHz任务检测不到掉线
#define ESC_HW_POLL_MAX 10u

/**
*********************************************************************************************************
*                                          GLOBAL VARIABLES
*********************************************************************************************************
*/

EscHwMaster esc_hw = {
    .timeout_cnt  = 0u,
    .timeout_fill = 0xFFu,
};

/**
*********************************************************************************************************
*                                     GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief SOES读ESC寄存器或过程RAM，1kHz任务和SM2中断都会调用
* @note  临界区用带返回值的版本：中断里也能用，退出时恢复进入前的屏蔽级别
*        SYNC0中断不受临界区影响，它不访问SPI
*********************************************************************************************************
*/
void ESC_read(uint16_t address, void *buf, uint16_t len)
{
    uint8_t *dst = buf;

    while (len > 0u)
    {
        uint32_t val    = 0u;
        uint32_t retry  = 0u;
        uint32_t failed = 0u;
        uint16_t size   = 0u;
        uint32_t key    = taskENTER_CRITICAL_FROM_ISR();

        if (address >= ESC_HW_PRAM_START)
        {
            // step1: 每块最多8个DWORD，首个DWORD从4字节对齐的地址开始，skip是其中address之前的无效字节数
            uint8_t        fifo[32];
            const uint16_t skip   = address & 3u;
            size                  = (uint16_t)MIN(len, 32u - skip);
            const uint32_t dwords = (skip + size + 3u) / 4u;

            // step2: 写地址和字节数，启动读，等全部DWORD进FIFO
            val = ((uint32_t)size << 16) | address;
            BspSpi_EscWrite(LAN9252_PRAM_RD_ADDR_LEN, &val, 4u);
            val = LAN9252_PRAM_CMD_BUSY;
            BspSpi_EscWrite(LAN9252_PRAM_RD_CMD, &val, 4u);
            do
            {
                BspSpi_EscRead(LAN9252_PRAM_RD_CMD, &val, 4u);
                retry++;
            } while ((((val >> 8) & 0x1Fu) != dwords) && (retry < ESC_HW_POLL_MAX));

            // step3: 一次读空FIFO；超时则中止，清掉FIFO残留，不影响下一次访问
            if (((val >> 8) & 0x1Fu) == dwords)
            {
                BspSpi_EscRead(LAN9252_PRAM_RD_FIFO, fifo, (uint16_t)(dwords * 4u));
                memcpy(dst, &fifo[skip], size);
            }
            else
            {
                val = LAN9252_PRAM_CMD_ABORT;
                BspSpi_EscWrite(LAN9252_PRAM_RD_CMD, &val, 4u);
                failed = 1u;
            }
        }
        else
        {
            // step1: 每次1/2/4字节，地址须按字节数对齐
            size = 4u;
            if (((address & 3u) != 0u) || (len < 4u))
            {
                size = 2u;
            }
            if (((address & 1u) != 0u) || (len < 2u))
            {
                size = 1u;
            }

            // step2: 启动读，等BUSY清零
            val = LAN9252_CSR_CMD_BUSY | LAN9252_CSR_CMD_READ | ((uint32_t)size << 16) | address;
            BspSpi_EscWrite(LAN9252_CSR_CMD, &val, 4u);
            do
            {
                BspSpi_EscRead(LAN9252_CSR_CMD, &val, 4u);
                retry++;
            } while (((val & LAN9252_CSR_CMD_BUSY) != 0u) && (retry < ESC_HW_POLL_MAX));

            // step3: 数据在CSR_DATA里靠低字节对齐
            //        芯片断电时MISO多半一直是0，BUSY也读成0，看不出超时；读到全0时用BYTE_TEST确认芯片在线
            if ((val & LAN9252_CSR_CMD_BUSY) == 0u)
            {
                BspSpi_EscRead(LAN9252_CSR_DATA, &val, 4u);
                memcpy(dst, &val, size);
                if (val == 0u)
                {
                    BspSpi_EscRead(LAN9252_BYTE_TEST, &val, 4u);
                    failed = (val != LAN9252_BYTE_TEST_VALUE) ? 1u : 0u;
                }
            }
            else
            {
                failed = 1u;
            }
        }

        // step4: 失败时的填充值每次取反。SOES的ESC_SMenable/ESC_SMdisable会一直回读到某一位变成0或1，
        //        填固定值会让其中一个死循环：退出OP时先关SM2再失能电机，卡在这里电机就停不下来
        if (failed != 0u)
        {
            esc_hw.timeout_cnt++;
            esc_hw.timeout_fill = (uint8_t)~esc_hw.timeout_fill;
            memset(dst, esc_hw.timeout_fill, size);
        }

        taskEXIT_CRITICAL_FROM_ISR(key);

        address = (uint16_t)(address + size);
        dst     = dst + size;
        len     = (uint16_t)(len - size);
    }
}

/**
*********************************************************************************************************
* @brief SOES写ESC寄存器或过程RAM，分块和临界区同ESC_read
*********************************************************************************************************
*/
void ESC_write(uint16_t address, void *buf, uint16_t len)
{
    const uint8_t *src = buf;

    while (len > 0u)
    {
        uint32_t val   = 0u;
        uint32_t retry = 0u;
        uint16_t size  = 0u;
        uint32_t key   = taskENTER_CRITICAL_FROM_ISR();

        if (address >= ESC_HW_PRAM_START)
        {
            // step1: 每块最多8个DWORD，address之前的无效字节补0，芯片按地址和字节数忽略它们
            uint8_t        fifo[32] = {0u};
            const uint16_t skip     = address & 3u;
            size                    = (uint16_t)MIN(len, 32u - skip);
            const uint32_t dwords   = (skip + size + 3u) / 4u;
            memcpy(&fifo[skip], src, size);

            // step2: 写地址和字节数，启动写；上一次写完FIFO已空，能放16个DWORD，不用先查空位
            val = ((uint32_t)size << 16) | address;
            BspSpi_EscWrite(LAN9252_PRAM_WR_ADDR_LEN, &val, 4u);
            val = LAN9252_PRAM_CMD_BUSY;
            BspSpi_EscWrite(LAN9252_PRAM_WR_CMD, &val, 4u);
            BspSpi_EscWrite(LAN9252_PRAM_WR_FIFO, fifo, (uint16_t)(dwords * 4u));

            // step3: 等FIFO全部写进过程RAM；超时则中止，不影响下一次访问
            do
            {
                BspSpi_EscRead(LAN9252_PRAM_WR_CMD, &val, 4u);
                retry++;
            } while (((val & LAN9252_PRAM_CMD_BUSY) != 0u) && (retry < ESC_HW_POLL_MAX));
            if ((val & LAN9252_PRAM_CMD_BUSY) != 0u)
            {
                val = LAN9252_PRAM_CMD_ABORT;
                BspSpi_EscWrite(LAN9252_PRAM_WR_CMD, &val, 4u);
                esc_hw.timeout_cnt++;
            }
        }
        else
        {
            // step1: 每次1/2/4字节，地址须按字节数对齐
            size = 4u;
            if (((address & 3u) != 0u) || (len < 4u))
            {
                size = 2u;
            }
            if (((address & 1u) != 0u) || (len < 2u))
            {
                size = 1u;
            }

            // step2: 先写数据再启动写，等BUSY清零
            memcpy(&val, src, size);
            BspSpi_EscWrite(LAN9252_CSR_DATA, &val, 4u);
            val = LAN9252_CSR_CMD_BUSY | ((uint32_t)size << 16) | address;
            BspSpi_EscWrite(LAN9252_CSR_CMD, &val, 4u);
            do
            {
                BspSpi_EscRead(LAN9252_CSR_CMD, &val, 4u);
                retry++;
            } while (((val & LAN9252_CSR_CMD_BUSY) != 0u) && (retry < ESC_HW_POLL_MAX));
            if ((val & LAN9252_CSR_CMD_BUSY) != 0u)
            {
                esc_hw.timeout_cnt++;
            }
        }

        taskEXIT_CRITICAL_FROM_ISR(key);

        address = (uint16_t)(address + size);
        src     = src + size;
        len     = (uint16_t)(len - size);
    }
}

/**
*********************************************************************************************************
* @brief ecat_slv_init()要求提供的硬件初始化，芯片在此之前已由EscHw_Init()启动
*********************************************************************************************************
*/
void ESC_init(const esc_cfg_t *cfg)
{
    (void)cfg;
}

/**
*********************************************************************************************************
* @brief 复位LAN9252并打开IRQ引脚
*********************************************************************************************************
*/
ErrorCode EscHw_Init(void)
{
    uint32_t val = 0u;

    // step1: 使能SPI1，读DR再读SR清掉残留数据和溢出标志，释放CS
    SPI1->CR1 |= SPI_CR1_SPE;
    (void)SPI1->DR;
    (void)SPI1->SR;
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);

    // step2: 用RST#复位，MCU单独重启时LAN9252还留着上次的状态
    HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_RESET);
    osDelay(pdMS_TO_TICKS(APP_ESC_RESET_PULSE_MS));
    HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_SET);
    osDelay(pdMS_TO_TICKS(APP_ESC_RESET_WAIT_MS));

    // step3: 等BYTE_TEST读对，再等READY置位，BYTE_TEST不对时读到的READY没有意义
    const uint32_t start = HAL_GetTick();
    BspSpi_EscRead(LAN9252_BYTE_TEST, &val, 4u);
    while (val != LAN9252_BYTE_TEST_VALUE)
    {
        if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
        {
            return ERR_TIMEOUT;
        }
        osDelay(pdMS_TO_TICKS(1));
        BspSpi_EscRead(LAN9252_BYTE_TEST, &val, 4u);
    }
    BspSpi_EscRead(LAN9252_HW_CFG, &val, 4u);
    while ((val & LAN9252_HW_CFG_READY) == 0u)
    {
        if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
        {
            return ERR_TIMEOUT;
        }
        osDelay(pdMS_TO_TICKS(1));
        BspSpi_EscRead(LAN9252_HW_CFG, &val, 4u);
    }

    // step4: AL事件屏蔽寄存器复位值是全部放行，先清0再打开IRQ引脚；SM2由EscHw_InterruptEnable放行
    ESC_ALeventmaskwrite(0u);
    val = LAN9252_IRQ_CFG_IRQ_EN | LAN9252_IRQ_CFG_PUSH_PULL;
    BspSpi_EscWrite(LAN9252_IRQ_CFG, &val, 4u);
    val = LAN9252_INT_EN_ECAT;
    BspSpi_EscWrite(LAN9252_INT_EN, &val, 4u);
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief 进SAFEOP时放行SM2事件和SYNC0中断
* @note  IRQ引脚只放行SM2，其余AL事件(AL控制、邮箱、看门狗)由1kHz任务查询
*        SYNC0走自己的引脚，不经过AL事件寄存器(ESI的ConfigData里0x0151=0x66)，在NVIC里开关
*********************************************************************************************************
*/
void EscHw_InterruptEnable(uint32_t mask)
{
    ESC_ALeventmaskwrite(mask & ESCREG_ALEVENT_SM2);

    if ((mask & ESCREG_ALEVENT_DC_SYNC0) != 0u)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(Ethercat_SYNC0_Pin);
        HAL_NVIC_ClearPendingIRQ(Ethercat_SYNC0_EXTI_IRQn);
        HAL_NVIC_EnableIRQ(Ethercat_SYNC0_EXTI_IRQn);
    }
}

/**
*********************************************************************************************************
* @brief 退到PREOP及以下时关闭SM2事件和SYNC0中断，SOES总是一次全关
*********************************************************************************************************
*/
void EscHw_InterruptDisable(uint32_t mask)
{
    (void)mask;
    HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);
    ESC_ALeventmaskwrite(0u);
}
