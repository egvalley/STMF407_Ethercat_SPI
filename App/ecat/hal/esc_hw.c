/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * Middlewares/SOES-3.2.1/LICENSE for full license information.
 */

/**
*********************************************************************************************************
* @file   : esc_hw.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : SOES硬件层：LAN9252经SPI1访问，由SOES的rt-kernel-lan9252移植改写，SPI收发用HAL库函数
*           ESC寄存器(<0x1000)走CSR_CMD/CSR_DATA间接访问，邮箱和PDO(>=0x1000)走PRAM FIFO
*           1kHz任务和SM2中断共用SPI1，每次CSR访问、每块PRAM访问各自关一次中断，互不插入
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "esc_hw.h"

#include <string.h>

#include "FreeRTOS.h"
#include "app_config.h"
#include "cmsis_os.h"
#include "esc.h"
#include "main.h"
#include "task.h"

/**
*********************************************************************************************************
*                                            LOCAL DEFINES
*********************************************************************************************************
*/

// LAN9252的SPI指令，FAST_READ在地址之后要多发1个空字节
#define ESC_HW_CMD_SERIAL_WRITE 0x02u
#define ESC_HW_CMD_FAST_READ    0x0Bu

// HAL收发超时 [ms]；临界区里HAL的节拍可能不走，这个超时不能当作保护
#define ESC_HW_SPI_TIMEOUT_MS 10u

// 过程RAM起始地址，低于它的是ESC寄存器
#define ESC_HW_PRAM_START 0x1000u
// 每块PRAM访问的最大字节数：FIFO端口只占32字节地址，连续访问时地址自增，不能越过
#define ESC_HW_PRAM_BLOCK_SIZE 32u

/**
*********************************************************************************************************
*                                          GLOBAL VARIABLES
*********************************************************************************************************
*/

// CubeMX生成在main.c里
extern SPI_HandleTypeDef hspi1;

EscHwMaster esc_hw = {};

/**
*********************************************************************************************************
*                                     LOCAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 写LAN9252系统寄存器，32位小端
*********************************************************************************************************
*/
static void Lan9252_Write32(uint16_t address, uint32_t val)
{
    uint8_t data[7];

    data[0] = ESC_HW_CMD_SERIAL_WRITE;
    data[1] = (uint8_t)(address >> 8);
    data[2] = (uint8_t)address;
    data[3] = (uint8_t)val;
    data[4] = (uint8_t)(val >> 8);
    data[5] = (uint8_t)(val >> 16);
    data[6] = (uint8_t)(val >> 24);

    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi1, data, 7u, ESC_HW_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
}

/**
*********************************************************************************************************
* @brief 读LAN9252系统寄存器，32位小端
*********************************************************************************************************
*/
static uint32_t Lan9252_Read32(uint16_t address)
{
    uint8_t data[4];
    uint8_t result[4] = {0u};

    data[0] = ESC_HW_CMD_FAST_READ;
    data[1] = (uint8_t)(address >> 8);
    data[2] = (uint8_t)address;
    data[3] = 0u;

    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi1, data, 4u, ESC_HW_SPI_TIMEOUT_MS);
    (void)HAL_SPI_Receive(&hspi1, result, 4u, ESC_HW_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);

    return ((uint32_t)result[3] << 24) | ((uint32_t)result[2] << 16) | ((uint32_t)result[1] << 8) | result[0];
}

/**
*********************************************************************************************************
* @brief 读ESC寄存器
* @param len 1/2/4，address须按len对齐
*********************************************************************************************************
*/
static void Esc_ReadCsr(uint16_t address, void *buf, uint16_t len)
{
    uint32_t    val = 0u;
    UBaseType_t key = taskENTER_CRITICAL_FROM_ISR();

    // step1: 启动读，等BUSY清零
    Lan9252_Write32(LAN9252_CSR_CMD, LAN9252_CSR_CMD_BUSY | LAN9252_CSR_CMD_READ | ((uint32_t)len << 16) | address);
    do
    {
        val = Lan9252_Read32(LAN9252_CSR_CMD);
    } while ((val & LAN9252_CSR_CMD_BUSY) != 0u);

    // step2: 数据在CSR_DATA里靠低字节对齐
    val = Lan9252_Read32(LAN9252_CSR_DATA);
    memcpy(buf, &val, len);

    taskEXIT_CRITICAL_FROM_ISR(key);
}

/**
*********************************************************************************************************
* @brief 写ESC寄存器
* @param len 1/2/4，address须按len对齐
*********************************************************************************************************
*/
static void Esc_WriteCsr(uint16_t address, const void *buf, uint16_t len)
{
    uint32_t    val = 0u;
    UBaseType_t key = taskENTER_CRITICAL_FROM_ISR();

    // step1: 先写数据再启动写
    memcpy(&val, buf, len);
    Lan9252_Write32(LAN9252_CSR_DATA, val);
    Lan9252_Write32(LAN9252_CSR_CMD, LAN9252_CSR_CMD_BUSY | ((uint32_t)len << 16) | address);

    // step2: 等BUSY清零
    do
    {
        val = Lan9252_Read32(LAN9252_CSR_CMD);
    } while ((val & LAN9252_CSR_CMD_BUSY) != 0u);

    taskEXIT_CRITICAL_FROM_ISR(key);
}

/**
*********************************************************************************************************
* @brief 读一块过程RAM
* @param len 须满足 (address & 3) + len <= ESC_HW_PRAM_BLOCK_SIZE
*********************************************************************************************************
*/
static void Esc_ReadPram(uint16_t address, void *buf, uint16_t len)
{
    uint8_t  data[4];
    uint8_t  fifo[ESC_HW_PRAM_BLOCK_SIZE] = {0u};
    uint32_t val                          = 0u;
    // 首个DWORD从4字节对齐的地址开始，skip是其中address之前的无效字节数
    const uint16_t skip   = address & 3u;
    const uint16_t dwords = (uint16_t)((skip + len + 3u) / 4u);
    UBaseType_t    key    = taskENTER_CRITICAL_FROM_ISR();

    // step1: 中止上一次访问，清空FIFO
    Lan9252_Write32(LAN9252_PRAM_RD_CMD, LAN9252_PRAM_CMD_ABORT);
    do
    {
        val = Lan9252_Read32(LAN9252_PRAM_RD_CMD);
    } while ((val & LAN9252_PRAM_CMD_BUSY) != 0u);

    // step2: 写地址和字节数，启动读，等全部DWORD进FIFO
    Lan9252_Write32(LAN9252_PRAM_RD_ADDR_LEN, ((uint32_t)len << 16) | address);
    Lan9252_Write32(LAN9252_PRAM_RD_CMD, LAN9252_PRAM_CMD_BUSY);
    do
    {
        val = Lan9252_Read32(LAN9252_PRAM_RD_CMD);
    } while (((val >> 8) & 0x1Fu) < dwords);

    // step3: 一个CS内读空FIFO，先收到fifo[]再拷贝，不会写到buf以外
    data[0] = ESC_HW_CMD_FAST_READ;
    data[1] = (uint8_t)(LAN9252_PRAM_RD_FIFO >> 8);
    data[2] = (uint8_t)LAN9252_PRAM_RD_FIFO;
    data[3] = 0u;
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi1, data, 4u, ESC_HW_SPI_TIMEOUT_MS);
    (void)HAL_SPI_Receive(&hspi1, fifo, (uint16_t)(dwords * 4u), ESC_HW_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    memcpy(buf, &fifo[skip], len);

    taskEXIT_CRITICAL_FROM_ISR(key);
}

/**
*********************************************************************************************************
* @brief 写一块过程RAM
* @param len 须满足 (address & 3) + len <= ESC_HW_PRAM_BLOCK_SIZE
*********************************************************************************************************
*/
static void Esc_WritePram(uint16_t address, const void *buf, uint16_t len)
{
    uint8_t  data[3];
    uint8_t  fifo[ESC_HW_PRAM_BLOCK_SIZE] = {0u};
    uint32_t val                          = 0u;
    // address之前的无效字节补0，芯片按地址和字节数忽略它们
    const uint16_t skip   = address & 3u;
    const uint16_t dwords = (uint16_t)((skip + len + 3u) / 4u);
    UBaseType_t    key    = taskENTER_CRITICAL_FROM_ISR();

    memcpy(&fifo[skip], buf, len);

    // step1: 中止上一次访问，清空FIFO
    Lan9252_Write32(LAN9252_PRAM_WR_CMD, LAN9252_PRAM_CMD_ABORT);
    do
    {
        val = Lan9252_Read32(LAN9252_PRAM_WR_CMD);
    } while ((val & LAN9252_PRAM_CMD_BUSY) != 0u);

    // step2: 写地址和字节数，启动写，等FIFO空位足够
    Lan9252_Write32(LAN9252_PRAM_WR_ADDR_LEN, ((uint32_t)len << 16) | address);
    Lan9252_Write32(LAN9252_PRAM_WR_CMD, LAN9252_PRAM_CMD_BUSY);
    do
    {
        val = Lan9252_Read32(LAN9252_PRAM_WR_CMD);
    } while (((val >> 8) & 0x1Fu) < dwords);

    // step3: 一个CS内写满全部DWORD
    data[0] = ESC_HW_CMD_SERIAL_WRITE;
    data[1] = (uint8_t)(LAN9252_PRAM_WR_FIFO >> 8);
    data[2] = (uint8_t)LAN9252_PRAM_WR_FIFO;
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi1, data, 3u, ESC_HW_SPI_TIMEOUT_MS);
    (void)HAL_SPI_Transmit(&hspi1, fifo, (uint16_t)(dwords * 4u), ESC_HW_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);

    // step4: 等FIFO全部写进过程RAM，否则下一块开头的ABORT会丢掉没写完的数据
    do
    {
        val = Lan9252_Read32(LAN9252_PRAM_WR_CMD);
    } while ((val & LAN9252_PRAM_CMD_BUSY) != 0u);

    taskEXIT_CRITICAL_FROM_ISR(key);
}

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
    uint8_t *dst  = buf;
    uint16_t size = 0u;

    while (len > 0u)
    {
        if (address >= ESC_HW_PRAM_START)
        {
            // 过程RAM：每块最多8个DWORD
            size = (uint16_t)(ESC_HW_PRAM_BLOCK_SIZE - (address & 3u));
            if (size > len)
            {
                size = len;
            }
            Esc_ReadPram(address, dst, size);
        }
        else
        {
            // ESC寄存器：每次1/2/4字节，地址须按字节数对齐
            size = 4u;
            if (((address & 3u) != 0u) || (len < 4u))
            {
                size = 2u;
            }
            if (((address & 1u) != 0u) || (len < 2u))
            {
                size = 1u;
            }
            Esc_ReadCsr(address, dst, size);
        }

        address = (uint16_t)(address + size);
        dst     = dst + size;
        len     = (uint16_t)(len - size);
    }

    // 模拟ET1100：每次读写都带回AL事件
    uint32_t al_event = 0u;
    Esc_ReadCsr(ESCREG_ALEVENT, &al_event, 4u);
    ESCvar.ALevent = etohl(al_event);
}

/**
*********************************************************************************************************
* @brief SOES写ESC寄存器或过程RAM，分块和临界区同ESC_read
*********************************************************************************************************
*/
void ESC_write(uint16_t address, void *buf, uint16_t len)
{
    const uint8_t *src  = buf;
    uint16_t       size = 0u;

    while (len > 0u)
    {
        if (address >= ESC_HW_PRAM_START)
        {
            // 过程RAM：每块最多8个DWORD
            size = (uint16_t)(ESC_HW_PRAM_BLOCK_SIZE - (address & 3u));
            if (size > len)
            {
                size = len;
            }
            Esc_WritePram(address, src, size);
        }
        else
        {
            // ESC寄存器：每次1/2/4字节，地址须按字节数对齐
            size = 4u;
            if (((address & 3u) != 0u) || (len < 4u))
            {
                size = 2u;
            }
            if (((address & 1u) != 0u) || (len < 2u))
            {
                size = 1u;
            }
            Esc_WriteCsr(address, src, size);
        }

        address = (uint16_t)(address + size);
        src     = src + size;
        len     = (uint16_t)(len - size);
    }

    // 模拟ET1100：每次读写都带回AL事件
    uint32_t al_event = 0u;
    Esc_ReadCsr(ESCREG_ALEVENT, &al_event, 4u);
    ESCvar.ALevent = etohl(al_event);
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
    // step1: 用RST#复位，MCU单独重启时LAN9252还留着上次的状态
    HAL_GPIO_WritePin(Ethercat_SPI_CS_GPIO_Port, Ethercat_SPI_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_RESET);
    osDelay(pdMS_TO_TICKS(APP_ESC_RESET_PULSE_MS));
    HAL_GPIO_WritePin(Ethercat_RST_GPIO_Port, Ethercat_RST_Pin, GPIO_PIN_SET);
    osDelay(pdMS_TO_TICKS(APP_ESC_RESET_WAIT_MS));

    // step2: 等BYTE_TEST读对，再等READY置位，BYTE_TEST不对时读到的READY没有意义
    const uint32_t start = HAL_GetTick();
    while (Lan9252_Read32(LAN9252_BYTE_TEST) != LAN9252_BYTE_TEST_VALUE)
    {
        if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
        {
            return ERR_TIMEOUT;
        }
        osDelay(pdMS_TO_TICKS(1));
    }
    while ((Lan9252_Read32(LAN9252_HW_CFG) & LAN9252_HW_CFG_READY) == 0u)
    {
        if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
        {
            return ERR_TIMEOUT;
        }
        osDelay(pdMS_TO_TICKS(1));
    }

    // step3: 先屏蔽全部AL事件再打开IRQ引脚；SM2由EscHw_InterruptEnable放行
    ESC_ALeventmaskwrite(0u);
    Lan9252_Write32(LAN9252_IRQ_CFG, LAN9252_IRQ_CFG_IRQ_EN | LAN9252_IRQ_CFG_PUSH_PULL);
    Lan9252_Write32(LAN9252_INT_EN, LAN9252_INT_EN_ECAT);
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
