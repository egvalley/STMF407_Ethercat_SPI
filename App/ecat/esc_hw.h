/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * Middlewares/SOES-3.2.1/LICENSE for full license information.
 */

/**
*********************************************************************************************************
* @file   : esc_hw.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : LAN9252的寄存器定义和初始化接口，位定义以手册DS00001909A为准，只写在这一处
*           实现由SOES的raspberrypi-lan9252移植改写而来，沿用SOES的许可证
*********************************************************************************************************
*/

#ifndef APP_ECAT_ESC_HW_H
#define APP_ECAT_ESC_HW_H

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/

#include <stdint.h>

#include "errorcode.h"

/**
*********************************************************************************************************
*                                 系统寄存器，SPI直接访问，固定32位小端
*********************************************************************************************************
*/
#define LAN9252_PRAM_RD_FIFO     0x0000u  // 过程RAM读FIFO，深16个DWORD
#define LAN9252_PRAM_WR_FIFO     0x0020u  // 过程RAM写FIFO，深16个DWORD
#define LAN9252_IRQ_CFG          0x0054u
#define LAN9252_INT_EN           0x005Cu
#define LAN9252_BYTE_TEST        0x0064u
#define LAN9252_HW_CFG           0x0074u
#define LAN9252_CSR_DATA         0x0300u
#define LAN9252_CSR_CMD          0x0304u
#define LAN9252_PRAM_RD_ADDR_LEN 0x0308u
#define LAN9252_PRAM_RD_CMD      0x030Cu
#define LAN9252_PRAM_WR_ADDR_LEN 0x0310u
#define LAN9252_PRAM_WR_CMD      0x0314u

// BYTE_TEST固定值，读对说明芯片已出复位且SPI通信正常
#define LAN9252_BYTE_TEST_VALUE 0x87654321u
// HW_CFG：READY，内部初始化完成
#define LAN9252_HW_CFG_READY (1u << 27)
// IRQ_CFG：IRQ引脚输出使能、推挽；极性位bit4写0，低有效；IRQ_INT只读，是内部中断线的实时状态
#define LAN9252_IRQ_CFG_IRQ_INT   (1u << 12)
#define LAN9252_IRQ_CFG_IRQ_EN    (1u << 8)
#define LAN9252_IRQ_CFG_PUSH_PULL (1u << 0)
// INT_EN：EtherCAT核的AL事件接到IRQ引脚
#define LAN9252_INT_EN_ECAT (1u << 0)

// CSR_CMD：[31]忙，写1启动、完成自清 [30]1读0写 [18:16]字节数1/2/4 [15:0]ESC寄存器地址，须按字节数对齐
#define LAN9252_CSR_CMD_BUSY (1u << 31)
#define LAN9252_CSR_CMD_READ (1u << 30)

// PRAM_xx_ADDR_LEN：[31:16]字节数 [15:0]起始地址
// PRAM_xx_CMD：[31]忙，写1启动、完成自清 [30]中止并清空FIFO [12:8]FIFO里可读/可写的DWORD数
#define LAN9252_PRAM_CMD_BUSY  (1u << 31)
#define LAN9252_PRAM_CMD_ABORT (1u << 30)

/**
*********************************************************************************************************
*                                    ESC寄存器里esc.h没有定义的位
*********************************************************************************************************
*/
#define ESC_DLSTATUS_EEPROM_LOADED 0x0001u  // 0x0110 bit0，EEPROM配置已加载，过程RAM可用
#define ESC_WDSTATUS_PD_ACTIVE     0x01u    // 0x0440 bit0，过程数据看门狗，0表示已超时

/**
*********************************************************************************************************
*                                             DATA TYPES
*********************************************************************************************************
*/

typedef struct EscHwMaster_ {
    // 访问超时或芯片无应答的累计次数，上报到0x2000:01
    volatile uint32_t timeout_cnt;
    // 读失败时交给SOES的填充字节，每次失败取反，原因见ESC_read
    uint8_t timeout_fill;
} EscHwMaster;

extern EscHwMaster esc_hw;

/**
*********************************************************************************************************
*                                         FUNCTION PROTOTYPES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 复位LAN9252并打开IRQ引脚，此时AL事件全部屏蔽
* @note  只在Freq1kHzTask里调用，等待期间让出CPU；调用前须关掉EXTI0
* @return ERR_TIMEOUT 芯片在SPI上无应答
*********************************************************************************************************
*/
ErrorCode EscHw_Init(void);

/**
*********************************************************************************************************
* @brief SOES进、出SAFEOP时回调，开关SM2事件和SYNC0中断
* @param mask ESCREG_ALEVENT_xxx
*********************************************************************************************************
*/
void EscHw_InterruptEnable(uint32_t mask);
void EscHw_InterruptDisable(uint32_t mask);

#endif /* APP_ECAT_ESC_HW_H */
