/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * Middlewares/SOES-3.2.1/LICENSE for full license information.
 */

/**
 * @file    esc_hw_lan9252.c
 * @brief   SOES hardware layer: Microchip LAN9252 on STM32F407 SPI1.
 *
 * Derived from the SOES raspberrypi-lan9252 port, reworked for the STM32:
 *  - register-level SPI (8-bit, mode 0) with a software chip select;
 *  - RST# pin reset (the original wrote RESET_CTL with the two reset bits
 *    AND-ed together, i.e. 0, so it never reset the chip);
 *  - no heap; process RAM reads never write past the caller's buffer;
 *  - every busy-poll is bounded by a timeout (counted in lan9252_info());
 *  - every ESC_read()/ESC_write() is atomic with respect to the EtherCAT
 *    interrupts (SPI is shared by the main loop and the EXTI handlers).
 *
 * LAN9252 access model (datasheet DS00001909):
 *  - System registers (BYTE_TEST, HW_CFG, ...) are read/written directly
 *    with the SPI READ (0x03) / WRITE (0x02) instructions, 32 bits at a time.
 *  - EtherCAT core registers (< 0x1000) go through ECAT_CSR_DATA/CMD,
 *    1, 2 or 4 bytes per command, naturally aligned.
 *  - Process RAM (>= 0x1000: mailboxes, PDOs) goes through the PRAM read /
 *    write FIFOs.
 */
#include <string.h>

#include "esc.h"
#include "esc_hw.h"

#include "app_config.h"
#include "bsp.h"
#include "main.h"

/* ---- SPI instructions --------------------------------------------------- */
#define LAN_CMD_WRITE               0x02U
#define LAN_CMD_READ                0x03U   /* <= 30 MHz SCK, no dummy byte */

/* ---- System registers --------------------------------------------------- */
#define LAN_REG_PRAM_RD_FIFO        0x0000U
#define LAN_REG_PRAM_WR_FIFO        0x0020U
#define LAN_REG_ID_REV              0x0050U
#define LAN_REG_IRQ_CFG             0x0054U
#define LAN_REG_INT_EN              0x005CU
#define LAN_REG_BYTE_TEST           0x0064U
#define LAN_REG_HW_CFG              0x0074U
#define LAN_REG_ECAT_CSR_DATA       0x0300U
#define LAN_REG_ECAT_CSR_CMD        0x0304U
#define LAN_REG_PRAM_RD_ADDR_LEN    0x0308U
#define LAN_REG_PRAM_RD_CMD         0x030CU
#define LAN_REG_PRAM_WR_ADDR_LEN    0x0310U
#define LAN_REG_PRAM_WR_CMD         0x0314U

#define LAN_BYTE_TEST_VALUE         0x87654321UL
#define LAN_HW_CFG_READY            (1UL << 27)
#define LAN_IRQ_CFG_IRQ_EN          (1UL << 8)
#define LAN_IRQ_CFG_IRQ_TYPE_PP     (1UL << 0)   /* push-pull; POL bit 4 = 0: active low */
#define LAN_INT_EN_ECAT_EV          (1UL << 0)

#define LAN_CSR_CMD_BUSY            (1UL << 31)
#define LAN_CSR_CMD_READ            (1UL << 30)
#define LAN_CSR_CMD_SIZE(n)         ((uint32_t)(n) << 16)

#define LAN_PRAM_CMD_BUSY           (1UL << 31)
#define LAN_PRAM_CMD_ABORT          (1UL << 30)
#define LAN_PRAM_CMD_AVAIL          (1UL << 0)
#define LAN_PRAM_CMD_CNT(v)         (((v) >> 8) & 0x1FU)

/* Each PRAM FIFO is aliased over 8 DWORD addresses (RD 0x000-0x01C,
 * WR 0x020-0x03C). Bursts stay inside that window, so they are correct
 * whether or not the SPI address auto-increments during a burst. */
#define LAN_PRAM_BURST_MAX_DWORDS   8U

#define ESC_PRAM_START              0x1000U

/* Minimum SCS# high time between two SPI transactions, in core cycles */
#define LAN_CS_GAP_CYCLES           20U

static SPI_HandleTypeDef * s_hspi;
static lan9252_info_t s_info;
static uint32_t s_alevent_mask;          /* shadow of ESC register 0x0204 */
static uint32_t s_poll_timeout_cycles;

/* ======================================================================= */
/* SPI transport                                                           */
/* ======================================================================= */

static inline void cs_assert(void)
{
   Ethercat_SPI_CS_GPIO_Port->BSRR = (uint32_t)Ethercat_SPI_CS_Pin << 16U;
}

static inline void cs_release(void)
{
   Ethercat_SPI_CS_GPIO_Port->BSRR = Ethercat_SPI_CS_Pin;

   uint32_t start = bsp_cycles();
   while (!bsp_elapsed(start, LAN_CS_GAP_CYCLES))
   {
   }
}

/* Full-duplex transfer, one byte in flight at a time: an interrupt between
 * two bytes only stretches the clock, it can never overrun the receiver.
 * tx == NULL sends zeros, rx == NULL discards. tx and rx may alias. */
static void spi_xfer(const uint8_t * tx, uint8_t * rx, uint32_t len)
{
   SPI_TypeDef * spi = s_hspi->Instance;

   for (uint32_t i = 0U; i < len; i++)
   {
      while ((spi->SR & SPI_SR_TXE) == 0U)
      {
      }
      *(__IO uint8_t *)&spi->DR = (tx != NULL) ? tx[i] : 0x00U;

      while ((spi->SR & SPI_SR_RXNE) == 0U)
      {
      }
      uint8_t byte = *(__IO uint8_t *)&spi->DR;
      if (rx != NULL)
      {
         rx[i] = byte;
      }
   }

   while ((spi->SR & SPI_SR_BSY) != 0U)
   {
   }
}

static uint32_t lan_read32(uint16_t addr)
{
   uint8_t buf[7] = { LAN_CMD_READ, (uint8_t)(addr >> 8), (uint8_t)addr, 0U, 0U, 0U, 0U };

   cs_assert();
   spi_xfer(buf, buf, sizeof(buf));
   cs_release();

   return (uint32_t)buf[3] | ((uint32_t)buf[4] << 8) |
          ((uint32_t)buf[5] << 16) | ((uint32_t)buf[6] << 24);
}

static void lan_write32(uint16_t addr, uint32_t val)
{
   uint8_t buf[7] =
   {
      LAN_CMD_WRITE, (uint8_t)(addr >> 8), (uint8_t)addr,
      (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24)
   };

   cs_assert();
   spi_xfer(buf, NULL, sizeof(buf));
   cs_release();
}

/* Poll a register until all bits in 'mask' read 0. false on timeout. */
static bool lan_wait_clear(uint16_t reg, uint32_t mask)
{
   uint32_t start = bsp_cycles();

   while ((lan_read32(reg) & mask) != 0U)
   {
      if (bsp_elapsed(start, s_poll_timeout_cycles))
      {
         s_info.spi_timeouts++;
         return false;
      }
   }
   return true;
}

/* ======================================================================= */
/* EtherCAT core registers (indirect CSR access)                            */
/* ======================================================================= */

static void csr_read(uint16_t addr, uint8_t * dst, uint8_t len)
{
   uint32_t val = 0U;

   lan_write32(LAN_REG_ECAT_CSR_CMD,
               LAN_CSR_CMD_BUSY | LAN_CSR_CMD_READ | LAN_CSR_CMD_SIZE(len) | addr);
   if (lan_wait_clear(LAN_REG_ECAT_CSR_CMD, LAN_CSR_CMD_BUSY))
   {
      val = lan_read32(LAN_REG_ECAT_CSR_DATA);
   }
   memcpy(dst, &val, len);   /* data is right-aligned in CSR_DATA */
}

static void csr_write(uint16_t addr, const uint8_t * src, uint8_t len)
{
   uint32_t val = 0U;

   memcpy(&val, src, len);
   lan_write32(LAN_REG_ECAT_CSR_DATA, val);
   lan_write32(LAN_REG_ECAT_CSR_CMD,
               LAN_CSR_CMD_BUSY | LAN_CSR_CMD_SIZE(len) | addr);
   (void)lan_wait_clear(LAN_REG_ECAT_CSR_CMD, LAN_CSR_CMD_BUSY);
}

/* Largest access the CSR interface accepts at this address: 1, 2 or 4
 * bytes, naturally aligned (datasheet table "CSR address vs size"). */
static uint8_t csr_chunk(uint16_t addr, uint16_t len)
{
   if (((addr & 1U) != 0U) || (len == 1U))
   {
      return 1U;
   }
   if (((addr & 2U) != 0U) || (len < 4U))
   {
      return 2U;
   }
   return 4U;
}

/* ======================================================================= */
/* Process RAM (PRAM FIFOs)                                                */
/* ======================================================================= */

static bool pram_start(uint16_t cmd_reg, uint16_t addr_len_reg, uint16_t addr, uint16_t len)
{
   /* Abort anything left over (e.g. after a timeout) and wait until idle */
   lan_write32(cmd_reg, LAN_PRAM_CMD_ABORT);
   if (!lan_wait_clear(cmd_reg, LAN_PRAM_CMD_BUSY))
   {
      return false;
   }
   lan_write32(addr_len_reg, ((uint32_t)len << 16) | addr);
   lan_write32(cmd_reg, LAN_PRAM_CMD_BUSY);
   return true;
}

/* Wait for data (read FIFO) or space (write FIFO). Returns the number of
 * DWORDs available, 0 on timeout. */
static uint32_t pram_wait_avail(uint16_t cmd_reg)
{
   uint32_t start = bsp_cycles();

   for (;;)
   {
      uint32_t val = lan_read32(cmd_reg);
      if (((val & LAN_PRAM_CMD_AVAIL) != 0U) && (LAN_PRAM_CMD_CNT(val) > 0U))
      {
         return LAN_PRAM_CMD_CNT(val);
      }
      if (bsp_elapsed(start, s_poll_timeout_cycles))
      {
         s_info.spi_timeouts++;
         return 0U;
      }
   }
}

static void pram_read(uint16_t addr, uint8_t * dst, uint16_t len)
{
   static const uint8_t hdr[3] =
   {
      LAN_CMD_READ, (uint8_t)(LAN_REG_PRAM_RD_FIFO >> 8), (uint8_t)LAN_REG_PRAM_RD_FIFO
   };
   /* The first DWORD starts at addr & ~3: skip the bytes in front of addr */
   uint32_t skip = addr & 3U;
   uint32_t dwords = (skip + len + 3U) / 4U;
   uint16_t done = 0U;

   if (!pram_start(LAN_REG_PRAM_RD_CMD, LAN_REG_PRAM_RD_ADDR_LEN, addr, len))
   {
      memset(dst, 0, len);
      return;
   }

   while (dwords > 0U)
   {
      uint32_t n = pram_wait_avail(LAN_REG_PRAM_RD_CMD);
      if (n == 0U)
      {
         memset(&dst[done], 0, (size_t)(len - done));
         lan_write32(LAN_REG_PRAM_RD_CMD, LAN_PRAM_CMD_ABORT);
         return;
      }
      n = MIN(n, dwords);
      n = MIN(n, LAN_PRAM_BURST_MAX_DWORDS);

      cs_assert();
      spi_xfer(hdr, NULL, sizeof(hdr));
      for (uint32_t i = 0U; i < n; i++)
      {
         uint8_t dw[4];
         spi_xfer(NULL, dw, sizeof(dw));
         for (uint32_t b = skip; (b < 4U) && (done < len); b++)
         {
            dst[done++] = dw[b];
         }
         skip = 0U;
      }
      cs_release();

      dwords -= n;
   }
}

static void pram_write(uint16_t addr, const uint8_t * src, uint16_t len)
{
   static const uint8_t hdr[3] =
   {
      LAN_CMD_WRITE, (uint8_t)(LAN_REG_PRAM_WR_FIFO >> 8), (uint8_t)LAN_REG_PRAM_WR_FIFO
   };
   uint32_t skip = addr & 3U;
   uint32_t dwords = (skip + len + 3U) / 4U;
   uint16_t done = 0U;

   if (!pram_start(LAN_REG_PRAM_WR_CMD, LAN_REG_PRAM_WR_ADDR_LEN, addr, len))
   {
      return;
   }

   while (dwords > 0U)
   {
      uint32_t n = pram_wait_avail(LAN_REG_PRAM_WR_CMD);
      if (n == 0U)
      {
         lan_write32(LAN_REG_PRAM_WR_CMD, LAN_PRAM_CMD_ABORT);
         return;
      }
      n = MIN(n, dwords);
      n = MIN(n, LAN_PRAM_BURST_MAX_DWORDS);

      cs_assert();
      spi_xfer(hdr, NULL, sizeof(hdr));
      for (uint32_t i = 0U; i < n; i++)
      {
         uint8_t dw[4] = { 0U, 0U, 0U, 0U };
         for (uint32_t b = skip; (b < 4U) && (done < len); b++)
         {
            dw[b] = src[done++];
         }
         skip = 0U;
         spi_xfer(dw, NULL, sizeof(dw));
      }
      cs_release();

      dwords -= n;
   }

   /* Let the FIFO drain into process RAM before the next PRAM command,
    * which starts with an abort. */
   (void)lan_wait_clear(LAN_REG_PRAM_WR_CMD, LAN_PRAM_CMD_BUSY);
}

/* ======================================================================= */
/* SOES hardware interface                                                 */
/* ======================================================================= */

static void alevent_refresh(void)
{
   uint32_t ev;

   csr_read(ESCREG_ALEVENT, (uint8_t *)&ev, sizeof(ev));
   CC_ATOMIC_SET(ESCvar.ALevent, etohl(ev));
}

static void alevent_mask_write(void)
{
   uint32_t mask = htoel(s_alevent_mask);

   csr_write(ESCREG_ALEVENTMASK, (const uint8_t *)&mask, sizeof(mask));
}

/** ESC read function used by the slave stack.
 *
 * Like the ET1100, which returns the AL event register with every access,
 * ESCvar.ALevent is refreshed after each call; SOES relies on that.
 */
void ESC_read(uint16_t address, void * buf, uint16_t len)
{
   uint8_t * dst = buf;
   const bool is_alevent_read = (address == ESCREG_ALEVENT) && (len == 4U);
   uint32_t key;

   if (s_hspi == NULL)
   {
      memset(buf, 0, len);
      return;
   }

   key = bsp_irq_lock(APP_IRQ_PRIO_ESC);

   if (len > 0U)
   {
      if (address >= ESC_PRAM_START)
      {
         pram_read(address, dst, len);
      }
      else
      {
         while (len > 0U)
         {
            uint8_t n = csr_chunk(address, len);
            csr_read(address, dst, n);
            address += n;
            dst += n;
            len -= n;
         }
      }
   }

   if (is_alevent_read)
   {
      /* The caller just read the AL event register itself */
      uint32_t ev;
      memcpy(&ev, buf, sizeof(ev));
      CC_ATOMIC_SET(ESCvar.ALevent, etohl(ev));
   }
   else
   {
      alevent_refresh();
   }

   bsp_irq_unlock(key);
}

/** ESC write function used by the slave stack. */
void ESC_write(uint16_t address, void * buf, uint16_t len)
{
   const uint8_t * src = buf;
   uint32_t key;

   if (s_hspi == NULL)
   {
      return;
   }

   key = bsp_irq_lock(APP_IRQ_PRIO_ESC);

   if (len > 0U)
   {
      if (address >= ESC_PRAM_START)
      {
         pram_write(address, src, len);
      }
      else
      {
         while (len > 0U)
         {
            uint8_t n = csr_chunk(address, len);
            csr_write(address, src, n);
            address += n;
            src += n;
            len -= n;
         }
      }
   }

   alevent_refresh();

   bsp_irq_unlock(key);
}

/** Hardware reset through RST#. Busy-waits on the cycle counter, so it
 *  does not depend on SysTick. */
void ESC_reset(void)
{
   bsp_esc_reset_assert();
   bsp_delay_us(APP_ESC_RESET_PULSE_US);
   bsp_esc_reset_release();
   bsp_delay_us(APP_ESC_RESET_WAIT_US);
}

bool lan9252_hw_init(SPI_HandleTypeDef * hspi)
{
   uint32_t start;

   s_hspi = hspi;
   s_poll_timeout_cycles = bsp_us_to_cycles(APP_ESC_SPI_POLL_TIMEOUT_US);
   s_info.present = false;
   s_info.id_rev = 0U;

   /* MX_SPI1_Init() configured SPI1; HAL only sets SPE on its first own
    * transfer and this driver does not use HAL transfers. */
   __HAL_SPI_ENABLE(hspi);
   (void)hspi->Instance->DR;    /* drop stale RX data */
   (void)hspi->Instance->SR;
   cs_release();

   ESC_reset();

   /* SPI reachable: BYTE_TEST reads a fixed pattern once the chip is out
    * of reset. Only after that is HW_CFG.READY meaningful. */
   start = HAL_GetTick();
   while (lan_read32(LAN_REG_BYTE_TEST) != LAN_BYTE_TEST_VALUE)
   {
      if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
      {
         return false;
      }
      bsp_delay_us(100U);
   }
   while ((lan_read32(LAN_REG_HW_CFG) & LAN_HW_CFG_READY) == 0U)
   {
      if ((HAL_GetTick() - start) > APP_ESC_READY_TIMEOUT_MS)
      {
         return false;
      }
      bsp_delay_us(100U);
   }

   s_info.id_rev = lan_read32(LAN_REG_ID_REV);

   /* The AL event mask resets to "all events". Mask everything: the
    * IRQ pin must only report the events the EXTI handler clears (SM2/SM3,
    * watchdog); SOES enables them through ESC_interrupt_enable(). All
    * other events are polled by ecat_slv_poll(). */
   s_alevent_mask = 0U;
   alevent_mask_write();

   /* IRQ pin: push-pull, active low, enabled; source = EtherCAT events */
   lan_write32(LAN_REG_IRQ_CFG, LAN_IRQ_CFG_IRQ_EN | LAN_IRQ_CFG_IRQ_TYPE_PP);
   lan_write32(LAN_REG_INT_EN, LAN_INT_EN_ECAT_EV);

   s_info.present = true;
   return true;
}

/** Called by ecat_slv_init(). The chip is normally brought up earlier by
 *  lan9252_hw_init(); this only covers callers that skip that step. */
void ESC_init(const esc_cfg_t * config)
{
   if (!s_info.present && (config != NULL) && (config->user_arg != NULL))
   {
      (void)lan9252_hw_init((SPI_HandleTypeDef *)config->user_arg);
   }
}

const lan9252_info_t * lan9252_info(void)
{
   return &s_info;
}

bool lan9252_irq_asserted(void)
{
   return HAL_GPIO_ReadPin(Ethercat_IRQ_GPIO_Port, Ethercat_IRQ_Pin) == GPIO_PIN_RESET;
}

uint32_t lan9252_alevent_mask(void)
{
   return s_alevent_mask;
}

/** Enable interrupt sources on request of the stack (ESC_startinput()).
 *
 * SM2/SM3 go to the AL event mask (-> IRQ pin, EXTI0). SYNC0 has its own
 * pin (EXTI3) and is not mapped to the AL event register (ESC 0x0151
 * bit 3 = 0 in the ESI ConfigData), so it is switched at the NVIC.
 */
void ESC_interrupt_enable(uint32_t mask)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
   uint32_t events = mask & (ESCREG_ALEVENT_SM2 | ESCREG_ALEVENT_SM3);

   if ((events & ESCREG_ALEVENT_SM2) != 0U)
   {
      /* Process data watchdog only matters when there are outputs */
      events |= ESCREG_ALEVENT_WD;
   }
   s_alevent_mask |= events;
   alevent_mask_write();

   if ((mask & ESCREG_ALEVENT_DC_SYNC0) != 0U)
   {
      __HAL_GPIO_EXTI_CLEAR_IT(Ethercat_SYNC0_Pin);
      HAL_NVIC_ClearPendingIRQ(Ethercat_SYNC0_EXTI_IRQn);
      HAL_NVIC_EnableIRQ(Ethercat_SYNC0_EXTI_IRQn);
   }

   bsp_irq_unlock(key);
}

/** Disable interrupt sources on request of the stack (ESC_stopinput()). */
void ESC_interrupt_disable(uint32_t mask)
{
   uint32_t key = bsp_irq_lock(APP_IRQ_PRIO_ESC);
   uint32_t events = mask & (ESCREG_ALEVENT_SM2 | ESCREG_ALEVENT_SM3);

   if ((events & ESCREG_ALEVENT_SM2) != 0U)
   {
      events |= ESCREG_ALEVENT_WD;
   }
   s_alevent_mask &= ~events;
   alevent_mask_write();

   if ((mask & ESCREG_ALEVENT_DC_SYNC0) != 0U)
   {
      HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);
   }

   bsp_irq_unlock(key);
}
