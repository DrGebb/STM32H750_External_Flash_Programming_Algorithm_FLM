 * @note    Based on the Arm CMSIS flash programming algorithm template.
 *          Modified by DrGebb, 2026. This is an altered version.
/**
 * @file    FlashPrg.c
 * @brief   Flash Programming Functions for Puya PY25Q64HA on STM32H750 (QUADSPI).
 * @details Bare-metal, position-independent (ROPI/RWPI) CMSIS FlashOS algorithm
 *          without HAL, LL, or libc dependencies.
 */

#include "FlashOS.h"
#include "stm32h7xx.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @name Hardware Configuration
 * @brief HSI = 64 MHz -> QUADSPI CLK = 32 MHz, Quad-SPI SDR (1-1-4 write / 1-4-4 read).
 * @note  Pins: PD11=IO0 (AF9), PD12=IO1 (AF9), PE2=IO2 (AF9), PD13=IO3 (AF9),
 *              PB2=CLK (AF9), PB6=BK1_NCS (AF10).
 * @{
 */
#define FLM_FLASH_BASE          0x90000000UL    /**< Memory-mapped base address of QUADSPI Bank 1 */
#define FLM_FLASH_SIZE          0x00800000UL    /**< Total flash size in bytes (8 MB / 64 Mbit) */
#define FLM_PAGE_SIZE           256UL           /**< Physical flash page size in bytes */
#define FLM_SECTOR_SIZE         4096UL          /**< Smallest erasable sector size in bytes (4 KB) */

#define FLM_QSPI_PRESCALER      1U              /**< Clock divider: 64 MHz / (1 + 1) = 32.0 MHz */
#define FLM_QSPI_FSIZE          22U             /**< Flash size field: 2^(22 + 1) = 8 MB */
#define FLM_QSPI_CSHT           2U              /**< CS high time: 3 cycles = 93.75 ns (> 30 ns tSHSL) */
#define FLM_4READ_DCYC          4U              /**< Dummy cycles for 0xEB when CR.DC = 0: 4 dummy + 2 alt (0xFF) = 6 */

#define FLM_TIMEOUT_LOOPS       2000000UL       /**< General polling timeout loop count */
#define FLM_SECTOR_ERASE_LOOPS  20000000UL      /**< 4 KB sector erase polling timeout loop count */
#define FLM_CHIP_ERASE_LOOPS    0x40000000UL    /**< Chip erase polling timeout (> 40 s max tCE at 64 MHz CPU) */
/** @} */

/**
 * @name QUADSPI CCR Field Values
 * @{
 */
#define CCR_MODE_NONE           0x0U            /**< Phase skipped */
#define CCR_MODE_1LINE          0x1U            /**< Single-line mode (SO/SI) */
#define CCR_MODE_4LINES         0x3U            /**< Quad-line mode (IO0..IO3) */
#define CCR_ADSIZE_24B          0x2U            /**< 24-bit address size */
#define CCR_ABSIZE_8B           0x0U            /**< 8-bit alternate byte size */
#define CCR_FMODE_IWRITE        0x0U            /**< Indirect-write functional mode */
#define CCR_FMODE_IREAD         0x1U            /**< Indirect-read functional mode */
#define CCR_FMODE_APOLL         0x2U            /**< Automatic status-polling functional mode */
#define CCR_FMODE_MMAP          0x3U            /**< Memory-mapped functional mode */
/** @} */

/**
 * @name PY25Q64HA SPI/QPI Command Opcodes
 * @{
 */
#define CMD_RDSR                0x05U           /**< Read Status Register (S7..S0) */
#define CMD_WREN                0x06U           /**< Write Enable */
#define CMD_SE_4K               0x20U           /**< 4 KB Sector Erase */
#define CMD_WRSR1               0x31U           /**< Write Status Register-1 (S15..S8) */
#define CMD_QPP                 0x32U           /**< Quad Page Program (1-1-4) */
#define CMD_RDSR1               0x35U           /**< Read Status Register-1 (S15..S8) */
#define CMD_RSTEN               0x66U           /**< Reset Enable */
#define CMD_RST                 0x99U           /**< Reset Device */
#define CMD_RDID                0x9FU           /**< Read JEDEC Identification */
#define CMD_CE                  0xC7U           /**< Chip Erase */
#define CMD_4READ               0xEBU           /**< Quad I/O Fast Read (1-4-4) */
#define CMD_RELEASE_ENH_QPI     0xFFU           /**< Release Continuous Read / Disable QPI */
/** @} */

/* ============================================================================
 * Low-level hardware (without HAL, LL, and libc; ROPI/RWPI safe)
 * ============================================================================ */

/**
 * @brief Execute a busy-wait delay loop.
 * @param[in] count Number of loop iterations to wait.
 */
static void FLM_DelayCycles(volatile uint32_t count)
{
    while (count > 0UL)
    {
        count--;
        __NOP();
    }
}

/**
 * @brief Configure a GPIO pin for Alternate Function Push-Pull mode.
 * @param[in,out] port    Pointer to GPIO peripheral instance (e.g., GPIOB).
 * @param[in]     pin_num Pin index (0..15).
 * @param[in]     af      Alternate function number (0..15).
 * @param[in]     speed   Output speed setting (0..3).
 * @param[in]     pull    Pull-up/pull-down setting (0=None, 1=PU, 2=PD).
 */
static void FLM_GPIO_ConfigAF(GPIO_TypeDef *port, uint32_t pin_num,
                              uint32_t af, uint32_t speed, uint32_t pull)
{
    const uint32_t pos2    = pin_num * 2U;
    const uint32_t afr_idx = pin_num >> 3U;
    const uint32_t afr_pos = (pin_num & 7U) * 4U;

    port->MODER        = (port->MODER & ~(3UL << pos2)) | (2UL << pos2);
    port->OTYPER      &= ~(1UL << pin_num);
    port->OSPEEDR      = (port->OSPEEDR & ~(3UL << pos2)) | ((speed & 3UL) << pos2);
    port->PUPDR        = (port->PUPDR & ~(3UL << pos2)) | ((pull & 3UL) << pos2);
    port->AFR[afr_idx] = (port->AFR[afr_idx] & ~(0xFUL << afr_pos)) | ((af & 0xFUL) << afr_pos);
}

/**
 * @brief Switch system and QUADSPI kernel clocks deterministically to 64 MHz HSI.
 * @note  Follows RM0433 glitch-free clock mux requirements by switching QSPISEL
 *        to rcc_hclk3 while any previously active PLLs are still running.
 */
static void FLM_Clock_Init_HSI_64MHz(void)
{
    /* 1. Enable HSI */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}

    /* 2. Switch SYSCLK to HSI (SW = 000) */
    RCC->CFGR &= ~RCC_CFGR_SW_Msk;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0U) {}

    /* 3. Switch QSPISEL to rcc_hclk3 (00) BEFORE disabling PLLs (RM0433 requirement) */
    RCC->D1CCIPR &= ~RCC_D1CCIPR_QSPISEL_Msk;
    (void)RCC->D1CCIPR;

    /* 4. Disable PLL1/2/3 */
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON);
    while ((RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)) != 0U) {}

    /* 5. Set HSIDIV = /1 (64 MHz) and D1 domain prescalers = /1 */
    RCC->CR &= ~RCC_CR_HSIDIV_Msk;
    while ((RCC->CR & RCC_CR_HSIDIVF) == 0U) {}

    RCC->D1CFGR = 0U;
    (void)RCC->D1CFGR;
}

/**
 * @brief Wait until the QUADSPI BUSY flag clears.
 * @param[in] loops Maximum polling iterations.
 * @return true if BUSY cleared within timeout, false on timeout.
 */
static bool FLM_WaitNotBusy(uint32_t loops)
{
    while ((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U)
    {
        if (--loops == 0U)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Abort any ongoing QUADSPI operation and clear status flags.
 */
static void FLM_RecoverAbort(void)
{
    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    if (((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U) ||
        ((QUADSPI->CCR & QUADSPI_CCR_FMODE_Msk) == ((uint32_t)CCR_FMODE_MMAP << QUADSPI_CCR_FMODE_Pos)))
    {
        QUADSPI->CR |= QUADSPI_CR_ABORT;
        uint32_t loops = FLM_TIMEOUT_LOOPS;
        while ((((QUADSPI->CR & QUADSPI_CR_ABORT) != 0U) || ((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U)) &&
               (loops > 0U))
        {
            loops--;
        }
        QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
        QUADSPI->CCR = 0U;
    }
}

/**
 * @brief Ensure QUADSPI is out of Memory-Mapped mode and ready for Indirect commands.
 * @return true on success, false on timeout.
 */
static bool FLM_EnsureIndirect(void)
{
    if ((QUADSPI->CCR & QUADSPI_CCR_FMODE_Msk) == ((uint32_t)CCR_FMODE_MMAP << QUADSPI_CCR_FMODE_Pos))
    {
        __DSB();
        QUADSPI->CR |= QUADSPI_CR_ABORT;
        uint32_t loops = FLM_TIMEOUT_LOOPS;
        while (((QUADSPI->CR & QUADSPI_CR_ABORT) != 0U) || ((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U))
        {
            if (--loops == 0U)
            {
                return false;
            }
        }
        QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
        QUADSPI->CCR = 0U;
        __DSB();
    }
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

/**
 * @brief Switch QUADSPI into Memory-Mapped read mode using 0xEB (1-4-4 SDR).
 * @return true on success, false if controller remained busy.
 */
static bool FLM_EnsureMemoryMapped(void)
{
    if ((QUADSPI->CCR & QUADSPI_CCR_FMODE_Msk) == ((uint32_t)CCR_FMODE_MMAP << QUADSPI_CCR_FMODE_Pos))
    {
        return true;
    }
    if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS))
    {
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    QUADSPI->ABR = 0xFFUL;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_MMAP  << QUADSPI_CCR_FMODE_Pos)  |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_DMODE_Pos)  |
                   ((uint32_t)FLM_4READ_DCYC  << QUADSPI_CCR_DCYC_Pos)   |
                   ((uint32_t)CCR_ABSIZE_8B   << QUADSPI_CCR_ABSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_ABMODE_Pos) |
                   ((uint32_t)CCR_ADSIZE_24B  << QUADSPI_CCR_ADSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_ADMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_IMODE_Pos)  |
                   ((uint32_t)CMD_4READ       << QUADSPI_CCR_INSTRUCTION_Pos);
    __DSB();
    __ISB();
    return true;
}

/**
 * @brief Wait for Transfer Complete (TCF) and verify no Transfer Error (TEF) occurred.
 * @return true on success, false on transfer error or timeout.
 */
static bool FLM_WaitTC(void)
{
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while ((QUADSPI->SR & (QUADSPI_SR_TCF | QUADSPI_SR_TEF)) == 0U)
    {
        if (--timeout == 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
    }
    if ((QUADSPI->SR & QUADSPI_SR_TEF) != 0U)
    {
        FLM_RecoverAbort();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

/**
 * @brief Execute a command without a data phase in Indirect-Write mode.
 * @param[in] cmd      8-bit flash instruction opcode.
 * @param[in] imode    Instruction line mode (CCR_MODE_1LINE or CCR_MODE_4LINES).
 * @param[in] has_addr True to transmit a 24-bit address phase, false to skip address.
 * @param[in] addr     24-bit flash address (used when has_addr is true).
 * @return true on success, false on error or timeout.
 */
static bool FLM_ExecNoData(uint8_t cmd, uint8_t imode, bool has_addr, uint32_t addr)
{
    if (!FLM_EnsureIndirect())
    {
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;

    uint32_t ccr = ((uint32_t)CCR_FMODE_IWRITE << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE    << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)imode            << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    if (has_addr)
    {
        ccr |= ((uint32_t)CCR_ADSIZE_24B << QUADSPI_CCR_ADSIZE_Pos) |
               ((uint32_t)CCR_MODE_1LINE << QUADSPI_CCR_ADMODE_Pos);
        QUADSPI->CCR = ccr;
        QUADSPI->AR  = addr;
    }
    else
    {
        ccr |= ((uint32_t)CCR_MODE_NONE << QUADSPI_CCR_ADMODE_Pos);
        QUADSPI->CCR = ccr;
    }

    return FLM_WaitTC();
}

/**
 * @brief Read a flash register or ID in 1-0-1 Indirect-Read mode.
 * @param[in]  cmd 8-bit register read instruction opcode.
 * @param[out] buf Destination buffer for received bytes.
 * @param[in]  len Number of bytes to read.
 * @return true on success, false on error or timeout.
 */
static bool FLM_ReadReg(uint8_t cmd, uint8_t *buf, uint32_t len)
{
    if (!FLM_EnsureIndirect())
    {
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = len - 1U;
    QUADSPI->CCR = ((uint32_t)CCR_FMODE_IREAD << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE   << QUADSPI_CCR_ADMODE_Pos)|
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)cmd             << QUADSPI_CCR_INSTRUCTION_Pos);

    uint32_t idx     = 0U;
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (idx < len)
    {
        const uint32_t sr = QUADSPI->SR;
        if ((sr & QUADSPI_SR_TEF) != 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
        if (((sr & QUADSPI_SR_FLEVEL_Msk) >> QUADSPI_SR_FLEVEL_Pos) > 0U)
        {
            buf[idx++] = *(__IO uint8_t *)&QUADSPI->DR;
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
    }

    return FLM_WaitTC();
}

/**
 * @brief Read data from flash in Indirect-Read mode using 0xEB (1-4-4 SDR).
 * @param[in]  addr 24-bit flash byte offset.
 * @param[out] buf  Destination buffer.
 * @param[in]  len  Number of bytes to read.
 * @return true on success, false on error or timeout.
 */
static bool FLM_Read4Lines(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (!FLM_EnsureIndirect())
    {
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = len - 1U;
    QUADSPI->ABR = 0xFFUL;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_IREAD << QUADSPI_CCR_FMODE_Pos)  |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_DMODE_Pos)  |
                   ((uint32_t)FLM_4READ_DCYC  << QUADSPI_CCR_DCYC_Pos)   |
                   ((uint32_t)CCR_ABSIZE_8B   << QUADSPI_CCR_ABSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_ABMODE_Pos) |
                   ((uint32_t)CCR_ADSIZE_24B  << QUADSPI_CCR_ADSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES << QUADSPI_CCR_ADMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_IMODE_Pos)  |
                   ((uint32_t)CMD_4READ       << QUADSPI_CCR_INSTRUCTION_Pos);

    QUADSPI->AR = addr;

    uint32_t idx     = 0U;
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (idx < len)
    {
        const uint32_t sr = QUADSPI->SR;
        if ((sr & QUADSPI_SR_TEF) != 0U)
        {
            FLM_RecoverAbort();
            return false;
        }

        const uint32_t flevel = (sr & QUADSPI_SR_FLEVEL_Msk) >> QUADSPI_SR_FLEVEL_Pos;
        if ((flevel >= 4U) && ((len - idx) >= 4U))
        {
            const uint32_t w = QUADSPI->DR;
            buf[idx++] = (uint8_t)(w);
            buf[idx++] = (uint8_t)(w >> 8);
            buf[idx++] = (uint8_t)(w >> 16);
            buf[idx++] = (uint8_t)(w >> 24);
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (flevel > 0U)
        {
            buf[idx++] = *(__IO uint8_t *)&QUADSPI->DR;
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
    }

    return FLM_WaitTC();
}

/**
 * @brief Write data bytes to flash in Indirect-Write mode.
 * @param[in] cmd      8-bit write instruction opcode (e.g., CMD_QPP or CMD_WRSR1).
 * @param[in] has_addr True to send a 24-bit address on 1 line, false for no address.
 * @param[in] addr     24-bit flash byte offset (used when has_addr is true).
 * @param[in] dmode    Data line mode (CCR_MODE_1LINE or CCR_MODE_4LINES).
 * @param[in] data     Pointer to source data buffer.
 * @param[in] len      Number of bytes to write.
 * @return true on success, false on error or timeout.
 */
static bool FLM_WriteData(uint8_t cmd, bool has_addr, uint32_t addr,
                          uint8_t dmode, const uint8_t *data, uint32_t len)
{
    if (!FLM_EnsureIndirect())
    {
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = len - 1U;

    uint32_t ccr = ((uint32_t)CCR_FMODE_IWRITE << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)dmode            << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE   << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    if (has_addr)
    {
        ccr |= ((uint32_t)CCR_ADSIZE_24B << QUADSPI_CCR_ADSIZE_Pos) |
               ((uint32_t)CCR_MODE_1LINE << QUADSPI_CCR_ADMODE_Pos);
        QUADSPI->CCR = ccr;
        QUADSPI->AR  = addr;
    }
    else
    {
        ccr |= ((uint32_t)CCR_MODE_NONE << QUADSPI_CCR_ADMODE_Pos);
        QUADSPI->CCR = ccr;
    }

    uint32_t idx     = 0U;
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (idx < len)
    {
        const uint32_t sr = QUADSPI->SR;
        if ((sr & QUADSPI_SR_TEF) != 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
        if ((sr & QUADSPI_SR_FTF) != 0U)
        {
            *(__IO uint8_t *)&QUADSPI->DR = data[idx++];
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
    }

    return FLM_WaitTC();
}

/**
 * @brief Wait until flash WIP bit clears using hardware Automatic Status-Polling.
 * @param[in] timeout_loops Maximum polling loop count.
 * @param[in] check_ep_fail True to also verify SR2 EP_FAIL (bit 2) is clear after completion.
 * @return true if ready and no error occurred, false on timeout, TEF, or EP_FAIL.
 */
static bool FLM_WaitFlashReady(uint32_t timeout_loops, bool check_ep_fail)
{
    if (!FLM_EnsureIndirect())
    {
        return false;
    }

    QUADSPI->FCR   = QUADSPI_FCR_CSMF | QUADSPI_FCR_CTEF;
    QUADSPI->PSMKR = 0x01U; /* WIP bit */
    QUADSPI->PSMAR = 0x00U; /* WIP == 0 */
    QUADSPI->PIR   = 0x20U; /* Every 32 CLK cycles (~1 us at 32 MHz) */
    QUADSPI->DLR   = 0U;    /* 1 byte */

    /* APMS and PMM can only be modified when BUSY == 0 */
    QUADSPI->CR = (QUADSPI->CR & ~QUADSPI_CR_PMM) | QUADSPI_CR_APMS;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_APOLL << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE   << QUADSPI_CCR_ADMODE_Pos)|
                   ((uint32_t)CCR_MODE_1LINE  << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)CMD_RDSR        << QUADSPI_CCR_INSTRUCTION_Pos);

    while ((QUADSPI->SR & (QUADSPI_SR_SMF | QUADSPI_SR_TEF)) == 0U)
    {
        if (--timeout_loops == 0U)
        {
            FLM_RecoverAbort();
            return false;
        }
    }

    if ((QUADSPI->SR & QUADSPI_SR_TEF) != 0U)
    {
        FLM_RecoverAbort();
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CSMF;
    if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS))
    {
        return false;
    }

    if (check_ep_fail)
    {
        uint8_t sr2 = 0U;
        if (!FLM_ReadReg(CMD_RDSR1, &sr2, 1U))
        {
            return false;
        }
        if ((sr2 & (1U << 2)) != 0U) /* EP_FAIL */
        {
            return false;
        }
    }

    return true;
}

/**
 * @brief Ensure the non-volatile Quad Enable (QE) bit in SR2 is set.
 * @return true if QE is enabled, false on communication or write failure.
 */
static bool FLM_EnsureQuadEnable(void)
{
    uint8_t sr2 = 0U;
    if (!FLM_ReadReg(CMD_RDSR1, &sr2, 1U))
    {
        return false;
    }
    if ((sr2 & (1U << 1)) != 0U)
    {
        return true;
    }

    if (!FLM_ExecNoData(CMD_WREN, CCR_MODE_1LINE, false, 0U))
    {
        return false;
    }

    const uint8_t val = (uint8_t)(sr2 | (1U << 1));
    if (!FLM_WriteData(CMD_WRSR1, false, 0U, CCR_MODE_1LINE, &val, 1U))
    {
        return false;
    }

    if (!FLM_WaitFlashReady(FLM_TIMEOUT_LOOPS, false))
    {
        return false;
    }

    if (!FLM_ReadReg(CMD_RDSR1, &sr2, 1U))
    {
        return false;
    }

    return ((sr2 & (1U << 1)) != 0U);
}

/* ============================================================================
 * Mandatory and optional CMSIS Flash Algorithm functions
 * ============================================================================ */

#if defined FLASH_MEM || defined FLASH_OTP

/**
 * @brief Initialize Flash Programming Functions.
 * @param[in] adr Device base address.
 * @param[in] clk Clock frequency in Hz (unused; internal HSI 64 MHz is forced).
 * @param[in] fnc Function code (1 = Erase, 2 = Program, 3 = Verify).
 * @return 0 on success, 1 on failure.
 */
int Init(unsigned long adr, unsigned long clk, unsigned long fnc)
{
    (void)adr;
    (void)clk;

    /* Guard against active MPU after hot-attach by the debugger */
    if ((MPU->CTRL & MPU_CTRL_ENABLE_Msk) != 0U)
    {
        MPU->CTRL = 0U;
        __DSB();
        __ISB();
    }

    FLM_Clock_Init_HSI_64MHz();

    /* Enable GPIOB, GPIOD, and GPIOE clocks (AHB4) */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    FLM_GPIO_ConfigAF(GPIOD, 11U,  9U, 3U, 0U); /* PD11: BK1_IO0 (AF9)  */
    FLM_GPIO_ConfigAF(GPIOD, 12U,  9U, 3U, 0U); /* PD12: BK1_IO1 (AF9)  */
    FLM_GPIO_ConfigAF(GPIOE,  2U,  9U, 3U, 0U); /* PE2:  BK1_IO2 (AF9)  */
    FLM_GPIO_ConfigAF(GPIOD, 13U,  9U, 3U, 0U); /* PD13: BK1_IO3 (AF9)  */
    FLM_GPIO_ConfigAF(GPIOB,  2U,  9U, 3U, 0U); /* PB2:  CLK     (AF9)  */
    FLM_GPIO_ConfigAF(GPIOB,  6U, 10U, 3U, 1U); /* PB6:  BK1_NCS (AF10) + PU */

    /* Enable and reset QUADSPI peripheral (AHB3) */
    RCC->AHB3ENR |= RCC_AHB3ENR_QSPIEN;
    (void)RCC->AHB3ENR;

    RCC->AHB3RSTR |= RCC_AHB3RSTR_QSPIRST;
    __DSB();
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_QSPIRST;
    __DSB();

    QUADSPI->CR = 0U;
    if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS))
    {
        return 1;
    }

    QUADSPI->DCR = ((uint32_t)FLM_QSPI_FSIZE << QUADSPI_DCR_FSIZE_Pos) |
                   ((uint32_t)FLM_QSPI_CSHT  << QUADSPI_DCR_CSHT_Pos);

    QUADSPI->CR  = ((uint32_t)FLM_QSPI_PRESCALER << QUADSPI_CR_PRESCALER_Pos) |
                   QUADSPI_CR_SSHIFT;

    QUADSPI->FCR = QUADSPI_FCR_CTOF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->CR |= QUADSPI_CR_EN;
    __DSB();

    /* Recover flash from QPI/SIOO state and issue Software Reset (66h + 99h) */
    (void)FLM_ExecNoData(CMD_RELEASE_ENH_QPI, CCR_MODE_4LINES, false, 0U);
    if (!FLM_ExecNoData(CMD_RSTEN, CCR_MODE_1LINE, false, 0U)) { return 1; }
    if (!FLM_ExecNoData(CMD_RST,   CCR_MODE_1LINE, false, 0U)) { return 1; }
    FLM_DelayCycles(2000UL); /* ~50-60 us > 30 us tREADY at 64 MHz */

    /* Verify JEDEC Manufacturer ID (0x85 = Puya) */
    uint8_t id[3] = { 0U, 0U, 0U };
    if (!FLM_ReadReg(CMD_RDID, id, 3U))
    {
        return 1;
    }
    if (id[0] != 0x85U)
    {
        return 1;
    }

    /* Ensure Quad Enable (QE = 1) for 0x32 (1-1-4) and 0xEB (1-4-4) */
    if (!FLM_EnsureQuadEnable())
    {
        return 1;
    }

    /* fnc == 3 (Verify): switch immediately to Memory-Mapped mode */
    if (fnc == 3UL)
    {
        if (!FLM_EnsureMemoryMapped())
        {
            return 1;
        }
    }

    return 0;
}

/**
 * @brief De-initialize Flash Programming Functions.
 * @param[in] fnc Function code (1 = Erase, 2 = Program, 3 = Verify).
 * @return 0 on success, 1 on failure.
 */
int UnInit(unsigned long fnc)
{
    (void)fnc;
    (void)FLM_EnsureIndirect();
    QUADSPI->CR &= ~QUADSPI_CR_EN;
    return 0;
}

/**
 * @brief Erase the entire external Flash memory chip.
 * @return 0 on success, 1 on failure.
 */
int EraseChip(void)
{
    if (!FLM_ExecNoData(CMD_WREN, CCR_MODE_1LINE, false, 0U)) { return 1; }
    if (!FLM_ExecNoData(CMD_CE,   CCR_MODE_1LINE, false, 0U)) { return 1; }
    if (!FLM_WaitFlashReady(FLM_CHIP_ERASE_LOOPS, true))      { return 1; }
    return 0;
}

/**
 * @brief Erase a 4 KB sector in external Flash memory.
 * @param[in] adr Memory-mapped sector address (0x90000000..0x907FFFFF).
 * @return 0 on success, 1 on failure.
 */
int EraseSector(unsigned long adr)
{
    if (adr < FLM_FLASH_BASE)
    {
        return 1;
    }
    const uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    if (offset >= FLM_FLASH_SIZE)
    {
        return 1;
    }

    if (!FLM_ExecNoData(CMD_WREN,  CCR_MODE_1LINE, false, 0U))                          { return 1; }
    if (!FLM_ExecNoData(CMD_SE_4K, CCR_MODE_1LINE, true, offset & ~(FLM_SECTOR_SIZE - 1UL))) { return 1; }
    if (!FLM_WaitFlashReady(FLM_SECTOR_ERASE_LOOPS, true))                              { return 1; }
    return 0;
}

/**
 * @brief Program data into external Flash memory (split internally into 256-byte pages).
 * @param[in] adr Memory-mapped start address (0x90000000..0x907FFFFF).
 * @param[in] sz  Number of bytes to program.
 * @param[in] buf Pointer to source data buffer.
 * @return 0 on success, 1 on failure.
 */
int ProgramPage(unsigned long adr, unsigned long sz, unsigned char *buf)
{
    if ((adr < FLM_FLASH_BASE) || (buf == (unsigned char *)0) || (sz == 0UL))
    {
        return 1;
    }
    uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    uint32_t len    = (uint32_t)sz;
    if ((offset + len) > FLM_FLASH_SIZE)
    {
        return 1;
    }

    const uint8_t *src = (const uint8_t *)buf;
    while (len > 0U)
    {
        const uint32_t page_rem = FLM_PAGE_SIZE - (offset & (FLM_PAGE_SIZE - 1UL));
        const uint32_t chunk    = (len < page_rem) ? len : page_rem;

        if (!FLM_ExecNoData(CMD_WREN, CCR_MODE_1LINE, false, 0U))              { return 1; }
        if (!FLM_WriteData(CMD_QPP, true, offset, CCR_MODE_4LINES, src, chunk)) { return 1; }
        if (!FLM_WaitFlashReady(FLM_TIMEOUT_LOOPS, true))                      { return 1; }

        offset += chunk;
        src    += chunk;
        len    -= chunk;
    }

    return 0;
}

/**
 * @brief Check whether a Flash memory range matches a constant fill pattern.
 * @param[in] adr Memory-mapped start address (0x90000000..0x907FFFFF).
 * @param[in] sz  Number of bytes to check.
 * @param[in] pat Expected erased byte pattern (typically 0xFF).
 * @return 0 if all bytes match pat, 1 on mismatch or error.
 */
int BlankCheck(unsigned long adr, unsigned long sz, unsigned char pat)
{
    if (adr < FLM_FLASH_BASE)
    {
        return 1;
    }
    uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    uint32_t len    = (uint32_t)sz;
    if ((offset + len) > FLM_FLASH_SIZE)
    {
        return 1;
    }

    uint8_t tmp[64];
    while (len > 0U)
    {
        const uint32_t chunk = (len > (uint32_t)sizeof(tmp)) ? (uint32_t)sizeof(tmp) : len;
        if (!FLM_Read4Lines(offset, tmp, chunk))
        {
            return 1;
        }
        for (uint32_t i = 0U; i < chunk; i++)
        {
            if (tmp[i] != pat)
            {
                return 1;
            }
        }
        offset += chunk;
        len    -= chunk;
    }

    return 0;
}

/**
 * @brief Verify programmed Flash contents against a reference buffer in Memory-Mapped mode.
 * @param[in] adr Memory-mapped start address (0x90000000..0x907FFFFF).
 * @param[in] sz  Number of bytes to verify.
 * @param[in] buf Pointer to expected reference data buffer.
 * @return (adr + sz) on full match, or the failing address on mismatch/error.
 */
unsigned long Verify(unsigned long adr, unsigned long sz, unsigned char *buf)
{
    if ((adr < FLM_FLASH_BASE) || (buf == (unsigned char *)0))
    {
        return adr;
    }
    if (((adr - FLM_FLASH_BASE) + sz) > FLM_FLASH_SIZE)
    {
        return adr;
    }

    if (!FLM_EnsureMemoryMapped())
    {
        return adr;
    }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        const uint32_t aligned_adr = (uint32_t)(adr & ~31UL);
        const int32_t  aligned_sz  = (int32_t)(sz + (adr & 31UL) + 31UL);
        SCB_InvalidateDCache_by_Addr((void *)aligned_adr, aligned_sz);
    }
#endif

    const volatile uint8_t *flash = (const volatile uint8_t *)adr;
    for (unsigned long i = 0UL; i < sz; i++)
    {
        if (flash[i] != buf[i])
        {
            return (adr + i);
        }
    }

    return (adr + sz);
}

#endif /* FLASH_MEM || FLASH_OTP */
