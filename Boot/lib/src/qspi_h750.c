/**
 * @file    qspi_h750.c
 * @brief   Register-level QUADSPI driver for Puya PY25Q64HA on STM32H750.
 */

#include "qspi_h750.h"

/* ============================================================================
 * PY25Q64HA command opcodes
 * ========================================================================== */
#define CMD_RDSR                0x05U
#define CMD_WREN                0x06U
#define CMD_RDCR                0x15U
#define CMD_SE_4K               0x20U
#define CMD_WRSR1               0x31U
#define CMD_QPP                 0x32U
#define CMD_RDSR1               0x35U
#define CMD_RUID                0x4BU
#define CMD_BE_32K              0x52U
#define CMD_RDSFDP              0x5AU
#define CMD_RSTEN               0x66U
#define CMD_REMS                0x90U
#define CMD_RST                 0x99U
#define CMD_RDID                0x9FU
#define CMD_CE                  0xC7U
#define CMD_BE_64K              0xD8U
#define CMD_4READ               0xEBU
#define CMD_DTR_4READ           0xEDU
#define CMD_RELEASE_ENH_QPI     0xFFU

/* ============================================================================
 * Register bits, protocol constants and SFDP offsets
 * ========================================================================== */
#define SR1_WIP                 (1U << 0)
#define SR1_WEL                 (1U << 1)
#define SR2_QE                  (1U << 1)
#define SR2_EP_FAIL             (1U << 2)
#define CR_DC                   (1U << 1)
#define CR_WPS                  (1U << 2)
#define CR_DRV_Pos              5U
#define CR_DRV_Msk              0x03U

/* Alternate-byte (M7-0) values for 0xEB / 0xED */
#define ALT_BYTE_NORMAL         0xFFUL  /* M[5:4] = 11: normal mode (no SIOO) */
#define ALT_BYTE_SIOO           0xA0UL  /* M[5:4] = 10: Continuous Read (SIOO) */
#define EXIT_SIOO_ADDR_8B       0x000000FFUL

/* Dummy cycle counts per PY25Q64HA datasheet (CR.DC = 0 vs CR.DC = 1) */
#define DCYC_SDR_4READ_DC0      4U      /* 4 dummy + 2 alt = 6 total (<= 104 MHz) */
#define DCYC_SDR_4READ_DC1      8U      /* 8 dummy + 2 alt = 10 total (<= 133 MHz) */
#define DCYC_DDR_4READ_DC0      7U      /* 7 dummy + 1 alt = 8 total (<= 80 MHz) */
#define DCYC_DDR_4READ_DC1      9U      /* 9 dummy + 1 alt = 10 total (<= 80 MHz) */
#define DCYC_RUID               8U
#define DCYC_SFDP               8U

/* SFDP (JESD216) layout constants */
#define SFDP_SIGNATURE          0x50444653UL    /* "SFDP" LE */
#define SFDP_HDR_BYTES          16U
#define SFDP_JEDEC_TBL_BYTES    36U
#define SFDP_JEDEC_PARAM_ID     0x00U
#define SFDP_MIN_JEDEC_DWORDS   9U
#define SFDP_DWORD1_4K_MASK     0x03U
#define SFDP_DWORD1_4K_4KB      0x01U
#define SFDP_DWORD1_DTR_BIT     (1U << 3)
#define SFDP_DWORD1_122_BIT     (1U << 4)
#define SFDP_DWORD1_144_BIT     (1U << 5)
#define SFDP_DWORD1_114_BIT     (1U << 6)
#define SFDP_DWORD2_MSB_MASK    0x80000000UL
#define SFDP_DWORD5_444_BIT     (1U << 4)

/* GPIO configuration constants */
#define GPIO_MODER_AF           2UL
#define GPIO_OSPEEDR_VHIGH      3UL
#define GPIO_PUPDR_NONE         0UL
#define GPIO_PUPDR_PU           1UL
#define GPIO_AF9_QUADSPI        9U
#define GPIO_AF10_QUADSPI       10U

/* QUADSPI_CCR field values */
#define CCR_MODE_NONE           0x0U
#define CCR_MODE_1LINE          0x1U
#define CCR_MODE_2LINES         0x2U
#define CCR_MODE_4LINES         0x3U

#define CCR_ADSIZE_8B           0x0U
#define CCR_ADSIZE_16B          0x1U
#define CCR_ADSIZE_24B          0x2U
#define CCR_ADSIZE_32B          0x3U

#define CCR_ABSIZE_8B           0x0U

#define CCR_FMODE_IWRITE        0x0U
#define CCR_FMODE_IREAD         0x1U
#define CCR_FMODE_MMAP          0x3U

/* Timeouts per PY25Q64HA datasheet (with margin) */
#define QSPI_TIMEOUT_LOOPS      1000000UL
#define RESET_READY_DELAY_US    50UL    /* tREADY max = 30 us */
#define POLL_STEP_US            50UL
#define POLLS_PER_MS            (1000UL / POLL_STEP_US)
#define TIMEOUT_WRSR_MS         30UL    /* tW max = 12 ms */
#define TIMEOUT_PP_MS           20UL    /* tPP max = 2.4 ms */
#define TIMEOUT_SE_4K_MS        500UL   /* tSE max = 150 ms */
#define TIMEOUT_BE_32K_MS       1500UL  /* tBE1 max = 600 ms */
#define TIMEOUT_BE_64K_MS       2500UL  /* tBE2 max = 1000 ms */
#define TIMEOUT_CE_MS           50000UL /* tCE max = 40000 ms */

/* ============================================================================
 * Module state
 * ========================================================================== */
PY25Q_Info_t g_py25q_info;
static uint8_t s_sdr_dummy_cycles = DCYC_SDR_4READ_DC0;
static uint8_t s_ddr_dummy_cycles = DCYC_DDR_4READ_DC0;

/* ============================================================================
 * Low-level helpers
 * ========================================================================== */

static void qspi_zero_mem(void *dst, uint32_t len)
{
    uint8_t *p = (uint8_t *)dst;
    for (uint32_t i = 0U; i < len; i++)
    {
        p[i] = 0U;
    }
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0])       |
           ((uint32_t)p[1] << 8)  |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void qspi_delay_us(uint32_t us)
{
    const uint32_t loops_per_us = (PY25Q_CFG_CPU_HZ / 1000000UL) / 4UL;
    volatile uint32_t cnt = us * ((loops_per_us > 0UL) ? loops_per_us : 1UL);
    while (cnt > 0UL)
    {
        cnt--;
        __NOP();
    }
}

static bool qspi_is_mmap(void)
{
    return ((QUADSPI->CCR & QUADSPI_CCR_FMODE_Msk) ==
            ((uint32_t)CCR_FMODE_MMAP << QUADSPI_CCR_FMODE_Pos));
}

static void qspi_gpio_config_pin(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pull)
{
    const uint32_t shift2    = pin * 2U;
    const uint32_t afr_idx   = pin >> 3U;
    const uint32_t afr_shift = (pin & 0x7U) * 4U;

    port->MODER        = (port->MODER & ~(0x3UL << shift2)) | (GPIO_MODER_AF << shift2);
    port->OTYPER      &= ~(1UL << pin);
    port->OSPEEDR      = (port->OSPEEDR & ~(0x3UL << shift2)) | (GPIO_OSPEEDR_VHIGH << shift2);
    port->PUPDR        = (port->PUPDR & ~(0x3UL << shift2)) | ((pull & 0x3UL) << shift2);
    port->AFR[afr_idx] = (port->AFR[afr_idx] & ~(0xFUL << afr_shift)) | ((af & 0xFUL) << afr_shift);
}

static void qspi_gpio_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    qspi_gpio_config_pin(GPIOD, 11U, GPIO_AF9_QUADSPI,  GPIO_PUPDR_NONE); /* BK1_IO0 */
    qspi_gpio_config_pin(GPIOD, 12U, GPIO_AF9_QUADSPI,  GPIO_PUPDR_NONE); /* BK1_IO1 */
    qspi_gpio_config_pin(GPIOE,  2U, GPIO_AF9_QUADSPI,  GPIO_PUPDR_NONE); /* BK1_IO2 */
    qspi_gpio_config_pin(GPIOD, 13U, GPIO_AF9_QUADSPI,  GPIO_PUPDR_NONE); /* BK1_IO3 */
    qspi_gpio_config_pin(GPIOB,  2U, GPIO_AF9_QUADSPI,  GPIO_PUPDR_NONE); /* CLK     */
    qspi_gpio_config_pin(GPIOB,  6U, GPIO_AF10_QUADSPI, GPIO_PUPDR_PU);   /* BK1_NCS */
}

static PY25Q_Status_t qspi_wait_not_busy(void)
{
    uint32_t timeout = QSPI_TIMEOUT_LOOPS;
    while ((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U)
    {
        if (--timeout == 0U)
        {
            return PY25Q_ERR_TIMEOUT;
        }
    }
    return PY25Q_OK;
}

static PY25Q_Status_t qspi_wait_tc(void)
{
    uint32_t timeout = QSPI_TIMEOUT_LOOPS;
    while ((QUADSPI->SR & (QUADSPI_SR_TCF | QUADSPI_SR_TEF)) == 0U)
    {
        if (--timeout == 0U)
        {
            return PY25Q_ERR_TIMEOUT;
        }
    }

    if ((QUADSPI->SR & QUADSPI_SR_TEF) != 0U)
    {
        QUADSPI->FCR = QUADSPI_FCR_CTEF | QUADSPI_FCR_CTCF;
        (void)qspi_wait_not_busy();
        return PY25Q_ERR_BUS;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    return qspi_wait_not_busy();
}

static PY25Q_Status_t qspi_cmd_nodata(uint8_t cmd, uint8_t imode)
{
    if (qspi_is_mmap())
    {
        return PY25Q_ERR_MODE;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_IWRITE << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE    << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE    << QUADSPI_CCR_ADMODE_Pos)|
                   ((uint32_t)imode            << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    return qspi_wait_tc();
}

static PY25Q_Status_t qspi_cmd_addr_nodata(uint8_t cmd, uint8_t imode, uint8_t admode,
                                           uint32_t addr, uint8_t adsize)
{
    if (qspi_is_mmap())
    {
        return PY25Q_ERR_MODE;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_IWRITE << QUADSPI_CCR_FMODE_Pos) |
                   ((uint32_t)CCR_MODE_NONE    << QUADSPI_CCR_DMODE_Pos) |
                   ((uint32_t)adsize           << QUADSPI_CCR_ADSIZE_Pos)|
                   ((uint32_t)admode           << QUADSPI_CCR_ADMODE_Pos)|
                   ((uint32_t)imode            << QUADSPI_CCR_IMODE_Pos) |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    QUADSPI->AR = addr;

    return qspi_wait_tc();
}

static PY25Q_Status_t qspi_cmd_read_ex(uint32_t ccr_extra_flags,
                                       uint8_t cmd,
                                       uint8_t imode,
                                       uint8_t admode,
                                       uint32_t addr,
                                       uint8_t adsize,
                                       uint8_t abmode,
                                       uint32_t alt_bytes,
                                       uint8_t absize,
                                       uint8_t dcyc,
                                       uint8_t dmode,
                                       uint8_t *buf,
                                       uint32_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return PY25Q_ERR_PARAM;
    }
    if (qspi_is_mmap())
    {
        return PY25Q_ERR_MODE;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    QUADSPI->DLR = len - 1U;

    if (abmode != CCR_MODE_NONE)
    {
        QUADSPI->ABR = alt_bytes;
    }

    QUADSPI->CCR = ccr_extra_flags                                         |
                   ((uint32_t)CCR_FMODE_IREAD << QUADSPI_CCR_FMODE_Pos)    |
                   ((uint32_t)dmode           << QUADSPI_CCR_DMODE_Pos)    |
                   ((uint32_t)(dcyc & 0x1FU)  << QUADSPI_CCR_DCYC_Pos)     |
                   ((uint32_t)absize          << QUADSPI_CCR_ABSIZE_Pos)   |
                   ((uint32_t)abmode          << QUADSPI_CCR_ABMODE_Pos)   |
                   ((uint32_t)adsize          << QUADSPI_CCR_ADSIZE_Pos)   |
                   ((uint32_t)admode          << QUADSPI_CCR_ADMODE_Pos)   |
                   ((uint32_t)imode           << QUADSPI_CCR_IMODE_Pos)    |
                   ((uint32_t)cmd             << QUADSPI_CCR_INSTRUCTION_Pos);

    if (admode != CCR_MODE_NONE)
    {
        QUADSPI->AR = addr;
    }

    uint32_t idx     = 0U;
    uint32_t timeout = QSPI_TIMEOUT_LOOPS;

    while (idx < len)
    {
        const uint32_t sr = QUADSPI->SR;

        if ((sr & QUADSPI_SR_TEF) != 0U)
        {
            QUADSPI->FCR = QUADSPI_FCR_CTEF | QUADSPI_FCR_CTCF;
            (void)qspi_wait_not_busy();
            return PY25Q_ERR_BUS;
        }

        const uint32_t flevel = (sr & QUADSPI_SR_FLEVEL_Msk) >> QUADSPI_SR_FLEVEL_Pos;
        if ((flevel >= 4U) && ((len - idx) >= 4U))
        {
            const uint32_t w = QUADSPI->DR;
            buf[idx++] = (uint8_t)(w);
            buf[idx++] = (uint8_t)(w >> 8);
            buf[idx++] = (uint8_t)(w >> 16);
            buf[idx++] = (uint8_t)(w >> 24);
            timeout = QSPI_TIMEOUT_LOOPS;
        }
        else if (flevel > 0U)
        {
            buf[idx++] = *(__IO uint8_t *)&QUADSPI->DR;
            timeout = QSPI_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U)
        {
            QUADSPI->CR |= QUADSPI_CR_ABORT;
            (void)qspi_wait_not_busy();
            return PY25Q_ERR_TIMEOUT;
        }
    }

    return qspi_wait_tc();
}

static PY25Q_Status_t qspi_cmd_write(uint8_t cmd,
                                     uint8_t imode,
                                     uint8_t admode,
                                     uint32_t addr,
                                     uint8_t adsize,
                                     uint8_t dmode,
                                     const uint8_t *buf,
                                     uint32_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return PY25Q_ERR_PARAM;
    }
    if (qspi_is_mmap())
    {
        return PY25Q_ERR_MODE;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    QUADSPI->DLR = len - 1U;

    QUADSPI->CCR = ((uint32_t)CCR_FMODE_IWRITE << QUADSPI_CCR_FMODE_Pos)  |
                   ((uint32_t)dmode            << QUADSPI_CCR_DMODE_Pos)  |
                   ((uint32_t)adsize           << QUADSPI_CCR_ADSIZE_Pos) |
                   ((uint32_t)admode           << QUADSPI_CCR_ADMODE_Pos) |
                   ((uint32_t)imode            << QUADSPI_CCR_IMODE_Pos)  |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    if (admode != CCR_MODE_NONE)
    {
        QUADSPI->AR = addr;
    }

    uint32_t idx     = 0U;
    uint32_t timeout = QSPI_TIMEOUT_LOOPS;

    while (idx < len)
    {
        const uint32_t sr = QUADSPI->SR;

        if ((sr & QUADSPI_SR_TEF) != 0U)
        {
            QUADSPI->FCR = QUADSPI_FCR_CTEF | QUADSPI_FCR_CTCF;
            (void)qspi_wait_not_busy();
            return PY25Q_ERR_BUS;
        }

        /* With FTHRES = 0, FTF = 1 indicates >= 1 free byte in FIFO */
        if ((sr & QUADSPI_SR_FTF) != 0U)
        {
            *(__IO uint8_t *)&QUADSPI->DR = buf[idx++];
            timeout = QSPI_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U)
        {
            QUADSPI->CR |= QUADSPI_CR_ABORT;
            (void)qspi_wait_not_busy();
            return PY25Q_ERR_TIMEOUT;
        }
    }

    return qspi_wait_tc();
}

static uint32_t qspi_build_quad_io_ccr(uint32_t fmode, PY25Q_ReadMode_t mode, bool sioo)
{
    const bool    is_ddr = (mode == PY25Q_READ_DDR);
    const uint8_t cmd    = is_ddr ? CMD_DTR_4READ : CMD_4READ;
    const uint8_t dcyc   = is_ddr ? s_ddr_dummy_cycles : s_sdr_dummy_cycles;

    uint32_t ccr = ((uint32_t)fmode            << QUADSPI_CCR_FMODE_Pos)  |
                   ((uint32_t)CCR_MODE_4LINES  << QUADSPI_CCR_DMODE_Pos)  |
                   ((uint32_t)dcyc             << QUADSPI_CCR_DCYC_Pos)   |
                   ((uint32_t)CCR_ABSIZE_8B    << QUADSPI_CCR_ABSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES  << QUADSPI_CCR_ABMODE_Pos) |
                   ((uint32_t)CCR_ADSIZE_24B   << QUADSPI_CCR_ADSIZE_Pos) |
                   ((uint32_t)CCR_MODE_4LINES  << QUADSPI_CCR_ADMODE_Pos) |
                   ((uint32_t)CCR_MODE_1LINE   << QUADSPI_CCR_IMODE_Pos)  |
                   ((uint32_t)cmd              << QUADSPI_CCR_INSTRUCTION_Pos);

    if (is_ddr)
    {
        ccr |= QUADSPI_CCR_DDRM;
#if (PY25Q_CFG_DDR_DHHC != 0U)
        ccr |= QUADSPI_CCR_DHHC;
#endif
    }

    if (sioo)
    {
        ccr |= QUADSPI_CCR_SIOO;
    }

    return ccr;
}

static PY25Q_Status_t py25q_write_enable(void)
{
    PY25Q_Status_t st = qspi_cmd_nodata(CMD_WREN, CCR_MODE_1LINE);
    if (st != PY25Q_OK)
    {
        return st;
    }

    uint8_t sr1 = 0U;
    st = PY25Q_ReadSR1(&sr1);
    if (st != PY25Q_OK)
    {
        return st;
    }

    return ((sr1 & SR1_WEL) != 0U) ? PY25Q_OK : PY25Q_ERR_WEL;
}

static PY25Q_Status_t py25q_wait_ready(uint32_t timeout_ms, bool check_ep_fail)
{
    uint8_t sr1 = 0U;
    const uint32_t polls = timeout_ms * POLLS_PER_MS;

    for (uint32_t i = 0U; i < polls; i++)
    {
        PY25Q_Status_t st = PY25Q_ReadSR1(&sr1);
        if (st != PY25Q_OK)
        {
            return st;
        }

        if ((sr1 & SR1_WIP) == 0U)
        {
            if (check_ep_fail)
            {
                uint8_t sr2 = 0U;
                st = PY25Q_ReadSR2(&sr2);
                if (st != PY25Q_OK)
                {
                    return st;
                }
                if ((sr2 & SR2_EP_FAIL) != 0U)
                {
                    return PY25Q_ERR_PROG;
                }
            }
            return PY25Q_OK;
        }

        qspi_delay_us(POLL_STEP_US);
    }

    return PY25Q_ERR_TIMEOUT;
}

/* ============================================================================
 * Public API
 * ========================================================================== */

PY25Q_Status_t PY25Q_Init(void)
{
    qspi_gpio_init();

    RCC->D1CCIPR = (RCC->D1CCIPR & ~RCC_D1CCIPR_QSPISEL_Msk) |
                   (((uint32_t)PY25Q_CFG_CLK_SRC << RCC_D1CCIPR_QSPISEL_Pos) & RCC_D1CCIPR_QSPISEL_Msk);
    (void)RCC->D1CCIPR;

    RCC->AHB3ENR |= RCC_AHB3ENR_QSPIEN;
    (void)RCC->AHB3ENR;

    RCC->AHB3RSTR |= RCC_AHB3RSTR_QSPIRST;
    __DSB();
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_QSPIRST;
    __DSB();

    QUADSPI->CR = 0U;
    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    QUADSPI->DCR = ((uint32_t)PY25Q64HA_FSIZE_VAL      << QUADSPI_DCR_FSIZE_Pos) |
                   ((uint32_t)(PY25Q_CFG_CSHT & 0x7U) << QUADSPI_DCR_CSHT_Pos)  |
                   ((uint32_t)(PY25Q_CFG_CKMODE & 1U) << QUADSPI_DCR_CKMODE_Pos);

    uint32_t cr = ((uint32_t)(PY25Q_CFG_PRESCALER & 0xFFU) << QUADSPI_CR_PRESCALER_Pos) |
                  (0UL << QUADSPI_CR_FTHRES_Pos);

#if (PY25Q_CFG_SDR_SAMPLE_SHIFT != 0U)
    cr |= QUADSPI_CR_SSHIFT;
#endif

    QUADSPI->CR = cr;
    QUADSPI->CR |= QUADSPI_CR_EN;
    __DSB();

    /* 1. Exit QPI (4-4-4) if previously active */
    (void)qspi_cmd_nodata(CMD_RELEASE_ENH_QPI, CCR_MODE_4LINES);

    /* 2. Exit 2IO/4IO Continuous Read (SIOO): 16 clocks of 0xFF on IO0 (M4 = 1) */
    (void)qspi_cmd_addr_nodata(CMD_RELEASE_ENH_QPI, CCR_MODE_1LINE, CCR_MODE_1LINE,
                               EXIT_SIOO_ADDR_8B, CCR_ADSIZE_8B);

    /* 3. Software Reset (66h + 99h) */
    st = qspi_cmd_nodata(CMD_RSTEN, CCR_MODE_1LINE);
    if (st != PY25Q_OK)
    {
        return st;
    }

    st = qspi_cmd_nodata(CMD_RST, CCR_MODE_1LINE);
    if (st != PY25Q_OK)
    {
        return st;
    }

    qspi_delay_us(RESET_READY_DELAY_US);

    s_sdr_dummy_cycles = DCYC_SDR_4READ_DC0;
    s_ddr_dummy_cycles = DCYC_DDR_4READ_DC0;

    return PY25Q_OK;
}

PY25Q_Status_t PY25Q_ReadSR1(uint8_t *sr1)
{
    return qspi_cmd_read_ex(0U, CMD_RDSR, CCR_MODE_1LINE, CCR_MODE_NONE, 0U, 0U,
                            CCR_MODE_NONE, 0U, 0U, 0U, CCR_MODE_1LINE, sr1, 1U);
}

PY25Q_Status_t PY25Q_ReadSR2(uint8_t *sr2)
{
    return qspi_cmd_read_ex(0U, CMD_RDSR1, CCR_MODE_1LINE, CCR_MODE_NONE, 0U, 0U,
                            CCR_MODE_NONE, 0U, 0U, 0U, CCR_MODE_1LINE, sr2, 1U);
}

PY25Q_Status_t PY25Q_ReadCR(uint8_t *cr)
{
    return qspi_cmd_read_ex(0U, CMD_RDCR, CCR_MODE_1LINE, CCR_MODE_NONE, 0U, 0U,
                            CCR_MODE_NONE, 0U, 0U, 0U, CCR_MODE_1LINE, cr, 1U);
}

PY25Q_Status_t PY25Q_EnsureQuad(void)
{
    uint8_t sr2 = 0U;
    PY25Q_Status_t st = PY25Q_ReadSR2(&sr2);
    if (st != PY25Q_OK)
    {
        return st;
    }

    if ((sr2 & SR2_QE) != 0U)
    {
        return PY25Q_OK;
    }

    st = py25q_write_enable();
    if (st != PY25Q_OK)
    {
        return st;
    }

    const uint8_t val = (uint8_t)(sr2 | SR2_QE);
    st = qspi_cmd_write(CMD_WRSR1, CCR_MODE_1LINE, CCR_MODE_NONE, 0U, 0U,
                        CCR_MODE_1LINE, &val, 1U);
    if (st != PY25Q_OK)
    {
        return st;
    }

    st = py25q_wait_ready(TIMEOUT_WRSR_MS, false);
    if (st != PY25Q_OK)
    {
        return st;
    }

    st = PY25Q_ReadSR2(&sr2);
    if (st != PY25Q_OK)
    {
        return st;
    }

    return ((sr2 & SR2_QE) != 0U) ? PY25Q_OK : PY25Q_ERR_PROG;
}

PY25Q_Status_t PY25Q_ReadInfo(PY25Q_Info_t *info)
{
    if (info == NULL)
    {
        return PY25Q_ERR_PARAM;
    }

    qspi_zero_mem(info, (uint32_t)sizeof(*info));

    PY25Q_Status_t st;
    uint8_t buf[SFDP_JEDEC_TBL_BYTES];

    /* 1. JEDEC ID (9Fh) */
    st = qspi_cmd_read_ex(0U, CMD_RDID, CCR_MODE_1LINE, CCR_MODE_NONE, 0U, 0U,
                          CCR_MODE_NONE, 0U, 0U, 0U, CCR_MODE_1LINE, buf, 3U);
    if (st != PY25Q_OK) { return st; }
    info->jedec_mfg    = buf[0];
    info->jedec_type   = buf[1];
    info->jedec_cap_id = buf[2];

    /* 2. REMS (90h) */
    st = qspi_cmd_read_ex(0U, CMD_REMS, CCR_MODE_1LINE, CCR_MODE_1LINE, 0x000000UL, CCR_ADSIZE_24B,
                          CCR_MODE_NONE, 0U, 0U, 0U, CCR_MODE_1LINE, buf, 2U);
    if (st != PY25Q_OK) { return st; }
    info->dev_id = buf[1];

    /* 3. Unique ID (4Bh): 24 cycles (AR) + 8 dummy = 32 cycles -> 16 bytes */
    st = qspi_cmd_read_ex(0U, CMD_RUID, CCR_MODE_1LINE, CCR_MODE_1LINE, 0x000000UL, CCR_ADSIZE_24B,
                          CCR_MODE_NONE, 0U, 0U, DCYC_RUID, CCR_MODE_1LINE, info->unique_id, 16U);
    if (st != PY25Q_OK) { return st; }

    /* 4. Status and configuration registers */
    st = PY25Q_ReadSR1(&info->sr1);
    if (st != PY25Q_OK) { return st; }

    st = PY25Q_ReadSR2(&info->sr2);
    if (st != PY25Q_OK) { return st; }

    st = PY25Q_ReadCR(&info->cr);
    if (st != PY25Q_OK) { return st; }

    info->qe_enabled    = ((info->sr2 & SR2_QE) != 0U);
    info->dc_high_speed = ((info->cr  & CR_DC)  != 0U);
    info->wps_enabled   = ((info->cr  & CR_WPS) != 0U);
    info->drv_strength  = (uint8_t)((info->cr >> CR_DRV_Pos) & CR_DRV_Msk);

    s_sdr_dummy_cycles = info->dc_high_speed ? DCYC_SDR_4READ_DC1 : DCYC_SDR_4READ_DC0;
    s_ddr_dummy_cycles = info->dc_high_speed ? DCYC_DDR_4READ_DC1 : DCYC_DDR_4READ_DC0;

    info->page_size_bytes = PY25Q64HA_PAGE_SIZE;
    if ((info->jedec_cap_id >= 10U) && (info->jedec_cap_id <= 31U))
    {
        info->capacity_bytes = (1UL << info->jedec_cap_id);
    }

    /* 5. SFDP (5Ah) */
    st = qspi_cmd_read_ex(0U, CMD_RDSFDP, CCR_MODE_1LINE, CCR_MODE_1LINE, 0x000000UL, CCR_ADSIZE_24B,
                          CCR_MODE_NONE, 0U, 0U, DCYC_SFDP, CCR_MODE_1LINE, buf, SFDP_HDR_BYTES);
    if (st != PY25Q_OK) { return st; }

    if (read_u32_le(&buf[0]) == SFDP_SIGNATURE)
    {
        info->sfdp_valid = true;
        info->sfdp_minor = buf[4];
        info->sfdp_major = buf[5];

        const uint8_t  jedec_dwords = buf[11];
        const uint32_t jedec_ptp    = ((uint32_t)buf[12])       |
                                      ((uint32_t)buf[13] << 8)  |
                                      ((uint32_t)buf[14] << 16);

        if ((buf[8] == SFDP_JEDEC_PARAM_ID) && (jedec_dwords >= SFDP_MIN_JEDEC_DWORDS))
        {
            st = qspi_cmd_read_ex(0U, CMD_RDSFDP, CCR_MODE_1LINE, CCR_MODE_1LINE, jedec_ptp,
                                  CCR_ADSIZE_24B, CCR_MODE_NONE, 0U, 0U, DCYC_SFDP,
                                  CCR_MODE_1LINE, buf, SFDP_JEDEC_TBL_BYTES);
            if (st != PY25Q_OK) { return st; }

            info->sup_4k_erase    = ((buf[0] & SFDP_DWORD1_4K_MASK) == SFDP_DWORD1_4K_4KB);
            info->erase_4k_opcode = buf[1];
            info->sup_dtr         = ((buf[2] & SFDP_DWORD1_DTR_BIT) != 0U);
            info->sup_1_2_2       = ((buf[2] & SFDP_DWORD1_122_BIT) != 0U);
            info->sup_1_4_4       = ((buf[2] & SFDP_DWORD1_144_BIT) != 0U);
            info->sup_1_1_4       = ((buf[2] & SFDP_DWORD1_114_BIT) != 0U);

            const uint32_t density = read_u32_le(&buf[4]);
            if ((density & SFDP_DWORD2_MSB_MASK) == 0U)
            {
                info->capacity_bytes = (density >> 3) + 1U;
            }

            info->dummy_1_4_4 = (uint8_t)((buf[8] & 0x1FU) + ((buf[8] >> 5) & 0x07U));
            info->sup_4_4_4   = ((buf[16] & SFDP_DWORD5_444_BIT) != 0U);
        }
    }

    if (info->jedec_mfg != PY25Q64HA_JEDEC_MFG)
    {
        return PY25Q_ERR_ID;
    }

    return PY25Q_OK;
}

PY25Q_Status_t PY25Q_EraseSector4K(uint32_t addr)
{
    if (addr >= PY25Q64HA_FLASH_SIZE_BYTES)
    {
        return PY25Q_ERR_PARAM;
    }

    PY25Q_Status_t st = py25q_write_enable();
    if (st != PY25Q_OK) { return st; }

    st = qspi_cmd_addr_nodata(CMD_SE_4K, CCR_MODE_1LINE, CCR_MODE_1LINE, addr, CCR_ADSIZE_24B);
    if (st != PY25Q_OK) { return st; }

    return py25q_wait_ready(TIMEOUT_SE_4K_MS, true);
}

PY25Q_Status_t PY25Q_EraseBlock32K(uint32_t addr)
{
    if (addr >= PY25Q64HA_FLASH_SIZE_BYTES)
    {
        return PY25Q_ERR_PARAM;
    }

    PY25Q_Status_t st = py25q_write_enable();
    if (st != PY25Q_OK) { return st; }

    st = qspi_cmd_addr_nodata(CMD_BE_32K, CCR_MODE_1LINE, CCR_MODE_1LINE, addr, CCR_ADSIZE_24B);
    if (st != PY25Q_OK) { return st; }

    return py25q_wait_ready(TIMEOUT_BE_32K_MS, true);
}

PY25Q_Status_t PY25Q_EraseBlock64K(uint32_t addr)
{
    if (addr >= PY25Q64HA_FLASH_SIZE_BYTES)
    {
        return PY25Q_ERR_PARAM;
    }

    PY25Q_Status_t st = py25q_write_enable();
    if (st != PY25Q_OK) { return st; }

    st = qspi_cmd_addr_nodata(CMD_BE_64K, CCR_MODE_1LINE, CCR_MODE_1LINE, addr, CCR_ADSIZE_24B);
    if (st != PY25Q_OK) { return st; }

    return py25q_wait_ready(TIMEOUT_BE_64K_MS, true);
}

PY25Q_Status_t PY25Q_EraseChip(void)
{
    PY25Q_Status_t st = py25q_write_enable();
    if (st != PY25Q_OK) { return st; }

    st = qspi_cmd_nodata(CMD_CE, CCR_MODE_1LINE);
    if (st != PY25Q_OK) { return st; }

    return py25q_wait_ready(TIMEOUT_CE_MS, true);
}

PY25Q_Status_t PY25Q_WritePage(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if ((data == NULL) || (len == 0U) || (len > PY25Q64HA_PAGE_SIZE))
    {
        return PY25Q_ERR_PARAM;
    }
    if ((addr >= PY25Q64HA_FLASH_SIZE_BYTES) || ((addr + len) > PY25Q64HA_FLASH_SIZE_BYTES))
    {
        return PY25Q_ERR_PARAM;
    }
    if (((addr & (PY25Q64HA_PAGE_SIZE - 1U)) + len) > PY25Q64HA_PAGE_SIZE)
    {
        return PY25Q_ERR_PARAM;
    }

    PY25Q_Status_t st = py25q_write_enable();
    if (st != PY25Q_OK) { return st; }

    st = qspi_cmd_write(CMD_QPP, CCR_MODE_1LINE, CCR_MODE_1LINE, addr, CCR_ADSIZE_24B,
                        CCR_MODE_4LINES, data, len);
    if (st != PY25Q_OK) { return st; }

    return py25q_wait_ready(TIMEOUT_PP_MS, true);
}

PY25Q_Status_t PY25Q_Write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if ((data == NULL) || (len == 0U))
    {
        return PY25Q_ERR_PARAM;
    }
    if ((addr >= PY25Q64HA_FLASH_SIZE_BYTES) || ((addr + len) > PY25Q64HA_FLASH_SIZE_BYTES))
    {
        return PY25Q_ERR_PARAM;
    }

    uint32_t offset = 0U;
    while (offset < len)
    {
        const uint32_t curr_addr = addr + offset;
        const uint32_t page_rem  = PY25Q64HA_PAGE_SIZE - (curr_addr & (PY25Q64HA_PAGE_SIZE - 1U));
        const uint32_t rem       = len - offset;
        const uint32_t chunk     = (rem < page_rem) ? rem : page_rem;

        PY25Q_Status_t st = PY25Q_WritePage(curr_addr, &data[offset], chunk);
        if (st != PY25Q_OK)
        {
            return st;
        }

        offset += chunk;
    }

    return PY25Q_OK;
}

PY25Q_Status_t PY25Q_ReadWithMode(uint32_t addr, uint8_t *data, uint32_t len, PY25Q_ReadMode_t mode)
{
    if ((data == NULL) || (len == 0U))
    {
        return PY25Q_ERR_PARAM;
    }
    if ((addr >= PY25Q64HA_FLASH_SIZE_BYTES) || ((addr + len) > PY25Q64HA_FLASH_SIZE_BYTES))
    {
        return PY25Q_ERR_PARAM;
    }
    if (qspi_is_mmap())
    {
        return PY25Q_ERR_MODE;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

    const bool     is_ddr   = (mode == PY25Q_READ_DDR);
    const uint32_t saved_cr = QUADSPI->CR;

    if (is_ddr)
    {
        /* RM0433: SSHIFT must be cleared when DDRM = 1 */
        QUADSPI->CR = saved_cr & ~QUADSPI_CR_SSHIFT;
    }

    const uint32_t ccr_template = qspi_build_quad_io_ccr(CCR_FMODE_IREAD, mode, false);
    const uint8_t  cmd          = is_ddr ? CMD_DTR_4READ : CMD_4READ;
    const uint8_t  dcyc         = is_ddr ? s_ddr_dummy_cycles : s_sdr_dummy_cycles;
    const uint32_t extra_flags  = ccr_template & (QUADSPI_CCR_DDRM | QUADSPI_CCR_DHHC);

    st = qspi_cmd_read_ex(extra_flags,
                          cmd,
                          CCR_MODE_1LINE,
                          CCR_MODE_4LINES, addr, CCR_ADSIZE_24B,
                          CCR_MODE_4LINES, ALT_BYTE_NORMAL, CCR_ABSIZE_8B,
                          dcyc,
                          CCR_MODE_4LINES,
                          data, len);

    if (is_ddr)
    {
        QUADSPI->CR = saved_cr;
    }

    return st;
}

PY25Q_Status_t PY25Q_Read(uint32_t addr, uint8_t *data, uint32_t len)
{
    return PY25Q_ReadWithMode(addr, data, len, (PY25Q_ReadMode_t)PY25Q_CFG_READ_MODE);
}

PY25Q_Status_t PY25Q_EnableMemoryMapped(void)
{
    if (qspi_is_mmap())
    {
        return PY25Q_OK;
    }

    PY25Q_Status_t st = qspi_wait_not_busy();
    if (st != PY25Q_OK)
    {
        return st;
    }

#if (PY25Q_CFG_READ_MODE == PY25Q_MODE_DDR)
    /* RM0433: SSHIFT must be 0 in DDR mode */
    QUADSPI->CR &= ~QUADSPI_CR_SSHIFT;
#elif (PY25Q_CFG_SDR_SAMPLE_SHIFT != 0U)
    QUADSPI->CR |= QUADSPI_CR_SSHIFT;
#else
    QUADSPI->CR &= ~QUADSPI_CR_SSHIFT;
#endif

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;

#if (PY25Q_CFG_MMAP_TIMEOUT > 0U)
    QUADSPI->LPTR = (uint32_t)(PY25Q_CFG_MMAP_TIMEOUT & 0xFFFFU);
    QUADSPI->CR  |= QUADSPI_CR_TCEN;
#else
    QUADSPI->CR  &= ~QUADSPI_CR_TCEN;
#endif

#if (PY25Q_CFG_XIP_SIOO != 0U)
    const bool sioo = true;
    QUADSPI->ABR = ALT_BYTE_SIOO;
#else
    const bool sioo = false;
    QUADSPI->ABR = ALT_BYTE_NORMAL;
#endif

    QUADSPI->CCR = qspi_build_quad_io_ccr(CCR_FMODE_MMAP,
                                          (PY25Q_ReadMode_t)PY25Q_CFG_READ_MODE,
                                          sioo);
    __DSB();
    __ISB();

    return PY25Q_OK;
}

PY25Q_Status_t PY25Q_DisableMemoryMapped(void)
{
    if (!qspi_is_mmap())
    {
        return PY25Q_OK;
    }

    QUADSPI->CR |= QUADSPI_CR_ABORT;

    uint32_t timeout = QSPI_TIMEOUT_LOOPS;
    while (((QUADSPI->CR & QUADSPI_CR_ABORT) != 0U) || ((QUADSPI->SR & QUADSPI_SR_BUSY) != 0U))
    {
        if (--timeout == 0U)
        {
            return PY25Q_ERR_TIMEOUT;
        }
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    QUADSPI->CR &= ~QUADSPI_CR_TCEN;
    QUADSPI->CCR = 0U;

#if (PY25Q_CFG_SDR_SAMPLE_SHIFT != 0U)
    QUADSPI->CR |= QUADSPI_CR_SSHIFT;
#endif

    __DSB();

    return PY25Q_OK;
}