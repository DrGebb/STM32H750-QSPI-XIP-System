#include "stm32h7xx.h"
#include "stm32h7xx_ll_cortex.h"
#include "stm32h7xx_ll_pwr.h"
#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_system.h"
#include "stm32h7xx_ll_utils.h"

#include "qspi_h750.h"
#include <stdint.h>
#include <stdbool.h>

#define XIP_APP_BASE        PY25Q_MMAP_ADDR /* 0x90000000UL */

static void boot_system_clock_150mhz(void)
{
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_3);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_3) {}

    LL_PWR_ConfigSupply(LL_PWR_LDO_SUPPLY);

    /* VOS2 is required for HCLK3 / quadspi_ker_ck = 150 MHz (VOS3 limit is 100 MHz per RM0433 Table 60) */
    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE2);
    while (LL_PWR_IsActiveFlag_VOS() == 0U) {}

    LL_RCC_HSE_Enable();
    while (LL_RCC_HSE_IsReady() != 1U) {}

    LL_RCC_PLL_SetSource(LL_RCC_PLLSOURCE_HSE);
    LL_RCC_PLL1P_Enable();
    LL_RCC_PLL1R_Enable();
    LL_RCC_PLL1_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
    LL_RCC_PLL1_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
    LL_RCC_PLL1_SetM(2);
    LL_RCC_PLL1_SetN(24);
    LL_RCC_PLL1_SetP(2);
    LL_RCC_PLL1_SetQ(2);
    LL_RCC_PLL1_SetR(2);
    LL_RCC_PLL1_Enable();
    while (LL_RCC_PLL1_IsReady() != 1U) {}

    /* Intermediate AHB prescaler 2 when target frequency clock > 80 MHz */
    LL_RCC_SetAHBPrescaler(LL_RCC_AHB_DIV_2);

    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL1);
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL1) {}

    LL_RCC_SetSysPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAHBPrescaler(LL_RCC_AHB_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_2);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_2);
    LL_RCC_SetAPB3Prescaler(LL_RCC_APB3_DIV_2);
    LL_RCC_SetAPB4Prescaler(LL_RCC_APB4_DIV_2);
    LL_SetSystemCoreClock(150000000UL);
}

static bool boot_app_vectors_valid(uint32_t msp, uint32_t reset_addr)
{
    /* Valid regions for initial MSP: DTCM (128 KB) or AXI SRAM (512 KB) */
    const bool msp_in_dtcm = (msp >= 0x20000000UL) && (msp <= 0x20020000UL);
    const bool msp_in_axi  = (msp >= 0x24000000UL) && (msp <= 0x24080000UL);

    /* Reset_Handler address must reside within the 8 MB QSPI window with Thumb bit set (LSB = 1) */
    const bool reset_in_qspi = (reset_addr >= XIP_APP_BASE) &&
                               (reset_addr < (XIP_APP_BASE + PY25Q64HA_FLASH_SIZE_BYTES)) &&
                               ((reset_addr & 1UL) == 1UL);

    return ((msp_in_dtcm || msp_in_axi) && reset_in_qspi);
}

static void boot_mpu_config_xip(void)
{
    LL_MPU_Disable();

    /* Region 0: restricts unused address space (0x60000000..0xDFFFFFFF, including region > 8 MB above 0x90800000) */
    LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER0, 0x87U, 0x00000000UL,
        LL_MPU_REGION_SIZE_4GB |
        LL_MPU_TEX_LEVEL0 |
        LL_MPU_REGION_NO_ACCESS |
        LL_MPU_INSTRUCTION_ACCESS_DISABLE |
        LL_MPU_ACCESS_SHAREABLE |
        LL_MPU_ACCESS_NOT_CACHEABLE |
        LL_MPU_ACCESS_NOT_BUFFERABLE);

    /* Region 1: active 8 MB QSPI window (0x90000000..0x907FFFFF) for XIP with L1 cache:
     * Normal, Write-Through (TEX=0, C=1, B=0), Read-Only, Executable, Non-Shareable */
    LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER1, 0x00U, XIP_APP_BASE,
        LL_MPU_REGION_SIZE_8MB |
        LL_MPU_TEX_LEVEL0 |
        LL_MPU_REGION_PRIV_RO_URO |
        LL_MPU_INSTRUCTION_ACCESS_ENABLE |
        LL_MPU_ACCESS_NOT_SHAREABLE |
        LL_MPU_ACCESS_CACHEABLE |
        LL_MPU_ACCESS_NOT_BUFFERABLE);

    LL_MPU_Enable(LL_MPU_CTRL_PRIVILEGED_DEFAULT);
}

__attribute__((naked, noreturn))
static void start_app(uint32_t app_msp __attribute__((unused)),
                      uint32_t app_reset __attribute__((unused)))
{
    __asm volatile (
        "movs r2, #0        \n"
        "msr  BASEPRI, r2   \n"
        "msr  FAULTMASK, r2 \n"
        "msr  CONTROL, r2   \n"
        "isb                \n"
        "msr  MSP, r0       \n"
        "cpsie i            \n"
        "bx   r1            \n"
    );
}

__attribute__((noreturn))
static void boot_jump_to_xip_app(uint32_t app_msp, uint32_t app_reset)
{
    __disable_irq();

    SysTick->CTRL = 0U;
    SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

    for (uint32_t i = 0U; i < (sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0])); i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    /* Configure MPU for cacheable Write-Through RO XIP and enable I/D-Cache */
    boot_mpu_config_xip();

    SCB_InvalidateICache();
    SCB_InvalidateDCache();
    SCB_EnableICache();
    SCB_EnableDCache();

    SCB->VTOR = XIP_APP_BASE;
    __DSB();
    __ISB();

    start_app(app_msp, app_reset);
}

void boot_run(void)
{
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) { SCB_DisableDCache(); }
    if ((SCB->CCR & SCB_CCR_IC_Msk) != 0U) { SCB_DisableICache(); }
    /* Handle warm reset after firmware execution with active MPU/caches */
    if ((MPU->CTRL & MPU_CTRL_ENABLE_Msk) != 0U)
    {
        LL_MPU_Disable();
    }

    boot_system_clock_150mhz();

    if (PY25Q_Init() != PY25Q_OK)                  { goto boot_fail; }
    if (PY25Q_ReadInfo(&g_py25q_info) != PY25Q_OK) { goto boot_fail; }
    if (PY25Q_EnsureQuad() != PY25Q_OK)            { goto boot_fail; }

    /* Читаем первые 256 байт App в эталонном SDR и в выбранном режиме (PY25Q_CFG_READ_MODE = DDR/SDR) */
    uint8_t sdr_hdr[256];
    uint8_t cfg_hdr[256];

    if (PY25Q_ReadWithMode(0x00000000UL, sdr_hdr, sizeof(sdr_hdr), PY25Q_READ_SDR) != PY25Q_OK)
    {
        goto boot_fail;
    }

    if (PY25Q_Read(0x00000000UL, cfg_hdr, sizeof(cfg_hdr)) != PY25Q_OK)
    {
        goto boot_fail;
    }

    for (uint32_t i = 0U; i < sizeof(sdr_hdr); i++)
    {
        if (sdr_hdr[i] != cfg_hdr[i])
        {
            goto boot_fail;
        }
    }

    const uint32_t app_msp   = ((uint32_t)cfg_hdr[0])       | ((uint32_t)cfg_hdr[1] << 8) |
                               ((uint32_t)cfg_hdr[2] << 16) | ((uint32_t)cfg_hdr[3] << 24);
    const uint32_t app_reset = ((uint32_t)cfg_hdr[4])       | ((uint32_t)cfg_hdr[5] << 8) |
                               ((uint32_t)cfg_hdr[6] << 16) | ((uint32_t)cfg_hdr[7] << 24);

    if (!boot_app_vectors_valid(app_msp, app_reset))
    {
        goto boot_fail;
    }

    /* Включает Memory-Mapped строго по настройкам PY25Q_CFG_READ_MODE и PY25Q_CFG_XIP_SIOO из qspi_h750.h */
    if (PY25Q_EnableMemoryMapped() != PY25Q_OK)
    {
        goto boot_fail;
    }

    boot_jump_to_xip_app(app_msp, app_reset);

boot_fail:
    /* No valid application in external Flash or QSPI error */
    for (;;)
    {
        __NOP();
    }
}


int main() {

    // Execute bootloader sequence
    boot_run();

    for (;;) {
    }

    
}