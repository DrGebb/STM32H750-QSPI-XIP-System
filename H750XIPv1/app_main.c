#include "app_main.h"

#include <stdint.h>
#include <stdbool.h>

#define LED_GPIO_PORT       GPIOE
#define LED_PIN             3U              /* PE3 (do not modify PE2 = QUADSPI_BK1_IO2) */

#define QSPI_MMAP_START     0x90000000UL
#define QSPI_MMAP_END       0x90800000UL

typedef struct
{
    uint32_t pc_task_main;      /* Expected: 0x9000xxxx */
    uint32_t const_table_addr;  /* Expected: 0x9000xxxx */
    uint32_t data_var_addr;     /* Expected in 0x2400xxxx (or 0x2000xxxx) */
    uint32_t stack_var_addr;    /* Expected in 0x2400xxxx (or 0x2000xxxx) */
    uint32_t vtor;              /* Expected: 0x90000000 */
    uint32_t sys_core_clock;    /* Expected: 150000000 */
    uint32_t rcc_sws;           /* Expected: 3 (PLL1) */
    uint32_t qspi_ccr;          /* FMODE=3, SIOO=1 */
    uint32_t scb_ccr;           /* IC (bit 17) and DC (bit 16) bits */
    uint32_t mpu_ctrl;          /* Bit 0 (ENABLE) = 1 */
    uint32_t rtx_tick;          /* Current osKernelGetTickCount() tick */
    uint32_t blink_cnt;         /* LED toggle counter */

    bool     in_qspi_range;
    bool     vtor_ok;
    bool     clock_ok;
    bool     qspi_xip_ok;
    bool     caches_ok;
    bool     mpu_ok;
    bool     scatter_ok;
    bool     all_ok;
} XIP_Diag_t;

__IO XIP_Diag_t g_xip_diag;

/* Test variables for scatter-loading verification (__main from 0x90000000 to RAM) */
static uint32_t       s_data_check = 0xCAFEBABEUL;
static uint32_t       s_bss_check;
static const uint32_t s_xip_const[4] = { 0x11223344UL, 0x55667788UL, 0x99AABBCCUL, 0xDDEEFF00UL };

static void led_pe3_init(void)
{
    /* Enable GPIOE clock on AHB4 + read-back per RM0433 */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    const uint32_t shift2 = LED_PIN * 2U;

    /* Configure PE3 bits only without affecting PE2 (QSPI_IO2) */
    LED_GPIO_PORT->MODER   = (LED_GPIO_PORT->MODER & ~(3UL << shift2)) | (1UL << shift2); /* Output */
    LED_GPIO_PORT->OTYPER &= ~(1UL << LED_PIN);                                           /* Push-Pull */
    LED_GPIO_PORT->OSPEEDR &= ~(3UL << shift2);                                           /* Low speed */
    LED_GPIO_PORT->PUPDR   &= ~(3UL << shift2);                                           /* No pull */

    /* Initial state: off/reset */
    LED_GPIO_PORT->BSRR = (1UL << (LED_PIN + 16U));
}

static void led_pe3_set(bool on)
{
    if (on)
    {
        LED_GPIO_PORT->BSRR = (1UL << LED_PIN);
    }
    else
    {
        LED_GPIO_PORT->BSRR = (1UL << (LED_PIN + 16U));
    }
}

void Task_Main(void *arg);

static void xip_run_self_check(const __IO uint32_t *stack_probe)
{
    const uint32_t fn_addr    = (uint32_t)(uintptr_t)&Task_Main;
    const uint32_t const_addr = (uint32_t)(uintptr_t)s_xip_const;
    const uint32_t data_addr  = (uint32_t)(uintptr_t)&s_data_check;
    const uint32_t stk_addr   = (uint32_t)(uintptr_t)stack_probe;

    g_xip_diag.pc_task_main     = fn_addr;
    g_xip_diag.const_table_addr = const_addr;
    g_xip_diag.data_var_addr    = data_addr;
    g_xip_diag.stack_var_addr   = stk_addr;
    g_xip_diag.vtor             = SCB->VTOR;
    g_xip_diag.sys_core_clock   = SystemCoreClock;
    g_xip_diag.rcc_sws          = (RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos;
    g_xip_diag.qspi_ccr         = QUADSPI->CCR;
    g_xip_diag.scb_ccr          = SCB->CCR;
    g_xip_diag.mpu_ctrl         = MPU->CTRL;

    g_xip_diag.in_qspi_range = (fn_addr    >= QSPI_MMAP_START) && (fn_addr    < QSPI_MMAP_END) &&
                               (const_addr >= QSPI_MMAP_START) && (const_addr < QSPI_MMAP_END);

    g_xip_diag.vtor_ok       = (g_xip_diag.vtor == QSPI_MMAP_START);

    g_xip_diag.clock_ok      = (g_xip_diag.sys_core_clock == 150000000UL) &&
                               (g_xip_diag.rcc_sws == 3UL); /* 3 = PLL1 */

    g_xip_diag.qspi_xip_ok   = ((g_xip_diag.qspi_ccr & QUADSPI_CCR_FMODE_Msk) == (3UL << QUADSPI_CCR_FMODE_Pos)) &&
                               ((g_xip_diag.qspi_ccr & QUADSPI_CCR_SIOO) != 0U);

    g_xip_diag.caches_ok     = ((g_xip_diag.scb_ccr & SCB_CCR_IC_Msk) != 0U) &&
                               ((g_xip_diag.scb_ccr & SCB_CCR_DC_Msk) != 0U);

    g_xip_diag.mpu_ok        = ((g_xip_diag.mpu_ctrl & MPU_CTRL_ENABLE_Msk) != 0U);

    const bool data_ram_ok   = (data_addr >= 0x20000000UL) && (data_addr < 0x24080000UL);
    const bool const_vals_ok = (s_xip_const[0] == 0x11223344UL) && (s_xip_const[3] == 0xDDEEFF00UL);
    g_xip_diag.scatter_ok    = data_ram_ok && const_vals_ok &&
                               (s_data_check == 0xCAFEBABEUL) && (s_bss_check == 0U);

    g_xip_diag.all_ok        = g_xip_diag.in_qspi_range &&
                               g_xip_diag.vtor_ok       &&
                               g_xip_diag.clock_ok      &&
                               g_xip_diag.qspi_xip_ok   &&
                               g_xip_diag.caches_ok     &&
                               g_xip_diag.mpu_ok        &&
                               g_xip_diag.scatter_ok;
}

void Task_Main(void *arg)
{
    (void)arg;

    __IO uint32_t stack_probe = 0x12345678UL;
    (void)stack_probe;

    led_pe3_init();
    xip_run_self_check(&stack_probe);

    const uint32_t period_ms = g_xip_diag.all_ok ? 1000U : 100U;
    bool led_state = false;

    for (;;)
    {
        led_state = !led_state;
        led_pe3_set(led_state);

        g_xip_diag.blink_cnt++;
        g_xip_diag.rtx_tick = osKernelGetTickCount();

        (void)osDelay(period_ms);
    }
}

void app_main(void)
{
    osKernelInitialize();

    static const osThreadAttr_t main_task_attr = {
        .name       = "Task_Main",
        .stack_size = 1024U
    };
    (void)osThreadNew(Task_Main, NULL, &main_task_attr);

    osKernelStart();

    for (;;)
    {
    }
}