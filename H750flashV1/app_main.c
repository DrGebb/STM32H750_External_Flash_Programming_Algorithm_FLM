#include "app_main.h"
#include "qspi_h750.h"

#define TEST_ADDR   0x000000UL
#define TEST_LEN    300U        /* Специально > 256 Б для проверки перехлёста страницы */

volatile PY25Q_Status_t g_qspi_st      = PY25Q_OK;
volatile bool           g_qspi_test_ok = false;

static uint8_t s_tx[TEST_LEN];
static uint8_t s_rx[TEST_LEN];

static bool run_qspi_stage2_test(void)
{
    g_qspi_st = PY25Q_Init();
    if (g_qspi_st != PY25Q_OK) { return false; }

    g_qspi_st = PY25Q_ReadInfo(&g_py25q_info);
    if (g_qspi_st != PY25Q_OK) { return false; }

    g_qspi_st = PY25Q_EnsureQuad();
    if (g_qspi_st != PY25Q_OK) { return false; }

    /* 1. Стираем первый сектор (4 КБ) и проверяем, что там 0xFF */
    g_qspi_st = PY25Q_EraseSector4K(TEST_ADDR);
    if (g_qspi_st != PY25Q_OK) { return false; }

    g_qspi_st = PY25Q_Read(TEST_ADDR, s_rx, TEST_LEN);
    if (g_qspi_st != PY25Q_OK) { return false; }
    for (uint32_t i = 0U; i < TEST_LEN; i++)
    {
        if (s_rx[i] != 0xFFU) { return false; }
    }

    /* 2. Записываем 300 байт паттерна через 0x32 (1-1-4) */
    for (uint32_t i = 0U; i < TEST_LEN; i++)
    {
        s_tx[i] = (uint8_t)(i ^ 0xA5U);
    }

    g_qspi_st = PY25Q_Write(TEST_ADDR, s_tx, TEST_LEN);
    if (g_qspi_st != PY25Q_OK) { return false; }

    /* 3. Читаем обратно через 0xEB (Indirect 1-4-4) и сверяем */
    g_qspi_st = PY25Q_Read(TEST_ADDR, s_rx, TEST_LEN);
    if (g_qspi_st != PY25Q_OK) { return false; }
    for (uint32_t i = 0U; i < TEST_LEN; i++)
    {
        if (s_rx[i] != s_tx[i]) { return false; }
    }

    /* 4. Включаем Memory-Mapped и сверяем с 0x90000000 */
    g_qspi_st = PY25Q_EnableMemoryMapped();
    if (g_qspi_st != PY25Q_OK) { return false; }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr((void *)(PY25Q_MMAP_ADDR + TEST_ADDR), (int32_t)TEST_LEN);
    }
#endif

    const volatile uint8_t *mmap_ptr = (const volatile uint8_t *)(PY25Q_MMAP_ADDR + TEST_ADDR);
    for (uint32_t i = 0U; i < TEST_LEN; i++)
    {
        if (mmap_ptr[i] != s_tx[i]) { return false; }
    }

    return true;
}

void Task_Main(void *arg)
{
    (void)arg;

    g_qspi_test_ok = run_qspi_stage2_test();

    for (;;)
    {
        osDelay(1000U);
    }
}





static const osThreadAttr_t main_task_attr = {
    .name       = "Task_Main",
    .stack_size = 1024U
};


void app_main(void) {

osKernelInitialize();

osThreadNew(Task_Main, NULL, &main_task_attr);

osKernelStart();

    for (;;) {
    }
}
