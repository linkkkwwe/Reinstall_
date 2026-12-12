#include "delay.h"

/* 全局变量：SysTick时钟周期（ns），由SystemCoreClock计算得出 */
static uint32_t g_systick_cycle_ns = 0;

/************************** 私有函数：初始化SysTick周期 **************************/
static void Delay_SysTickInit(void)
{
    if (g_systick_cycle_ns == 0)
    {
        /* 计算SysTick时钟周期（ns）：SystemCoreClock为CPU核心时钟（Hz） */
        g_systick_cycle_ns = (1000000000U / SystemCoreClock);
    }
}

/************************** 硬件级微秒延时实现 **************************/
void Delay_us(uint32_t us)
{
    if (us == 0) return;

    Delay_SysTickInit();

    uint32_t ticks = 0;
    uint32_t start = SysTick->VAL;  // 记录当前SysTick计数值
    uint32_t reload = SysTick->LOAD; // SysTick重载值（最大计数值）

    /* 计算需要的SysTick滴答数：us * 1000ns / 每个滴答的ns数 */
    ticks = (us * 1000U) / g_systick_cycle_ns;

    /* 防止溢出，若ticks超过reload则分多次延时 */
    while (ticks > 0)
    {
        uint32_t current = SysTick->VAL;
        uint32_t diff = (start > current) ? (start - current) : (reload - current + start);

        if (diff >= ticks)
        {
            ticks = 0;
        }
        else
        {
            ticks -= diff;
            start = current;
        }
    }
}

/************************** 硬件级毫秒延时实现 **************************/
void Delay_ms(uint32_t ms)
{
    if (ms == 0) return;

    /* 毫秒延时基于微秒延时实现，减少代码冗余 */
    for (uint32_t i = 0; i < ms; i++)
    {
        Delay_us(1000);
    }
}

/************************** FreeRTOS任务级延时实现 **************************/
#if USE_FREERTOS
void Delay_TaskMs(uint32_t ms)
{
    if (ms == 0) return;
    /* 转换毫秒为FreeRTOS滴答数，调用vTaskDelay（非阻塞） */
    vTaskDelay(pdMS_TO_TICKS(ms));
}


#endif