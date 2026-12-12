#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f4xx_hal.h"  // 根据你的STM32型号修改（如f1/f7/h7）
#include <stdint.h>

/* 条件编译：是否使用FreeRTOS（根据项目实际情况开启/关闭） */
#define USE_FREERTOS 1  // 1=使用FreeRTOS，0=裸机

#if USE_FREERTOS
#include "cmsis_os.h"   // FreeRTOS的CMSIS-OS接口头文件
#endif

/************************** 硬件级延时函数（阻塞式） **************************/
/**
 * @brief  微秒级延时（基于SysTick，裸机/FreeRTOS均适用）
 * @param  us: 延时微秒数，范围：1 ~ 1000000
 * @retval 无
 */
void Delay_us(uint32_t us);

/**
 * @brief  毫秒级延时（基于SysTick，阻塞式，裸机推荐使用）
 * @param  ms: 延时毫秒数，范围：1 ~ 65535
 * @retval 无
 * @note   FreeRTOS环境下尽量使用 Delay_TaskMs 替代，避免阻塞任务调度
 */
void Delay_ms(uint32_t ms);

/************************** FreeRTOS任务级延时（非阻塞式） **************************/
#if USE_FREERTOS
/**
 * @brief  FreeRTOS任务级毫秒延时（非阻塞，仅挂起当前任务）
 * @param  ms: 延时毫秒数
 * @retval 无
 * @note   仅在FreeRTOS任务中调用，裸机环境下不可用
 */
void Delay_TaskMs(uint32_t ms);


#endif

#endif /* __DELAY_H */
