#ifndef REINSTALL_TASKS_H
#define REINSTALL_TASKS_H

#include <stdbool.h>

/**
 * @brief 按 REINSTALL_*_COMMISSIONED 开关创建各模块独立 FreeRTOS 任务。
 * @return 全部创建成功返回 true；任一 osThreadNew 失败返回 false。
 */
bool reinstall_tasks_create(void);

#endif /* REINSTALL_TASKS_H */
