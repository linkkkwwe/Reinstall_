/*
 * IntelliSense 兼容层 —— 仅供 VS Code 的 C/C++ 插件索引使用，不参与 Keil 编译。
 *
 * __packed / __weak / __align 是 ARM Compiler 5 (armcc) 的编译器关键字，
 * 不是宏。armcc 天生认识它们，所以 Keil 里编译正常；
 * 但 IntelliSense 用的是 arm-none-eabi-gcc，不认识这些关键字，
 * 会把它们当成未定义标识符 —— 于是 typedef __packed struct {...} XXX_t; 整条解析失败，
 * 之后所有引用 XXX_t 的地方都报"未定义标识符"。
 *
 * 这里把它们映射成 GCC 的等价写法（与 stm32f4xx_hal_def.h 里的处理方式一致）。
 *
 * 注意：这个文件不能在 application/struct_typedef.h 或 arm_control.h 里直接 include，
 * 那样同样会被 Keil 用 armcc 编译时读到，造成重复定义。只能由编辑器强制包含。
 */
#ifndef __ARMCC_COMPAT_H
#define __ARMCC_COMPAT_H

#ifndef __packed
#define __packed __attribute__((packed))
#endif

#ifndef __weak
#define __weak __attribute__((weak))
#endif

#ifndef __align
#define __align(n) __attribute__((aligned(n)))
#endif

#endif /* __ARMCC_COMPAT_H */
