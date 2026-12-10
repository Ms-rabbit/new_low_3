#ifndef __RGB_H
#define __RGB_H

#include "main.h"


/* =========================================
 * 颜色枚举定义
 * ========================================= */
typedef enum {
    RGB_OFF = 0,    // 关闭/黑色
    RGB_RED,        // 红色
    RGB_GREEN,      // 绿色
    RGB_BLUE,       // 蓝色
    RGB_YELLOW,     // 黄色 (红+绿)
    RGB_MAGENTA,    // 紫色/品红 (红+蓝)
    RGB_CYAN,       // 青色 (绿+蓝)
    RGB_WHITE       // 白色 (红+绿+蓝)
} RGB_Color_t;

/* =========================================
 * 函数声明
 * ========================================= */
/**
 * @brief  设置RGB LED的颜色
 * @param  color: 目标颜色 (来自 RGB_Color_t 枚举)
 */
void RGB_SetColor(RGB_Color_t color);

#endif /* __RGB_H */
