#include "RGB.h"


/**
 * @brief  控制RGB引脚高低电平以切换颜色
 * @param  color 目标颜色枚举
 */
void RGB_SetColor(RGB_Color_t color) 
{
    // 1. 每次切换颜色前，先关闭所有LED，防止颜色叠加错误
    HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_RESET);

    // 2. 根据枚举值点亮对应的引脚
    switch (color) 
    {
        case RGB_RED:
            HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_GREEN:
            HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_BLUE:
            HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_YELLOW: // 红色 + 绿色
            HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_MAGENTA: // 红色 + 蓝色
            HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_CYAN: // 绿色 + 蓝色
            HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_WHITE: // 红 + 绿 + 蓝
            HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET);
            break;
            
        case RGB_OFF:
        default:
            // 前面已经全部置为 OFF，直接跳出即可
            break; 
    }
}