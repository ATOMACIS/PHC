#ifndef __PWM_H
#define __PWM_H

#include <stdint.h>

void PWM_Init(void);
/* 历史API继续接收0~100整数百分比，避免硬件测试页30%变成30个CCR计数。 */
void PWM_SetCompare1(uint16_t Compare);
void PWM_SetCompare2(uint16_t Compare);
/* 新API：无符号浮点百分比，最终在驱动内换算为CCR。 */
void PWM_SetDutyPercent(uint8_t channel, float percent);

#endif
