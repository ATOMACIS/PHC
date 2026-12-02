#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

void Motor_Init(void);
/* 整数接口保留给原硬件测试页，仍表示带符号百分比。 */
void Motor_SetPWM(uint8_t n, int16_t Duty);
/* 控制环使用浮点接口；补偿由上层执行一次，此处只处理方向和最终PWM换算。 */
void Motor_SetPWMFloat(uint8_t n, float Duty);

#endif
