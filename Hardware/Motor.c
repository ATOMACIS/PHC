#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "Motor.h"
#include "MotorOutput.h"

void Motor_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	PWM_Init();
}

void Motor_SetPWM(uint8_t n, int16_t Duty)
{
	Motor_SetPWMFloat(n, (float)Duty);
}

void Motor_SetPWMFloat(uint8_t n, float Duty)
{
	Duty = MotorOutput_Sanitize(Duty);
	/* 保留商家原来的镜像方向接法，改变的是分辨率，不是物理方向。 */
	if (n == 1)
	{
		if (Duty >= 0)
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_13);
			GPIO_SetBits(GPIOB, GPIO_Pin_12);
			PWM_SetDutyPercent(1U, Duty);
		}
		else
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_13);
			GPIO_ResetBits(GPIOB, GPIO_Pin_12);
			PWM_SetDutyPercent(1U, -Duty);
		}
	}
	else if (n == 2)
	{
		if (Duty >= 0)
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_15);
			GPIO_ResetBits(GPIOB, GPIO_Pin_14);
			PWM_SetDutyPercent(2U, Duty);
		}
		else
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_15);
			GPIO_SetBits(GPIOB, GPIO_Pin_14);
			PWM_SetDutyPercent(2U, -Duty);
		}
	}
	
}
