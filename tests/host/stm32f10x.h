#ifndef PHC_HOST_STM32F10X_H
#define PHC_HOST_STM32F10X_H
#include <stdint.h>

/* Host-only hardware boundary. Never include this directory in Keil. */
extern uint32_t HostPrimask;
static inline uint32_t __get_PRIMASK(void) {return HostPrimask;}
static inline void __disable_irq(void) {HostPrimask = 1;}
static inline void __set_PRIMASK(uint32_t mask) {HostPrimask = mask;}
#define SET 1
#define TIM1 ((void *)1)
#define TIM_IT_Update 1U
int TIM_GetITStatus(void *timer, unsigned interrupt);
void TIM_ClearITPendingBit(void *timer, unsigned interrupt);
#define TIM2 ((void *)2)
#define GPIOA ((void *)3)
#define GPIOB ((void *)4)
#define ENABLE 1U
#define RCC_APB1Periph_TIM2 1U
#define RCC_APB2Periph_GPIOA 2U
#define RCC_APB2Periph_GPIOB 4U
#define GPIO_Mode_AF_PP 1U
#define GPIO_Mode_Out_PP 2U
#define GPIO_Speed_50MHz 50U
#define GPIO_Pin_0 (1U << 0)
#define GPIO_Pin_1 (1U << 1)
#define GPIO_Pin_12 (1U << 12)
#define GPIO_Pin_13 (1U << 13)
#define GPIO_Pin_14 (1U << 14)
#define GPIO_Pin_15 (1U << 15)
#define TIM_CKD_DIV1 0U
#define TIM_CounterMode_Up 0U
#define TIM_OCMode_PWM1 6U
#define TIM_OCPolarity_High 0U
#define TIM_OutputState_Enable 1U
#define TIM_OCPreload_Enable 1U
typedef struct {unsigned GPIO_Mode, GPIO_Pin, GPIO_Speed;} GPIO_InitTypeDef;
typedef struct {
    unsigned TIM_ClockDivision, TIM_CounterMode, TIM_Period;
    unsigned TIM_Prescaler, TIM_RepetitionCounter;
} TIM_TimeBaseInitTypeDef;
typedef struct {unsigned TIM_OCMode, TIM_OCPolarity, TIM_OutputState, TIM_Pulse;} TIM_OCInitTypeDef;
void RCC_APB1PeriphClockCmd(unsigned peripheral, unsigned enabled);
void RCC_APB2PeriphClockCmd(unsigned peripheral, unsigned enabled);
void GPIO_Init(void *port, GPIO_InitTypeDef *config);
void GPIO_SetBits(void *port, unsigned pins);
void GPIO_ResetBits(void *port, unsigned pins);
void TIM_InternalClockConfig(void *timer);
void TIM_TimeBaseInit(void *timer, TIM_TimeBaseInitTypeDef *config);
void TIM_OCStructInit(TIM_OCInitTypeDef *config);
void TIM_OC1Init(void *timer, TIM_OCInitTypeDef *config);
void TIM_OC2Init(void *timer, TIM_OCInitTypeDef *config);
void TIM_OC1PreloadConfig(void *timer, unsigned enabled);
void TIM_OC2PreloadConfig(void *timer, unsigned enabled);
void TIM_ARRPreloadConfig(void *timer, unsigned enabled);
void TIM_Cmd(void *timer, unsigned enabled);
void TIM_SetCompare1(void *timer, uint16_t ticks);
void TIM_SetCompare2(void *timer, uint16_t ticks);
#endif
