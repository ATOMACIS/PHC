#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Compile the real drivers; stub only the STM32 peripheral API. */
#include "../Hardware/PWM.c"
#include "../Hardware/Motor.c"

static TIM_TimeBaseInitTypeDef HostTimeBase;
static uint16_t HostCCR[2];
static unsigned HostPins, HostPreload, HostRunning;
void RCC_APB1PeriphClockCmd(unsigned p, unsigned e) {(void)p; assert(e == ENABLE);}
void RCC_APB2PeriphClockCmd(unsigned p, unsigned e) {(void)p; assert(e == ENABLE);}
void GPIO_Init(void *port, GPIO_InitTypeDef *c) {(void)port; assert(c->GPIO_Speed == 50U);}
void GPIO_SetBits(void *port, unsigned pins) {assert(port == GPIOB); HostPins |= pins;}
void GPIO_ResetBits(void *port, unsigned pins) {assert(port == GPIOB); HostPins &= ~pins;}
void TIM_InternalClockConfig(void *t) {assert(t == TIM2);}
void TIM_TimeBaseInit(void *t, TIM_TimeBaseInitTypeDef *c) {assert(t == TIM2); HostTimeBase = *c;}
void TIM_OCStructInit(TIM_OCInitTypeDef *c) {memset(c, 0, sizeof *c);}
void TIM_OC1Init(void *t, TIM_OCInitTypeDef *c)
{assert(t == TIM2 && c->TIM_OCMode == TIM_OCMode_PWM1); HostCCR[0] = (uint16_t)c->TIM_Pulse;}
void TIM_OC2Init(void *t, TIM_OCInitTypeDef *c)
{assert(t == TIM2 && c->TIM_OCMode == TIM_OCMode_PWM1); HostCCR[1] = (uint16_t)c->TIM_Pulse;}
void TIM_OC1PreloadConfig(void *t, unsigned e) {assert(t == TIM2 && e == 1U); HostPreload |= 1U;}
void TIM_OC2PreloadConfig(void *t, unsigned e) {assert(t == TIM2 && e == 1U); HostPreload |= 2U;}
void TIM_ARRPreloadConfig(void *t, unsigned e) {assert(t == TIM2 && e == 1U); HostPreload |= 4U;}
void TIM_Cmd(void *t, unsigned e) {assert(t == TIM2); HostRunning = e;}
void TIM_SetCompare1(void *t, uint16_t ticks) {assert(t == TIM2); HostCCR[0] = ticks;}
void TIM_SetCompare2(void *t, uint16_t ticks) {assert(t == TIM2); HostCCR[1] = ticks;}

int main(void)
{
    unsigned d, i;
    float x, y, previous;
    Motor_Init();
    assert(HostTimeBase.TIM_Prescaler == 0 && HostTimeBase.TIM_Period == 3599);
    assert(72000000U / (HostTimeBase.TIM_Period + 1U) == 20000U);
    assert(HostPreload == 7U && HostRunning == ENABLE);
    assert(HostCCR[0] == 0 && HostCCR[1] == 0);
    Motor_SetPWM(1, 30);
    assert(HostCCR[0] == 1080 && (HostPins & (GPIO_Pin_12 | GPIO_Pin_13)) == GPIO_Pin_12);
    Motor_SetPWM(1, -30);
    assert(HostCCR[0] == 1080 && (HostPins & (GPIO_Pin_12 | GPIO_Pin_13)) == GPIO_Pin_13);
    Motor_SetPWM(2, 30);
    assert(HostCCR[1] == 1080 && (HostPins & (GPIO_Pin_14 | GPIO_Pin_15)) == GPIO_Pin_15);
    Motor_SetPWM(2, -30);
    assert(HostCCR[1] == 1080 && (HostPins & (GPIO_Pin_14 | GPIO_Pin_15)) == GPIO_Pin_14);
    Motor_SetPWMFloat(1, 0.90f);
    assert(HostCCR[0] == 32); /* old integer conversion gave zero */
    Motor_SetPWMFloat(2, -1.05f);
    assert(HostCCR[1] == 38);
    Motor_SetPWMFloat(1, 150.0f);
    assert(HostCCR[0] == 3600);
    Motor_SetPWMFloat(1, NAN);
    assert(HostCCR[0] == 0);
    Motor_SetPWMFloat(2, -INFINITY);
    assert(HostCCR[1] == 0);
    PWM_SetCompare1(30U);
    PWM_SetCompare2(100U);
    assert(HostCCR[0] == 1080 && HostCCR[1] == 3600);
    puts("PASS: real driver fractional PWM, 20kHz setup, preload and legacy units/polarity");

    for (d = 0; d <= 40; ++d)
    {
        previous = 0.0f;
        for (i = 0; i <= 100000; ++i)
        {
            x = (float)i / 1000.0f;
            y = MotorOutput_Map(x, (float)d);
            assert(y >= previous - 0.00001f && y >= 0.0f && y <= 100.0f);
            assert(fabsf(MotorOutput_Map(-x, (float)d) + y) < 0.00001f);
            /* In the blend region derivative <=1+0.75D, elsewhere <=1. */
            assert(y - previous <= 0.032f);
            previous = y;
        }
        assert(MotorOutput_Map(0.0f, (float)d) == 0.0f);
        assert(MotorOutput_Map(100.0f, (float)d) == 100.0f);
    }
    assert(MotorOutput_Map(0.001f, 8.0f) < 0.002f);
    assert(MotorOutput_Map(NAN, 8.0f) == 0.0f);
    assert(MotorOutput_Map(INFINITY, 8.0f) == 0.0f);
    assert(MotorOutput_Map(1.0f, NAN) == 1.0f);
    assert(MotorOutput_Compensate(0U, 10.0f, 8.0f) == 0.0f);
    Motor_SetPWMFloat(1U, MotorOutput_Compensate(1U, 0.90f, 8.0f));
    assert(HostCCR[0] > 32 && HostCCR[0] < 288); /* preserves fraction without hard 8% floor */
    printf("PASS: continuous odd monotone compensation, D=0..40; raw .90%% maps to %u ticks\n", HostCCR[0]);
    Motor_SetPWMFloat(1U, MotorOutput_Compensate(1U, 0.90f, 3.0f));
    assert(HostCCR[0] == 78); /* round4 motion has less small-signal boost */
    Motor_SetPWMFloat(1U, MotorOutput_Compensate(1U, 0.90f, 8.0f));
    assert(HostCCR[0] == 154); /* baseline and hold retain round3 response */
    puts("PASS: motion D=3 reduces boost; baseline D=8 response preserved");
    return 0;
}
