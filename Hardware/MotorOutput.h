#ifndef __MOTOR_OUTPUT_H
#define __MOTOR_OUTPUT_H

#include <stdint.h>
#include <float.h>

/* TIM2时钟为72MHz：PSC=0、ARR=3599，仍为20kHz。
 * 控制量始终使用带符号的百分比；仅最后一步换成0~3600个定时器计数。
 * 1个计数约0.02778%，不再提前把0.90%截断成0%。 */
#define MOTOR_PWM_PERIOD_TICKS  3600U
#define MOTOR_BLEND_PERCENT     2.0f

/* 四个方向的补偿微调，单位都是“百分比点”，初始为0，不能凭空假定左右相同。
 * 实测后分别填写；POS/NEG是Motor_SetPWM的命令符号，不是未经确认的物理前后。
 * 基础幅值仍取原来的Tune_Dead，FLASH布局不变，但不再表示非零输出的硬下限。 */
#define MOTOR_L_POS_TRIM        0.0f
#define MOTOR_L_NEG_TRIM        0.0f
#define MOTOR_R_POS_TRIM        0.0f
#define MOTOR_R_NEG_TRIM        0.0f

static inline float MotorOutput_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum) {return maximum;}
    if (value < minimum) {return minimum;}
    return value;
}

static inline float MotorOutput_Sanitize(float percent)
{
    /* 非有限控制量不允许转换成整数CCR，避免未定义转换驱动电机。 */
    if (percent != percent || percent > FLT_MAX || percent < -FLT_MAX)
    {
        return 0.0f;
    }
    return MotorOutput_Clamp(percent, -100.0f, 100.0f);
}

static inline float MotorOutput_Map(float command, float compensation)
{
    float magnitude, weight, blend, output;
    command = MotorOutput_Sanitize(command);
    if (command == 0.0f) {return 0.0f;}
    if (compensation != compensation) {compensation = 0.0f;}
    compensation = MotorOutput_Clamp(compensation, 0.0f, 40.0f);
    magnitude = (command < 0.0f) ? -command : command;

    /* 平滑过渡：0~2%的输入内逐渐引入补偿，避免0→8%的硬跳变。
     * w限制到0~1，s=w²(3-2w)在两端斜率为0。
     * y=a + D*s*(1-a/100)，故0→0、100→100，且在有效参数范围内单调。
     * 这只是连续补偿曲线，不能保证低于电机静摩擦门槛的命令一定能转动。 */
    weight = MotorOutput_Clamp(magnitude / MOTOR_BLEND_PERCENT, 0.0f, 1.0f);
    blend = weight * weight * (3.0f - 2.0f * weight);
    output = magnitude + compensation * blend * (1.0f - magnitude / 100.0f);
    output = MotorOutput_Clamp(output, 0.0f, 100.0f);
    return (command < 0.0f) ? -output : output;
}

static inline float MotorOutput_Compensate(uint8_t wheel, float command, float base)
{
    float trim;
    if (wheel == 1U)
    {
        trim = (command < 0.0f) ? MOTOR_L_NEG_TRIM : MOTOR_L_POS_TRIM;
    }
    else if (wheel == 2U)
    {
        trim = (command < 0.0f) ? MOTOR_R_NEG_TRIM : MOTOR_R_POS_TRIM;
    }
    else {return 0.0f;}
    return MotorOutput_Map(command, base + trim);
}

static inline uint16_t MotorOutput_ToTicks(float percent)
{
    float magnitude;
    percent = MotorOutput_Sanitize(percent);
    magnitude = (percent < 0.0f) ? -percent : percent;
    /* 先保留浮点精度，最后按最近计数舍入；100%对应CCR=ARR+1。 */
    return (uint16_t)(magnitude * ((float)MOTOR_PWM_PERIOD_TICKS / 100.0f) + 0.5f);
}

static inline int16_t MotorOutput_SignedTicks(float percent)
{
    int16_t ticks = (int16_t)MotorOutput_ToTicks(percent);
    return (percent < 0.0f) ? (int16_t)-ticks : ticks;
}

static inline int16_t MotorOutput_RoundPercent(float percent)
{
    percent = MotorOutput_Sanitize(percent);
    return (int16_t)(percent + ((percent < 0.0f) ? -0.5f : 0.5f));
}

#endif
