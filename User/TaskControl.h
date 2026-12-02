#ifndef __TASK_CONTROL_H
#define __TASK_CONTROL_H

#include <stdint.h>
#include "PID.h"

/* 总曲线延长到8秒，保持0.60转/秒目标；第五轮加强倾角与积分，不改变巡航轮速目标。 */
#define TASK_CRUISE_RPS       0.60f
#define TASK_TOTAL_MS         8000U   //8秒总给定：0.8秒起步+6.6秒巡航+0.6秒减速
#define TASK_ACCEL_MS         800U
#define TASK_DECEL_MS         600U
#define TASK_DECEL_START_MS   (TASK_TOTAL_MS - TASK_DECEL_MS)

/* 保留0=前进、2=减速、1=保持的编号；进入1前必须完成停稳确认和参考交接。 */
#define TASK_PHASE_MOVE       0U
#define TASK_PHASE_HOLD       1U
#define TASK_PHASE_DECEL      2U
/* 8秒速度曲线结束不等于实车停稳，增加两个可观察的交接阶段。 */
#define TASK_PHASE_STOPPING   3U
#define TASK_PHASE_REBASE     4U

#define TASK_STOP_SPEED_RPS   0.10f
#define TASK_STOP_QUIET_MS    300U
#define TASK_HOLD_REBASE_MS   500U
#define TASK_ENCODER_CPR      408.0f

/* 第五轮：按实车反馈加强任务推进，不改FLASH里的原地平衡参数。
 * Ki从0.05提高到0.15：同样轮速误差下，积分累积速度为上一轮3倍。
 * 倾角权限从±4°增至±8°；这是可用上限，不是强制固定倾角。
 * 最终倾角斜率从平衡态现场0.5提高到任务1°/50ms，仍然限制突变。
 * 连续补偿保持3，避免本轮同时增大电机小信号补偿增益。
 * 所有参数仍用500ms混合，停车确认后恢复原平衡配置。 */
#define TASK_SPEED_KI         0.15f
#define TASK_TILT_LIMIT_DEG   8.0f
#define TASK_ANGLE_STEP_DEG   1.0f
#define TASK_COMP_PERCENT     3.0f
#define TASK_TUNING_BLEND_MS  500U

#define TASK_PI_LIMITED       0x01U
#define TASK_PI_I_BLOCKED     0x02U

static inline float TaskControl_TargetRps(uint16_t elapsed_ms, float cruise_rps,
                                   int8_t direction, uint8_t *phase)
{
    float magnitude;
    if (elapsed_ms >= TASK_TOTAL_MS)
    {
        *phase = TASK_PHASE_HOLD;
        return 0.0f;
    }
    if (elapsed_ms < TASK_ACCEL_MS)
    {
        *phase = TASK_PHASE_MOVE;
        magnitude = cruise_rps * (float)elapsed_ms / (float)TASK_ACCEL_MS;
    }
    else if (elapsed_ms < TASK_DECEL_START_MS)
    {
        *phase = TASK_PHASE_MOVE;
        magnitude = cruise_rps;
    }
    else
    {
        *phase = TASK_PHASE_DECEL;
        magnitude = cruise_rps * (float)(TASK_TOTAL_MS - elapsed_ms)
                    / (float)TASK_DECEL_MS;
    }
    return (direction < 0) ? -magnitude : magnitude;
}

static inline float TaskControl_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum) {return maximum;}
    if (value < minimum) {return minimum;}
    return value;
}

/* 每个角度周期更新整数进度，避免浮点累加使500ms变成510ms。
 * motion_active=1：向任务参数靠近；=0：向原平衡参数恢复。
 * 是否确认停稳由停车状态决定，不因8秒到时而提前减弱制动能力。 */
static inline uint16_t TaskControl_TuningAdvance(uint16_t progress_ms,
                                                 uint8_t motion_active,
                                                 uint16_t sample_ms)
{
    if (progress_ms > TASK_TUNING_BLEND_MS) {progress_ms = TASK_TUNING_BLEND_MS;}
    if (motion_active)
    {
        if (sample_ms >= TASK_TUNING_BLEND_MS - progress_ms)
        {
            return TASK_TUNING_BLEND_MS;
        }
        return (uint16_t)(progress_ms + sample_ms);
    }
    return (sample_ms >= progress_ms) ? 0U : (uint16_t)(progress_ms - sample_ms);
}

static inline float TaskControl_TuningValue(float balance_value, float task_value,
                                           uint16_t progress_ms)
{
    float weight = TaskControl_Clamp((float)progress_ms / TASK_TUNING_BLEND_MS,
                                    0.0f, 1.0f);
    return balance_value + weight * (task_value - balance_value);
}

static inline void TaskControl_ApplySpeedTuning(PID_t *p, uint16_t progress_ms,
                                               float balance_ki, float balance_limit)
{
    p->Ki = TaskControl_TuningValue(balance_ki, TASK_SPEED_KI, progress_ms);
    p->OutMax = TaskControl_TuningValue(balance_limit, TASK_TILT_LIMIT_DEG, progress_ms);
    p->OutMin = -p->OutMax;
    /* IOut已经是输出单位“度”，改变Ki不能再按比例缩放或清零它。
     * 下一速度采样继续由原抗饱和/停车交接算法处理积分。 */
}

/* 任务和平衡共用这一处最终目标限制；limit必须取速度PI的有效OutMax，
 * 不能再固定用Tune_SOut，否则任务±8°会被平衡态±2°再次裁掉。 */
static inline float TaskControl_AngleTarget(float request, float current,
                                           float limit, float max_step)
{
    float target = TaskControl_Clamp(request, -limit, limit);
    if (target - current > max_step) {return current + max_step;}
    if (current - target > max_step) {return current - max_step;}
    return target;
}

/* Task speed loop only. The original PID_Update remains used in balance mode
 * and for the angle/turn loops. Allow integral unwinding at saturation. */
static inline uint8_t TaskControl_SpeedUpdate(PID_t *p)
{
    float previous_i, candidate_i, candidate_out, delta_i, output;
    uint8_t flags = 0;

    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;
    p->POut = p->Kp * p->Error0;
    p->DOut = -p->Kd * (p->Actual - p->Actual1);

    previous_i = TaskControl_Clamp(p->IOut, p->OutMin, p->OutMax);
    if (p->Ki == 0.0f)
    {
        p->IOut = 0.0f;
    }
    else
    {
        candidate_i = TaskControl_Clamp(previous_i + p->Ki * p->Error0,
                                       p->OutMin, p->OutMax);
        candidate_out = p->POut + candidate_i + p->DOut;
        if (candidate_out > 0.0f) {candidate_out += p->OutOffset;}
        else if (candidate_out < 0.0f) {candidate_out -= p->OutOffset;}
        delta_i = candidate_i - previous_i;
        if ((candidate_out > p->OutMax && delta_i > 0.0f)
            || (candidate_out < p->OutMin && delta_i < 0.0f))
        {
            p->IOut = previous_i;
            flags |= TASK_PI_I_BLOCKED;
        }
        else
        {
            p->IOut = candidate_i;
        }
    }

    output = p->POut + p->IOut + p->DOut;
    if (output > 0.0f) {output += p->OutOffset;}
    else if (output < 0.0f) {output -= p->OutOffset;}
    if (output >= p->OutMax || output <= p->OutMin)
    {
        flags |= TASK_PI_LIMITED;
    }
    p->Out = TaskControl_Clamp(output, p->OutMin, p->OutMax);
    p->Actual1 = p->Actual;
    return flags;
}

typedef struct {
    float EntryI;             /* 进入任务前的原地平衡积分补偿，单位：度。 */
    float StopI;              /* 确认停稳时的积分，用于连续交接而非硬清零。 */
    uint32_t HoldCount;       /* 本次停车位置；计数按无符号模2^32累计。 */
    uint16_t QuietMs;
    uint16_t RebaseMs;
    uint8_t HoldActive;
} TaskParking_t;

static inline void TaskControl_ParkingInit(TaskParking_t *state, float entry_i)
{
    state->EntryI = entry_i;
    state->StopI = 0.0f;
    state->HoldCount = 0U;
    state->QuietMs = 0U;
    state->RebaseMs = 0U;
    state->HoldActive = 0U;
}

static inline int32_t TaskControl_CountDelta(uint32_t count, uint32_t origin)
{
    uint32_t delta = count - origin;
    /* 使用模计数处理正反转和跨零；两次参考间位移须小于2^31计数。
     * 避免直接把超出INT32_MAX的无符号值转换为有符号值。 */
    if (delta <= 0x7FFFFFFFU) {return (int32_t)delta;}
    return -(int32_t)(0xFFFFFFFFU - delta) - 1;
}

static inline uint8_t TaskControl_ParkingUpdate(PID_t *p, TaskParking_t *state,
                                               uint32_t count, uint16_t sample_ms,
                                               uint8_t *phase)
{
    float speed, target_i, alpha, output;
    int32_t position_counts;
    uint8_t flags = 0;
    p->Target = 0.0f;
    speed = (p->Actual < 0.0f) ? -p->Actual : p->Actual;

    if (!state->HoldActive)
    {
        *phase = TASK_PHASE_STOPPING;
        if (speed <= TASK_STOP_SPEED_RPS)
        {
            if (state->QuietMs < TASK_STOP_QUIET_MS)
            {
                state->QuietMs = (uint16_t)(state->QuietMs + sample_ms);
            }
        }
        else {state->QuietMs = 0U;}
        if (state->QuietMs < TASK_STOP_QUIET_MS)
        {
            /* 尚未停稳时继续正常零速制动，不伪报任务已完成。 */
            return TaskControl_SpeedUpdate(p);
        }
        state->HoldActive = 1U;
        state->HoldCount = count; /* 只锁定一次，之后被推开要回到这里。 */
        state->StopI = p->IOut;
        state->RebaseMs = 0U;
    }

    position_counts = TaskControl_CountDelta(count, state->HoldCount);
    /* 原速度PI未乘dt：在v_ref=0时，I=I0-Ki*累计位移(转)/采样周期(秒)。
     * 因此保持段用实际累计计数显式重建同一个“位置记忆”，参考点改为
     * 刚才停稳的位置；不再携带本次前进未完成的指令行程误差。
     * 此处已经包含位移积分，不能再调用SpeedUpdate重复累加一次速度误差。 */
    target_i = 0.0f;
    if (p->Ki != 0.0f && sample_ms != 0U)
    {
        target_i = state->EntryI - p->Ki * (float)position_counts
                   / (TASK_ENCODER_CPR * ((float)sample_ms / 1000.0f));
    }
    target_i = TaskControl_Clamp(target_i, p->OutMin, p->OutMax);
    alpha = (float)state->RebaseMs / (float)TASK_HOLD_REBASE_MS;
    if (alpha >= 1.0f)
    {
        alpha = 1.0f;
        *phase = TASK_PHASE_HOLD;
    }
    else {*phase = TASK_PHASE_REBASE;}

    p->Error1 = p->Error0;
    p->Error0 = -p->Actual;
    p->POut = p->Kp * p->Error0;
    p->DOut = -p->Kd * (p->Actual - p->Actual1);
    /* 500ms从停车时积分平滑移交到新的保持参考，不清零角度环积分。
     * 下游原有倾角斜率限制继续生效。 */
    p->IOut = TaskControl_Clamp(state->StopI + alpha * (target_i - state->StopI),
                              p->OutMin, p->OutMax);
    output = p->POut + p->IOut + p->DOut;
    if (output > 0.0f) {output += p->OutOffset;}
    else if (output < 0.0f) {output -= p->OutOffset;}
    if (output >= p->OutMax || output <= p->OutMin) {flags |= TASK_PI_LIMITED;}
    p->Out = TaskControl_Clamp(output, p->OutMin, p->OutMax);
    p->Actual1 = p->Actual;
    if (state->RebaseMs < TASK_HOLD_REBASE_MS)
    {
        state->RebaseMs = (uint16_t)(state->RebaseMs + sample_ms);
        if (state->RebaseMs > TASK_HOLD_REBASE_MS) {state->RebaseMs = TASK_HOLD_REBASE_MS;}
    }
    return flags;
}

#endif
