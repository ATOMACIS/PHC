#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "TaskControl.h"

static void near_value(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.00001f);
}

static PID_t speed_pid(void)
{
    PID_t p = {0};
    p.Kp = 2.0f;
    p.Ki = 0.02f;
    p.OutMin = -2.0f;
    p.OutMax = 2.0f;
    return p;
}

int main(void)
{
    uint8_t phase, flags;
    unsigned time;
    float previous, value, revolutions = 0.0f;
    PID_t p;

    assert(TASK_TOTAL_MS == 8000U);
    near_value(TASK_CRUISE_RPS, 0.60f);
    near_value(TaskControl_TargetRps(0, TASK_CRUISE_RPS, -1, &phase), 0.0f);
    assert(phase == TASK_PHASE_MOVE);
    near_value(TaskControl_TargetRps(800, TASK_CRUISE_RPS, -1, &phase), -TASK_CRUISE_RPS);
    near_value(TaskControl_TargetRps(TASK_DECEL_START_MS - 1U, TASK_CRUISE_RPS, -1, &phase), -TASK_CRUISE_RPS);
    assert(phase == TASK_PHASE_MOVE);
    near_value(TaskControl_TargetRps(TASK_DECEL_START_MS, TASK_CRUISE_RPS, -1, &phase), -TASK_CRUISE_RPS);
    assert(phase == TASK_PHASE_DECEL);
    near_value(TaskControl_TargetRps(TASK_DECEL_START_MS + TASK_DECEL_MS / 2U, TASK_CRUISE_RPS, -1, &phase), -TASK_CRUISE_RPS * 0.5f);
    near_value(TaskControl_TargetRps(TASK_TOTAL_MS, TASK_CRUISE_RPS, -1, &phase), 0.0f);
    assert(phase == TASK_PHASE_HOLD);
    near_value(TaskControl_TargetRps(65535, TASK_CRUISE_RPS, -1, &phase), 0.0f);
    assert(phase == TASK_PHASE_HOLD);

    /* No early command disappearance; both installation directions work. */
    for (time = 1; time < TASK_TOTAL_MS; ++time)
    {
        value = TaskControl_TargetRps((uint16_t)time, TASK_CRUISE_RPS, -1, &phase);
        assert(value < 0.0f && value >= -TASK_CRUISE_RPS - 0.000001f);
        near_value(TaskControl_TargetRps((uint16_t)time, TASK_CRUISE_RPS, 1, &phase), -value);
    }

    previous = 0.0f;
    for (time = 50; time <= TASK_TOTAL_MS; time += 50)
    {
        value = TaskControl_TargetRps((uint16_t)time, TASK_CRUISE_RPS, 1, &phase);
        if (time <= TASK_ACCEL_MS) {assert(value >= previous);}
        if (time >= TASK_DECEL_START_MS) {assert(value <= previous + 0.00001f);}
        /* Physical command slew is bounded by the configured deceleration. */
        assert(fabsf(value - previous) <= TASK_CRUISE_RPS * 50.0f / TASK_DECEL_MS + 0.000001f);
        revolutions += (value + previous) * 0.5f * 0.05f;
        previous = value;
    }
    near_value(revolutions, 4.38f); /* 仅为给定曲线积分，不是实车行程 */
    puts("PASS: 8-second reference, signs, phases, slew and distance integral");

    /* Large unachievable target must not build additional integral. */
    p = speed_pid();
    p.Target = 3.0f;
    for (time = 0; time < 100; ++time)
    {
        flags = TaskControl_SpeedUpdate(&p);
        near_value(p.IOut, 0.0f);
        near_value(p.Out, 2.0f);
        assert(flags == (TASK_PI_LIMITED | TASK_PI_I_BLOCKED));
    }
    p.Target = -3.0f;
    flags = TaskControl_SpeedUpdate(&p);
    near_value(p.IOut, 0.0f);
    near_value(p.Out, -2.0f);
    assert(flags == (TASK_PI_LIMITED | TASK_PI_I_BLOCKED));
    puts("PASS: anti-windup in both saturation directions");

    p = speed_pid();
    p.Target = 0.4f;
    p.IOut = 0.2f; /* Existing balance bias is retained, not preloaded/reset. */
    flags = TaskControl_SpeedUpdate(&p);
    near_value(p.IOut, 0.208f);
    near_value(p.Out, 1.008f);
    assert(flags == 0);
    p.Target = 0.0f;
    p.Actual = 0.4f;
    TaskControl_SpeedUpdate(&p);
    near_value(p.IOut, 0.2f);
    assert(p.Out < 0.0f);
    puts("PASS: bias continuity and integral unwinding during deceleration");

    p = speed_pid();
    p.IOut = 2.0f;
    p.OutMax = 0.5f;
    p.OutMin = -0.5f;
    TaskControl_SpeedUpdate(&p);
    near_value(p.IOut, 0.5f);
    near_value(p.Out, 0.5f);
    p.Ki = 0.0f;
    TaskControl_SpeedUpdate(&p);
    near_value(p.IOut, 0.0f);
    near_value(p.Out, 0.0f);
    puts("PASS: limit changes and Ki=0 behavior");

    p = speed_pid();
    p.Ki = 0.0f;
    p.Kd = 0.1f;
    p.Target = 0.4f;
    p.Actual = 0.2f;
    p.Actual1 = 0.1f;
    p.OutOffset = 0.05f;
    TaskControl_SpeedUpdate(&p);
    near_value(p.POut, 0.4f);
    near_value(p.DOut, -0.01f);
    near_value(p.Out, 0.44f);
    near_value(p.Actual1, 0.2f);
    puts("PASS: measurement derivative and output offset");
    {
        PID_t old_task = speed_pid();
        PID_t stronger_task = speed_pid();
        old_task.Ki = 0.05f;
        old_task.OutMax = stronger_task.OutMax = 8.0f;
        old_task.OutMin = stronger_task.OutMin = -8.0f;
        old_task.Target = stronger_task.Target = -0.6f;
        TaskControl_ApplySpeedTuning(&stronger_task, 500U, 0.02f, 2.0f);
        for (time = 0; time < 20; ++time)
        {
            TaskControl_SpeedUpdate(&old_task);
            TaskControl_SpeedUpdate(&stronger_task);
        }
        near_value(old_task.IOut, -0.6f);
        near_value(stronger_task.IOut, -1.8f);
        near_value(stronger_task.IOut, old_task.IOut * 3.0f);
        puts("PASS: same unsaturated speed error accumulates integral three times faster");
    }
    {
        uint16_t progress = 0U;
        p = speed_pid();
        p.IOut = -1.7f;
        for (time = 0; time < 50; ++time)
        {
            progress = TaskControl_TuningAdvance(progress, 1U, 10U);
            assert(progress == (time + 1U) * 10U);
            TaskControl_ApplySpeedTuning(&p, progress, 0.02f, 2.0f);
            near_value(p.IOut, -1.7f); /* changing gains must not rescale IOut */
            assert(p.Ki >= 0.02f && p.Ki <= 0.150001f);
        }
        near_value(p.Ki, 0.15f);
        near_value(p.OutMax, 8.0f);
        near_value(p.OutMin, -8.0f);
        near_value(TaskControl_TuningValue(8.0f, TASK_COMP_PERCENT, progress), 3.0f);
        /* PI and final angle must both permit >4 degrees in round5. */
        p.Target = -1.5f;
        TaskControl_SpeedUpdate(&p);
        assert(p.Out < -4.0f);
        near_value(TaskControl_AngleTarget(-20.0f, -7.0f, p.OutMax, 1.0f), -8.0f);
        near_value(TaskControl_TuningValue(0.5f, TASK_ANGLE_STEP_DEG, progress), 1.0f);
        for (time = 0; time < 50; ++time)
        {
            progress = TaskControl_TuningAdvance(progress, 0U, 10U);
            TaskControl_ApplySpeedTuning(&p, progress, 0.02f, 2.0f);
        }
        assert(progress == 0U);
        near_value(p.Ki, 0.02f);
        near_value(p.OutMax, 2.0f);
        near_value(TaskControl_TuningValue(8.0f, TASK_COMP_PERCENT, progress), 8.0f);
        assert(TaskControl_TuningAdvance(490U, 1U, 65535U) == 500U);
        assert(TaskControl_TuningAdvance(10U, 0U, 65535U) == 0U);
        assert(TaskControl_TuningAdvance(500U, 1U, 10U) == 500U);
        assert(TaskControl_TuningAdvance(0U, 0U, 10U) == 0U);
        /* User baseline settings remain the hold settings, including Ki=0. */
        TaskControl_ApplySpeedTuning(&p, 0U, 0.0f, 1.0f);
        near_value(p.Ki, 0.0f);
        near_value(p.OutMax, 1.0f);
        TaskControl_ApplySpeedTuning(&p, 500U, 0.0f, 1.0f);
        near_value(p.Ki, 0.15f);
        near_value(p.OutMax, 8.0f);
        near_value(TaskControl_TuningValue(0.0f, TASK_COMP_PERCENT, 0U), 0.0f);
        near_value(TaskControl_TuningValue(40.0f, TASK_COMP_PERCENT, 500U), 3.0f);
        puts("PASS: 500ms tuning ramps, integral continuity, task authority and baseline restoration");
    }
    {
        TaskParking_t parking;
        uint32_t origin;
        p = speed_pid();
        p.IOut = -0.9f;
        TaskControl_ParkingInit(&parking, 0.22f);
        for (time = 0; time < 5; ++time)
        {
            TaskControl_ParkingUpdate(&p, &parking, 100U, 50U, &phase);
            assert(phase == TASK_PHASE_STOPPING && !parking.HoldActive);
        }
        p.Actual = 0.2f;
        TaskControl_ParkingUpdate(&p, &parking, 103U, 50U, &phase);
        assert(parking.QuietMs == 0U); /* moving again resets quiet gate */
        p.Actual = 0.0f;
        for (time = 0; time < 5; ++time)
        {
            TaskControl_ParkingUpdate(&p, &parking, 103U, 50U, &phase);
            assert(phase == TASK_PHASE_STOPPING);
        }
        previous = p.IOut;
        TaskControl_ParkingUpdate(&p, &parking, 103U, 50U, &phase);
        assert(phase == TASK_PHASE_REBASE && parking.HoldActive);
        near_value(p.IOut, previous); /* no reset at capture */
        origin = parking.HoldCount;
        for (time = 0; time < 10; ++time)
        {
            previous = p.IOut;
            TaskControl_ParkingUpdate(&p, &parking, 103U, 50U, &phase);
            assert(fabsf(p.IOut - previous) <= 0.12f);
        }
        assert(phase == TASK_PHASE_HOLD);
        near_value(p.IOut, 0.22f);
        TaskControl_ParkingUpdate(&p, &parking, 123U, 50U, &phase);
        near_value(p.IOut, 0.22f - 0.02f * 20.0f / (408.0f * 0.05f));
        assert(parking.HoldCount == origin); /* pushing does not move origin */
        TaskControl_ParkingUpdate(&p, &parking, 83U, 50U, &phase);
        near_value(p.IOut, 0.22f + 0.02f * 20.0f / (408.0f * 0.05f));
        TaskControl_ParkingUpdate(&p, &parking, 103U, 50U, &phase);
        near_value(p.IOut, 0.22f); /* not double-integrating velocity */
        p.Ki = 0.0f;
        TaskControl_ParkingUpdate(&p, &parking, 123U, 50U, &phase);
        near_value(p.IOut, 0.0f);
        TaskControl_ParkingInit(&parking, 0.0f);
        assert(!parking.HoldActive && parking.QuietMs == 0U);
        assert(TaskControl_CountDelta(4U, 0xFFFFFFFEU) == 6);
        assert(TaskControl_CountDelta(0xFFFFFFFEU, 4U) == -6);
        assert(TaskControl_CountDelta(0x80000000U, 0U) == (-2147483647 - 1));
        assert(TaskControl_CountDelta(0x7FFFFFFFU, 0U) == 2147483647);
        puts("PASS: stop gate, continuous 500ms handoff, position hold, reset and wrap");
    }
    return 0;
}
