#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* Compile the actual main.c and PID.c; only the hardware is replaced. */
#define main Firmware_Main
#include "../User/main.c"
#undef main
#include "../User/PID.c"

uint32_t HostPrimask;
static float HostPWM[2];
static unsigned HostTxCalls, HostWrites, HostTicks;
static unsigned HostEncoderReads[2];
static int16_t HostRightDelta;
static char HostLastFrame[100];
uint8_t Key_Flag[4];
char BlueSerial_StringArray[6][20];
uint16_t Store_Data[16];

int TIM_GetITStatus(void *timer, unsigned interrupt)
{(void)timer; (void)interrupt; return SET;}
void TIM_ClearITPendingBit(void *timer, unsigned interrupt)
{(void)timer; (void)interrupt;}
void Motor_SetPWM(uint8_t n, int16_t duty)
{assert(n == 1 || n == 2); HostPWM[n - 1] = duty;}
void Motor_SetPWMFloat(uint8_t n, float duty)
{assert(n == 1 || n == 2); HostPWM[n - 1] = duty;}
int16_t Encoder_Get(uint8_t n)
{
    assert(n == 1 || n == 2);
    ++HostEncoderReads[n - 1];
    return (n == 2) ? HostRightDelta : 0;
}
void MPU6050_GetData(int16_t *ax, int16_t *ay, int16_t *az,
                    int16_t *gx, int16_t *gy, int16_t *gz)
{*ax = *ay = *gx = *gy = *gz = 0; *az = 2048;}
void BlueSerial_Printf(char *format, ...)
{
    int length;
    va_list args;
    va_start(args, format);
    length = vsnprintf(HostLastFrame, sizeof HostLastFrame, format, args);
    va_end(args);
    assert(length >= 0 && length < (int)sizeof HostLastFrame);
    ++HostTxCalls;
}
void OLED_Printf(int16_t x, int16_t y, uint8_t font, char *format, ...)
{(void)x; (void)y; (void)font; (void)format;}
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{(void)x0; (void)y0; (void)x1; (void)y1;}
uint8_t Key_Check(uint8_t n, uint8_t flag) {(void)n; (void)flag; return 0;}
uint8_t BlueSerial_ReceiveFlag(void) {return 0;}
uint8_t Store_Init(void) {return 0;}
uint16_t MyFLASH_ReadHalfWord(uint32_t address) {(void)address; return 0;}
void MyFLASH_ErasePage(uint32_t address) {(void)address; ++HostWrites;}
void MyFLASH_ProgramHalfWord(uint32_t address, uint16_t value)
{(void)address; (void)value; ++HostWrites;}

#define VOID_STUB(name) void name(void) {}
VOID_STUB(OLED_Init)
VOID_STUB(OLED_Clear)
VOID_STUB(OLED_Update)
VOID_STUB(LED_Init)
VOID_STUB(LED_ON)
VOID_STUB(LED_OFF)
VOID_STUB(LED_Turn)
VOID_STUB(Key_Init)
VOID_STUB(Key_Clear)
VOID_STUB(Key_Tick)
VOID_STUB(Motor_Init)
VOID_STUB(Encoder_Init)
VOID_STUB(MPU6050_Init)
VOID_STUB(BlueSerial_Init)
VOID_STUB(BlueSerial_ClearBuffer)
VOID_STUB(BlueSerial_Receive)
VOID_STUB(Serial_Init)
VOID_STUB(NRF24L01_Init)
VOID_STUB(Timer_Init)
VOID_STUB(SaveParam)
VOID_STUB(LoadParam)
VOID_STUB(DebugMode)

static void tick(unsigned count)
{
    while (count--)
    {
        uint16_t before_tuning = TaskTuningMs;
        float before_target = AnglePID.Target;
        TIM1_UP_IRQHandler();
        ++HostTicks;
        assert(HostTxCalls == 0); /* no formatting/transmission in ISR */
        assert(HostWrites == 0);  /* no FLASH writes in task runtime */
        if (RunFlag != RUN_IDLE)
        {
            int delta = (int)TaskTuningMs - (int)before_tuning;
            assert(delta >= -10 && delta <= 10);
            assert(fabsf(AnglePID.Target - before_target) <= SpeedControl_AngleStep() + 0.00001f);
        }
    }
}

int main(void)
{
    unsigned t;
    float last_i;
    Tune_Zero10 = 0;
    Tune_SOut = 2;
    Tune_Dead = 8;
    Tune_Dif = 1;
    Tune_Apply();

    HostPrimask = 1;
    RunState_Set(RUN_IDLE);
    assert(HostPrimask == 1);
    HostPrimask = 0;
    RunState_Set(RUN_BALANCE);
    assert(HostPrimask == 0);
    tick(100);
    assert(RunFlag == RUN_BALANCE);
    assert(TaskTuningMs == 0U && SpeedPID.Ki == 0.02f && SpeedPID.OutMax == 2.0f);
    assert(SpeedControl_Compensation() == 8.0f);
    assert(SpeedControl_AngleStep() == 0.5f);
    TaskTuning_Report();
    assert(strcmp(HostLastFrame, "R5:b0 k200 s200 d800 p50\r\n") == 0);
    HostTxCalls = 0;
    AnglePID.IOut = 1.5f;
    SpeedPID.IOut = 0.22f;
    RunState_Set(RUN_TASK);
    assert(AnglePID.IOut == 1.5f && SpeedPID.IOut == 0.22f);
    assert(TaskTimeMs == 0 && SpeedPID.Target == 0.0f);
    assert(TaskSpeed == TASK_CRUISE_RPS);
    puts("PASS: atomic transitions and task-entry integral continuity");

    for (t = 1; t <= TASK_TOTAL_MS; ++t)
    {
        last_i = SpeedPID.IOut;
        tick(1);
        assert(RunFlag == RUN_TASK);
        assert(TaskTimeMs == t);
        assert(SpeedPID.Target <= 0.0f && SpeedPID.Target >= -TASK_CRUISE_RPS - 0.000001f);
        if (t >= 50 && t < TASK_TOTAL_MS) {assert(SpeedPID.Target < 0.0f);}
        if (t == TASK_DECEL_START_MS) {assert(TaskPhase == TASK_PHASE_DECEL);}
        if (t == 5000U)
        {
            assert(TaskPhase == TASK_PHASE_MOVE); /* 原5秒点仍应巡航，不能提前停车 */
            assert(fabsf(SpeedPID.Target + TASK_CRUISE_RPS) < 0.00001f);
        }
        if (t == 250)
        {
            assert(TaskTuningMs == 250U);
            assert(fabsf(SpeedPID.Ki - 0.085f) < 0.00001f);
            assert(SpeedPID.OutMax == 5.0f && SpeedControl_Compensation() == 5.5f);
            assert(SpeedControl_AngleStep() == 0.75f);
        }
        if (t == 500)
        {
            assert(TaskTuningMs == 500U);
            assert(fabsf(SpeedPID.Ki - 0.15f) < 0.00001f);
            assert(SpeedPID.OutMax == 8.0f && SpeedControl_Compensation() == 3.0f);
            assert(SpeedControl_AngleStep() == 1.0f);
            TaskTuning_Report();
            assert(strcmp(HostLastFrame, "R5:b500 k1500 s800 d300 p100\r\n") == 0);
            HostTxCalls = 0;
        }
        if (t == 2500)
        {
            float before = SpeedPID.IOut;
            Tune_Apply(); /* reapplying saved baseline must not override task tuning */
            assert(SpeedPID.IOut == before && SpeedPID.OutMax == 8.0f);
            assert(fabsf(SpeedPID.Ki - 0.15f) < 0.00001f);
        }
        if (t == 3500) {assert(AnglePID.Target < -4.0f);}
        if (t == TASK_TOTAL_MS)
        {
            assert(TaskPhase == TASK_PHASE_STOPPING);
            assert(SpeedPID.Target == 0.0f);
            assert(fabsf(SpeedPID.IOut - last_i) < 0.00001f);
            assert(fabsf(SpeedPID.IOut) > 0.01f); /* not forcibly zeroed */
            assert(TaskTuningMs == 500U && SpeedPID.OutMax == 8.0f);
        }
    }
    tick(250);
    assert(TaskPhase == TASK_PHASE_REBASE);
    assert(TaskTuningMs == 500U);
    assert(SpeedPID.IOut == TaskParking.StopI);
    last_i = SpeedPID.IOut;
    tick(50);
    assert(fabsf(SpeedPID.IOut - last_i) < 1.0f);
    assert(TaskTuningMs == 450U);
    assert(fabsf(SpeedPID.OutMax - 7.4f) < 0.00001f);
    tick(700);
    assert(TaskTimeMs == TASK_TOTAL_MS && TaskPhase == TASK_PHASE_HOLD);
    assert(RunFlag == RUN_TASK && SpeedPID.Target == 0.0f);
    assert(fabsf(SpeedPID.IOut - 0.22f) < 0.00001f);
    assert(DiagSnapshot.TimeMs == TASK_TOTAL_MS && DiagSnapshot.Phase == TASK_PHASE_HOLD);
    assert(TaskTuningMs == 0U && SpeedPID.Ki == 0.02f && SpeedPID.OutMax == 2.0f);
    assert(SpeedControl_Compensation() == 8.0f);
    assert(SpeedControl_AngleStep() == 0.5f);
    assert(Tune_Dead == 8U && Tune_SKi100 == 2U && Tune_SOut == 2U);
    assert(AnglePID.Kp == 3.0f && AnglePID.Ki == 0.1f && AnglePID.Kd == 3.0f);
    puts("PASS: actual 1ms ISR runs the full curve and continues balance after 8s");

    RunState_Set(RUN_IDLE);
    assert(HostPWM[0] == 0 && HostPWM[1] == 0);
    assert(!TaskParking.HoldActive && TaskParking.QuietMs == 0U);
    assert(TaskTuningMs == 0U && SpeedPID.OutMax == 2.0f);
    tick(100);
    assert(HostPWM[0] == 0 && HostPWM[1] == 0 && TaskTimeMs == 0);
    RunState_Set(RUN_BALANCE);
    tick(100);
    RunState_Set(RUN_TASK);
    assert(TaskTimeMs == 0 && TaskPhase == TASK_PHASE_MOVE);
    assert(!TaskParking.HoldActive);
    tick(TASK_DECEL_START_MS + 100U);
    assert(TaskPhase == TASK_PHASE_DECEL);
    RunState_Set(RUN_IDLE);
    tick(100);
    assert(RunFlag == RUN_IDLE && TaskTimeMs == 0);
    assert(HostPWM[0] == 0 && HostPWM[1] == 0);
    puts("PASS: restart and abort during deceleration leave motors stopped");

    RunState_Set(RUN_BALANCE);
    tick(100);
    Angle = 80.0f;
    tick(10);
    assert(RunFlag == RUN_IDLE && HostPWM[0] == 0 && HostPWM[1] == 0);
    puts("PASS: original fall protection remains active");
    /* A real count must be read once, then reused for speed and diagnostics. */
    {
        unsigned before_left, before_right, frames = 0;
        DiagSnapshot_t frame;
        Angle = AngleAcc_Filter = 0.0f;
        RunState_Set(RUN_BALANCE);
        tick(100);
        HostRightDelta = -12;
        RunState_Set(RUN_TASK);
        before_left = HostEncoderReads[0];
        before_right = HostEncoderReads[1];
        for (t = 0; t < 1200; ++t)
        {
            DiagTxFlag = 0;
            tick(1);
            if (DiagTxFlag && TaskTimeMs >= 50)
            {
                ++frames;
                assert(DiagSnapshot.RightDelta == -12);
                assert(DiagSnapshot.Right100 == -58);
                assert(DiagSnapshot.RawPWM100 == (int16_t)(AvePWM * 100.0f));
                assert(DiagSnapshot.LeftTicks == MotorOutput_SignedTicks(HostPWM[0]));
                assert(DiagSnapshot.RightTicks == MotorOutput_SignedTicks(HostPWM[1]));
            }
        }
        assert(HostEncoderReads[0] - before_left == 24);
        assert(HostEncoderReads[1] - before_right == 24);
        assert(EncoderRightDelta == -12 && frames >= 5);
        assert(fabsf(SpeedRight - (-12.0f / 408.0f / 0.05f)) < 0.00001f);
        puts("PASS: one encoder read per sample, raw count and pre-map PWM snapshots");

        frame = DiagSnapshot;
        TaskDiag_Send(&frame);
        assert(strncmp(HostLastFrame, "Q:", 2) == 0);
        assert(strstr(HostLastFrame, ",-12,") != NULL);
        assert(EncoderRightTotal == (uint32_t)(-12 * 24));
        frame.TimeMs = TASK_TOTAL_MS;
        frame.State = 2;
        frame.Phase = 4;
        frame.Flags = 3;
        frame.Ref100 = frame.Right100 = frame.Target100 = frame.Ctrl100 = -32768;
        frame.AngleI100 = frame.SpeedI100 = frame.LeftPWM = frame.RightPWM = -32768;
        frame.RawPWM100 = frame.RightDelta = -32768;
        frame.LeftTicks = frame.RightTicks = -32768;
        TaskDiag_Send(&frame);
        assert(strlen(HostLastFrame) == 98);
        puts("PASS: Q16 serializer fits the 100-byte buffer even at int16 minima (98 bytes)");
        HostTxCalls = 0;
        tick(TASK_TOTAL_MS - 1200U + 400U); /* right wheel still moving: no premature tuning recovery */
        assert(TaskPhase == TASK_PHASE_STOPPING && !TaskParking.HoldActive);
        assert(TaskTuningMs == 500U && SpeedPID.OutMax == 8.0f);
        HostRightDelta = 0;
        tick(1100);
        assert(TaskPhase == TASK_PHASE_HOLD && TaskTuningMs == 0U);
        assert(SpeedPID.Ki == 0.02f && SpeedPID.OutMax == 2.0f);
        puts("PASS: braking retains task authority until quiet gate; hold restores baseline");
    }
    printf("Host ticks exercised: %u; no physical plant simulated.\n", HostTicks);
    return 0;
}
