#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Key.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Timer.h"
#include "PID.h"
#include "BlueSerial.h"
#include "Serial.h"
#include "NRF24L01.h"
#include "DebugMode.h"
#include "Store.h"
#include "MyFLASH.h"
#include <math.h>
#include <stdio.h>

/*运行状态：0=待机（电机停、LED灭） 1=平衡状态（LED常亮） 2=任务状态（LED每1秒翻转）*/
#define RUN_IDLE				0
#define RUN_BALANCE			1
#define RUN_TASK				2

/*K1松手单击按 0→1→2→0 循环切换；任务状态内部再分「前进」与「就地保持」两个阶段*/
#define TASK_FORWARD_TIME		5000	//前进阶段时长，单位ms（TIM1为1ms节拍）
#define TASK_LED_BLINK_TIME		1000	//任务状态LED翻转周期，单位ms（亮1秒/灭1秒）

/*任务状态前进方向：+1 = 原方向，-1 = 反向
  临时规避：左编码器/左电机故障导致左轮只能单向转动，而原任务方向恰好需要左轮反转。
  硬件修好后把 -1 改回 +1 即可，其它代码一律不用动*/
#define TASK_DIR_SIGN			(-1)

uint8_t RunFlag;

uint8_t RunFlagUpdate;

uint8_t TaskPhase;				//任务状态阶段：0=前进中，1=就地保持平衡
uint16_t TaskTimeMs;			//前进阶段已运行时间，单位ms
uint16_t TaskSpeed;			//进入任务时锁定的前进速度目标（不被K2/K3影响）
uint16_t LedBlinkMs;			//任务状态LED翻转计时，单位ms

int16_t AX, AY, AZ, GX, GY, GZ;
int16_t AX_Offset, AZ_Offset, GY_Offset;
int16_t GY_Cali;

float AngleAcc;
float AngleAcc_Offset;
float AngleAcc_Cali;
float AngleAcc_Filter;
float AngleDelta;
float Angle;

float SpeedLeft, SpeedRight;
float AveSpeed, DifSpeed;

float AvePWM, DifPWM;
int16_t PWML, PWMR;

uint16_t SpeedLevel = 6; 

uint8_t DebugFlag;

/*独立俯仰角估计（只用于蓝牙输出，不参与平衡控制）*/
float Pitch;				//融合后的俯仰角，单位：度
float PitchGyroBias;		//在线估计的陀螺仪残余零偏，单位：度/秒
uint8_t PitchInitFlag;		//首帧初始化标志
uint8_t PitchTxFlag;		//蓝牙发送标志，由TIM1每100ms置1

/*===== 在线调参：蓝牙 [set,名称,整数] 修改、[get] 查询、[save] 掉电保存 =====*/
/*调参存放在独立FLASH页，不与商家参数页0x0800FC00、固件映像冲突*/
#define TUNE_FLASH_ADDR			0x0800F800
#define TUNE_FLASH_KEY			0xA55A
#define TUNE_DIAG_PERIOD		500		//诊断帧周期，单位ms

int16_t  Tune_Zero10  = -115;	//控制零点，单位0.1°（默认-11.5°，来自实测P:稳态值）
uint8_t  Tune_Dead    = 18;		//电机死区，单位%占空比
uint8_t  Tune_Dif     = 5;		//转向差动PWM上限（商家原±30）
uint8_t  Tune_SOut    = 4;		//速度环输出上限=最大前倾角，单位°
uint8_t  Tune_SKi100  = 2;		//速度环Ki×100（2即0.02）
uint8_t  Tune_Slope10 = 5;		//AnglePID.Target斜率上限×10（5即0.5°/50ms）
uint8_t  DiagTxFlag;			//诊断帧发送标志，由TIM1每500ms置1

#define ANGLE_T				10
#define SPEED_T				50

/*角度环PID参数*/
PID_t AnglePID = {	
	.Kp = 3,
	.Ki = 0.1,
	.Kd = 3,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.OutOffset = 0,
};

/*速度环PID参数*/
PID_t SpeedPID = {	
	.Kp = 2,
	.Ki = 0.02,
	.Kd = 0,
	
	.OutMax = 10,
	.OutMin = -10,
};

/*转向环PID参数*/
PID_t TurnPID = {	
	.Kp = 2,
	.Ki = 0.1,
	.Kd = 0,
	
	.OutMax = 5,
	.OutMin = -5,
};

/*============================================================================
 * 在线调参：独立FLASH页存取 + 参数同步到PID结构体
 *===========================================================================*/
void Tune_Apply(void)
{
	SpeedPID.Ki = Tune_SKi100 / 100.0f;
	/*PID_Update 用 OutMax/OutMin 同时限幅 Out 和 IOut，直接设成最大前倾角，
	  速度环饱和时积分才不会一路累积到±10再慢慢退回（突然加速的主因之一）*/
	SpeedPID.OutMax = Tune_SOut;
	SpeedPID.OutMin = -(float)Tune_SOut;
	TurnPID.Ki = 0.1f;			//商家原Ki=1，是差动积分饱和的根源
	TurnPID.OutMax = Tune_Dif;	//同时限制转向环IOut，防止DifPWM顶到±30
	TurnPID.OutMin = -(float)Tune_Dif;
	AnglePID.OutOffset = 0;		//已有电机死区映射，去掉这个3%的双重补偿
}

void Tune_Load(void)
{
	if (MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR) != TUNE_FLASH_KEY) {return;}

	int16_t Zero = (int16_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 2);
	uint8_t Dead = (uint8_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 4);
	uint8_t Dif  = (uint8_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 6);
	uint8_t SOut = (uint8_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 8);
	uint8_t SKi  = (uint8_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 10);
	uint8_t Slp  = (uint8_t)MyFLASH_ReadHalfWord(TUNE_FLASH_ADDR + 12);

	if (Zero >= -500 && Zero <= 500)	{Tune_Zero10 = Zero;}
	if (Dead <= 40)					{Tune_Dead = Dead;}
	if (Dif <= 30)					{Tune_Dif = Dif;}
	if (SOut >= 1 && SOut <= 10)		{Tune_SOut = SOut;}
	if (SKi <= 20)					{Tune_SKi100 = SKi;}
	if (Slp >= 1 && Slp <= 20)		{Tune_Slope10 = Slp;}
}

void Tune_Save(void)
{
	/*Flash擦写会stall取指，只允许在待机状态调用（由主循环的[save]指令保证）*/
	MyFLASH_ErasePage(TUNE_FLASH_ADDR);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 0,  TUNE_FLASH_KEY);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 2,  (uint16_t)Tune_Zero10);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 4,  Tune_Dead);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 6,  Tune_Dif);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 8,  Tune_SOut);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 10, Tune_SKi100);
	MyFLASH_ProgramHalfWord(TUNE_FLASH_ADDR + 12, Tune_Slope10);
}

/*电机死区映射：0->0，±100->±100，中间线性抬到起转电压之上
  例如Dead=18时，输入+9输出+25、输入+69输出+75，一侧不再被抵消进死区*/
static int16_t Motor_DeadMap(int16_t In)
{
	int16_t A, Out;
	if (In == 0) {return 0;}
	A = (In > 0) ? In : -In;
	if (A > 100) {A = 100;}
	Out = (int16_t)(Tune_Dead + (100 - Tune_Dead) * A / 100);
	if (Out > 100) {Out = 100;}
	return (In > 0) ? Out : -Out;
}

/*============================================================================
 * 独立俯仰角估计（一维 Mahony / PI 互补滤波）
 * 只读取 IMU 原始数据和商家已算好的 AngleAcc_Filter，不写入 Angle、AnglePID、
 * SpeedPID、TurnPID 等任何控制量，本函数本身不参与平衡控制。
 * 每 10ms 由 TIM1_UP_IRQHandler 调用一次，结果仅通过蓝牙串口输出。
 *===========================================================================*/
#define PITCH_KP			2.0f		//比例校正强度，1/s
#define PITCH_KI			0.05f		//零偏积分强度，1/s^2
#define PITCH_DT			0.01f		//更新周期 10ms
#define PITCH_ACC_1G		2048.0f		//ACCEL_CONFIG=0x18，±16g -> 2048 LSB/g
#define PITCH_GYRO_LSB		16.384f		//GYRO_CONFIG=0x18，±2000dps -> 32768/2000 LSB/(°/s)

void Pitch_Update(void)
{
	/*加速度计参考角直接复用商家已算好的 AngleAcc_Filter（只读）：
	  它已经包含 -atan2(AX,AZ) 解算、AngleAcc_Offset 竖直零偏补偿和 0.8 一阶低通*/
	float AccAngle = AngleAcc_Filter;
	
	/*首帧用加速度计角度初始化，避免上电瞬间从一个任意值慢慢收敛*/
	if (PitchInitFlag == 0)
	{
		PitchInitFlag = 1;
		Pitch = AccAngle;
		PitchGyroBias = 0;
		return;
	}
	
	/*陀螺仪 Y 轴角速度，符号与商家 Angle 的积分方向一致*/
	float GyroRate = ((float)GY + (float)GY_Offset) / PITCH_GYRO_LSB;
	
	/*运动干扰检测：加速度矢量模偏离 1g 越多，说明越受加减速影响，越不信任加速度计
	  用平方比较代替开方，避免额外的 sqrt 开销*/
	float AccMag2 = (float)AX * AX + (float)AY * AY + (float)AZ * AZ;
	float Dev = AccMag2 / (PITCH_ACC_1G * PITCH_ACC_1G) - 1.0f;
	if (Dev < 0) {Dev = -Dev;}
	float Kp = PITCH_KP / (1.0f + Dev * 8.0f);
	
	/*PI 互补：比例项把角度拉向加速度计，积分项在线估计并补偿陀螺残余零偏（温漂）*/
	float Err = AccAngle - Pitch;
	PitchGyroBias -= PITCH_KI * Err * PITCH_DT;
	if (PitchGyroBias > 100.0f) {PitchGyroBias = 100.0f;}
	else if (PitchGyroBias < -100.0f) {PitchGyroBias = -100.0f;}
	Pitch += (GyroRate - PitchGyroBias + Kp * Err) * PITCH_DT;
	
	/*限幅，保证输出始终是合理角度*/
	if (Pitch > 180.0f) {Pitch = 180.0f;}
	else if (Pitch < -180.0f) {Pitch = -180.0f;}
}

/*============================================================================
 * 运行状态切换（所有改变 RunFlag 的地方统一走这里）
 * 保证 PID 初始化、速度目标、任务计时、LED 初始状态与状态本身同步
 * 本函数不做串口发送，因此主循环和 TIM1 中断都可以安全调用
 *===========================================================================*/
void RunState_Set(uint8_t NewState)
{
	if (NewState == RUN_IDLE)			//待机：电机停、目标清零、LED灭
	{
		RunFlag = RUN_IDLE;
		TaskPhase = 0;
		TaskTimeMs = 0;
		LedBlinkMs = 0;
		SpeedPID.Target = 0;
		TurnPID.Target = 0;
		Motor_SetPWM(1, 0);
		Motor_SetPWM(2, 0);
		LED_OFF();
	}
	else if (NewState == RUN_BALANCE)	//平衡状态：从待机起步，三个PID环重新初始化，LED常亮
	{
		PID_Init(&AnglePID);
		PID_Init(&SpeedPID);
		PID_Init(&TurnPID);
		Angle = AngleAcc_Filter;
		TaskPhase = 0;
		TaskTimeMs = 0;
		LedBlinkMs = 0;
		RunFlag = RUN_BALANCE;
		LED_ON();
	}
	else if (NewState == RUN_TASK)		//任务状态：由平衡平滑切入，不重置PID，避免车身顿挫
	{
		TaskPhase = 0;					//0=前进5秒，1=之后就地保持平衡
		TaskTimeMs = 0;
		LedBlinkMs = 0;
		TaskSpeed = SpeedLevel;			//锁定进入瞬间的速度档
		if (TaskSpeed < 3) {TaskSpeed = 3;}	//低档位也给足起步力矩，避免目标过小只挪十几厘米
		SpeedPID.Target = TASK_DIR_SIGN * (float)TaskSpeed;	//方向由TASK_DIR_SIGN决定，幅值仍为当前速度档
		TurnPID.Target = 0;			//任务期间保持直行
		SpeedPID.IOut = TASK_DIR_SIGN * 0.8f;	//预置一点积分，等价于已推了一小会儿，避免从0慢慢爬
		TurnPID.IOut = 0;
		RunFlag = RUN_TASK;
		LED_ON();						//从亮开始，1秒后由TIM1翻转为灭
	}
}

int main(void)
{
	/*初始化*/
	OLED_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	MPU6050_Init();
	BlueSerial_Init();
	Serial_Init();
	NRF24L01_Init();
	
	Timer_Init();
	
	/*初始化FLASH并检查FLASH中有没有存储参数*/
	/*首次上电时FLASH中没有参数，此处自动写入程序中的默认参数*/
	/*按要求去掉上电提示页和两道K4等待，上电后直接进入待机状态*/
	/*需要重新校准传感器时，仍可在主循环中按K4进入调试模式，再按K2做传感器校准*/
	if (Store_Init())
	{
		SaveParam();
	}

	/*上电后加载FLASH中保存的参数*/
	LoadParam();

	/*加载在线调参参数（独立FLASH页），并同步到PID结构体*/
	Tune_Load();
	Tune_Apply();

	/*清除上电过程中可能残留的按键标志，防止一进主循环就误入K4调试模式*/
	Key_Clear();

	OLED_Clear();
	BlueSerial_ClearBuffer();
	
	while (1)
	{
		/*指示灯：三种状态的初始电平由 RunState_Set() 设置，任务状态的翻转由 TIM1 中断负责*/
		/*此处不再每轮刷新 LED，否则会把中断里的闪烁状态覆盖掉*/
		
		/*按键：板上物理K1是运行状态的唯一开关（松手触发单击）*/
		/*第一次：待机→平衡状态（LED常亮）*/
		/*第二次：平衡状态→任务状态（前进5秒后就地保持平衡，LED每1秒交替亮灭）*/
		/*第三次：任务状态→待机（电机停、LED灭），之后再按重新从平衡状态开始*/
		/*蓝牙和2.4G遥控均不再干预状态切换*/
		if (Key_Check(KEY_1, KEY_SINGLE))
		{
			if (RunFlag == RUN_IDLE)
			{
				RunState_Set(RUN_BALANCE);
			}
			else if (RunFlag == RUN_BALANCE)
			{
				RunState_Set(RUN_TASK);
			}
			else
			{
				RunState_Set(RUN_IDLE);
			}
			BlueSerial_Printf("RunFlag=%d\r\n", RunFlag);
		}
		if (RunFlagUpdate)		//倒地保护等在中断里发生的状态变化，在此补发蓝牙状态帧
		{
			RunFlagUpdate = 0;
			BlueSerial_Printf("RunFlag=%d\r\n", RunFlag);
		}
		if (Key_Check(KEY_2, KEY_SINGLE))		//K2按下，速度等级减1
		{
			if (SpeedLevel > 1) 
			{
				SpeedLevel --;
				SaveParam();
			}
			BlueSerial_Printf("SpeedLevel=%d\r\n", SpeedLevel);
		}
		if (Key_Check(KEY_3, KEY_SINGLE))		//K3按下，速度等级加1
		{
			if (SpeedLevel < 10)
			{
				SpeedLevel ++;
				SaveParam();
			}
			BlueSerial_Printf("SpeedLevel=%d\r\n", SpeedLevel);
		}
		if (Key_Check(KEY_4, KEY_SINGLE))		//K4按下，进入调试模式
		{
			DebugFlag = 1;
			RunState_Set(RUN_IDLE);		//统一退回待机：停电机、清目标与任务计时、LED灭
			Key_Clear();
			DebugMode();	//执行调试模式函数
		}

		/*蓝牙串口*/
		if (BlueSerial_ReceiveFlag())	//判断是否收到蓝牙数据包
		{
			/*必须在解析之前清空：BlueSerial_Receive() 的切分结果就写在 StringArray 里，
			  放到解析之后清空会把刚分好的字段全部抹掉，导致所有蓝牙指令都匹配不上*/
			for (uint8_t i = 0; i < 6; i ++) {BlueSerial_StringArray[i][0] = '\0';}
			BlueSerial_Receive();		//收到数据包，接收并解析数据包
			
			/*摇杆数据包，格式为：[joystick,LH,LV,RH,RV]*/
			if (strcmp(BlueSerial_StringArray[0], "joystick") == 0)
			{
				/*任务状态由板子自动执行，屏蔽摇杆干预，保证5秒前进与之后的就地保持不被打断*/
				/*平衡状态和待机状态下蓝牙控制照常保留*/
				if (RunFlag != RUN_TASK)
				{
					/*得到摇杆数据，转换为数值*/
					int8_t LH = atoi(BlueSerial_StringArray[1]);
					int8_t LV = atoi(BlueSerial_StringArray[2]);
					int8_t RH = atoi(BlueSerial_StringArray[3]);
					int8_t RV = atoi(BlueSerial_StringArray[4]);

					/*设定目标速度和目标转向幅度*/
					SpeedPID.Target = LV / 100.0 * SpeedLevel;
					TurnPID.Target = RH / 100.0 * SpeedLevel;
				}
			}
			/*按键数据包，格式为：[key,按键名称,down/up]*/
			else if (strcmp(BlueSerial_StringArray[0], "key") == 0)
			{
				/*蓝牙按键包只保留K2/K3调速，不再模拟K1*/
				/*运行状态切换只由板上物理K1决定，按 待机→平衡→任务→待机 循环*/
				if (strcmp(BlueSerial_StringArray[1], "2") == 0 
				 && strcmp(BlueSerial_StringArray[2], "up") == 0)		//收到数据包[key,2,up]
				{
					Key_Flag[KEY_2] |= KEY_SINGLE;		//触发平衡车K2键按下
				}
				else if (strcmp(BlueSerial_StringArray[1], "3") == 0 
					  && strcmp(BlueSerial_StringArray[2], "up") == 0)	//收到数据包[key,3,up]
				{
					Key_Flag[KEY_3] |= KEY_SINGLE;		//触发平衡车K3键按下
				}
			}
			/*在线调参：[set,名称,整数] 只改RAM并立即生效，不写FLASH*/
			else if (strcmp(BlueSerial_StringArray[0], "set") == 0)
			{
				int16_t Val = atoi(BlueSerial_StringArray[2]);
				uint8_t Ok = 1;
				if (strcmp(BlueSerial_StringArray[1], "zero") == 0)
				{
					if (Val >= -500 && Val <= 500) {Tune_Zero10 = Val;} else {Ok = 0;}
				}
				else if (strcmp(BlueSerial_StringArray[1], "dead") == 0)
				{
					if (Val >= 0 && Val <= 40) {Tune_Dead = Val;} else {Ok = 0;}
				}
				else if (strcmp(BlueSerial_StringArray[1], "dif") == 0)
				{
					if (Val >= 0 && Val <= 30) {Tune_Dif = Val;} else {Ok = 0;}
				}
				else if (strcmp(BlueSerial_StringArray[1], "sout") == 0)
				{
					if (Val >= 1 && Val <= 10) {Tune_SOut = Val;} else {Ok = 0;}
				}
				else if (strcmp(BlueSerial_StringArray[1], "ski") == 0)
				{
					if (Val >= 0 && Val <= 20) {Tune_SKi100 = Val;} else {Ok = 0;}
				}
				else if (strcmp(BlueSerial_StringArray[1], "slope") == 0)
				{
					if (Val >= 1 && Val <= 20) {Tune_Slope10 = Val;} else {Ok = 0;}
				}
				else {Ok = 0;}

				if (Ok)
				{
					Tune_Apply();
					BlueSerial_Printf("OK %s=%d\r\n", BlueSerial_StringArray[1], Val);
				}
				else
				{
					BlueSerial_Printf("BAD %s=%d\r\n", BlueSerial_StringArray[1], Val);
				}
			}
			/*查询当前全部调参值与FLASH里的校准值*/
			else if (strcmp(BlueSerial_StringArray[0], "get") == 0)
			{
				BlueSerial_Printf("T:z%d d%d f%d s%d k%d p%d go%d ao%d\r\n",
					Tune_Zero10, Tune_Dead, Tune_Dif, Tune_SOut,
					Tune_SKi100, Tune_Slope10, GY_Offset,
					(int)(AngleAcc_Offset * 100));
			}
			/*掉电保存：Flash擦写会stall取指，只允许待机时执行*/
			else if (strcmp(BlueSerial_StringArray[0], "save") == 0)
			{
				if (RunFlag == RUN_IDLE)
				{
					Tune_Save();
					BlueSerial_Printf("SAVED\r\n");
				}
				else
				{
					BlueSerial_Printf("SAVE NEED IDLE\r\n");
				}
			}
		}

		/*诊断帧：2Hz，A/P/C 单位都是 0.1°（与 zero 同单位）
		  A=商家控制角Angle，P=独立俯仰角Pitch，C=零点平移后的控制误差
		  小车能立住时读 A，直接把 zero 设成 A 即可，例如 A=-00115 -> [set,zero,-115]*/
		if (DiagTxFlag)
		{
			DiagTxFlag = 0;
			BlueSerial_Printf("D:A%+05d P%+05d C%+05d f%+04d L%+04d R%+04d go%+05d ao%+06d\r\n",
				(int)(Angle * 10), (int)(Pitch * 10),
				(int)((Angle - Tune_Zero10 / 10.0f) * 10),
				(int)DifPWM, PWML, PWMR,
				GY_Offset, (int)(AngleAcc_Offset * 100));
		}
		
		/*俯仰角蓝牙输出：10Hz，固定11字节帧，例如 P:+012.34*/
		/*纯文本不含方括号，不会干扰 [joystick] / [key] 遥控包的接收解析*/
		/*整数化输出，不依赖浮点格式化，串口阻塞时间固定*/
		if (PitchTxFlag)
		{
			PitchTxFlag = 0;
			int32_t Pitch100 = (int32_t)(Pitch * 100.0f + (Pitch >= 0 ? 0.5f : -0.5f));
			char Sign = (Pitch100 < 0) ? '-' : '+';
			if (Pitch100 < 0) {Pitch100 = -Pitch100;}
			BlueSerial_Printf("P:%c%03d.%02d\r\n", Sign, (int)(Pitch100 / 100), (int)(Pitch100 % 100));
		}
		
		/*2.4G遥控器已停用：不接收遥控数据，遥控器无法改变RunFlag和目标速度*/
		/*NRF24L01_Init()仍保留，供K4调试模式中的NRF24L01硬件测试页使用*/
		
		/*OLED显示*/
		OLED_Printf(0, 0, OLED_6X8, "Angle  Speed  Turn");
		OLED_Printf(0, 10, OLED_6X8, "%+06.1f %+06.1f %+06.1f", AnglePID.Target, SpeedPID.Target, TurnPID.Target);
		OLED_Printf(0, 18, OLED_6X8, "%+06.1f %+06.1f %+06.1f", Angle, AveSpeed, DifSpeed);
		OLED_Printf(0, 26, OLED_6X8, "%+06.1f %+06.1f %+06.1f", AnglePID.Out, SpeedPID.Out, TurnPID.Out);
		
		OLED_DrawLine(0, 36, 127, 36);
		
		OLED_Printf(0, 40, OLED_6X8, "PWML:%+05d PWMR:%+05d", PWML, PWMR);
		OLED_Printf(0, 48, OLED_6X8, "SpdL:%+05.1f SpdR:%+05.1f", SpeedLeft, SpeedRight);
		OLED_Printf(0, 56, OLED_6X8, "SpdLevel:%1d S:%d/%d", SpeedLevel, RunFlag, TaskPhase);
		OLED_Update();
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t SensorCount0, SensorCount1;
	static uint16_t RunCount0, RunCount1;
	static uint16_t PitchTxCount;
	static uint16_t DiagTxCount;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		/*定时器定时中断，每隔1ms自动执行一次*/
		
		/*驱动非阻塞式按键*/
		Key_Tick();
		
		/*进入调试模式后，不执行后续PID程序，以免干扰调试*/
		if (DebugFlag) {return;}
		
		/*任务状态节拍：1ms一次，前5秒前进，之后就地保持平衡*/
		/*LED在整个任务状态期间（含就地保持阶段）每1秒翻转一次，用于区别平衡状态的常亮*/
		if (RunFlag == RUN_TASK)
		{
			if (TaskPhase == 0)			//前进阶段计时
			{
				TaskTimeMs ++;
				if (TaskTimeMs >= TASK_FORWARD_TIME)
				{
					TaskPhase = 1;		//切到就地保持阶段
					SpeedPID.Target = 0;	//速度环把车速压回0，车就地保持直立
					SpeedPID.IOut = 0;	//清掉5秒前进累积的积分，否则会推着车继续走
					TurnPID.Target = 0;
					TurnPID.IOut = 0;
				}
			}

			LedBlinkMs ++;
			if (LedBlinkMs >= TASK_LED_BLINK_TIME)
			{
				LedBlinkMs = 0;
				LED_Turn();
			}
		}

		/*俯仰角蓝牙输出节拍：每100ms置一次标志，实际发送放在主循环，避免在中断里阻塞串口*/
		PitchTxCount ++;
		if (PitchTxCount >= 100)
		{
			PitchTxCount = 0;
			PitchTxFlag = 1;
		}

		/*诊断帧节拍：每500ms置一次标志，同样在主循环发送*/
		DiagTxCount ++;
		if (DiagTxCount >= TUNE_DIAG_PERIOD)
		{
			DiagTxCount = 0;
			DiagTxFlag = 1;
		}
		
		SensorCount0 ++;
		if (SensorCount0 >= ANGLE_T)		//每隔ANGLE_T定义的时间执行一次
		{
			SensorCount0 = 0;
			
			/*姿态解析，得到平衡车角度*/
			
			/*获取陀螺仪加速度计原始数据*/
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			
			/*陀螺仪数据校准*/
			GY_Cali = GY + GY_Offset;
			
			/*计算加速度计角度*/
			AngleAcc = -atan2(AX, AZ) / 3.1415926535 * 180;
			
			/*计算陀螺仪角度增量*/
			AngleDelta = GY_Cali / 32768.0 * 2000.0 * (ANGLE_T / 1000.0);
			
			/*中心角度校准*/
			AngleAcc_Cali = AngleAcc + AngleAcc_Offset;
			
			/*对加速度计角度进行一阶低通滤波，使其更平滑*/
			float Alpha0 = 0.8;
			AngleAcc_Filter = Alpha0 * AngleAcc_Filter + (1 - Alpha0) * AngleAcc_Cali;
			
			/*角度累加陀螺仪角度增量，得到新的角度值*/
			Angle += AngleDelta;
			
			/*新的角度值与加速度计角度进行互补滤波，抑制漂移*/
			float Alpha1 = fabs(DifSpeed) / 5.0 * 0.02 + 0.005;		//根据差速动态调整滤波参数
			if (Alpha1 > 0.02) {Alpha1 = 0.02;}						//参数限幅
			Angle = Alpha1 * AngleAcc_Filter + (1 - Alpha1) * Angle;//互补滤波得到角度值
			
			/*平衡车倒地后，平衡状态和任务状态都自动退回待机*/
			/*用控制零点平移后的角度判断，保证±50°阈值相对真实平衡姿态对称*/
			float AngleCtrl = Angle - Tune_Zero10 / 10.0f;
			if (AngleCtrl > 50 || AngleCtrl < -50)
			{
				if (RunFlag != RUN_IDLE)
				{
					RunState_Set(RUN_IDLE);
					RunFlagUpdate = 1;		//通知主循环补发蓝牙状态帧
				}
			}

			/*独立俯仰角估计：与控制量无关，只更新用于蓝牙输出的 Pitch*/
			Pitch_Update();
		}
		
		SensorCount1 ++;
		if (SensorCount1 >= SPEED_T)		//每隔SPEED_T定义的时间执行一次
		{
			SensorCount1 = 0;
			
			/*通过编码器获取电机旋转速度*/
			SpeedLeft = Encoder_Get(1) / 408.0 / (SPEED_T / 1000.0);
			SpeedRight = Encoder_Get(2) / 408.0 / (SPEED_T / 1000.0);
			
			/*获取均速和差速*/
			/*左编码器读数恒0（硬件故障），若仍取平均会使速度反馈减半、车一直溜；
			  若仍算差速会得到 DifSpeed=-SpeedRight 的假信号，驱动转向环让车自己转圈。
			  故：均速直接用右轮，差速强制为0（转向闭环退化为开环，摇杆转向仍有效）。*/
			AveSpeed = SpeedRight;
			DifSpeed = 0;
		}
		
		/*PID控制：平衡状态(1)与任务状态(2)都执行，只有待机(0)停电机*/
		if (RunFlag)
		{
			RunCount0 ++;
			if (RunCount0 >= ANGLE_T)		//每隔ANGLE_T定义的时间执行一次
			{
				RunCount0 = 0;
				
				/*角度环PID计算：控制零点平移，让「能立住的姿态」对应0°误差*/
				AnglePID.Actual = Angle - Tune_Zero10 / 10.0f;

				/*角度环积分单独限幅（商家PID_Update按±100限，太松）*/
				if (AnglePID.IOut > 20) {AnglePID.IOut = 20;}
				else if (AnglePID.IOut < -20) {AnglePID.IOut = -20;}
				PID_Update(&AnglePID);
				AvePWM = -AnglePID.Out;		//角度环输出作用于平均PWM

				/*平均PWM和差分PWM，合成左轮PWM和右轮PWM*/
				PWML = AvePWM + DifPWM;
				PWMR = AvePWM - DifPWM;

				/*PWM限幅*/
				if (PWML > 100) {PWML = 100;} else if (PWML < - 100) {PWML = -100;}
				if (PWMR > 100) {PWMR = 100;} else if (PWMR < - 100) {PWMR = -100;}

				/*电机死区映射：把小占空比抬到起转电压之上，避免一侧被抵消进死区*/
				PWML = Motor_DeadMap(PWML);
				PWMR = Motor_DeadMap(PWMR);

				/*PWM输出至电机*/
				Motor_SetPWM(1, PWML);
				Motor_SetPWM(2, PWMR);
			}
			
			RunCount1 ++;
			if (RunCount1 >= SPEED_T)		//每隔SPEED_T定义的时间执行一次
			{
				RunCount1 = 0;
				
				/*速度环PID计算*/
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);

				/*限制最大前倾角并做斜率限制，抑制零点偏差导致的突然加速*/
				float NewTarget = SpeedPID.Out;
				if (NewTarget > Tune_SOut) {NewTarget = Tune_SOut;}
				else if (NewTarget < -Tune_SOut) {NewTarget = -Tune_SOut;}
				float MaxStep = Tune_Slope10 / 10.0f;
				if (NewTarget - AnglePID.Target > MaxStep) {NewTarget = AnglePID.Target + MaxStep;}
				else if (AnglePID.Target - NewTarget > MaxStep) {NewTarget = AnglePID.Target - MaxStep;}
				AnglePID.Target = NewTarget;	//速度环输出作用于角度环输入

				/*转向环PID计算：OutMax/OutMin已被Tune_Apply限到±Tune_Dif*/
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;		//转向环输出作用于差分PWM
			}
		}
		else
		{
			Motor_SetPWM(1, 0);				//RunFlag为0时，电机停止
			Motor_SetPWM(2, 0);
		}
	}
}
