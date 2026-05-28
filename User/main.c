#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Key.h"
#include "Motor.h"
#include "Serial.h"
#include "Encoder.h"
#include "PID.h"
#include "OLED_Ext.h"
#include <string.h>
#include <stdio.h>


#define ENCODER_COUNT_PER_REV	330.0f

#define TARGET_ANGLE_MIN		0.0f
#define TARGET_ANGLE_MAX		3600.0f
#define TARGET_ANGLE_STEP		90.0f
#define DEFAULT_TARGET_ANGLE	720.0f

#define POSITION_KP				0.35f
#define POSITION_KI				0.00f
#define POSITION_KD				0.02f
#define POSITION_INTEGRAL_MAX	0.0f
#define POSITION_OUTPUT_MAX		8.0f

#define SPEED_KP				10.0f
#define SPEED_KI				0.20f
#define SPEED_KD				0.10f
#define SPEED_INTEGRAL_MAX		300.0f
#define SPEED_OUTPUT_MAX		100.0f
#define PWM_MIN_EFFECTIVE		5.0f

#define POSITION_TOLERANCE		2.0f
#define SPEED_TOLERANCE			1.0f

typedef enum
{
	MOTOR_IDLE = 0,
	MOTOR_RUNNING,
	MOTOR_ARRIVED
} Motor_StateTypeDef;

static PID_TypeDef PositionPID;
static PID_TypeDef SpeedPID;

static volatile Motor_StateTypeDef MotorState = MOTOR_IDLE;
static volatile float TargetAngle = DEFAULT_TARGET_ANGLE;
static volatile float TargetPosition = 0.0f;
static volatile float ActualPosition = 0.0f;
static volatile float TargetSpeed = 0.0f;
static volatile float ActualSpeed = 0.0f;
static volatile float PWMOut = 0.0f;

static float Control_Abs(float Value)
{
	if (Value < 0.0f)
	{
		return -Value;
	}
	
	return Value;
}

static float Control_Limit(float Value, float Limit)
{
	if (Value > Limit)
	{
		Value = Limit;
	}
	else if (Value < -Limit)
	{
		Value = -Limit;
	}
	
	return Value;
}

static float Control_AngleToCount(float Angle)
{
	return Angle * ENCODER_COUNT_PER_REV / 360.0f;
}

static void Control_ShowStatus(void)
{
	OLED_ShowString(1, 1, "Ang:");
	OLED_ShowFloat2(1, 5, TargetAngle, 4);
	
	OLED_ShowString(2, 1, "Pos:");
	OLED_ShowFloat2(2, 5, ActualPosition, 5);
	
	OLED_ShowString(3, 1, "Spd:");
	OLED_ShowFloat2(3, 5, TargetSpeed, 2);
	
	OLED_ShowString(4, 1, "Run:");
	OLED_ShowNum(4, 5, MotorState, 1);
}

static void Control_AdjustTargetAngle(float Step)
{
	float NewAngle;
	
	NewAngle = TargetAngle + Step;
	if (NewAngle < TARGET_ANGLE_MIN)
	{
		NewAngle = TARGET_ANGLE_MIN;
	}
	else if (NewAngle > TARGET_ANGLE_MAX)
	{
		NewAngle = TARGET_ANGLE_MAX;
	}
	
	__disable_irq();
	TargetAngle = NewAngle;
	TargetPosition = Control_AngleToCount(TargetAngle);
	__enable_irq();
}

static void Control_StartMove(void)
{
	__disable_irq();
	ActualPosition = 0.0f;
	TargetPosition = Control_AngleToCount(TargetAngle);
	TargetSpeed = 0.0f;
	ActualSpeed = 0.0f;
	PWMOut = 0.0f;
	PID_Reset(&PositionPID);
	PID_Reset(&SpeedPID);
	MotorState = MOTOR_RUNNING;
	__enable_irq();
}

static void Control_StopMove(Motor_StateTypeDef NewState)
{
	Motor_SetPWM(0);
	PID_Reset(&PositionPID);
	PID_Reset(&SpeedPID);
	TargetSpeed = 0.0f;
	PWMOut = 0.0f;
	MotorState = NewState;
}

static float Control_GetPlannedSpeed(float PositionError)
{
	float Speed;
	float Direction;
	float Distance;
	
	if (PositionError >= 0.0f)
	{
		Direction = 1.0f;
	}
	else
	{
		Direction = -1.0f;
	}
	
	Distance = Control_Abs(PositionError);
	Speed = PID_Update(&PositionPID, TargetPosition, ActualPosition);
	Speed = Control_Limit(Speed, POSITION_OUTPUT_MAX);
	
	if (Distance > 40.0f)
	{
		Speed = Direction * POSITION_OUTPUT_MAX;
	}
	
	return Speed;
}

int main(void)
{
	uint8_t KeyNum;
	
	OLED_Init();
	OLED_Clear();
	Motor_Init();
	Serial_Init();
	Encoder_Init();
	
	PID_Init(&PositionPID);
	PID_SetTunings(&PositionPID, POSITION_KP, POSITION_KI, POSITION_KD);
	PID_SetIntegralLimit(&PositionPID, POSITION_INTEGRAL_MAX);
	PID_SetOutputLimit(&PositionPID, POSITION_OUTPUT_MAX);
	
	PID_Init(&SpeedPID);
	PID_SetTunings(&SpeedPID, SPEED_KP, SPEED_KI, SPEED_KD);
	PID_SetIntegralLimit(&SpeedPID, SPEED_INTEGRAL_MAX);
	PID_SetOutputLimit(&SpeedPID, SPEED_OUTPUT_MAX);
	PID_SetMinEffectiveOutput(&SpeedPID, PWM_MIN_EFFECTIVE);
	
	TargetPosition = Control_AngleToCount(TargetAngle);
	Control_ShowStatus();
	Key_Init();
	
	uint32_t Print_Count = 0;
	
	while (1)
	{
		KeyNum = Key_GetNum();
		
		if (KeyNum == 1)
		{
			Control_StartMove();
			Control_ShowStatus();
		}
		else if (KeyNum == 2)
		{
			Control_AdjustTargetAngle(-TARGET_ANGLE_STEP);
			Control_ShowStatus();
		}
		else if (KeyNum == 3)
		{
			Control_AdjustTargetAngle(TARGET_ANGLE_STEP);
			Control_ShowStatus();
		}
		
		if (Serial_GetRxPacketFlag())
		{
			char *packet = Serial_GetRxPacket();
			
			// 1. 处理 PID 参数更新指令，格式如：@S_P10.5I0.2D0.1
			if (strncmp(packet, "S_", 2) == 0) 
			{
				float p, i, d;
				if (sscanf(packet + 2, "P%fI%fD%f", &p, &i, &d) == 3)
				{
					// 添加简单的范围限幅，防止错误参数导致电机失控
					if (p >= 0 && p <= 500 && i >= 0 && i <= 500 && d >= 0 && d <= 500) {
						PID_SetTunings(&SpeedPID, p, i, d);
						Serial_Printf("ACK: SpeedPID Set P=%.2f I=%.2f D=%.2f\r\n", p, i, d);
					} else {
						Serial_Printf("ACK: SpeedPID Set FAILED (Out of bounds)\r\n");
					}
				}
			}
			// 2. 处理复位环境指令，格式：@RESET
			else if (strcmp(packet, "RESET") == 0)
			{
				Control_StopMove(MOTOR_IDLE);
				ActualPosition = 0.0f;
				PID_Reset(&PositionPID);
				PID_Reset(&SpeedPID);
				Serial_Printf("ACK: RESET OK\r\n");
			}
			// 3. 处理开始指令，格式：@START
			else if (strcmp(packet, "START") == 0)
			{
				Control_StartMove();
				Serial_Printf("ACK: START OK\r\n");
			}
			// 4. 处理获取数据指令，格式：@GET
			else if (strcmp(packet, "GET") == 0)
			{
				Serial_Printf("$%.2f,%.2f,%.2f,%.2f,%.2f,%d\r\n",
					TargetPosition,
					ActualPosition,
					TargetSpeed,
					ActualSpeed,
					PWMOut,
					(int)MotorState);
			}
		}
	}
}


void TIM4_IRQHandler(void)
{
	float PositionError;
	
	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
	{
		Key_Scan();
		
		ActualSpeed = Encoder_Get();
		ActualPosition += ActualSpeed;
		
		if (MotorState == MOTOR_RUNNING)
		{
			PositionError = TargetPosition - ActualPosition;
			
			if ((Control_Abs(PositionError) <= POSITION_TOLERANCE)
				&& (Control_Abs(ActualSpeed) <= SPEED_TOLERANCE))
			{
				Control_StopMove(MOTOR_ARRIVED);
				TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
				return;
			}
			
			TargetSpeed = Control_GetPlannedSpeed(PositionError);
			PWMOut = PID_Update(&SpeedPID, TargetSpeed, ActualSpeed);
			Motor_SetPWM((-1) * (int8_t)PWMOut);
		}
		else
		{
			Motor_SetPWM(0);
		}
		
		TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
	}
}
