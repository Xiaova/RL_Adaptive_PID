#include "PID.h"

static float PID_Abs(float Value)
{
	if (Value < 0.0f)
	{
		return -Value;
	}
	
	return Value;
}

static float PID_Limit(float Value, float Limit)
{
	if (Limit <= 0.0f)
	{
		return Value;
	}
	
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

static float PID_ApplyMinEffectiveOutput(PID_TypeDef *PID, float Output)
{
	if (PID->MinEffectiveOutput <= 0.0f)
	{
		return Output;
	}
	
	if ((Output > 0.0f) && (Output < PID->MinEffectiveOutput))
	{
		Output = PID->MinEffectiveOutput;
	}
	else if ((Output < 0.0f) && (Output > -PID->MinEffectiveOutput))
	{
		Output = -PID->MinEffectiveOutput;
	}
	
	return Output;
}

void PID_Init(PID_TypeDef *PID)
{
	PID->Kp = 0.0f;
	PID->Ki = 0.0f;
	PID->Kd = 0.0f;
	PID->IntegralLimit = 0.0f;
	PID->OutputLimit = 0.0f;
	PID->MinEffectiveOutput = 0.0f;
	PID_Reset(PID);
}

void PID_SetTunings(PID_TypeDef *PID, float Kp, float Ki, float Kd)
{
	PID->Kp = Kp;
	PID->Ki = Ki;
	PID->Kd = Kd;
}

void PID_SetIntegralLimit(PID_TypeDef *PID, float Limit)
{
	PID->IntegralLimit = PID_Abs(Limit);
}

void PID_SetOutputLimit(PID_TypeDef *PID, float Limit)
{
	PID->OutputLimit = PID_Abs(Limit);
}

void PID_SetMinEffectiveOutput(PID_TypeDef *PID, float MinOutput)
{
	PID->MinEffectiveOutput = PID_Abs(MinOutput);
}

void PID_Reset(PID_TypeDef *PID)
{
	PID->Error = 0.0f;
	PID->LastError = 0.0f;
	PID->Integral = 0.0f;
}

float PID_Update(PID_TypeDef *PID, float Target, float Actual)
{
	float Output;
	
	PID->Error = Target - Actual;
	PID->Integral += PID->Error;
	PID->Integral = PID_Limit(PID->Integral, PID->IntegralLimit);
	
	Output = PID->Kp * PID->Error
		+ PID->Ki * PID->Integral
		+ PID->Kd * (PID->Error - PID->LastError);
	PID->LastError = PID->Error;
	
	Output = PID_Limit(Output, PID->OutputLimit);
	Output = PID_ApplyMinEffectiveOutput(PID, Output);
	
	return Output;
}
