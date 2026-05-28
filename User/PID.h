#ifndef __PID_H
#define __PID_H

typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float IntegralLimit;
	float OutputLimit;
	float MinEffectiveOutput;
	float Error;
	float LastError;
	float Integral;
} PID_TypeDef;

void PID_Init(PID_TypeDef *PID);
void PID_SetTunings(PID_TypeDef *PID, float Kp, float Ki, float Kd);
void PID_SetIntegralLimit(PID_TypeDef *PID, float Limit);
void PID_SetOutputLimit(PID_TypeDef *PID, float Limit);
void PID_SetMinEffectiveOutput(PID_TypeDef *PID, float MinOutput);
void PID_Reset(PID_TypeDef *PID);
float PID_Update(PID_TypeDef *PID, float Target, float Actual);

#endif
