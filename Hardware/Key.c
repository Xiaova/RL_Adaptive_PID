#include "stm32f10x.h"                  // Device header

#define KEY_DEBOUNCE_COUNT		2
#define KEY_EVENT_BUFFER_SIZE	8

typedef struct
{
	uint16_t Pin;
	uint8_t Num;
	uint8_t LastRaw;
	uint8_t Stable;
	uint8_t Count;
} Key_StateTypeDef;

static Key_StateTypeDef Key_StateList[3] =
{
	{GPIO_Pin_10, 1, 0, 0, 0},
	{GPIO_Pin_11, 2, 0, 0, 0},
	{GPIO_Pin_14, 3, 0, 0, 0}
};

static volatile uint8_t Key_EventBuffer[KEY_EVENT_BUFFER_SIZE];
static volatile uint8_t Key_EventReadIndex;
static volatile uint8_t Key_EventWriteIndex;

static void Key_EventPush(uint8_t KeyNum)
{
	uint8_t NextWriteIndex;
	
	NextWriteIndex = (Key_EventWriteIndex + 1) % KEY_EVENT_BUFFER_SIZE;
	if (NextWriteIndex != Key_EventReadIndex)
	{
		Key_EventBuffer[Key_EventWriteIndex] = KeyNum;
		Key_EventWriteIndex = NextWriteIndex;
	}
}

static void Key_ScanOne(Key_StateTypeDef *Key)
{
	uint8_t Raw;
	
	Raw = (GPIO_ReadInputDataBit(GPIOB, Key->Pin) == 0) ? 1 : 0;
	
	if (Raw == Key->LastRaw)
	{
		if (Key->Count < KEY_DEBOUNCE_COUNT)
		{
			Key->Count ++;
		}
	}
	else
	{
		Key->LastRaw = Raw;
		Key->Count = 1;
	}
	
	if ((Key->Count >= KEY_DEBOUNCE_COUNT) && (Key->Stable != Raw))
	{
		Key->Stable = Raw;
		if (Key->Stable == 1)
		{
			Key_EventPush(Key->Num);
		}
	}
}

void Key_Scan(void)
{
	uint8_t i;
	
	for (i = 0; i < 3; i ++)
	{
		Key_ScanOne(&Key_StateList[i]);
	}
}

void Key_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_14;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	TIM_InternalClockConfig(TIM4);
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 100 - 1;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 7200 - 1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);
	
	TIM_ClearFlag(TIM4, TIM_FLAG_Update);
	TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_Cmd(TIM4, ENABLE);
}

uint8_t Key_GetNum(void)
{
	uint8_t KeyNum;
	
	KeyNum = 0;
	
	__disable_irq();
	if (Key_EventReadIndex != Key_EventWriteIndex)
	{
		KeyNum = Key_EventBuffer[Key_EventReadIndex];
		Key_EventReadIndex = (Key_EventReadIndex + 1) % KEY_EVENT_BUFFER_SIZE;
	}
	__enable_irq();
	
	return KeyNum;
}

