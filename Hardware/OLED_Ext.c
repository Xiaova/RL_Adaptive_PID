#include "stm32f10x.h"
#include "OLED.h"
#include "OLED_Ext.h"

void OLED_ShowFloat2(uint8_t Line, uint8_t Column, float Number, uint8_t IntLength)
{
	uint32_t Integer;
	uint32_t Fraction;
	
	if (Number < 0.0f)
	{
		OLED_ShowChar(Line, Column, '-');
		Number = -Number;
	}
	else
	{
		OLED_ShowChar(Line, Column, ' ');
	}
	
	Integer = (uint32_t)Number;
	Fraction = (uint32_t)((Number - Integer) * 100.0f + 0.5f);
	if (Fraction >= 100)
	{
		Integer ++;
		Fraction -= 100;
	}
	
	OLED_ShowNum(Line, Column + 1, Integer, IntLength);
	OLED_ShowChar(Line, Column + 1 + IntLength, '.');
	OLED_ShowNum(Line, Column + 2 + IntLength, Fraction, 2);
}
