#include "Botton.h"

#include "main.h"

//低电平触发 ，PB2；
void Botton1_ON()
{
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_2,GPIO_PIN_RESET);//低电平
}

//低电平触发 ，PB2；
void Botton1_OFF()
{
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_2,GPIO_PIN_SET);//高电平
}

//低电平触发PB3,4；
void Botton2_3_ON()
{
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_RESET);//低电平
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
}


void Botton2_3_OFF()
{
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
}
