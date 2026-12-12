#include "ADC_Read_Task.h"
#include "ADC_GetValue.h"
#include "ADC.h"
#include "cmsis_os.h"
#include "USART_Send.h"
#include "KEY_Scan.h"
//读取adc的值使用DMA轮询获取四个adc的值
void Read_Task( )
{
  //	MX_ADC1_Init();
  // 确保DMA处于就绪状态
  memset(My_adcData, 0, sizeof(My_adcData));
  //ADC硬件校准
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler(); // 校准失败报错
  }
  ADC_ZeroCalibration();
  while (1)
  {
    // 调用ADC_dispose函数读取4通道滤波后的电压值（mV）
		//Key_task();
    ADC_dispose();
		Usart_send_cotrol_data_task();
    vTaskDelay(35);

  }


}
