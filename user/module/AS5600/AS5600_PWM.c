#include "AS5600_PWM.h"

void AS5600_PWM_Init(void)
{
	HAL_ADCEx_Calibration_Start(&hadc1);
}

uint16_t AD_Value[4];

HAL_StatusTypeDef hhStatue;

extern uint8_t E_pos[4];
extern bool ad_dir;

void StarAndGetResult(void){

	hhStatue=HAL_ADC_Start_DMA(&hadc1,(uint32_t*)AD_Value,4);
	if(hhStatue!=HAL_OK){
		AD_Value[0]=0;
		AD_Value[1]=0;
		AD_Value[2]=0;
		AD_Value[3]=0;
	}
	while (hdma_adc1.State!=HAL_DMA_STATE_READY);
	HAL_ADC_Stop_DMA(&hadc1);
	
	/* 4-drive: compute corrective angle for all 4 wings */
	/* [0] Left-Front  [1] Left-Rear  [2] Right-Front  [3] Right-Rear */
	Wings_Data.Wings_motor[0].Corrective_Angle = PROCESS_VALUE(Get_correct_ad(Wings_Data.Wings_motor[0].encoder_dir, AD_Value[E_pos[0]]), Wings_Data.Wings_motor[0].MOTOR_MIDPOINT);
	Wings_Data.Wings_motor[1].Corrective_Angle = PROCESS_VALUE(Get_correct_ad(Wings_Data.Wings_motor[1].encoder_dir, AD_Value[E_pos[1]]), Wings_Data.Wings_motor[1].MOTOR_MIDPOINT);
	Wings_Data.Wings_motor[2].Corrective_Angle = PROCESS_VALUE(Get_correct_ad(Wings_Data.Wings_motor[2].encoder_dir, AD_Value[E_pos[2]]), Wings_Data.Wings_motor[2].MOTOR_MIDPOINT);
	Wings_Data.Wings_motor[3].Corrective_Angle = PROCESS_VALUE(Get_correct_ad(Wings_Data.Wings_motor[3].encoder_dir, AD_Value[E_pos[3]]), Wings_Data.Wings_motor[3].MOTOR_MIDPOINT);

}