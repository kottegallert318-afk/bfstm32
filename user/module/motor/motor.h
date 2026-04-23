#ifndef __MOTOR_H
#define __MOTOR_H


#include "pid.h"
#include "main.h"
#include "AS5600_PWM.h"
#include "stm32g0xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>


typedef struct {
    struct {
		uint16_t MOTOR_MIDPOINT;
        uint16_t Corrective_Angle;   // 校正角度（位置校准后的角度）
        int16_t Target_Angle;       // 目标角度（PID控制的目标位置，位与Corrective_Angle一致）
        int16_t Target_Speed;       // 目标转速（位：RPM 或 度/秒，视具体而定）
		int8_t encoder_dir;
		int8_t motor_dir;
    } Wings_motor[5];   // 数组：[0]左前, [1]左后, [2]右前, [3]右后, [4]预留;
    
} WINGS_DATA;

enum
{
	Default, 		
	Encoder_cali, 	
	Motor_cali,
	Flash_write,
	Cali_ok,

	NONE,
};


extern uint8_t state;
extern WINGS_DATA Wings_Data;

/* ========== 四路独立 PID 控制器 ========== */
extern pid_type_def motor_1_pid;    // M1 左前翅 PID
extern pid_type_def motor_2_pid;    // M2 左后翅 PID
extern pid_type_def motor_3_pid;    // M3 右前翅 PID
extern pid_type_def motor_4_pid;    // M4 右后翅 PID

/* ========== PID 参数定义 ========== */
#define KP 	20.0f
#define KD  00.0f

#define MOTOR_1_SPEED_PID_KP KP
#define MOTOR_1_SPEED_PID_KI 0.0f
#define MOTOR_1_SPEED_PID_KD KD

#define MOTOR_2_SPEED_PID_KP KP
#define MOTOR_2_SPEED_PID_KI 0.0f
#define MOTOR_2_SPEED_PID_KD KD

#define MOTOR_3_SPEED_PID_KP KP
#define MOTOR_3_SPEED_PID_KI 0.0f
#define MOTOR_3_SPEED_PID_KD KD

#define MOTOR_4_SPEED_PID_KP KP
#define MOTOR_4_SPEED_PID_KI 0.0f
#define MOTOR_4_SPEED_PID_KD KD

// 翅膀编号布局:
// 1(左前)	3(右前)
// 
// 2(左后)	4(右后)


/* ========== M1 左前翅 PWM (TIM2 CH1/CH2) ========== */
#define PWM_M1_1 	  TIM2->CCR1	 // PA15
#define PWM_M1_2 	  TIM2->CCR2	 // PB3

/* ========== M2 左后翅 PWM (TIM2 CH3/CH4) ========== */
#define PWM_M2_1 	  TIM2->CCR3	 // PA2
#define PWM_M2_2 	  TIM2->CCR4	 // PA3

/* ========== M3 右前翅 PWM (TIM3 CH1/CH2) ========== */
#define PWM_M3_1 	  TIM3->CCR1	 // PB4
#define PWM_M3_2 	  TIM3->CCR2	 // PB5

/* ========== M4 右后翅 PWM (TIM3 CH3/CH4) ========== */
#define PWM_M4_1 	  TIM3->CCR3	 // PB0
#define PWM_M4_2 	  TIM3->CCR4	 // PB1


extern void Motor_PID_Control(void);
extern void Chassis_PID_Init(void);
extern void Set_Pwm(int16_t motor1_out, int16_t motor2_out, int16_t motor3_out, int16_t motor4_out);
extern uint16_t myabs(int16_t a);
extern void Motor_ECD_Control(void);
int16_t Encoder_unwrap(int16_t value);
int8_t Get_encoder_dir(int16_t value);
uint16_t Get_correct_ad(int8_t encoder_dir, uint16_t ad_value);
int8_t Compare(int16_t value, int16_t max, int16_t min);
#endif
