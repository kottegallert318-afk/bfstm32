#include "motor.h"
/**
************************************************************************************************
* @brief    四翅独立驱动 运动算法（4驱版本）
* @param    None
* @return   None
* @author   创源启明		2025.12.28  (4驱扩展)
************************************************************************************************
**/
// 外部变量
WINGS_DATA Wings_Data;

/************ 运动速度变量 *************/

int motor_1_set_pwm;
int motor_2_set_pwm;
int motor_3_set_pwm;
int motor_4_set_pwm;

int motor_pwm[4];

extern uint8_t M_pos[4];

/************ PID结构体 *************/
/* 4驱: 四路独立PID控制器 */
pid_type_def motor_1_pid, motor_2_pid, motor_3_pid, motor_4_pid;

/************** 速度PID限幅 *************/
const float motore_max_out=12000, motor_max_iout=4095; //速度环限幅


/**电机PID初始化 - 4驱版本**/
void Chassis_PID_Init(void) 
{
	const float motor_1_speed_pid[3] = {MOTOR_1_SPEED_PID_KP, MOTOR_1_SPEED_PID_KI, MOTOR_1_SPEED_PID_KD};
	const float motor_2_speed_pid[3] = {MOTOR_2_SPEED_PID_KP, MOTOR_2_SPEED_PID_KI, MOTOR_2_SPEED_PID_KD};
	const float motor_3_speed_pid[3] = {MOTOR_3_SPEED_PID_KP, MOTOR_3_SPEED_PID_KI, MOTOR_3_SPEED_PID_KD};
	const float motor_4_speed_pid[3] = {MOTOR_4_SPEED_PID_KP, MOTOR_4_SPEED_PID_KI, MOTOR_4_SPEED_PID_KD};
	
	PID_init(&motor_1_pid, PID_POSITION, motor_1_speed_pid, motore_max_out, motor_max_iout);
	PID_init(&motor_2_pid, PID_POSITION, motor_2_speed_pid, motore_max_out, motor_max_iout);
	PID_init(&motor_3_pid, PID_POSITION, motor_3_speed_pid, motore_max_out, motor_max_iout);
	PID_init(&motor_4_pid, PID_POSITION, motor_4_speed_pid, motore_max_out, motor_max_iout);
}



uint8_t state = Default;


/*************** 电机PID计算 - 4驱版本 ****************/
void Motor_PID_Control(void)
{
	/* M1 左前翅 PID */
	Wings_Data.Wings_motor[0].Target_Speed = motor_pwm[0] = 
		PID_calc(&motor_1_pid, Wings_Data.Wings_motor[0].Corrective_Angle, Wings_Data.Wings_motor[0].Target_Angle) 
		* Wings_Data.Wings_motor[0].motor_dir;
	
	/* M2 左后翅 PID */
	Wings_Data.Wings_motor[1].Target_Speed = motor_pwm[1] = 
		PID_calc(&motor_2_pid, Wings_Data.Wings_motor[1].Corrective_Angle, Wings_Data.Wings_motor[1].Target_Angle) 
		* Wings_Data.Wings_motor[1].motor_dir;
	
	/* M3 右前翅 PID */
	Wings_Data.Wings_motor[2].Target_Speed = motor_pwm[2] = 
		PID_calc(&motor_3_pid, Wings_Data.Wings_motor[2].Corrective_Angle, Wings_Data.Wings_motor[2].Target_Angle) 
		* Wings_Data.Wings_motor[2].motor_dir;
	
	/* M4 右后翅 PID */
	Wings_Data.Wings_motor[3].Target_Speed = motor_pwm[3] = 
		PID_calc(&motor_4_pid, Wings_Data.Wings_motor[3].Corrective_Angle, Wings_Data.Wings_motor[3].Target_Angle) 
		* Wings_Data.Wings_motor[3].motor_dir;
	
	Set_Pwm(motor_pwm[M_pos[0]], motor_pwm[M_pos[1]], motor_pwm[M_pos[2]], motor_pwm[M_pos[3]]);
}


/**************************************************************************
Function: Assign a value to the PWM register to control wheel speed and direction
功能：赋值给PWM寄存器控制四路电机转速及方向角度
输入：motor1_out - M1左前翅PWM, motor2_out - M2左后翅PWM
      motor3_out - M3右前翅PWM, motor4_out - M4右后翅PWM
**************************************************************************/

// 分支消除的 int16 绝对值（两补码）
static inline uint16_t abs16_fast(int16_t x) {
    int16_t m = x >> 15;            // x<0 → -1；x>=0 → 0
    return (uint16_t)((x ^ m) - m); // 等价于 abs(x)
}

void Set_Pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    // -------- Motor 1 左前翅 (TIM2 CH1/CH2) --------
    uint16_t pwm1  = abs16_fast(m1);
    uint16_t mask1 = (uint16_t)-(m1 > 0);      // >0 → 0xFFFF；<=0 → 0x0000
    PWM_M1_2 = (uint16_t)(pwm1 & mask1);       // 正转：CH2=pwm
    PWM_M1_1 = (uint16_t)(pwm1 & ~mask1);      // 反/停：CH1=pwm

    // -------- Motor 2 左后翅 (TIM2 CH3/CH4) --------
    uint16_t pwm2  = abs16_fast(m2);
    uint16_t mask2 = (uint16_t)-(m2 > 0);
    PWM_M2_2 = (uint16_t)(pwm2 & mask2);
    PWM_M2_1 = (uint16_t)(pwm2 & ~mask2);

    // -------- Motor 3 右前翅 (TIM3 CH1/CH2) --------
    uint16_t pwm3  = abs16_fast(m3);
    uint16_t mask3 = (uint16_t)-(m3 > 0);
    PWM_M3_2 = (uint16_t)(pwm3 & mask3);
    PWM_M3_1 = (uint16_t)(pwm3 & ~mask3);

    // -------- Motor 4 右后翅 (TIM3 CH3/CH4) --------
    uint16_t pwm4  = abs16_fast(m4);
    uint16_t mask4 = (uint16_t)-(m4 > 0);
    PWM_M4_2 = (uint16_t)(pwm4 & mask4);
    PWM_M4_1 = (uint16_t)(pwm4 & ~mask4);
}

int16_t Encoder_unwrap(int16_t value)
{
	if(value >= 3072)
		return value - 4095;
	else if(value <= -3072)
		return value + 4095;
	else if(abs(value)>100&&abs(value)<3072)
		return 0;
	else
		return value;
		
	
	
}

int8_t Get_encoder_dir(int16_t value)
{
	if(value < 0)
		return 1;
	else if(value > 0)
		return -1;
	
	return 0;	
}

uint16_t Get_correct_ad(int8_t encoder_dir, uint16_t ad_value)
{
	if(encoder_dir == 1)
		return ad_value;
	else if(encoder_dir == -1)
		return MAX_VALUE-ad_value;

	return 0;
}

int8_t Compare(int16_t value, int16_t max, int16_t min)
{
	if(value != 0)
	{
		if(value > max)
			return 1;
		else if(value < min)
			return -1;
	}
	return 0;
	
}
