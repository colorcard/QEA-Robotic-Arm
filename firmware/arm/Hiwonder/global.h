// <<< Use Configuration Wizard in Context Menu >>>
#ifndef __GLOBAL_H__
#define __GLOBAL_H__

#include "main.h"
#include <string.h>
#include "led.h"
#include "pwm_servos.h"

/* 宏函数 获得A的低八位 */
#define GET_LOW_BYTE(A) ((uint8_t)(A))
/* 宏函数 获得A的高八位 */
#define GET_HIGH_BYTE(A) ((uint8_t)((A) >> 8))
/* 宏函数 将高地八位合成为十六位 */
#define BYTE_TO_HW(A, B) ((((uint16_t)(A)) << 8) | (uint8_t)(B))

/* 单位：ms */
#define LED_HANDLER_PERIOD       	LED_TIMER_PERIOD
#define PWM_SERVOS_HANDLER_PERIOD	MIN_RUNNING_TIME
#define BUTTON_HANDLER_PERIOD    	20
#define BUZZER_HANDLER_PERIOD       25
#define SOFTWARE_VERSION			1

/* 对应坐标(15,0,2) */
#define PWM_SERVO1_RESET_DUTY 			   			 1300
#define PWM_SERVO2_RESET_DUTY 			  			 1500
#define PWM_SERVO3_RESET_DUTY 			   			  550
#define PWM_SERVO4_RESET_DUTY 			   			  550
#define PWM_SERVO5_RESET_DUTY 			  			 1300
#define PWM_SERVO6_RESET_DUTY 			  			 1500

#define SERIAL_SERVO1_RESET_DUTY		   			  226
#define SERIAL_SERVO2_RESET_DUTY		   			  500 
#define SERIAL_SERVO3_RESET_DUTY		   			  177 
#define SERIAL_SERVO4_RESET_DUTY		   			  129 
#define SERIAL_SERVO5_RESET_DUTY		   			  408 
#define SERIAL_SERVO6_RESET_DUTY		   			  500 

// <o>Arm Type
//  <i>Select servo type
//  <0=> PWM Servos Arm
//  <1=> Serial Servos Arm
#define ARM_SELECT				0
#if (ARM_SELECT == 0)
	#define SERVO_TYPE			1
#elif (ARM_SELECT == 1)
	#define SERVO_TYPE			2
#endif

#if (SERVO_TYPE == 1)
	#define PS2_SET_MAX_DUTY							 2500
	#define PS2_SET_MIN_DUTY							  500
#elif (SERVO_TYPE == 2)
	#define PS2_SET_MAX_DUTY							  875
	#define PS2_SET_MIN_DUTY							  125
#endif

// <o>Control Mode
//  <i>Select control mode
//  <0=> PC Control
//  <1=> Bluetooth Control
#define CONTROL_MODE		0
#if (CONTROL_MODE == 0)
	#define PC_CONTROL
#elif (CONTROL_MODE == 1)
	#define BLUETOOTH_CONTROL	
#endif

// <o>Chassis Select
//  <i>Select chassis type
//  <0=> None
//  <1=> Mecanum Chassis
//  <2=> Differential Chassis
#define CHASSIS_SELECT				0
#if (CHASSIS_SELECT == 1)
	#define MECANUM_CHASSIS
#elif (CHASSIS_SELECT == 2)
	#define DIFFERENTIAL_CHASSIS
#endif

// <o>Ultrasound Sensor
//  <i>Enable or disable the ultrasound ranging module
//  <0=> Disable
//  <1=> Enable
#define ULTRASOUND_ENABLE			0

/*
 * ==================== 视觉靠拢抓取参数区 ====================
 *
 * 这一区域的参数就是当前方案的“调参总入口”。
 * 后续你上机调试时，优先只改这里，不要一开始就改 main.c 里的算法。
 *
 * 强烈建议按下面顺序调：
 * 1. VISION_ALIGN_START_X / Y / Z
 *    先让观察位能稳定看到目标。
 * 2. VISION_TARGET_CX / CY
 *    再标定“什么像素位置代表已经对准可以抓”。
 * 3. VISION_X_ERROR_SIGN / VISION_Y_ERROR_SIGN
 *    如果机械臂越调越偏，先改方向符号。
 * 4. VISION_PIXEL_TO_ARM_X / Y
 *    再调像素误差到机械臂位移的比例。
 * 5. VISION_MAX_STEP_X / Y、VISION_TOLERANCE_X / Y
 *    最后调速度感、抖动和最终容差。
 *
 * 当前数值都是经验值，只保证给你一个可起步版本，不保证直接最优。
 */
/* 视觉对准阶段的“观察位”。
 * 机械臂会先移动到这里，再根据画面中的 cx/cy 做迭代修正。
 * 这三个值的首要目标不是抓取，而是“看得见、看得稳”。
 */
#define VISION_ALIGN_START_X			20.0f
#define VISION_ALIGN_START_Y			 0.0f
#define VISION_ALIGN_START_Z			 0.0f

/* 最终下压抓取时使用的 Z 高度。
 * 数值太高会抓空，太低会撞桌面或顶住色块。
 * 一般在观察位调稳定后，再单独慢慢试这个值。
 */
#define VISION_GRAB_Z					-13.0f

/* 目标像素点：
 * 当爪子正对色块中心、此时直接向下抓应该成功，
 * 那一刻色块中心在图像中的像素坐标，就是这两个值。
 * 注意：它不一定正好在画面中心，必须按你的相机安装位置实测。
 */
#define VISION_TARGET_CX				 335 
#define VISION_TARGET_CY				 125

/* 对准容差：
 * 当色块中心与目标像素点的误差落在这个范围内，
 * 系统就认为已经“足够对准”，允许进入下压抓取。
 * 容差太小：会来回微调、难以停下。
 * 容差太大：会提前抓，导致偏抓或抓空。
 */
#define VISION_TOLERANCE_X				  12
#define VISION_TOLERANCE_Y				  12

/* 像素误差 -> 机械臂坐标修正比例。
 * 含义：画面中偏 1 个像素，机械臂在对应轴上修正多少坐标单位。
 * 当前按经验取值，适合作为起步值。
 * 数值越大：动作越猛，收敛快，但更容易过冲。
 * 数值越小：动作越稳，但可能靠拢很慢。
 */
#define VISION_PIXEL_TO_ARM_X			0.015f
#define VISION_PIXEL_TO_ARM_Y			0.015f

/* 方向符号。
 * 如果色块明明偏左，机械臂却越修越往反方向走，
 * 不要先改公式，先把这里从 1.0f 改成 -1.0f。
 */
#define VISION_X_ERROR_SIGN				1.0f
#define VISION_Y_ERROR_SIGN				1.0f

/* 单次最大修正步长。
 * 这是防抖参数，防止一次移动过猛。
 * 如果看到机械臂左右来回摆，优先减小这里。
 */
#define VISION_MAX_STEP_X				0.8f
#define VISION_MAX_STEP_Y				0.8f

/* 视觉对准允许的工作空间边界。
 * 作用是防止 current_grab_x/current_grab_y 在迭代中跑飞。
 * 这也是一个安全边界，建议不要随意放得太宽。
 */
#define VISION_WORK_MIN_X				10.0f
#define VISION_WORK_MAX_X				20.0f
#define VISION_WORK_MIN_Y			   -10.0f
#define VISION_WORK_MAX_Y				10.0f

/* 时序参数。
 * 这些参数决定了“移动多快、停稳多久、最多调几次”。
 *
 * VISION_ALIGN_MOVE_TIME:
 *   每次视觉微调时，机械臂运动所用时间。
 * VISION_ALIGN_SETTLE_TIME:
 *   每次微调后等待画面稳定的时间。
 * VISION_APPROACH_TIME:
 *   从观察高度下降到抓取高度所用时间。
 * VISION_GRAB_SETTLE_TIME:
 *   下压到抓取位后，等待机械臂彻底停稳的时间。
 * VISION_MAX_ALIGN_ITERATIONS:
 *   最多允许做多少轮视觉迭代，超过后直接尝试抓取。
 * VISION_MAX_LOST_FRAMES:
 *   连续丢失目标多少帧后，放弃本轮并回初始位。
 */
#define VISION_ALIGN_MOVE_TIME			 250
#define VISION_ALIGN_SETTLE_TIME			 300
#define VISION_APPROACH_TIME			 500
#define VISION_GRAB_SETTLE_TIME			 400
#define VISION_MAX_ALIGN_ITERATIONS		  12
#define VISION_MAX_LOST_FRAMES			   5

extern LEDHandleTypeDef led;
extern LEDHandleTypeDef led1;

#endif
// <<< end of configuration section >>>


