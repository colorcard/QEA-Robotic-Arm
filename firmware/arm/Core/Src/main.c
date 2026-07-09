/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 整合视觉云台+二连杆Arm_Auto_Move自动拓展抓取范围 视觉抓取完整工程
  * 优化点：串口IDLE中断收发、无阻塞状态机、全非阻塞串口、蓝牙指令不丢失
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "math.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "global.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "led.h"
#include "buzzer.h"
#include "robot_arm.h"
#include "wonder_mv.h"
#if (ULTRASOUND_ENABLE == 1)
#include "ultrasound.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
RecognitionHanleTypeDef color;
/* USER CODE END PTD */

/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint16_t dis;
uint8_t running_state = 0;
uint8_t align_iterations = 0;
uint8_t lost_frames = 0;

float current_grab_x = BASE_ARM_X;
float x_inc_total = 0.0f; //云台累计偏移
float cur_theta1 = 45.0f;
float cur_theta2, cur_theta3;
uint32_t move_time = 600;

// ========== 云台扫描参数 ==========
float scan_offset = 0.0f;    // 当前扫描偏移量
float scan_step = 15.0f;       // 每次扫描步进增大，减少舵机频繁动作
const float scan_max = 2100.0f;// 最大向右偏移限位
const float scan_min = 900.0f;// 最大向左偏移限位

// 蓝牙控制变量
uint8_t target_color_id = 0;

// ========== 串口IDLE中断接收配置 ==========
#define UART_RX_BUF_LEN 64
uint8_t uart_rx_buf[UART_RX_BUF_LEN];
uint16_t rx_data_len = 0;

// ========== printf 非阻塞发送缓存 ==========
#define TX_IT_BUF_LEN 64
char tx_it_buf[TX_IT_BUF_LEN];
uint16_t tx_buf_idx = 0;

// ========== 状态机无阻塞计时戳 ==========
uint32_t state_tick = 0;

// 对准丢失后保持搜寻帧数
uint8_t track_hold_frames = 0;

/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */
static float clampf(float value, float min_value, float max_value);
static uint8_t vision_update_grab_pose(void);
int Angle_To_Duty(float ang);
uint8_t Arm_Move_To_XY(float target_x, float target_h, uint32_t time);
uint8_t Arm_Move_To_XY_Extend(float target_x, float target_h, float wrist_offset, uint32_t time);
uint8_t Arm_Auto_Move(float target_x, float target_h, uint32_t time);
void UART_SendStringIT(UART_HandleTypeDef *hu, char *str);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//限幅工具
static float clampf(float value, float min_value, float max_value)
{
	if(value < min_value) return min_value;
	if(value > max_value) return max_value;
	return value;
}

// 串口字符串非阻塞发送封装
void UART_SendStringIT(UART_HandleTypeDef *hu, char *str)
{
	if(HAL_UART_GetState(hu) != HAL_UART_STATE_READY)
		return;
	uint16_t len = strlen(str);
	HAL_UART_Transmit_IT(hu, (uint8_t *)str, len);
}

//串口重定向 完全非阻塞 不卡主循环
int fputc(int ch,FILE *f)
{
	tx_it_buf[tx_buf_idx++] = ch;
	// 换行或者缓存满自动发送
	if(ch == '\n' || tx_buf_idx >= TX_IT_BUF_LEN - 1)
	{
		if(HAL_UART_GetState(&huart1) == HAL_UART_STATE_READY)
		{
			HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_it_buf, tx_buf_idx);
		}
		tx_buf_idx = 0;
		memset(tx_it_buf, 0, sizeof(tx_it_buf));
	}
	return ch;
}

//角度转舵机脉宽
int Angle_To_Duty(float ang)
{
    if(ang < 0)    ang = 0;
    if(ang > 180)  ang = 180;
    return 500 + (int)(ang * 2000.0f / 180.0f);
}
/* USER CODE END 0 */

//标准竖直爪姿态二连杆逆解
uint8_t Arm_Move_To_XY(float target_x, float target_h, uint32_t time)
{
    float dist = sqrtf(target_x * target_x + target_h * target_h);
    if (dist < fabsf(L1 - L2) || dist > (L1 + L2)) return 0;

    float cos_theta1 = (target_x * target_x + target_h * target_h + L1*L1 - L2*L2) / (2.0f * L1 * dist);
    if (fabsf(cos_theta1) > 1.0f) return 0;
    float theta1_rad = atan2f(target_h, target_x) + acosf(cos_theta1);
    float theta1_deg = theta1_rad * 180.0f / PI;
    if (theta1_deg < 0) theta1_deg = 0;
    if (theta1_deg > 180) theta1_deg = 180;

    float rad1 = theta1_deg * PI / 180.0f;
    float A = L1 * sinf(rad1);
    float cos_sum = (A - target_h) / L2;
    if (cos_sum < -1.0f || cos_sum > 1.0f) return 0;
    float sum_rad = acosf(cos_sum);
    float sum_deg = sum_rad * 180.0f / PI;
    float theta2_deg = sum_deg - theta1_deg;
    float theta3_deg = 90.0f - sum_deg;

    if (theta1_deg < 0 || theta1_deg > 180) return 0;
    if (theta2_deg < 0 || theta2_deg > 180) return 0;
    if (theta3_deg < 0 || theta3_deg > 180) return 0;
    if (theta1_deg > 90.0f) return 0;

    int d1 = Angle_To_Duty(180.0f - theta1_deg);
    int d2 = Angle_To_Duty(theta2_deg);
    int d3 = Angle_To_Duty(theta3_deg);
    pwm_servo_duty_set(&pwm_servos[1], d1, time);
    pwm_servo_duty_set(&pwm_servos[2], d2, time);
    pwm_servo_duty_set(&pwm_servos[3], d3, time);

    cur_theta1 = 180.0f - theta1_deg;
    cur_theta2 = theta2_deg;
    cur_theta3 = theta3_deg;
    return 1;
}

//腕部前倾拓展行程逆解，wrist_offset=爪倾斜角度
uint8_t Arm_Move_To_XY_Extend(float target_x, float target_h, float wrist_offset, uint32_t time)
{
    float total_tilt_deg = 90.0f - wrist_offset;
    float total_tilt_rad = total_tilt_deg * PI / 180.0f;
    float claw_dx = L3 * cosf(total_tilt_rad);
    float base_x = target_x - claw_dx;
    float base_h = target_h;

    float dist = sqrtf(base_x * base_x + base_h * base_h);
    if (dist < fabsf(L1 - L2) || dist > (L1 + L2)) return 0;

    float cos_theta1 = (base_x * base_x + base_h * base_h + L1*L1 - L2*L2) / (2.0f * L1 * dist);
    if (fabsf(cos_theta1) > 1.0f) return 0;
    float theta1_rad = atan2f(base_h, base_x) + acosf(cos_theta1);
    float theta1_deg = theta1_rad * 180.0f / PI;
    if (theta1_deg < 0) theta1_deg = 0;
    if (theta1_deg > 180) theta1_deg = 180;

    float rad1 = theta1_deg * PI / 180.0f;
    float A = L1 * sinf(rad1);
    float cos_sum = (A - base_h) / L2;
    if (cos_sum < -1.0f || cos_sum > 1.0f) return 0;
    float sum_rad = acosf(cos_sum);
    float sum_deg = sum_rad * 180.0f / PI;
    float theta2_deg = sum_deg - theta1_deg;
    float theta3_deg = (90.0f - sum_deg) + wrist_offset;

    if (theta1_deg < 0 || theta1_deg > 180) return 0;
    if (theta2_deg < 0 || theta2_deg > 180) return 0;
    if (theta3_deg < 0 || theta3_deg > 180) return 0;
    if (theta1_deg > 90.0f) return 0;

    int d1 = Angle_To_Duty(180.0f - theta1_deg);
    int d2 = Angle_To_Duty(theta2_deg);
    int d3 = Angle_To_Duty(theta3_deg);
    pwm_servo_duty_set(&pwm_servos[1], d1, time);
    pwm_servo_duty_set(&pwm_servos[2], d2, time);
    pwm_servo_duty_set(&pwm_servos[3], d3, time);

    cur_theta1 = 180.0f - theta1_deg;
    cur_theta2 = theta2_deg;
    cur_theta3 = theta3_deg;
    return 1;
}

/**
 * @brief 自动适配姿态对外统一运动接口
 * 特性：优先竖直爪；点位不可达自动遍历0~60°腕前倾拓展最大抓取X行程
 */
uint8_t Arm_Auto_Move(float target_x, float target_h, uint32_t time)
{
    //优先标准竖直姿态
//    if (Arm_Move_To_XY(target_x, target_h, time) == 1)
//    {
//        return 1;
//    }

    for (int i = 5; i <= 30; i += 1)
    {
        if (Arm_Move_To_XY_Extend(target_x, target_h, i, time) == 1)
        {
            return 1;
        }
    }
    //所有姿态均无法抵达
    return 0;
}

/**
 * @brief 视觉校准核心函数
 * 画面左右err_x → 云台servo6旋转校正，机械臂不动
 * 画面上下err_y → 修正机械臂前后X，调用Arm_Auto_Move自动拓展行程，高度固定FIX_ARM_H
 * return 1=像素进入死区对准完成  0=继续校正
 */
static uint8_t vision_update_grab_pose(void)
{
	int16_t err_x;
	int16_t err_y;
	float step_x;

	wonder_mv_color_recognition(&color);
	// 情况1：成功识别到目标色块
	if(color.id == target_color_id && target_color_id != 0)
	{
		lost_frames = 0;
		track_hold_frames = 0; // 找到物体，清空丢失保持计数

		err_x = (int16_t)color.position.x - CENTER_X;
		err_y = (int16_t)color.position.y - CENTER_Y;

		//像素误差小于死区，判定完全对准
		if((abs(err_x) <= DEADBAND_X) && (abs(err_y) <= DEADBAND_Y))
		{
			return 1;
		}

		//1、左右偏差仅云台旋转，机械臂不动作
		if(fabs((float)err_x) > DEADBAND_X)
		{
			float x_step = 3 * map((float)err_x, -160.0f, 160.0f, -8, 8);
			x_inc_total += x_step;
			x_inc_total = clampf(x_inc_total, -1000, 1000);
			robot_arm_knot_run(6, (int)(PWM_SERVO6_RESET_DUTY + x_inc_total), move_time);
		}

		//2、上下像素误差映射机械臂前后X，高度固定
		step_x = map((float)err_y, -120.0f, 120.0f, -25.0f, 25.0f);
		step_x = clampf(step_x, -1.0f, 1.0f);
		current_grab_x = clampf(current_grab_x + step_x, 50.0f, 220.0f);

		Arm_Auto_Move(current_grab_x, FIX_ARM_H, move_time);
		pwm_servo_duty_set(&pwm_servos[4], PWM_SERVO2_RESET_DUTY + x_inc_total, move_time);

		return 0;
	}
	// 情况2：当前帧丢失目标色块
	else
	{
		if(lost_frames < 255) lost_frames++;

		// 丢失后开启保持搜寻模式
		if(track_hold_frames < TRACK_HOLD_MAX)
		{
			track_hold_frames++;
			// 不改动云台偏移x_inc_total、不重置current_grab_x
			// 云台、机械臂维持上一帧的偏移位置不动，继续等待物体重新进入视野
			robot_arm_knot_run(6, (int)(PWM_SERVO6_RESET_DUTY + x_inc_total), move_time);
			Arm_Auto_Move(current_grab_x, FIX_ARM_H, move_time);
			pwm_servo_duty_set(&pwm_servos[4], PWM_SERVO2_RESET_DUTY + x_inc_total, move_time);
			return 0; // 继续对准流程，不退出state1
		}
		else
		{
			// 保持搜寻帧数耗尽，彻底丢失，返回0让上层state判断超时复位
			return 0;
		}
	}
}

/**
  * @brief 主函数入口
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
  HAL_Init();
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  SystemClock_Config();
  /* USER CODE BEGIN SysInit */
  __HAL_RCC_I2C1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  /* USER CODE END SysInit */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */
  led_init();
  robot_arm_init();
  buzzer_init();
#if (ULTRASOUND_ENABLE == 1)
  ultrasound_init();
#endif
  wonder_mv_init();
  // 开启串口1 IDLE空闲中断接收蓝牙
  HAL_UARTEx_ReceiveToIdle_IT(&huart1, uart_rx_buf, UART_RX_BUF_LEN);

  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		switch(running_state)
		{
			case 0:
				wonder_mv_color_recognition(&color);
				if(color.id == target_color_id)
				{
					wonder_mv_color_recognition(&color);
					if(color.id == target_color_id)
					{
						// 识别到色块，清空扫描与云台偏移，停止扫描
						current_grab_x = BASE_ARM_X;
						align_iterations = 0;
						lost_frames = 0;
						x_inc_total = -scan_offset;
						scan_offset = 0.0f;
						running_state = 1;					
						pwm_servo_duty_set(&pwm_servos[5], GRIPPER_OPEN_ANG, GRIPPER_MOVE_TIME);
						HAL_Delay(600);						
						break;
					}
				}
				else if(target_color_id != 0)
				{
					// 无目标，执行云台往复扫描
					scan_offset += scan_step;
					if(PWM_SERVO6_RESET_DUTY - scan_offset >= scan_max||PWM_SERVO6_RESET_DUTY - scan_offset <= scan_min)
					{
						robot_arm_knot_run(6, PWM_SERVO6_RESET_DUTY, move_time);
						HAL_Delay(move_time);
						scan_offset = 0;
						scan_step = -scan_step;
					}
					robot_arm_knot_run(6, PWM_SERVO6_RESET_DUTY - scan_offset, move_time);				
				}
				HAL_Delay(30);
			break;

			//state1：视觉自动对准循环，云台+Arm_Auto_Move联合校准
			case 1:
				if(align_iterations == 0)
				{
					HAL_Delay(1000);
				}
				//校准完成，跳转抓取流程
				if(vision_update_grab_pose())
				{
					running_state = 2;
					break;
				}
				//连续多帧丢失目标，整机复位
				if(lost_frames >= (30+TRACK_HOLD_MAX))
				{
					memset(&color,0,sizeof(RecognitionHanleTypeDef));
					running_state = 5;
					track_hold_frames = 0; // 重置保持计数器
					break;
				}
				//最大迭代次数兜底退出对准，防止卡死
				if(align_iterations < 255) align_iterations++;
				if(align_iterations >= 200)
				{
					running_state = 2;
				}
				HAL_Delay(50);
			break;

			//state2 下探抓取（X=对准坐标，高度20）
			case 2:
				Arm_Auto_Move(current_grab_x, 50.0f, move_time);
				HAL_Delay(300);
				pwm_servo_duty_set(&pwm_servos[5], GRIPPER_CLOSE_ANG, GRIPPER_MOVE_TIME);
				HAL_Delay(400);
				running_state = 3;
			break;

			//state3 抬升避开障碍物
			case 3:
				robot_arm_reset(1200);
				HAL_Delay(2000);
				running_state = 4;
			break;

			//state4：落回抓取高度，同一X、同一抓取高度松爪
			case 4:
				Arm_Auto_Move(current_grab_x, 50.0f, 1200);
				robot_arm_knot_run(6, (int)(PWM_SERVO6_RESET_DUTY + x_inc_total), 1200);
				pwm_servo_duty_set(&pwm_servos[4], PWM_SERVO2_RESET_DUTY + x_inc_total, 1200);
				HAL_Delay(1200);
				pwm_servo_duty_set(&pwm_servos[5], GRIPPER_OPEN_ANG, GRIPPER_MOVE_TIME);
				HAL_Delay(1000);
				running_state = 5;
			break;

			//state5 动作全部结束，回到观察基准姿态
			case 5:
				current_grab_x = BASE_ARM_X;
				x_inc_total = 0;
				robot_arm_reset(600);
				HAL_Delay(600);
				memset(&color,0,sizeof(RecognitionHanleTypeDef));
				running_state = 0;
			  target_color_id = 0;
			break;
		}
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV2;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_NVIC_Init(void)
{
  // 提升蓝牙串口1中断优先级，优先响应蓝牙指令
  HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_NVIC_SetPriority(USART3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
}

/* USER CODE BEGIN 4 */
// 串口IDLE空闲中断回调 一帧完整数据接收完成
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart->Instance == USART1)
	{
		rx_data_len = Size;
		uint8_t i;
		// 遍历整帧查找 # 指令头
		for(i = 0; i < rx_data_len; i++)
		{
			if(uart_rx_buf[i] == '#')
			{
				if(i + 1 >= rx_data_len)
					continue;
				uint8_t cmd_char = uart_rx_buf[i+1];
				switch(cmd_char)
				{
					case '0': target_color_id = 0; break;
					case '1': target_color_id = 1; break;
					case '2': target_color_id = 2; break;
					case '3': target_color_id = 3; break;
					default: break;
				}
				// 中断内直接非阻塞回复应答
				char ack_buf[32];
				sprintf(ack_buf, "Accepted \"%d\"\r\n", target_color_id);
				UART_SendStringIT(&huart1, ack_buf);
			}
		}
		// 重新开启下一次空闲中断接收
		HAL_UARTEx_ReceiveToIdle_IT(&huart1, uart_rx_buf, UART_RX_BUF_LEN);
	}
}

// 串口错误回调（溢出、帧错误自动恢复接收）
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		__HAL_UART_CLEAR_OREFLAG(huart);
		HAL_UARTEx_ReceiveToIdle_IT(&huart1, uart_rx_buf, UART_RX_BUF_LEN);
	}
}

// 发送完成回调（可选，用于多缓存队列扩展，当前空实现）
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	UNUSED(huart);
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */