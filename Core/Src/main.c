/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "yb_protocol.h"
#include "pid.h"
#include "motor.h"
#include "llm-pid-tuner.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 状态机变量
#define STATE_FIND_BALL 1
#define STATE_APPROACH_BALL 2
#define STATE_GRABE_BALL 3
#define STATE_FIND_SAFE_ZONE 4
#define STATE_APPROACH_SAFE_ZONE 5

#define CONTROL_INTERVAL_MS 10
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t rx_byte;
uint8_t state_rx;
uint16_t state = 0;
uint8_t remote_flag = 0;
int vx, wz;
float a, b, c, d;
Line line;
BLOG blog;
Motor MotorA, MotorB, MotorC, MotorD;

const float cy = 240;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void SpeedCal(void)
{
  MotorA.speed = wz;
  MotorB.speed = (-wz);
  MotorC.speed = wz;
  MotorD.speed = (-wz);
}

void SimpleVisualTrack(void)
{
  PID blog_pid;
  blog_pid.max_out = 50;
  blog_pid.max_iout = 25;
  float error;
  error = cy - (float)blog.data[3];
  error = (cy - error) / cy;
  PID_Calc(&blog_pid, error, 0);
  wz = blog_pid.out;
  SpeedCal();
}
void remote(void)
{
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM14_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_SPI3_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  /* 先完成所有外设和软件模块的初始化，再启动中断 */
  HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  Init_All_Motors();
  Tuner_Init();
  /* 清除 MX_TIM7_Init() 遗留的 UG 事件 UIF 标志，再启动 TIM7 中断 */
  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim7);

  // uint32_t last_control_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    // uint32_t now = HAL_GetTick();
    // if (now - last_control_time >= CONTROL_INTERVAL_MS)
    // {
    //   last_control_time = now;

      
    // }

    
    Pto_Loop();
    // state = (uint16_t)state_rx;
    // state_rx = 0;
    // switch (state)
    // {
    // case STATE_FIND_BALL:
    //   /* code */
    //   break;
    // case STATE_APPROACH_BALL:
    //   /* code */
    //   break;
    // case STATE_GRABE_BALL:
    //   /* code */
    //   break;
    // case 'r':
    //   remote_flag = 1;
    //   break;
    // default:
    //   break;
    // }
    // if (remote_flag)
    // {
    //   switch (state)
    //   {
    //   case 'w':
    //     vx += BASESPEED;
    //     break;
    //   case 's':
    //     vx -= BASESPEED;
    //     break;
    //   case 'a':
    //     wz += SPINSPEED;
    //     break;
    //   case 'd':
    //     wz -= SPINSPEED;
    //     break;
    //   default:
    //     break;
    //   }
    // }
    MotorA.speed_set = setpointA;
    MotorB.speed_set = setpointB;
    MotorC.speed_set = setpointC;
    MotorD.speed_set = setpointD;
    HAL_Delay(100);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    /* HAL 已将收到的字节写入 hal_rx_byte，直接推入 FIFO 即可 */
    Tuner_OnRxByte(*Tuner_GetRxBytePtr());
    HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
  }
  if (huart->Instance == USART2)
  {
    Pto_Data_Receive(rx_byte);                 // ????
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1); // ???
  }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM5 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  if (htim->Instance == TIM7)
  {
    timestamp_ms += 10;  // TIM7 周期 10ms

    // 1. 更新编码器并解算速度
    Motor_Encoder_Update(&MotorA);
    Motor_Speed_Get(&MotorA);
    Motor_Encoder_Update(&MotorB);
    Motor_Speed_Get(&MotorB);
    Motor_Encoder_Update(&MotorC);
    Motor_Speed_Get(&MotorC);
    Motor_Encoder_Update(&MotorD);
    Motor_Speed_Get(&MotorD);

    // 2. PID 计算
    Motor_Calc(&MotorA);
    Motor_Calc(&MotorB);
    Motor_Calc(&MotorC);
    Motor_Calc(&MotorD);

    // 3. 驱动电机
    Motor_Driver(&MotorA, MotorA.pid.out);
    Motor_Driver(&MotorB, MotorB.pid.out);
    Motor_Driver(&MotorC, MotorC.pid.out);
    Motor_Driver(&MotorD, MotorD.pid.out);

    // 4. 上报 CSV 数据给 llm-pid-tuner
    Tuner_SendData();

    // 5. 处理来自 tuner 的串口命令
    Tuner_ProcessCommand();
  }
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM5)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
