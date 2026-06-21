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
#include "visual_track.h"
#include "mpu6050.h"    /* 暂时不用陀螺仪，注释掉 */
#include "gyro_control.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ==========================================================================
 * 状态机定义 — 重映射旧宏以适应新工作流
 * ==========================================================================
 *   IDLE(0) ──'S'──▶ SPIN_SEARCH(1) ──blob有效──▶ TRACK(2)
 *      ▲              ▲    ▲                         │
 *      │              │    └── blob超时 ──────────────┘
 *      │              │                         面积达标
 *      │              │                              ▼
 *      │              └── blob超时 ─── STOP_MONITOR(3)
 *      │                                      │
 *      ├── 'HALT' ────────────────────────────┘
 *      │         (面积<阈值 → 回到 TRACK)
 *      │
 *      ├── 'r' ──▶ REMOTE(6) ── WASD 手动驾驶 ──▶ 'HALT' → IDLE
 *      │              │
 *      └── 'HALT' ────┘
 *
 *   所有停车点统一使用 Motors_Stop()：同时归零 speed_set + PWM
 */
#define STATE_IDLE            0   /* 待机，等待指令 */
#define STATE_FIND_BALL       1   /* → SPIN_SEARCH：原地旋转搜索色块 */
#define STATE_APPROACH_BALL   2   /* → TRACK：视觉追踪接近 */
#define STATE_GRABE_BALL      3   /* → STOP_MONITOR：停车监视 */
// #define STATE_FIND_SAFE_ZONE    4   /* 暂不使用，注释保留 */
// #define STATE_APPROACH_SAFE_ZONE 5  /* 暂不使用，注释保留 */
#define STATE_REMOTE           6   /* 遥控模式：串口 WASD 手动驾驶 */

/* 状态别名（提高可读性） */
#define STATE_SPIN_SEARCH   STATE_FIND_BALL
#define STATE_TRACK         STATE_APPROACH_BALL
#define STATE_STOP_MONITOR  STATE_GRABE_BALL

/* 状态机可调参数 */
#define SPIN_WZ             70.0f   /* 原地旋转目标 yaw rate (°/s)，正值=左转，gyro PID 闭环 */
#define STOP_AREA_THRESHOLD 5000    /* 停车面积阈值 (像素²)，待实车标定 */

/* 色块面积辅助宏 */
#define BLOB_AREA (blog.data[2] * blog.data[3])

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
float remote_vx = 0.0f;    /* 遥控模式：前进速度 (rpm) */
float remote_wz = 0.0f;    /* 遥控模式：目标 yaw rate (°/s)，正值=逆时针，gyro PID 闭环 */
Line line;
BLOG blog;
float a,b,c,d;
Motor MotorA, MotorB, MotorC, MotorD;
extern VisualTrack g_vtrack;
extern MPU6050_Data mpu_data;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* (visual tracking 已迁移至 UserDrivers/VisualTrack/visual_track.c) */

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
  VisualTrack_Init();
  MPU6050_Init();  
  GyroYaw_Init();
  /* 清除 MX_TIM7_Init() 遗留的 UG 事件 UIF 标志，再启动 TIM7 中断 */
  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim7);
  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1,1100);
  // uint32_t last_control_time = HAL_GetTick();
  /* IDLE 状态初始速度（PID 调参用，方波将在 10s ON/OFF 间切换） */
  // MotorA.speed_set = 70;
  // MotorB.speed_set = -70;
  // MotorC.speed_set = -70;
  // MotorD.speed_set = -70;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ---- 0. 读取 IMU 数据（所有状态，最先执行） ---- */
    MPU6050_Read_All(&mpu_data);

    /* ---- 0b. 倾覆检测（非 IDLE 状态下，连续 3 采样确认） ---- */
    // if (state != STATE_IDLE)
    // {
    //     static uint8_t tilt_count = 0;
    //     if (fabsf(mpu_data.Roll) > 45.0f || fabsf(mpu_data.Pitch) > 45.0f)
    //     {
    //         tilt_count++;
    //         if (tilt_count >= 3)
    //         {
    //             /* 倾覆危险 → 紧急停车 */
    //             state = STATE_IDLE;
    //             MotorA.speed_set = 0;
    //             MotorB.speed_set = 0;
    //             MotorC.speed_set = 0;
    //             MotorD.speed_set = 0;
    //             tilt_count = 0;
    //             char alert[64];
    //             int len = snprintf(alert, sizeof(alert),
    //                 "# TILT ALERT: Roll=%.1f Pitch=%.1f -- Emergency STOP\r\n",
    //                 mpu_data.Roll, mpu_data.Pitch);
    //             if (len > 0 && len < (int)sizeof(alert))
    //                 HAL_UART_Transmit(&huart1, (uint8_t *)alert, len, 100);
    //         }
    //     }
    //     else
    //     {
    //         tilt_count = 0;
    //     }
    // }

    /* ---- 1. 处理 K230 摄像头协议数据（所有状态都需要） ---- */
    Pto_Loop();

    /* ---- 2. 状态机调度器 ---- */
    switch (state)
    {
    case STATE_IDLE:
        /* 待机：由下方 PID 调参方波管理电机速度，此处不做干预 */
        break;

    case STATE_SPIN_SEARCH:
        /* 原地旋转搜索色块（闭环 yaw rate） */
        {
            // float wz_corrected = GyroYaw_Update(SPIN_WZ);
            SpeedDistribution(SPIN_WZ, 0.0f);
        }
        break;

    case STATE_TRACK:
        /* 视觉追踪（外环 PID + 面积→vx + Y 轴修正 + 差速分配） */
        VisualTrack_Update();
        break;

    case STATE_STOP_MONITOR:
        /* 停车监视 + 微调修正（色块偏移 > 死区时小幅旋转对准） */
        VisualTrack_StopMonitor();
        break;

    case STATE_REMOTE:
        /* 遥控模式：WASD 开环（等陀螺仪就绪后改闭环） */
        {
            SpeedDistribution(remote_wz, remote_vx);
        }
        break;

    default:
        /* 未知状态，停车并回 IDLE */
        Motors_Stop();
        state = STATE_IDLE;
        break;
    }

    /* ---- 3. 状态转移判断 ---- */
    
        int blob_valid = (blog.data[2] > 0 && blog.data[3] > 0);
        int blob_area  = blob_valid ? (blog.data[2] * blog.data[3]) : 0;

        switch (state)
        {
        case STATE_SPIN_SEARCH:
            /* 检测到有效色块 → 开始追踪 */
            if (blob_valid)
            {
              state = STATE_TRACK;
              g_vtrack.timed_out = 1;
            }

            break;

        case STATE_TRACK:
            /* 色块丢失超时且缓降完成 → 重新搜索 */
            if (g_vtrack.timed_out)
            {
                g_vtrack.timed_out = 0;  /* 消费标志 */
                state = STATE_SPIN_SEARCH;
            }
            /* 色块面积达标 → 停车监视 */
            // else if (blob_area >= STOP_AREA_THRESHOLD)
            //     state = STATE_STOP_MONITOR;
            break;

        case STATE_STOP_MONITOR:
            /* 色块丢失超时 → 重新搜索 */
            if (!VisualTrack_BlobIsFresh())
                state = STATE_SPIN_SEARCH;
            /* 色块仍在但面积缩小（目标走远）→ 重新追踪 */
            else if (blob_valid && blob_area < STOP_AREA_THRESHOLD)
                state = STATE_TRACK;
            break;

        default:
            break;
        }
    

    /* ---- 4. PID 调参方波（仅在 IDLE 状态下生效） ---- */
    // if (state == STATE_IDLE)
    // {
    //     static float base_speed[4];
    //     static uint8_t base_saved = 0;

    //     /* 首次进入时记录初值 */
    //     if (!base_saved) {
    //         base_speed[0] = MotorA.speed_set;
    //         base_speed[1] = MotorB.speed_set;
    //         base_speed[2] = MotorC.speed_set;
    //         base_speed[3] = MotorD.speed_set;
    //         base_saved = 1;
    //     }

    //     /* 每 10s 切换：偶数十秒 → 初值，奇数十秒 → 置零 */
    //     if ((timestamp_ms / 10000) % 2) {
    //         MotorA.speed_set = 0;
    //         MotorB.speed_set = 0;
    //         MotorC.speed_set = 0;
    //         MotorD.speed_set = 0;
    //     } else {
    //         MotorA.speed_set = base_speed[0];
    //         MotorB.speed_set = base_speed[1];
    //         MotorC.speed_set = base_speed[2];
    //         MotorD.speed_set = base_speed[3];
    //     }
    // }

    /* ---- 5. Tuner: 串口命令 + CSV 上报（所有状态，保持调参通道） ---- */
    // Tuner_SendData();
    Tuner_ProcessCommand();

    HAL_Delay(IMU_SAMPLE_PERIOD_MS);  /* 主循环频率，由 mpu6050.h 统一定义 */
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
    __HAL_UART_CLEAR_OREFLAG(huart);  /* 预防 ORE：在重新使能前清除可能已置位的过载标志 */
    HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
  }
  else if (huart->Instance == USART2)
  {
    Pto_Data_Receive(rx_byte);
    __HAL_UART_CLEAR_OREFLAG(huart);  /* 预防 ORE：在重新使能前清除可能已置位的过载标志 */
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  }
}

/**
  * @brief  UART 错误回调：恢复 ORE 导致的接收中断失活
  * @note   HAL 在检测到 Overrun Error 时会调用 UART_EndRxTransfer()
  *         永久禁用 RXNE 中断，弱定义 ErrorCallback 不做任何事。
  *         此实现检测 ORE 后清除标志并重新启动中断接收。
  * @param  huart: UART handle
  * @retval None
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->ErrorCode & HAL_UART_ERROR_ORE)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    if (huart->Instance == USART1)
    {
      HAL_UART_Receive_IT(&huart1, Tuner_GetRxBytePtr(), 1);
    }
    else if (huart->Instance == USART2)
    {
      HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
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
