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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  float current_A[8];
  float bus_voltage;
  float power_W[8];
} system_measurements_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define REAL_VDDA 3.31f
#define VOLTAGE_DIVIDER_K (24.2f / 21.43f)

#define ALPHA 0.01f // 滤波系数

#define DEBUG_PRINT 0 // 设为 1 以启用调试打印

#define CH_NUM 9
#define WINDOW_SIZE 16 // 窗口大小，20kHz下10点代表0.5ms延迟，可根据噪声情况调大至20

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t adc_buffer[CH_NUM];
float adc_buffer_out[CH_NUM]; // 用于存储滤波后的结果
char usb_tx_buffer[1024];

float current_A[8];
float bus_voltage;

system_measurements_t meas;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void CalcPowerMeasurements()
{ // --- 处理 8 路电流 ---
  for (int i = 0; i < 8; i++)
  {
    // 1. 先换算成相对于 VDDA 的比例 (0.0~1.0)
    float ratio = adc_buffer_out[i] / 4096.0f;
    // 2. 换算成电压：v_pin = ratio * REAL_VDDA
    // 3. 代入电流公式：I = (v_pin - (REAL_VDDA / 2)) / (20 * 0.01)
    // 简化后：I = (ratio - 0.5f) * REAL_VDDA * 5.0f;
    current_A[i] = (ratio - 0.5f) * REAL_VDDA * 5.0f;
  }

  // --- 处理母线电压 (Rank 9) ---
  // 公式：V_bus = V_pin * 11 / 1.05
  float v_pin_v = (adc_buffer_out[8] / 4096.0f) * REAL_VDDA;
  bus_voltage = (v_pin_v * 11.0f) / 1.05f * VOLTAGE_DIVIDER_K;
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
  MX_DMA_Init();
  MX_ADC_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(500);
  // 1. 先停止（防止之前的配置干扰）
  HAL_ADC_Stop_DMA(&hadc);
  HAL_TIM_Base_Stop(&htim3);

  // 2. 清除可能的标志位并启动校准
  HAL_ADCEx_Calibration_Start(&hadc);

  // 3. 开启 DMA 搬运（必须先于定时器）
  // 长度一定要写 9，对应数组和 Rank 数
  HAL_ADC_Start_DMA(&hadc, (uint32_t *)adc_buffer, 9);

  // 4. 最后启动定时器发出 TRGO
  HAL_TIM_Base_Start(&htim3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_GPIO_TogglePin(MCU_State_GPIO_Port, MCU_State_Pin);
    // CDC_Transmit_FS("hallo\r\n", 7);
    CalcPowerMeasurements();
    memcpy(meas.current_A, current_A, sizeof(meas.current_A));
    meas.bus_voltage = bus_voltage;
    for (uint8_t i = 0; i < 8; i++)
    {
      meas.power_W[i] = meas.current_A[i] * meas.bus_voltage;
    }
#if DEBUG_PRINT
    snprintf(usb_tx_buffer, sizeof(usb_tx_buffer), "Current: %d %d %d %d %d %d %d %d\r\n", (int)(meas.power_W[0] * 100), (int)(meas.power_W[1] * 100), (int)(meas.power_W[2] * 100), (int)(meas.power_W[3] * 100), (int)(meas.power_W[4] * 100), (int)(meas.power_W[5] * 100), (int)(meas.power_W[6] * 100), (int)(meas.power_W[7] * 100));
    CDC_Transmit_FS((uint8_t *)usb_tx_buffer, strlen(usb_tx_buffer));
#else
    // --- 组包: 包头(2B) + 长度(1B) + 数据(NB) + 校验(1B) ---
    uint16_t offset = 0;
    usb_tx_buffer[offset++] = 0xAA;                   // 包头1
    usb_tx_buffer[offset++] = 0x55;                   // 包头2
    usb_tx_buffer[offset++] = (uint8_t)sizeof(meas);  // 数据长度
    memcpy(&usb_tx_buffer[offset], &meas, sizeof(meas));
    offset += sizeof(meas);

    // XOR 校验: 对长度字节 + 全部数据做异或
    uint8_t checksum = (uint8_t)sizeof(meas);
    uint8_t *p = (uint8_t *)&meas;
    for (uint16_t i = 0; i < sizeof(meas); i++)
    {
      checksum ^= p[i];
    }
    usb_tx_buffer[offset++] = checksum;

    CDC_Transmit_FS((uint8_t *)usb_tx_buffer, offset);

#endif
    HAL_Delay(1); // 延时 1 毫秒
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI14
                              |RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
// {
//   if (hadc->Instance == ADC1) // 确保是 ADC1 触发的
//   {
//     for (uint8_t i = 0; i < 9; i++)
//     {
//       // 滤波：new_value = alpha * new_measurement + (1 - alpha) * old_value
//       adc_buffer_out[i] = ALPHA * (float)adc_buffer[i] + (1 - ALPHA) * adc_buffer_out[i];
//     }

//     HAL_ADC_Start_DMA(hadc, (uint32_t *)adc_buffer, 9); // 重新启动 ADC DMA 以继续采集数据
//   }
// }

uint16_t adc_window[WINDOW_SIZE][CH_NUM];
int32_t channel_sums[CH_NUM] = {0};                            // 用于存储每个通道的累加和
const float INV_WINDOW_SIZE = 1.0f / (float)(WINDOW_SIZE); // 预计算的乘法因子，避免每次计算时都进行除法运算
uint8_t window_ptr = 0;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        // 1. 处理当前刚采集完的一组数据（可选：这里也可以直接处理整个窗口）
        // 为了极致平滑，我们计算整个窗口的平均值
        for (uint8_t i = 0; i < CH_NUM; i++)
        {
            uint32_t  sum = 0;
            for (uint8_t j = 0; j < WINDOW_SIZE; j++)
            {
                sum += adc_window[j][i];
            }
            uint32_t avg = sum / WINDOW_SIZE;

            // 2. 在平均值基础上做一阶低通
            adc_buffer_out[i] = ALPHA * avg + (1.0f - ALPHA) * adc_buffer_out[i];
        }

        // 3. 维护索引：指向下一次存放数据的位置
        window_ptr++;
        if (window_ptr >= WINDOW_SIZE)
        {
            window_ptr = 0;
        }

        // 4. 指定下一次 DMA 存放的起始地址，实现“手动循环”
        // 将 DMA 目标地址偏移到数组的下一行
        HAL_ADC_Start_DMA(hadc, (uint32_t *)(&adc_window[window_ptr][0]), CH_NUM);
    }
}

// void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
// {
//   if (hadc->Instance == ADC1)
//   {
//     // 计算即将被覆盖的索引
//     // 注意：假设此时 window_ptr 指向的是上一轮刚填好的“新数据”
//     uint8_t old_ptr = (window_ptr + 1) % WINDOW_SIZE;

//     for (uint8_t i = 0; i < CH_NUM; i++)
//     {
//       // 1. 增量更新累加器：加上刚才 DMA 搬完的最新的
//       // 注意：这里需要确保 window_ptr 是刚搬完的那一行
//       channel_sums[i] = channel_sums[i]  + (float)adc_window[window_ptr][i];

//       // 2. 均值计算（使用乘法代替除法，速度更快）
//       float avg = channel_sums[i] * INV_WINDOW_SIZE;

//       // 3. 一阶低通滤波
//       adc_buffer_out[i] = ALPHA * avg + (1.0f - ALPHA) * adc_buffer_out[i];

//       // 4. 减去即将被覆盖的旧数据，为下一轮做准备
//       channel_sums[i] = channel_sums[i] - (float)adc_window[old_ptr][i];
//     }

//     // 4. 指针指向下一行，准备给 DMA 覆盖
//     window_ptr = old_ptr;

//     // 5. 立即启动 DMA，尽量减少软件引起的采样延迟
//     HAL_ADC_Start_DMA(hadc, (uint32_t *)adc_window[window_ptr], CH_NUM);
//   }
// }
/* USER CODE END 4 */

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
