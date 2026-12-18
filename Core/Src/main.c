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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
/* ============================================================================
 * ПАРАМЕТРЫ ФАЗОВОГО РЕГУЛЯТОРА
 * ============================================================================
 * Каждый таймер (TIM3 — одна полуволна, TIM4 — другая) запускается триггером
 * от детектора перехода сети через ноль (slave mode TRIGGER по TI2FP2).
 * От момента триггера таймер считает микросекунды:
 *   - когда CNT досчитает до CCR  — подаётся импульс на затвор тиристора;
 *   - когда CNT досчитает до ARR  — импульс заканчивается, таймер останавливается
 *                                   (режим ONE-PULSE) и даёт прерывание UPDATE.
 * Чем БОЛЬШЕ угол (задержка) — тем меньше открытая часть полуволны и тем
 * МЕНЬШЕ мощность. ANGLE_MAX_US — почти нулевая мощность, ANGLE_MIN_US — почти
 * полная.
 * ============================================================================ */

#define ANGLE_MIN_US   500               // минимальный угол (макс. мощность), мкс
#define ANGLE_MAX_US   9700              // максимальный угол (мин. мощность), мкс.
#define PULSE_WIDTH_US 100               // ширина импульса на затвор, мкс
#define K_ANGLE        250               // поправочный коэффициент уставки

/* Время плавного разгона, с. Рампа нужна только для первого пуска — плавного
 * заряда конденсаторов. */
volatile uint16_t t_rise_s = 10;

/* Рабочая уставка после разгона: 1000 - K_ANGLE = 750 мкс */
volatile uint16_t ramp_target_us = 1000 - K_ANGLE;

/* Шаг рампы за полупериод, мкс. Вычисляется один раз в main() от угла
 * и времени разгона — вручную не задавать! */
volatile uint16_t ramp_step_us;

/* Текущий угол. Старт с максимума (9700): тиристор открывается на хвосте
 * полуволны, ток заряда конденсаторов минимальный. volatile: пишется в
 * прерывании, читается в прерывании; на Cortex-M запись uint16_t атомарна. */
volatile uint16_t angle_us = ANGLE_MAX_US;

/* Флаг активной рампы. 1 = угол ползёт к цели, 0 = разгон окончен, угол стоит
 * на уставке. Повторный пуск: angle_us = ANGLE_MAX_US и ramp_active = 1. */
volatile uint8_t ramp_active = 1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ============================================================================
 * HAL_TIM_PeriodElapsedCallback — обработчик прерывания UPDATE обоих таймеров
 * ============================================================================
 * Сюда попадаем, когда каждый таймер закончил свой импульс (CNT == ARR,
 * режим ONE-PULSE остановил счёт). TIM3 — одна полуволна, TIM4 — вторая,
 * со сдвигом на полпериода (10 мс).
 *
 * ВАЖНО: шаг рампы делаем только в ветке TIM3, иначе:
 *   1) рампа ускорится вдвое (шагов станет 100 в секунду вместо 50);
 *   2) оба импульса одного периода получат разные углы — мощность начнёт
 *      «мигать» асимметрией полуволн.
 * Оба таймера читают одну и ту же angle_us, рассинхрона нет:
 * TIM3 обновил угол -> TIM4 применил то же значение -> следующая полуволна.
 * ============================================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)// Прерывания по таймеру
{
    if (htim->Instance == TIM3)          // раз на полупериод — здесь живёт рампа
    {
        if (ramp_active)
        {
            if (angle_us > ramp_target_us)      // угол больше уставки
            {
                /* Проверка ДО вычитания: сравниваем остаток пути с шагом.
                 * Остаток больше шага — едем дальше; иначе (дошли или на этом
                 * шаге перелетим) — присваиваем уставку ровно и останавливаем
                 * рампу. Ветка else покрывает все три исхода: недолёт, точное
                 * попадание и перелёт — итог всегда один: угол = уставка. */
                if (angle_us - ramp_target_us > ramp_step_us)
                    angle_us -= ramp_step_us;
                else
                {
                    angle_us = ramp_target_us;
                    ramp_active = 0;    // разгон окончен, дальше угол постоянный
                }
            }
            else if (angle_us < ramp_target_us) // угол меньше уставки
            {
                if (ramp_target_us - angle_us > ramp_step_us)
                    angle_us += ramp_step_us;
                else
                {
                    angle_us = ramp_target_us;
                    ramp_active = 0;
                }
            }
            /* angle_us == ramp_target_us — ничего не делаем, флаг сбросится
             * на ближайшей итерации сравнения */
        }

        /* Записываем НОВЫЙ угол в регистры: шаг выше выполнен ДО этой записи,
         * поэтому новый угол применится со следующей полуволны, а не посреди
         * текущей. ARR = угол + ширина импульса: импульс всегда заканчивается
         * через PULSE_WIDTH_US после фронта, при любом угле. */
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, angle_us);        // CCR
        __HAL_TIM_SET_AUTORELOAD(&htim3, angle_us + PULSE_WIDTH_US);   // ARR
    }

    if (htim->Instance == TIM4)          // второй полупериод — только применяем
    {
        /* Шаг здесь НЕ делаем (см. комментарий выше): применяем текущий угол,
         * тот же, что выставила ветка TIM3. */
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, angle_us);        // CCR
        __HAL_TIM_SET_AUTORELOAD(&htim4, angle_us + PULSE_WIDTH_US);   // ARR
    }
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
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  /* ----------------------------------------------------------------------------
   * Расчёт шага рампы: за T_rise секунд проходит (T_rise * 50) полупериодов,
   * за это время угол должен проехать (ANGLE_MAX_US - ramp_target_us).
   * Слагаемое (t_rise_s * 50) / 2 — округление до ближайшего целого вместо
   * усечения: при пути 8950 мкс и 500 шагах усечение дало бы 17 (разгон
   * 10,5 с), округление даёт 18 (разгон 9,9 с) — точнее держит T_RISE.
   * Считается на uint32_t, чтобы промежуточная сумма не переполнила 16 бит.
   * -------------------------------------------------------------------------- */
  ramp_step_us = ((uint32_t)(ANGLE_MAX_US - ramp_target_us)
                  + (uint32_t)t_rise_s * 50 / 2) / ((uint32_t)t_rise_s * 50);

  /* ----------------------------------------------------------------------------
   * Стартовые значения регистров ОБОИХ таймеров: CCR = текущий угол,
   * ARR = угол + ширина импульса. Значения всегда согласованы: CCR задаёт
   * фронт импульса, ARR — его конец. Старт от angle_us (= ANGLE_MAX_US) —
   * минимальная мощность при включении.
   * -------------------------------------------------------------------------- */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, angle_us);              // CCR TIM4
  __HAL_TIM_SET_AUTORELOAD(&htim4, angle_us + PULSE_WIDTH_US);         // ARR TIM4
  /* Явное включение прерывания UPDATE. HAL_TIM_OnePulse_Start_IT включает его
   * сам, так что строка необязательна — оставлена для наглядности. */
  __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
  /* Запуск TIM4 в режиме ONE-PULSE. Таймер остановлен и ждёт триггера TI2FP2
   * (фронт от детектора нуля сети). После триггера: считает до CCR — фронт
   * затвора, до ARR — конец импульса и прерывание UPDATE. */
  HAL_TIM_OnePulse_Start_IT(&htim4, TIM_CHANNEL_1);

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, angle_us);              // CCR TIM3
  __HAL_TIM_SET_AUTORELOAD(&htim3, angle_us + PULSE_WIDTH_US);         // ARR TIM3
  __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
  HAL_TIM_OnePulse_Start_IT(&htim3, TIM_CHANNEL_1);

  /* Дальше всё делает сеть: каждый переход через ноль триггерит свой таймер,
   * каждый закончившийся импульс дёргает колбэк, а колбэк ведёт рампу.
   * Рампа стартует сама (ramp_active = 1 при инициализации). */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Здесь пусто: вся работа таймеров — в прерываниях. Сюда позже ляжет
     * опрос АЦП (ADC1 уже инициализирован) с записью в ramp_target_us. */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 7;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 9999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OnePulse_Init(&htim3, TIM_OPMODE_SINGLE) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_TRIGGER;
  sSlaveConfig.InputTrigger = TIM_TS_TI2FP2;
  sSlaveConfig.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  sSlaveConfig.TriggerFilter = 6;
  if (HAL_TIM_SlaveConfigSynchro(&htim3, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 7;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 9999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OnePulse_Init(&htim4, TIM_OPMODE_SINGLE) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_TRIGGER;
  sSlaveConfig.InputTrigger = TIM_TS_TI2FP2;
  sSlaveConfig.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  sSlaveConfig.TriggerFilter = 6;
  if (HAL_TIM_SlaveConfigSynchro(&htim4, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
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
