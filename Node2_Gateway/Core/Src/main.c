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
#define CAN_SELFTEST 0
#define PIN_FINDER 0   /* 1: read GPIO ports A..E into pf_* to find which pin a button/wire is on. Set 0 when done */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

/* USER CODE BEGIN PV */
volatile uint8_t pb8_dom = 9, pb8_rec = 9;   /* PB9 wiring test result, remove when test is done */
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint8_t TxData[8], RxData[8];
uint32_t TxMailbox;
volatile uint32_t tx_ok = 0, tx_err = 0, rx_cnt = 0;
volatile uint16_t throttle_raw = 0;   /* received from Node 1, 0..4095 */
CAN_TxHeaderTypeDef TxHeaderIdle;      /* ID 0x200: idle command to Node 1 */
uint8_t TxDataIdle[1];
uint32_t TxMailboxIdle;
volatile uint8_t  idle_mode = 0;         /* 0 = normal, 1 = idle (toggled by button PC0) */
volatile uint32_t idle_tx_cnt = 0;
volatile uint32_t press_cnt = 0;        /* debounced button presses accepted */
volatile uint32_t busoff_cnt = 0;       /* number of bus-off events seen */
volatile uint16_t pf_A = 0, pf_B = 0, pf_C = 0, pf_D = 0, pf_E = 0;   /* pin finder: raw port input values */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
#if 0   /* PB9/PB8 wiring test. Set to 0 when finished */
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_9; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_8; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &g);
    while (1)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);   /* PB9 low: dominant */
        HAL_Delay(3000);
        pb8_dom = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);     /* PB9 high: recessive */
        HAL_Delay(3000);
        pb8_rec = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    }
}
#endif
CAN_FilterTypeDef f = {0};
f.FilterBank = 0;
f.FilterMode = CAN_FILTERMODE_IDMASK;
f.FilterScale = CAN_FILTERSCALE_32BIT;
f.FilterIdHigh = 0; f.FilterIdLow = 0;
f.FilterMaskIdHigh = 0; f.FilterMaskIdLow = 0;
f.FilterFIFOAssignment = CAN_RX_FIFO0;
f.FilterActivation = ENABLE;
f.SlaveStartFilterBank = 14;
HAL_CAN_ConfigFilter(&hcan1, &f);

TxHeader.StdId = 0x100;
TxHeader.IDE = CAN_ID_STD;
TxHeader.RTR = CAN_RTR_DATA;
TxHeader.DLC = 2;
TxHeader.TransmitGlobalTime = DISABLE;

CLEAR_BIT(hcan1.Instance->MCR, CAN_MCR_DBF);   /* keep CAN running while the debugger halts the core */
if (HAL_CAN_Start(&hcan1) != HAL_OK ||
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);   /* D3 sáng: lỗi khởi động */
    while (1) {}
}
TxHeaderIdle.StdId = 0x200;
TxHeaderIdle.IDE = CAN_ID_STD;
TxHeaderIdle.RTR = CAN_RTR_DATA;
TxHeaderIdle.DLC = 1;
TxHeaderIdle.TransmitGlobalTime = DISABLE;
#if PIN_FINDER
{
    GPIO_InitTypeDef gf = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    gf.Mode = GPIO_MODE_INPUT; gf.Pull = GPIO_PULLUP; gf.Pin = GPIO_PIN_All;
    HAL_GPIO_Init(GPIOC, &gf); HAL_GPIO_Init(GPIOD, &gf); HAL_GPIO_Init(GPIOE, &gf);
}
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    #if CAN_SELFTEST
static uint32_t t0 = 0;
if (HAL_GetTick() - t0 >= 500)
{
    t0 = HAL_GetTick();
    TxData[0] = 0xAA; TxData[1] = 0xBB;
    if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox) == HAL_OK) tx_ok++;
    else { tx_err++; HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET); }
}
#endif

    {
        /* ---- Idle button (PC0, active low), debounced on BOTH edges. Each press toggles normal <-> idle ---- */
        static uint8_t  btn_raw_last = 1U;   /* last raw reading */
        static uint8_t  btn_stable   = 1U;   /* debounced state: 1 = released, 0 = pressed */
        static uint32_t btn_chg_t    = 0U;   /* time of last raw change */
        static uint32_t idle_t       = 0U;
        static uint8_t  boff_prev    = 0U;
        uint32_t t_now = HAL_GetTick();
        uint8_t  raw = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;

        if (raw != btn_raw_last) { btn_raw_last = raw; btn_chg_t = t_now; }
        if ((btn_stable != btn_raw_last) && ((t_now - btn_chg_t) >= 25U))   /* stable for 25 ms */
        {
            btn_stable = btn_raw_last;
            if (btn_stable == 0U)           /* confirmed press */
            {
                press_cnt++;
                idle_mode ^= 1U;
                idle_t = t_now - 200U;      /* send immediately */
            }
        }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, (btn_stable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);   /* D3 on while (debounced) pressed */

        {   /* bus-off event counter (AutoBusOff recovers by itself; this only counts) */
            uint8_t boff = ((hcan1.Instance->ESR & CAN_ESR_BOFF) != 0U) ? 1U : 0U;
            if ((boff != 0U) && (boff_prev == 0U)) busoff_cnt++;
            boff_prev = boff;
        }

        if ((t_now - idle_t) >= 200U)   /* repeat every 200 ms so Node 1 keeps the state */
        {
            idle_t = t_now;
            TxDataIdle[0] = idle_mode;
            if (HAL_CAN_AddTxMessage(&hcan1, &TxHeaderIdle, TxDataIdle, &TxMailboxIdle) == HAL_OK) idle_tx_cnt++;
        }
    }
#if PIN_FINDER
    pf_A = (uint16_t)GPIOA->IDR; pf_B = (uint16_t)GPIOB->IDR; pf_C = (uint16_t)GPIOC->IDR;
    pf_D = (uint16_t)GPIOD->IDR; pf_E = (uint16_t)GPIOE->IDR;
#endif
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_SET);

  /*Configure GPIO pin : PC0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA6 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK &&
        RxHeader.StdId == 0x100U && RxHeader.IDE == CAN_ID_STD && RxHeader.DLC == 2U)
    {
        throttle_raw = (uint16_t)((((uint16_t)RxData[0] << 8) | RxData[1]) & 0x0FFFU);
        rx_cnt++;
        if ((rx_cnt % 20U) == 0U) HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);   /* D2: heartbeat ~1 Hz */
    }
}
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
