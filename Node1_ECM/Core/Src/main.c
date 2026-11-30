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
/* Speed model parameters (runs every 50 ms) */
#define SPEED_MAX        2000u   /* 200.0 km/h in 0.1 km/h units */
#define SPEED_ACCEL_STEP   10u   /* +10 per 50 ms = 20 km/h/s acceleration */
#define SPEED_DECEL_STEP   15u   /* -15 per 50 ms = 30 km/h/s deceleration (braking) */

/* DFC-style CAN communication timeout (inspired by DDRC "in a row" debounce).
   If no valid CAN frame arrives within COMM_TIMEOUT_MS, raise comm_lost fault. */
#define COMM_TIMEOUT_MS  3000u   /* 3 s — "in a row" debounce time for defect */

/* Stepper motor (28BYJ-48 + ULN2003) — speedometer gauge */
#define STEPPER_IN1_PORT  GPIOB
#define STEPPER_IN1_PIN   GPIO_PIN_12
#define STEPPER_IN2_PORT  GPIOB
#define STEPPER_IN2_PIN   GPIO_PIN_13
#define STEPPER_IN3_PORT  GPIOB
#define STEPPER_IN3_PIN   GPIO_PIN_14
#define STEPPER_IN4_PORT  GPIOB
#define STEPPER_IN4_PIN   GPIO_PIN_15
#define STEPPER_HALF_STEPS_REV  4096u   /* 28BYJ-48 half-step: 4096 steps/rev */
#define STEPPER_GAUGE_STEPS     3072u   /* 270 degrees = 3072 half-steps */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
volatile uint8_t pb8_dom = 9, pb8_rec = 9;   /* PB9 wiring test result, remove when test is done */
CAN_TxHeaderTypeDef TxHeader;
uint8_t TxData[8];
uint32_t TxMailbox;
CAN_FilterTypeDef canFilter;

CAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
volatile uint32_t tx_ok = 0, tx_err = 0, rx_cnt = 0;
volatile uint16_t throttle_raw = 0;   /* ADC 0..4095 (PA1) */
volatile uint16_t throttle_tx = 0;    /* value actually sent in 0x100 (0 while idle) */
volatile uint8_t  idle_cmd = 0;       /* from Node 2, ID 0x200: 0 = normal, 1 = idle */
volatile uint32_t last_idle_ms = 0;   /* tick of last 0x200 frame */
volatile uint32_t idle_rx_cnt = 0;
volatile uint32_t busoff_cnt = 0;      /* number of bus-off events seen */
volatile uint8_t  busoff_recovering = 0; /* 1 while ABOM recovery in progress */

/* DFC communication timeout — "in a row" time debounce */
volatile uint32_t last_can_rx_tick = 0;  /* tick of last valid CAN RX frame */
volatile uint8_t  comm_lost        = 0;  /* 1 = no CAN RX for COMM_TIMEOUT_MS */

/* Speed model */
volatile uint16_t vehicle_speed = 0;   /* 0..2000 = 0.0..200.0 km/h (0.1 km/h units) */

/* CAN 0x110: speed broadcast to Node 2 */
CAN_TxHeaderTypeDef TxHeaderSpeed;
uint8_t  TxDataSpeed[2];
uint32_t TxMailboxSpeed;
volatile uint32_t speed_tx_cnt = 0;

/* CAN 0x300 RX: lamp status from Node 2 (gateway) */
volatile uint8_t  lamp_cmd_rx   = 0;   /* byte 0: lamp command bits */
volatile uint8_t  lamp_fb_rx    = 0;   /* byte 1: lamp feedback from FLM */
volatile uint8_t  lamp_flags_rx = 0;   /* byte 2: bit0=fb_valid, bit1=LIN error */
volatile uint32_t lamp_rx_cnt   = 0;   /* number of 0x300 frames received */

/* Stepper gauge */
volatile int32_t  stepper_pos    = 0;   /* current position (half-steps from 0) */
volatile int32_t  stepper_target = 0;   /* target position mapped from vehicle_speed */
volatile uint8_t  stepper_idx    = 0;   /* current phase index 0..7 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Half-step sequence for 28BYJ-48 (IN1 IN2 IN3 IN4) */
static const uint8_t stepper_seq[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1},
};

static void stepper_set_phase(uint8_t idx)
{
    const uint8_t *s = stepper_seq[idx & 7u];
    HAL_GPIO_WritePin(STEPPER_IN1_PORT, STEPPER_IN1_PIN, s[0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEPPER_IN2_PORT, STEPPER_IN2_PIN, s[1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEPPER_IN3_PORT, STEPPER_IN3_PIN, s[2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEPPER_IN4_PORT, STEPPER_IN4_PIN, s[3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** Step one half-step toward target. Call at ~500 Hz (every 2 ms). */
static void stepper_update(void)
{
    if (stepper_pos < stepper_target)
    {
        stepper_idx = (stepper_idx + 1u) & 7u;   /* forward */
        stepper_set_phase(stepper_idx);
        stepper_pos++;
    }
    else if (stepper_pos > stepper_target)
    {
        stepper_idx = (stepper_idx - 1u) & 7u;   /* reverse */
        stepper_set_phase(stepper_idx);
        stepper_pos--;
    }
    else
    {
        /* At target: de-energize coils to save power & reduce heat */
        HAL_GPIO_WritePin(STEPPER_IN1_PORT, STEPPER_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(STEPPER_IN2_PORT, STEPPER_IN2_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(STEPPER_IN3_PORT, STEPPER_IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(STEPPER_IN4_PORT, STEPPER_IN4_PIN, GPIO_PIN_RESET);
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
  MX_CAN_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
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
/* ── CAN RX filter: accept ALL standard IDs (mask = 0 → don't-care) ── */
canFilter.FilterBank = 0;
canFilter.FilterMode = CAN_FILTERMODE_IDMASK;    /* ID + mask mode */
canFilter.FilterScale = CAN_FILTERSCALE_32BIT;    /* single 32-bit filter */
canFilter.FilterIdHigh = 0x0000;                  /* match any ID */
canFilter.FilterIdLow = 0x0000;
canFilter.FilterMaskIdHigh = 0x0000;              /* mask = 0: all bits don't-care */
canFilter.FilterMaskIdLow = 0x0000;
canFilter.FilterFIFOAssignment = CAN_RX_FIFO0;   /* route accepted frames to FIFO 0 */
canFilter.FilterActivation = ENABLE;
HAL_CAN_ConfigFilter(&hcan, &canFilter);

/* Initial LED state: all off (active-low D0/D1 → SET = off; PC8 → RESET = off) */
HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);   /* D0 off (error indicator) */
HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);   /* D1 off (idle indicator) */
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET); /* External LED off (heartbeat / bus-off) */

CLEAR_BIT(hcan.Instance->MCR, CAN_MCR_DBF);   /* keep CAN running while the debugger halts the core */
/* Start CAN peripheral and enable RX + error interrupts */
if (HAL_CAN_Start(&hcan) != HAL_OK) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET); /* D0 on: CAN start failed */
    while (1) {}
}
if (HAL_CAN_ActivateNotification(&hcan,
        CAN_IT_RX_FIFO0_MSG_PENDING |   /* new frame in FIFO 0 */
        CAN_IT_BUSOFF |                 /* bus-off event */
        CAN_IT_ERROR_WARNING |           /* TEC/REC reached warning level */
        CAN_IT_ERROR_PASSIVE |           /* entered error-passive state */
        CAN_IT_LAST_ERROR_CODE) != HAL_OK) {   /* bit/stuff/form/CRC error */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);   /* D0 on: notification setup failed */
    while (1) {}
}

/* ── CAN TX header: ID 0x100 — throttle position (Node 1 → Node 2, every 50 ms) ── */
TxHeader.StdId = 0x100;
TxHeader.IDE = CAN_ID_STD;
TxHeader.RTR = CAN_RTR_DATA;
TxHeader.DLC = 2;                /* 2 bytes: throttle_tx big-endian (0..4095) */
TxHeader.TransmitGlobalTime = DISABLE;

/* ── CAN TX header: ID 0x110 — vehicle speed (Node 1 → Node 2, every 100 ms) ── */
TxHeaderSpeed.StdId = 0x110;
TxHeaderSpeed.IDE   = CAN_ID_STD;
TxHeaderSpeed.RTR   = CAN_RTR_DATA;
TxHeaderSpeed.DLC   = 2;        /* 2 bytes: vehicle_speed big-endian (0..2000 = 0.0..200.0 km/h) */
TxHeaderSpeed.TransmitGlobalTime = DISABLE;

/* ── Stepper GPIO init: PB12..PB15 as push-pull output ── */
{
    GPIO_InitTypeDef sg = {0};
    sg.Pin   = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    sg.Mode  = GPIO_MODE_OUTPUT_PP;
    sg.Pull  = GPIO_NOPULL;
    sg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &sg);
    /* All pins low = de-energized at startup */
}

last_can_rx_tick = HAL_GetTick();   /* DFC: start comm timeout only after CAN is up */

if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);   /* D0 on: ADC calibration failed */
    while (1) {}
}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    {
        static uint32_t t_tx = 0;
        uint32_t t_now = HAL_GetTick();

        /* ── Bus-off recovery: once ABOM clears BOFF, re-activate RX interrupt ── */
        if (busoff_recovering)
        {
            if ((hcan.Instance->ESR & CAN_ESR_BOFF) == 0U)   /* ABOM recovery done */
            {
                HAL_CAN_ActivateNotification(&hcan,
                    CAN_IT_RX_FIFO0_MSG_PENDING |
                    CAN_IT_BUSOFF |
                    CAN_IT_ERROR_WARNING |
                    CAN_IT_ERROR_PASSIVE |
                    CAN_IT_LAST_ERROR_CODE);
                busoff_recovering = 0;
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);  /* LED off: recovered */
            }
        }

        /* ── DFC comm timeout: "in a row" debounce — no valid CAN RX for 3 s → comm_lost ── */
        if (last_can_rx_tick != 0U)   /* only check after first frame ever received */
        {
            if ((t_now - last_can_rx_tick) >= COMM_TIMEOUT_MS)
                comm_lost = 1U;
            else
                comm_lost = 0U;    /* "healing": fault disappears → counter reset */
        }

        /* Fail-safe: if no idle command (0x200) received for 1 s, revert to normal mode.
           This prevents the vehicle from being stuck in idle if Node 2 disconnects. */
        if ((idle_cmd != 0U) && ((int32_t)(t_now - last_idle_ms) > 1000)) idle_cmd = 0U;
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, (idle_cmd != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);   /* D1 on = idle mode active */

        /* ── Every 50 ms: read throttle ADC, apply fail-safe, transmit CAN 0x100 ── */
        if ((t_now - t_tx) >= 50U)
        {
            t_tx = t_now;

            /* Start single-shot ADC conversion on PA1 (throttle potentiometer) */
            HAL_ADC_Start(&hadc1);
            if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK)
            {
                throttle_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);   /* 12-bit: 0..4095 */

                /* Fail-safe: force throttle to 0 during idle, bus-off, or comm timeout */
                throttle_tx  = (idle_cmd != 0U || busoff_recovering || comm_lost) ? 0U : throttle_raw;

                /* Pack throttle as big-endian 16-bit and transmit on CAN ID 0x100 */
                TxData[0] = (uint8_t)(throttle_tx >> 8);
                TxData[1] = (uint8_t)(throttle_tx & 0xFFU);
                if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox) == HAL_OK)
                {
                    tx_ok++;
                    if ((tx_ok % 20U) == 0U) HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_8);   /* external LED: heartbeat ~1 Hz */
                }
                else
                {
                    tx_err++;
                    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);   /* D0 on: TX mailbox full / no ACK */
                }
            }
            HAL_ADC_Stop(&hadc1);

            /* ── Speed model: throttle_tx -> vehicle_speed (ramp) ── */
            {
                uint16_t target = (uint16_t)((uint32_t)throttle_tx * SPEED_MAX / 4095u);
                if (vehicle_speed < target)
                {
                    uint16_t gap = target - vehicle_speed;
                    vehicle_speed += (gap < SPEED_ACCEL_STEP) ? gap : SPEED_ACCEL_STEP;
                }
                else if (vehicle_speed > target)
                {
                    uint16_t gap = vehicle_speed - target;
                    vehicle_speed -= (gap < SPEED_DECEL_STEP) ? gap : SPEED_DECEL_STEP;
                }
            }
        }

        /* ── Stepper gauge: map vehicle_speed → target, step every 2 ms ── */
        {
            static uint32_t t_step = 0;
            stepper_target = (int32_t)((uint32_t)vehicle_speed * STEPPER_GAUGE_STEPS / SPEED_MAX);
            if ((int32_t)(t_now - t_step) >= 2)
            {
                t_step = t_now;
                stepper_update();
            }
        }

        /* ── CAN 0x110: broadcast vehicle speed to Node 2 every 100 ms ── */
        {
            static uint32_t t_speed = 0;
            if ((int32_t)(t_now - t_speed) >= 100)
            {
                t_speed = t_now;
                TxDataSpeed[0] = (uint8_t)(vehicle_speed >> 8);
                TxDataSpeed[1] = (uint8_t)(vehicle_speed & 0xFFu);
                if (HAL_CAN_AddTxMessage(&hcan, &TxHeaderSpeed, TxDataSpeed, &TxMailboxSpeed) == HAL_OK)
                    speed_tx_cnt++;
            }
        }
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 4;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_14TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);

  /*Configure GPIO pin : PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PD2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ── CAN RX ISR callback: called by HAL when a new frame arrives in FIFO 0 ── */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    CAN_RxHeaderTypeDef rxh;
    uint8_t rxd[8];

    if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &rxh, rxd) != HAL_OK)
        return;

    /* Ignore extended-ID frames — this network uses standard 11-bit IDs only */
    if (rxh.IDE != CAN_ID_STD)
        return;

    /* ID 0x200 (from Node 2): idle command — byte 0: 0=normal, 1=idle */
    if (rxh.StdId == 0x200U && rxh.DLC >= 1U)
    {
        idle_cmd = (rxd[0] != 0U) ? 1U : 0U;
        last_idle_ms = HAL_GetTick();      /* timestamp for idle timeout fail-safe */
        idle_rx_cnt++;
        last_can_rx_tick = HAL_GetTick();   /* DFC: reset comm timeout counter */
    }
    /* ID 0x300 (from Node 2): lamp status — cmd | feedback | flags */
    else if (rxh.StdId == 0x300U && rxh.DLC >= 3U)
    {
        lamp_cmd_rx   = rxd[0];   /* byte 0: lamp command bits from BCM */
        lamp_fb_rx    = rxd[1];   /* byte 1: lamp feedback from FLM via LIN */
        lamp_flags_rx = rxd[2];   /* byte 2: bit0=fb_valid, bit1=LIN error */
        lamp_rx_cnt++;
        last_can_rx_tick = HAL_GetTick();   /* DFC: reset comm timeout counter */
    }
}

/* ── CAN error callback: bus-off detection & ABOM recovery ── */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
    uint32_t err = HAL_CAN_GetError(h);

    if (err & HAL_CAN_ERROR_BOF)
    {
        busoff_cnt++;
        busoff_recovering = 1;
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);  /* LED PC8 on: bus-off */
        /* ABOM is ENABLE → hardware will auto-recover after 128×11 recessive bits.
         * After recovery the CAN peripheral re-enters Normal mode automatically.
         * We re-activate RX notifications in the main loop once BOFF clears.      */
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
