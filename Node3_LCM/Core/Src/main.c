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
#include "lin_frame.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LED pins (no CubeMX User Label yet). LED_D0/LED_D1 are active-low (sink),
   the external LEDs are active-high (source). */
#define LED_HEAD_PORT   GPIOC
#define LED_HEAD_PIN    GPIO_PIN_6
#define LED_TURN_L_PORT GPIOC
#define LED_TURN_L_PIN  GPIO_PIN_7
#define LED_TURN_R_PORT GPIOC
#define LED_TURN_R_PIN  GPIO_PIN_8
#define LED_D0_PORT     GPIOA
#define LED_D0_PIN      GPIO_PIN_8
#define LED_D1_PORT     GPIOD
#define LED_D1_PIN      GPIO_PIN_2

/* lamp_cmd bits (later written by the LIN command frame) */
#define LAMP_HEAD       (1u << 0)
#define LAMP_LEFT       (1u << 1)
#define LAMP_RIGHT      (1u << 2)   /* LEFT + RIGHT together = hazard */
#define TURN_HALF_MS    330u        /* ~1.5 Hz flashing */

/* LIN frame IDs */
#define LIN_ID_CMD   0x10U   /* BCM -> FLM: lamp command  (master sends data) */
#define LIN_ID_FB    0x11U   /* FLM -> BCM: lamp state    (slave sends data)  */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t  lamp_cmd   = 0;   /* change this in Live Expressions */
volatile uint8_t  lamp_state = 0;   /* what is actually driven on the pins */
volatile uint32_t hb_cnt     = 0;   /* heartbeat counter */

/* ---- UART loopback test (short PA2 to PA3 on this board) ---- */
#define LIN_LOOPBACK_TEST 0
volatile uint32_t lb_tx_frames = 0;  /* frames started                         */
volatile uint32_t lb_brk_seen  = 0;  /* break detected on RX (LBD flag)        */
volatile uint32_t lb_ok        = 0;  /* sync + PID + data + checksum all good  */
volatile uint32_t lb_err_brk   = 0;  /* no break detected within 5 ms          */
volatile uint32_t lb_err_to    = 0;  /* TX/RX timeout on a byte                */
volatile uint32_t lb_err_sync  = 0;  /* received sync byte is not 0x55         */
volatile uint32_t lb_err_pid   = 0;  /* PID parity or id mismatch              */
volatile uint32_t lb_err_chk   = 0;  /* checksum or data mismatch              */
volatile uint8_t  lb_data      = 0;  /* data byte sent, changes every frame    */
volatile uint8_t  lb_last[4]   = {0,0,0,0}; /* last received: sync,pid,data,chk */

/* LIN slave counters (active when LIN_LOOPBACK_TEST = 0) */
volatile uint32_t lin_rx_hdr  = 0u;   /* valid headers received    */
volatile uint32_t lin_rx_cmd  = 0u;   /* frame 0x10 accepted       */
volatile uint32_t lin_tx_fb   = 0u;   /* frame 0x11 responses sent */
volatile uint32_t lin_err_hdr = 0u;   /* header rx timeout         */
volatile uint32_t lin_err_syn = 0u;   /* sync byte != 0x55         */
volatile uint32_t lin_err_pid = 0u;   /* unknown PID               */
volatile uint32_t lin_err_dat = 0u;   /* data rx timeout           */
volatile uint32_t lin_err_chk = 0u;   /* checksum fail             */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


#if LIN_LOOPBACK_TEST
/* Sends one LIN frame (break, sync, PID, 1 data byte, checksum) on USART2 and
   reads it back through the PA2-PA3 wire. Blocking, about 3-5 ms. */
static void lb_run_once(void)
{
  const uint8_t id  = 0x10u;
  uint8_t pid       = lin_protected_id(id);
  uint8_t data      = lb_data;
  uint8_t txb[4];
  uint8_t rxb[4]    = {0u, 0u, 0u, 0u};
  uint8_t id_rx = 0u, got = 0u, got_len = 0u, brk = 0u, i;
  uint32_t t0;

  txb[0] = LIN_SYNC_BYTE;
  txb[1] = pid;
  txb[2] = data;
  txb[3] = lin_checksum(pid, &data, 1u, LIN_CHECKSUM_ENHANCED);

  __HAL_UART_CLEAR_PEFLAG(&huart2);               /* clear PE/FE/NE/ORE and drain DR */
  __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);
  lb_tx_frames++;

  if (HAL_LIN_SendBreak(&huart2) != HAL_OK) { lb_err_to++; return; }
  t0 = HAL_GetTick();
  while (((HAL_GetTick() - t0) < 5u) && (brk == 0u))
  {
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_LBD) != RESET) { brk = 1u; }
  }
  if (brk == 0u) { lb_err_brk++; return; }
  lb_brk_seen++;

  HAL_Delay(2);                                   /* rest of the break + delimiter */
  __HAL_UART_CLEAR_PEFLAG(&huart2);
  __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

  for (i = 0u; i < 4u; i++)                       /* byte by byte: send, then read it back */
  {
    if (HAL_UART_Transmit(&huart2, &txb[i], 1u, 5u) != HAL_OK) { lb_err_to++; return; }
    if (HAL_UART_Receive(&huart2, &rxb[i], 1u, 5u)  != HAL_OK) { lb_err_to++; return; }
  }
  for (i = 0u; i < 4u; i++) { lb_last[i] = rxb[i]; }

  if (rxb[0] != LIN_SYNC_BYTE) { lb_err_sync++; return; }
  if ((lin_id_from_pid(rxb[1], &id_rx) != LIN_OK) || (id_rx != id)) { lb_err_pid++; return; }
  if (lin_parse_response(rxb[1], &rxb[2], 2u, LIN_CHECKSUM_ENHANCED,
                         &got, 1u, &got_len) != LIN_OK) { lb_err_chk++; return; }
  if ((got_len != 1u) || (got != data)) { lb_err_chk++; return; }

  lb_ok++;
  lb_data = (uint8_t)(lb_data + 1u);              /* next frame carries a different value */
}
#endif

/* ===== LIN slave frame handler (LIN_LOOPBACK_TEST = 0) =====
   Called from the main loop when LBD is set (master sent break on the bus).
   Protocol per slot:
     Frame 0x10 (PID 0x50): master sends 1 byte lamp command  -> slave receives data+chk
     Frame 0x11 (PID 0x11): master requests lamp state        -> slave sends state+chk  */
static void lin_slave_handle(void)
{
    uint8_t buf[2];
    uint8_t pid;
    uint8_t got = 0u, got_len = 0u;

    /* LBD fires ~bit 11 of the 13-bit break; master also does HAL_Delay(2) before
       sending sync, giving ~2.5 ms of margin.  1 ms is plenty for the delimiter. */
    HAL_Delay(1);
    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

    /* Receive sync + PID (10 ms timeout) */
    if (HAL_UART_Receive(&huart2, buf, 2u, 10u) != HAL_OK) { lin_err_hdr++; return; }
    if (buf[0] != LIN_SYNC_BYTE)                           { lin_err_syn++; return; }
    pid = buf[1];
    lin_rx_hdr++;

    if (pid == lin_protected_id(LIN_ID_CMD))
    {
        /* 0x10: master provides data -> receive 1 data byte + checksum */
        if (HAL_UART_Receive(&huart2, buf, 2u, 10u) != HAL_OK) { lin_err_dat++; return; }
        if (lin_parse_response(pid, buf, 2u, LIN_CHECKSUM_ENHANCED,
                               &got, 1u, &got_len) != LIN_OK) { lin_err_chk++; return; }
        lamp_cmd = got;
        lin_rx_cmd++;
    }
    else if (pid == lin_protected_id(LIN_ID_FB))
    {
        /* 0x11: master requests data -> send lamp_state + checksum */
        uint8_t state  = lamp_state;
        uint8_t chk    = lin_checksum(pid, &state, 1u, LIN_CHECKSUM_ENHANCED);
        uint8_t rsp[2] = { state, chk };
        HAL_UART_Transmit(&huart2, rsp, 2u, 5u);
        lin_tx_fb++;
    }
    else
    {
        lin_err_pid++;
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Known safe start: external LEDs off, board LEDs off (active-low -> HIGH) */
  HAL_GPIO_WritePin(LED_HEAD_PORT,   LED_HEAD_PIN,   GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_TURN_L_PORT, LED_TURN_L_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_TURN_R_PORT, LED_TURN_R_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_D0_PORT,     LED_D0_PIN,     GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_D1_PORT,     LED_D1_PIN,     GPIO_PIN_SET);
  uint32_t t_hb = HAL_GetTick();
#if LIN_LOOPBACK_TEST
  uint32_t t_lb = HAL_GetTick();
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ── LIN slave: check for incoming frame (break detection) ── */
#if !LIN_LOOPBACK_TEST
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_LBD) != RESET) {
        lin_slave_handle();
    }
#endif

    uint32_t t_now = HAL_GetTick();
    uint8_t  cmd   = lamp_cmd;
    uint8_t  blink = (uint8_t)((t_now / TURN_HALF_MS) & 1u);   /* common phase -> hazard in sync */
    uint8_t  head  = (cmd & LAMP_HEAD) ? 1u : 0u;
    uint8_t  left  = ((cmd & LAMP_LEFT)  && blink) ? 1u : 0u;
    uint8_t  right = ((cmd & LAMP_RIGHT) && blink) ? 1u : 0u;

    HAL_GPIO_WritePin(LED_HEAD_PORT,   LED_HEAD_PIN,   head  ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_TURN_L_PORT, LED_TURN_L_PIN, left  ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_TURN_R_PORT, LED_TURN_R_PIN, right ? GPIO_PIN_SET : GPIO_PIN_RESET);
    lamp_state = (uint8_t)(head | (left << 1) | (right << 2));

    if ((int32_t)(t_now - t_hb) >= 500)      /* heartbeat on D1 (PD2, active-low) */
    {
      t_hb += 500;
      HAL_GPIO_TogglePin(LED_D1_PORT, LED_D1_PIN);
      hb_cnt++;
    }

#if LIN_LOOPBACK_TEST
    if ((int32_t)(t_now - t_lb) >= 100)      /* one test frame every 100 ms */
    {
      t_lb += 100;
      lb_run_once();
    }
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
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 19200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  if (HAL_LIN_Init(&huart2, UART_LINBREAKDETECTLENGTH_10B) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);

  /*Configure GPIO pins : PC6 PC7 PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8;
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
