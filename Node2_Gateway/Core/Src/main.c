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
#include "bcm_app.h"
#include "ili9341.h"
#include <stdio.h>       /* snprintf for TFT dashboard formatting */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_SELFTEST 0
#define PIN_FINDER 0   /* 1: read GPIO ports A..E into pf_* to find which pin a button/wire is on. Set 0 when done */

/* ESS (Emergency Stop Signal) threshold: deceleration in 0.1 km/h per 100 ms.
   20 = 2.0 km/h drop per 100 ms = 20 km/h/s ≈ 5.6 m/s² */
#define ESS_DECEL_THRESHOLD  20u

/* DFC-style CAN communication timeout (inspired by DDRC "in a row" debounce).
   If no valid CAN frame arrives within COMM_TIMEOUT_MS, raise comm_lost fault. */
#define COMM_TIMEOUT_MS  3000u   /* 3 s — "in a row" debounce time for defect */

/* BCM buttons */
#define BTN_HEAD_PORT    GPIOE
#define BTN_HEAD_PIN     GPIO_PIN_4   /* pull-up, active LOW */
#define BTN_TURN_L_PORT  GPIOE
#define BTN_TURN_L_PIN   GPIO_PIN_3   /* pull-up, active LOW */
#define BTN_TURN_R_PORT  GPIOA
#define BTN_TURN_R_PIN   GPIO_PIN_0   /* WK_UP pull-down, active HIGH */
#define BTN_HAZ_PORT     GPIOC
#define BTN_HAZ_PIN      GPIO_PIN_1   /* pull-up, active LOW */

/* LIN frame IDs */
#define LIN_ID_CMD   0x10U   /* BCM -> FLM: lamp command  (master sends data) */
#define LIN_ID_FB    0x11U   /* FLM -> BCM: lamp feedback (slave sends data) */

/* lamp_cmd bit mask */
#define LAMP_HEAD    (1u << 0)   /* bit 0: headlamp */
#define LAMP_LEFT    (1u << 1)   /* bit 1: left turn */
#define LAMP_RIGHT   (1u << 2)   /* bit 2: right turn */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart2;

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
volatile uint8_t  busoff_recovering = 0; /* 1 while ABOM recovery in progress */

/* DFC communication timeout — "in a row" time debounce */
volatile uint32_t last_can_rx_tick = 0;  /* tick of last valid CAN RX frame */
volatile uint8_t  comm_lost        = 0;  /* 1 = no CAN RX for COMM_TIMEOUT_MS */
volatile uint16_t pf_A = 0, pf_B = 0, pf_C = 0, pf_D = 0, pf_E = 0;   /* pin finder: raw port input values */

/* LIN master state */
volatile uint8_t  lin_lamp_cmd  = 0u;   /* bits: HEAD=0, TURN_L=1, TURN_R=2 */
bcm_t             bcm;                  /* BCM logic state: bcm.head / bcm.turn / bcm.haz / bcm.lamp_cmd */
volatile uint8_t  lin_lamp_fb   = 0u;   /* latest feedback byte from FLM */
volatile uint8_t  lin_fb_valid  = 0u;   /* 1 = fresh feedback available */
volatile uint32_t lin_tx_cnt    = 0u;   /* frames successfully sent  (slot 0) */
volatile uint32_t lin_rx_cnt    = 0u;   /* frames successfully received (slot 1) */
volatile uint32_t lin_rx_err    = 0u;   /* receive / checksum errors */

/* CAN 0x110 RX: vehicle speed from Node 1 (ECM) */
volatile uint16_t speed_rx      = 0u;    /* 0..2000 = 0.0..200.0 km/h */
volatile uint16_t speed_rx_prev = 0u;    /* previous sample for deceleration calc */
volatile uint32_t speed_rx_cnt  = 0u;
volatile uint8_t  ess_active    = 0u;    /* 1 = emergency deceleration detected */

/* CAN 0x300: lamp status broadcast to Node 1 */
CAN_TxHeaderTypeDef TxHeaderLamp;
uint8_t  TxDataLamp[3];
uint32_t TxMailboxLamp;
volatile uint32_t lamp_tx_cnt = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===== TFT dashboard update (ILI9341 320×240 landscape) =====
 *
 * Layout (5×7 font at scale 2 → 29 chars × 17 lines):
 *   Row  0: Title "CAN-LIN Body Electronics"
 *   Row  1: separator
 *   Row  2: Speed + Throttle
 *   Row  3: Idle mode
 *   Row  4: separator
 *   Row  5: Lamp status HEAD / LEFT / RIGHT
 *   Row  6: HAZ / ESS status
 *   Row  7: separator
 *   Row  8: CAN RX count + bus-off count
 *   Row  9: CAN comm status
 *   Row 10: separator
 *   Row 11: LIN TX / RX counts
 *   Row 12: LIN errors
 *   Row 13: separator
 *   Row 14: LIN cmd / feedback hex dump
 *
 * Called every 500 ms from main loop.  ~80 ms blocking SPI time.
 */
#define TFT_ROW(n)  ((n) * 15u)   /* row height = 7*2 + 1 = 15 px */
#define TFT_S       2u            /* font scale */

static void display_draw_labels(void)
{
    /* Static labels drawn once at boot — never change */
    ILI9341_DrawString(0, TFT_ROW(0),
        "CAN-LIN Body Electronics", ILI9341_CYAN, ILI9341_BLACK, TFT_S);
    ILI9341_DrawString(0, TFT_ROW(1),
        "-----------------------------", ILI9341_DGRAY, ILI9341_BLACK, TFT_S);
    ILI9341_DrawString(0, TFT_ROW(4),
        "-----------------------------", ILI9341_DGRAY, ILI9341_BLACK, TFT_S);
    ILI9341_DrawString(0, TFT_ROW(7),
        "-----------------------------", ILI9341_DGRAY, ILI9341_BLACK, TFT_S);
    ILI9341_DrawString(0, TFT_ROW(10),
        "-----------------------------", ILI9341_DGRAY, ILI9341_BLACK, TFT_S);
    ILI9341_DrawString(0, TFT_ROW(13),
        "-----------------------------", ILI9341_DGRAY, ILI9341_BLACK, TFT_S);
}

static void display_update(void)
{
    char buf[30];
    const uint16_t W  = ILI9341_WHITE;
    const uint16_t G  = ILI9341_GREEN;
    const uint16_t R  = ILI9341_RED;
    const uint16_t Y  = ILI9341_YELLOW;
    const uint16_t BG = ILI9341_BLACK;

    /* Row 2: Speed + Throttle */
    snprintf(buf, sizeof(buf), "Spd:%3u.%u km/h Thr:%-4u",
             (unsigned)(speed_rx / 10u), (unsigned)(speed_rx % 10u),
             (unsigned)throttle_raw);
    ILI9341_DrawString(0, TFT_ROW(2), buf, W, BG, TFT_S);

    /* Row 3: Idle mode */
    snprintf(buf, sizeof(buf), "Idle: %s", idle_mode ? "ON " : "OFF");
    ILI9341_DrawString(0, TFT_ROW(3), buf,
                       idle_mode ? Y : W, BG, TFT_S);

    /* Row 5: Lamp status */
    snprintf(buf, sizeof(buf), "H:%s L:%s R:%s",
             (lin_lamp_cmd & LAMP_HEAD)  ? "ON " : "OFF",
             (lin_lamp_cmd & LAMP_LEFT)  ? "ON " : "OFF",
             (lin_lamp_cmd & LAMP_RIGHT) ? "ON " : "OFF");
    ILI9341_DrawString(0, TFT_ROW(5), buf, G, BG, TFT_S);

    /* Row 6: HAZ + ESS */
    {
        uint8_t haz_on = ((lin_lamp_cmd & LAMP_LEFT) &&
                          (lin_lamp_cmd & LAMP_RIGHT)) ? 1u : 0u;
        snprintf(buf, sizeof(buf), "HAZ:%s  ESS:%s",
                 haz_on     ? "ON " : "OFF",
                 ess_active ? "ON " : "OFF");
        ILI9341_DrawString(0, TFT_ROW(6), buf,
                           (haz_on || ess_active) ? Y : W, BG, TFT_S);
    }

    /* Row 8: CAN RX + bus-off */
    snprintf(buf, sizeof(buf), "CAN RX:%-5lu BOf:%-2lu",
             (unsigned long)rx_cnt, (unsigned long)busoff_cnt);
    ILI9341_DrawString(0, TFT_ROW(8), buf,
                       busoff_cnt ? R : W, BG, TFT_S);

    /* Row 9: Comm status */
    snprintf(buf, sizeof(buf), "Comm: %s",
             comm_lost ? "LOST!!" : "OK    ");
    ILI9341_DrawString(0, TFT_ROW(9), buf,
                       comm_lost ? R : G, BG, TFT_S);

    /* Row 11: LIN TX / RX */
    snprintf(buf, sizeof(buf), "LIN TX:%-5lu RX:%-5lu",
             (unsigned long)lin_tx_cnt, (unsigned long)lin_rx_cnt);
    ILI9341_DrawString(0, TFT_ROW(11), buf, W, BG, TFT_S);

    /* Row 12: LIN errors */
    snprintf(buf, sizeof(buf), "LIN Err:%-5lu", (unsigned long)lin_rx_err);
    ILI9341_DrawString(0, TFT_ROW(12), buf,
                       lin_rx_err ? R : W, BG, TFT_S);

    /* Row 14: LIN hex dump — command sent vs feedback received */
    snprintf(buf, sizeof(buf), "Cmd:0x%02X FB:0x%02X V:%u",
             (unsigned)lin_lamp_cmd, (unsigned)lin_lamp_fb,
             (unsigned)lin_fb_valid);
    ILI9341_DrawString(0, TFT_ROW(14), buf, ILI9341_CYAN, BG, TFT_S);
}

/* ===== LIN master helper functions ===== */

/* Send a LIN frame where master provides the response (BCM -> FLM, e.g. frame 0x10).
   Protocol: break -> sync -> PID -> data -> checksum (enhanced, 1 data byte). */
static void lin_master_send(uint8_t id, uint8_t data)
{
    uint8_t pid    = lin_protected_id(id);
    uint8_t chk    = lin_checksum(pid, &data, 1u, LIN_CHECKSUM_ENHANCED);
    uint8_t buf[4] = { LIN_SYNC_BYTE, pid, data, chk };

    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

    if (HAL_LIN_SendBreak(&huart2) != HAL_OK) { lin_rx_err++; return; }
    HAL_Delay(2);   /* wait for 13-bit break + 1-bit delimiter at 19200 baud */

    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

    HAL_UART_Transmit(&huart2, buf, 4u, 10u);
    lin_tx_cnt++;
}

/* Send LIN header and receive slave response (FLM -> BCM, e.g. frame 0x11).
   Returns 1 and writes *data_out on success; increments lin_rx_err and returns 0 on failure. */
static uint8_t lin_master_recv(uint8_t id, uint8_t *data_out)
{
    uint8_t pid    = lin_protected_id(id);
    uint8_t hdr[2] = { LIN_SYNC_BYTE, pid };
    uint8_t rsp[2];
    uint8_t got = 0u, got_len = 0u;

    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

    if (HAL_LIN_SendBreak(&huart2) != HAL_OK) { lin_rx_err++; return 0u; }
    HAL_Delay(2);

    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_LBD);

    HAL_UART_Transmit(&huart2, hdr, 2u, 5u);

    /* 15 ms timeout: slave sees break + header -> responds with 1 data byte + checksum */
    if (HAL_UART_Receive(&huart2, rsp, 2u, 15u) != HAL_OK) { lin_rx_err++; return 0u; }
    if (lin_parse_response(pid, rsp, 2u, LIN_CHECKSUM_ENHANCED,
                           &got, 1u, &got_len) != LIN_OK) { lin_rx_err++; return 0u; }
    *data_out = got;
    lin_rx_cnt++;
    return 1u;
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
  MX_CAN1_Init();
  MX_USART2_UART_Init();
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
CAN_FilterTypeDef f = {0};
f.FilterBank = 0;
f.FilterMode = CAN_FILTERMODE_IDMASK;    /* ID + mask mode */
f.FilterScale = CAN_FILTERSCALE_32BIT;    /* single 32-bit filter */
f.FilterIdHigh = 0; f.FilterIdLow = 0;    /* match any ID */
f.FilterMaskIdHigh = 0; f.FilterMaskIdLow = 0;   /* mask = 0: all bits don't-care */
f.FilterFIFOAssignment = CAN_RX_FIFO0;   /* route accepted frames to FIFO 0 */
f.FilterActivation = ENABLE;
f.SlaveStartFilterBank = 14;              /* STM32F4 dual-CAN: filters 0..13 for CAN1 */
HAL_CAN_ConfigFilter(&hcan1, &f);

/* NOTE: TxHeader is initialized here but NOT used for normal TX in Node 2.
   Node 2 transmits via TxHeaderIdle (0x200) and TxHeaderLamp (0x300).
   This header was used during early CAN self-test and is kept for reference. */
TxHeader.StdId = 0x100;
TxHeader.IDE = CAN_ID_STD;
TxHeader.RTR = CAN_RTR_DATA;
TxHeader.DLC = 2;
TxHeader.TransmitGlobalTime = DISABLE;

CLEAR_BIT(hcan1.Instance->MCR, CAN_MCR_DBF);   /* keep CAN running while the debugger halts the core */

/* Start CAN peripheral and enable RX + error interrupts */
if (HAL_CAN_Start(&hcan1) != HAL_OK ||
    HAL_CAN_ActivateNotification(&hcan1,
        CAN_IT_RX_FIFO0_MSG_PENDING |   /* new frame in FIFO 0 */
        CAN_IT_BUSOFF |                 /* bus-off event */
        CAN_IT_ERROR_WARNING |           /* TEC/REC reached warning level */
        CAN_IT_ERROR_PASSIVE |           /* entered error-passive state */
        CAN_IT_LAST_ERROR_CODE) != HAL_OK)   /* bit/stuff/form/CRC error */
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);   /* D3 on: CAN init failed */
    while (1) {}
}
last_can_rx_tick = HAL_GetTick();   /* DFC: start comm timeout only after CAN is up */

/* ── CAN TX header: ID 0x200 — idle command (Node 2 → Node 1, every 200 ms) ── */
TxHeaderIdle.StdId = 0x200;
TxHeaderIdle.IDE = CAN_ID_STD;
TxHeaderIdle.RTR = CAN_RTR_DATA;
TxHeaderIdle.DLC = 1;             /* 1 byte: idle_mode (0=normal, 1=idle) */
TxHeaderIdle.TransmitGlobalTime = DISABLE;
/* Pin finder: configure all pins on ports C/D/E as pull-up inputs so we can
   read raw IDR values in the debugger to identify which pin a button is wired to.
   Set PIN_FINDER=0 when done — it overrides normal GPIO config on those ports. */
#if PIN_FINDER
{
    GPIO_InitTypeDef gf = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    gf.Mode = GPIO_MODE_INPUT; gf.Pull = GPIO_PULLUP; gf.Pin = GPIO_PIN_All;
    HAL_GPIO_Init(GPIOC, &gf); HAL_GPIO_Init(GPIOD, &gf); HAL_GPIO_Init(GPIOE, &gf);
}
#endif
  bcm_init(&bcm);

  /* ── CAN TX header: ID 0x300 — lamp status broadcast (Node 2 → Node 1, every 100 ms) ── */
  TxHeaderLamp.StdId = 0x300;
  TxHeaderLamp.IDE   = CAN_ID_STD;
  TxHeaderLamp.RTR   = CAN_RTR_DATA;
  TxHeaderLamp.DLC   = 3;             /* 3 bytes: cmd | feedback | flags */
  TxHeaderLamp.TransmitGlobalTime = DISABLE;

  /* ── TFT display init (ILI9341 on SPI2, landscape 320×240) ── */
  ILI9341_Init();
  ILI9341_FillScreen(ILI9341_BLACK);
  display_draw_labels();     /* draw static title + separators once */
  display_update();          /* initial data snapshot */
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
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, (btn_stable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);   /* D3 on while button is held (debounced) */

        /* ── Bus-off recovery: once ABOM clears BOFF, re-activate RX interrupt ── */
        if (busoff_recovering)
        {
            if ((hcan1.Instance->ESR & CAN_ESR_BOFF) == 0U)   /* ABOM recovery done */
            {
                HAL_CAN_ActivateNotification(&hcan1,
                    CAN_IT_RX_FIFO0_MSG_PENDING |
                    CAN_IT_BUSOFF |
                    CAN_IT_ERROR_WARNING |
                    CAN_IT_ERROR_PASSIVE |
                    CAN_IT_LAST_ERROR_CODE);
                busoff_recovering = 0;
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);  /* D3 off: recovered */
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

        /* ── Transmit idle command (CAN 0x200) every 200 ms so Node 1 tracks the state ── */
        if ((t_now - idle_t) >= 200U)
        {
            idle_t = t_now;
            TxDataIdle[0] = idle_mode;   /* 0 = normal, 1 = idle (force throttle to 0) */
            if (HAL_CAN_AddTxMessage(&hcan1, &TxHeaderIdle, TxDataIdle, &TxMailboxIdle) == HAL_OK) idle_tx_cnt++;
        }
    }
    /* ── BCM logic: read buttons, run bcm_step() every 10 ms -> lin_lamp_cmd ── */
    {
        static uint32_t t_bcm = 0u;
        uint32_t tb = HAL_GetTick();
        if ((int32_t)(tb - t_bcm) >= 10)
        {
            bcm_in_t in;
            t_bcm = tb;
            in.btn_head   = (HAL_GPIO_ReadPin(BTN_HEAD_PORT,   BTN_HEAD_PIN)   == GPIO_PIN_RESET) ? 1u : 0u;  /* PE4 active LOW  */
            in.btn_turn_l = (HAL_GPIO_ReadPin(BTN_TURN_L_PORT, BTN_TURN_L_PIN) == GPIO_PIN_RESET) ? 1u : 0u;  /* PE3 active LOW  */
            in.btn_turn_r = (HAL_GPIO_ReadPin(BTN_TURN_R_PORT, BTN_TURN_R_PIN) == GPIO_PIN_SET)   ? 1u : 0u;  /* PA0 active HIGH */
            in.btn_haz    = (HAL_GPIO_ReadPin(BTN_HAZ_PORT,    BTN_HAZ_PIN)    == GPIO_PIN_RESET) ? 1u : 0u;  /* PC1 active LOW  */
            in.ess_active = ess_active || busoff_recovering || comm_lost;                                            /* ESS or CAN bus-off or comm timeout → hazard */
            lin_lamp_cmd  = bcm_step(&bcm, &in, tb);
        }
    }

    /* ── LIN master schedule: slot 0 @ 0 ms, slot 1 @ 50 ms -> 100 ms period ── */
    {
        static uint32_t t_lin = 0u;
        static uint8_t  slot  = 0u;
        uint32_t tn = HAL_GetTick();
        if ((int32_t)(tn - t_lin) >= 50)
        {
            t_lin += 50u;
            if (slot == 0u)
            {
                /* Slot 0: BCM sends lamp command to FLM (frame 0x10, master provides 1 byte) */
                lin_master_send(LIN_ID_CMD, lin_lamp_cmd);
            }
            else
            {
                /* Slot 1: BCM requests lamp status from FLM (frame 0x11, slave responds 1 byte) */
                uint8_t fb;
                if (lin_master_recv(LIN_ID_FB, &fb))
                {
                    lin_lamp_fb  = fb;
                    lin_fb_valid = 1u;
                }
            }
            slot ^= 1u;
        }
    }

    /* ── CAN 0x300: broadcast lamp status to Node 1 every 100 ms ── */
    {
        static uint32_t t_lamp_tx = 0u;
        uint32_t tl = HAL_GetTick();
        if ((int32_t)(tl - t_lamp_tx) >= 100)
        {
            t_lamp_tx = tl;
            TxDataLamp[0] = lin_lamp_cmd;    /* byte 0: lamp command bits */
            TxDataLamp[1] = lin_lamp_fb;     /* byte 1: lamp feedback from FLM */
            TxDataLamp[2] = (lin_fb_valid ? 0x01u : 0x00u)   /* bit 0: feedback valid */
                          | (lin_rx_err   ? 0x02u : 0x00u);  /* bit 1: LIN error(s) occurred */
            if (HAL_CAN_AddTxMessage(&hcan1, &TxHeaderLamp, TxDataLamp, &TxMailboxLamp) == HAL_OK)
                lamp_tx_cnt++;
        }
    }

    /* ── TFT dashboard refresh every 500 ms ── */
    {
        static uint32_t t_disp = 0u;
        uint32_t td = HAL_GetTick();
        if ((int32_t)(td - t_disp) >= 500)
        {
            t_disp = td;
            display_update();
        }
    }

/* Pin finder: snapshot all GPIO port input registers for live-watch in debugger */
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
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_SET);

  /*Configure GPIO pins : PE3 PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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

    /* ID 0x100 (from Node 1): throttle position — 2 bytes big-endian (0..4095) */
    if (rxh.StdId == 0x100U && rxh.DLC >= 2U)
    {
        throttle_raw = (uint16_t)((((uint16_t)rxd[0] << 8) | rxd[1]) & 0x0FFFU);
        rx_cnt++;
        if ((rx_cnt % 20U) == 0U) HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);   /* D2: heartbeat ~1 Hz */
        last_can_rx_tick = HAL_GetTick();   /* DFC: reset comm timeout counter */
    }
    /* ID 0x110 (from Node 1): vehicle speed — 2 bytes big-endian (0..2000 = 0.0..200.0 km/h) */
    else if (rxh.StdId == 0x110U && rxh.DLC >= 2U)
    {
        speed_rx_prev = speed_rx;   /* save previous sample for deceleration calculation */
        speed_rx = (uint16_t)(((uint16_t)rxd[0] << 8) | rxd[1]);
        speed_rx_cnt++;
        last_can_rx_tick = HAL_GetTick();   /* DFC: reset comm timeout counter */

        /* ESS (Emergency Stop Signal): detect rapid deceleration.
           If speed drops by >= ESS_DECEL_THRESHOLD between consecutive 100 ms samples,
           activate hazard lights through BCM. */
        if (speed_rx_prev > speed_rx &&
            (uint16_t)(speed_rx_prev - speed_rx) >= ESS_DECEL_THRESHOLD)
        {
            ess_active = 1u;   /* rapid deceleration detected → trigger hazard */
        }
        else
        {
            ess_active = 0u;   /* no rapid deceleration → clear ESS */
        }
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
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);  /* D3 on: bus-off */
        /* ABOM recovers automatically; main loop re-activates notifications */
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
