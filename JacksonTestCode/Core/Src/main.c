/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c  (BENCH CHARACTERIZATION BUILD)
  * @brief   Repeats the flight loop's I/O at 50 Hz and measures it:
  *            LoRa receive -> MSP reads from FC -> MSP write to FC -> SD log
  *          No correction, no arming, no altitude hold.
  *
  * SAFETY: throttle and ARM are ALWAYS sent to the FC as 1000 (disarmed), so the motors cannot spin.
  *         Roll / pitch / yaw from the controller ARE forwarded so the MSP frames are the same size as in flight.
  *         Still: props OFF.
  *
  * WHAT IT MEASURES (all in Live Expressions, and printed over the debug UART J7 at 115200):
  *   opStat[OP_xxx]   per-operation: req, ok, fail, timeouts, lastUs, maxUs, sumUs  (avg = sumUs / req)
  *   loopOverrunCount loops whose work took longer than 20 ms
  *   lora*            packets, lost (sequence gaps), CRC/length errors, RSSI, longest gap between packets
  *   sdRowsPushed     rows handed to the logger (compare with the row count in the file afterwards)
  *   fcVbatDeci       battery voltage the FC reads (0.1 V) - handy for the input-voltage sweep
  *
  * SCOPE: PB12 goes HIGH while the loop is working and LOW while it waits for the next 20 ms tick.
  *        Pulse width = work time, period = 20 ms, jitter = how steady the pacing is.
  *
  * After BENCH_DURATION_S the log file is closed and a full report is printed once.
  * The loop keeps running afterwards (stats keep counting, no more logging) so you can keep scoping.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "fatfs.h"

/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>
#include "sd_logger.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PD */

/* ============================ BENCH SETTINGS ================================ */
#define BENCH_DURATION_S          600     /* log + measure this long, then print the final report */
#define REPORT_EVERY_MS           5000    /* one-line status over the debug UART (costs ~10 ms once per print) */
#define LOOP_PERIOD_MS            20      /* 50 Hz, same as flight */
#define PILOT_TIMEOUT_MS          500     /* link counts as dead after this long without a packet */
#define MSP_FLUSH_ENABLE          1       /* 1 = same as flight code (each query flushes first, ~2 ms of idle wait each) */
#define EXTRA_POLL_EVERY_N_LOOPS  3       /* STATUS / RC / ANALOG, one of them every N loops, like flight */
#define SD_LOG_ENABLE             1
#define BENCH_UART_ENABLE         0       /* 0 = no debug UART output at all (no adapter needed, no print delays in the loop) */
#define REPORT_TO_SD              1       /* 1 = write the final report to REPnnnn.TXT on the card (pairs with LOGnnnn.CSV) */

#define SCOPE_PORT                GPIOB
#define SCOPE_PIN                 GPIO_PIN_12      /* spare pin on the board */
#define SCOPE_HIGH()              HAL_GPIO_WritePin(SCOPE_PORT, SCOPE_PIN, GPIO_PIN_SET)
#define SCOPE_LOW()               HAL_GPIO_WritePin(SCOPE_PORT, SCOPE_PIN, GPIO_PIN_RESET)

/* ---- LoRa (must match the transmitter) ---- */
#define LORA_FREQ_HZ              915000000UL
#define LORA_BW_CODE              7
#define LORA_SF                   7
#define LORA_CR_CODE              1
#define LORA_SYNC_WORD            0x12
#define LORA_PREAMBLE_LEN         8
#define LORA_PAYLOAD_CRC_ON       1

/* ---- Packet layout (8 bytes): [0]=version 1, [1..2]=seq LE, [3]=LX [4]=LY [5]=RX [6]=RY (int8 -100..100), [7]=buttons ---- */
#define PKT_LEN                   8
#define PKT_MAGIC_VALUE           0x01
#define AXIS_RAW_MAX              100
#define AXIS_RAW_MIN              (-100)
#define STICK_DEADBAND_US         25
#define AXIS_LX_INVERT            0
#define AXIS_LY_INVERT            0
#define AXIS_RX_INVERT            1   /* roll */
#define AXIS_RY_INVERT            0
enum { AX_LX = 0, AX_LY = 1, AX_RX = 2, AX_RY = 3 };

/* ---- MSP ---- */
#define MSP_STATUS                101
#define MSP_RAW_IMU               102
#define MSP_MOTOR                 104
#define MSP_RC                    105
#define MSP_ATTITUDE              108
#define MSP_ANALOG                110
#define MSP_SET_RAW_RC            200
#define MSP_SET_ARMING_DISABLED   239
#define MSP_API_VERSION           1
#define RC_CHANNEL_COUNT          8

typedef struct {
  uint8_t direction;
  uint8_t size;
  uint8_t cmd;
  uint8_t payload[64];
} MspResponse;

/* One entry per measured operation */
typedef enum {
  OP_LORA = 0,    /* radio poll (time only; packet counts are in lora* variables) */
  OP_IMU,         /* MSP_RAW_IMU */
  OP_ATT,         /* MSP_ATTITUDE */
  OP_MOTOR,       /* MSP_MOTOR */
  OP_RC,          /* MSP_SET_RAW_RC + ack */
  OP_ARMDIS,      /* MSP_SET_ARMING_DISABLED + ack */
  OP_STATUS,      /* MSP_STATUS (every Nth loop) */
  OP_RCECHO,      /* MSP_RC (every Nth loop) */
  OP_ANALOG,      /* MSP_ANALOG (every Nth loop) */
  OP_SD,          /* Logger_Push + Logger_Service */
  OP_LOOP,        /* whole loop work time (excludes the pacing wait and the report printing) */
  OP_COUNT
} OpId;

static const char *const opName[OP_COUNT] = {
  "LORA", "IMU", "ATT", "MOTOR", "SET_RC", "SET_ARMDIS", "STATUS", "RC_ECHO", "ANALOG", "SD", "LOOP"
};

typedef struct {
  uint32_t req;        /* attempts */
  uint32_t ok;         /* complete, checksum-valid, expected reply */
  uint32_t fail;       /* anything else */
  uint32_t timeouts;   /* subset of fail: no reply in time */
  uint32_t lastUs;
  uint32_t maxUs;
  uint64_t sumUs;
} OpStat;

/* USER CODE END PD */

SPI_HandleTypeDef hspi1;   /* RFM95W */
SPI_HandleTypeDef hspi2;   /* SD card */
UART_HandleTypeDef huart1; /* FC */
UART_HandleTypeDef huart6; /* debug */

/* USER CODE BEGIN PV */

/* ----- Live Expressions: per-operation statistics ----- */
OpStat opStat[OP_COUNT];

/* ----- Live Expressions: loop ----- */
volatile uint32_t loopCount = 0;
volatile uint32_t loopOverrunCount = 0;   /* loop work > LOOP_PERIOD_MS */
volatile uint32_t loopWorkUs = 0;         /* last loop work time, microseconds */
volatile uint32_t benchElapsedMs = 0;
volatile uint8_t  benchDone = 0;
volatile uint8_t  reportNow = 0;          /* set to 1 in Live Expressions to print the full report on demand */

/* ----- Live Expressions: LoRa ----- */
volatile uint8_t  loraReady = 0;
volatile uint32_t loraPktCount = 0;       /* good packets */
volatile uint32_t loraCrcErrCount = 0;    /* radio CRC / length / version errors */
volatile uint32_t loraLostCount = 0;      /* from 16-bit sequence gaps */
volatile int16_t  loraRssiDbm = 0;
volatile uint32_t loraMaxGapMs = 0;       /* longest time between two good packets */
volatile uint8_t  pilotLinkAlive = 0;
volatile int16_t  stickUs[4] = {0, 0, 0, 0};   /* LX, LY, RX, RY in -500..+500 */

/* ----- Live Expressions: FC data ----- */
volatile int16_t  attRoll = 0, attPitch = 0, attYaw = 0;
volatile int16_t  accXDbg = 0, accYDbg = 0, accZDbg = 0;
volatile int16_t  gyroX = 0, gyroY = 0, gyroZ = 0;
volatile uint16_t motorOut[4] = {0, 0, 0, 0};
volatile uint8_t  fcArmed = 0;            /* should stay 0 in this build */
volatile uint16_t fcVbatDeci = 0;         /* 0.1 V */
volatile uint16_t fcRc[RC_CHANNEL_COUNT] = {0};
volatile uint32_t fcRcMismatchCount = 0;  /* FC echo of the channels differs from what we sent */
volatile uint16_t txCh[RC_CHANNEL_COUNT] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};

/* ----- Live Expressions: SD ----- */
volatile logger_status_t sdLogStatus = LOG_ERR_NO_CARD;
volatile uint32_t sdRowsPushed = 0;

static log_record_t g_log;
static uint32_t lastPktMs = 0;

/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_SPI2_Init(void);

/* USER CODE BEGIN 0 */

/* ============================== helpers ==================================== */

static inline uint32_t cyc_now(void) { return DWT->CYCCNT; }
static inline uint32_t us_since(uint32_t t0)
{
  return (uint32_t)((DWT->CYCCNT - t0) / (SystemCoreClock / 1000000U));
}

static void dbg_printf(const char *fmt, ...)
{
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0)
  {
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
#if BENCH_UART_ENABLE
    HAL_UART_Transmit(&huart6, (uint8_t *)buf, (uint16_t)n, 50);
#else
    (void)buf;
#endif
  }
}

static void op_record(OpId id, HAL_StatusTypeDef st, uint32_t us)
{
  OpStat *o = &opStat[id];
  o->req++;
  if (st == HAL_OK) o->ok++;
  else { o->fail++; if (st == HAL_TIMEOUT) o->timeouts++; }
  o->lastUs = us;
  if (us > o->maxUs) o->maxUs = us;
  o->sumUs += us;
}

static void bench_stats_reset(void)
{
  memset(opStat, 0, sizeof(opStat));
  loopOverrunCount = 0;
  loraPktCount = 0; loraCrcErrCount = 0; loraLostCount = 0; loraMaxGapMs = 0;
  fcRcMismatchCount = 0;
  sdRowsPushed = 0;
  memset((void *)&logger_stats, 0, sizeof(logger_stats));   /* needs 'extern volatile logger_stats_t logger_stats;' in sd_logger.h */
}

/* ============================== MSP ======================================== */

static void msp_send_request(UART_HandleTypeDef *huart, uint8_t cmd, uint8_t *data, uint8_t size)
{
  uint8_t header[5] = { '$', 'M', '<', size, cmd };
  uint8_t checksum = size ^ cmd;
  HAL_UART_Transmit(huart, header, 5, 100);
  if (size > 0 && data != NULL)
  {
    HAL_UART_Transmit(huart, data, size, 100);
    for (uint8_t i = 0; i < size; i++) checksum ^= data[i];
  }
  HAL_UART_Transmit(huart, &checksum, 1, 100);
}

static HAL_StatusTypeDef msp_read_response(UART_HandleTypeDef *huart, MspResponse *resp, uint32_t timeout_ms)
{
  uint8_t byte, checksum;
  uint16_t sync_attempts = 0;

  do
  {
    if (HAL_UART_Receive(huart, &byte, 1, timeout_ms) != HAL_OK) return HAL_TIMEOUT;
    if (++sync_attempts > 64) return HAL_TIMEOUT;
  } while (byte != '$');

  if (HAL_UART_Receive(huart, &byte, 1, timeout_ms) != HAL_OK || byte != 'M') return HAL_ERROR;
  if (HAL_UART_Receive(huart, &resp->direction, 1, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (HAL_UART_Receive(huart, &resp->size, 1, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (HAL_UART_Receive(huart, &resp->cmd, 1, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (resp->size > sizeof(resp->payload)) return HAL_ERROR;

  checksum = resp->size ^ resp->cmd;
  for (uint8_t i = 0; i < resp->size; i++)
  {
    if (HAL_UART_Receive(huart, &resp->payload[i], 1, timeout_ms) != HAL_OK) return HAL_ERROR;
    checksum ^= resp->payload[i];
  }
  if (HAL_UART_Receive(huart, &byte, 1, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (byte != checksum) return HAL_ERROR;
  return HAL_OK;
}

static void msp_flush_rx(UART_HandleTypeDef *huart)
{
  uint8_t dummy;
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);
  for (uint16_t i = 0; i < 256; i++)
  {
    if (HAL_UART_Receive(huart, &dummy, 1, 2) != HAL_OK) break;
  }
}

/* Request with no payload, validated reply, timed and counted under 'op' */
static HAL_StatusTypeDef msp_query(OpId op, uint8_t cmd, uint8_t minSize, MspResponse *resp)
{
  uint32_t t0 = cyc_now();
#if MSP_FLUSH_ENABLE
  msp_flush_rx(&huart1);
#endif
  msp_send_request(&huart1, cmd, NULL, 0);
  HAL_StatusTypeDef s = msp_read_response(&huart1, resp, 100);
  if (s == HAL_OK && (resp->direction != '>' || resp->cmd != cmd || resp->size < minSize)) s = HAL_ERROR;
  op_record(op, s, us_since(t0));
  return s;
}

/* SET command: the FC acks with an empty reply. Timed and counted under 'op'. */
static HAL_StatusTypeDef msp_set(OpId op, uint8_t cmd, uint8_t *payload, uint8_t size)
{
  MspResponse ack;
  uint32_t t0 = cyc_now();
  msp_send_request(&huart1, cmd, payload, size);
  HAL_StatusTypeDef s = msp_read_response(&huart1, &ack, 20);
  if (s == HAL_OK && (ack.direction != '>' || ack.cmd != cmd)) s = HAL_ERROR;
  op_record(op, s, us_since(t0));
  return s;
}

static void msp_send_rc(const volatile uint16_t *ch)
{
  uint8_t payload[RC_CHANNEL_COUNT * 2];
  for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++)
  {
    payload[i * 2]     = (uint8_t)(ch[i] & 0xFF);
    payload[i * 2 + 1] = (uint8_t)(ch[i] >> 8);
  }
  msp_set(OP_RC, MSP_SET_RAW_RC, payload, (uint8_t)(RC_CHANNEL_COUNT * 2));

  uint8_t armPayload[2] = { 0, 0 };   /* 0 = allow arming (flight code does this every loop) */
  msp_set(OP_ARMDIS, MSP_SET_ARMING_DISABLED, armPayload, 2);
}

/* ============================== LoRa ======================================= */

#ifndef HAL_SPI_MODULE_ENABLED
#error "Needs the HAL SPI module: uncomment #define HAL_SPI_MODULE_ENABLED in Core/Inc/stm32f4xx_hal_conf.h"
#endif

#define SX_REG_FIFO               0x00
#define SX_REG_OPMODE             0x01
#define SX_REG_FRF_MSB            0x06
#define SX_REG_LNA                0x0C
#define SX_REG_FIFO_ADDR_PTR      0x0D
#define SX_REG_FIFO_RX_BASE       0x0F
#define SX_REG_FIFO_RX_CURRENT    0x10
#define SX_REG_IRQ_FLAGS          0x12
#define SX_REG_RX_NB_BYTES        0x13
#define SX_REG_PKT_RSSI           0x1A
#define SX_REG_MODEM_CONFIG1      0x1D
#define SX_REG_MODEM_CONFIG2      0x1E
#define SX_REG_PREAMBLE_MSB       0x20
#define SX_REG_MODEM_CONFIG3      0x26
#define SX_REG_DETECT_OPTIMIZE    0x31
#define SX_REG_DETECTION_THRESH   0x37
#define SX_REG_SYNC_WORD          0x39
#define SX_REG_VERSION            0x42
#define SX_MODE_LORA_SLEEP        0x80
#define SX_MODE_LORA_RX_CONT      0x85
#define SX_IRQ_RX_DONE            0x40
#define SX_IRQ_CRC_ERROR          0x20

#define LORA_NSS_LOW()    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)
#define LORA_NSS_HIGH()   HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)

static void sx_write(uint8_t reg, uint8_t value)
{
  uint8_t tx[2] = { (uint8_t)(reg | 0x80), value };
  LORA_NSS_LOW();
  HAL_SPI_Transmit(&hspi1, tx, 2, 10);
  LORA_NSS_HIGH();
}

static uint8_t sx_read(uint8_t reg)
{
  uint8_t tx[2] = { (uint8_t)(reg & 0x7F), 0 };
  uint8_t rx[2] = { 0, 0 };
  LORA_NSS_LOW();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10);
  LORA_NSS_HIGH();
  return rx[1];
}

static void sx_read_burst(uint8_t reg, uint8_t *dst, uint8_t len)
{
  uint8_t addr = (uint8_t)(reg & 0x7F);
  LORA_NSS_LOW();
  HAL_SPI_Transmit(&hspi1, &addr, 1, 10);
  HAL_SPI_Receive(&hspi1, dst, len, 10);
  LORA_NSS_HIGH();
}

static HAL_StatusTypeDef lora_init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();

  g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &g);

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
  g.Pin = GPIO_PIN_4;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  HAL_GPIO_Init(GPIOA, &g);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  g.Pin = GPIO_PIN_0;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &g);

  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) return HAL_ERROR;

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  HAL_Delay(10);

  uint8_t version = sx_read(SX_REG_VERSION);
  dbg_printf("LoRa: SX127x version = 0x%02X (expect 0x12)\r\n", version);
  if (version != 0x12) return HAL_ERROR;

  sx_write(SX_REG_OPMODE, SX_MODE_LORA_SLEEP);
  HAL_Delay(10);

  uint32_t frf = (uint32_t)(((uint64_t)LORA_FREQ_HZ << 19) / 32000000ULL);
  sx_write(SX_REG_FRF_MSB,     (uint8_t)(frf >> 16));
  sx_write(SX_REG_FRF_MSB + 1, (uint8_t)(frf >> 8));
  sx_write(SX_REG_FRF_MSB + 2, (uint8_t)(frf));

  sx_write(SX_REG_LNA, 0x23);
  sx_write(SX_REG_MODEM_CONFIG1, (uint8_t)((LORA_BW_CODE << 4) | (LORA_CR_CODE << 1)));
  sx_write(SX_REG_MODEM_CONFIG2, (uint8_t)((LORA_SF << 4) | (LORA_PAYLOAD_CRC_ON ? 0x04 : 0x00)));
  sx_write(SX_REG_MODEM_CONFIG3, 0x04);
  sx_write(SX_REG_DETECT_OPTIMIZE, 0xC3);
  sx_write(SX_REG_DETECTION_THRESH, 0x0A);
  sx_write(SX_REG_PREAMBLE_MSB,     (uint8_t)(LORA_PREAMBLE_LEN >> 8));
  sx_write(SX_REG_PREAMBLE_MSB + 1, (uint8_t)(LORA_PREAMBLE_LEN));
  sx_write(SX_REG_SYNC_WORD, LORA_SYNC_WORD);
  sx_write(SX_REG_FIFO_RX_BASE, 0x00);
  sx_write(SX_REG_FIFO_ADDR_PTR, 0x00);
  sx_write(SX_REG_IRQ_FLAGS, 0xFF);
  sx_write(SX_REG_OPMODE, SX_MODE_LORA_RX_CONT);

  loraReady = 1;
  return HAL_OK;
}

static int16_t stick_offset_us(int32_t raw, uint8_t invert)
{
  int32_t o;
  if (raw >= 0) o = (raw * 500) / (int32_t)AXIS_RAW_MAX;
  else          o = -(((-raw) * 500) / (int32_t)(-AXIS_RAW_MIN));
  if (o > 500) o = 500;
  if (o < -500) o = -500;
  if (o < STICK_DEADBAND_US && o > -STICK_DEADBAND_US) o = 0;
  return (int16_t)(invert ? -o : o);
}

/* Non-blocking: HAL_OK only when a valid new packet was received and decoded into stickUs[] */
static HAL_StatusTypeDef lora_poll(void)
{
  static uint16_t lastSeq = 0;
  static uint8_t  haveSeq = 0;

  if (!loraReady) return HAL_TIMEOUT;

  uint8_t irq = sx_read(SX_REG_IRQ_FLAGS);
  if (!(irq & SX_IRQ_RX_DONE)) return HAL_TIMEOUT;
  sx_write(SX_REG_IRQ_FLAGS, 0xFF);

  if (irq & SX_IRQ_CRC_ERROR) { loraCrcErrCount++; return HAL_TIMEOUT; }

  uint8_t len = sx_read(SX_REG_RX_NB_BYTES);
  if (len != PKT_LEN) { loraCrcErrCount++; return HAL_TIMEOUT; }

  uint8_t buf[PKT_LEN];
  sx_write(SX_REG_FIFO_ADDR_PTR, sx_read(SX_REG_FIFO_RX_CURRENT));
  sx_read_burst(SX_REG_FIFO, buf, PKT_LEN);

  if (buf[0] != PKT_MAGIC_VALUE) { loraCrcErrCount++; return HAL_TIMEOUT; }

  uint16_t seq = (uint16_t)(buf[1] | (buf[2] << 8));
  if (haveSeq)
  {
    uint16_t gap = (uint16_t)(seq - lastSeq - 1);
    if (gap > 0 && gap < 1000) loraLostCount += gap;
  }
  lastSeq = seq;
  haveSeq = 1;

  stickUs[AX_LX] = stick_offset_us((int8_t)buf[3], AXIS_LX_INVERT);
  stickUs[AX_LY] = stick_offset_us((int8_t)buf[4], AXIS_LY_INVERT);
  stickUs[AX_RX] = stick_offset_us((int8_t)buf[5], AXIS_RX_INVERT);
  stickUs[AX_RY] = stick_offset_us((int8_t)buf[6], AXIS_RY_INVERT);

  loraRssiDbm = (int16_t)sx_read(SX_REG_PKT_RSSI) - 157;
  loraPktCount++;

  uint32_t now = HAL_GetTick();
  if (lastPktMs != 0)
  {
    uint32_t gapMs = now - lastPktMs;
    if (gapMs > loraMaxGapMs) loraMaxGapMs = gapMs;
  }
  lastPktMs = now;
  return HAL_OK;
}

/* ============================== reports ==================================== */

static void msp_totals(uint32_t *req, uint32_t *ok, uint32_t *fail)
{
  *req = *ok = *fail = 0;
  for (int i = OP_IMU; i <= OP_ANALOG; i++)
  {
    *req += opStat[i].req; *ok += opStat[i].ok; *fail += opStat[i].fail;
  }
}

static uint32_t op_avg_us(OpId id)
{
  return opStat[id].req ? (uint32_t)(opStat[id].sumUs / opStat[id].req) : 0;
}

static void print_line(void)
{
  uint32_t req, ok, fail;
  msp_totals(&req, &ok, &fail);
  dbg_printf("[%lus] loop avg=%lu max=%lu us over=%lu | msp ok=%lu fail=%lu | lora pkt=%lu lost=%lu rssi=%d | sd rows=%lu st=%d\r\n",
             (unsigned long)(benchElapsedMs / 1000), (unsigned long)op_avg_us(OP_LOOP), (unsigned long)opStat[OP_LOOP].maxUs,
             (unsigned long)loopOverrunCount, (unsigned long)ok, (unsigned long)fail,
             (unsigned long)loraPktCount, (unsigned long)loraLostCount, (int)loraRssiDbm,
             (unsigned long)sdRowsPushed, (int)sdLogStatus);
}

/* Report output: goes to the SD card file (when open) and to the debug UART (if BENCH_UART_ENABLE) */
static FIL rep_file;
static uint8_t rep_open = 0;

static void rep_printf(const char *fmt, ...)
{
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
#if BENCH_UART_ENABLE
  HAL_UART_Transmit(&huart6, (uint8_t *)buf, (uint16_t)n, 50);
#endif
  if (rep_open) { UINT bw; f_write(&rep_file, buf, (UINT)n, &bw); }
}

/* Opens REPnnnn.TXT named after the LOGnnnn.CSV just closed. Only at the end of the run (benchDone). */
static void rep_begin(void)
{
#if SD_LOG_ENABLE && REPORT_TO_SD
  if (!benchDone) return;
  char name[16];
  const char *ln = Logger_FileName();
  if (strlen(ln) == 12) { memcpy(name, ln, 13); memcpy(name, "REP", 3); memcpy(&name[9], "TXT", 3); }
  else                  { strcpy(name, "REPORT.TXT"); }
  if (f_open(&rep_file, name, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK) rep_open = 1;
#endif
}

static void rep_end(void)
{
  if (rep_open) { f_close(&rep_file); rep_open = 0; }
}

/* Table is CSV so it can be pasted straight into Python / Excel */
static void print_full_report(void)
{
  uint32_t req, ok, fail;
  msp_totals(&req, &ok, &fail);
  rep_begin();

  rep_printf("\r\n===== BENCH REPORT: %lu s, %lu loops =====\r\n", (unsigned long)(benchElapsedMs / 1000), (unsigned long)loopCount);
  rep_printf("op,req,ok,fail,timeouts,avg_us,max_us\r\n");
  for (int i = 0; i < OP_COUNT; i++)
  {
    rep_printf("%s,%lu,%lu,%lu,%lu,%lu,%lu\r\n", opName[i],
               (unsigned long)opStat[i].req, (unsigned long)opStat[i].ok, (unsigned long)opStat[i].fail,
               (unsigned long)opStat[i].timeouts, (unsigned long)op_avg_us((OpId)i), (unsigned long)opStat[i].maxUs);
  }
  uint32_t succ100 = req ? (uint32_t)(((uint64_t)ok * 10000ULL) / req) : 0;
  rep_printf("MSP total: req=%lu ok=%lu fail=%lu success=%lu.%02lu%%\r\n",
             (unsigned long)req, (unsigned long)ok, (unsigned long)fail, (unsigned long)(succ100 / 100), (unsigned long)(succ100 % 100));
  rep_printf("Loop: overruns=%lu (>%d ms)  rcEchoMismatch=%lu  fcArmed=%u (must be 0)\r\n",
             (unsigned long)loopOverrunCount, LOOP_PERIOD_MS, (unsigned long)fcRcMismatchCount, (unsigned)fcArmed);

  uint32_t tot = loraPktCount + loraLostCount;
  uint32_t loss100 = tot ? (uint32_t)(((uint64_t)loraLostCount * 10000ULL) / tot) : 0;
  rep_printf("LoRa: pkts=%lu lost=%lu crc/len err=%lu loss=%lu.%02lu%% rssi=%d dBm maxGap=%lu ms\r\n",
             (unsigned long)loraPktCount, (unsigned long)loraLostCount, (unsigned long)loraCrcErrCount,
             (unsigned long)(loss100 / 100), (unsigned long)(loss100 % 100), (int)loraRssiDbm, (unsigned long)loraMaxGapMs);
  rep_printf("SD: pushed=%lu (expect ~%lu) dropped=%lu errors=%lu bytes=%lu status=%d\r\n",
             (unsigned long)logger_stats.records_pushed, (unsigned long)((benchElapsedMs / 1000) * (1000 / LOOP_PERIOD_MS)),
             (unsigned long)logger_stats.records_dropped, (unsigned long)logger_stats.errors,
             (unsigned long)logger_stats.bytes_written, (int)sdLogStatus);
  rep_printf("SD: ringHigh=%lu/8192 B  maxPush=%lu us  maxWrite=%lu ms  maxSync=%lu ms  lastRes=%d\r\n",
             (unsigned long)logger_stats.ring_high_water, (unsigned long)logger_stats.max_push_us,
             (unsigned long)logger_stats.max_write_ms, (unsigned long)logger_stats.max_sync_ms, (int)logger_stats.last_res);
  rep_printf("FC Vbat=%u.%uV\r\n", (unsigned)(fcVbatDeci / 10), (unsigned)(fcVbatDeci % 10));
  rep_printf("===== END REPORT =====\r\n");
  rep_end();
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_SPI2_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */

  /* cycle counter for microsecond timing */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* scope pin */
  {
    GPIO_InitTypeDef s = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    s.Pin = SCOPE_PIN;
    s.Mode = GPIO_MODE_OUTPUT_PP;
    s.Pull = GPIO_NOPULL;
    s.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(SCOPE_PORT, &s);
    SCOPE_LOW();
  }

  dbg_printf("\r\n--- BENCH BUILD (disarmed, props off) ---\r\n");

  if (lora_init() == HAL_OK) dbg_printf("LoRa OK\r\n");
  else                       dbg_printf("LoRa FAILED\r\n");

#if SD_LOG_ENABLE
  sdLogStatus = Logger_Init();
  dbg_printf("SD init status=%d\r\n", (int)sdLogStatus);
#endif

  HAL_Delay(3000);   /* let the FC boot */

  {
    MspResponse r;
    msp_send_request(&huart1, MSP_API_VERSION, NULL, 0);
    if (msp_read_response(&huart1, &r, 500) == HAL_OK && r.direction == '>') dbg_printf("MSP handshake OK\r\n");
    else                                                                   dbg_printf("MSP handshake FAILED\r\n");
  }

#if SD_LOG_ENABLE
  if (sdLogStatus == LOG_OK)   /* adjust if your enum uses a different name for success */
  {
    sdLogStatus = Logger_NewFile();
    dbg_printf("SD log file: %s status=%d\r\n", Logger_FileName(), (int)sdLogStatus);
  }
#endif

  bench_stats_reset();
  uint32_t benchStartMs = HAL_GetTick();
  uint32_t lastReportMs = benchStartMs;

  /* USER CODE END 2 */

  while (1)
  {
    uint32_t loopStartTick = HAL_GetTick();
    uint32_t loopStartCyc  = cyc_now();
    SCOPE_HIGH();
    loopCount++;

    /* ---- 1. LoRa ---- */
    {
      uint32_t t0 = cyc_now();
      lora_poll();
      op_record(OP_LORA, HAL_OK, us_since(t0));
    }
    pilotLinkAlive = (lastPktMs != 0) && ((HAL_GetTick() - lastPktMs) <= PILOT_TIMEOUT_MS);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, pilotLinkAlive ? GPIO_PIN_SET : GPIO_PIN_RESET);   /* yellow LED = LoRa link alive */

    /* ---- 2. Build what we send to the FC: live roll/pitch/yaw, throttle and ARM forced safe ---- */
    if (pilotLinkAlive)
    {
      txCh[0] = (uint16_t)(1500 + stickUs[AX_RX]);   /* roll  */
      txCh[1] = (uint16_t)(1500 + stickUs[AX_RY]);   /* pitch */
      txCh[3] = (uint16_t)(1500 + stickUs[AX_LX]);   /* yaw   */
    }
    else
    {
      txCh[0] = 1500; txCh[1] = 1500; txCh[3] = 1500;
    }
    txCh[2] = 1000;   /* throttle: always minimum */
    txCh[4] = 1000;   /* ARM: always low */
    txCh[5] = 1000; txCh[6] = 1000; txCh[7] = 1000;

    /* ---- 3. MSP reads (same set as the flight loop) ---- */
    {
      MspResponse r;

      if (msp_query(OP_IMU, MSP_RAW_IMU, 18, &r) == HAL_OK)
      {
        accXDbg = (int16_t)(r.payload[0] | (r.payload[1] << 8));
        accYDbg = (int16_t)(r.payload[2] | (r.payload[3] << 8));
        accZDbg = (int16_t)(r.payload[4] | (r.payload[5] << 8));
        gyroX   = (int16_t)(r.payload[6] | (r.payload[7] << 8));
        gyroY   = (int16_t)(r.payload[8] | (r.payload[9] << 8));
        gyroZ   = (int16_t)(r.payload[10] | (r.payload[11] << 8));
      }

      if (msp_query(OP_ATT, MSP_ATTITUDE, 6, &r) == HAL_OK)
      {
        attRoll  = (int16_t)(r.payload[0] | (r.payload[1] << 8));
        attPitch = (int16_t)(r.payload[2] | (r.payload[3] << 8));
        attYaw   = (int16_t)(r.payload[4] | (r.payload[5] << 8));
      }

      if (msp_query(OP_MOTOR, MSP_MOTOR, 8, &r) == HAL_OK)
      {
        for (uint8_t i = 0; i < 4; i++) motorOut[i] = (uint16_t)(r.payload[i * 2] | (r.payload[i * 2 + 1] << 8));
      }

      if ((loopCount % EXTRA_POLL_EVERY_N_LOOPS) == 0)
      {
        switch ((loopCount / EXTRA_POLL_EVERY_N_LOOPS) % 3)
        {
          case 0:
            if (msp_query(OP_STATUS, MSP_STATUS, 10, &r) == HAL_OK)
            {
              uint32_t flags = (uint32_t)r.payload[6] | ((uint32_t)r.payload[7] << 8) |
                               ((uint32_t)r.payload[8] << 16) | ((uint32_t)r.payload[9] << 24);
              fcArmed = (uint8_t)(flags & 1u);
            }
            break;
          case 1:
            if (msp_query(OP_RCECHO, MSP_RC, RC_CHANNEL_COUNT * 2, &r) == HAL_OK)
            {
              uint8_t mismatch = 0;
              for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++)
              {
                fcRc[i] = (uint16_t)(r.payload[i * 2] | (r.payload[i * 2 + 1] << 8));
                int32_t d = (int32_t)fcRc[i] - (int32_t)txCh[i];
                if (d < 0) d = -d;
                if (d > 3) mismatch = 1;
              }
              if (mismatch) fcRcMismatchCount++;
            }
            break;
          default:
            if (msp_query(OP_ANALOG, MSP_ANALOG, 7, &r) == HAL_OK) fcVbatDeci = r.payload[0];
            break;
        }
      }
    }

    /* ---- 4. MSP write ---- */
    msp_send_rc(txCh);

    /* ---- 5. SD log ---- */
#if SD_LOG_ENABLE
    {
      uint32_t t0 = cyc_now();
      if (!benchDone && Logger_GetState() == LOGGER_RUNNING)
      {
        memset(&g_log, 0, sizeof(g_log));
        g_log.t_ms     = HAL_GetTick();
        g_log.thr_tx   = txCh[2];
        g_log.arm_tx   = 0;
        g_log.fc_armed = fcArmed;
        g_log.link_ok  = pilotLinkAlive;
        g_log.tx_roll  = txCh[0];
        g_log.tx_pitch = txCh[1];
        g_log.tx_yaw   = txCh[3];
        g_log.att_roll  = attRoll;
        g_log.att_pitch = attPitch;
        g_log.att_yaw   = attYaw;
        g_log.acc_x_lp  = accXDbg;
        g_log.acc_y_lp  = accYDbg;
        g_log.gyro_roll  = gyroX;
        g_log.gyro_pitch = gyroY;
        g_log.loop_ms    = (uint16_t)(loopWorkUs / 1000U);   /* previous loop's work time */
        /* Fill more columns with real data so rows are about as long as in flight (zeros make shorter rows = lighter SD load) */
        g_log.pilot_roll  = txCh[0];
        g_log.pilot_pitch = txCh[1];
        g_log.delta_roll  = attRoll;
        g_log.delta_pitch = attPitch;
        g_log.acc_dx      = accXDbg;
        g_log.acc_dy      = accYDbg;
        Logger_Push(&g_log);   /* if your Push returns a status / drop count, count it here */
        sdRowsPushed++;
      }
      Logger_Service();
      op_record(OP_SD, HAL_OK, us_since(t0));
    }
#endif

    /* ---- loop timing (before any printing) ---- */
    loopWorkUs = us_since(loopStartCyc);
    op_record(OP_LOOP, HAL_OK, loopWorkUs);
    if (loopWorkUs > (LOOP_PERIOD_MS * 1000U)) loopOverrunCount++;
    SCOPE_LOW();

    /* ---- end of bench run / reporting (deliberately outside the timed section) ---- */
    benchElapsedMs = HAL_GetTick() - benchStartMs;
    if (!benchDone && benchElapsedMs >= (BENCH_DURATION_S * 1000UL))
    {
      benchDone = 1;
#if SD_LOG_ENABLE
      sdLogStatus = Logger_Close();
#endif
      print_full_report();
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   /* red LED on = run finished, log + report are on the card */
    }
    else if (reportNow)
    {
      reportNow = 0;
      print_full_report();
    }
    else if ((HAL_GetTick() - lastReportMs) >= REPORT_EVERY_MS)
    {
      lastReportMs = HAL_GetTick();
      print_line();
    }

    /* ---- pace to 50 Hz ---- */
    while ((HAL_GetTick() - loopStartTick) < LOOP_PERIOD_MS) { }
  }
}

/* ======================= CubeMX-generated init (unchanged) ================== */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void MX_SPI2_Init(void)
{
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK) Error_Handler();
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
  /* USER CODE BEGIN USART1_Init 2 */
  {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  /* USER CODE END USART1_Init 2 */
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = SD_CD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SD_CD_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_SET);
  while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { }
#endif
