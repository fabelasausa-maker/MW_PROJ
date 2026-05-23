#include "app/app_cmd.h"
#include "drv/drv_stepper.h"
#include "main.h"
#include "tim.h"
#include "dma.h"
#include "usart.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

typedef enum {
  RX_WAIT_SOF0 = 0u,
  RX_WAIT_SOF1,
  RX_WAIT_ADDR,
  RX_WAIT_CMD,
  RX_WAIT_SEQ,
  RX_WAIT_LEN,
  RX_WAIT_PAYLOAD,
  RX_WAIT_CRC_LO,
  RX_WAIT_CRC_HI
} rx_state_t;

#define RS485_RX_FRAME_GAP_MS   4u
#define RS485_TX_DMA_TIMEOUT_MS 50u
#define RS485_RESPONSE_DELAY_US 3000u
#define RS485_RESPONSE_DELAY_MS 3u
#define RS485_TX_Q_DEPTH        4u
#define RS485_DUP_CACHE_TTL_MS  3000u

#define CMD_DIAG_ERR_SOF      0x0101u
#define CMD_DIAG_ERR_LEN      0x0102u
#define CMD_DIAG_ERR_CRC      0x0103u
#define CMD_DIAG_ERR_GAP      0x0104u
#define CMD_DIAG_ERR_UART     0x0105u
#define CMD_DIAG_ERR_DUP      0x0106u

typedef struct {
  uint16_t len;
  uint32_t due_ms;
  uint8_t buf[RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD];
} rs485_tx_frame_t;

static rx_state_t s_rx_state = RX_WAIT_SOF0;
static uint8_t s_rx_addr = 0u;
static uint8_t s_rx_cmd = 0u;
static uint8_t s_rx_seq = 0u;
static uint8_t s_rx_len = 0u;
static uint8_t s_rx_idx = 0u;
static uint8_t s_rx_payload[RS485M_MAX_PAYLOAD];
static uint8_t s_rx_crc_lo = 0u;
static uint32_t s_rx_last_tick_ms = 0u;

#define UART3_RX_RING_SZ 256u
static uint8_t s_uart3_rx_ring[UART3_RX_RING_SZ];
static volatile uint16_t s_uart3_rx_head = 0u;
static volatile uint16_t s_uart3_rx_tail = 0u;
static volatile uint8_t s_uart3_rx_overflow = 0u;
static volatile uint8_t s_uart3_rx_error = 0u;

static rs485_diag_t s_diag = {0};
static diag_last_error_t s_last_error = {0};

static uint8_t s_rs485_tx_dma_buf[RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD];
static volatile uint8_t s_rs485_tx_dma_busy = 0u;
static volatile uint8_t s_rs485_tx_dma_done = 0u;
static volatile uint8_t s_rs485_tx_dma_error = 0u;
static uint32_t s_rs485_tx_dma_start_ms = 0u;
static rs485_tx_frame_t s_tx_q[RS485_TX_Q_DEPTH];
static uint8_t s_tx_q_head = 0u;
static uint8_t s_tx_q_tail = 0u;
static uint8_t s_tx_q_count = 0u;

static struct {
  uint8_t valid;
  uint32_t tick_ms;
  uint8_t addr;
  uint8_t cmd;
  uint8_t seq;
  uint8_t len;
  uint16_t payload_crc;
  uint16_t rsp_len;
  uint8_t rsp[RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD];
} s_dup_cache;

static struct {
  uint8_t valid;
  uint8_t addr;
  uint8_t cmd;
  uint8_t seq;
  uint8_t len;
  uint16_t payload_crc;
  uint8_t payload[RS485M_MAX_PAYLOAD];
} s_current_req;
static uint8_t s_busy_reason_override = RS485M_BUSY_NONE;

static void cmd_uart3_clear_error_flags(void);
static void rs485_tx_task(void);
static int32_t rd_i32_le(const uint8_t *src);

static inline void rs485_de_write_fast(uint8_t tx_en)
{
  RS485_REDE_GPIO_Port->BSRR = tx_en ? (uint32_t)RS485_REDE_Pin : ((uint32_t)RS485_REDE_Pin << 16u);
}

static void rs485_dma_tx_cplt(DMA_HandleTypeDef *hdma)
{
  UART_HandleTypeDef *huart;

  if (hdma == NULL) return;
  huart = (UART_HandleTypeDef*)hdma->Parent;
  if (huart != NULL && huart->Instance != NULL) {
    CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAT);
  }
  s_rs485_tx_dma_done = 1u;
  s_rs485_tx_dma_busy = 0u;
}

static void rs485_dma_tx_error(DMA_HandleTypeDef *hdma)
{
  UART_HandleTypeDef *huart;

  if (hdma == NULL) return;
  huart = (UART_HandleTypeDef*)hdma->Parent;
  if (huart != NULL && huart->Instance != NULL) {
    CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAT);
  }
  s_rs485_tx_dma_error = 1u;
  s_rs485_tx_dma_busy = 0u;
}

static HAL_StatusTypeDef rs485_uart3_tx_start_dma(const uint8_t *buf, uint16_t len)
{
  DMA_HandleTypeDef *hdma;
  HAL_StatusTypeDef st;

  if (buf == NULL || len == 0u || len > sizeof(s_rs485_tx_dma_buf)) return HAL_ERROR;
  hdma = huart3.hdmatx;
  if (hdma == NULL || huart3.Instance == NULL) return HAL_ERROR;

  memcpy(s_rs485_tx_dma_buf, buf, len);
  s_rs485_tx_dma_done = 0u;
  s_rs485_tx_dma_error = 0u;
  s_rs485_tx_dma_busy = 1u;

  hdma->XferCpltCallback = rs485_dma_tx_cplt;
  hdma->XferErrorCallback = rs485_dma_tx_error;
  hdma->XferHalfCpltCallback = NULL;
  hdma->XferAbortCallback = NULL;

  st = HAL_DMA_Start_IT(hdma,
                        (uint32_t)(uintptr_t)s_rs485_tx_dma_buf,
                        (uint32_t)(uintptr_t)&huart3.Instance->DR,
                        (uint32_t)len);
  if (st != HAL_OK) {
    s_rs485_tx_dma_busy = 0u;
    s_rs485_tx_dma_error = 1u;
    return st;
  }

  SET_BIT(huart3.Instance->CR3, USART_CR3_DMAT);
  return HAL_OK;
}

static void parser_reset(void)
{
  s_rx_state = RX_WAIT_SOF0;
  s_rx_addr = 0u;
  s_rx_cmd = 0u;
  s_rx_seq = 0u;
  s_rx_len = 0u;
  s_rx_idx = 0u;
  s_rx_crc_lo = 0u;
}

static void diag_note_error(uint16_t code, uint8_t addr, uint8_t d0, uint8_t d1)
{
  s_last_error.tick_ms = HAL_GetTick();
  s_last_error.code = code;
  s_last_error.addr = addr;
  s_last_error.data0 = d0;
  s_last_error.data1 = d1;
}

static void rs485_tx_dma_force_recover(uint8_t err_tag)
{
  /* TX DMA 忙标志异常卡住时，强制恢复到接收状态，避免从板主循环死等。 */
  if (huart3.Instance != NULL) {
    CLEAR_BIT(huart3.Instance->CR3, USART_CR3_DMAT);
  }

  if (huart3.hdmatx != NULL) {
    (void)HAL_DMA_Abort(huart3.hdmatx);
  }

  s_rs485_tx_dma_busy = 0u;
  s_rs485_tx_dma_done = 0u;
  s_rs485_tx_dma_error = 1u;
  diag_note_error(CMD_DIAG_ERR_UART, Motor_GetState()->node_id, err_tag, 0u);

  rs485_de_write_fast(0u);
  cmd_uart3_clear_error_flags();
}

static void uart3_rx_ring_reset_unsafe(void)
{
  s_uart3_rx_head = 0u;
  s_uart3_rx_tail = 0u;
  s_uart3_rx_overflow = 0u;
  s_uart3_rx_error = 0u;
}

static void cmd_uart3_clear_error_flags(void)
{
  if (huart3.Instance != NULL) {
    volatile uint32_t sr = huart3.Instance->SR;
    volatile uint32_t dr = huart3.Instance->DR;
    (void)sr;
    (void)dr;
  }
}

static void uart3_rx_ring_reset_protected(void)
{
  HAL_NVIC_DisableIRQ(USART3_IRQn);
  __DMB();
  cmd_uart3_clear_error_flags();
  uart3_rx_ring_reset_unsafe();
  parser_reset();
  s_rx_last_tick_ms = HAL_GetTick();
  __DMB();
  HAL_NVIC_EnableIRQ(USART3_IRQn);
}

static void uart3_rx_push_byte(uint8_t ch)
{
  uint16_t next = (uint16_t)((s_uart3_rx_head + 1u) % UART3_RX_RING_SZ);
  if (next == s_uart3_rx_tail) {
    s_uart3_rx_overflow = 1u;
    return;
  }
  s_uart3_rx_ring[s_uart3_rx_head] = ch;
  s_uart3_rx_head = next;
}

static uint8_t uart3_rx_pop_byte(uint8_t *ch_out)
{
  if (ch_out == NULL) return 0u;
  if (s_uart3_rx_head == s_uart3_rx_tail) return 0u;
  *ch_out = s_uart3_rx_ring[s_uart3_rx_tail];
  s_uart3_rx_tail = (uint16_t)((s_uart3_rx_tail + 1u) % UART3_RX_RING_SZ);
  return 1u;
}

static void rs485_turnaround_delay_us(uint16_t us)
{
  uint32_t start;
  if (htim3.Instance == NULL || us == 0u) return;
  __HAL_TIM_ENABLE(&htim3);
  start = __HAL_TIM_GET_COUNTER(&htim3);
  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim3) - start) < us) {
  }
}

static uint16_t crc16_modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFu;
  uint16_t i;
  uint8_t j;

  for (i = 0u; i < len; ++i) {
    crc ^= data[i];
    for (j = 0u; j < 8u; ++j) {
      if ((crc & 1u) != 0u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      else                  crc = (uint16_t)(crc >> 1);
    }
  }
  return crc;
}

static void rs485_tx_q_pop(void)
{
  if (s_tx_q_count == 0u) return;
  s_tx_q_head = (uint8_t)((s_tx_q_head + 1u) % RS485_TX_Q_DEPTH);
  s_tx_q_count--;
}

static int rs485_tx_enqueue(const uint8_t *buf, uint16_t len, uint32_t delay_ms)
{
  uint8_t tail;

  if (buf == NULL || len == 0u || len > sizeof(s_tx_q[0].buf)) return -1;
  if (s_tx_q_count >= RS485_TX_Q_DEPTH) {
    s_diag.tx_busy++;
    diag_note_error(CMD_DIAG_ERR_UART, Motor_GetState()->node_id, 0xE5u, 0u);
    return -2;
  }

  tail = s_tx_q_tail;
  s_tx_q[tail].len = len;
  s_tx_q[tail].due_ms = HAL_GetTick() + delay_ms;
  memcpy(s_tx_q[tail].buf, buf, len);
  s_tx_q_tail = (uint8_t)((tail + 1u) % RS485_TX_Q_DEPTH);
  s_tx_q_count++;
  return 0;
}

static int rs485_tx_start_frame(const uint8_t *buf, uint16_t len)
{
  if (buf == NULL || len == 0u) return -1;
  if (huart3.hdmatx == NULL) {
    diag_note_error(CMD_DIAG_ERR_UART, Motor_GetState()->node_id, 0xE1u, 0u);
    return -1;
  }

  rs485_de_write_fast(1u);
  rs485_turnaround_delay_us(20u);

  if (rs485_uart3_tx_start_dma(buf, len) != HAL_OK) {
    diag_note_error(CMD_DIAG_ERR_UART, Motor_GetState()->node_id, 0xE2u, 0u);
    rs485_turnaround_delay_us(20u);
    rs485_de_write_fast(0u);
    return -1;
  }

  s_rs485_tx_dma_start_ms = HAL_GetTick();
  return 0;
}

static void rs485_tx_task(void)
{
  uint32_t now = HAL_GetTick();

  if (s_rs485_tx_dma_busy != 0u) {
    if ((uint32_t)(now - s_rs485_tx_dma_start_ms) >= RS485_TX_DMA_TIMEOUT_MS) {
      rs485_tx_dma_force_recover(0xE0u);
      rs485_tx_q_pop();
    }
    return;
  }

  if (s_rs485_tx_dma_done != 0u || s_rs485_tx_dma_error != 0u) {
    if (s_rs485_tx_dma_error != 0u ||
        __HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) != RESET ||
        (uint32_t)(now - s_rs485_tx_dma_start_ms) >= RS485_TX_DMA_TIMEOUT_MS) {
      if (s_rs485_tx_dma_error == 0u) {
        s_diag.tx_frames++;
      } else {
        diag_note_error(CMD_DIAG_ERR_UART, Motor_GetState()->node_id, 0xE4u, 0u);
      }
      rs485_turnaround_delay_us(20u);
      rs485_de_write_fast(0u);
      s_rs485_tx_dma_done = 0u;
      s_rs485_tx_dma_error = 0u;
      rs485_tx_q_pop();
    }
    return;
  }

  if (s_tx_q_count == 0u) return;
  if ((int32_t)(now - s_tx_q[s_tx_q_head].due_ms) < 0) return;
  if (rs485_tx_start_frame(s_tx_q[s_tx_q_head].buf, s_tx_q[s_tx_q_head].len) != 0) {
    rs485_tx_q_pop();
  }
}

static void rs485_send_raw(const uint8_t *buf, uint16_t len)
{
  if (rs485_tx_enqueue(buf, len, RS485_RESPONSE_DELAY_MS) == 0) {
    rs485_tx_task();
  }
}

static uint8_t rs485_dup_cache_valid(uint32_t now)
{
  if (s_dup_cache.valid == 0u) return 0u;
  return ((uint32_t)(now - s_dup_cache.tick_ms) <= RS485_DUP_CACHE_TTL_MS) ? 1u : 0u;
}

static uint8_t current_busy_reason(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  const motor_state_t *m = Motor_GetState();
  int32_t target;

  if (m == NULL) return RS485M_BUSY_NOT_READY;

  switch (m->state) {
    case MOTOR_STATE_MOVE:
      if (cmd == RS485M_CMD_MOVE_ABS && len == RS485M_REQ_LEN_I32 && payload != NULL) {
        target = rd_i32_le(payload);
        return (m->motion_target_steps == target) ? RS485M_BUSY_SAME_TARGET : RS485M_BUSY_OTHER_TARGET;
      }
      return RS485M_BUSY_OTHER_TARGET;

    case MOTOR_STATE_HOMING:
      return RS485M_BUSY_HOMING;

    case MOTOR_STATE_SHAKE:
      return RS485M_BUSY_SHAKING;

    case MOTOR_STATE_CONTINUOUS:
      return RS485M_BUSY_CONTINUOUS;

    case MOTOR_STATE_DISABLED:
    case MOTOR_STATE_FAULT:
      return RS485M_BUSY_NOT_READY;

    case MOTOR_STATE_IDLE:
    default:
      return RS485M_BUSY_OTHER_TARGET;
  }
}

static void set_busy_reason_for_result(rs485m_result_t result, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  if (result == RS485M_RES_BUSY) {
    s_busy_reason_override = current_busy_reason(cmd, payload, len);
  } else {
    s_busy_reason_override = RS485M_BUSY_NONE;
  }
}

static void wr_u32_le(uint8_t *dst, uint32_t v)
{
  dst[0] = (uint8_t)(v & 0xFFu);
  dst[1] = (uint8_t)((v >> 8) & 0xFFu);
  dst[2] = (uint8_t)((v >> 16) & 0xFFu);
  dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void wr_u16_le(uint8_t *dst, uint16_t v)
{
  dst[0] = (uint8_t)(v & 0xFFu);
  dst[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint32_t rd_u32_le(const uint8_t *src)
{
  return ((uint32_t)src[0]) |
         ((uint32_t)src[1] << 8) |
         ((uint32_t)src[2] << 16) |
         ((uint32_t)src[3] << 24);
}

static int32_t rd_i32_le(const uint8_t *src)
{
  return (int32_t)rd_u32_le(src);
}

static int decode_micro_payload(uint8_t raw_value)
{
  switch (raw_value) {
    /* 当前板级只引出了 TMC2225 的 MS1/MS2，两根线只支持真实微步值 4/8/16/32。 */
    case 4u:
    case 8u:
    case 16u:
    case 32u:
      return (int)raw_value;
    default:
      return -1;
  }
}

static uint8_t make_status_flags(const motor_state_t *m)
{
  uint8_t flags = 0u;

  if (m == NULL) return 0u;
  /* flags 主要给主板快速判断布尔状态，
     具体数值字段放在后面的 payload 中。 */
  if (m->enabled) flags |= RS485M_FLAG_ENABLED;
  if (m->dir) flags |= RS485M_FLAG_DIR;
  if (m->homed) flags |= RS485M_FLAG_HOMED;
  if (m->teach_mode) flags |= RS485M_FLAG_TEACH_MODE;
  if (m->zero_active) flags |= RS485M_FLAG_ZERO_ACTIVE;
  if (m->zero_raw) flags |= RS485M_FLAG_ZERO_RAW;
  if (m->encoder_valid) flags |= RS485M_FLAG_ENCODER_VALID;
  if (m->encoder_ref_valid) flags |= RS485M_FLAG_ENCODER_REF_VALID;
  return flags;
}

static void encode_status_payload(uint8_t *payload, uint8_t *len, rs485m_result_t result)
{
  const motor_state_t *m = Motor_GetState();
  uint8_t flags = make_status_flags(m);

  /* 状态包布局固定，主板靠偏移量解析。
     ext[4] 当前专门留给失步等级、修正百分比和误差计数。 */
  payload[RS485M_STATUS_OFF_RESULT] = (uint8_t)result;
  payload[RS485M_STATUS_OFF_STATE] = m->state;
  payload[RS485M_STATUS_OFF_FLAGS] = flags;
  payload[RS485M_STATUS_OFF_WARN] = m->warn;
  payload[RS485M_STATUS_OFF_MICRO] = m->micro;
  payload[RS485M_STATUS_OFF_FAULT] = m->fault;
  payload[RS485M_STATUS_OFF_ENCODER_STATUS] = m->encoder_status;
  payload[RS485M_STATUS_OFF_EXT + 0u] = m->slip_level;
  payload[RS485M_STATUS_OFF_EXT + 1u] = m->slip_correction_pct;
  wr_u16_le(&payload[RS485M_STATUS_OFF_EXT + 2u], m->slip_error_counts);
  wr_u16_le(&payload[RS485M_STATUS_OFF_ENCODER_RAW_ANGLE], m->encoder_raw_angle);
  wr_u32_le(&payload[RS485M_STATUS_OFF_POSITION_STEPS], (uint32_t)m->position_steps);
  wr_u32_le(&payload[RS485M_STATUS_OFF_CURRENT_FREQ_HZ], m->current_freq_hz);
  wr_u32_le(&payload[RS485M_STATUS_OFF_TARGET_FREQ_HZ], m->target_freq_hz);
  wr_u32_le(&payload[RS485M_STATUS_OFF_MOVE_REMAINING], m->move_remaining_steps);
  wr_u32_le(&payload[RS485M_STATUS_OFF_LAST_DONE_STEPS], m->last_done_steps);
  wr_u32_le(&payload[RS485M_STATUS_OFF_ENCODER_TOTAL], (uint32_t)m->encoder_total_counts);
  wr_u32_le(&payload[RS485M_STATUS_OFF_ENCODER_RELATIVE], (uint32_t)m->encoder_relative_counts);
  wr_u32_le(&payload[RS485M_STATUS_OFF_MANUAL_STEPS_EST], (uint32_t)m->manual_steps_est);
  payload[RS485M_STATUS_OFF_SLIP_DETECT_ENABLED] = m->slip_detect_enabled;
  wr_u32_le(&payload[RS485M_STATUS_OFF_ACTIVE_MOTION_ID], m->active_motion_id);
  wr_u32_le(&payload[RS485M_STATUS_OFF_DONE_MOTION_ID], m->done_motion_id);
  wr_u32_le(&payload[RS485M_STATUS_OFF_MOTION_TARGET_STEPS], (uint32_t)m->motion_target_steps);
  payload[RS485M_STATUS_OFF_ACTIVE_MOTION_CMD] = m->active_motion_cmd;
  payload[RS485M_STATUS_OFF_BUSY_REASON] =
      (s_busy_reason_override != RS485M_BUSY_NONE) ? s_busy_reason_override : m->busy_reason;
  s_busy_reason_override = RS485M_BUSY_NONE;
  *len = RS485M_STATUS_PAYLOAD_LEN;
}

static void encode_last_error(uint8_t *payload, uint16_t *off, const diag_last_error_t *e)
{
  if (payload == NULL || off == NULL || e == NULL) return;
  wr_u32_le(&payload[*off], e->tick_ms); *off += 4u;
  wr_u16_le(&payload[*off], e->code); *off += 2u;
  payload[*off] = e->addr; (*off)++;
  payload[*off] = e->data0; (*off)++;
  payload[*off] = e->data1; (*off)++;
}

static void encode_diag_payload(uint8_t *payload, uint8_t *len, rs485m_result_t result)
{
  const rs485_diag_t *d = CMD_GetDiag();
  const motor_diag_t *m = Motor_GetDiag();
  const diag_last_error_t *comm_last = CMD_GetLastError();
  const diag_last_error_t *motor_last = Motor_GetLastError();
  uint16_t off = 0u;
  uint8_t i;
  const uint32_t *p32;

  payload[off++] = (uint8_t)result;

  p32 = (const uint32_t*)d;
  for (i = 0u; i < (uint8_t)(sizeof(rs485_diag_t) / sizeof(uint32_t)); ++i) {
    wr_u32_le(&payload[off], p32[i]);
    off += 4u;
  }

  p32 = (const uint32_t*)m;
  for (i = 0u; i < (uint8_t)(sizeof(motor_diag_t) / sizeof(uint32_t)); ++i) {
    wr_u32_le(&payload[off], p32[i]);
    off += 4u;
  }

  encode_last_error(payload, &off, comm_last);
  encode_last_error(payload, &off, motor_last);
  if (off < RS485M_MAX_PAYLOAD) {
    payload[off++] = Motor_GetHomePhase();
  }
  *len = (uint8_t)off;
}

static void encode_cfg_payload(uint8_t *payload, uint8_t *len, rs485m_result_t result)
{
  const motor_persist_cfg_t *cfg = Motor_GetPersistCfg();

  /* 配置包布局必须和主板 parse_cfg_payload 的读取顺序保持一致。 */
  payload[RS485M_CFG_OFF_RESULT] = (uint8_t)result;
  if (cfg == NULL) {
    *len = 1u;
    return;
  }

  payload[RS485M_CFG_OFF_LOADED_FROM_FLASH] = cfg->loaded_from_flash;
  payload[RS485M_CFG_OFF_DIRTY] = cfg->dirty;
  payload[RS485M_CFG_OFF_DIR] = cfg->dir;
  payload[RS485M_CFG_OFF_MICRO] = cfg->micro;
  payload[RS485M_CFG_OFF_SLIP_DETECT_ENABLED] = cfg->slip_detect_enabled;
  wr_u32_le(&payload[RS485M_CFG_OFF_CRUISE_HZ], cfg->cruise_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_START_HZ], cfg->start_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_ACC_HZ_PER_S], cfg->acc_hz_per_s);
  wr_u32_le(&payload[RS485M_CFG_OFF_DEC_HZ_PER_S], cfg->dec_hz_per_s);
  wr_u32_le(&payload[RS485M_CFG_OFF_SHORT_THRESHOLD], cfg->short_threshold_steps);
  wr_u32_le(&payload[RS485M_CFG_OFF_SHORT_CRUISE_HZ], cfg->short_cruise_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_SHORT_START_HZ], cfg->short_start_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_SHORT_ACC_HZ_PER_S], cfg->short_acc_hz_per_s);
  wr_u32_le(&payload[RS485M_CFG_OFF_SHORT_DEC_HZ_PER_S], cfg->short_dec_hz_per_s);
  wr_u32_le(&payload[RS485M_CFG_OFF_HOME_RELEASE_HZ], cfg->home_release_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_HOME_FAST_HZ], cfg->home_fast_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_HOME_BACKOFF_HZ], cfg->home_backoff_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_HOME_SLOW_HZ], cfg->home_slow_hz);
  wr_u32_le(&payload[RS485M_CFG_OFF_HOME_TIMEOUT_MS], cfg->home_timeout_ms);
  wr_u32_le(&payload[RS485M_CFG_OFF_FLASH_ADDR], cfg->flash_addr);
  wr_u16_le(&payload[RS485M_CFG_OFF_SAVE_DEFER_MS], cfg->save_defer_ms);
  *len = RS485M_CFG_PAYLOAD_LEN;
}

static void send_frame(uint8_t addr, uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len)
{
  uint8_t frame[RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD];
  uint16_t crc;
  uint16_t frame_len;

  if (len > RS485M_MAX_PAYLOAD) return;

  frame[0] = RS485M_SOF0;
  frame[1] = RS485M_SOF1;
  frame[RS485M_FRAME_OFF_ADDR] = addr;
  frame[RS485M_FRAME_OFF_CMD] = cmd;
  frame[RS485M_FRAME_OFF_SEQ] = seq;
  frame[RS485M_FRAME_OFF_LEN] = len;
  if (len > 0u && payload != NULL) {
    memcpy(&frame[RS485M_FRAME_OFF_PAYLOAD], payload, len);
  }

  crc = crc16_modbus(&frame[RS485M_FRAME_OFF_ADDR], (uint16_t)(RS485M_FRAME_META_LEN + len));
  frame[RS485M_FRAME_OFF_PAYLOAD + len] = (uint8_t)(crc & 0xFFu);
  frame[RS485M_FRAME_OFF_PAYLOAD + 1u + len] = (uint8_t)((crc >> 8) & 0xFFu);
  frame_len = (uint16_t)(RS485M_FRAME_OVERHEAD + len);

  /*
   * 主板发完请求后需要从 TX 切回 RX。若从板立即回 ACK，
   * 主板可能还没打开接收而错过响应。这里统一延迟约 3ms，
   * 提高 MOVE/HOME/SHAKE 等短 ACK 的接收稳定性。
   */
  if (s_current_req.valid != 0u &&
      s_current_req.addr == addr &&
      s_current_req.cmd == (uint8_t)(cmd & (uint8_t)~RS485M_RESP_MASK) &&
      s_current_req.seq == seq) {
    s_dup_cache.valid = 1u;
    s_dup_cache.tick_ms = HAL_GetTick();
    s_dup_cache.addr = s_current_req.addr;
    s_dup_cache.cmd = s_current_req.cmd;
    s_dup_cache.seq = s_current_req.seq;
    s_dup_cache.len = s_current_req.len;
    s_dup_cache.payload_crc = s_current_req.payload_crc;
    s_dup_cache.rsp_len = frame_len;
    memcpy(s_dup_cache.rsp, frame, frame_len);
  }

  rs485_send_raw(frame, frame_len);
}

static void send_status_response(uint8_t addr, uint8_t cmd, uint8_t seq, rs485m_result_t result)
{
  uint8_t payload[RS485M_MAX_PAYLOAD];
  uint8_t len = 0u;

  if (s_current_req.valid != 0u &&
      s_current_req.addr == addr &&
      s_current_req.cmd == cmd &&
      s_current_req.seq == seq) {
    set_busy_reason_for_result(result, cmd, s_current_req.payload, s_current_req.len);
  } else {
    s_busy_reason_override = RS485M_BUSY_NONE;
  }
  encode_status_payload(payload, &len, result);
  send_frame(addr, (uint8_t)(cmd | RS485M_RESP_MASK), seq, payload, len);
}

static void send_diag_response(uint8_t addr, uint8_t cmd, uint8_t seq, rs485m_result_t result)
{
  uint8_t payload[RS485M_MAX_PAYLOAD];
  uint8_t len = 0u;

  encode_diag_payload(payload, &len, result);
  send_frame(addr, (uint8_t)(cmd | RS485M_RESP_MASK), seq, payload, len);
}

static void send_cfg_response(uint8_t addr, uint8_t cmd, uint8_t seq, rs485m_result_t result)
{
  uint8_t payload[RS485M_MAX_PAYLOAD];
  uint8_t len = 0u;

  encode_cfg_payload(payload, &len, result);
  send_frame(addr, (uint8_t)(cmd | RS485M_RESP_MASK), seq, payload, len);
}

static rs485m_result_t result_from_driver_rc(int rc)
{
  /* 驱动层返回值统一折叠成协议 result，方便主板和上位机处理。 */
  switch (rc) {
    case 0:   return RS485M_RES_OK;
    case -1:  return RS485M_RES_BAD_ARG;
    case -2:  return RS485M_RES_NOT_ENABLED;
    case -3:  return RS485M_RES_BUSY;
    case -4:  return RS485M_RES_FAULT;
    case -5:  return RS485M_RES_NOT_HOMED;
    case -6:  return RS485M_RES_NO_ENCODER_REF;
    default:  return RS485M_RES_BAD_ARG;
  }
}

static void handle_request(uint8_t addr, uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len, uint16_t payload_crc)
{
  int rc;
  uint8_t node_id = Motor_GetState()->node_id;
  uint32_t now = HAL_GetTick();

  /* 从板只响应与自己地址完全匹配的请求。 */
  if (addr != node_id) return;

  if (rs485_dup_cache_valid(now) != 0u &&
      s_dup_cache.addr == addr &&
      s_dup_cache.cmd == cmd &&
      s_dup_cache.seq == seq) {
    if (s_dup_cache.len == len && s_dup_cache.payload_crc == payload_crc) {
      rs485_send_raw(s_dup_cache.rsp, s_dup_cache.rsp_len);
      return;
    }
    diag_note_error(CMD_DIAG_ERR_DUP, addr, cmd, seq);
    s_current_req.valid = 0u;
    send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG);
    return;
  }

  s_current_req.valid = 1u;
  s_current_req.addr = addr;
  s_current_req.cmd = cmd;
  s_current_req.seq = seq;
  s_current_req.len = len;
  s_current_req.payload_crc = payload_crc;
  if (len > 0u && payload != NULL) {
    memcpy(s_current_req.payload, payload, len);
  }

  switch (cmd) {
    case RS485M_CMD_GET_STATUS:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_GET_DIAG:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      send_diag_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_CLEAR_DIAG:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      CMD_ClearDiag();
      Motor_ClearDiag();
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_GET_CFG:
      if (len != RS485M_REQ_LEN_NONE) { send_cfg_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      send_cfg_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SAVE_CFG:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SaveConfigNow();
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_SET_ENABLE:
      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      if (payload[0] > 1u) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG); return; }
      Motor_SetEnable(payload[0]);
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SET_DIR:
      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      if (payload[0] > 1u) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG); return; }
      if (Motor_GetState()->state == MOTOR_STATE_CONTINUOUS ||
          Motor_GetState()->state == MOTOR_STATE_MOVE ||
          Motor_GetState()->state == MOTOR_STATE_HOMING ||
          Motor_GetState()->state == MOTOR_STATE_SHAKE) {
        send_status_response(addr, cmd, seq, RS485M_RES_BUSY);
        return;
      }
      Motor_SetDir(payload[0]);
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SET_MICRO:
      {
        int micro_mode;

      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      micro_mode = decode_micro_payload(payload[0]);
      if (micro_mode < 0) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG); return; }
      if (Motor_GetState()->state == MOTOR_STATE_CONTINUOUS ||
          Motor_GetState()->state == MOTOR_STATE_MOVE ||
          Motor_GetState()->state == MOTOR_STATE_HOMING ||
          Motor_GetState()->state == MOTOR_STATE_SHAKE) {
        send_status_response(addr, cmd, seq, RS485M_RES_BUSY);
        return;
      }
      Motor_SetMicro((uint8_t)micro_mode);
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;
      }

    case RS485M_CMD_SET_MOTION:
      if (len != RS485M_REQ_LEN_SET_MOTION) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SetMotion(rd_u32_le(&payload[RS485M_MOTION_OFF_CRUISE_HZ]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_START_HZ]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_ACC_HZ_PER_S]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_DEC_HZ_PER_S]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_SHORT_THRESHOLD]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_SHORT_CRUISE_HZ]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_SHORT_START_HZ]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_SHORT_ACC_HZ_PER_S]),
                           rd_u32_le(&payload[RS485M_MOTION_OFF_SHORT_DEC_HZ_PER_S]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_SET_HOME_MOTION:
      if (len != RS485M_REQ_LEN_SET_HOME_MOTION) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SetHomeMotion(rd_u32_le(&payload[RS485M_HOME_MOTION_OFF_RELEASE_HZ]),
                               rd_u32_le(&payload[RS485M_HOME_MOTION_OFF_FAST_HZ]),
                               rd_u32_le(&payload[RS485M_HOME_MOTION_OFF_BACKOFF_HZ]),
                               rd_u32_le(&payload[RS485M_HOME_MOTION_OFF_SLOW_HZ]),
                               rd_u32_le(&payload[RS485M_HOME_MOTION_OFF_TIMEOUT_MS]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_MOVE_REL:
      if (len != RS485M_REQ_LEN_I32) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      /* 相对移动：payload 为当前位置基础上的机械坐标增量。
       * 增量 > 0 表示机械正向，驱动层按 DIR=1 运动；
       * 增量 < 0 表示机械负向，驱动层按 DIR=0 运动。 */
      rc = Motor_MoveRelative(rd_i32_le(&payload[0]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_MOVE_ABS:
      if (len != RS485M_REQ_LEN_I32) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      /* 绝对移动：payload 为目标机械步数坐标。
       * 驱动层用“目标机械坐标 - 当前机械坐标”决定 DIR；
       * 差值为正用 DIR=1，差值为负用 DIR=0。 */
      rc = Motor_MoveTo(rd_i32_le(&payload[0]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_RUN:
      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      if (payload[0] > 1u) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG); return; }
      if (payload[0] == 0u) {
        Motor_Stop();
        send_status_response(addr, cmd, seq, RS485M_RES_OK);
      } else {
        rc = Motor_StartContinuous();
        send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      }
      return;

    case RS485M_CMD_HOME:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_StartHome();
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_STOP:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      Motor_Stop();
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_CLEAR_FAULT:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      Motor_ClearFault();
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SET_POS:
      if (len != RS485M_REQ_LEN_I32) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SetPosition(rd_i32_le(&payload[0]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_ESTOP:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      Motor_EStop();
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SYNC_POS_FROM_ENCODER:
      if (len != RS485M_REQ_LEN_NONE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SyncPositionFromEncoder();
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_TEACH_MODE:
      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      if (payload[0] > RS485M_TEACH_EXIT_SYNC) {
        send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG);
        return;
      }
      rc = Motor_SetTeachMode(payload[0]);
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_SET_FREQ:
      if (len != RS485M_REQ_LEN_U32) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SetFreq(rd_u32_le(&payload[0]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_SET_RPM:
      if (len != RS485M_REQ_LEN_U32) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_SetRpm(rd_u32_le(&payload[0]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    case RS485M_CMD_SET_SLIP_DETECT:
      if (len != RS485M_REQ_LEN_U8) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      if (payload[0] > 1u) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_ARG); return; }
      Motor_SetSlipDetectEnabled(payload[0]);
      send_status_response(addr, cmd, seq, RS485M_RES_OK);
      return;

    case RS485M_CMD_SHAKE:
      if (len != RS485M_REQ_LEN_SHAKE) { send_status_response(addr, cmd, seq, RS485M_RES_BAD_LEN); return; }
      rc = Motor_StartShake(rd_u32_le(&payload[RS485M_SHAKE_OFF_AMP_STEPS]),
                            rd_u32_le(&payload[RS485M_SHAKE_OFF_PEAK_HZ]),
                            rd_u32_le(&payload[RS485M_SHAKE_OFF_DURATION_MS]));
      send_status_response(addr, cmd, seq, result_from_driver_rc(rc));
      return;

    default:
      send_status_response(addr, cmd, seq, RS485M_RES_BAD_CMD);
      return;
  }
}

static void feed_byte(uint8_t ch)
{
  uint16_t crc_calc;
  uint16_t crc_recv;
  uint8_t crc_buf[RS485M_FRAME_META_LEN + RS485M_MAX_PAYLOAD];

  switch (s_rx_state) {
    case RX_WAIT_SOF0:
      if (ch == RS485M_SOF0) s_rx_state = RX_WAIT_SOF1;
      break;

    case RX_WAIT_SOF1:
      if (ch == RS485M_SOF1) s_rx_state = RX_WAIT_ADDR;
      else if (ch != RS485M_SOF0) {
        s_diag.rx_sof_err++;
        diag_note_error(CMD_DIAG_ERR_SOF, 0u, ch, 0u);
        parser_reset();
      }
      break;

    case RX_WAIT_ADDR:
      s_rx_addr = ch;
      s_rx_state = RX_WAIT_CMD;
      break;

    case RX_WAIT_CMD:
      s_rx_cmd = ch;
      s_rx_state = RX_WAIT_SEQ;
      break;

    case RX_WAIT_SEQ:
      s_rx_seq = ch;
      s_rx_state = RX_WAIT_LEN;
      break;

    case RX_WAIT_LEN:
      s_rx_len = ch;
      s_rx_idx = 0u;
      if (s_rx_len > RS485M_MAX_PAYLOAD) {
        parser_reset();
      } else if (s_rx_len == 0u) {
        s_rx_state = RX_WAIT_CRC_LO;
      } else {
        s_rx_state = RX_WAIT_PAYLOAD;
      }
      break;

    case RX_WAIT_PAYLOAD:
      s_rx_payload[s_rx_idx++] = ch;
      if (s_rx_idx >= s_rx_len) s_rx_state = RX_WAIT_CRC_LO;
      break;

    case RX_WAIT_CRC_LO:
      s_rx_crc_lo = ch;
      s_rx_state = RX_WAIT_CRC_HI;
      break;

    case RX_WAIT_CRC_HI:
      crc_buf[0] = s_rx_addr;
      crc_buf[1] = s_rx_cmd;
      crc_buf[2] = s_rx_seq;
      crc_buf[3] = s_rx_len;
      if (s_rx_len > 0u) memcpy(&crc_buf[RS485M_FRAME_META_LEN], s_rx_payload, s_rx_len);
      crc_calc = crc16_modbus(crc_buf, (uint16_t)(RS485M_FRAME_META_LEN + s_rx_len));
      crc_recv = (uint16_t)s_rx_crc_lo | ((uint16_t)ch << 8);
      if (crc_calc == crc_recv) {
        s_diag.rx_frames_ok++;
        handle_request(s_rx_addr,
                       s_rx_cmd,
                       s_rx_seq,
                       s_rx_payload,
                       s_rx_len,
                       crc16_modbus(s_rx_payload, s_rx_len));
      } else {
        s_diag.rx_crc_err++;
        diag_note_error(CMD_DIAG_ERR_CRC, s_rx_addr, s_rx_cmd, s_rx_len);
      }
      parser_reset();
      break;

    default:
      parser_reset();
      break;
  }
}

void CMD_Init(void)
{
  uart3_rx_ring_reset_unsafe();
  parser_reset();
  s_rx_last_tick_ms = HAL_GetTick();
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_ERR);
}

void CMD_OnUartIrq(void)
{
  uint32_t sr = huart3.Instance->SR;

  if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u) {
    s_uart3_rx_error = 1u;
  }

  if ((sr & USART_SR_RXNE) != 0u) {
    uint8_t ch = (uint8_t)(huart3.Instance->DR & 0xFFu);
    uart3_rx_push_byte(ch);
    s_rx_last_tick_ms = HAL_GetTick();
  } else if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u) {
    cmd_uart3_clear_error_flags();
  }
}

void CMD_Poll(void)
{
  uint8_t ch;

  rs485_tx_task();

  if (s_uart3_rx_overflow || s_uart3_rx_error) {
    uart3_rx_ring_reset_protected();
    return;
  }

  if (s_rx_state != RX_WAIT_SOF0) {
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_rx_last_tick_ms) >= RS485_RX_FRAME_GAP_MS) {
      /* 帧中间如果静默太久，说明上一帧已经断裂，先清 UART 错误，
         再带 USART3 IRQ 保护地复位 ring + parser，避免残帧污染下一帧。 */
      uart3_rx_ring_reset_protected();
      return;
    }
  }

  while (uart3_rx_pop_byte(&ch)) {
    feed_byte(ch);
  }

  rs485_tx_task();
}

void CMD_ReportBoot(void) {}
void CMD_ReportZeroInit(uint8_t active, uint8_t raw) { (void)active; (void)raw; }
void CMD_ReportZeroChange(uint8_t active, uint8_t raw) { (void)active; (void)raw; }
void CMD_ReportMoveDone(uint32_t steps) { (void)steps; }
void CMD_ReportStatus(void) {}

const rs485_diag_t* CMD_GetDiag(void) { return &s_diag; }
const diag_last_error_t* CMD_GetLastError(void) { return &s_last_error; }
void CMD_ClearDiag(void) { memset(&s_diag, 0, sizeof(s_diag)); memset(&s_last_error, 0, sizeof(s_last_error)); }
