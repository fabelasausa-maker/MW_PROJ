#include "svc/svc_rs485_master.h"
#include "main.h"
#include "svc/svc_log.h"
#include "tim.h"
#include <string.h>

#define RS485_RX_FRAME_GAP_MS 4u
#define RS485_TX_Q_DEPTH 4u
#define RS485_TX_FRAME_MAX (RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD)
#define RS485_REQ_HIST_DEPTH 8u
#define RS485_RESP_TIMEOUT_MS 180u
#define RS485_ACTION_RESP_TIMEOUT_MS 500u
#define RS485_MOVE_ABS_RESP_TIMEOUT_MS 600u
#define RS485_RETRY_DELAY_MS 200u
#define RS485_RETRY_MAX_COUNT 2u
#define RS485_RX_RING_SZ 256u

/* 日志降噪：
 * 0 = 默认关闭重发过程日志，只保留最终超时/关键告警；
 * 1 = 打开后会打印 retry schedule / retry send，方便深度调试 RS485。
 */
#define RS485_LOG_RETRY_DETAIL 0u


#define RS485_DIAG_ERR_SOF      0x0101u
#define RS485_DIAG_ERR_LEN      0x0102u
#define RS485_DIAG_ERR_CRC      0x0103u
#define RS485_DIAG_ERR_GAP      0x0104u
#define RS485_DIAG_ERR_TIMEOUT  0x0105u
#define RS485_DIAG_ERR_UART     0x0106u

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

static UART_HandleTypeDef *s_hu = NULL;
static rx_state_t s_rx_state = RX_WAIT_SOF0;
static uint8_t s_rx_addr = 0u;
static uint8_t s_rx_cmd = 0u;
static uint8_t s_rx_seq = 0u;
static uint8_t s_rx_len = 0u;
static uint8_t s_rx_idx = 0u;
static uint8_t s_rx_payload[RS485M_MAX_PAYLOAD];
static uint8_t s_rx_crc_lo = 0u;
static uint32_t s_rx_last_tick_ms = 0u;
static uint8_t s_rx_ring[RS485_RX_RING_SZ];
static volatile uint16_t s_rx_ring_head = 0u;
static volatile uint16_t s_rx_ring_tail = 0u;
static volatile uint8_t s_rx_ring_overflow = 0u;
static volatile uint8_t s_rx_ring_error = 0u;

static uint8_t s_waiting = 0u;
static uint8_t s_wait_addr = 0u;
static uint8_t s_wait_cmd = 0u;
static uint8_t s_wait_seq = 0u;
static uint32_t s_wait_deadline_ms = 0u;

/* 自动重发：保存待重发帧，TIMEOUT 后延迟 200ms 再重发。 */
static uint8_t s_retry_pending = 0u;
static uint8_t s_retry_left = 0u;
static uint32_t s_retry_due_ms = 0u;
static uint8_t s_retry_addr = 0u;
static uint8_t s_retry_cmd = 0u;
static uint8_t s_retry_seq = 0u;
static uint16_t s_retry_frame_len = 0u;
static uint8_t s_retry_frame[RS485_TX_FRAME_MAX];
static uint8_t s_tx_seq = 0u;
static uint32_t s_rx_unexpected = 0u;
static uint32_t s_rx_seq_mismatch = 0u;

static uint8_t s_poll_slot = 0u;
static uint32_t s_node_next_poll_ms[RS485M_NODE_COUNT];
static uint32_t s_node_last_cmd_ms[RS485M_NODE_COUNT];
static uint32_t s_node_last_state_change_ms[RS485M_NODE_COUNT];
static uint8_t s_node_fail_streak[RS485M_NODE_COUNT];
static uint8_t s_node_timeout_streak[RS485M_NODE_COUNT];
static uint8_t s_node_prev_state[RS485M_NODE_COUNT];

typedef struct {
  uint16_t len;
  uint8_t buf[RS485_TX_FRAME_MAX];
} rs485_tx_frame_t;

static rs485_tx_frame_t s_tx_q[RS485_TX_Q_DEPTH];
static volatile uint8_t s_tx_q_head = 0u;
static volatile uint8_t s_tx_q_tail = 0u;
static volatile uint8_t s_tx_q_count = 0u;
static volatile uint8_t s_tx_busy = 0u;

static rs485m_node_cache_t s_nodes[RS485M_NODE_COUNT];
static rs485m_remote_diag_t s_remote_diag[RS485M_NODE_COUNT];
static rs485m_remote_cfg_t s_remote_cfg[RS485M_NODE_COUNT];
static rs485_diag_t s_diag;
static diag_last_error_t s_last_error;
static uint32_t s_req_seq = 0u;
static uint32_t s_last_submit_req_id = 0u;
static rs485m_req_info_t s_req_active;
static rs485m_req_info_t s_req_last;
static rs485m_req_info_t s_req_hist[RS485_REQ_HIST_DEPTH];
static uint8_t s_req_hist_head = 0u;
static uint8_t s_req_hist_count = 0u;

static void rs485_check_uart_errors(void);
static void rs485_req_finalize(uint8_t state, uint8_t result);
static void rs485_req_capture_request_meta(uint8_t cmd, const uint8_t *payload, uint8_t len);
static void rs485_req_capture_response_meta(void);
static uint8_t rs485_next_frame_seq(void);
static void rs485_delay_us(uint16_t us);
static uint8_t rs485_cmd_retryable(uint8_t cmd);
static uint32_t rs485_wait_timeout_ms(uint8_t cmd);
static void rs485_rx_ring_reset_unsafe(void);
static void rs485_rx_ring_reset_protected(void);
static void rs485_rx_push_byte(uint8_t ch);
static uint8_t rs485_rx_pop_byte(uint8_t *ch);
static rs485m_node_cache_t* find_node(uint8_t addr);
static int32_t rd_i32_le(const uint8_t *src);

static uint8_t tick_reached(uint32_t now, uint32_t deadline)
{
  return ((int32_t)(now - deadline) >= 0) ? 1u : 0u;
}

static uint8_t rs485_cmd_retryable(uint8_t cmd)
{
  switch (cmd) {
    case RS485M_CMD_GET_STATUS:
    case RS485M_CMD_GET_DIAG:
    case RS485M_CMD_GET_CFG:
    case RS485M_CMD_CLEAR_DIAG:
    case RS485M_CMD_SAVE_CFG:
    case RS485M_CMD_SET_ENABLE:
    case RS485M_CMD_SET_DIR:
    case RS485M_CMD_SET_MICRO:
    case RS485M_CMD_SET_MOTION:
    case RS485M_CMD_SET_HOME_MOTION:
    case RS485M_CMD_SET_FREQ:
    case RS485M_CMD_SET_RPM:
    case RS485M_CMD_SET_SLIP_DETECT:
    case RS485M_CMD_SET_POS:
    case RS485M_CMD_SYNC_POS_FROM_ENCODER:
    case RS485M_CMD_TEACH_MODE:
    case RS485M_CMD_CLEAR_FAULT:
    case RS485M_CMD_STOP:
    case RS485M_CMD_ESTOP:
    case RS485M_CMD_MOVE_ABS:
      return 1u;

    /*
     * 这些动作命令也允许重发：从板会缓存最近一次
     * ADDR/CMD/SEQ/payload_crc 对应的应答，重复帧只回放应答，不重复执行动作。
     * MOVE_REL 仍依赖相同 SEQ 的重复帧去重，不能换 SEQ 后当作新命令重发。
     */
    case RS485M_CMD_MOVE_REL:
    case RS485M_CMD_HOME:
    case RS485M_CMD_SHAKE:
    case RS485M_CMD_RUN:
      return 1u;

    default:
      return 0u;
  }
}

static uint32_t rs485_wait_timeout_ms(uint8_t cmd)
{
  /*
   * 状态查询保持短等待，保证轮询响应速度；
   * 动作触发类命令给更长 ACK 窗口，避免从板已收到并执行动作、
   * 但主板因半双工切换/总线抖动错过短 ACK 后过早判超时。
   */
  switch (cmd) {
    case RS485M_CMD_MOVE_ABS:
      return RS485_MOVE_ABS_RESP_TIMEOUT_MS;

    case RS485M_CMD_HOME:
    case RS485M_CMD_SHAKE:
    case RS485M_CMD_RUN:
    case RS485M_CMD_STOP:
    case RS485M_CMD_ESTOP:
    case RS485M_CMD_SET_POS:
    case RS485M_CMD_SYNC_POS_FROM_ENCODER:
      return RS485_ACTION_RESP_TIMEOUT_MS;

    default:
      return RS485_RESP_TIMEOUT_MS;
  }
}

static void diag_note_error(uint16_t code, uint8_t addr, uint8_t d0, uint8_t d1)
{
  s_last_error.tick_ms = HAL_GetTick();
  s_last_error.code = code;
  s_last_error.addr = addr;
  s_last_error.data0 = d0;
  s_last_error.data1 = d1;
}

static void rs485_req_hist_push(const rs485m_req_info_t *info)
{
  if (info == NULL || info->req_id == 0u) return;
  s_req_hist[s_req_hist_head] = *info;
  s_req_hist_head = (uint8_t)((s_req_hist_head + 1u) % RS485_REQ_HIST_DEPTH);
  if (s_req_hist_count < RS485_REQ_HIST_DEPTH) s_req_hist_count++;
  s_req_last = *info;
}

static void rs485_req_start(uint8_t addr, uint8_t cmd, uint8_t seq)
{
  memset(&s_req_active, 0, sizeof(s_req_active));
  s_req_active.req_id = ++s_req_seq;
  s_req_active.seq = seq;
  s_req_active.state = RS485M_REQ_STATE_PENDING;
  s_req_active.addr = addr;
  s_req_active.cmd = cmd;
  s_req_active.result = 0xFFu;
  s_req_active.submit_ms = HAL_GetTick();
  s_req_active.finish_ms = 0u;
  s_last_submit_req_id = s_req_active.req_id;
}

static void rs485_req_capture_request_meta(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  const rs485m_node_cache_t *node;

  if (s_req_active.req_id == 0u) return;
  s_req_active.motion_cmd = cmd;

  switch (cmd) {
    case RS485M_CMD_MOVE_ABS:
      if (payload != NULL && len == RS485M_REQ_LEN_I32) {
        s_req_active.target_steps = rd_i32_le(&payload[RS485M_REQ_OFF_I32]);
      }
      break;

    case RS485M_CMD_MOVE_REL:
      node = find_node(s_req_active.addr);
      if (node != NULL && payload != NULL && len == RS485M_REQ_LEN_I32) {
        s_req_active.target_steps = node->status.position_steps + rd_i32_le(&payload[RS485M_REQ_OFF_I32]);
      }
      break;

    case RS485M_CMD_HOME:
      s_req_active.target_steps = 0;
      break;

    case RS485M_CMD_SHAKE:
    case RS485M_CMD_RUN:
      node = find_node(s_req_active.addr);
      if (node != NULL) {
        s_req_active.target_steps = node->status.position_steps;
      }
      break;

    default:
      break;
  }
}

static void rs485_req_capture_response_meta(void)
{
  const rs485m_node_cache_t *node;
  const rs485m_status_t *st;

  if (s_req_active.req_id == 0u) return;
  node = find_node(s_req_active.addr);
  if (node == NULL) return;
  st = &node->status;

  s_req_active.busy_reason = st->busy_reason;
  if (st->active_motion_cmd != 0u) {
    s_req_active.motion_cmd = st->active_motion_cmd;
  }
  if (st->motion_target_steps != 0 || st->active_motion_id != 0u || st->done_motion_id != 0u) {
    s_req_active.target_steps = st->motion_target_steps;
  }
  if (st->active_motion_id != 0u) {
    s_req_active.motion_id = st->active_motion_id;
  } else if (st->done_motion_id != 0u) {
    s_req_active.motion_id = st->done_motion_id;
  }
}

static void rs485_req_finalize(uint8_t state, uint8_t result)
{
  if (s_req_active.req_id == 0u) return;
  s_req_active.state = state;
  s_req_active.result = result;
  s_req_active.finish_ms = HAL_GetTick();
  if (state == RS485M_REQ_STATE_DONE) {
    rs485_req_capture_response_meta();
  }
  rs485_req_hist_push(&s_req_active);
  memset(&s_req_active, 0, sizeof(s_req_active));
}

static uint8_t rs485_next_frame_seq(void)
{
  s_tx_seq++;
  if (s_tx_seq == 0u) {
    s_tx_seq = 1u;
  }
  return s_tx_seq;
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

static void rs485_rx_ring_reset_unsafe(void)
{
  s_rx_ring_head = 0u;
  s_rx_ring_tail = 0u;
  s_rx_ring_overflow = 0u;
  s_rx_ring_error = 0u;
}

static void rs485_rx_ring_reset_protected(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  rs485_rx_ring_reset_unsafe();
  if (primask == 0u) {
    __enable_irq();
  }
}

static void rs485_rx_push_byte(uint8_t ch)
{
  uint16_t next = (uint16_t)((s_rx_ring_head + 1u) % RS485_RX_RING_SZ);
  if (next == s_rx_ring_tail) {
    s_rx_ring_overflow = 1u;
    return;
  }
  s_rx_ring[s_rx_ring_head] = ch;
  s_rx_ring_head = next;
}

static uint8_t rs485_rx_pop_byte(uint8_t *ch)
{
  if (ch == NULL) return 0u;
  if (s_rx_ring_tail == s_rx_ring_head) return 0u;

  *ch = s_rx_ring[s_rx_ring_tail];
  s_rx_ring_tail = (uint16_t)((s_rx_ring_tail + 1u) % RS485_RX_RING_SZ);
  return 1u;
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

static void wr_u32_le(uint8_t *dst, uint32_t v)
{
  dst[0] = (uint8_t)(v & 0xFFu);
  dst[1] = (uint8_t)((v >> 8) & 0xFFu);
  dst[2] = (uint8_t)((v >> 16) & 0xFFu);
  dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t rd_u16_le(const uint8_t *src)
{
  return (uint16_t)(((uint16_t)src[0]) | ((uint16_t)src[1] << 8));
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

static void decode_status_flags(rs485m_status_t *status)
{
  uint8_t flags;

  if (status == NULL) return;
  flags = status->flags;
  status->enabled = (flags & RS485M_FLAG_ENABLED) ? 1u : 0u;
  status->dir = (flags & RS485M_FLAG_DIR) ? 1u : 0u;
  status->homed = (flags & RS485M_FLAG_HOMED) ? 1u : 0u;
  status->teach_mode = (flags & RS485M_FLAG_TEACH_MODE) ? 1u : 0u;
  status->zero_active = (flags & RS485M_FLAG_ZERO_ACTIVE) ? 1u : 0u;
  status->zero_raw = (flags & RS485M_FLAG_ZERO_RAW) ? 1u : 0u;
  status->encoder_valid = (flags & RS485M_FLAG_ENCODER_VALID) ? 1u : 0u;
  status->encoder_ref_valid = (flags & RS485M_FLAG_ENCODER_REF_VALID) ? 1u : 0u;
}

static rs485m_node_cache_t* find_node(uint8_t addr)
{
  uint32_t i;
  for (i = 0u; i < RS485M_NODE_COUNT; ++i) {
    if (s_nodes[i].addr == addr) return &s_nodes[i];
  }
  return NULL;
}

static rs485m_remote_diag_t* find_remote_diag(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &s_remote_diag[0];
  if (addr == RS485M_NODE_Z) return &s_remote_diag[1];
  return NULL;
}

static rs485m_remote_cfg_t* find_remote_cfg(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return &s_remote_cfg[0];
  if (addr == RS485M_NODE_Z) return &s_remote_cfg[1];
  return NULL;
}

static uint8_t node_index_from_addr(uint8_t addr)
{
  if (addr == RS485M_NODE_X) return 0u;
  if (addr == RS485M_NODE_Z) return 1u;
  return 0xFFu;
}

static uint16_t rs485_poll_interval_ms(uint8_t idx)
{
  const rs485m_node_cache_t *node = &s_nodes[idx];
  uint32_t now = HAL_GetTick();

  if (!node->online) {
    return (s_node_timeout_streak[idx] >= 3u || s_node_fail_streak[idx] >= 3u) ? 500u : 300u;
  }

  if ((uint32_t)(now - s_node_last_cmd_ms[idx]) < 500u) {
    return 30u;
  }

  if ((uint32_t)(now - s_node_last_state_change_ms[idx]) < 500u) {
    return 50u;
  }

  if (node->status.state == RS485M_STATE_MOVE ||
      node->status.state == RS485M_STATE_HOMING ||
      node->status.state == RS485M_STATE_CONTINUOUS ||
      node->status.state == RS485M_STATE_SHAKE) {
    return 30u;
  }

  if (node->status.state == RS485M_STATE_FAULT) {
    return 50u;
  }

  if (s_node_timeout_streak[idx] >= 3u) return 300u;
  if (s_node_fail_streak[idx] >= 3u) return 200u;
  if (s_node_fail_streak[idx] >= 2u) return 100u;
  if (s_node_fail_streak[idx] >= 1u) return 50u;

  return 200u;
}

static inline void rs485_de_write_fast(uint8_t tx_en)
{
  RS485_REDE_GPIO_Port->BSRR = tx_en ? (uint32_t)RS485_REDE_Pin : ((uint32_t)RS485_REDE_Pin << 16u);
}

static void rs485_set_tx(uint8_t tx_en)
{
  rs485_de_write_fast(tx_en);
}

static void rs485_tx_queue_reset(void)
{
  s_tx_q_head = 0u;
  s_tx_q_tail = 0u;
  s_tx_q_count = 0u;
  s_tx_busy = 0u;
}

static int rs485_tx_try_start(void)
{
  rs485_tx_frame_t *frame;

  if (s_hu == NULL) return -1;
  if (s_tx_busy || s_tx_q_count == 0u) return 0;

  frame = &s_tx_q[s_tx_q_head];
  rs485_check_uart_errors();
  rs485_set_tx(1u);
  rs485_delay_us(20u);
  if (HAL_UART_Transmit_DMA(s_hu, frame->buf, frame->len) != HAL_OK) {
    rs485_set_tx(0u);
    s_diag.tx_busy++;
    diag_note_error(RS485_DIAG_ERR_UART, s_wait_addr, 0xE1u, (uint8_t)(s_hu->ErrorCode & 0xFFu));
    return -1;
  }

  s_tx_busy = 1u;
  return 0;
}

static int rs485_tx_enqueue(const uint8_t *buf, uint16_t len)
{
  uint8_t tail;
  uint8_t was_empty;

  if (buf == NULL || len == 0u || len > RS485_TX_FRAME_MAX) return -1;
  if (s_tx_q_count >= RS485_TX_Q_DEPTH) return -2;

  tail = s_tx_q_tail;
  s_tx_q[tail].len = len;
  memcpy(s_tx_q[tail].buf, buf, len);
  s_tx_q_tail = (uint8_t)((tail + 1u) % RS485_TX_Q_DEPTH);
  was_empty = (s_tx_q_count == 0u) ? 1u : 0u;
  s_tx_q_count++;

  if (was_empty) {
    if (rs485_tx_try_start() != 0) {
      s_tx_q_tail = tail;
      s_tx_q_count--;
      return -3;
    }
  }
  return 0;
}

static void rs485_tx_complete_pop(void)
{
  if (s_tx_q_count == 0u) return;
  s_tx_q_head = (uint8_t)((s_tx_q_head + 1u) % RS485_TX_Q_DEPTH);
  s_tx_q_count--;
}

static void rs485_delay_timer_ensure_started(void)
{
  if (htim2.Instance != NULL) {
    __HAL_TIM_ENABLE(&htim2);
  }
}

static void rs485_delay_us(uint16_t us)
{
  uint32_t period;
  uint32_t start;
  uint32_t slice;

  if (htim2.Instance == NULL || us == 0u) return;
  rs485_delay_timer_ensure_started();
  period = (uint32_t)htim2.Instance->ARR + 1u;
  if (period < 2u) return;

  while (us > 0u) {
    slice = us;
    if (slice >= period) {
      slice = period - 1u;
    }
    start = __HAL_TIM_GET_COUNTER(&htim2);
    while (((__HAL_TIM_GET_COUNTER(&htim2) + period - start) % period) < slice) {
    }
    us = (uint16_t)(us - slice);
  }
}

static void rs485_check_uart_errors(void)
{
  uint32_t sr;
  volatile uint32_t tmp;

  if (s_hu == NULL) return;
  sr = s_hu->Instance->SR;
  if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) == 0u) return;

  if ((sr & USART_SR_ORE) != 0u) s_diag.uart_ore++;
  if ((sr & USART_SR_FE) != 0u)  s_diag.uart_fe++;
  if ((sr & USART_SR_NE) != 0u)  s_diag.uart_ne++;
  if ((sr & USART_SR_PE) != 0u)  s_diag.uart_pe++;
  diag_note_error(RS485_DIAG_ERR_UART, s_wait_addr, (uint8_t)(sr & 0xFFu), 0u);

  tmp = s_hu->Instance->SR;
  tmp = s_hu->Instance->DR;
  (void)tmp;
  parser_reset();
}

static int rs485_send_raw(const uint8_t *buf, uint16_t len)
{
  return rs485_tx_enqueue(buf, len);
}

static int send_request(uint8_t addr, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  uint8_t frame[RS485M_FRAME_OVERHEAD + RS485M_MAX_PAYLOAD];
  uint16_t crc;
  uint8_t seq;

  if (s_hu == NULL) return -1;
  if (s_waiting || s_retry_pending || s_tx_busy || s_tx_q_count >= RS485_TX_Q_DEPTH) {
    s_diag.tx_busy++;
    return -2;
  }
  if (len > RS485M_MAX_PAYLOAD) {
    s_diag.rx_len_err++;
    diag_note_error(RS485_DIAG_ERR_LEN, addr, cmd, len);
    return -3;
  }

  seq = rs485_next_frame_seq();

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
  {
    uint16_t frame_len = (uint16_t)(RS485M_FRAME_OVERHEAD + len);
    if (rs485_send_raw(frame, frame_len) != 0) {
      s_diag.tx_busy++;
      return -4;
    }

    /* 发送成功后保存原始帧，若本次请求 TIMEOUT 且命令允许重发，则复用该帧。 */
    s_retry_pending = 0u;
    s_retry_left = rs485_cmd_retryable(cmd) ? RS485_RETRY_MAX_COUNT : 0u;
    s_retry_due_ms = 0u;
    s_retry_addr = addr;
    s_retry_cmd = cmd;
    s_retry_seq = seq;
    s_retry_frame_len = frame_len;
    memcpy(s_retry_frame, frame, frame_len);
  }

  rs485_req_start(addr, cmd, seq);
  rs485_req_capture_request_meta(cmd, payload, len);

  {
    uint8_t idx = node_index_from_addr(addr);
    uint32_t now = HAL_GetTick();
    if (idx < RS485M_NODE_COUNT) {
      if (cmd != RS485M_CMD_GET_STATUS && cmd != RS485M_CMD_GET_DIAG && cmd != RS485M_CMD_CLEAR_DIAG) {
        s_node_last_cmd_ms[idx] = now;
        s_node_next_poll_ms[idx] = now + 30u;
      }
    }
  }

  s_waiting = 1u;
  s_wait_addr = addr;
  s_wait_cmd = cmd;
  s_wait_seq = seq;
  s_wait_deadline_ms = HAL_GetTick() + rs485_wait_timeout_ms(cmd);
  return 0;
}

static void parse_status_payload(rs485m_node_cache_t *node, const uint8_t *payload, uint8_t len)
{
  if (node == NULL || payload == NULL || len < RS485M_STATUS_PAYLOAD_LEN) return;

  node->last_result = payload[RS485M_STATUS_OFF_RESULT];
  node->last_update_ms = HAL_GetTick();
  node->online = 1u;

  {
    uint8_t idx = node_index_from_addr(node->addr);
    uint8_t new_state = payload[RS485M_STATUS_OFF_STATE];
    if (idx < RS485M_NODE_COUNT && s_node_prev_state[idx] != new_state) {
      s_node_prev_state[idx] = new_state;
      s_node_last_state_change_ms[idx] = HAL_GetTick();
    }
  }

  node->status.state = payload[RS485M_STATUS_OFF_STATE];
  node->status.flags = payload[RS485M_STATUS_OFF_FLAGS];
  node->status.warn = payload[RS485M_STATUS_OFF_WARN];
  node->status.micro = payload[RS485M_STATUS_OFF_MICRO];
  node->status.fault = payload[RS485M_STATUS_OFF_FAULT];
  node->status.encoder_status = payload[RS485M_STATUS_OFF_ENCODER_STATUS];
  memcpy(node->status.ext, &payload[RS485M_STATUS_OFF_EXT], RS485M_STATUS_EXT_LEN);
  node->status.encoder_raw_angle = rd_u16_le(&payload[RS485M_STATUS_OFF_ENCODER_RAW_ANGLE]);
  node->status.position_steps = rd_i32_le(&payload[RS485M_STATUS_OFF_POSITION_STEPS]);
  node->status.current_freq_hz = rd_u32_le(&payload[RS485M_STATUS_OFF_CURRENT_FREQ_HZ]);
  node->status.target_freq_hz = rd_u32_le(&payload[RS485M_STATUS_OFF_TARGET_FREQ_HZ]);
  node->status.move_remaining_steps = rd_u32_le(&payload[RS485M_STATUS_OFF_MOVE_REMAINING]);
  node->status.last_done_steps = rd_u32_le(&payload[RS485M_STATUS_OFF_LAST_DONE_STEPS]);
  node->status.encoder_total_counts = rd_i32_le(&payload[RS485M_STATUS_OFF_ENCODER_TOTAL]);
  node->status.encoder_relative_counts = rd_i32_le(&payload[RS485M_STATUS_OFF_ENCODER_RELATIVE]);
  node->status.manual_steps_est = rd_i32_le(&payload[RS485M_STATUS_OFF_MANUAL_STEPS_EST]);
  node->status.slip_detect_enabled = payload[RS485M_STATUS_OFF_SLIP_DETECT_ENABLED];
  node->status.active_motion_id = rd_u32_le(&payload[RS485M_STATUS_OFF_ACTIVE_MOTION_ID]);
  node->status.done_motion_id = rd_u32_le(&payload[RS485M_STATUS_OFF_DONE_MOTION_ID]);
  node->status.motion_target_steps = rd_i32_le(&payload[RS485M_STATUS_OFF_MOTION_TARGET_STEPS]);
  node->status.active_motion_cmd = payload[RS485M_STATUS_OFF_ACTIVE_MOTION_CMD];
  node->status.busy_reason = payload[RS485M_STATUS_OFF_BUSY_REASON];
  decode_status_flags(&node->status);
}

static uint8_t parse_last_error(diag_last_error_t *dst, const uint8_t *payload, uint16_t *off, uint8_t len)
{
  if (dst == NULL || payload == NULL || off == NULL) return 0u;
  if ((uint16_t)(*off + RS485M_LAST_ERROR_ENCODED_LEN) > len) return 0u;
  dst->tick_ms = rd_u32_le(&payload[*off]); *off += 4u;
  dst->code = rd_u16_le(&payload[*off]); *off += 2u;
  dst->addr = payload[*off]; (*off)++;
  dst->data0 = payload[*off]; (*off)++;
  dst->data1 = payload[*off]; (*off)++;
  return 1u;
}

static void parse_cfg_payload(uint8_t addr, const uint8_t *payload, uint8_t len)
{
  rs485m_remote_cfg_t *cfg = find_remote_cfg(addr);
  if (cfg == NULL || payload == NULL || len < RS485M_CFG_PAYLOAD_LEN) return;
  if (payload[RS485M_CFG_OFF_RESULT] != RS485M_RES_OK) return;
  cfg->loaded_from_flash = payload[RS485M_CFG_OFF_LOADED_FROM_FLASH];
  cfg->dirty = payload[RS485M_CFG_OFF_DIRTY];
  cfg->dir = payload[RS485M_CFG_OFF_DIR];
  cfg->micro = payload[RS485M_CFG_OFF_MICRO];
  cfg->slip_detect_enabled = payload[RS485M_CFG_OFF_SLIP_DETECT_ENABLED];
  cfg->cruise_hz = rd_u32_le(&payload[RS485M_CFG_OFF_CRUISE_HZ]);
  cfg->start_hz = rd_u32_le(&payload[RS485M_CFG_OFF_START_HZ]);
  cfg->acc_hz_per_s = rd_u32_le(&payload[RS485M_CFG_OFF_ACC_HZ_PER_S]);
  cfg->dec_hz_per_s = rd_u32_le(&payload[RS485M_CFG_OFF_DEC_HZ_PER_S]);
  cfg->short_threshold_steps = rd_u32_le(&payload[RS485M_CFG_OFF_SHORT_THRESHOLD]);
  cfg->short_cruise_hz = rd_u32_le(&payload[RS485M_CFG_OFF_SHORT_CRUISE_HZ]);
  cfg->short_start_hz = rd_u32_le(&payload[RS485M_CFG_OFF_SHORT_START_HZ]);
  cfg->short_acc_hz_per_s = rd_u32_le(&payload[RS485M_CFG_OFF_SHORT_ACC_HZ_PER_S]);
  cfg->short_dec_hz_per_s = rd_u32_le(&payload[RS485M_CFG_OFF_SHORT_DEC_HZ_PER_S]);
  cfg->home_release_hz = rd_u32_le(&payload[RS485M_CFG_OFF_HOME_RELEASE_HZ]);
  cfg->home_fast_hz = rd_u32_le(&payload[RS485M_CFG_OFF_HOME_FAST_HZ]);
  cfg->home_backoff_hz = rd_u32_le(&payload[RS485M_CFG_OFF_HOME_BACKOFF_HZ]);
  cfg->home_slow_hz = rd_u32_le(&payload[RS485M_CFG_OFF_HOME_SLOW_HZ]);
  cfg->home_timeout_ms = rd_u32_le(&payload[RS485M_CFG_OFF_HOME_TIMEOUT_MS]);
  cfg->flash_addr = rd_u32_le(&payload[RS485M_CFG_OFF_FLASH_ADDR]);
  cfg->save_defer_ms = rd_u16_le(&payload[RS485M_CFG_OFF_SAVE_DEFER_MS]);
  cfg->valid = 1u;
  cfg->update_ms = HAL_GetTick();
}

static void parse_diag_payload(uint8_t addr, const uint8_t *payload, uint8_t len)
{
  rs485m_remote_diag_t *diag = find_remote_diag(addr);
  uint16_t off = 0u;
  uint8_t i;
  uint32_t *p32;

  if (diag == NULL || payload == NULL || len < RS485M_DIAG_PAYLOAD_LEN) return;
  if (payload[RS485M_STATUS_OFF_RESULT] != RS485M_RES_OK) return;
  off = 1u;

  p32 = (uint32_t*)&diag->comm;
  for (i = 0u; i < (uint8_t)(sizeof(rs485_diag_t) / sizeof(uint32_t)); ++i) {
    p32[i] = rd_u32_le(&payload[off]);
    off += 4u;
  }

  p32 = (uint32_t*)&diag->motor;
  for (i = 0u; i < (uint8_t)(sizeof(motor_diag_t) / sizeof(uint32_t)); ++i) {
    p32[i] = rd_u32_le(&payload[off]);
    off += 4u;
  }

  if (!parse_last_error(&diag->comm_last, payload, &off, len)) return;
  if (!parse_last_error(&diag->motor_last, payload, &off, len)) return;

  diag->home_phase_valid = 0u;
  diag->home_phase = RS485M_HOME_PHASE_IDLE;
  if (off < len) {
    diag->home_phase = payload[off];
    diag->home_phase_valid = 1u;
  }

  diag->valid = 1u;
  diag->update_ms = HAL_GetTick();
}

static void handle_response(uint8_t addr, uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len)
{
  rs485m_node_cache_t *node = find_node(addr);
  uint8_t plain_cmd;
  uint8_t result;
  uint8_t match_waiting;
  uint8_t match_retry;

  if (node == NULL) return;
  if ((cmd & RS485M_RESP_MASK) == 0u) return;

  plain_cmd = (uint8_t)(cmd & (uint8_t)~RS485M_RESP_MASK);
  result = (len > 0u) ? payload[RS485M_STATUS_OFF_RESULT] : RS485M_RES_BAD_LEN;
  match_waiting = (uint8_t)((s_waiting &&
                             addr == s_wait_addr &&
                             plain_cmd == s_wait_cmd &&
                             seq == s_wait_seq) ? 1u : 0u);
  match_retry = (uint8_t)((s_retry_pending &&
                           addr == s_retry_addr &&
                           plain_cmd == s_retry_cmd &&
                           seq == s_retry_seq) ? 1u : 0u);

  s_diag.rx_frames_ok++;

  if (!match_waiting && !match_retry) {
    s_rx_unexpected++;
    if ((s_waiting && addr == s_wait_addr && plain_cmd == s_wait_cmd) ||
        (s_retry_pending && addr == s_retry_addr && plain_cmd == s_retry_cmd)) {
      s_rx_seq_mismatch++;
    }
#if RS485_LOG_RETRY_DETAIL
    LOG_Printf("[RS485] stale rsp addr=0x%02X cmd=0x%02X seq=%u wait=%u retry=%u\r\n",
               addr,
               plain_cmd,
               (unsigned)seq,
               (unsigned)s_wait_seq,
               (unsigned)s_retry_seq);
#endif
    return;
  }

  node->last_cmd = plain_cmd;
  node->last_result = result;
  node->last_update_ms = HAL_GetTick();
  node->online = 1u;
  if (node->last_result == RS485M_RES_BUSY) s_diag.rsp_busy++;

  if (plain_cmd == RS485M_CMD_GET_DIAG) {
    parse_diag_payload(addr, payload, len);
  } else if (plain_cmd == RS485M_CMD_GET_CFG) {
    parse_cfg_payload(addr, payload, len);
  } else {
    if (len >= RS485M_STATUS_PAYLOAD_LEN) {
      parse_status_payload(node, payload, len);
    }
    if (plain_cmd == RS485M_CMD_SAVE_CFG) {
      rs485m_remote_cfg_t *cfg = find_remote_cfg(addr);
      if (cfg != NULL && len > 0u && payload[RS485M_STATUS_OFF_RESULT] == RS485M_RES_OK) {
        cfg->dirty = 0u;
        cfg->valid = 1u;
        cfg->update_ms = HAL_GetTick();
      }
    }
  }

  {
    uint8_t idx = node_index_from_addr(addr);
    if (idx < RS485M_NODE_COUNT) {
      s_node_fail_streak[idx] = 0u;
      s_node_timeout_streak[idx] = 0u;
      s_node_next_poll_ms[idx] = HAL_GetTick() + rs485_poll_interval_ms(idx);
    }
  }

  if (match_waiting) {
    s_waiting = 0u;
    s_wait_seq = 0u;
    s_retry_pending = 0u;
    s_retry_seq = 0u;
    rs485_req_finalize(RS485M_REQ_STATE_DONE, node->last_result);
    (void)rs485_tx_try_start();
  } else if (match_retry) {
    /*
     * TIMEOUT 后 200ms 延迟期内，如果同一事务号的迟到应答到达，直接取消重发。
     * seq 必须匹配，旧事务响应不能再顶替当前请求。
     */
    s_retry_pending = 0u;
    s_retry_seq = 0u;
    rs485_req_finalize(RS485M_REQ_STATE_DONE, node->last_result);
    (void)rs485_tx_try_start();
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
      else if (ch == RS485M_SOF0) {
        s_rx_state = RX_WAIT_SOF1;
      } else {
        s_diag.rx_sof_err++;
        diag_note_error(RS485_DIAG_ERR_SOF, 0u, ch, 0u);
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
        s_diag.rx_len_err++;
        diag_note_error(RS485_DIAG_ERR_LEN, s_rx_addr, s_rx_cmd, s_rx_len);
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
        handle_response(s_rx_addr, s_rx_cmd, s_rx_seq, s_rx_payload, s_rx_len);
      } else {
        s_diag.rx_crc_err++;
        diag_note_error(RS485_DIAG_ERR_CRC, s_rx_addr, s_rx_cmd, s_rx_len);
      }
      parser_reset();
      break;

    default:
      parser_reset();
      break;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart != s_hu) return;

  rs485_delay_us(20u);
  rs485_set_tx(0u);
  rs485_tx_complete_pop();
  s_tx_busy = 0u;
  s_diag.tx_frames++;

  if (!s_waiting && !s_retry_pending) {
    (void)rs485_tx_try_start();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != s_hu) return;

  rs485_set_tx(0u);
  if (s_tx_busy) {
    rs485_tx_complete_pop();
    s_tx_busy = 0u;
  }

  if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0u) s_diag.uart_ore++;
  if ((huart->ErrorCode & HAL_UART_ERROR_FE)  != 0u) s_diag.uart_fe++;
  if ((huart->ErrorCode & HAL_UART_ERROR_NE)  != 0u) s_diag.uart_ne++;
  if ((huart->ErrorCode & HAL_UART_ERROR_PE)  != 0u) s_diag.uart_pe++;
  diag_note_error(RS485_DIAG_ERR_UART, s_wait_addr, 0xE2u, (uint8_t)(huart->ErrorCode & 0xFFu));

  parser_reset();
  if (s_waiting || s_retry_pending) {
    s_waiting = 0u;
    s_wait_seq = 0u;
    s_retry_pending = 0u;
    s_retry_seq = 0u;
    rs485_req_finalize(RS485M_REQ_STATE_UART_ERROR, 0xFFu);
  } else {
    s_retry_pending = 0u;
    s_retry_seq = 0u;
  }
}

void RS485M_OnUartIrq(UART_HandleTypeDef *huart)
{
  uint32_t sr;
  volatile uint32_t tmp;

  if (huart == NULL || huart != s_hu || huart->Instance == NULL) return;

  sr = huart->Instance->SR;
  if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
    if ((sr & USART_SR_ORE) != 0u) s_diag.uart_ore++;
    if ((sr & USART_SR_FE)  != 0u) s_diag.uart_fe++;
    if ((sr & USART_SR_NE)  != 0u) s_diag.uart_ne++;
    if ((sr & USART_SR_PE)  != 0u) s_diag.uart_pe++;
    s_rx_ring_error = 1u;
    diag_note_error(RS485_DIAG_ERR_UART, s_wait_addr, (uint8_t)(sr & 0xFFu), 0u);
  }

  if ((sr & USART_SR_RXNE) != 0u) {
    uint8_t ch = (uint8_t)(huart->Instance->DR & 0xFFu);
    rs485_rx_push_byte(ch);
    s_rx_last_tick_ms = HAL_GetTick();
  } else if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0u) {
    tmp = huart->Instance->SR;
    tmp = huart->Instance->DR;
    (void)tmp;
  }
}

void RS485M_Init(UART_HandleTypeDef *huart)
{
  s_hu = huart;
  parser_reset();
  rs485_rx_ring_reset_unsafe();
  s_rx_last_tick_ms = HAL_GetTick();
  s_waiting = 0u;
  s_wait_addr = 0u;
  s_wait_cmd = 0u;
  s_wait_seq = 0u;
  s_wait_deadline_ms = 0u;
  s_retry_pending = 0u;
  s_retry_left = 0u;
  s_retry_due_ms = 0u;
  s_retry_addr = 0u;
  s_retry_cmd = 0u;
  s_retry_seq = 0u;
  s_retry_frame_len = 0u;
  memset(s_retry_frame, 0, sizeof(s_retry_frame));
  s_tx_seq = 0u;
  s_rx_unexpected = 0u;
  s_rx_seq_mismatch = 0u;
  s_poll_slot = 0u;
  memset(s_node_next_poll_ms, 0, sizeof(s_node_next_poll_ms));
  memset(s_node_last_cmd_ms, 0, sizeof(s_node_last_cmd_ms));
  memset(s_node_last_state_change_ms, 0, sizeof(s_node_last_state_change_ms));
  memset(s_node_fail_streak, 0, sizeof(s_node_fail_streak));
  memset(s_node_timeout_streak, 0, sizeof(s_node_timeout_streak));
  memset(s_node_prev_state, 0, sizeof(s_node_prev_state));
  memset(s_nodes, 0, sizeof(s_nodes));
  memset(s_remote_diag, 0, sizeof(s_remote_diag));
  memset(s_remote_cfg, 0, sizeof(s_remote_cfg));
  memset(&s_diag, 0, sizeof(s_diag));
  memset(&s_last_error, 0, sizeof(s_last_error));
  s_req_seq = 0u;
  s_last_submit_req_id = 0u;
  memset(&s_req_active, 0, sizeof(s_req_active));
  memset(&s_req_last, 0, sizeof(s_req_last));
  memset(s_req_hist, 0, sizeof(s_req_hist));
  s_req_hist_head = 0u;
  s_req_hist_count = 0u;
  s_rx_unexpected = 0u;
  s_rx_seq_mismatch = 0u;
  rs485_tx_queue_reset();
  s_nodes[0].addr = RS485M_NODE_X;
  s_nodes[1].addr = RS485M_NODE_Z;
  rs485_set_tx(0u);
  if (s_hu != NULL) {
    __HAL_UART_ENABLE_IT(s_hu, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(s_hu, UART_IT_ERR);
  }
}

void RS485M_Task(void)
{
  uint32_t now;
  uint8_t ch;
  uint8_t drained_rx = 0u;

  rs485_check_uart_errors();
  now = HAL_GetTick();

  if (s_rx_ring_overflow != 0u || s_rx_ring_error != 0u) {
    parser_reset();
    rs485_rx_ring_reset_protected();
    s_rx_last_tick_ms = now;
    rs485_check_uart_errors();
  }

  if (!s_waiting && !s_retry_pending && !s_tx_busy && s_tx_q_count != 0u) {
    (void)rs485_tx_try_start();
  }

  while (rs485_rx_pop_byte(&ch)) {
    feed_byte(ch);
    s_rx_last_tick_ms = HAL_GetTick();
    drained_rx = 1u;
  }

  while (s_hu != NULL && __HAL_UART_GET_FLAG(s_hu, UART_FLAG_RXNE) != RESET) {
    ch = (uint8_t)(s_hu->Instance->DR & 0xFFu);
    now = HAL_GetTick();

    if (s_rx_state != RX_WAIT_SOF0 &&
        tick_reached(now, s_rx_last_tick_ms + RS485_RX_FRAME_GAP_MS)) {
      s_diag.rx_timeout_reset++;
      diag_note_error(RS485_DIAG_ERR_GAP, s_rx_addr, s_rx_cmd, s_rx_len);
      parser_reset();
    }

    feed_byte(ch);
    s_rx_last_tick_ms = HAL_GetTick();
    drained_rx = 1u;
  }

  now = HAL_GetTick();
  if (!drained_rx &&
      s_rx_state != RX_WAIT_SOF0 &&
      tick_reached(now, s_rx_last_tick_ms + RS485_RX_FRAME_GAP_MS)) {
    s_diag.rx_timeout_reset++;
    diag_note_error(RS485_DIAG_ERR_GAP, s_rx_addr, s_rx_cmd, s_rx_len);
    parser_reset();
  }

  now = HAL_GetTick();

  if (s_waiting && tick_reached(now, s_wait_deadline_ms)) {
    uint8_t is_move_abs_timeout = (s_wait_cmd == RS485M_CMD_MOVE_ABS) ? 1u : 0u;

    s_diag.rsp_timeout++;

    /*
     * 允许重发的命令：先不判最终失败，改为 200ms 后重发同一帧。
     * MOVE_ABS 是绝对目标，本身幂等；MOVE_REL/HOME/SHAKE/RUN
     * 依赖从板重复请求缓存保证同一 SEQ 重发时只回放应答、不重复执行。
     */
    if (rs485_cmd_retryable(s_wait_cmd) && s_retry_left > 0u) {
      s_retry_pending = 1u;
      s_retry_due_ms = now + RS485_RETRY_DELAY_MS;
      s_retry_addr = s_wait_addr;
      s_retry_cmd = s_wait_cmd;
      s_retry_seq = s_wait_seq;

      s_waiting = 0u;
      s_wait_seq = 0u;
      parser_reset();
      s_rx_last_tick_ms = now;

#if RS485_LOG_RETRY_DETAIL
      LOG_Printf("[RS485] retry schedule addr=0x%02X cmd=0x%02X left=%u\r\n",
                 s_retry_addr, s_retry_cmd, s_retry_left);
#endif
      return;
    }

    {
      rs485m_node_cache_t *node = find_node(s_wait_addr);

      if (node != NULL) {
        uint8_t was_online = node->online;
        node->last_result = 0xFFu;
        node->last_cmd = s_wait_cmd;

        if (is_move_abs_timeout) {
          /*
           * MOVE_ABS 的应答偶发丢失时，从板可能已经收到命令并开始运动。
           * 这种情况下不要立即把轴判离线，而是保留最近状态，马上转为主动状态查询。
           */
          if (was_online) {
            LOG_Printf("[RS485] warn move-ack timeout addr=0x%02X cmd=0x%02X, poll status\r\n",
                       s_wait_addr, s_wait_cmd);
          }
        } else {
          node->online = 0u;
          if (was_online && (s_wait_cmd != RS485M_CMD_GET_STATUS)) {
            LOG_Printf("[RS485] timeout addr=0x%02X cmd=0x%02X\r\n", s_wait_addr, s_wait_cmd);
          }
        }
      }
    }

    {
      uint8_t idx = node_index_from_addr(s_wait_addr);
      if (idx < RS485M_NODE_COUNT) {
        if (!is_move_abs_timeout) {
          if (s_node_fail_streak[idx] < 255u) s_node_fail_streak[idx]++;
          if (s_node_timeout_streak[idx] < 255u) s_node_timeout_streak[idx]++;
        }
        /* MOVE_ABS 超时不代表轴离线，马上让下一次状态查询接管。 */
        s_node_next_poll_ms[idx] = is_move_abs_timeout ? now : (now + rs485_poll_interval_ms(idx));
      }
    }

    if (!is_move_abs_timeout) {
      diag_note_error(RS485_DIAG_ERR_TIMEOUT, s_wait_addr, s_wait_cmd, 0u);
    }

    parser_reset();
    s_rx_last_tick_ms = now;
    s_waiting = 0u;
    s_wait_seq = 0u;
    s_retry_pending = 0u;
    s_retry_seq = 0u;
    rs485_req_finalize(RS485M_REQ_STATE_TIMEOUT, 0xFFu);
    (void)rs485_tx_try_start();
  }

  now = HAL_GetTick();

  if (s_retry_pending &&
      tick_reached(now, s_retry_due_ms) &&
      !s_waiting &&
      !s_tx_busy &&
      s_tx_q_count == 0u) {

    if (rs485_send_raw(s_retry_frame, s_retry_frame_len) == 0) {
      s_retry_pending = 0u;
      if (s_retry_left > 0u) s_retry_left--;

      s_waiting = 1u;
      s_wait_addr = s_retry_addr;
      s_wait_cmd = s_retry_cmd;
      s_wait_seq = s_retry_seq;
      s_wait_deadline_ms = HAL_GetTick() + rs485_wait_timeout_ms(s_retry_cmd);
      s_diag.retry_count++;

#if RS485_LOG_RETRY_DETAIL
      LOG_Printf("[RS485] retry send addr=0x%02X cmd=0x%02X left=%u\r\n",
                 s_retry_addr, s_retry_cmd, s_retry_left);
#endif
    } else {
      /* 发送接口忙时不消耗重发次数，200ms 后继续尝试。 */
      s_retry_due_ms = now + RS485_RETRY_DELAY_MS;
    }

    return;
  }

  if (!s_waiting && !s_retry_pending) {
    uint8_t step;
    now = HAL_GetTick();
    for (step = 0u; step < 2u; ++step) {
      uint8_t idx = (uint8_t)((s_poll_slot + step) & 1u);
      uint8_t addr = s_nodes[idx].addr;
      if (!tick_reached(now, s_node_next_poll_ms[idx])) continue;
      s_poll_slot = (uint8_t)((idx + 1u) & 1u);
      if (RS485M_RequestStatus(addr) == 0) {
        s_node_next_poll_ms[idx] = now + rs485_poll_interval_ms(idx);
      } else {
        if (s_node_fail_streak[idx] < 255u) s_node_fail_streak[idx]++;
        s_node_next_poll_ms[idx] = now + rs485_poll_interval_ms(idx);
      }
      break;
    }
  }
}

int RS485M_RequestStatus(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_GET_STATUS, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_SetEnable(uint8_t addr, uint8_t enable)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = enable ? 1u : 0u;
  return send_request(addr, RS485M_CMD_SET_ENABLE, payload, RS485M_REQ_LEN_U8);
}

int RS485M_SetDir(uint8_t addr, uint8_t dir)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = dir ? 1u : 0u;
  return send_request(addr, RS485M_CMD_SET_DIR, payload, RS485M_REQ_LEN_U8);
}

int RS485M_SetMicro(uint8_t addr, uint8_t micro)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = micro;
  return send_request(addr, RS485M_CMD_SET_MICRO, payload, RS485M_REQ_LEN_U8);
}

int RS485M_SetMotion(uint8_t addr,
                       uint32_t cruise_hz,
                       uint32_t start_hz,
                       uint32_t acc_hz_per_s,
                       uint32_t dec_hz_per_s,
                       uint32_t short_threshold_steps,
                       uint32_t short_cruise_hz,
                       uint32_t short_start_hz,
                       uint32_t short_acc_hz_per_s,
                       uint32_t short_dec_hz_per_s)
{
  uint8_t payload[RS485M_REQ_LEN_SET_MOTION];
  wr_u32_le(&payload[RS485M_MOTION_OFF_CRUISE_HZ], cruise_hz);
  wr_u32_le(&payload[RS485M_MOTION_OFF_START_HZ], start_hz);
  wr_u32_le(&payload[RS485M_MOTION_OFF_ACC_HZ_PER_S], acc_hz_per_s);
  wr_u32_le(&payload[RS485M_MOTION_OFF_DEC_HZ_PER_S], dec_hz_per_s);
  wr_u32_le(&payload[RS485M_MOTION_OFF_SHORT_THRESHOLD], short_threshold_steps);
  wr_u32_le(&payload[RS485M_MOTION_OFF_SHORT_CRUISE_HZ], short_cruise_hz);
  wr_u32_le(&payload[RS485M_MOTION_OFF_SHORT_START_HZ], short_start_hz);
  wr_u32_le(&payload[RS485M_MOTION_OFF_SHORT_ACC_HZ_PER_S], short_acc_hz_per_s);
  wr_u32_le(&payload[RS485M_MOTION_OFF_SHORT_DEC_HZ_PER_S], short_dec_hz_per_s);
  return send_request(addr, RS485M_CMD_SET_MOTION, payload, RS485M_REQ_LEN_SET_MOTION);
}

int RS485M_SetHomeMotion(uint8_t addr,
                         uint32_t release_hz,
                         uint32_t fast_hz,
                         uint32_t backoff_hz,
                         uint32_t slow_hz,
                         uint32_t timeout_ms)
{
  uint8_t payload[RS485M_REQ_LEN_SET_HOME_MOTION];
  wr_u32_le(&payload[RS485M_HOME_MOTION_OFF_RELEASE_HZ], release_hz);
  wr_u32_le(&payload[RS485M_HOME_MOTION_OFF_FAST_HZ], fast_hz);
  wr_u32_le(&payload[RS485M_HOME_MOTION_OFF_BACKOFF_HZ], backoff_hz);
  wr_u32_le(&payload[RS485M_HOME_MOTION_OFF_SLOW_HZ], slow_hz);
  wr_u32_le(&payload[RS485M_HOME_MOTION_OFF_TIMEOUT_MS], timeout_ms);
  return send_request(addr, RS485M_CMD_SET_HOME_MOTION, payload, RS485M_REQ_LEN_SET_HOME_MOTION);
}

int RS485M_MoveRelative(uint8_t addr, int32_t delta_steps)
{
  uint8_t payload[RS485M_REQ_LEN_I32];
  wr_u32_le(&payload[RS485M_REQ_OFF_I32], (uint32_t)delta_steps);
  return send_request(addr, RS485M_CMD_MOVE_REL, payload, RS485M_REQ_LEN_I32);
}

int RS485M_MoveAbsolute(uint8_t addr, int32_t target_steps)
{
  uint8_t payload[RS485M_REQ_LEN_I32];
  wr_u32_le(&payload[RS485M_REQ_OFF_I32], (uint32_t)target_steps);
  return send_request(addr, RS485M_CMD_MOVE_ABS, payload, RS485M_REQ_LEN_I32);
}

int RS485M_Run(uint8_t addr, uint8_t run)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = run ? 1u : 0u;
  return send_request(addr, RS485M_CMD_RUN, payload, RS485M_REQ_LEN_U8);
}

int RS485M_Home(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_HOME, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_Stop(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_STOP, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_EStop(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_ESTOP, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_ClearFault(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_CLEAR_FAULT, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_SetPosition(uint8_t addr, int32_t pos_steps)
{
  uint8_t payload[RS485M_REQ_LEN_I32];
  wr_u32_le(&payload[RS485M_REQ_OFF_I32], (uint32_t)pos_steps);
  return send_request(addr, RS485M_CMD_SET_POS, payload, RS485M_REQ_LEN_I32);
}

int RS485M_SyncPosFromEncoder(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_SYNC_POS_FROM_ENCODER, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_SetTeachMode(uint8_t addr, uint8_t mode)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = mode;
  return send_request(addr, RS485M_CMD_TEACH_MODE, payload, RS485M_REQ_LEN_U8);
}

int RS485M_SetFreq(uint8_t addr, uint32_t hz)
{
  uint8_t payload[RS485M_REQ_LEN_U32];
  wr_u32_le(&payload[RS485M_REQ_OFF_U32], hz);
  return send_request(addr, RS485M_CMD_SET_FREQ, payload, RS485M_REQ_LEN_U32);
}

int RS485M_SetRpm(uint8_t addr, uint32_t rpm)
{
  uint8_t payload[RS485M_REQ_LEN_U32];
  wr_u32_le(&payload[RS485M_REQ_OFF_U32], rpm);
  return send_request(addr, RS485M_CMD_SET_RPM, payload, RS485M_REQ_LEN_U32);
}

int RS485M_SetSlipDetect(uint8_t addr, uint8_t enable)
{
  uint8_t payload[RS485M_REQ_LEN_U8];
  payload[RS485M_REQ_OFF_U8] = enable ? 1u : 0u;
  return send_request(addr, RS485M_CMD_SET_SLIP_DETECT, payload, RS485M_REQ_LEN_U8);
}

int RS485M_RequestDiag(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_GET_DIAG, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_RequestCfg(uint8_t addr)
{
  return send_request(addr, RS485M_CMD_GET_CFG, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_SaveCfgRemote(uint8_t addr)
{
  rs485m_remote_cfg_t *cfg = find_remote_cfg(addr);
  if (cfg != NULL) {
    cfg->dirty = 0u;
  }
  return send_request(addr, RS485M_CMD_SAVE_CFG, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_Shake(uint8_t addr, uint32_t amp_steps, uint32_t peak_hz, uint32_t duration_ms)
{
  uint8_t payload[RS485M_REQ_LEN_SHAKE];
  wr_u32_le(&payload[RS485M_SHAKE_OFF_AMP_STEPS], amp_steps);
  wr_u32_le(&payload[RS485M_SHAKE_OFF_PEAK_HZ], peak_hz);
  wr_u32_le(&payload[RS485M_SHAKE_OFF_DURATION_MS], duration_ms);
  return send_request(addr, RS485M_CMD_SHAKE, payload, RS485M_REQ_LEN_SHAKE);
}

int RS485M_ClearDiagRemote(uint8_t addr)
{
  rs485m_remote_diag_t *diag = find_remote_diag(addr);
  if (diag != NULL) memset(diag, 0, sizeof(*diag));
  return send_request(addr, RS485M_CMD_CLEAR_DIAG, NULL, RS485M_REQ_LEN_NONE);
}

int RS485M_WaitIdle(uint32_t timeout_ms)
{
  uint32_t deadline = HAL_GetTick() + timeout_ms;

  while (s_waiting || s_retry_pending || s_tx_busy || s_tx_q_count != 0u) {
    RS485M_Task();
    if (tick_reached(HAL_GetTick(), deadline)) {
      return -1;
    }
    __NOP();
  }
  return 0;
}

int RS485M_WaitResponse(uint8_t addr, uint8_t cmd, uint32_t timeout_ms, uint8_t *result_out)
{
  const rs485m_node_cache_t *node;
  uint32_t deadline = HAL_GetTick() + timeout_ms;

  while (s_waiting || s_retry_pending || s_tx_busy || s_tx_q_count != 0u) {
    RS485M_Task();
    if (tick_reached(HAL_GetTick(), deadline)) {
      return -1;
    }
    __NOP();
  }

  node = RS485M_GetNode(addr);
  if (node == NULL) return -2;
  if (node->last_cmd != cmd) return -2;
  if (node->last_result == 0xFFu) return -1;
  if (result_out != NULL) *result_out = node->last_result;
  return 0;
}

const rs485m_node_cache_t* RS485M_GetNode(uint8_t addr)
{
  return find_node(addr);
}

uint8_t RS485M_IsBusy(void)
{
  return (uint8_t)((s_waiting || s_retry_pending || s_tx_busy || s_tx_q_count != 0u) ? 1u : 0u);
}

void RS485M_DeferAllPolls(uint16_t ms)
{
  uint32_t now = HAL_GetTick();
  uint8_t i;

  for (i = 0u; i < RS485M_NODE_COUNT; ++i) {
    s_node_next_poll_ms[i] = now + (uint32_t)ms;
  }
}

uint8_t RS485M_GetWaitingAddr(void)
{
  return s_wait_addr;
}

const rs485_diag_t* RS485M_GetDiag(void)
{
  return &s_diag;
}

void RS485M_GetLocalStaleStats(uint32_t *unexpected_out, uint32_t *seq_mismatch_out)
{
  if (unexpected_out != NULL) *unexpected_out = s_rx_unexpected;
  if (seq_mismatch_out != NULL) *seq_mismatch_out = s_rx_seq_mismatch;
}

const diag_last_error_t* RS485M_GetLastError(void)
{
  return &s_last_error;
}

void RS485M_ClearDiag(void)
{
  memset(&s_diag, 0, sizeof(s_diag));
  memset(&s_last_error, 0, sizeof(s_last_error));
  s_req_seq = 0u;
  s_last_submit_req_id = 0u;
  memset(&s_req_active, 0, sizeof(s_req_active));
  memset(&s_req_last, 0, sizeof(s_req_last));
  memset(s_req_hist, 0, sizeof(s_req_hist));
  s_req_hist_head = 0u;
  s_req_hist_count = 0u;
  s_rx_unexpected = 0u;
  s_rx_seq_mismatch = 0u;
  rs485_tx_queue_reset();
  memset(s_remote_diag, 0, sizeof(s_remote_diag));
}

uint32_t RS485M_GetLastSubmitReqId(void)
{
  return s_last_submit_req_id;
}

const rs485m_req_info_t* RS485M_GetActiveReq(void)
{
  return (s_req_active.req_id != 0u) ? &s_req_active : NULL;
}

const rs485m_req_info_t* RS485M_GetLastReq(void)
{
  return (s_req_last.req_id != 0u) ? &s_req_last : NULL;
}

int RS485M_GetReqInfo(uint32_t req_id, rs485m_req_info_t *out)
{
  uint8_t i;

  if (out == NULL || req_id == 0u) return -1;
  if (s_req_active.req_id == req_id) {
    *out = s_req_active;
    return 0;
  }
  if (s_req_last.req_id == req_id) {
    *out = s_req_last;
    return 0;
  }
  for (i = 0u; i < s_req_hist_count; ++i) {
    uint8_t idx = (uint8_t)((s_req_hist_head + RS485_REQ_HIST_DEPTH - 1u - i) % RS485_REQ_HIST_DEPTH);
    if (s_req_hist[idx].req_id == req_id) {
      *out = s_req_hist[idx];
      return 0;
    }
  }
  return -2;
}

const rs485m_remote_diag_t* RS485M_GetRemoteDiag(uint8_t addr)
{
  return find_remote_diag(addr);
}

const rs485m_remote_cfg_t* RS485M_GetRemoteCfg(uint8_t addr)
{
  return find_remote_cfg(addr);
}
