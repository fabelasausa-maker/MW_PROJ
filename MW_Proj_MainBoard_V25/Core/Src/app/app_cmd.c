#include "app/app_cmd.h"
#include "app/app.h"
#include "drv/drv_pump.h"
#include "drv/drv_sensors.h"
#include "drv/drv_valve.h"
#include "bsp/bsp_board.h"
#include "svc/svc_params.h"
#include "svc/svc_rs485_master.h"
#include <ctype.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#ifndef CMD_RXBUF_SZ
#define CMD_RXBUF_SZ 256u
#endif

typedef struct {
  UART_HandleTypeDef *hu;
  uint8_t rx[CMD_RXBUF_SZ];
  volatile uint16_t rd;
  char line[64];
  uint8_t lw;
  uint8_t enabled;
} cmd_uart_ctx_t;

typedef struct {
  uint8_t port_idx;
  char line[64];
} cmd_line_item_t;

static cmd_uart_ctx_t s_ports[2];
static UART_HandleTypeDef *s_debug_hu = 0;
static UART_HandleTypeDef *s_screen_hu = 0;
static UART_HandleTypeDef *s_reply_hu = 0;
static UART_HandleTypeDef *s_proc_report_hu = 0;
static uint8_t s_auto_log_enabled = 0u;

#define CMD_LINE_MAX     ((uint8_t)sizeof(s_ports[0].line))
#define CMD_LINE_Q_DEPTH 8u
#define APP_RS485_WAIT_IDLE_MS 3000u /* 配合底层自动重发：600+200+600+200+600≈2200ms，统一放宽到3000ms */

static cmd_line_item_t s_line_q[CMD_LINE_Q_DEPTH];
static volatile uint8_t s_line_q_wr = 0u;
static volatile uint8_t s_line_q_rd = 0u;
static volatile uint8_t s_line_q_count = 0u;
static volatile uint8_t s_line_too_long_pending = 0u;
static volatile uint8_t s_line_q_overflow_pending = 0u;

/* 坐标统一说明：
 * 1) 从板维护的 position_steps 就是“机械坐标”，后续统一按机械坐标理解。
 * 2) 回零完成后，机械坐标原点为 0。
 * 3) DIR=0 表示逆时针旋转，同时定义为机械负向移动，position_steps 减少；
 *    DIR=1 表示顺时针旋转，同时定义为机械正向移动，position_steps 增加。
 * 4) 允许机械坐标为负值：若回零后继续按 DIR=0 方向移动，坐标会从 0 变为负数。
 * 5) 主板保留“用户虚拟坐标”：用于串口/HMI输入显示与机械坐标之间做方向映射。
 *    AXIS_USER_SIGN=0 表示用户正方向等于机械正方向；
 *    AXIS_USER_SIGN=1 表示用户正方向等于机械负方向。
 * 6) 当前默认 1，用户正方向与机械方向相反，用于兼容旧版方向效果。 */
#define AXIS_USER_SIGN_X   1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */
#define AXIS_USER_SIGN_Z   1u  /* 当前默认1：用户正方向与机械方向相反，用于兼容旧版方向效果 */

/* 轴向距离换算说明（当前机构口径）：
 * 1) XPm.s / ZPm.s 仍然属于“轴刻度”绝对定位命令，不是 mm 命令。
 * 2) X 轴：XP1 表示移动到 1.0 轴刻度位置，对应约 200.0 mm（20 cm）。
 *    换算关系：100 个整步 = 200.0 mm，因此 1 个整步 = 2.0 mm。
 * 3) Z 轴：ZP1 表示移动到 1.0 轴刻度位置，对应约 10.0 mm。
 *    换算关系：100 个整步 = 10.0 mm，因此 1 个整步 = 0.1 mm。
 * 4) XPM/ZPM 与 XMM/ZMM 为“毫米命令口径”：整数表示 mm，
 *    例如 XPM585 = 到达用户坐标 585.0 mm，XMM90 = 相对移动 +90.0 mm。
 *    同时兼容 1 位小数文本，例如 XPM58.5、ZMM-0.5。
 * 5) 板位配置结构体内部仍使用 mm10 保存：5850 表示 585.0mm。 */
#define AXIS_X_MM10_PER_100_FULLSTEP   (2000) /* 200.0 mm = 2000 个 0.1mm */
#define AXIS_Z_MM10_PER_100_FULLSTEP   (100)  /*  10.0 mm =  100 个 0.1mm */

static const rs485m_node_cache_t* axis_node(uint8_t addr);
static const char* rs485_result_name(uint8_t result);
static const char* basp_mode_name(uint8_t mode);
static const char* seq_clean_mode_name(uint8_t mode);
static void axis_format_mm10_text(int32_t mm10, char *buf, size_t buf_sz);

static UART_HandleTypeDef* cmd_reply_uart(void)
{
  if (s_reply_hu != NULL) return s_reply_hu;
  if (s_debug_hu != NULL) return s_debug_hu;
  return s_screen_hu;
}

static UART_HandleTypeDef* cmd_proc_report_uart(void)
{
  if (s_proc_report_hu != NULL) return s_proc_report_hu;
  return cmd_reply_uart();
}

static UART_HandleTypeDef* cmd_capture_proc_report_uart(void)
{
  UART_HandleTypeDef *prev = s_proc_report_hu;
  if (!APP_IsWorkflowActive()) {
    s_proc_report_hu = cmd_reply_uart();
  }
  return prev;
}

static void cmd_restore_proc_report_uart_on_error(UART_HandleTypeDef *prev, int rc)
{
  if (rc != 0) {
    s_proc_report_hu = prev;
  }
}

static void tx_str_to(UART_HandleTypeDef *hu, const char *s)
{
  if (!hu || !s) return;
  HAL_UART_Transmit(hu, (uint8_t*)s, (uint16_t)strlen(s), 100u);
}

static void tx_str(const char *s)
{
  tx_str_to(cmd_reply_uart(), s);
}

static void tx_printf_to(UART_HandleTypeDef *hu, const char *fmt, ...)
{
  char buf[220];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n <= 0 || hu == NULL) return;
  if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
  HAL_UART_Transmit(hu, (uint8_t*)buf, (uint16_t)n, 100u);
}

static void tx_printf(const char *fmt, ...)
{
  char buf[220];
  va_list ap;
  int n;
  UART_HandleTypeDef *hu;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  hu = cmd_reply_uart();
  if (n <= 0 || hu == NULL) return;
  if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
  HAL_UART_Transmit(hu, (uint8_t*)buf, (uint16_t)n, 100u);
}

static uint8_t eq_icase
(const char *a, const char *b)
{
  while (*a && *b) {
    if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return 0u;
    a++;
    b++;
  }
  return ((*a == '\0') && (*b == '\0')) ? 1u : 0u;
}

static uint8_t axis_addr_from_char(char axis_ch, uint8_t *addr)
{
  char up = (char)toupper((unsigned char)axis_ch);

  if (addr == NULL) return 0u;
  if (up == 'X') {
    *addr = RS485M_NODE_X;
    return 1u;
  }
  if (up == 'Z') {
    *addr = RS485M_NODE_Z;
    return 1u;
  }
  return 0u;
}

static char axis_name(uint8_t addr)
{
  return (addr == RS485M_NODE_Z) ? 'Z' : 'X';
}

static uint32_t axis_micro_divisor(uint8_t micro)
{
  switch (micro) {
    case 4u:  return 4u;
    case 8u:  return 8u;
    case 16u: return 16u;
    case 32u: return 32u;
    default:  return 8u;
  }
}

static int axis_micro_value_valid(unsigned long micro_value)
{
  switch (micro_value) {
    case 4ul:
    case 8ul:
    case 16ul:
    case 32ul:
      return 1;
    default:
      return 0;
  }
}

static uint32_t axis_major_tick_steps(uint8_t micro_code)
{
  return 100u * axis_micro_divisor(micro_code);
}

static const char* axis_state_name(uint8_t state)
{
  switch (state) {
    case RS485M_STATE_DISABLED:   return "DISABLED";
    case RS485M_STATE_IDLE:       return "IDLE";
    case RS485M_STATE_CONTINUOUS: return "CONT";
    case RS485M_STATE_MOVE:       return "MOVE";
    case RS485M_STATE_HOMING:     return "HOMING";
    case RS485M_STATE_FAULT:      return "FAULT";
    case RS485M_STATE_SHAKE:      return "SHAKE";
    default:                      return "UNKNOWN";
  }
}

static int32_t axis_user_sign(uint8_t addr)
{
  /* 宏值采用 0/1，函数内部再换算成数学符号：
   * 0 -> +1，同向；1 -> -1，反向。 */
  if (addr == RS485M_NODE_X) return AXIS_USER_SIGN_X ? -1 : 1;
  if (addr == RS485M_NODE_Z) return AXIS_USER_SIGN_Z ? -1 : 1;
  return 1;
}

static int32_t axis_machine_to_user(uint8_t addr, int32_t machine_steps)
{
  int64_t v = (int64_t)machine_steps * (int64_t)axis_user_sign(addr);
  if (v > INT32_MAX) v = INT32_MAX;
  if (v < INT32_MIN) v = INT32_MIN;
  return (int32_t)v;
}

static int32_t axis_user_to_machine(uint8_t addr, int32_t user_steps)
{
  int64_t v = (int64_t)user_steps * (int64_t)axis_user_sign(addr);
  if (v > INT32_MAX) v = INT32_MAX;
  if (v < INT32_MIN) v = INT32_MIN;
  return (int32_t)v;
}

static int axis_parse_mm10(const char *text, int32_t *mm10_out)
{
  long major;
  long frac = 0;
  char *endptr;

  if (text == NULL || mm10_out == NULL) return -1;

  major = strtol(text, &endptr, 10);
  if (endptr == text) return -1;
  if (major < 0) return -1;

  if (*endptr == '.') {
    if (!isdigit((unsigned char)endptr[1])) return -1;
    frac = endptr[1] - '0';
    endptr += 2;
    if (*endptr != '\0') return -1;
  } else if (*endptr != '\0') {
    return -1;
  }

  /* 串口轴命令恢复为毫米口径：585 -> 585.0mm，90 -> 90.0mm。 */
  if (major > (INT32_MAX / 10)) return -1;
  *mm10_out = (int32_t)(major * 10 + frac);
  return 0;
}

static int axis_parse_raw_mm10(const char *text, int32_t *mm10_out)
{
  long major;
  long frac = 0;
  char *endptr;

  if (text == NULL || mm10_out == NULL) return -1;

  major = strtol(text, &endptr, 10);
  if (endptr == text) return -1;
  if (major < 0) return -1;

  if (*endptr == '.') {
    /* 带小数点时按毫米文本解释：58.5 -> 585(mm10)。 */
    if (!isdigit((unsigned char)endptr[1])) return -1;
    frac = endptr[1] - '0';
    endptr += 2;
    if (*endptr != '\0') return -1;
    if (major > (INT32_MAX / 10)) return -1;
    *mm10_out = (int32_t)(major * 10 + frac);
    return 0;
  }

  if (*endptr != '\0') return -1;

  /* 配置命令专用原始口径：1600=160.0mm 或 160.0=160.0mm。 */
  if (major > INT32_MAX) return -1;
  *mm10_out = (int32_t)major;
  return 0;
}

static int axis_parse_mm10_signed(const char *text, int32_t *mm10_out)
{
  int sign = 1;
  int32_t abs_mm10 = 0;

  if (text == NULL || mm10_out == NULL) return -1;
  if (*text == '+') {
    text++;
  } else if (*text == '-') {
    sign = -1;
    text++;
  }

  if (axis_parse_mm10(text, &abs_mm10) != 0) return -1;
  if ((sign < 0) && (abs_mm10 == INT32_MIN)) return -1;

  *mm10_out = (sign > 0) ? abs_mm10 : -abs_mm10;
  return 0;
}

static void format_dec1(char *buf, size_t buf_sz, uint16_t v10)
{
  if (buf == NULL || buf_sz == 0u) return;
  snprintf(buf, buf_sz, "%u.%u", (unsigned)(v10 / 10u), (unsigned)(v10 % 10u));
}

static int normalize_layout_token(const char *tok, char *layout_code, size_t layout_sz)
{
  if (tok == NULL || layout_code == NULL || layout_sz < 4u) return -1;

  /* 新口径：A8=8针/12行，A12=12针/8行。兼容旧命令：A1->A12，A2->A8。 */
  if ((tok[0] == 'A' || tok[0] == 'a') && tok[1] == '8' && tok[2] == '\0') {
    strcpy(layout_code, "A8");
    return 0;
  }
  if ((tok[0] == 'A' || tok[0] == 'a') && tok[1] == '1' && tok[2] == '2' && tok[3] == '\0') {
    strcpy(layout_code, "A12");
    return 0;
  }
  if ((tok[0] == 'A' || tok[0] == 'a') && tok[1] == '1' && tok[2] == '\0') {
    strcpy(layout_code, "A12");
    return 0;
  }
  if ((tok[0] == 'A' || tok[0] == 'a') && tok[1] == '2' && tok[2] == '\0') {
    strcpy(layout_code, "A8");
    return 0;
  }
  return -1;
}

static int parse_layout_prefix(const char **spec, char *layout_code, size_t layout_sz)
{
  char tok[4];
  const char *p;

  if (spec == NULL || *spec == NULL || layout_code == NULL || layout_sz < 4u) return -1;
  strcpy(layout_code, "A12");  /* 默认保持旧 A1 行为：12针。 */

  p = *spec;
  if (!(p[0] == 'A' || p[0] == 'a')) return 0;

  if (p[1] == '8' && p[2] == ',') {
    strcpy(tok, "A8");
    if (normalize_layout_token(tok, layout_code, layout_sz) != 0) return -1;
    *spec = p + 3;
    return 0;
  }
  if (p[1] == '1' && p[2] == '2' && p[3] == ',') {
    strcpy(tok, "A12");
    if (normalize_layout_token(tok, layout_code, layout_sz) != 0) return -1;
    *spec = p + 4;
    return 0;
  }
  if ((p[1] == '1' || p[1] == '2') && p[2] == ',') {
    tok[0] = 'A';
    tok[1] = p[1];
    tok[2] = '\0';
    if (normalize_layout_token(tok, layout_code, layout_sz) != 0) return -1;
    *spec = p + 3;
    return 0;
  }

  return -1;
}

static int parse_seq_u32_token(const char *tok, unsigned long *out);

static int parse_rwc_line(const char *spec, app_row_wash_cfg_t *cfg)
{
  char buf[96];
  char *tok;
  unsigned long pct;
  int32_t mm10;
  int32_t sec10;
  int field = 0;

  if (spec == NULL || cfg == NULL) return -1;
  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';

  memset(cfg, 0, sizeof(*cfg));
  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '	')) tok++;
    if (field == 0) {
      if (axis_parse_mm10(tok, &mm10) != 0 || mm10 <= 0) return -1;
      cfg->z_major10 = (uint16_t)mm10;
    } else if (field == 1) {
      if (parse_seq_u32_token(tok, &pct) != 0 || pct > 100ul) return -1;
      cfg->feed_pct = (uint8_t)pct;
    } else if (field == 2) {
      if (axis_parse_mm10(tok, &sec10) != 0 || sec10 <= 0) return -1;
      cfg->feed_time_t10 = (uint16_t)sec10;
    } else if (field == 3) {
      if (parse_seq_u32_token(tok, &pct) != 0 || pct > 100ul) return -1;
      cfg->waste_pct = (uint8_t)pct;
    } else if (field == 4) {
      if (axis_parse_mm10(tok, &sec10) != 0 || sec10 <= 0) return -1;
      cfg->waste_time_t10 = (uint16_t)sec10;
    } else if (field == 5) {
      if (axis_parse_mm10(tok, &mm10) != 0 || mm10 <= 0) return -1;
      cfg->z_return_major10 = (uint16_t)mm10;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }
  return (field == 6) ? 0 : -1;
}

static int parse_so_time_t10(const char *spec, uint16_t *time_t10)
{
  int32_t t10;

  if (spec == NULL || time_t10 == NULL) return -1;
  while ((*spec == ' ') || (*spec == '	')) spec++;
  if (*spec == '\0') return -1;
  if (axis_parse_mm10(spec, &t10) != 0 || t10 <= 0 || t10 > 65535) return -1;
  *time_t10 = (uint16_t)t10;
  return 0;
}

static int parse_drc_line(const char *spec, app_drain_cfg_t *cfg)
{
  char buf[96];
  char *tok;
  unsigned long pct;
  int32_t mm10;
  int field = 0;
  const app_drain_cfg_t *cur;

  if (spec == NULL || cfg == NULL) return -1;
  cur = APP_GetDrainConfig();
  if (cur == NULL) return -1;
  *cfg = *cur; /* 第 6 个参数省略时，废液泵保持当前值不变 */
  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';

  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '	')) tok++;
    if (field == 0) {
      if (axis_parse_raw_mm10(tok, &mm10) != 0 || mm10 <= 0 || mm10 > 65535) return -1;
      cfg->x_target_mm10 = (uint16_t)mm10;
    } else if (field == 1) {
      if (axis_parse_raw_mm10(tok, &mm10) != 0 || mm10 <= 0 || mm10 > 65535) return -1;
      cfg->z_work_mm10 = (uint16_t)mm10;
    } else if (field == 2) {
      if ((tok[0] == 'V' || tok[0] == 'v') && tok[1] != '\0') tok++;
      if (strcmp(tok, "11") == 0 || strcmp(tok, "1") == 0) cfg->valve_index = 1u;
      else if (strcmp(tok, "21") == 0 || strcmp(tok, "2") == 0) cfg->valve_index = 2u;
      else if (strcmp(tok, "31") == 0 || strcmp(tok, "3") == 0) cfg->valve_index = 3u;
      else return -1;
    } else if (field == 3) {
      if (parse_seq_u32_token(tok, &pct) != 0 || pct > 100ul) return -1;
      cfg->feed_pct = (uint8_t)pct;
    } else if (field == 4) {
      if (axis_parse_raw_mm10(tok, &mm10) != 0 || mm10 <= 0 || mm10 > 65535) return -1;
      cfg->feed_time_t10 = (uint16_t)mm10;
    } else if (field == 5) {
      if (parse_seq_u32_token(tok, &pct) != 0 || pct > 100ul) return -1;
      cfg->waste_pct = (uint8_t)pct;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }
  return (field == 5 || field == 6) ? 0 : -1;
}

static void print_row_wash_cfg(void)
{
  const app_row_wash_cfg_t *cfg = APP_GetRowWashConfig();
  char z[16], pt[16], wt[16], zr[16];
  if (cfg == NULL) {
    tx_str("ERR RWC CFG\r\n");
    return;
  }
  format_dec1(z, sizeof(z), cfg->z_major10);
  format_dec1(pt, sizeof(pt), cfg->feed_time_t10);
  format_dec1(wt, sizeof(wt), cfg->waste_time_t10);
  format_dec1(zr, sizeof(zr), cfg->z_return_major10);
  tx_printf("RWC Z=%s P=%u PT=%s W=%u WT=%s ZR=%s\r\n",
            z,
            (unsigned)cfg->feed_pct,
            pt,
            (unsigned)cfg->waste_pct,
            wt,
            zr);
}

static const char* shake_level_name(uint8_t level)
{
  switch (level) {
    case 0u: return "WEAK";
    case 1u: return "MID";
    case 2u: return "STRONG";
    default: return "UNK";
  }
}

static void print_shake_level(uint8_t level)
{
  const app_shake_cfg_t *cfg = APP_GetShakeLevelConfig(level);
  char amp[16], t[16], st[16];

  if (cfg == NULL) return;
  format_dec1(amp, sizeof(amp), cfg->amp_mm10);
  format_dec1(t, sizeof(t), cfg->shake_time_t10);
  format_dec1(st, sizeof(st), cfg->settle_time_t10);
  tx_printf("SK%u %-6s A=%s SPD=%lu T=%s ST=%s\r\n",
            (unsigned)level,
            shake_level_name(level),
            amp,
            (unsigned long)cfg->speed_hz,
            t,
            st);
}

static void print_shake_levels(void)
{
  print_shake_level(0u);
  print_shake_level(1u);
  print_shake_level(2u);
}

static int parse_skc_line(const char *line, uint8_t *level, app_shake_cfg_t *cfg)
{
  unsigned long amp = 0ul, speed = 0ul, shake_t = 0ul, settle_t = 0ul;
  char extra = '\0';

  if (line == NULL || level == NULL || cfg == NULL) return -1;
  if (!((toupper((unsigned char)line[0]) == 'S') &&
        (toupper((unsigned char)line[1]) == 'K') &&
        (toupper((unsigned char)line[2]) == 'C'))) return -1;
  if (line[3] < '0' || line[3] > '2' || line[4] != ',') return -1;

  if (sscanf(line + 5, "%lu,%lu,%lu,%lu%c", &amp, &speed, &shake_t, &settle_t, &extra) != 4) {
    return -1;
  }
  if (amp > 65535ul || speed > 0xFFFFFFFFul || shake_t > 65535ul || settle_t > 65535ul) {
    return -1;
  }

  *level = (uint8_t)(line[3] - '0');
  cfg->amp_mm10 = (uint16_t)amp;
  cfg->speed_hz = (uint32_t)speed;
  cfg->shake_time_t10 = (uint16_t)shake_t;
  cfg->settle_time_t10 = (uint16_t)settle_t;
  return 0;
}

static void print_soak_cmd_help(void)
{
  tx_str("SO fmt=SO15 / SO15.5  UNIT=s, timer starts after XH+ZH both done\r\n");
}

static void print_drain_cfg(void)
{
  const app_drain_cfg_t *cfg = APP_GetDrainConfig();
  char x[16], z[16], t[16];
  if (cfg == NULL) {
    tx_str("ERR DRC CFG\r\n");
    return;
  }
  axis_format_mm10_text((int32_t)cfg->x_target_mm10, x, sizeof(x));
  axis_format_mm10_text((int32_t)cfg->z_work_mm10, z, sizeof(z));
  format_dec1(t, sizeof(t), cfg->feed_time_t10);
  tx_printf("DRC X=%s Z=%s V=V%u1 P=%u T=%s W=%u\r\n",
            x,
            z,
            (unsigned)cfg->valve_index,
            (unsigned)cfg->feed_pct,
            t,
            (unsigned)cfg->waste_pct);
}

static void print_plate_layout_cfg(const char *layout_code)
{
  app_plate_layout_cfg_t cfg;
  char x[16], even[16], odd[16];

  if (layout_code == NULL || APP_GetPlateLayoutConfig(layout_code, &cfg) != 0) {
    tx_str("ERR PWC CFG\r\n");
    return;
  }

  axis_format_mm10_text(cfg.x_start_mm10, x, sizeof(x));
  format_dec1(even, sizeof(even), cfg.step_even_mm10);
  format_dec1(odd, sizeof(odd), cfg.step_odd_mm10);
  tx_printf("PWC %s X=%s XE=%s XO=%s\r\n",
            layout_code,
            x,
            even,
            odd);
}

static void print_all_plate_layout_cfg(void)
{
  print_plate_layout_cfg("A8");
  print_plate_layout_cfg("A12");
}

static int parse_bfill_line(const char *spec, char *layout_code, size_t layout_sz, uint16_t *rowmask, uint16_t *ul_per_hole, uint8_t *liquid_id)
{
  char buf[96];
  char *tok;
  unsigned long v;
  int field = 0;

  if (spec == NULL || layout_code == NULL || rowmask == NULL || ul_per_hole == NULL || liquid_id == NULL || layout_sz < 4u) return -1;
  if (parse_layout_prefix(&spec, layout_code, layout_sz) != 0) return -1;

  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';
  tok = strtok(buf, ",");
  while (tok != NULL) {
    char *endptr;
    while ((*tok == ' ') || (*tok == '\t')) tok++;
    if (*tok == '\0') return -1;
    v = strtoul(tok, &endptr, 10);
    if (endptr == tok) return -1;
    while ((*endptr == ' ') || (*endptr == '\t')) endptr++;
    if (*endptr != '\0') return -1;

    if (field == 0) {
      if (v == 0ul || v > 4095ul) return -1;
      *rowmask = (uint16_t)v;
    } else if (field == 1) {
      /* BFILL 是加液命令，单独 BFILL 与 SEQ 保持一致：禁止 0uL 空流程。 */
      if (v == 0ul || v > 5000ul) return -1;
      *ul_per_hole = (uint16_t)v;
    } else if (field == 2) {
      if (v > 2ul) return -1;
      *liquid_id = (uint8_t)v;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }

  return (field == 3) ? 0 : -1;
}

static int parse_basp_line(const char *spec, char *layout_code, size_t layout_sz, uint16_t *rowmask, uint8_t *mode, uint16_t *point_time_s)
{
  char buf[96];
  char *tok;
  unsigned long v;
  int field = 0;

  if (spec == NULL || layout_code == NULL || rowmask == NULL || mode == NULL || point_time_s == NULL || layout_sz < 4u) return -1;
  if (parse_layout_prefix(&spec, layout_code, layout_sz) != 0) return -1;

  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';
  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '\t')) tok++;
    if (parse_seq_u32_token(tok, &v) != 0) return -1;

    if (field == 0) {
      if (v == 0ul || v > 4095ul) return -1;
      *rowmask = (uint16_t)v;
    } else if (field == 1) {
      if (v > 2ul) return -1;
      *mode = (uint8_t)v;
    } else if (field == 2) {
      if (v == 0ul || v > 3600ul) return -1;
      *point_time_s = (uint16_t)v;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }

  return (field == 3) ? 0 : -1;
}

static int parse_seq_u32_token(const char *tok, unsigned long *out)
{
  char *endptr;

  if (tok == NULL || out == NULL) return -1;
  while ((*tok == ' ') || (*tok == '\t')) tok++;
  if (*tok == '\0') return -1;

  *out = strtoul(tok, &endptr, 10);
  while ((*endptr == ' ') || (*endptr == '\t')) endptr++;
  return (*endptr == '\0') ? 0 : -1;
}

static int parse_seq_line(const char *spec, app_seq_cfg_t *cfg)
{
  char buf[128];
  char *tok;
  unsigned long v;
  int field = 0;

  if (spec == NULL || cfg == NULL) return -1;
  while ((*spec == ' ') || (*spec == '\t')) spec++;
  if (*spec == ',') spec++;

  memset(cfg, 0, sizeof(*cfg));
  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';

  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '\t')) tok++;

    if (field == 0) {
      if (normalize_layout_token(tok, cfg->layout_code, sizeof(cfg->layout_code)) != 0) return -1;
    } else {
      if (parse_seq_u32_token(tok, &v) != 0) return -1;
      switch (field) {
        case 1:
          if (v == 0ul || v > 4095ul) return -1;
          cfg->rowmask = (uint16_t)v;
          break;
        case 2:
          if (v == 0ul || v > 5000ul) return -1;
          cfg->ul_per_hole = (uint16_t)v;
          break;
        case 3:
          if (v > 2ul) return -1;
          cfg->liquid_id = (uint8_t)v;
          break;
        case 4:
          if (v > 2ul) return -1;
          cfg->clean_mode = (uint8_t)v;
          break;
        case 5:
          if (v > 3600ul) return -1;
          cfg->soak_time_s = (uint16_t)v;
          break;
        case 6:
          if (v > 2ul) return -1;
          cfg->shake_level = (uint8_t)v;
          break;
        case 7:
          if (v > 2ul) return -1;
          cfg->asp_mode = (uint8_t)v;
          break;
        case 8:
          if (v == 0ul || v > 3600ul) return -1;
          cfg->asp_time_s = (uint16_t)v;
          break;
        case 9:
          if (v == 0ul || v > 5ul) return -1;
          cfg->cycles = (uint8_t)v;
          break;
        default:
          return -1;
      }
    }

    field++;
    tok = strtok(NULL, ",");
  }

  /* 新版 SEQ 不再兼容旧格式，必须包含 clean_mode 字段：
   * SEQ,A12,rowmask,ul,liq,clean_mode,soak_s,sk,asp_mode,asp_s,cycles */
  if (field != 10) return -1;

  if ((cfg->clean_mode == 0u || cfg->clean_mode == 2u) && cfg->soak_time_s == 0u) {
    return -1;
  }

  return 0;
}

static uint16_t seq_rowmask_max_for_layout(const char *layout_code)
{
  if (layout_code == NULL) return 0u;

  /* 当前板型定义：
   * A12 = 12针，对应 8 行，rowmask 有效 bit0~bit7，最大 255(0x00FF)；
   * A8  = 8针，对应 12 行，rowmask 有效 bit0~bit11，最大 4095(0x0FFF)。
   */
  if ((layout_code[0] == 'A' || layout_code[0] == 'a') &&
      layout_code[1] == '1' && layout_code[2] == '2' && layout_code[3] == '\0') {
    return 0x00FFu;
  }
  if ((layout_code[0] == 'A' || layout_code[0] == 'a') &&
      layout_code[1] == '8' && layout_code[2] == '\0') {
    return 0x0FFFu;
  }

  return 0u;
}

static void print_seq_rowmask_hint(const app_seq_cfg_t *cfg)
{
  uint16_t max_mask = 0u;

  if (cfg != NULL) {
    max_mask = seq_rowmask_max_for_layout(cfg->layout_code);
  }

  if (max_mask != 0u) {
    tx_printf("ERR SEQ ROWMASK %s max=%u; A12 all=255, A8 all=4095\r\n",
              cfg->layout_code,
              (unsigned)max_mask);
  } else {
    tx_str("ERR SEQ ROWMASK; A12 all=255, A8 all=4095\r\n");
  }
}

static void print_seq_cfg(void)
{
  const app_seq_cfg_t *cfg = APP_GetSequenceConfig();

  if (cfg == NULL) {
    tx_str("SEQ NONE\r\n");
    tx_str("SEQ fmt=SEQ,A12,rowmask,ul,liq,clean_mode,soak_s,sk_level,asp_mode,asp_s,cycles; clean_mode 0=soak 1=shake 2=soak+shake; A12 all=255, A8 all=4095\r\n");
    return;
  }

  tx_printf("SEQ %s ROWMASK=%u UL=%u LIQ=%u CMODE=%u(%s) SOAK=%us SK=%u ASPMODE=%u(%s) ASPT=%us CYC=%u\r\n",
            cfg->layout_code,
            (unsigned)cfg->rowmask,
            (unsigned)cfg->ul_per_hole,
            (unsigned)cfg->liquid_id,
            (unsigned)cfg->clean_mode,
            seq_clean_mode_name(cfg->clean_mode),
            (unsigned)cfg->soak_time_s,
            (unsigned)cfg->shake_level,
            (unsigned)cfg->asp_mode,
            basp_mode_name(cfg->asp_mode),
            (unsigned)cfg->asp_time_s,
            (unsigned)cfg->cycles);
}

static const char* seq_clean_mode_name(uint8_t mode)
{
  switch (mode) {
    case 0u: return "soak";
    case 1u: return "shake";
    case 2u: return "soak+shake";
    default: return "unknown";
  }
}

static const char* basp_mode_name(uint8_t mode)
{
  switch (mode) {
    case 0u: return "single";
    case 1u: return "double";
    case 2u: return "triple";
    default: return "unknown";
  }
}

static const char* basp_point_name(uint8_t mode, uint8_t point_index)
{
  if (mode == 0u) {
    return (point_index == 0u) ? "center" : "na";
  }
  if (mode == 1u) {
    if (point_index == 0u) return "front";
    if (point_index == 1u) return "back";
    return "na";
  }
  if (mode == 2u) {
    if (point_index == 0u) return "center";
    if (point_index == 1u) return "front";
    if (point_index == 2u) return "back";
    return "na";
  }
  return "na";
}

static void print_basp_plan(void)
{
  const app_batch_aspirate_plan_t *plan = APP_GetBatchAspiratePlan();
  uint8_t i;
  uint8_t j;
  int32_t x;

  if (plan == NULL) {
    tx_str("BASP NONE\r\n");
    tx_str("BASP fmt=BASPA12,rowmask,mode,time / BASPA8,rowmask,mode,time; mode 0=center 1=front+back 2=center+front+back; time=seconds per point\r\n");
    return;
  }

  tx_printf("BASP %s ROWMASK=%u ROWS=%u MODE=%u(%s) POINTS=%u POINT_T=%us ZSAFE=%u ZSHIFT=%u ZASP=%u\r\n",
            plan->layout_code,
            (unsigned)plan->rowmask,
            (unsigned)plan->row_count,
            (unsigned)plan->mode,
            basp_mode_name(plan->mode),
            (unsigned)plan->point_count,
            (unsigned)plan->point_time_s,
            (unsigned)plan->z_safe_major10,
            (unsigned)plan->z_shift_major10,
            (unsigned)plan->z_asp_major10);

  for (i = 0u; i < plan->row_count; ++i) {
    tx_printf("BASP ROW %c", (char)('A' + plan->rows[i]));
    for (j = 0u; j < plan->point_count && j < 3u; ++j) {
      x = plan->x_targets_mm10[i][j];
      tx_printf(" %s=XPM%ld.%ld",
                basp_point_name(plan->mode, j),
                (long)(x / 10),
                (long)(x % 10));
    }
    tx_str("\r\n");
  }
}
static void print_bfill_plan(void)
{
  const app_batch_fill_plan_t *plan = APP_GetBatchFillPlan();
  uint8_t i;
  char ztxt[16];
  char xtxt[16];

  if (plan == NULL) {
    tx_str("BFILL NONE\r\n");
    return;
  }

  snprintf(ztxt, sizeof(ztxt), "%u.0", (unsigned)plan->z_target_major10);
  if (plan->overflow_mode != 0u) {
    char ttxt[16];
    format_dec1(ttxt, sizeof(ttxt), plan->fill_time_t10);
    tx_printf("BFILL %s ROWMASK=%u ROWS=%u UL=%u ACTUL=%u LIQ=%u ZPM=%s P=%u T=%s OVERFLOW=1 MODE=DIRECT_ZTARGET_TIMER_HOME_XZ\r\n",
              plan->layout_code,
              (unsigned)plan->rowmask,
              (unsigned)plan->row_count,
              (unsigned)plan->ul_per_hole,
              (unsigned)(plan->ul_per_hole * 2u),
              (unsigned)plan->liquid_id,
              ztxt,
              (unsigned)plan->pump_pct,
              ttxt);
  } else {
    char ttxt[16];
    format_dec1(ttxt, sizeof(ttxt), plan->fill_time_t10);
    tx_printf("BFILL %s ROWMASK=%u ROWS=%u UL=%u ACTUL=%u LIQ=%u ZPM=%s P=%u T=%s OVERFLOW=0 MODE=DIRECT_ZTARGET_TIMER_HOME_XZ\r\n",
              plan->layout_code,
              (unsigned)plan->rowmask,
              (unsigned)plan->row_count,
              (unsigned)plan->ul_per_hole,
              (unsigned)(plan->ul_per_hole * 2u),
              (unsigned)plan->liquid_id,
              ztxt,
              (unsigned)plan->pump_pct,
              ttxt);
  }

  for (i = 0u; i < plan->row_count; ++i) {
    axis_format_mm10_text(plan->x_targets_mm10[i], xtxt, sizeof(xtxt));
    tx_printf("BFILL ROW %c X=%s\r\n", (char)('A' + plan->rows[i]), xtxt);
  }
}

static int parse_pw_line(const char *spec, char *layout_code, size_t layout_sz, uint8_t *rows, uint8_t *loops)
{
  char buf[64];
  char *tok;
  unsigned long v;
  int field = 0;

  if (spec == NULL || layout_code == NULL || rows == NULL || loops == NULL || layout_sz < 4u) return -1;
  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';
  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '	')) tok++;
    if (field == 0) {
      if (normalize_layout_token(tok, layout_code, layout_sz) != 0) return -1;
    } else if (field == 1) {
      if (parse_seq_u32_token(tok, &v) != 0 || v == 0ul || v > 255ul) return -1;
      *rows = (uint8_t)v;
    } else if (field == 2) {
      if (parse_seq_u32_token(tok, &v) != 0 || v == 0ul || v > 255ul) return -1;
      *loops = (uint8_t)v;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }
  return (field == 3) ? 0 : -1;
}

static int parse_pwc_line(const char *spec, char *layout_code, size_t layout_sz, app_plate_layout_cfg_t *cfg)
{
  char buf[64];
  char *tok;
  int32_t mm10;
  int field = 0;

  if (spec == NULL || layout_code == NULL || cfg == NULL || layout_sz < 4u) return -1;
  strncpy(buf, spec, sizeof(buf) - 1u);
  buf[sizeof(buf) - 1u] = '\0';
  tok = strtok(buf, ",");
  while (tok != NULL) {
    while ((*tok == ' ') || (*tok == '\t')) tok++;
    if (field == 0) {
      if (normalize_layout_token(tok, layout_code, layout_sz) != 0) return -1;
    } else if (field == 1) {
      if (axis_parse_mm10(tok, &mm10) != 0 || mm10 < 0) return -1;
      cfg->x_start_mm10 = mm10;
    } else if (field == 2) {
      if (axis_parse_mm10(tok, &mm10) != 0 || mm10 <= 0 || mm10 > 65535) return -1;
      cfg->step_even_mm10 = (uint16_t)mm10;
    } else if (field == 3) {
      if (axis_parse_mm10(tok, &mm10) != 0 || mm10 <= 0 || mm10 > 65535) return -1;
      cfg->step_odd_mm10 = (uint16_t)mm10;
    } else {
      return -1;
    }
    field++;
    tok = strtok(NULL, ",");
  }
  return (field == 4) ? 0 : -1;
}

static int axis_mm10_to_user_steps(uint8_t addr, uint8_t micro_code, int32_t mm10, int32_t *steps_out)
{
  int32_t micro = (int32_t)axis_micro_divisor(micro_code);
  int64_t v;

  if (steps_out == NULL || mm10 < 0 || micro <= 0) return -1;

  if (addr == RS485M_NODE_X) {
    /* X 轴：100 整步 = 200.0 mm，因此 0.1 mm 对应 micro/20 个脉冲。
     * 由于 0.1 mm 不能总是整除，采用四舍五入。 */
    v = (((int64_t)mm10 * (int64_t)micro) + 10) / 20;
  } else if (addr == RS485M_NODE_Z) {
    /* Z 轴：100 整步 = 10.0 mm，因此 0.1 mm 对应 micro 个脉冲。 */
    v = (int64_t)mm10 * (int64_t)micro;
  } else {
    return -1;
  }

  if (v > INT32_MAX) return -1;
  *steps_out = (int32_t)v;
  return 0;
}

static int axis_mm10_to_user_steps_signed(uint8_t addr, uint8_t micro_code, int32_t mm10, int32_t *steps_out)
{
  int sign = 1;
  int32_t abs_mm10;
  int32_t abs_steps;

  if (steps_out == NULL) return -1;
  if (mm10 < 0) {
    sign = -1;
    abs_mm10 = -mm10;
  } else {
    abs_mm10 = mm10;
  }

  if (axis_mm10_to_user_steps(addr, micro_code, abs_mm10, &abs_steps) != 0) return -1;
  *steps_out = (sign > 0) ? abs_steps : -abs_steps;
  return 0;
}

static int axis_user_steps_to_mm10(uint8_t addr, uint8_t micro_code, int32_t user_steps, int32_t *mm10_out)
{
  int32_t micro = (int32_t)axis_micro_divisor(micro_code);
  int64_t v;

  if (mm10_out == NULL || micro <= 0) return -1;

  if (addr == RS485M_NODE_X) {
    if (user_steps >= 0) {
      v = (((int64_t)user_steps * 20) + (micro / 2)) / micro;
    } else {
      v = -((((int64_t)(-user_steps) * 20) + (micro / 2)) / micro);
    }
  } else if (addr == RS485M_NODE_Z) {
    if (user_steps >= 0) {
      v = (((int64_t)user_steps) + (micro / 2)) / micro;
    } else {
      v = -((((int64_t)(-user_steps)) + (micro / 2)) / micro);
    }
  } else {
    return -1;
  }

  if (v > INT32_MAX) v = INT32_MAX;
  if (v < INT32_MIN) v = INT32_MIN;
  *mm10_out = (int32_t)v;
  return 0;
}

static void axis_format_mm10_text(int32_t mm10, char *buf, size_t buf_sz)
{
  uint32_t abs_v;

  if (buf == NULL || buf_sz == 0u) return;

  abs_v = (mm10 >= 0) ? (uint32_t)mm10 : (uint32_t)(-(int64_t)mm10);
  if (mm10 < 0) {
    (void)snprintf(buf, buf_sz, "-%lu.%lu", (unsigned long)(abs_v / 10u), (unsigned long)(abs_v % 10u));
  } else {
    (void)snprintf(buf, buf_sz, "%lu.%lu", (unsigned long)(abs_v / 10u), (unsigned long)(abs_v % 10u));
  }
}

static uint32_t axis_freq_hz_to_rpm10(uint32_t freq_hz, uint8_t micro_code)
{
  uint32_t micro = axis_micro_divisor(micro_code);
  uint32_t steps_per_rev = 200u * micro;
  uint64_t num;

  if (steps_per_rev == 0u) return 0u;
  num = (uint64_t)freq_hz * 600u;
  num += (uint64_t)(steps_per_rev / 2u);
  return (uint32_t)(num / (uint64_t)steps_per_rev);
}

static void axis_format_rpm10_text(uint32_t rpm10, char *buf, size_t buf_sz)
{
  if (buf == NULL || buf_sz == 0u) return;
  (void)snprintf(buf, buf_sz, "%lu.%lu", (unsigned long)(rpm10 / 10u), (unsigned long)(rpm10 % 10u));
}

static int axis_parse_rev1000(const char *text, uint32_t *rev1000_out)
{
  unsigned long major;
  uint32_t frac = 0u;
  uint8_t digits = 0u;
  char *endptr;
  const char *p;

  if (text == NULL || rev1000_out == NULL) return -1;
  while ((*text == ' ') || (*text == '	')) text++;

  major = strtoul(text, &endptr, 10);
  if (endptr == text) return -1;
  if (major > 2147483ul) return -1;

  if (*endptr == '.') {
    p = endptr + 1;
    if (!isdigit((unsigned char)*p)) return -1;
    while (isdigit((unsigned char)*p) && digits < 3u) {
      frac = (uint32_t)(frac * 10u + (uint32_t)(*p - '0'));
      digits++;
      p++;
    }
    if (isdigit((unsigned char)*p)) return -1;
    while (digits < 3u) {
      frac *= 10u;
      digits++;
    }
    endptr = (char*)p;
  }

  while ((*endptr == ' ') || (*endptr == '	')) endptr++;
  if (*endptr != '\0') return -1;

  *rev1000_out = (uint32_t)major * 1000u + frac;
  return (*rev1000_out == 0u) ? -1 : 0;
}

static int axis_rev1000_to_steps(uint8_t micro_code, uint32_t rev1000, int32_t *steps_out)
{
  uint64_t steps_per_rev;
  uint64_t steps;

  if (steps_out == NULL || rev1000 == 0u) return -1;
  steps_per_rev = (uint64_t)200u * (uint64_t)axis_micro_divisor(micro_code);
  steps = (steps_per_rev * (uint64_t)rev1000 + 500ull) / 1000ull;
  if (steps == 0ull || steps > (uint64_t)INT32_MAX) return -1;
  *steps_out = (int32_t)steps;
  return 0;
}

static void axis_format_position_text(int32_t pos_steps, uint8_t micro_code, char *buf, size_t buf_sz)
{
  uint32_t major_steps;
  uint32_t abs_steps;
  uint32_t major;
  uint32_t minor;

  if (buf == NULL || buf_sz == 0u) return;

  major_steps = axis_major_tick_steps(micro_code);
  if (major_steps == 0u) major_steps = 1u;

  abs_steps = (pos_steps >= 0) ? (uint32_t)pos_steps : (uint32_t)(-(int64_t)pos_steps);
  major = abs_steps / major_steps;
  minor = abs_steps % major_steps;

  if (pos_steps < 0) {
    (void)snprintf(buf, buf_sz, "-%lu.%lu", (unsigned long)major, (unsigned long)minor);
  } else {
    (void)snprintf(buf, buf_sz, "%lu.%lu", (unsigned long)major, (unsigned long)minor);
  }
}

static int axis_parse_coord_text(uint8_t addr, const char *text, int32_t *steps_out)
{
  const rs485m_node_cache_t *node = axis_node(addr);
  uint32_t major_steps;
  unsigned long major;
  unsigned long minor = 0ul;
  char *endptr;
  uint64_t steps64;

  if (text == NULL || steps_out == NULL) return -1;
  if (node == NULL || !node->online) return -2;

  major_steps = axis_major_tick_steps(node->status.micro);
  if (major_steps == 0u) return -1;

  major = strtoul(text, &endptr, 10);
  if (endptr == text) return -1;

  if (*endptr == '.') {
    char *minor_end = NULL;
    minor = strtoul(endptr + 1, &minor_end, 10);
    if (minor_end == (endptr + 1)) return -1;
    endptr = minor_end;
  }

  if (*endptr != '\0') return -1;
  if (minor >= (unsigned long)major_steps) return -1;

  steps64 = (uint64_t)major * (uint64_t)major_steps + (uint64_t)minor;
  if (steps64 > (uint64_t)INT32_MAX) return -1;

  *steps_out = (int32_t)steps64;
  return 0;
}

static const rs485m_node_cache_t* axis_node(uint8_t addr)
{
  return RS485M_GetNode(addr);
}

static uint8_t auto_log_enabled(void)
{
  return s_auto_log_enabled ? 1u : 0u;
}

static void print_help(void)
{
  tx_str("\r\n[CMD-U3 DEBUG] H/? Q WF? WFP/WFR/WFS LOG0/LOG1/LOG? L K P<n> W<n> V10/V11 V20/V21 V30/V31 A0 DR RW SK0/SK1/SK2 SO<n> RWC PWC PW\r\n");
  tx_str("[HMI-U1] USART1 accepts DR, SEQ,<...>, WF?, WFP, WFR, WFS; other commands return ERR HMI CMD\r\n");
  tx_str("[IO    ] L=LIQ_LEVEL(PC3) K=FG(PA5)\r\n");
  tx_str("[AXIS  ] XQ/ZQ XH/ZH XS/ZS XES/ZES XSYNC/ZSYNC XTE1/XTE0/XTES ZTE1/ZTE0/ZTES XE0/1 ZE0/1 XSD0/1 ZSD0/1 XCF/ZCF XDIAG?/ZDIAG? XDBGCLR/ZDBGCLR\r\n");
  tx_str("[MOVE  ] XD0,rev/XD1,rev ZD0,rev/ZD1,rev=set DIR and move rev turns; example XD0,2 or XD1,0.5\r\n");
  tx_str("[MOVE  ] XPm.s/ZPm.s=axis-scale abs pos; XP1~=200.0mm, ZP1~=10.0mm\r\n");
  tx_str("[MOVE  ] XPMmm/ZPMmm=abs position in mm; XPM585=585.0mm, XPM58.5=58.5mm\r\n");
  tx_str("[PROC  ] DRCx,z,v,p,t = DR defaults in mm10/t10, e.g. DRC1600,2150,11,80,50[,100]\r\n");
  tx_str("[MOVE  ] XMM+/-mm ZMM+/-mm=relative move in mm; XMM90=+90.0mm, ZMM-5=-5.0mm\r\n");
  tx_str("[MOVE  ] XPOS<n> ZPOS<n> XRUN0/1 ZRUN0/1; old XM/XMN/ZM/ZMN removed, use XD0,rev/XD1,rev\r\n");
  tx_str("[CONF  ] XMI4/8/16/32 ZMI4/8/16/32 XF<n> ZF<n> XRPM<n> ZRPM<n>\r\n");
  tx_str("[CONF  ] XMOc,s,a,d,th,sc,ss,sa,sd / ZMOc,s,a,d,th,sc,ss,sa,sd XT? XTn=<steps> XTCn XGn\r\n");
  tx_str("[CONF  ] XHMOrel,fast,back,slow,to / ZHMOrel,fast,back,slow,to = set home speed RAM, e.g. XHMO2600,20000,1200,1000,16000\r\n");
  tx_str("[DIAG  ] DBG? DBGCLR DIAG? XDIAG?/ZDIAG? XDBGCLR/ZDBGCLR\r\n");
  tx_str("[CFG   ] CFG? CFGSAVE XCFG?/ZCFG? XCFGSAVE/ZCFGSAVE\r\n");
  tx_str("[AUTO  ] XQ/ZQ will also print MM=... ; LOG0 disables auto reports, LOG1 enables them\r\n");
  tx_str("[PROC  ] DR=pipe clean; RW=row wash; SK0/SK1/SK2=shake weak/mid/strong @XPM585; SKC? / SKC0,36,4200,90,3=set shake cfg; SO15=soak 15s(XH/ZH both done before timer); RWC=set row wash; PWC=set plate layout cfg\r\n");
  tx_str("[PROC  ] BFILLA8,rowmask,ul,liq / BFILLA12,rowmask,ul,liq = arbitrary row fill; Z goes directly to target height, then valve+pump timer, final XH/ZH before DONE; default A12\r\n");
  tx_str("[PROC  ] BASPA8,rowmask,mode,time / BASPA12,rowmask,mode,time = batch aspirate; mode 0=center 1=front+back 2=center+front+back; time=s per point; standalone ends after XH+ZH both done\r\n");
  tx_str("[PROC  ] SEQ,A12,rowmask,ul,liq,clean_mode,soak_s,sk,asp_mode,asp_s,cycles; clean_mode 0=soak 1=shake 2=soak+shake; A12 all=255, A8 all=4095\r\n");
  tx_str("[WFCTL ] WFP=pause running workflow, WFR=resume paused workflow, WFS=stop workflow and home X/Z, WF?=workflow state\r\n");
}


static void print_last_error(const char *tag, const diag_last_error_t *e)
{
  if (tag == NULL || e == NULL) return;
  tx_printf("%s LAST T=%lu CODE=0x%04X ADDR=0x%02X D0=%u D1=%u\r\n",
            tag,
            (unsigned long)e->tick_ms,
            (unsigned)e->code,
            (unsigned)e->addr,
            (unsigned)e->data0,
            (unsigned)e->data1);
}

static void print_main_diag(void)
{
  const rs485_diag_t *d = RS485M_GetDiag();
  const app_diag_t *a = APP_GetDiag();
  uint32_t stale_rsp = 0u;
  uint32_t seq_mismatch = 0u;
  if (d == NULL || a == NULL) return;
  RS485M_GetLocalStaleStats(&stale_rsp, &seq_mismatch);
  tx_printf("DBG RS485 RXOK=%lu CRC=%lu LEN=%lu SOF=%lu GAP=%lu ORE=%lu FE=%lu NE=%lu PE=%lu TX=%lu BUSY=%lu TO=%lu RETRY=%lu RSPBUSY=%lu\r\n",
            (unsigned long)d->rx_frames_ok,
            (unsigned long)d->rx_crc_err,
            (unsigned long)d->rx_len_err,
            (unsigned long)d->rx_sof_err,
            (unsigned long)d->rx_timeout_reset,
            (unsigned long)d->uart_ore,
            (unsigned long)d->uart_fe,
            (unsigned long)d->uart_ne,
            (unsigned long)d->uart_pe,
            (unsigned long)d->tx_frames,
            (unsigned long)d->tx_busy,
            (unsigned long)d->rsp_timeout,
            (unsigned long)d->retry_count,
            (unsigned long)d->rsp_busy);
  tx_printf("DBG RS485SEQ STALE=%lu SEQMIS=%lu\r\n",
            (unsigned long)stale_rsp,
            (unsigned long)seq_mismatch);
  tx_printf("DBG APP INIT=%lu EVT=%lu BOOT=%lu RECOV=%lu CANCEL=%lu OFFLINE=%lu FULL=%lu WF=%u\r\n",
            (unsigned long)a->init_reports,
            (unsigned long)a->state_change_reports,
            (unsigned long)a->boot_home_cmds,
            (unsigned long)a->recovery_cmds,
            (unsigned long)a->auto_home_cancel_count,
            (unsigned long)a->axis_offline_count,
            (unsigned long)a->waste_full_trip_count,
            (unsigned)APP_IsWorkflowActive());
  print_last_error("DBG", RS485M_GetLastError());
}

static const char* req_state_name(uint8_t state)
{
  switch (state) {
    case RS485M_REQ_STATE_PENDING:    return "PENDING";
    case RS485M_REQ_STATE_DONE:       return "DONE";
    case RS485M_REQ_STATE_TIMEOUT:    return "TIMEOUT";
    case RS485M_REQ_STATE_UART_ERROR: return "UART_ERR";
    default:                          return "EMPTY";
  }
}

static void print_req_info(const char *tag, const rs485m_req_info_t *req)
{
  if (tag == NULL || req == NULL || req->req_id == 0u) {
    tx_printf("%s NONE\r\n", (tag != NULL) ? tag : "REQ");
    return;
  }
  tx_printf("%s ID=%lu SEQ=%u ST=%s AX=%c CMD=0x%02X RES=%u MID=%lu MCMD=0x%02X BR=%u TGT=%ld SUB=%lu FIN=%lu\r\n",
            tag,
            (unsigned long)req->req_id,
            (unsigned)req->seq,
            req_state_name(req->state),
            axis_name(req->addr),
            (unsigned)req->cmd,
            (unsigned)req->result,
            (unsigned long)req->motion_id,
            (unsigned)req->motion_cmd,
            (unsigned)req->busy_reason,
            (long)req->target_steps,
            (unsigned long)req->submit_ms,
            (unsigned long)req->finish_ms);
}

static const char* home_phase_name(uint8_t phase)
{
  switch (phase) {
    case RS485M_HOME_PHASE_RELEASE:   return "RELEASE";
    case RS485M_HOME_PHASE_SEEK_FAST: return "SEEK_FAST";
    case RS485M_HOME_PHASE_BACKOFF:   return "BACKOFF";
    case RS485M_HOME_PHASE_SEEK_SLOW: return "SEEK_SLOW";
    default:                          return "IDLE";
  }
}

static void print_req_snapshot(void)
{
  const rs485m_req_info_t *active = RS485M_GetActiveReq();
  const rs485m_req_info_t *last = RS485M_GetLastReq();
  print_req_info("REQ ACTIVE", active);
  print_req_info("REQ LAST", last);
}

static void print_req_by_id(uint32_t req_id)
{
  rs485m_req_info_t req;
  if (req_id == 0u) {
    tx_str("ERR REQ ID\r\n");
    return;
  }
  if (RS485M_GetReqInfo(req_id, &req) != 0) {
    tx_printf("ERR REQ %lu NOTFOUND\r\n", (unsigned long)req_id);
    return;
  }
  print_req_info("REQ", &req);
}

static void query_and_print_axis_diag(uint8_t addr)
{
  uint8_t result = 0xFFu;
  const rs485m_remote_diag_t *diag;

  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cDIAG TIMEOUT\r\n", axis_name(addr));
    return;
  }
  if (RS485M_RequestDiag(addr) != 0) {
    tx_printf("ERR %cDIAG BUSY\r\n", axis_name(addr));
    return;
  }
  if (RS485M_WaitResponse(addr, RS485M_CMD_GET_DIAG, APP_RS485_WAIT_IDLE_MS, &result) != 0) {
    tx_printf("ERR %cDIAG TIMEOUT\r\n", axis_name(addr));
    return;
  }
  if (result != RS485M_RES_OK) {
    tx_printf("ERR %cDIAG %s\r\n", axis_name(addr), rs485_result_name(result));
    return;
  }
  diag = RS485M_GetRemoteDiag(addr);
  if (diag == NULL || !diag->valid) {
    tx_printf("ERR %cDIAG EMPTY\r\n", axis_name(addr));
    return;
  }
  tx_printf("DIAG %c RS485 RXOK=%lu CRC=%lu LEN=%lu SOF=%lu GAP=%lu ORE=%lu FE=%lu NE=%lu PE=%lu TX=%lu BUSY=%lu TO=%lu RETRY=%lu RSPBUSY=%lu\r\n",
            axis_name(addr),
            (unsigned long)diag->comm.rx_frames_ok,
            (unsigned long)diag->comm.rx_crc_err,
            (unsigned long)diag->comm.rx_len_err,
            (unsigned long)diag->comm.rx_sof_err,
            (unsigned long)diag->comm.rx_timeout_reset,
            (unsigned long)diag->comm.uart_ore,
            (unsigned long)diag->comm.uart_fe,
            (unsigned long)diag->comm.uart_ne,
            (unsigned long)diag->comm.uart_pe,
            (unsigned long)diag->comm.tx_frames,
            (unsigned long)diag->comm.tx_busy,
            (unsigned long)diag->comm.rsp_timeout,
            (unsigned long)diag->comm.retry_count,
            (unsigned long)diag->comm.rsp_busy);
  tx_printf("DIAG %c MOTOR HOME_S=%lu HOME_OK=%lu HOME_FAIL=%lu SWARN=%lu SPI=%lu SFLT=%lu SESTOP=%lu CLR=%lu MOVE_S=%lu MOVE_T=%lu RUN=%lu EN=%lu\r\n",
            axis_name(addr),
            (unsigned long)diag->motor.home_start_count,
            (unsigned long)diag->motor.home_ok_count,
            (unsigned long)diag->motor.home_fail_count,
            (unsigned long)diag->motor.slip_warn_count,
            (unsigned long)diag->motor.slip_pi_count,
            (unsigned long)diag->motor.slip_fault_count,
            (unsigned long)diag->motor.slip_estop_count,
            (unsigned long)diag->motor.clear_fault_count,
            (unsigned long)diag->motor.move_start_count,
            (unsigned long)diag->motor.move_stop_count,
            (unsigned long)diag->motor.run_start_count,
            (unsigned long)diag->motor.set_enable_count);
  tx_printf("DIAG %c LINK_LAST T=%lu CODE=0x%04X ADDR=0x%02X D0=%u D1=%u\r\n",
            axis_name(addr),
            (unsigned long)diag->comm_last.tick_ms,
            (unsigned)diag->comm_last.code,
            (unsigned)diag->comm_last.addr,
            (unsigned)diag->comm_last.data0,
            (unsigned)diag->comm_last.data1);
  tx_printf("DIAG %c MOTOR_LAST T=%lu CODE=0x%04X ADDR=0x%02X D0=%u D1=%u\r\n",
            axis_name(addr),
            (unsigned long)diag->motor_last.tick_ms,
            (unsigned)diag->motor_last.code,
            (unsigned)diag->motor_last.addr,
            (unsigned)diag->motor_last.data0,
            (unsigned)diag->motor_last.data1);
  if (diag->home_phase_valid) {
    tx_printf("DIAG %c HOME_PHASE=%s(%u)\r\n",
              axis_name(addr),
              home_phase_name(diag->home_phase),
              (unsigned)diag->home_phase);
  } else {
    tx_printf("DIAG %c HOME_PHASE=NA\r\n", axis_name(addr));
  }
}


static void print_main_cfg(void)
{
  const motion_calib_t *c = PARAM_Calib();
  const motion_limits_t *l = PARAM_LimitsA();
  const app_row_wash_cfg_t *row = APP_GetRowWashConfig();
  app_plate_layout_cfg_t a1, a2;
  char z[16], pt[16], wt[16], zr[16];
  char x1[16], xe1[16], xo1[16], x2[16], xe2[16], xo2[16];
  uint8_t i, valid_cnt = 0u;
  for (i = 0u; i < PARAM_XTableSize(); ++i) {
    if (PARAM_XTableIsValid(i)) valid_cnt++;
  }
  tx_printf("CFG MAIN FLASH=0x%08lX LOADED=%u DIRTY=%u SAVE_IN=%lums\r\n",
            (unsigned long)PARAM_GetFlashAddr(),
            (unsigned)PARAM_WasLoadedFromFlash(),
            (unsigned)PARAM_IsDirty(),
            (unsigned long)PARAM_GetSaveRemainingMs());
  tx_printf("CFG MAIN CAL STEPS95=%lu LIM VMIN=%lu VMAX=%lu ACC=%lu DEC=%lu XTAB=%u/%u\r\n",
            (unsigned long)c->steps_per_9_5,
            (unsigned long)l->v_min,
            (unsigned long)l->v_max,
            (unsigned long)l->acc,
            (unsigned long)l->dec,
            (unsigned)valid_cnt,
            (unsigned)PARAM_XTableSize());
  if (row != NULL) {
    const app_shake_cfg_t *shake = APP_GetShakeConfig();
    const app_soak_cfg_t *soak = APP_GetSoakConfig();
    format_dec1(z, sizeof(z), row->z_major10);
    format_dec1(pt, sizeof(pt), row->feed_time_t10);
    format_dec1(wt, sizeof(wt), row->waste_time_t10);
    format_dec1(zr, sizeof(zr), row->z_return_major10);
    tx_printf("CFG PROC RWC Z=%s P=%u PT=%s W=%u WT=%s ZR=%s\r\n",
              z,
              (unsigned)row->feed_pct,
              pt,
              (unsigned)row->waste_pct,
              wt,
              zr);
    if (shake != NULL) {
      (void)shake;
      print_shake_levels();
    }
    if (soak != NULL) {
      const app_drain_cfg_t *drain = APP_GetDrainConfig();
      char drx[16], drz[16], drt[16];
      tx_printf("CFG PROC SO fmt=SO15 / SO15.5 TIMER_AFTER=XH+ZH\r\n");
      if (drain != NULL) {
        axis_format_mm10_text((int32_t)drain->x_target_mm10, drx, sizeof(drx));
        axis_format_mm10_text((int32_t)drain->z_work_mm10, drz, sizeof(drz));
        format_dec1(drt, sizeof(drt), drain->feed_time_t10);
        tx_printf("CFG PROC DRC X=%s Z=%s V=V%u1 P=%u T=%s W=%u\r\n",
                  drx, drz, (unsigned)drain->valve_index, (unsigned)drain->feed_pct, drt,
                  (unsigned)drain->waste_pct);
      }
    }
  }
  if (APP_GetPlateLayoutConfig("A12", &a1) == 0 && APP_GetPlateLayoutConfig("A8", &a2) == 0) {
    axis_format_mm10_text(a1.x_start_mm10, x1, sizeof(x1));
    axis_format_mm10_text(a2.x_start_mm10, x2, sizeof(x2));
    format_dec1(xe1, sizeof(xe1), a1.step_even_mm10);
    format_dec1(xo1, sizeof(xo1), a1.step_odd_mm10);
    format_dec1(xe2, sizeof(xe2), a2.step_even_mm10);
    format_dec1(xo2, sizeof(xo2), a2.step_odd_mm10);
    tx_printf("CFG PLATE A12 X=%s XE=%s XO=%s ROWS=8 NEEDLES=12\r\n", x1, xe1, xo1);
    tx_printf("CFG PLATE A8 X=%s XE=%s XO=%s ROWS=12 NEEDLES=8\r\n", x2, xe2, xo2);
  }
}

static void save_main_cfg(void)
{
  int rc = PARAM_SaveNow();
  tx_printf(rc == 0 ? "OK CFGSAVE\r\n" : "ERR CFGSAVE %d\r\n", rc);
}

static void query_and_print_axis_cfg(uint8_t addr)
{
  uint8_t result = 0xFFu;
  const rs485m_remote_cfg_t *cfg;
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) { tx_printf("ERR %cCFG TIMEOUT\r\n", axis_name(addr)); return; }
  if (RS485M_RequestCfg(addr) != 0) { tx_printf("ERR %cCFG BUSY\r\n", axis_name(addr)); return; }
  if (RS485M_WaitResponse(addr, RS485M_CMD_GET_CFG, APP_RS485_WAIT_IDLE_MS, &result) != 0) { tx_printf("ERR %cCFG TIMEOUT\r\n", axis_name(addr)); return; }
  if (result != RS485M_RES_OK) { tx_printf("ERR %cCFG %s\r\n", axis_name(addr), rs485_result_name(result)); return; }
  cfg = RS485M_GetRemoteCfg(addr);
  if (cfg == NULL || !cfg->valid) { tx_printf("ERR %cCFG EMPTY\r\n", axis_name(addr)); return; }
  tx_printf("CFG %c FLASH=0x%08lX LOADED=%u DIRTY=%u SAVE_IN=%ums DIR=%u MICRO=%u SD=%u\r\n",
            axis_name(addr), (unsigned long)cfg->flash_addr, (unsigned)cfg->loaded_from_flash, (unsigned)cfg->dirty,
            (unsigned)cfg->save_defer_ms, (unsigned)cfg->dir, (unsigned)cfg->micro, (unsigned)cfg->slip_detect_enabled);
  tx_printf("CFG %c MOTION RAM C=%lu S=%lu A=%lu D=%lu\r\n",
            axis_name(addr), (unsigned long)cfg->cruise_hz, (unsigned long)cfg->start_hz,
            (unsigned long)cfg->acc_hz_per_s, (unsigned long)cfg->dec_hz_per_s);
  tx_printf("CFG %c SHORT RAM TH=%lu C=%lu S=%lu A=%lu D=%lu\r\n",
            axis_name(addr), (unsigned long)cfg->short_threshold_steps,
            (unsigned long)cfg->short_cruise_hz, (unsigned long)cfg->short_start_hz,
            (unsigned long)cfg->short_acc_hz_per_s, (unsigned long)cfg->short_dec_hz_per_s);
  tx_printf("CFG %c HOME RAM REL=%lu FAST=%lu BACK=%lu SLOW=%lu TO=%lums\r\n",
            axis_name(addr), (unsigned long)cfg->home_release_hz,
            (unsigned long)cfg->home_fast_hz, (unsigned long)cfg->home_backoff_hz,
            (unsigned long)cfg->home_slow_hz, (unsigned long)cfg->home_timeout_ms);
}

static void save_axis_cfg(uint8_t addr)
{
  uint8_t result = 0xFFu;
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) { tx_printf("ERR %cCFGSAVE TIMEOUT\r\n", axis_name(addr)); return; }
  if (RS485M_SaveCfgRemote(addr) != 0) { tx_printf("ERR %cCFGSAVE BUSY\r\n", axis_name(addr)); return; }
  if (RS485M_WaitResponse(addr, RS485M_CMD_SAVE_CFG, APP_RS485_WAIT_IDLE_MS, &result) != 0) { tx_printf("ERR %cCFGSAVE TIMEOUT\r\n", axis_name(addr)); return; }
  if (result != RS485M_RES_OK) { tx_printf("ERR %cCFGSAVE %s\r\n", axis_name(addr), rs485_result_name(result)); return; }
  tx_printf("OK %cCFGSAVE\r\n", axis_name(addr));
}

static void clear_axis_diag(uint8_t addr)
{
  uint8_t result = 0xFFu;
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cDBGCLR TIMEOUT\r\n", axis_name(addr));
    return;
  }
  if (RS485M_ClearDiagRemote(addr) != 0) {
    tx_printf("ERR %cDBGCLR BUSY\r\n", axis_name(addr));
    return;
  }
  if (RS485M_WaitResponse(addr, RS485M_CMD_CLEAR_DIAG, APP_RS485_WAIT_IDLE_MS, &result) != 0) {
    tx_printf("ERR %cDBGCLR TIMEOUT\r\n", axis_name(addr));
    return;
  }
  if (result != RS485M_RES_OK) {
    tx_printf("ERR %cDBGCLR %s\r\n", axis_name(addr), rs485_result_name(result));
    return;
  }
  tx_printf("OK %cDBGCLR\r\n", axis_name(addr));
}

static void print_status(void)
{
  tx_printf("Q P=%u RUN=%u CMP=%u W=%u WRUN=%u WCMP=%u V1=%u V2=%u V3=%u L=%u LRAW=%u FG=%u FRAW=%u\r\n",
            (unsigned)(Pump_GetFixedDuty(PUMP_M1_FEED) / 10u),
            (unsigned)Pump_IsRunning(PUMP_M1_FEED),
            (unsigned)Pump_GetCompare(PUMP_M1_FEED),
            (unsigned)(Pump_GetFixedDuty(PUMP_M2_WASTE) / 10u),
            (unsigned)Pump_IsRunning(PUMP_M2_WASTE),
            (unsigned)Pump_GetCompare(PUMP_M2_WASTE),
            (unsigned)Valve_GetState(VALVE_CH1),
            (unsigned)Valve_GetState(VALVE_CH2),
            (unsigned)Valve_GetState(VALVE_CH3),
            (unsigned)Sensors_GetFullWater(),
            (unsigned)BSP_FullWater_GetRaw(),
            (unsigned)Sensors_GetPE3(),
            (unsigned)BSP_PE3_GetRaw());
}

void CMD_ReportInitState(uint8_t level_sw,
                         uint16_t feed_pct,
                         uint8_t feed_run,
                         uint16_t waste_pct,
                         uint8_t waste_run,
                         uint8_t v1,
                         uint8_t v2,
                         uint8_t v3)
{
  if (!auto_log_enabled()) return;
  tx_printf("INIT L=%u P=%u RUN=%u W=%u WRUN=%u V1=%u V2=%u V3=%u\r\n",
            (unsigned)level_sw,
            (unsigned)feed_pct,
            (unsigned)feed_run,
            (unsigned)waste_pct,
            (unsigned)waste_run,
            (unsigned)v1,
            (unsigned)v2,
            (unsigned)v3);
}

void CMD_ReportLevelChange(uint8_t level_sw, uint8_t raw)
{
  /* 液位变化属于关键输入事件，固定主动上报到调试串口，
   * 不再受 LOG0/LOG1 开关影响，避免现场还要先记得开日志。 */
  tx_printf("EVT LEVEL PC3=%u RAW=%u\r\n", (unsigned)level_sw, (unsigned)raw);
}

void CMD_ReportWasteFullAction(const char *stage, uint8_t level_sw, uint8_t raw)
{
  if (stage == NULL) stage = "?";
  tx_printf("EVT WASTE_FULL %s PC3=%u RAW=%u\r\n",
            stage,
            (unsigned)level_sw,
            (unsigned)raw);
}


void CMD_ReportProcEvent(const char *proc, const char *stage)
{
  if (proc == NULL) proc = "WF";
  if (stage == NULL) stage = "?";
  tx_printf_to(cmd_proc_report_uart(), "EVT %s %s\r\n", proc, stage);
  if (eq_icase(proc, "SEQ") &&
      (eq_icase(stage, "DONE") || eq_icase(stage, "ABORT-STOP-DONE"))) {
    s_proc_report_hu = 0;
  }
}

void CMD_ReportProcAbort(const char *proc, const char *reason)
{
  if (proc == NULL) proc = "WF";
  if (reason == NULL) reason = "?";
  tx_printf_to(cmd_proc_report_uart(), "ERR %s %s\r\n", proc, reason);
}

void CMD_ReportDrainEvent(const char *stage)
{
  CMD_ReportProcEvent("DR", stage);
}

void CMD_ReportDrainAbort(const char *reason)
{
  CMD_ReportProcAbort("DR", reason);
}

void CMD_ReportPumpState(pump_id_t id, uint16_t pump_pct, uint8_t pump_run, uint16_t compare)
{
  if (!auto_log_enabled()) return;
  tx_printf("EVT PUMP %s P=%u RUN=%u CMP=%u\r\n",
            Pump_Name(id),
            (unsigned)pump_pct,
            (unsigned)pump_run,
            (unsigned)compare);
}

void CMD_ReportValveState(uint8_t v1, uint8_t v2, uint8_t v3)
{
  if (!auto_log_enabled()) return;
  tx_printf("EVT VALVE V1=%u V2=%u V3=%u\r\n", (unsigned)v1, (unsigned)v2, (unsigned)v3);
}

void CMD_ReportFgState(uint8_t active, uint8_t raw)
{
  if (!auto_log_enabled()) return;
  tx_printf("EVT FG PA5=%u RAW=%u\r\n", (unsigned)active, (unsigned)raw);
}

static uint8_t axis_slip_level(const rs485m_node_cache_t *node)
{
  if (node == NULL) return 0u;
  /* ext[0] 由从板直接上报失步等级。 */
  return node->status.ext[RS485M_EXT_SLIP_LEVEL];
}

static uint8_t axis_slip_correction_pct(const rs485m_node_cache_t *node)
{
  if (node == NULL) return 0u;
  /* ext[1] 表示当前 PI 降速修正百分比。 */
  return node->status.ext[RS485M_EXT_SLIP_CORR_PCT];
}

static uint16_t axis_slip_error_counts(const rs485m_node_cache_t *node)
{
  if (node == NULL) return 0u;
  /* ext[2..3] 为从板当前观测到的编码器误差计数。 */
  return (uint16_t)((uint16_t)node->status.ext[RS485M_EXT_SLIP_ERR_LO] |
                    ((uint16_t)node->status.ext[RS485M_EXT_SLIP_ERR_HI] << 8));
}

static uint8_t axis_effective_homed(uint8_t addr, const rs485m_node_cache_t *node)
{
  (void)node;
  return APP_AxisIsEffectivelyHomed(addr);
}

static void report_axis_state(const char *tag, uint8_t addr, const rs485m_node_cache_t *node)
{
  if (tag == NULL) return;
  if (node == NULL || !node->online) {
    tx_printf("%s AXIS %c ONLINE=0\r\n", tag, axis_name(addr));
    return;
  }

  /* 这条打印是主板调试时最关键的一条状态总览。 */
  tx_printf("%s AXIS %c ONLINE=1 ST=%u FLG=0x%02X EN=%u HOM=%u TEA=%u SD=%u WRN=0x%02X SLP=%u COR=%u SERR=%u POS=%ld REM=%lu FLT=%u M=%u CUR=%lu TGT=%lu ENC=%u EREF=%u ERAW=%u EREL=%ld MEST=%ld AID=%lu DID=%lu MTGT=%ld MCMD=0x%02X BR=%u CMD=0x%02X RES=%u\r\n",
            tag,
            axis_name(addr),
            (unsigned)node->status.state,
            (unsigned)node->status.flags,
            (unsigned)node->status.enabled,
            (unsigned)axis_effective_homed(addr, node),
            (unsigned)node->status.teach_mode,
            (unsigned)node->status.slip_detect_enabled,
            (unsigned)node->status.warn,
            (unsigned)axis_slip_level(node),
            (unsigned)axis_slip_correction_pct(node),
            (unsigned)axis_slip_error_counts(node),
            (long)axis_machine_to_user(addr, node->status.position_steps),
            (unsigned long)node->status.move_remaining_steps,
            (unsigned)node->status.fault,
            (unsigned)node->status.micro,
            (unsigned long)node->status.current_freq_hz,
            (unsigned long)node->status.target_freq_hz,
            (unsigned)node->status.encoder_valid,
            (unsigned)node->status.encoder_ref_valid,
            (unsigned)node->status.encoder_raw_angle,
            (long)node->status.encoder_relative_counts,
            (long)node->status.manual_steps_est,
            (unsigned long)node->status.active_motion_id,
            (unsigned long)node->status.done_motion_id,
            (long)node->status.motion_target_steps,
            (unsigned)node->status.active_motion_cmd,
            (unsigned)node->status.busy_reason,
            (unsigned)node->last_cmd,
            (unsigned)node->last_result);
}

void CMD_ReportAxisInit(uint8_t addr, const rs485m_node_cache_t *node)
{
  if (!auto_log_enabled()) return;
  report_axis_state("INIT", addr, node);
}

void CMD_ReportAxisEvent(uint8_t addr, const rs485m_node_cache_t *node)
{
  if (!auto_log_enabled()) return;
  report_axis_state("EVT", addr, node);
}

void CMD_ReportAxisAuto(uint8_t addr, const char *stage)
{
  if (!auto_log_enabled()) return;
  if (stage == NULL) return;
  tx_printf("EVT AXIS %c AUTO %s\r\n", axis_name(addr), stage);
}

void CMD_ReportAxisRecovery(uint8_t addr, const char *stage)
{
  if (!auto_log_enabled()) return;
  if (stage == NULL) return;
  tx_printf("EVT AXIS %c RECOVER %s\r\n", axis_name(addr), stage);
}

static void all_off(void)
{
  if (APP_IsWorkflowActive()) APP_AbortWorkflow("A0");
  Pump_Stop(PUMP_M1_FEED);
  Pump_Stop(PUMP_M2_WASTE);
  Valve_AllOff();
  tx_str("OK A0\r\n");
  CMD_ReportPumpState(PUMP_M1_FEED,
                      (uint16_t)(Pump_GetFixedDuty(PUMP_M1_FEED) / 10u),
                      Pump_IsRunning(PUMP_M1_FEED),
                      Pump_GetCompare(PUMP_M1_FEED));
  CMD_ReportPumpState(PUMP_M2_WASTE,
                      (uint16_t)(Pump_GetFixedDuty(PUMP_M2_WASTE) / 10u),
                      Pump_IsRunning(PUMP_M2_WASTE),
                      Pump_GetCompare(PUMP_M2_WASTE));
  CMD_ReportValveState(Valve_GetState(VALVE_CH1),
                       Valve_GetState(VALVE_CH2),
                       Valve_GetState(VALVE_CH3));
}

static void set_valve(unsigned long idx, unsigned long on)
{
  if ((idx < 1ul) || (idx > 3ul) || (on > 1ul)) {
    tx_str("ERR V10/V11 V20/V21 V30/V31\r\n");
    return;
  }

  if (APP_IsWorkflowActive()) APP_AbortWorkflow("MANUAL-VALVE");

  if (idx == 1ul) Valve_Set(VALVE_CH1, (uint8_t)on);
  else if (idx == 2ul) Valve_Set(VALVE_CH2, (uint8_t)on);
  else                 Valve_Set(VALVE_CH3, (uint8_t)on);

  tx_printf("OK V%u%u\r\n", (unsigned)idx, (unsigned)on);
  CMD_ReportValveState(Valve_GetState(VALVE_CH1),
                       Valve_GetState(VALVE_CH2),
                       Valve_GetState(VALVE_CH3));
}

static void set_pump_percent_common(pump_id_t id, const char *label, unsigned long pct)
{
  if (pct > 100ul) {
    tx_printf("ERR %s0~%s100\r\n", label, label);
    return;
  }

  if (APP_IsWorkflowActive()) APP_AbortWorkflow("MANUAL-PUMP");

  Pump_SetDuty(id, (uint16_t)(pct * 10ul));
  if (pct == 0ul) Pump_Stop(id);
  else            Pump_StartFixed(id);

  tx_printf("OK %s%lu\r\n", label, pct);
  CMD_ReportPumpState(id,
                      (uint16_t)(Pump_GetFixedDuty(id) / 10u),
                      Pump_IsRunning(id),
                      Pump_GetCompare(id));
}

static void set_pump_percent(unsigned long pct)
{
  set_pump_percent_common(PUMP_M1_FEED, "P", pct);
}

static void set_waste_pump_percent(unsigned long pct)
{
  set_pump_percent_common(PUMP_M2_WASTE, "W", pct);
}

#if 0
static void report_rs485_result(uint8_t addr, const char *action, int rc)
{
  /* 这里反映的是主板这次请求有没有成功发出去，
     轴是否真正执行，还要结合后续 XQ/ZQ 看从板状态。 */
  if (rc == 0) {
    tx_printf("OK %c%s\r\n", axis_name(addr), action);
  } else if (rc == -2) {
    tx_printf("ERR %c%s BUSY\r\n", axis_name(addr), action);
  } else {
    tx_printf("ERR %c%s RC=%d\r\n", axis_name(addr), action, rc);
  }
}

#endif
static const char* rs485_result_name(uint8_t result)
{
  switch (result) {
    case RS485M_RES_OK:             return "OK";
    case RS485M_RES_BAD_CMD:        return "BAD_CMD";
    case RS485M_RES_BAD_LEN:        return "BAD_LEN";
    case RS485M_RES_BAD_ARG:        return "BAD_ARG";
    case RS485M_RES_BUSY:           return "BUSY";
    case RS485M_RES_NOT_ENABLED:    return "NOT_ENABLED";
    case RS485M_RES_FAULT:          return "FAULT";
    case RS485M_RES_NOT_HOMED:      return "NOT_HOMED";
    case RS485M_RES_NO_ENCODER_REF: return "NO_ENCODER_REF";
    default:                        return "UNKNOWN";
  }
}

static void report_rs485_reply(uint8_t addr, const char *action, uint8_t cmd, int rc)
{
  uint8_t result = 0xFFu;
  int wait_rc;
  uint32_t req_id = RS485M_GetLastSubmitReqId();

  if (rc != 0) {
    if (rc == -2) tx_printf("ERR %c%s BUSY\r\n", axis_name(addr), action);
    else          tx_printf("ERR %c%s RC=%d\r\n", axis_name(addr), action, rc);
    return;
  }

  wait_rc = RS485M_WaitResponse(addr, cmd, APP_RS485_WAIT_IDLE_MS, &result);
  if (wait_rc != 0) {
    tx_printf("ERR %c%s TIMEOUT\r\n", axis_name(addr), action);
    return;
  }

  if (result == RS485M_RES_OK) {
    tx_printf("OK %c%s REQ=%lu\r\n", axis_name(addr), action, (unsigned long)req_id);
  } else {
    tx_printf("ERR %c%s %s REQ=%lu\r\n", axis_name(addr), action, rs485_result_name(result), (unsigned long)req_id);
  }
}

static void report_rs485_submit_async(uint8_t addr, const char *action, int rc)
{
  uint32_t req_id = RS485M_GetLastSubmitReqId();

  if (rc != 0) {
    if (rc == -2) tx_printf("ERR %c%s BUSY\r\n", axis_name(addr), action);
    else          tx_printf("ERR %c%s RC=%d\r\n", axis_name(addr), action, rc);
    return;
  }

  tx_printf("OK %c%s SUBMITTED REQ=%lu\r\n",
            axis_name(addr),
            action,
            (unsigned long)req_id);
}

static uint8_t axis_prepare_request(uint8_t addr, const char *action, uint8_t async_mode)
{
  APP_CancelAutoHome();
  if (async_mode) return 1u;
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %c%s TIMEOUT\r\n", axis_name(addr), action);
    return 0u;
  }
  return 1u;
}

static uint8_t axis_z_allows_x_home_now(void)
{
  const rs485m_node_cache_t *z = axis_node(RS485M_NODE_Z);
  int32_t user_steps;
  uint32_t major_steps;
  int64_t max_steps;

  if (z == NULL || !z->online) return 0u;
  if (z->status.fault != RS485M_FAULT_NONE || !axis_effective_homed(RS485M_NODE_Z, z) || z->status.state != RS485M_STATE_IDLE) return 0u;

  major_steps = axis_major_tick_steps(z->status.micro);
  user_steps = axis_machine_to_user(RS485M_NODE_Z, z->status.position_steps);
  max_steps = (int64_t)4 * (int64_t)major_steps;
  return ((int64_t)user_steps >= 0 && (int64_t)user_steps <= max_steps) ? 1u : 0u;
}

static uint8_t trim_async_suffix(const char *src, char *dst, size_t dst_sz)
{
  size_t len;
  uint8_t async_mode = 0u;

  if (src == NULL || dst == NULL || dst_sz == 0u) return 0u;
  len = strlen(src);
  while (len > 0u && (src[len - 1u] == ' ' || src[len - 1u] == '\t')) len--;
  if (len > 0u && src[len - 1u] == '!') {
    async_mode = 1u;
    len--;
    while (len > 0u && (src[len - 1u] == ' ' || src[len - 1u] == '\t')) len--;
  }
  if (len >= dst_sz) len = dst_sz - 1u;
  memcpy(dst, src, len);
  dst[len] = '\0';
  return async_mode;
}


#if 0
static void print_axis_status(uint8_t addr)
{
  const rs485m_node_cache_t *node;
  uint8_t result = 0xFFu;
  uint32_t micro_div;

  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) == 0) {
    if (RS485M_RequestStatus(addr) == 0) {
      if (RS485M_WaitResponse(addr, RS485M_CMD_GET_STATUS, APP_RS485_WAIT_IDLE_MS, &result) != 0) {
        tx_printf("ERR %cQ TIMEOUT\r\n", axis_name(addr));
      } else if (result != RS485M_RES_OK) {
        tx_printf("ERR %cQ %s\r\n", axis_name(addr), rs485_result_name(result));
      }
    } else {
      tx_printf("ERR %cQ BUSY\r\n", axis_name(addr));
    }
  } else {
    tx_printf("ERR %cQ TIMEOUT\r\n", axis_name(addr));
  }

  node = axis_node(addr);

  if (node == NULL || !node->online) {
    tx_printf("%c ONLINE=0\r\n", axis_name(addr));
    return;
  }

  /* 手动 XQ/ZQ 时走这条更完整的状态打印。 */
  tx_printf("%c ONLINE=1 ST=%u FLG=0x%02X EN=%u HOM=%u TEA=%u SD=%u WRN=0x%02X SLP=%u COR=%u SERR=%u POS=%ld REM=%lu FLT=%u M=%u CUR=%lu TGT=%lu ENC=%u EREF=%u ERAW=%u ETOT=%ld EREL=%ld MEST=%ld AID=%lu DID=%lu MTGT=%ld MCMD=0x%02X BR=%u CMD=0x%02X RES=%u\r\n",
            axis_name(addr),
            (unsigned)node->status.state,
            (unsigned)node->status.flags,
            (unsigned)node->status.enabled,
            (unsigned)axis_effective_homed(addr, node),
            (unsigned)node->status.teach_mode,
            (unsigned)node->status.slip_detect_enabled,
            (unsigned)node->status.warn,
            (unsigned)axis_slip_level(node),
            (unsigned)axis_slip_correction_pct(node),
            (unsigned)axis_slip_error_counts(node),
            (long)node->status.position_steps,
            (unsigned long)node->status.move_remaining_steps,
            (unsigned)node->status.fault,
            (unsigned)node->status.micro,
            (unsigned long)node->status.current_freq_hz,
            (unsigned long)node->status.target_freq_hz,
            (unsigned)node->status.encoder_valid,
            (unsigned)node->status.encoder_ref_valid,
            (unsigned)node->status.encoder_raw_angle,
            (long)node->status.encoder_total_counts,
            (long)node->status.encoder_relative_counts,
            (long)node->status.manual_steps_est,
            (unsigned long)node->status.active_motion_id,
            (unsigned long)node->status.done_motion_id,
            (long)node->status.motion_target_steps,
            (unsigned)node->status.active_motion_cmd,
            (unsigned)node->status.busy_reason,
            (unsigned)node->last_cmd,
            (unsigned)node->last_result);
}
#endif

static void query_and_print_axis_status(uint8_t addr)
{
  const rs485m_node_cache_t *node;
  uint8_t result = 0xFFu;
  char pos_text[32];
  char mm_text[32];
  char spd_rpm_text[32];
  int32_t mm10 = 0;
  uint32_t cur_rpm10 = 0u;

  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) == 0) {
    if (RS485M_RequestStatus(addr) == 0) {
      if (RS485M_WaitResponse(addr, RS485M_CMD_GET_STATUS, APP_RS485_WAIT_IDLE_MS, &result) != 0) {
        tx_printf("ERR %cQ TIMEOUT\r\n", axis_name(addr));
      } else if (result != RS485M_RES_OK) {
        tx_printf("ERR %cQ %s\r\n", axis_name(addr), rs485_result_name(result));
      }
    } else {
      tx_printf("ERR %cQ BUSY\r\n", axis_name(addr));
    }
  } else {
    tx_printf("ERR %cQ TIMEOUT\r\n", axis_name(addr));
  }

  node = axis_node(addr);
  if (node == NULL || !node->online) {
    tx_printf("%c ONLINE=0\r\n", axis_name(addr));
    return;
  }

  axis_format_position_text(axis_machine_to_user(addr, node->status.position_steps), node->status.micro, pos_text, sizeof(pos_text));
  (void)axis_user_steps_to_mm10(addr, node->status.micro, axis_machine_to_user(addr, node->status.position_steps), &mm10);
  axis_format_mm10_text(mm10, mm_text, sizeof(mm_text));
  cur_rpm10 = axis_freq_hz_to_rpm10(node->status.current_freq_hz, node->status.micro);
  axis_format_rpm10_text(cur_rpm10, spd_rpm_text, sizeof(spd_rpm_text));
  tx_printf("%c ONLINE=1 EN=%u HOM=%u FLT=%u\r\n",
            axis_name(addr),
            (unsigned)node->status.enabled,
            (unsigned)axis_effective_homed(addr, node),
            (unsigned)node->status.fault);
  tx_printf("%c POS=%s MM=%s USTEP=%ld MSTEP=%ld\r\n",
            axis_name(addr),
            pos_text,
            mm_text,
            (long)axis_machine_to_user(addr, node->status.position_steps),
            (long)node->status.position_steps);
  tx_printf("%c ST=%s WRN=%u SD=%u\r\n",
            axis_name(addr),
            axis_state_name(node->status.state),
            (unsigned)node->status.warn,
            (unsigned)node->status.slip_detect_enabled);
  tx_printf("%c MOT AID=%lu DID=%lu TGT=%ld MCMD=0x%02X BR=%u REM=%lu\r\n",
            axis_name(addr),
            (unsigned long)node->status.active_motion_id,
            (unsigned long)node->status.done_motion_id,
            (long)node->status.motion_target_steps,
            (unsigned)node->status.active_motion_cmd,
            (unsigned)node->status.busy_reason,
            (unsigned long)node->status.move_remaining_steps);
}

static void axis_set_enable(uint8_t addr, unsigned long on, uint8_t async_mode)
{
  const char *action = on ? "E1" : "E0";
  if (!axis_prepare_request(addr, action, async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, action, RS485M_SetEnable(addr, on ? 1u : 0u));
    return;
  }
  report_rs485_reply(addr, action, RS485M_CMD_SET_ENABLE,
                     RS485M_SetEnable(addr, on ? 1u : 0u));
}

static void axis_set_slip_detect(uint8_t addr, unsigned long on, uint8_t async_mode)
{
  const char *action = on ? "SD1" : "SD0";
  if (!axis_prepare_request(addr, action, async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, action, RS485M_SetSlipDetect(addr, on ? 1u : 0u));
    return;
  }
  report_rs485_reply(addr, action, RS485M_CMD_SET_SLIP_DETECT,
                     RS485M_SetSlipDetect(addr, on ? 1u : 0u));
}

static void axis_home(uint8_t addr, uint8_t async_mode)
{
  if (!axis_prepare_request(addr, "H", async_mode)) return;

  if (addr == RS485M_NODE_X) {
    const rs485m_node_cache_t *x = axis_node(RS485M_NODE_X);
    const rs485m_node_cache_t *z = axis_node(RS485M_NODE_Z);

    if (x == NULL || !x->online) {
      tx_str("ERR X OFFLINE\r\n");
      return;
    }
    if (z == NULL || !z->online) {
      tx_str("ERR Z OFFLINE\r\n");
      return;
    }
    if (x->status.fault != RS485M_FAULT_NONE) {
      tx_str("ERR X FAULT\r\n");
      return;
    }

    if (!axis_z_allows_x_home_now()) {
      if (APP_RequestXHomeSafe() != 0) {
        tx_str("ERR XH SAFEHOME\r\n");
      } else {
        tx_str("OK XH SAFEHOME QUEUED\r\n");
      }
      return;
    }
  }

  if (async_mode) {
    report_rs485_submit_async(addr, "H", RS485M_Home(addr));
    return;
  }
  report_rs485_reply(addr, "H", RS485M_CMD_HOME, RS485M_Home(addr));
}

static void axis_stop(uint8_t addr, uint8_t async_mode)
{
  if (!axis_prepare_request(addr, "S", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "S", RS485M_Stop(addr));
    return;
  }
  report_rs485_reply(addr, "S", RS485M_CMD_STOP, RS485M_Stop(addr));
}

static void axis_estop(uint8_t addr, uint8_t async_mode)
{
  if (!axis_prepare_request(addr, "ES", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "ES", RS485M_EStop(addr));
    return;
  }
  report_rs485_reply(addr, "ES", RS485M_CMD_ESTOP, RS485M_EStop(addr));
}

static void axis_clear_fault(uint8_t addr, uint8_t async_mode)
{
  if (!axis_prepare_request(addr, "CF", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "CF", RS485M_ClearFault(addr));
    return;
  }
  report_rs485_reply(addr, "CF", RS485M_CMD_CLEAR_FAULT, RS485M_ClearFault(addr));
}

static void axis_move_abs(uint8_t addr, long pos, uint8_t async_mode)
{
  /* 绝对移动：pos 是从板机械步数坐标的目标位置。
   * 从板会用“目标位置 - 当前位置”计算差值，再自动选择 DIR。
   * 因此绝对移动的方向取决于目标坐标与当前位置的大小关系。 */
  if (!axis_prepare_request(addr, "A", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "A", RS485M_MoveAbsolute(addr, (int32_t)pos));
    return;
  }
  report_rs485_reply(addr, "A", RS485M_CMD_MOVE_ABS,
                     RS485M_MoveAbsolute(addr, (int32_t)pos));
}

static void axis_move_rel(uint8_t addr, long delta, uint8_t async_mode)
{
  /* 相对移动：delta 是机械坐标增量，表示从当前位置再走多少步。
   * delta > 0：机械正向，DIR=1，position_steps 增加。
   * delta < 0：机械负向，DIR=0，position_steps 减少。
   * XMM/ZMM 先得到用户虚拟坐标增量，再按 AXIS_USER_SIGN_X/Z 映射成机械增量；
   * 当前默认 1，用户正方向与机械方向相反，用于兼容旧版方向效果。 */
  if (!axis_prepare_request(addr, "R", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "R", RS485M_MoveRelative(addr, (int32_t)delta));
    return;
  }
  report_rs485_reply(addr, "R", RS485M_CMD_MOVE_REL,
                     RS485M_MoveRelative(addr, (int32_t)delta));
}

static void axis_move_dir_revs(uint8_t addr, unsigned long dir, const char *rev_text, uint8_t async_mode)
{
  const rs485m_node_cache_t *node = axis_node(addr);
  uint32_t rev1000 = 0u;
  int32_t steps = 0;
  int32_t delta;
  char action[12];

  if (dir > 1ul) {
    tx_printf("ERR %cD0/1,rev\r\n", axis_name(addr));
    return;
  }
  if (node == NULL || !node->online) {
    tx_printf("ERR %c OFFLINE\r\n", axis_name(addr));
    return;
  }
  if (axis_parse_rev1000(rev_text, &rev1000) != 0 ||
      axis_rev1000_to_steps(node->status.micro, rev1000, &steps) != 0) {
    tx_printf("ERR %cD0/1,rev\r\n", axis_name(addr));
    return;
  }

  /* 手动方向测试命令直接使用机械方向，不经过用户虚拟坐标：
   * DIR=0 -> 机械负向，delta 为负，逆时针，position_steps 减少；
   * DIR=1 -> 机械正向，delta 为正，顺时针，position_steps 增加。 */
  delta = dir ? steps : -steps;
  snprintf(action, sizeof(action), "D%luR", dir);

  if (!axis_prepare_request(addr, action, async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, action, RS485M_MoveRelative(addr, delta));
    return;
  }
  report_rs485_reply(addr, action, RS485M_CMD_MOVE_REL,
                     RS485M_MoveRelative(addr, delta));
}

static void axis_set_position(uint8_t addr, long pos, uint8_t async_mode)
{
  int32_t machine_pos;

  if (!axis_prepare_request(addr, "P", async_mode)) return;
  machine_pos = axis_user_to_machine(addr, (int32_t)pos);
  if (async_mode) {
    report_rs485_submit_async(addr, "P", RS485M_SetPosition(addr, machine_pos));
    return;
  }
  report_rs485_reply(addr, "P", RS485M_CMD_SET_POS,
                     RS485M_SetPosition(addr, machine_pos));
}

static void axis_move_coord(uint8_t addr, const char *coord_text, uint8_t async_mode)
{
  int32_t steps = 0;
  int rc = axis_parse_coord_text(addr, coord_text, &steps);

  if (rc == -2) {
    tx_printf("ERR %c OFFLINE\r\n", axis_name(addr));
    return;
  }
  if (rc != 0) {
    tx_printf("ERR %cPm.s\r\n", axis_name(addr));
    return;
  }

  /* XP/ZP 属于绝对移动：命令给的是用户虚拟坐标目标值。
   * 这里先按 AXIS_USER_SIGN_X/Z 转成机械坐标目标值，再下发 MOVE_ABS；
   * 从板再用“目标机械坐标 - 当前机械坐标”决定 DIR。 */
  if (steps == 0) APP_RequestAxisZeroHomeLatch(addr);
  axis_move_abs(addr, (long)axis_user_to_machine(addr, steps), async_mode);
}

static void axis_move_mm(uint8_t addr, const char *mm_text, uint8_t async_mode)
{
  const rs485m_node_cache_t *node = axis_node(addr);
  int32_t mm10 = 0;
  int32_t user_steps = 0;

  if (node == NULL || !node->online) {
    tx_printf("ERR %c OFFLINE\r\n", axis_name(addr));
    return;
  }

  if (axis_parse_mm10(mm_text, &mm10) != 0) {
    tx_printf("ERR %cPMmm\r\n", axis_name(addr));
    return;
  }

  if (axis_mm10_to_user_steps(addr, node->status.micro, mm10, &user_steps) != 0) {
    tx_printf("ERR %cPM RANGE\r\n", axis_name(addr));
    return;
  }

  /* XPM/ZPM 属于绝对移动：mm 是目标用户坐标，不是本次位移。
   * 目标用户坐标会按 AXIS_USER_SIGN_X/Z 转成机械坐标；
   * 当前默认 1，用户正方向与机械方向相反，用于兼容旧版方向效果。 */
  if (user_steps == 0) APP_RequestAxisZeroHomeLatch(addr);
  axis_move_abs(addr, (long)axis_user_to_machine(addr, user_steps), async_mode);
}

static void axis_move_mm_rel(uint8_t addr, const char *mm_text, uint8_t async_mode)
{
  const rs485m_node_cache_t *node = axis_node(addr);
  int32_t mm10 = 0;
  int32_t user_delta_steps = 0;
  int32_t machine_delta_steps;

  if (node == NULL || !node->online) {
    tx_printf("ERR %c OFFLINE\r\n", axis_name(addr));
    return;
  }

  if (axis_parse_mm10_signed(mm_text, &mm10) != 0) {
    tx_printf("ERR %cMM+/-mm\r\n", axis_name(addr));
    return;
  }

  if (axis_mm10_to_user_steps_signed(addr, node->status.micro, mm10, &user_delta_steps) != 0) {
    tx_printf("ERR %cMM RANGE\r\n", axis_name(addr));
    return;
  }

  /* XMM/ZMM 属于相对移动：mm 是从当前位置再走的用户坐标增量。
   * 这里把用户增量转换成机械增量，最终由机械增量正负决定 DIR；
   * 当前默认 1，用户正方向与机械方向相反，用于兼容旧版方向效果。 */
  machine_delta_steps = axis_user_to_machine(addr, user_delta_steps);
  axis_move_rel(addr, (long)machine_delta_steps, async_mode);
}

static void axis_sync_from_encoder(uint8_t addr, uint8_t async_mode)
{
  if (!axis_prepare_request(addr, "SYNC", async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, "SYNC", RS485M_SyncPosFromEncoder(addr));
    return;
  }
  report_rs485_reply(addr, "SYNC", RS485M_CMD_SYNC_POS_FROM_ENCODER,
                     RS485M_SyncPosFromEncoder(addr));
}

static void axis_set_teach(uint8_t addr, uint8_t mode)
{
  const char *action = "TE";

  if (mode == RS485M_TEACH_ENTER) action = "TE1";
  else if (mode == RS485M_TEACH_EXIT_DISCARD) action = "TE0";
  else if (mode == RS485M_TEACH_EXIT_SYNC) action = "TES";

  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %c%s TIMEOUT\r\n", axis_name(addr), action);
    return;
  }
  report_rs485_reply(addr, action, RS485M_CMD_TEACH_MODE,
                     RS485M_SetTeachMode(addr, mode));
}

static void axis_run(uint8_t addr, unsigned long run, uint8_t async_mode)
{
  const char *action = run ? "RUN1" : "RUN0";
  if (run > 1ul) {
    tx_printf("ERR %cRUN0/1\r\n", axis_name(addr));
    return;
  }
  if (!axis_prepare_request(addr, action, async_mode)) return;
  if (async_mode) {
    report_rs485_submit_async(addr, action, RS485M_Run(addr, (uint8_t)run));
    return;
  }
  report_rs485_reply(addr, action, RS485M_CMD_RUN,
                     RS485M_Run(addr, (uint8_t)run));
}

static void axis_set_micro(uint8_t addr, unsigned long micro)
{
  uint8_t result = 0xFFu;
  int req_rc;
  int wait_rc;

  if (!axis_micro_value_valid(micro)) {
    tx_printf("ERR %cMI4/8/16/32\r\n", axis_name(addr));
    return;
  }
  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cMI TIMEOUT\r\n", axis_name(addr));
    return;
  }

  /* 主板和从板统一使用真实微步值，不再使用 0/1/2/3 编码。 */
  req_rc = RS485M_SetMicro(addr, (uint8_t)micro);
  if (req_rc != 0) {
    if (req_rc == -2) tx_printf("ERR %cMI BUSY\r\n", axis_name(addr));
    else              tx_printf("ERR %cMI RC=%d\r\n", axis_name(addr), req_rc);
    return;
  }

  wait_rc = RS485M_WaitResponse(addr, RS485M_CMD_SET_MICRO, APP_RS485_WAIT_IDLE_MS, &result);
  if (wait_rc != 0) {
    tx_printf("ERR %cMI TIMEOUT\r\n", axis_name(addr));
    return;
  }

  if (result != RS485M_RES_OK) {
    tx_printf("ERR %cMI %s\r\n", axis_name(addr), rs485_result_name(result));
    return;
  }

  tx_printf("OK %cMI%lu\r\n", axis_name(addr), micro);
  tx_printf("NOTE %c MICRO=%lu, RECHECK POS/COORD, REHOME RECOMMENDED\r\n",
            axis_name(addr), micro);
}

static void axis_set_motion(uint8_t addr,
                            unsigned long cruise,
                            unsigned long start,
                            unsigned long acc,
                            unsigned long dec,
                            unsigned long short_threshold,
                            unsigned long short_cruise,
                            unsigned long short_start,
                            unsigned long short_acc,
                            unsigned long short_dec)
{
  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cMO TIMEOUT\r\n", axis_name(addr));
    return;
  }
  report_rs485_reply(addr, "MO", RS485M_CMD_SET_MOTION,
                     RS485M_SetMotion(addr,
                                      (uint32_t)cruise,
                                      (uint32_t)start,
                                      (uint32_t)acc,
                                      (uint32_t)dec,
                                      (uint32_t)short_threshold,
                                      (uint32_t)short_cruise,
                                      (uint32_t)short_start,
                                      (uint32_t)short_acc,
                                      (uint32_t)short_dec));
}

static void axis_set_home_motion(uint8_t addr,
                                 unsigned long release_hz,
                                 unsigned long fast_hz,
                                 unsigned long backoff_hz,
                                 unsigned long slow_hz,
                                 unsigned long timeout_ms)
{
  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cHMO TIMEOUT\r\n", axis_name(addr));
    return;
  }
  report_rs485_reply(addr, "HMO", RS485M_CMD_SET_HOME_MOTION,
                     RS485M_SetHomeMotion(addr,
                                          (uint32_t)release_hz,
                                          (uint32_t)fast_hz,
                                          (uint32_t)backoff_hz,
                                          (uint32_t)slow_hz,
                                          (uint32_t)timeout_ms));
}

static void axis_set_freq(uint8_t addr, unsigned long hz)
{
  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cF TIMEOUT\r\n", axis_name(addr));
    return;
  }
  report_rs485_reply(addr, "F", RS485M_CMD_SET_FREQ,
                     RS485M_SetFreq(addr, (uint32_t)hz));
}

static void axis_set_rpm(uint8_t addr, unsigned long rpm)
{
  APP_CancelAutoHome();
  if (RS485M_WaitIdle(APP_RS485_WAIT_IDLE_MS) != 0) {
    tx_printf("ERR %cRPM TIMEOUT\r\n", axis_name(addr));
    return;
  }
  report_rs485_reply(addr, "RPM", RS485M_CMD_SET_RPM,
                     RS485M_SetRpm(addr, (uint32_t)rpm));
}

static void print_x_table(void)
{
  uint8_t i;
  int32_t steps;

  for (i = 0u; i < PARAM_XTableSize(); ++i) {
    if (PARAM_XTableGet(i, &steps) == 0) {
      tx_printf("XT%u=%ld\r\n", (unsigned)(i + 1u), (long)axis_machine_to_user(RS485M_NODE_X, steps));
    } else {
      tx_printf("XT%u=NA\r\n", (unsigned)(i + 1u));
    }
  }
}

static void x_set_table_slot(unsigned long slot, long steps)
{
  if (slot < 1ul || slot > (unsigned long)PARAM_XTableSize()) {
    tx_printf("ERR XT1~XT%u\r\n", (unsigned)PARAM_XTableSize());
    return;
  }

  steps = (long)axis_user_to_machine(RS485M_NODE_X, (int32_t)steps);

  if (PARAM_XTableSet((uint8_t)(slot - 1ul), (int32_t)steps) != 0) {
    tx_str("ERR XT SET\r\n");
    return;
  }

  tx_printf("OK XT%lu=%ld\r\n", slot, (long)axis_machine_to_user(RS485M_NODE_X, (int32_t)steps));
}

static void x_capture_table_slot(unsigned long slot)
{
  const rs485m_node_cache_t *node = axis_node(RS485M_NODE_X);

  if (slot < 1ul || slot > (unsigned long)PARAM_XTableSize()) {
    tx_printf("ERR XTC1~XTC%u\r\n", (unsigned)PARAM_XTableSize());
    return;
  }
  if (node == NULL || !node->online) {
    tx_str("ERR X OFFLINE\r\n");
    return;
  }
  if (!axis_effective_homed(RS485M_NODE_X, node)) {
    tx_str("ERR X NOT HOMED\r\n");
    return;
  }
  if (PARAM_XTableSet((uint8_t)(slot - 1ul), node->status.position_steps) != 0) {
    tx_str("ERR XTC SET\r\n");
    return;
  }

  tx_printf("OK XTC%lu=%ld\r\n", slot, (long)axis_machine_to_user(RS485M_NODE_X, node->status.position_steps));
}

static void x_go_table_slot(unsigned long slot, uint8_t async_mode)
{
  int32_t steps;

  if (slot < 1ul || slot > (unsigned long)PARAM_XTableSize()) {
    tx_printf("ERR XG1~XG%u\r\n", (unsigned)PARAM_XTableSize());
    return;
  }
  if (PARAM_XTableGet((uint8_t)(slot - 1ul), &steps) != 0) {
    tx_printf("ERR XG%lu EMPTY\r\n", slot);
    return;
  }
  axis_move_abs(RS485M_NODE_X, (long)steps, async_mode);
}

static void print_workflow_status_line(void)
{
  char buf[120];
  APP_WorkflowFormatStatus(buf, (uint16_t)sizeof(buf));
  tx_str(buf);
  tx_str("\r\n");
}

static uint8_t handle_wf_control_line(const char *line)
{
  int rc;

  if (line == NULL) return 0u;

  if (eq_icase(line, "WF?")) {
    print_workflow_status_line();
    return 1u;
  }

  if (eq_icase(line, "WFP")) {
    rc = APP_WorkflowPause();
    if (rc == 0) tx_str("OK WFP\r\n");
    else if (rc == -1) tx_str("ERR WFP IDLE\r\n");
    else if (rc == -2) tx_str("ERR WFP PAUSED\r\n");
    else if (rc == -3) tx_str("ERR WFP ABORTING\r\n");
    else tx_str("ERR WFP\r\n");
    return 1u;
  }

  if (eq_icase(line, "WFR")) {
    rc = APP_WorkflowResume();
    if (rc == 0) tx_str("OK WFR\r\n");
    else if (rc == -2) tx_str("ERR WFR STOPPING\r\n");
    else tx_str("ERR WFR IDLE\r\n");
    return 1u;
  }

  if (eq_icase(line, "WFS")) {
    rc = APP_WorkflowStop();
    if (rc == 0) tx_str("OK WFS\r\n");
    else tx_str("ERR WFS IDLE\r\n");
    return 1u;
  }

  return 0u;
}

static uint8_t paused_axis_query_allowed(const char *line)
{
  if (line == NULL || line[0] == '\0') return 0u;
  if (line[1] == '\0') return 0u;
  if ((toupper((unsigned char)line[0]) == 'X' || toupper((unsigned char)line[0]) == 'Z') &&
      toupper((unsigned char)line[1]) == 'Q' &&
      line[2] == '\0') {
    return 1u;
  }
  return 0u;
}

static uint8_t handle_axis_line(const char *line)
{
  uint8_t addr;
  uint8_t async_mode;
  char axis;
  char body[96];
  unsigned long u0, u1, u2, u3, u4, u5, u6, u7, u8;
  long sv;

  if (line == NULL || !axis_addr_from_char(line[0], &addr)) return 0u;
  axis = axis_name(addr);
  async_mode = trim_async_suffix(line + 1, body, sizeof(body));

  if (eq_icase(body, "Q")) { query_and_print_axis_status(addr); return 1u; }
  if (eq_icase(body, "DIAG?")) { query_and_print_axis_diag(addr); return 1u; }
  if (eq_icase(body, "CFG?")) { query_and_print_axis_cfg(addr); return 1u; }
  if (eq_icase(body, "DBGCLR")) { clear_axis_diag(addr); return 1u; }

  if (APP_IsWorkflowActive()) APP_AbortWorkflow("MANUAL-AXIS");
  APP_CancelAxisZeroHomeLatch(addr);

  if (eq_icase(body, "H")) { axis_home(addr, async_mode); return 1u; }
  if (eq_icase(body, "S")) { axis_stop(addr, async_mode); return 1u; }
  if (eq_icase(body, "ES")) { axis_estop(addr, async_mode); return 1u; }
  if (eq_icase(body, "SYNC")) { axis_sync_from_encoder(addr, async_mode); return 1u; }
  if (eq_icase(body, "TE1")) { axis_set_teach(addr, RS485M_TEACH_ENTER); return 1u; }
  if (eq_icase(body, "TE0")) { axis_set_teach(addr, RS485M_TEACH_EXIT_DISCARD); return 1u; }
  if (eq_icase(body, "TES")) { axis_set_teach(addr, RS485M_TEACH_EXIT_SYNC); return 1u; }
  if (eq_icase(body, "CF")) { axis_clear_fault(addr, async_mode); return 1u; }
  if (eq_icase(body, "CFGSAVE")) { save_axis_cfg(addr); return 1u; }
  if (eq_icase(body, "E0")) { axis_set_enable(addr, 0u, async_mode); return 1u; }
  if (eq_icase(body, "E1")) { axis_set_enable(addr, 1u, async_mode); return 1u; }
  if (eq_icase(body, "D0") || eq_icase(body, "D1")) {
    tx_printf("ERR %cD old removed, use %cD0,rev or %cD1,rev\r\n", axis, axis, axis);
    return 1u;
  }
  if (((body[0] == 'D') || (body[0] == 'd')) &&
      ((body[1] == '0') || (body[1] == '1')) &&
      (body[2] == ',')) {
    axis_move_dir_revs(addr, (unsigned long)(body[1] - '0'), body + 3, async_mode);
    return 1u;
  }
  if (eq_icase(body, "SD0")) { axis_set_slip_detect(addr, 0u, async_mode); return 1u; }
  if (eq_icase(body, "SD1")) { axis_set_slip_detect(addr, 1u, async_mode); return 1u; }

  if ((((body[0] == 'R') || (body[0] == 'r')) &&
       ((body[1] == 'U') || (body[1] == 'u')) &&
       ((body[2] == 'N') || (body[2] == 'n'))) &&
      (sscanf(body + 3, "%lu", &u0) == 1)) {
    axis_run(addr, u0, async_mode);
    return 1u;
  }

  if ((((body[0] == 'M') || (body[0] == 'm')) &&
       ((body[1] == 'I') || (body[1] == 'i'))) &&
      (sscanf(body + 2, "%lu", &u0) == 1)) {
    axis_set_micro(addr, u0);
    return 1u;
  }

  if (((body[0] == 'H') || (body[0] == 'h')) &&
      ((body[1] == 'M') || (body[1] == 'm')) &&
      ((body[2] == 'O') || (body[2] == 'o'))) {
    if (sscanf(body + 3, "%lu,%lu,%lu,%lu,%lu", &u0, &u1, &u2, &u3, &u4) == 5) {
      axis_set_home_motion(addr, u0, u1, u2, u3, u4);
      return 1u;
    }
    tx_printf("ERR %cHMO fmt: %cHMOrel,fast,back,slow,timeout_ms\r\n", axis, axis);
    return 1u;
  }

  if (((body[0] == 'M') || (body[0] == 'm')) &&
      ((body[1] == 'O') || (body[1] == 'o'))) {
    if (sscanf(body + 2,
               "%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
               &u0, &u1, &u2, &u3, &u4, &u5, &u6, &u7, &u8) == 9) {
      axis_set_motion(addr, u0, u1, u2, u3, u4, u5, u6, u7, u8);
      return 1u;
    }
    tx_printf("ERR %cMO fmt: %cMOc,s,a,d,th,sc,ss,sa,sd\r\n", axis, axis);
    return 1u;
  }

  if ((((body[0] == 'M') || (body[0] == 'm')) &&
       ((body[1] == 'N') || (body[1] == 'n'))) &&
      (sscanf(body + 2, "%lu", &u0) == 1)) {
    tx_printf("ERR %cMN old removed, use %cD0,rev or %cD1,rev\r\n", axis, axis, axis);
    return 1u;
  }

  if ((((body[0] == 'M') || (body[0] == 'm'))) &&
      (sscanf(body + 1, "%lu", &u0) == 1)) {
    tx_printf("ERR %cM old removed, use %cD0,rev or %cD1,rev\r\n", axis, axis, axis);
    return 1u;
  }

  if ((((body[0] == 'F') || (body[0] == 'f'))) &&
      (sscanf(body + 1, "%lu", &u0) == 1)) {
    axis_set_freq(addr, u0);
    return 1u;
  }

  if ((((body[0] == 'R') || (body[0] == 'r')) &&
       ((body[1] == 'P') || (body[1] == 'p')) &&
       ((body[2] == 'M') || (body[2] == 'm'))) &&
      (sscanf(body + 3, "%lu", &u0) == 1)) {
    axis_set_rpm(addr, u0);
    return 1u;
  }

  if ((((body[0] == 'M') || (body[0] == 'm')) &&
       ((body[1] == 'M') || (body[1] == 'm'))) &&
      (body[2] != '\0')) {
    axis_move_mm_rel(addr, body + 2, async_mode);
    return 1u;
  }

  if ((((body[0] == 'P') || (body[0] == 'p')) &&
       ((body[1] == 'M') || (body[1] == 'm'))) &&
      (body[2] != '\0')) {
    axis_move_mm(addr, body + 2, async_mode);
    return 1u;
  }

  if ((((body[0] == 'P') || (body[0] == 'p')) &&
       ((body[1] == 'O') || (body[1] == 'o')) &&
       ((body[2] == 'S') || (body[2] == 's'))) &&
      (sscanf(body + 3, "%ld", &sv) == 1)) {
    axis_set_position(addr, sv, async_mode);
    return 1u;
  }

  if ((((body[0] == 'P') || (body[0] == 'p'))) && (body[1] != '\0')) {
    axis_move_coord(addr, body + 1, async_mode);
    return 1u;
  }

  if ((((body[0] == 'A') || (body[0] == 'a')) ||
       ((body[0] == 'R') || (body[0] == 'r'))) &&
      (body[1] != '\0')) {
    tx_printf("ERR %c USE XPm.s/XPMmm/XMM+/-mm/XD0,rev/XD1,rev\r\n", axis);
    return 1u;
  }

  if ((axis == 'X') && eq_icase(body, "T?")) { print_x_table(); return 1u; }
  if ((axis == 'X') &&
      (((body[0] == 'T') || (body[0] == 't')) && ((body[1] == 'C') || (body[1] == 'c'))) &&
      (sscanf(body + 2, "%lu", &u0) == 1)) {
    x_capture_table_slot(u0);
    return 1u;
  }
  if ((axis == 'X') &&
      (((body[0] == 'G') || (body[0] == 'g'))) &&
      (sscanf(body + 1, "%lu", &u0) == 1)) {
    x_go_table_slot(u0, async_mode);
    return 1u;
  }
  if ((axis == 'X') &&
      (((body[0] == 'T') || (body[0] == 't'))) &&
      (sscanf(body + 1, "%lu=%ld", &u0, &sv) == 2)) {
    x_set_table_slot(u0, sv);
    return 1u;
  }

  tx_printf("ERR %c CMD\r\n", axis);
  return 1u;
}

static void handle_line(const char *line)
{
  unsigned long v;

  while ((*line == ' ') || (*line == '\t')) line++;
  if (*line == '\0') return;

  if (eq_icase(line, "H") || eq_icase(line, "?")) { print_help(); return; }
  if (eq_icase(line, "Q")) { print_status(); return; }
  if (handle_wf_control_line(line)) return;
  if (eq_icase(line, "LOG0")) {
    s_auto_log_enabled = 0u;
    tx_str("OK LOG0\r\n");
    return;
  }
  if (eq_icase(line, "LOG1")) {
    s_auto_log_enabled = 1u;
    tx_str("OK LOG1\r\n");
    return;
  }
  if (eq_icase(line, "LOG?")) {
    tx_printf("LOG=%u\r\n", (unsigned)s_auto_log_enabled);
    return;
  }
  if (eq_icase(line, "DBG?") || eq_icase(line, "DIAG?")) {
    print_main_diag();
    return;
  }
  if (eq_icase(line, "REQ?")) {
    print_req_snapshot();
    return;
  }
  if (toupper((unsigned char)line[0]) == 'R' && toupper((unsigned char)line[1]) == 'E' && toupper((unsigned char)line[2]) == 'Q') {
    char *endptr = NULL;
    unsigned long req_id = strtoul(line + 3, &endptr, 10);
    if (endptr != line + 3 && endptr != NULL && *endptr == '?') {
      print_req_by_id((uint32_t)req_id);
      return;
    }
  }
  if (APP_IsWorkflowPaused()) {
    if (paused_axis_query_allowed(line)) {
      (void)handle_axis_line(line);
      return;
    }
    tx_str("ERR WF PAUSED\r\n");
    return;
  }
  if (eq_icase(line, "DBGCLR")) {
    RS485M_ClearDiag();
    APP_ClearDiag();
    tx_str("OK DBGCLR\r\n");
    return;
  }
  if (eq_icase(line, "CFG?")) {
    print_main_cfg();
    return;
  }
  if (eq_icase(line, "CFGSAVE")) {
    save_main_cfg();
    return;
  }
  if (eq_icase(line, "RWC?")) {
    print_row_wash_cfg();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'R') && (toupper((unsigned char)line[1]) == 'W') && (toupper((unsigned char)line[2]) == 'C') && (line[3] != '\0')) {
    app_row_wash_cfg_t cfg;
    int rc = -1;
    if (parse_rwc_line(line + 3, &cfg) == 0) {
      rc = APP_SetRowWashConfig(&cfg);
    }
    if (rc == 0) {
      print_row_wash_cfg();
    } else if (rc == -2) {
      tx_str("ERR RWC BUSY\r\n");
    } else {
      tx_str("ERR RWC fmt=RWC14.8,90,2,80,4,3\r\n");
    }
    return;
  }
  if (eq_icase(line, "SEQ?")) {
    print_seq_cfg();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'S') && (toupper((unsigned char)line[1]) == 'E') &&
      (toupper((unsigned char)line[2]) == 'Q')) {
    app_seq_cfg_t cfg;
    UART_HandleTypeDef *prev_proc_report_hu;
    int rc = -1;

    prev_proc_report_hu = cmd_capture_proc_report_uart();
    if (parse_seq_line(line + 3, &cfg) == 0) {
      rc = APP_RequestSequence(&cfg);
    }
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);

    if (rc == 0) {
      tx_str("OK SEQ START\r\n");
      print_seq_cfg();
      tx_str("NOTE SEQ REAL FLOW STARTED; clean_mode 0=SOAK 1=SHAKE 2=SOAK+SHAKE; BFILL direct-Z-target + final XH/ZH; A12 all=255, A8 all=4095\r\n");
    } else if (rc == -2) {
      tx_str("ERR SEQ BUSY\r\n");
    } else if (rc == -4) {
      tx_str("ERR SEQ LAYOUT\r\n");
    } else if (rc == -5) {
      print_seq_rowmask_hint(&cfg);
    } else if (rc == -6) {
      tx_str("ERR SEQ UL unsupported; use 50/100/150/200/250/300/350/400 or >400 up to 5000\r\n");
    } else if (rc == -7) {
      tx_str("ERR SEQ LIQ fmt=0..2\r\n");
    } else if (rc == -8) {
      tx_str("ERR SEQ CMODE fmt=0/1/2; 0=soak 1=shake 2=soak+shake\r\n");
    } else if (rc == -9) {
      tx_str("ERR SEQ SOAK fmt=0..3600s; clean_mode 0/2 need soak>0, clean_mode 1 allows 0\r\n");
    } else if (rc == -10) {
      tx_str("ERR SEQ SK fmt=0/1/2\r\n");
    } else if (rc == -11) {
      tx_str("ERR SEQ ASPMODE fmt=0/1/2\r\n");
    } else if (rc == -12) {
      tx_str("ERR SEQ ASPT fmt=1..3600s\r\n");
    } else if (rc == -13) {
      tx_str("ERR SEQ CYC fmt=1..5\r\n");
    } else {
      tx_str("ERR SEQ fmt=SEQ,A12,255,300,1,2,60,1,0,5,2 / SEQ,A8,4095,300,1,0,60,0,0,5,2\r\n");
    }
    return;
  }
  if (eq_icase(line, "SKC?")) {
    print_shake_levels();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'S') && (toupper((unsigned char)line[1]) == 'K') &&
      (toupper((unsigned char)line[2]) == 'C')) {
    app_shake_cfg_t cfg;
    uint8_t level = 0u;
    int rc = -1;

    if (parse_skc_line(line, &level, &cfg) == 0) {
      rc = APP_SetShakeLevelConfig(level, &cfg);
    }
    if (rc == 0) {
      print_shake_level(level);
    } else if (rc == -2) {
      tx_str("ERR SKC BUSY\r\n");
    } else {
      tx_str("ERR SKC fmt=SKC0,36,4200,90,3 / SKC1,50,5400,105,3 / SKC2,65,6600,120,4\r\n");
    }
    return;
  }
  if (eq_icase(line, "SO?")) {
    print_soak_cmd_help();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'S') && (toupper((unsigned char)line[1]) == 'O') &&
      (toupper((unsigned char)line[2]) == 'C')) {
    tx_str("ERR SOC REMOVED; use SO15\r\n");
    return;
  }
  if (eq_icase(line, "DRC?")) {
    print_drain_cfg();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'D') && (toupper((unsigned char)line[1]) == 'R') &&
      (toupper((unsigned char)line[2]) == 'C') && (line[3] != '\0')) {
    app_drain_cfg_t cfg;
    int rc = -1;
    if (parse_drc_line(line + 3, &cfg) == 0) {
      rc = APP_SetDrainConfig(&cfg);
    }
    if (rc == 0) {
      print_drain_cfg();
    } else if (rc == -2) {
      tx_str("ERR DRC BUSY\r\n");
    } else {
      tx_str("ERR DRC fmt=DRC1600,2150,11,80,50[,100]\r\n");
    }
    return;
  }
  if (eq_icase(line, "PWC?")) {
    print_all_plate_layout_cfg();
    return;
  }
  if (eq_icase(line, "BASP?")) {
    print_basp_plan();
    return;
  }
  if (eq_icase(line, "BFILL?")) {
    print_bfill_plan();
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'P') && (toupper((unsigned char)line[1]) == 'W') &&
      (toupper((unsigned char)line[2]) == 'C') && (line[3] != '\0')) {
    size_t len = strlen(line);
    if (line[len - 1u] == '?') {
      char layout_code[4];
      char tok[4];
      size_t n = len - 4u;
      if (n == 0u || n >= sizeof(tok)) { tx_str("ERR PWC? fmt=PWCA12? / PWCA8?\r\n"); return; }
      memcpy(tok, line + 3, n);
      tok[n] = '\0';
      if (normalize_layout_token(tok, layout_code, sizeof(layout_code)) != 0) { tx_str("ERR PWC? fmt=PWCA12? / PWCA8?\r\n"); return; }
      print_plate_layout_cfg(layout_code);
      return;
    } else {
      char layout_code[4];
      app_plate_layout_cfg_t cfg;
      int rc = -1;
      if (parse_pwc_line(line + 3, layout_code, sizeof(layout_code), &cfg) == 0) {
        rc = APP_SetPlateLayoutConfig(layout_code, &cfg);
      }
      if (rc == 0) {
        print_plate_layout_cfg(layout_code);
      } else if (rc == -2) {
        tx_str("ERR PWC BUSY\r\n");
      } else {
        tx_str("ERR PWC fmt=PWCA12,585,90,89 / PWCA8,540,90,89\r\n");
      }
      return;
    }
  }
  if (((toupper((unsigned char)line[0]) == 'B') && (toupper((unsigned char)line[1]) == 'A') &&
       (toupper((unsigned char)line[2]) == 'S') && (toupper((unsigned char)line[3]) == 'P') &&
       (line[4] != '\0'))) {
    char layout_code[4];
    uint16_t rowmask;
    uint8_t mode;
    uint16_t point_time_s;
    UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
    int rc = -1;
    if (parse_basp_line(line + 4, layout_code, sizeof(layout_code), &rowmask, &mode, &point_time_s) == 0) {
      rc = APP_RequestBatchAspirate(layout_code, rowmask, mode, point_time_s);
    }
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) {
      tx_str("OK BASP START\r\n");
      print_basp_plan();
      tx_str("NOTE BASP STEP4 CORE FLOW + ZH/XH HOME + W0/A0 END\r\n");
    } else if (rc == -2) {
      tx_str("ERR BASP BUSY\r\n");
    } else if (rc == -3) {
      tx_str("ERR BASP FULL\r\n");
    } else if (rc == -4) {
      tx_str("ERR BASP LAYOUT\r\n");
    } else if (rc == -5) {
      tx_str("ERR BASP ROWMASK\r\n");
    } else if (rc == -6) {
      tx_str("ERR BASP MODE fmt=0/1/2\r\n");
    } else if (rc == -7) {
      tx_str("ERR BASP TIME fmt=1..3600s per point\r\n");
    } else {
      tx_str("ERR BASP fmt=BASPA12,239,1,3 / BASPA8,4095,2,2\r\n");
    }
    return;
  }

  if (((toupper((unsigned char)line[0]) == 'B') && (toupper((unsigned char)line[1]) == 'F') &&
       (toupper((unsigned char)line[2]) == 'I') && (toupper((unsigned char)line[3]) == 'L') &&
       (toupper((unsigned char)line[4]) == 'L') && (line[5] != '\0'))) {
    char layout_code[4];
    uint16_t rowmask;
    uint16_t ul_per_hole;
    uint8_t liquid_id;
    UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
    int rc = -1;
    if (parse_bfill_line(line + 5, layout_code, sizeof(layout_code), &rowmask, &ul_per_hole, &liquid_id) == 0) {
      rc = APP_RequestBatchFill(layout_code, rowmask, ul_per_hole, liquid_id);
    }
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) {
      tx_str("OK BFILL QUEUED\r\n");
      print_bfill_plan();
      tx_str("NOTE BFILL DIRECT: Z moves to target height first, then valve+pump timer; final XH/ZH before DONE\r\n");
    } else if (rc == -2) {
      tx_str("ERR BFILL BUSY\r\n");
    } else if (rc == -4) {
      tx_str("ERR BFILL LAYOUT\r\n");
    } else if (rc == -5) {
      tx_str("ERR BFILL ROWMASK\r\n");
    } else if (rc == -6) {
      tx_str("ERR BFILL LIQ\r\n");
    } else if (rc == -7) {
      tx_str("ERR BFILL UL fmt=BFILLA12,239,100,0\r\n");
    } else {
      tx_str("ERR BFILL fmt=BFILLA12,239,100,0 / BFILLA8,4095,100,0\r\n");
    }
    return;
  }

  if (eq_icase(line, "RW")) {
    UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
    int rc = APP_RequestRowWash();
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) tx_str("OK RW QUEUED\r\n");
    else if (rc == -2) tx_str("ERR RW BUSY\r\n");
    else if (rc == -3) tx_str("ERR RW FULL\r\n");
    else tx_str("ERR RW PRECOND\r\n");
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'P') && (toupper((unsigned char)line[1]) == 'W') && (line[2] != '\0')) {
    char layout_code[4];
    uint8_t rows = 0u, loops = 0u;
    UART_HandleTypeDef *prev_proc_report_hu;
    int rc;
    if (parse_pw_line(line + 2, layout_code, sizeof(layout_code), &rows, &loops) != 0) {
      tx_str("ERR PW fmt=PWA12,8,2 / PWA8,12,2\r\n");
      return;
    }
    prev_proc_report_hu = cmd_capture_proc_report_uart();
    rc = APP_RequestPlateWash(layout_code, rows, loops);
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) tx_str("OK PW QUEUED\r\n");
    else if (rc == -2) tx_str("ERR PW BUSY\r\n");
    else if (rc == -3) tx_str("ERR PW FULL\r\n");
    else if (rc == -4) tx_str("ERR PW LAYOUT\r\n");
    else if (rc == -5) tx_str("ERR PW ARG\r\n");
    else tx_str("ERR PW PRECOND\r\n");
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'S') && (toupper((unsigned char)line[1]) == 'K')) {
    if (line[2] >= '0' && line[2] <= '2' && line[3] == '\0') {
      uint8_t level = (uint8_t)(line[2] - '0');
      UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
      int rc = APP_RequestShake(level);
      cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
      if (rc == 0) tx_printf("OK SK%u QUEUED\r\n", (unsigned)level);
      else if (rc == -2) tx_str("ERR SK BUSY\r\n");
      else tx_str("ERR SK PRECOND\r\n");
    } else {
      tx_str("ERR SK fmt=SK0/weak SK1/mid SK2/strong\r\n");
    }
    return;
  }
  if ((toupper((unsigned char)line[0]) == 'S') && (toupper((unsigned char)line[1]) == 'O')) {
    uint16_t soak_time_t10 = 0u;
    UART_HandleTypeDef *prev_proc_report_hu;
    int rc;
    if (parse_so_time_t10(line + 2, &soak_time_t10) != 0) {
      tx_str("ERR SO fmt=SO15 / SO15.5\r\n");
      return;
    }
    prev_proc_report_hu = cmd_capture_proc_report_uart();
    rc = APP_RequestSoak(soak_time_t10);
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) tx_str("OK SO QUEUED\r\n");
    else if (rc == -2) tx_str("ERR SO BUSY\r\n");
    else tx_str("ERR SO PRECOND\r\n");
    return;
  }
  if (eq_icase(line, "DR")) {
    UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
    int rc = APP_RequestDrain();
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) tx_str("OK DR QUEUED\r\n");
    else if (rc == -2) tx_str("ERR DR BUSY\r\n");
    else if (rc == -3) tx_str("ERR DR FULL\r\n");
    else tx_str("ERR DR PRECOND\r\n");
    return;
  }

  if (handle_axis_line(line)) return;

  if (eq_icase(line, "L") || eq_icase(line, "L?")) {
    tx_printf("L PC3=%u RAW=%u\r\n",
              (unsigned)Sensors_GetFullWater(),
              (unsigned)BSP_FullWater_GetRaw());
    return;
  }
  if (eq_icase(line, "K") || eq_icase(line, "K?")) {
    tx_printf("FG PA5=%u RAW=%u\r\n",
              (unsigned)Sensors_GetPE3(),
              (unsigned)BSP_PE3_GetRaw());
    return;
  }
  if (eq_icase(line, "A0")) { all_off(); return; }
  if (eq_icase(line, "V10")) { set_valve(1u, 0u); return; }
  if (eq_icase(line, "V11")) { set_valve(1u, 1u); return; }
  if (eq_icase(line, "V20")) { set_valve(2u, 0u); return; }
  if (eq_icase(line, "V21")) { set_valve(2u, 1u); return; }
  if (eq_icase(line, "V30")) { set_valve(3u, 0u); return; }
  if (eq_icase(line, "V31")) { set_valve(3u, 1u); return; }

  if (((line[0] == 'P') || (line[0] == 'p')) && (sscanf(line + 1, "%lu", &v) == 1)) {
    set_pump_percent(v);
    return;
  }
  if (((line[0] == 'W') || (line[0] == 'w')) && (sscanf(line + 1, "%lu", &v) == 1)) {
    set_waste_pump_percent(v);
    return;
  }

  tx_str("ERR CMD\r\n");
  print_help();
}


static uint8_t hmi_line_is_seq_start(const char *line)
{
  if (line == NULL) return 0u;
  if (line[0] == '\0' || line[1] == '\0' || line[2] == '\0') return 0u;
  return ((toupper((unsigned char)line[0]) == 'S') &&
          (toupper((unsigned char)line[1]) == 'E') &&
          (toupper((unsigned char)line[2]) == 'Q') &&
          ((line[3] == ',') || (line[3] == ' ') || (line[3] == '\t'))) ? 1u : 0u;
}

static void handle_hmi_line(const char *line)
{
  /* USART1 is the HMI command port: allow DR, SEQ and workflow controls only.
   * USART3 keeps the full debug command table. */
  while ((*line == ' ') || (*line == '\t')) line++;
  if (*line == '\0') return;

  if (handle_wf_control_line(line)) return;

  if (eq_icase(line, "DR")) {
    UART_HandleTypeDef *prev_proc_report_hu = cmd_capture_proc_report_uart();
    int rc = APP_RequestDrain();
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);
    if (rc == 0) tx_str("OK DR QUEUED\r\n");
    else if (rc == -2) tx_str("ERR DR BUSY\r\n");
    else if (rc == -3) tx_str("ERR DR FULL\r\n");
    else tx_str("ERR DR PRECOND\r\n");
    return;
  }

  if (hmi_line_is_seq_start(line)) {
    app_seq_cfg_t cfg;
    UART_HandleTypeDef *prev_proc_report_hu;
    int rc = -1;

    prev_proc_report_hu = cmd_capture_proc_report_uart();
    if (parse_seq_line(line + 3, &cfg) == 0) {
      rc = APP_RequestSequence(&cfg);
    }
    cmd_restore_proc_report_uart_on_error(prev_proc_report_hu, rc);

    if (rc == 0) {
      /* HMI 口只返回简短确认，详细参数和调试信息留给 USART3。 */
      tx_str("OK SEQ START\r\n");
    } else if (rc == -2) {
      tx_str("ERR SEQ BUSY\r\n");
    } else if (rc == -4) {
      tx_str("ERR SEQ LAYOUT\r\n");
    } else if (rc == -5) {
      tx_str("ERR SEQ ROWMASK\r\n");
    } else if (rc == -6) {
      tx_str("ERR SEQ UL\r\n");
    } else if (rc == -7) {
      tx_str("ERR SEQ LIQ\r\n");
    } else if (rc == -8) {
      tx_str("ERR SEQ CMODE\r\n");
    } else if (rc == -9) {
      tx_str("ERR SEQ SOAK\r\n");
    } else if (rc == -10) {
      tx_str("ERR SEQ SK\r\n");
    } else if (rc == -11) {
      tx_str("ERR SEQ ASPMODE\r\n");
    } else if (rc == -12) {
      tx_str("ERR SEQ ASPT\r\n");
    } else if (rc == -13) {
      tx_str("ERR SEQ CYC\r\n");
    } else {
      tx_str("ERR SEQ FMT\r\n");
    }
    return;
  }

  tx_str("ERR HMI CMD\r\n");
}

static cmd_uart_ctx_t* cmd_ctx_from_huart(UART_HandleTypeDef *huart, uint8_t *idx_out)
{
  uint8_t i;
  for (i = 0u; i < 2u; ++i) {
    if (s_ports[i].enabled != 0u && s_ports[i].hu == huart) {
      if (idx_out != NULL) *idx_out = i;
      return &s_ports[i];
    }
  }
  return NULL;
}

static void queue_line(uint8_t port_idx, const char *line)
{
  uint8_t wr;

  if (line == NULL || line[0] == '\0') return;
  if (s_line_q_count >= CMD_LINE_Q_DEPTH) {
    s_line_q_overflow_pending = 1u;
    return;
  }

  wr = s_line_q_wr;
  s_line_q[wr].port_idx = port_idx;
  strncpy(s_line_q[wr].line, line, CMD_LINE_MAX - 1u);
  s_line_q[wr].line[CMD_LINE_MAX - 1u] = '\0';
  s_line_q_wr = (uint8_t)((wr + 1u) % CMD_LINE_Q_DEPTH);
  s_line_q_count++;
}

static void flush_line_on_idle(cmd_uart_ctx_t *ctx, uint8_t port_idx)
{
  if (ctx == NULL || ctx->lw == 0u) return;
  ctx->line[ctx->lw] = '\0';
  queue_line(port_idx, ctx->line);
  ctx->lw = 0u;
}

static void feed_char(cmd_uart_ctx_t *ctx, uint8_t port_idx, uint8_t c)
{
  if (ctx == NULL) return;
  if ((c == '\r') || (c == '\n')) {
    flush_line_on_idle(ctx, port_idx);
    return;
  }
  if ((c < 0x20u) || (c > 0x7Eu)) return;

  if (ctx->lw < (sizeof(ctx->line) - 1u)) {
    ctx->line[ctx->lw++] = (char)c;
  } else {
    ctx->lw = 0u;
    s_line_too_long_pending = 1u;
  }
}

void CMD_Init(UART_HandleTypeDef *debug_huart, UART_HandleTypeDef *screen_huart)
{
  uint8_t i;

  s_debug_hu = debug_huart;
  s_screen_hu = screen_huart;
  s_reply_hu = s_debug_hu;
  s_proc_report_hu = 0;
  memset(s_ports, 0, sizeof(s_ports));
  s_ports[0].hu = debug_huart;
  s_ports[0].enabled = (debug_huart != NULL) ? 1u : 0u;
  s_ports[1].hu = screen_huart;
  s_ports[1].enabled = (screen_huart != NULL) ? 1u : 0u;
  s_line_q_wr = 0u;
  s_line_q_rd = 0u;
  s_line_q_count = 0u;
  s_line_too_long_pending = 0u;
  s_line_q_overflow_pending = 0u;
  memset(s_line_q, 0, sizeof(s_line_q));

  for (i = 0u; i < 2u; ++i) {
    if (s_ports[i].enabled == 0u) continue;
    s_ports[i].rd = 0u;
    s_ports[i].lw = 0u;
    memset(s_ports[i].rx, 0, sizeof(s_ports[i].rx));
    memset(s_ports[i].line, 0, sizeof(s_ports[i].line));
    HAL_UART_Receive_DMA(s_ports[i].hu, s_ports[i].rx, CMD_RXBUF_SZ);
    __HAL_UART_ENABLE_IT(s_ports[i].hu, UART_IT_IDLE);
  }

  if (s_debug_hu != NULL) {
    tx_str("\r\n[CMD] Ready: USART3 debug full cmds; USART1 HMI DR/SEQ/WF controls\r\n");
    print_help();
  }
}

void CMD_OnUartIrq(UART_HandleTypeDef *huart)
{
  uint16_t wr;
  uint8_t port_idx = 0u;
  cmd_uart_ctx_t *ctx = cmd_ctx_from_huart(huart, &port_idx);

  if (ctx == NULL) return;
  if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET) {
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    if (huart->hdmarx == NULL) return;
    wr = (uint16_t)(CMD_RXBUF_SZ - __HAL_DMA_GET_COUNTER(huart->hdmarx));
    while (ctx->rd != wr) {
      uint8_t c = ctx->rx[ctx->rd];
      ctx->rd++;
      if (ctx->rd >= CMD_RXBUF_SZ) ctx->rd = 0u;
      feed_char(ctx, port_idx, c);
    }
    flush_line_on_idle(ctx, port_idx);
  }
}

void CMD_Task(void)
{
  while (s_line_q_count != 0u) {
    char line[CMD_LINE_MAX];
    uint8_t rd = s_line_q_rd;
    uint8_t port_idx = s_line_q[rd].port_idx;

    strncpy(line, s_line_q[rd].line, CMD_LINE_MAX - 1u);
    line[CMD_LINE_MAX - 1u] = '\0';
    s_line_q_rd = (uint8_t)((rd + 1u) % CMD_LINE_Q_DEPTH);
    s_line_q_count--;
    s_reply_hu = (port_idx < 2u && s_ports[port_idx].enabled != 0u) ? s_ports[port_idx].hu : s_debug_hu;
    if (port_idx == 1u) {
      handle_hmi_line(line);
    } else {
      handle_line(line);
    }
    s_reply_hu = s_debug_hu;
  }

  if (s_line_too_long_pending != 0u) {
    s_line_too_long_pending = 0u;
    tx_str("ERR LINE TOO LONG\r\n");
  }
  if (s_line_q_overflow_pending != 0u) {
    s_line_q_overflow_pending = 0u;
    tx_str("ERR CMD QUEUE FULL\r\n");
  }
}
