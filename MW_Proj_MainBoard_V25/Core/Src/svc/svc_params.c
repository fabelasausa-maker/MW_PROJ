#include "svc/svc_params.h"
#include "stm32f1xx_hal.h"
#include <string.h>
#include <stddef.h>

#define PARAM_STORE_MAGIC            0x31524150u  /* 'PAR1' */
#define PARAM_STORE_VERSION          0x00010006u
#define PARAM_STORE_VERSION_V5       0x00010005u
#define PARAM_STORE_VERSION_V4       0x00010004u
#define PARAM_STORE_VERSION_V3       0x00010003u
#define PARAM_STORE_VERSION_V2       0x00010002u
#define PARAM_SAVE_DEFER_MS          500u
#define PARAM_FLASH_SIZE_REG_ADDR    0x1FFFF7E0u
#define PARAM_PLATE_LAYOUT_COUNT     2u

typedef struct {
  int32_t points[PARAM_X_TABLE_SIZE];
  uint16_t valid_mask;
} x_table_t;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t length;
  uint32_t crc32;
  motion_calib_t calib;
  motion_limits_t limA;
  app_row_wash_cfg_t row_wash;
  app_plate_layout_cfg_t plate_layout[PARAM_PLATE_LAYOUT_COUNT];
  int32_t points[PARAM_X_TABLE_SIZE];
  uint16_t valid_mask;
  uint16_t reserved;
} param_store_v2_t;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t length;
  uint32_t crc32;
  motion_calib_t calib;
  motion_limits_t limA;
  app_row_wash_cfg_t row_wash;
  app_shake_cfg_t shake;
  app_soak_cfg_t soak;
  app_plate_layout_cfg_t plate_layout[PARAM_PLATE_LAYOUT_COUNT];
  int32_t points[PARAM_X_TABLE_SIZE];
  uint16_t valid_mask;
  uint16_t reserved;
} param_store_v3_t;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t length;
  uint32_t crc32;
  motion_calib_t calib;
  motion_limits_t limA;
  app_row_wash_cfg_t row_wash;
  app_shake_cfg_t shake;
  app_soak_cfg_t soak;
  uint16_t x_target_mm10;
  uint16_t z_work_mm10;
  uint8_t  valve_index;
  uint8_t  feed_pct;
  uint16_t feed_time_t10;
  app_plate_layout_cfg_t plate_layout[PARAM_PLATE_LAYOUT_COUNT];
  int32_t points[PARAM_X_TABLE_SIZE];
  uint16_t valid_mask;
  uint16_t reserved;
} param_store_v4_t;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t length;
  uint32_t crc32;
  motion_calib_t calib;
  motion_limits_t limA;
  app_row_wash_cfg_t row_wash;
  app_shake_cfg_t shake;
  app_soak_cfg_t soak;
  app_drain_cfg_t drain;
  app_plate_layout_cfg_t plate_layout[PARAM_PLATE_LAYOUT_COUNT];
  int32_t points[PARAM_X_TABLE_SIZE];
  uint16_t valid_mask;
  uint16_t reserved;
} param_store_t;

static motion_calib_t s_calib = { .steps_per_9_5 = 60u };
static motion_limits_t s_limA = { .v_min = 200u, .v_max = 800u, .acc = 8000u, .dec = 8000u };
static app_row_wash_cfg_t s_row_wash = { 148u, 90u, 20u, 80u, 40u, 30u };
static app_shake_cfg_t s_shake = { 10u, 4000u, 20u, 3u };
static app_soak_cfg_t s_soak = { 100u, 30u };
static app_drain_cfg_t s_drain = { 1600u, 2150u, 1u, 80u, 100u, 50u };
static app_plate_layout_cfg_t s_plate_layout[PARAM_PLATE_LAYOUT_COUNT] = {
  { 5850, 900u, 890u },
  { 5400, 900u, 890u }
};
static x_table_t s_x_table;
static uint8_t s_loaded_from_flash = 0u;
static uint8_t s_dirty = 0u;
static uint32_t s_save_deadline_ms = 0u;

static uint8_t param_row_wash_cfg_valid(const app_row_wash_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->z_major10 == 0u || cfg->z_return_major10 == 0u) return 0u;
  if (cfg->feed_pct > 100u || cfg->waste_pct > 100u) return 0u;
  if (cfg->feed_time_t10 == 0u || cfg->waste_time_t10 == 0u) return 0u;
  return 1u;
}

static uint8_t param_plate_layout_cfg_valid(const app_plate_layout_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->x_start_mm10 < 0) return 0u;
  if (cfg->step_even_mm10 == 0u || cfg->step_odd_mm10 == 0u) return 0u;
  return 1u;
}

static void param_plate_layout_upgrade_legacy_scale(app_plate_layout_cfg_t *cfg)
{
  if (cfg == NULL) return;

  /* v5 曾把 PWCA12,585 直接存成 585(mm10)，导致实际只到 58.5mm。
   * 这里把明显偏小的板位配置恢复到旧串口命令口径：585 -> 5850(mm10)。 */
  if (cfg->x_start_mm10 > 0 && cfg->x_start_mm10 < 1000) {
    cfg->x_start_mm10 *= 10;
  }
  if (cfg->step_even_mm10 > 0u && cfg->step_even_mm10 < 200u) {
    cfg->step_even_mm10 = (uint16_t)(cfg->step_even_mm10 * 10u);
  }
  if (cfg->step_odd_mm10 > 0u && cfg->step_odd_mm10 < 200u) {
    cfg->step_odd_mm10 = (uint16_t)(cfg->step_odd_mm10 * 10u);
  }
}

static uint8_t param_shake_cfg_valid(const app_shake_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->amp_mm10 == 0u) return 0u;
  if (cfg->speed_hz == 0u) return 0u;
  if (cfg->shake_time_t10 == 0u) return 0u;
  return 1u;
}

static uint8_t param_soak_cfg_valid(const app_soak_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->soak_time_t10 == 0u) return 0u;
  if (cfg->z_safe_major10 == 0u) return 0u;
  return 1u;
}

static uint8_t param_drain_cfg_valid(const app_drain_cfg_t *cfg)
{
  if (cfg == NULL) return 0u;
  if (cfg->x_target_mm10 == 0u || cfg->z_work_mm10 == 0u) return 0u;
  if (cfg->valve_index < 1u || cfg->valve_index > 3u) return 0u;
  if (cfg->feed_pct > 100u || cfg->waste_pct > 100u) return 0u;
  if (cfg->feed_time_t10 == 0u) return 0u;
  return 1u;
}

static uint8_t tick_reached(uint32_t now, uint32_t deadline)
{
  return ((int32_t)(now - deadline) >= 0) ? 1u : 0u;
}

static uint32_t param_crc32(const void *data, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFu;
  uint32_t i;
  uint8_t j;

  for (i = 0u; i < len; ++i) {
    crc ^= p[i];
    for (j = 0u; j < 8u; ++j) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

static uint32_t param_flash_size_kb(void)
{
  return (uint32_t)(*(volatile const uint16_t *)PARAM_FLASH_SIZE_REG_ADDR);
}

static uint32_t param_flash_page_size(void)
{
  uint32_t kb = param_flash_size_kb();
  return (kb > 128u) ? 2048u : 1024u;
}

static uint32_t param_flash_addr(void)
{
  uint32_t kb = param_flash_size_kb();
  uint32_t page = param_flash_page_size();
  return FLASH_BASE + (kb * 1024u) - page;
}

static void param_load_defaults(void)
{
  memset(&s_x_table, 0, sizeof(s_x_table));
  s_calib.steps_per_9_5 = 60u;
  s_limA.v_min = 200u;
  s_limA.v_max = 800u;
  s_limA.acc = 8000u;
  s_limA.dec = 8000u;
  s_row_wash.z_major10 = 148u;
  s_row_wash.feed_pct = 90u;
  s_row_wash.feed_time_t10 = 20u;
  s_row_wash.waste_pct = 80u;
  s_row_wash.waste_time_t10 = 70u;
  s_row_wash.z_return_major10 = 30u;
  s_shake.amp_mm10 = 10u;
  s_shake.speed_hz = 4000u;
  s_shake.shake_time_t10 = 20u;
  s_shake.settle_time_t10 = 3u;
  s_soak.soak_time_t10 = 100u;
  s_soak.z_safe_major10 = 30u;
  s_drain.x_target_mm10 = 1600u;
  s_drain.z_work_mm10 = 2150u;
  s_drain.valve_index = 1u;
  s_drain.feed_pct = 80u;
  s_drain.waste_pct = 100u;
  s_drain.feed_time_t10 = 50u;
  s_plate_layout[0].x_start_mm10 = 5850;
  s_plate_layout[0].step_even_mm10 = 900u;
  s_plate_layout[0].step_odd_mm10 = 890u;
  s_plate_layout[1].x_start_mm10 = 5400;
  s_plate_layout[1].step_even_mm10 = 900u;
  s_plate_layout[1].step_odd_mm10 = 890u;
  s_x_table.points[0] = 0;
  s_x_table.valid_mask = 0x0001u;
}

static void param_mark_dirty(void)
{
  s_dirty = 1u;
  s_save_deadline_ms = HAL_GetTick() + PARAM_SAVE_DEFER_MS;
}

static int param_store_build(param_store_t *st)
{
  if (st == NULL) return -1;
  memset(st, 0, sizeof(*st));
  st->magic = PARAM_STORE_MAGIC;
  st->version = PARAM_STORE_VERSION;
  st->length = (uint32_t)sizeof(*st);
  st->calib = s_calib;
  st->limA = s_limA;
  st->row_wash = s_row_wash;
  st->shake = s_shake;
  st->soak = s_soak;
  st->drain = s_drain;
  memcpy(st->plate_layout, s_plate_layout, sizeof(st->plate_layout));
  memcpy(st->points, s_x_table.points, sizeof(st->points));
  st->valid_mask = s_x_table.valid_mask;
  st->crc32 = param_crc32(&st->calib, (uint32_t)(sizeof(*st) - offsetof(param_store_t, calib)));
  return 0;
}

static int param_store_apply(const param_store_t *st)
{
  uint32_t crc;
  if (st == NULL) return -1;
  if (st->magic != PARAM_STORE_MAGIC) return -2;

  if (st->version == PARAM_STORE_VERSION && st->length == (uint32_t)sizeof(*st)) {
    crc = param_crc32(&st->calib, (uint32_t)(sizeof(*st) - offsetof(param_store_t, calib)));
    if (crc != st->crc32) return -5;
    if (!param_row_wash_cfg_valid(&st->row_wash)) return -6;
    if (!param_shake_cfg_valid(&st->shake)) return -9;
    if (!param_soak_cfg_valid(&st->soak)) return -10;
    if (!param_drain_cfg_valid(&st->drain)) return -11;
    if (!param_plate_layout_cfg_valid(&st->plate_layout[0])) return -7;
    if (!param_plate_layout_cfg_valid(&st->plate_layout[1])) return -8;

    s_calib = st->calib;
    s_limA = st->limA;
    s_row_wash = st->row_wash;
    s_shake = st->shake;
    s_soak = st->soak;
    s_drain = st->drain;
    memcpy(s_plate_layout, st->plate_layout, sizeof(s_plate_layout));
    memcpy(s_x_table.points, st->points, sizeof(s_x_table.points));
    s_x_table.valid_mask = st->valid_mask;
    return 0;
  }

  if (st->version == PARAM_STORE_VERSION_V5 && st->length == (uint32_t)sizeof(param_store_t)) {
    crc = param_crc32(&st->calib, (uint32_t)(sizeof(*st) - offsetof(param_store_t, calib)));
    if (crc != st->crc32) return -5;
    if (!param_row_wash_cfg_valid(&st->row_wash)) return -6;
    if (!param_shake_cfg_valid(&st->shake)) return -9;
    if (!param_soak_cfg_valid(&st->soak)) return -10;
    if (!param_drain_cfg_valid(&st->drain)) return -11;
    if (!param_plate_layout_cfg_valid(&st->plate_layout[0])) return -7;
    if (!param_plate_layout_cfg_valid(&st->plate_layout[1])) return -8;

    s_calib = st->calib;
    s_limA = st->limA;
    s_row_wash = st->row_wash;
    s_shake = st->shake;
    s_soak = st->soak;
    s_drain = st->drain;
    memcpy(s_plate_layout, st->plate_layout, sizeof(s_plate_layout));
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[0]);
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[1]);
    memcpy(s_x_table.points, st->points, sizeof(s_x_table.points));
    s_x_table.valid_mask = st->valid_mask;
    param_mark_dirty();
    return 0;
  }

  if (st->version == PARAM_STORE_VERSION_V4 && st->length == (uint32_t)sizeof(param_store_v4_t)) {
    const param_store_v4_t *old = (const param_store_v4_t *)st;
    crc = param_crc32(&old->calib, (uint32_t)(sizeof(*old) - offsetof(param_store_v4_t, calib)));
    if (crc != old->crc32) return -5;
    if (!param_row_wash_cfg_valid(&old->row_wash)) return -6;
    if (!param_shake_cfg_valid(&old->shake)) return -9;
    if (!param_soak_cfg_valid(&old->soak)) return -10;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[0])) return -7;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[1])) return -8;

    s_calib = old->calib;
    s_limA = old->limA;
    s_row_wash = old->row_wash;
    s_shake = old->shake;
    s_soak = old->soak;
    s_drain.x_target_mm10 = old->x_target_mm10;
    s_drain.z_work_mm10 = old->z_work_mm10;
    s_drain.valve_index = old->valve_index;
    s_drain.feed_pct = old->feed_pct;
    s_drain.feed_time_t10 = old->feed_time_t10;
    s_drain.waste_pct = 100u;
    memcpy(s_plate_layout, old->plate_layout, sizeof(s_plate_layout));
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[0]);
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[1]);
    memcpy(s_x_table.points, old->points, sizeof(s_x_table.points));
    s_x_table.valid_mask = old->valid_mask;
    return 0;
  }

  if (st->version == PARAM_STORE_VERSION_V3 && st->length == (uint32_t)sizeof(param_store_v3_t)) {
    const param_store_v3_t *old = (const param_store_v3_t *)st;
    crc = param_crc32(&old->calib, (uint32_t)(sizeof(*old) - offsetof(param_store_v3_t, calib)));
    if (crc != old->crc32) return -5;
    if (!param_row_wash_cfg_valid(&old->row_wash)) return -6;
    if (!param_shake_cfg_valid(&old->shake)) return -9;
    if (!param_soak_cfg_valid(&old->soak)) return -10;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[0])) return -7;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[1])) return -8;

    s_calib = old->calib;
    s_limA = old->limA;
    s_row_wash = old->row_wash;
    s_shake = old->shake;
    s_soak = old->soak;
    memcpy(s_plate_layout, old->plate_layout, sizeof(s_plate_layout));
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[0]);
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[1]);
    memcpy(s_x_table.points, old->points, sizeof(s_x_table.points));
    s_x_table.valid_mask = old->valid_mask;
    /* 新增的 DR 默认配置沿用默认值，避免旧版 Flash 升级后丢配置。 */
    return 0;
  }

  if (st->version == PARAM_STORE_VERSION_V2 && st->length == (uint32_t)sizeof(param_store_v2_t)) {
    const param_store_v2_t *old = (const param_store_v2_t *)st;
    crc = param_crc32(&old->calib, (uint32_t)(sizeof(*old) - offsetof(param_store_v2_t, calib)));
    if (crc != old->crc32) return -5;
    if (!param_row_wash_cfg_valid(&old->row_wash)) return -6;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[0])) return -7;
    if (!param_plate_layout_cfg_valid(&old->plate_layout[1])) return -8;

    s_calib = old->calib;
    s_limA = old->limA;
    s_row_wash = old->row_wash;
    memcpy(s_plate_layout, old->plate_layout, sizeof(s_plate_layout));
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[0]);
    param_plate_layout_upgrade_legacy_scale(&s_plate_layout[1]);
    memcpy(s_x_table.points, old->points, sizeof(s_x_table.points));
    s_x_table.valid_mask = old->valid_mask;
    /* 新增的振板/浸泡参数沿用默认值，避免旧版 Flash 升级后丢配置。 */
    return 0;
  }

  return -3;
}

static int param_flash_load(void)
{
  const param_store_t *st = (const param_store_t *)param_flash_addr();
  return param_store_apply(st);
}

static int param_flash_save(void)
{
  HAL_StatusTypeDef hs;
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0u;
  uint32_t addr = param_flash_addr();
  uint32_t i;
  const uint32_t *src;
  param_store_t st;

  if (param_store_build(&st) != 0) return -1;

  hs = HAL_FLASH_Unlock();
  if (hs != HAL_OK) return -2;

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = addr;
  erase.NbPages = 1u;
  hs = HAL_FLASHEx_Erase(&erase, &page_error);
  if (hs != HAL_OK) {
    HAL_FLASH_Lock();
    return -3;
  }

  src = (const uint32_t *)&st;
  for (i = 0u; i < (uint32_t)(sizeof(st) / 4u); ++i) {
    hs = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i * 4u, src[i]);
    if (hs != HAL_OK) {
      HAL_FLASH_Lock();
      return -4;
    }
  }

  HAL_FLASH_Lock();
  s_dirty = 0u;
  return 0;
}

void PARAM_Init(void)
{
  param_load_defaults();
  s_loaded_from_flash = 0u;
  s_dirty = 0u;
  s_save_deadline_ms = 0u;

  if (param_flash_load() == 0) {
    s_loaded_from_flash = 1u;
  }
}

void PARAM_Task(void)
{
  if (s_dirty && tick_reached(HAL_GetTick(), s_save_deadline_ms)) {
    (void)param_flash_save();
  }
}

const motion_calib_t* PARAM_Calib(void)
{
  return &s_calib;
}

const motion_limits_t* PARAM_LimitsA(void)
{
  return &s_limA;
}

void PARAM_SetStepsPer95(uint32_t steps)
{
  if (steps < 1u) steps = 1u;
  if (s_calib.steps_per_9_5 == steps) return;
  s_calib.steps_per_9_5 = steps;
  param_mark_dirty();
}

uint8_t PARAM_WasLoadedFromFlash(void)
{
  return s_loaded_from_flash;
}

uint8_t PARAM_IsDirty(void)
{
  return s_dirty;
}

uint32_t PARAM_GetSaveDelayMs(void)
{
  return PARAM_SAVE_DEFER_MS;
}

uint32_t PARAM_GetSaveRemainingMs(void)
{
  uint32_t now;
  if (!s_dirty) return 0u;
  now = HAL_GetTick();
  if (tick_reached(now, s_save_deadline_ms)) return 0u;
  return (uint32_t)(s_save_deadline_ms - now);
}

uint32_t PARAM_GetFlashAddr(void)
{
  return param_flash_addr();
}

int PARAM_SaveNow(void)
{
  return param_flash_save();
}

uint8_t PARAM_XTableSize(void)
{
  return PARAM_X_TABLE_SIZE;
}

uint8_t PARAM_XTableIsValid(uint8_t index)
{
  if (index >= PARAM_X_TABLE_SIZE) return 0u;
  return (uint8_t)(((s_x_table.valid_mask >> index) & 0x1u) != 0u);
}

int PARAM_XTableGet(uint8_t index, int32_t *steps)
{
  if (index >= PARAM_X_TABLE_SIZE || steps == NULL) return -1;
  if (!PARAM_XTableIsValid(index)) return -2;
  *steps = s_x_table.points[index];
  return 0;
}

int PARAM_XTableSet(uint8_t index, int32_t steps)
{
  if (index >= PARAM_X_TABLE_SIZE) return -1;
  if (s_x_table.points[index] == steps && PARAM_XTableIsValid(index)) return 0;
  s_x_table.points[index] = steps;
  s_x_table.valid_mask |= (uint16_t)(1u << index);
  param_mark_dirty();
  return 0;
}

int PARAM_GetRowWashConfig(app_row_wash_cfg_t *cfg)
{
  if (cfg == NULL) return -1;
  *cfg = s_row_wash;
  return 0;
}

int PARAM_SetRowWashConfig(const app_row_wash_cfg_t *cfg)
{
  if (!param_row_wash_cfg_valid(cfg)) return -1;
  if (s_row_wash.z_major10 == cfg->z_major10 &&
      s_row_wash.feed_pct == cfg->feed_pct &&
      s_row_wash.feed_time_t10 == cfg->feed_time_t10 &&
      s_row_wash.waste_pct == cfg->waste_pct &&
      s_row_wash.waste_time_t10 == cfg->waste_time_t10 &&
      s_row_wash.z_return_major10 == cfg->z_return_major10) {
    return 0;
  }
  s_row_wash = *cfg;
  param_mark_dirty();
  return 0;
}


int PARAM_GetShakeConfig(app_shake_cfg_t *cfg)
{
  if (cfg == NULL) return -1;
  *cfg = s_shake;
  return 0;
}

int PARAM_SetShakeConfig(const app_shake_cfg_t *cfg)
{
  if (!param_shake_cfg_valid(cfg)) return -1;
  if (s_shake.amp_mm10 == cfg->amp_mm10 &&
      s_shake.speed_hz == cfg->speed_hz &&
      s_shake.shake_time_t10 == cfg->shake_time_t10 &&
      s_shake.settle_time_t10 == cfg->settle_time_t10) {
    return 0;
  }
  s_shake = *cfg;
  param_mark_dirty();
  return 0;
}

int PARAM_GetSoakConfig(app_soak_cfg_t *cfg)
{
  if (cfg == NULL) return -1;
  *cfg = s_soak;
  return 0;
}

int PARAM_SetSoakConfig(const app_soak_cfg_t *cfg)
{
  if (!param_soak_cfg_valid(cfg)) return -1;
  if (s_soak.soak_time_t10 == cfg->soak_time_t10 &&
      s_soak.z_safe_major10 == cfg->z_safe_major10) {
    return 0;
  }
  s_soak = *cfg;
  param_mark_dirty();
  return 0;
}

int PARAM_GetPlateLayout(uint8_t index, app_plate_layout_cfg_t *cfg)
{
  if (index >= PARAM_PLATE_LAYOUT_COUNT || cfg == NULL) return -1;
  *cfg = s_plate_layout[index];
  return 0;
}

int PARAM_SetPlateLayout(uint8_t index, const app_plate_layout_cfg_t *cfg)
{
  if (index >= PARAM_PLATE_LAYOUT_COUNT || !param_plate_layout_cfg_valid(cfg)) return -1;
  if (s_plate_layout[index].x_start_mm10 == cfg->x_start_mm10 &&
      s_plate_layout[index].step_even_mm10 == cfg->step_even_mm10 &&
      s_plate_layout[index].step_odd_mm10 == cfg->step_odd_mm10) {
    return 0;
  }
  s_plate_layout[index] = *cfg;
  param_mark_dirty();
  return 0;
}


int PARAM_GetDrainConfig(app_drain_cfg_t *cfg)
{
  if (cfg == NULL) return -1;
  *cfg = s_drain;
  return 0;
}

int PARAM_SetDrainConfig(const app_drain_cfg_t *cfg)
{
  if (!param_drain_cfg_valid(cfg)) return -1;
  if (s_drain.x_target_mm10 == cfg->x_target_mm10 &&
      s_drain.z_work_mm10 == cfg->z_work_mm10 &&
      s_drain.valve_index == cfg->valve_index &&
      s_drain.feed_pct == cfg->feed_pct &&
      s_drain.waste_pct == cfg->waste_pct &&
      s_drain.feed_time_t10 == cfg->feed_time_t10) {
    return 0;
  }
  s_drain = *cfg;
  param_mark_dirty();
  return 0;
}
