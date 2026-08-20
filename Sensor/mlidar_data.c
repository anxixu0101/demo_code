#include "mlidar_data.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "kalman_position.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart4;
#define ABSENCE_CONFIRM_MS 3000U  // 持续无人3s才确认离桌
#define PRESENCE_TIMEOUT_MS \
  1000U  // 超过此时间未收到 0x0A16
         // 帧则视为无人（毫秒）
#define RADAR_UART_TIMEOUT_MS 100U
#define RADAR_FLOAT_PAYLOAD_SIZE 4U
#define RADAR_RANGE_PAYLOAD_SIZE 8U
#define RADAR_POSITION_PAYLOAD_SIZE 8U
#define RADAR_TARGET_HEADER_SIZE 4U
#define RADAR_TARGET_RECORD_SIZE 16U
#define RADAR_POSITION_TIMEOUT_MS 1000U
#define RADAR_DEFAULT_SAMPLE_TIME_S 0.05f
#define RADAR_MAX_ABS_POSITION_M 20.0f
#define RADAR_HEART_RATE_TIMEOUT_MS 2000U
#define RADAR_STATIC_HOLD_MS 1200U
#define RADAR_STATIC_DISTANCE_THRESHOLD_M 0.035f
#define RADAR_STATIC_DOPPLER_THRESHOLD 1
#define RADAR_FRAME_TYPE_TARGET 0x0A04U
#define RADAR_FRAME_TYPE_BREATH 0x0A14U
#define RADAR_FRAME_TYPE_HEART 0x0A15U
#define RADAR_FRAME_TYPE_RANGE 0x0A16U
#define RADAR_FRAME_TYPE_POSITION 0x0A17U
#define UART_DATA_MASK 0xFFU
static volatile bool g_person_present = false;
static volatile uint32_t g_last_range_tick = 0;
static volatile bool g_person_ever_detected = false;
static uint32_t g_absence_start_tick = 0;  // 开始无人的时间戳

extern TinyFrame ft_rx;
static PcRingBuffer usart1_rb;
static RadarTargetPosition g_target_position;
static bool g_target_position_valid = false;
static KalmanPositionOutput g_filtered_position;
static uint32_t g_filter_tick_ms = 0U;
static bool g_filter_tick_valid = false;
static float g_heart_rate_bpm = 0.0f;
static uint32_t g_heart_rate_tick = 0U;
static bool g_heart_rate_valid = false;
static bool g_static_reference_valid = false;
static float g_static_reference_x_m = 0.0f;
static float g_static_reference_y_m = 0.0f;
static uint32_t g_static_start_tick = 0U;
static bool g_person_static = false;
static bool g_motion_valid = false;
static float g_motion_delta_x_m = 0.0f;
static float g_motion_delta_y_m = 0.0f;

/**
 * @brief:  从内存小端序读取 4 字节无符号整数
 * @param:  src  指向 4 字节小端数据的指针
 * @return: 对应的 uint32_t 数值
 * param {const uint8_t} *src
 */
static uint32_t ld_u32_le(const uint8_t *src) {
  uint32_t u32_val;
  memcpy(&u32_val, src, sizeof(u32_val));
  return u32_val;
}

/**
 * @brief:  从内存小端序读取 4 字节单精度浮点数
 * @param:  src  指向 4 字节小端数据的指针
 * @return: 对应的 float 数值
 * param {const uint8_t} *src
 */
static float ld_f32_le(const uint8_t *src) {
  float f32_val;
  memcpy(&f32_val, src, sizeof(f32_val));
  return f32_val;
}

static int32_t ld_i32_le(const uint8_t *src) {
  int32_t i32_val;

  memcpy(&i32_val, src, sizeof(i32_val));
  return i32_val;
}

static bool radar_coordinate_valid(float x_m, float y_m) {
  return isfinite(x_m) && isfinite(y_m) &&
         fabsf(x_m) <= RADAR_MAX_ABS_POSITION_M &&
         fabsf(y_m) <= RADAR_MAX_ABS_POSITION_M;
}

static void update_position_filter(float x_m, float y_m,
                                   bool measurement_valid) {
  uint32_t now = HAL_GetTick();
  float dt = RADAR_DEFAULT_SAMPLE_TIME_S;

  if (g_filter_tick_valid) {
    dt = (float)(now - g_filter_tick_ms) * 0.001f;
  }
  g_filtered_position =
      KalmanPosition_Update(x_m, y_m, dt, measurement_valid);
  g_filter_tick_ms = now;
  g_filter_tick_valid = true;
}

static void update_static_state(float x_m, float y_m, int32_t doppler_index) {
  const float distance_threshold_squared =
      RADAR_STATIC_DISTANCE_THRESHOLD_M * RADAR_STATIC_DISTANCE_THRESHOLD_M;
  uint32_t now = HAL_GetTick();
  float dx;
  float dy;
  bool doppler_still;
  bool position_still;

  if (!g_static_reference_valid) {
    g_static_reference_x_m = x_m;
    g_static_reference_y_m = y_m;
    g_static_start_tick = now;
    g_static_reference_valid = true;
    g_person_static = false;
    g_motion_valid = true;
  }

  dx = x_m - g_static_reference_x_m;
  dy = y_m - g_static_reference_y_m;
  doppler_still = (doppler_index >= -RADAR_STATIC_DOPPLER_THRESHOLD &&
                   doppler_index <= RADAR_STATIC_DOPPLER_THRESHOLD);
  position_still = (dx * dx + dy * dy) <= distance_threshold_squared;

  if (position_still && doppler_still) {
    if (now - g_static_start_tick >= RADAR_STATIC_HOLD_MS) {
      g_person_static = true;
      g_motion_delta_x_m = 0.0f;
      g_motion_delta_y_m = 0.0f;
    } else {
      g_person_static = false;
      g_motion_delta_x_m = dx;
      g_motion_delta_y_m = dy;
    }
  } else {
    g_static_reference_x_m = x_m;
    g_static_reference_y_m = y_m;
    g_static_start_tick = now;
    g_person_static = false;
    g_motion_delta_x_m = dx;
    g_motion_delta_y_m = dy;
  }
  g_motion_valid = true;
}

static void update_target_position(float x_m, float y_m) {
  if (!radar_coordinate_valid(x_m, y_m)) {
    g_target_position_valid = false;
    update_position_filter(0.0f, 0.0f, false);
    return;
  }

  g_target_position.x_m = x_m;
  g_target_position.y_m = y_m;
  g_target_position.update_tick_ms = HAL_GetTick();
  g_target_position_valid = true;
  update_position_filter(x_m, y_m, true);
  update_static_state(x_m, y_m, g_target_position.doppler_index);
}

static void parse_ld6002_target(const uint8_t *data, uint16_t len) {
  uint32_t target_count;
  uint32_t expected_len;

  if (len < RADAR_TARGET_HEADER_SIZE) {
    APP_LOG_ERROR("[TARGET] invalid len for 0x0A04\r\n");
    return;
  }

  target_count = ld_u32_le(data);
  g_target_position.target_count = target_count;
  if (target_count == 0U) {
    g_target_position_valid = false;
    update_position_filter(0.0f, 0.0f, false);
    g_motion_valid = false;
    g_person_static = false;
    g_static_reference_valid = false;
    return;
  }

  if (target_count >
      ((uint32_t)len - RADAR_TARGET_HEADER_SIZE) / RADAR_TARGET_RECORD_SIZE) {
    APP_LOG_ERROR("[TARGET] target count exceeds payload\r\n");
    return;
  }

  expected_len =
      RADAR_TARGET_HEADER_SIZE + target_count * RADAR_TARGET_RECORD_SIZE;
  if (expected_len != len) {
    APP_LOG_ERROR("[TARGET] payload length mismatch\r\n");
    return;
  }

  g_target_position.doppler_index = ld_i32_le(data + RADAR_TARGET_HEADER_SIZE +
                                              2U * RADAR_FLOAT_PAYLOAD_SIZE);
  g_target_position.cluster_id = ld_i32_le(data + RADAR_TARGET_HEADER_SIZE +
                                           3U * RADAR_FLOAT_PAYLOAD_SIZE);
  update_target_position(
      ld_f32_le(data + RADAR_TARGET_HEADER_SIZE),
      ld_f32_le(data + RADAR_TARGET_HEADER_SIZE + RADAR_FLOAT_PAYLOAD_SIZE));
}

static void parse_ld6002_position(const uint8_t *data, uint16_t len) {
  if (len != RADAR_POSITION_PAYLOAD_SIZE) {
    APP_LOG_ERROR("[POSITION] invalid len for 0x0A17\r\n");
    return;
  }

  if (g_target_position.target_count == 0U) {
    g_target_position.target_count = 1U;
  }
  update_target_position(ld_f32_le(data),
                         ld_f32_le(data + RADAR_FLOAT_PAYLOAD_SIZE));
}

/**
 * @brief:  通过 UART4 向上位机发送单个字节
 * @param:  byte_val  待发送的字节
 * @return: 无
 * param {uint8_t} byte_val
 */
void usart4_send_byte(uint8_t byte_val) {
  HAL_UART_Transmit(&huart4, &byte_val, 1U, RADAR_UART_TIMEOUT_MS);
}

/**
 * @brief:  通过 UART4 向上位机发送以 '\0' 结尾的字符串
 * @param:  str  待发送的字符串指针
 * @return: 无
 * param {const char} *str
 */
void usart4_send_str(const char *str) {
  while (*str)
    usart4_send_byte((uint8_t)(*str++));
}

/**
 * @brief:  将 printf 输出重定向到 UART4（上位机方向）
 * @param:  ch  printf 内部传入的单字符 ASCII 码
 * @return: 原样返回 ch，符合 __io_putchar 接口约定
 * @note:   需与 newlib 或 MicroLib 的 printf 底层挂钩才生效
 * param {int} ch
 */
int __io_putchar(int ch) {
  uint8_t byte_val = (uint8_t)ch;
  HAL_UART_Transmit(&huart4, &byte_val, 1U, RADAR_UART_TIMEOUT_MS);
  return ch;
}

/**
 * @brief:  解析 LD6002 雷达呼吸频率数据帧（类型 0x0A14）
 * @param:  data  帧负载数据指针，应为 4 字节小端 float
 * @param:  len   负载长度，必须为 4
 * @return: 无
 * @note:   长度校验失败时打印错误并提前返回，不更新任何全局状态
 * param {const uint8_t} *data
 * param {uint16_t} len
 */
static void parse_ld6002_breath(const uint8_t *data, uint16_t len) {
  float breath_rpm;
  if (len != RADAR_FLOAT_PAYLOAD_SIZE) {
    APP_LOG_ERROR("[BREATH] invalid len for 0x0A14\r\n");
    return;
  }

  breath_rpm = ld_f32_le(data);
  //  printf("[BREATH] rpm=%.1f\r\n", breath_rpm);
}

/**
 * @brief:  解析 LD6002 雷达心率数据帧（类型 0x0A15）
 * @param:  data  帧负载数据指针，应为 4 字节小端 float
 * @param:  len   负载长度，必须为 4
 * @return: 无
 * @note:   长度校验失败时打印错误并提前返回，不更新任何全局状态
 * param {const uint8_t} *data
 * param {uint16_t} len
 */
static void parse_ld6002_heart(const uint8_t *data, uint16_t len) {
  float heart_bpm;

  if (len != RADAR_FLOAT_PAYLOAD_SIZE) {
    APP_LOG_ERROR("[HEART] invalid len for 0x0A15\r\n");
    return;
  }

  heart_bpm = ld_f32_le(data);
  g_heart_rate_bpm = heart_bpm;
  g_heart_rate_tick = HAL_GetTick();
  g_heart_rate_valid = true;
  // printf("[HEART] bpm=%.1f\r\n", heart_bpm);
}

/**
 * @brief:  解析 LD6002 雷达目标距离数据帧（类型 0x0A16）
 * @param:  data  帧负载数据指针，前 4 字节为 uint32 标志位，后 4 字节为 float
 * 距离（米）
 * @param:  len   负载长度，必须为 8
 * @return: 无
 * @note:   长度校验失败时打印错误并提前返回，不更新任何全局状态
 * param {const uint8_t} *data
 * param {uint16_t} len
 */
static void parse_ld6002_range(const uint8_t *data, uint16_t len) {
  uint32_t flag;
  float range_m;

  if (len != RADAR_RANGE_PAYLOAD_SIZE) {
    APP_LOG_ERROR("[RANGE] invalid len for 0x0A16\r\n");
    return;
  }

  flag = ld_u32_le(data);
  range_m = ld_f32_le(data + RADAR_FLOAT_PAYLOAD_SIZE);

  // 更新存在状态
  if (flag != 0) {
    g_person_present = true;
    g_person_ever_detected = true;  // 记录"曾经见过人"
  } else {
    // 只有曾经见过人，flag 消失才算离开
    if (g_person_ever_detected) {
      g_person_present = false;
    }
  }

  g_last_range_tick = HAL_GetTick();

  // printf("[RANGE] flag=%lu range=%.2f\r\n", (unsigned long)flag, range_m);
  //  每分钟打印一次
  //  static uint32_t last_print_tick = 0;
  //  if (HAL_GetTick() - last_print_tick >= 5000) {
  //    last_print_tick = HAL_GetTick();
  //    printf("[RANGE] flag=%lu range=%.2f\r\n", (unsigned long)flag, range_m);
  //  }
}

/**
 * @brief:  USART1 中断服务程序，接收雷达数据并写入环形缓冲
 * @return: 无
 * @note:   RXNE 时将字节压入 usart1_rb，缓冲满则丢弃并复位 TinyFrame 解析器；
 *          ORE / FE / NE / PE 等硬件错误均清除标志位并复位解析器，
 *          防止错误数据污染后续帧
 */
void USART1_IRQHandler(void) {
  uint32_t isr = USART1->ISR;

  if (isr & USART_ISR_RXNE_RXFNE) {
    uint8_t ch = (uint8_t)(USART1->RDR & UART_DATA_MASK);
    if (!pc_rb_push(&usart1_rb, ch)) {
      TF_ResetParser(&ft_rx);
    }
  }

  if (isr & USART_ISR_ORE) {
    USART1->ICR = USART_ICR_ORECF;
    TF_ResetParser(&ft_rx);
  }

  if (isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    USART1->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    TF_ResetParser(&ft_rx);
  }
}

#define TF_MAX_PAYLOAD_LEN 256

/**
 * @brief:  从环形缓冲逐字节喂给 TinyFrame 解析器，完整帧到达后分发到各解析函数
 * @return: 无
 * @note:   负载超过 TF_MAX_PAYLOAD_LEN 时立即复位解析器并返回，防止内存越界；
 *          支持 0x0A14（呼吸）/ 0x0A15（心率）/ 0x0A16（距离）三种帧类型，
 *          其余类型静默丢弃
 */
void parse_rb_with_tinyframe(void) {
  uint8_t ch;
  int ret;

  while (pc_rb_pop(&usart1_rb, &ch)) {
    ret = TF_AcceptChar(&ft_rx, ch);
    if (ret == 0) {
      if (ft_rx.len > TF_MAX_PAYLOAD_LEN) {
        TF_ResetParser(&ft_rx);
        return;
      }

      switch ((uint16_t)ft_rx.type) {
      case RADAR_FRAME_TYPE_TARGET:
        parse_ld6002_target((const uint8_t *)ft_rx.data, (uint16_t)ft_rx.len);
        break;

      case RADAR_FRAME_TYPE_BREATH:
        parse_ld6002_breath((const uint8_t *)ft_rx.data, (uint16_t)ft_rx.len);
        break;

      case RADAR_FRAME_TYPE_HEART:
        parse_ld6002_heart((const uint8_t *)ft_rx.data, (uint16_t)ft_rx.len);
        break;

      case RADAR_FRAME_TYPE_RANGE:
        parse_ld6002_range((const uint8_t *)ft_rx.data, (uint16_t)ft_rx.len);
        break;

      case RADAR_FRAME_TYPE_POSITION:
        parse_ld6002_position((const uint8_t *)ft_rx.data, (uint16_t)ft_rx.len);
        break;

      default:
        break;
      }
    }
  }
}

bool radar_get_target_position(RadarTargetPosition *position) {
  uint32_t now;

  if (position == NULL) {
    return false;
  }

  now = HAL_GetTick();
  if (g_filter_tick_valid && now != g_filter_tick_ms) {
    float dt = (float)(now - g_filter_tick_ms) * 0.001f;
    g_filtered_position = KalmanPosition_Update(0.0f, 0.0f, dt, false);
    g_filter_tick_ms = now;
  }

  *position = g_target_position;
  position->x_m = g_filtered_position.x;
  position->y_m = g_filtered_position.y;
  position->update_tick_ms = g_filter_tick_ms;
  if (!g_filtered_position.valid) {
    return false;
  }

  return true;
}

bool radar_get_raw_target_position(RadarTargetPosition *position) {
  if (position == NULL) {
    return false;
  }

  *position = g_target_position;
  if (!g_target_position_valid) return false;
  return (HAL_GetTick() - g_target_position.update_tick_ms) <=
         RADAR_POSITION_TIMEOUT_MS;
}

bool radar_get_heart_rate(float *heart_rate_bpm) {
  if (heart_rate_bpm == NULL || !g_heart_rate_valid) {
    return false;
  }

  *heart_rate_bpm = g_heart_rate_bpm;
  return (HAL_GetTick() - g_heart_rate_tick) <= RADAR_HEART_RATE_TIMEOUT_MS;
}

bool radar_get_motion_state(RadarMotionState *state) {
  bool target_valid;
  bool person_present;

  if (state == NULL) {
    return false;
  }

  target_valid =
      g_target_position_valid &&
      (HAL_GetTick() - g_target_position.update_tick_ms) <=
          RADAR_POSITION_TIMEOUT_MS;
  person_present = radar_is_person_present();

  state->person_present = person_present;
  state->target_valid = target_valid;
  state->is_static = person_present && target_valid && g_person_static;
  state->motion_valid =
      person_present && target_valid && g_motion_valid && !state->is_static;
  state->delta_x_m = g_motion_delta_x_m;
  state->delta_y_m = g_motion_delta_y_m;
  state->doppler_index = g_target_position.doppler_index;

  if (!person_present || !target_valid) {
    g_motion_valid = false;
    g_person_static = false;
    g_static_reference_valid = false;
    return false;
  }

  return true;
}

/**
 * @brief:  计算环形缓冲索引的下一个位置（循环取模）
 * @param:  index  当前索引
 * @return: 下一个索引，范围 0 ~ PC_RB_SIZE-1
 * @note:   PC_RB_SIZE 必须为 2 的幂，按位与替代取模以提升效率
 * param {uint16_t} index
 */
static uint16_t pc_rb_next(uint16_t index) {
  return (uint16_t)((index + 1) & (PC_RB_SIZE - 1));
}

/**
 * @brief:  初始化环形缓冲区，将读写指针和丢弃计数归零
 * @param:  rb  指向待初始化的 PcRingBuffer 结构体
 * @return: 无
 * param {PcRingBuffer} *rb
 */
void pc_rb_init(PcRingBuffer *rb) {
  rb->head = 0;
  rb->tail = 0;
  rb->drop_cnt = 0;
}

/**
 * @brief:  判断环形缓冲区是否为空
 * @param:  rb  环形缓冲区指针
 * @return: 空返回 1，非空返回 0
 * param {PcRingBuffer} *rb
 */
int pc_rb_is_empty(PcRingBuffer *rb) {
  return (rb->head == rb->tail);
}

/**
 * @brief:  判断环形缓冲区是否已满
 * @param:  rb  环形缓冲区指针
 * @return: 满返回 1，未满返回 0
 * @note:   牺牲一个槽位区分满/空状态，实际可用容量为 PC_RB_SIZE - 1
 * param {PcRingBuffer} *rb
 */
int pc_rb_is_full(PcRingBuffer *rb) {
  return (pc_rb_next(rb->head) == rb->tail);
}

/**
 * @brief:  返回环形缓冲区中当前存储的字节数
 * @param:  rb  环形缓冲区指针
 * @return: 已存储的字节数，范围 0 ~ PC_RB_SIZE-1
 * param {PcRingBuffer} *rb
 */
uint16_t pc_rb_count(PcRingBuffer *rb) {
  return (uint16_t)((rb->head - rb->tail) & (PC_RB_SIZE - 1));
}

/**
 * @brief:  向环形缓冲区写入一个字节
 * @param:  rb        环形缓冲区指针
 * @param:  byte_val  待写入的字节
 * @return: 成功返回 1；缓冲区满时丢弃数据并返回 0，同时递增 drop_cnt
 * param {PcRingBuffer} *rb
 * param {uint8_t} byte_val
 */
int pc_rb_push(PcRingBuffer *rb, uint8_t byte_val) {
  uint16_t next = pc_rb_next(rb->head);

  if (next == rb->tail) {
    rb->drop_cnt++;
    return 0;
  }

  rb->buf[rb->head] = byte_val;
  rb->head = next;
  return 1;
}

/**
 * @brief:  从环形缓冲区读取并移除一个字节
 * @param:  rb        环形缓冲区指针
 * @param:  byte_val  输出参数，存放读取到的字节
 * @return: 成功返回 1；缓冲区为空时返回 0，*byte_val 不被修改
 * param {PcRingBuffer} *rb
 * param {uint8_t} *byte_val
 */
int pc_rb_pop(PcRingBuffer *rb, uint8_t *byte_val) {
  if (rb->head == rb->tail) {
    return 0;
  }

  *byte_val = rb->buf[rb->tail];
  rb->tail = pc_rb_next(rb->tail);
  return 1;
}

/**
 * @brief:  查询当前是否检测到人体
 *          超时未更新则返回 false，防止雷达断流时画面卡在 OUTPUT
 * @return: 检测到人体返回 true，否则返回 false
 */
bool radar_is_person_present(void) {
  if (g_person_present) {
    // 有人：重置无人计时
    g_absence_start_tick = 0;

    // 超时保护：长时间没收到新帧，认为无人
    if ((HAL_GetTick() - g_last_range_tick) > PRESENCE_TIMEOUT_MS) {
      g_person_present = false;
      g_absence_start_tick = HAL_GetTick();  // 开始无人计时
      return false;
    }
    return true;

  } else {
    // 无人：开始计时
    if (g_absence_start_tick == 0) {
      g_absence_start_tick = HAL_GetTick();
    }

    // 不足3分钟：仍然返回 true（缓冲期）
    uint32_t absent_ms = HAL_GetTick() - g_absence_start_tick;
    if (absent_ms < ABSENCE_CONFIRM_MS) {
      return true;
    }

    return false;
  }
}
