#ifndef SENSOR_MLIDAR_DATA_H_
#define SENSOR_MLIDAR_DATA_H_

#include <stdbool.h>
#include <stdint.h>

#include "TinyFrame.h"

#include "stm32h7xx_hal.h"
#include "usart.h"


#define PC_RB_SIZE 2048


typedef struct {
  volatile uint16_t head;
  volatile uint16_t tail;
  uint8_t buf[PC_RB_SIZE];
  volatile uint32_t drop_cnt;
} PcRingBuffer;

typedef struct {
  uint32_t target_count;
  float x_m;
  float y_m;
  int32_t doppler_index;
  int32_t cluster_id;
  uint32_t update_tick_ms;
} RadarTargetPosition;

typedef struct {
  bool person_present;
  bool target_valid;
  bool is_static;
  bool motion_valid;
  float delta_x_m;
  float delta_y_m;
  int32_t doppler_index;
} RadarMotionState;

/**
 * @brief:  初始化环形缓冲区，将读写指针和丢弃计数归零
 * @param:  rb  指向待初始化的 PcRingBuffer 结构体
 * @return: 无
 * param {PcRingBuffer} *rb
 */
void pc_rb_init(PcRingBuffer *rb);

/**
 * @brief:  向环形缓冲区写入一个字节
 * @param:  rb        环形缓冲区指针
 * @param:  byte_val  待写入的字节
 * @return: 成功返回 1；缓冲区满时丢弃数据并返回 0，同时递增 drop_cnt
 * param {PcRingBuffer} *rb
 * param {uint8_t} byte_val
 */
int pc_rb_push(PcRingBuffer *rb, uint8_t byte_val);

/**
 * @brief:  从环形缓冲区读取并移除一个字节
 * @param:  rb        环形缓冲区指针
 * @param:  byte_val  输出参数，存放读取到的字节
 * @return: 成功返回 1；缓冲区为空时返回 0，*byte_val 不被修改
 * param {PcRingBuffer} *rb
 * param {uint8_t} *byte_val
 */
int pc_rb_pop(PcRingBuffer *rb, uint8_t *byte_val);

/**
 * @brief:  返回环形缓冲区中当前存储的字节数
 * @param:  rb  环形缓冲区指针
 * @return: 已存储的字节数，范围 0 ~ PC_RB_SIZE-1
 * param {PcRingBuffer} *rb
 */
uint16_t pc_rb_count(PcRingBuffer *rb);

/**
 * @brief:  判断环形缓冲区是否为空
 * @param:  rb  环形缓冲区指针
 * @return: 空返回 1，非空返回 0
 * param {PcRingBuffer} *rb
 */
int pc_rb_is_empty(PcRingBuffer *rb);

/**
 * @brief:  判断环形缓冲区是否已满
 * @param:  rb  环形缓冲区指针
 * @return: 满返回 1，未满返回 0
 * @note:   牺牲一个槽位区分满/空状态，实际可用容量为 PC_RB_SIZE - 1
 * param {PcRingBuffer} *rb
 */
int pc_rb_is_full(PcRingBuffer *rb);

/**
 * @brief:  Parse and dispatch radar frames from the UART ring buffer
 * @return: None
 * @note:   Handles target, vital-sign, range, and position frames
 */
void parse_rb_with_tinyframe(void);

/**
 * @brief:  Read the latest radar target position
 * @param:  position  Output buffer for the latest target position
 * @return: true when a non-expired target position is available
 * param {RadarTargetPosition} *position
 */
bool radar_get_target_position(RadarTargetPosition *position);

/** Read the latest unfiltered radar position for diagnostics/comparison. */
bool radar_get_raw_target_position(RadarTargetPosition *position);

/** Read the latest non-expired heart-rate measurement in BPM. */
bool radar_get_heart_rate(float *heart_rate_bpm);

/** Read the latest person motion/static state derived from radar target data. */
bool radar_get_motion_state(RadarMotionState *state);

/**
 * @brief:  通过 UART4 向上位机发送单个字节
 * @param:  byte_val  待发送的字节
 * @return: 无
 * param {uint8_t} byte_val
 */
void usart4_send_byte(uint8_t byte_val);

/**
 * @brief:  通过 UART4 向上位机发送以 '\0' 结尾的字符串
 * @param:  str  待发送的字符串指针
 * @return: 无
 * param {const char} *str
 */
void usart4_send_str(const char *str);



/**
 * @brief:  查询当前是否检测到人体
 * @return: true=有人在，false=无人
 * @note:   由 0x0A16 距离帧的 flag 字段更新；
 *          超过 PRESENCE_TIMEOUT_MS 未收到有效帧自动判定为无人
 */
bool radar_is_person_present(void);
#endif  /* SENSOR_MLIDAR_DATA_H_ */
