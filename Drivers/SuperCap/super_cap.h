#ifndef LIBSE_SUPER_CAP_H
#define LIBSE_SUPER_CAP_H
#include <stdbool.h>
#include <stdint.h>
#include "CAN_driver.h"

typedef struct {
    float voltage_v;
    uint32_t sample_ms;
    bool valid;
} SuperCapFeedback_t;

/* 超级电容板反馈，掉线时保留最后一帧供调试。 */
typedef struct {
    SuperCapFeedback_t feedback;
    uint32_t frame_counter;
    float power_limit_w;      // 控制板输入侧限功率设定
    float output_power_w;     // 板端输出功率
    float input_power_abs_w;  // 板端输入功率绝对值，不是电容补偿功率
    bool online;
    struct {
        uint8_t data[8];
        uint32_t sample_ms;
        uint32_t pending_count;
    } rx;
} SuperCap_t;

/* 初始化时绑定标准帧；控制任务中更新反馈，超时不刷新接收时间。 */
bool SuperCap_BindCan(SuperCap_t *cap, CanInstance_t *can, uint16_t rx_id);
void SuperCap_Update(SuperCap_t *cap, uint32_t timeout_ms, float max_valid_v);
#endif
