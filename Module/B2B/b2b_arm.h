#ifndef B2B_ARM_H
#define B2B_ARM_H

#include "arm.h"
#include "b2b.h"

/* StateTask 提取 0x310~312 的一致快照，ArmTask 不直接访问接收缓存。 */
typedef struct {
    B2BState_t state;
    B2BArmAngles_t targets;
    uint32_t count[3];
    uint32_t last_ms[3];
} B2BArmInput_t;

/* 每条链路单独保存，只有控制任务修改。 */
typedef struct {
    uint32_t pair_window_ms, target_timeout_ms;
    uint32_t consumed[3];
    uint32_t target_ms;
    uint8_t substate, pose;
    bool followflag, stairflag1, stairflag2, stairflag3;
    bool valid;
} B2BArmAdapter_t;

void B2B_ArmRead(const B2B_t *link, B2BArmInput_t *input);
void B2B_ArmApply(B2BArmAdapter_t *adapter, Arm_t *arm, const B2BArmInput_t *input, uint32_t now_ms);
void B2B_ArmPublish(const B2BArmAdapter_t *adapter, const Arm_t *arm, B2B_t *link, uint32_t now_ms);

#endif
