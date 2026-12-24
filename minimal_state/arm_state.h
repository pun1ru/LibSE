#ifndef ARM_STATE_H
#define ARM_STATE_H

#include "b2b_arm.h"
#include "remote_control.h"
#include "queue.h"

typedef struct {
    uint32_t publish_ms;
    ArmState_t state;
    bool online;
    union {
        DT7CmdData rc;
        B2BArmInput_t board;
    };
} ArmCmdMail_t;

typedef struct {
    const RC_Remote_t *remote;
    B2B_t *link;   /* NULL 为单板，双板掉线禁止回退到遥控。 */
    QueueHandle_t queue;
    uint32_t cmd_timeout_ms, pair_window_ms, target_timeout_ms;
} ArmStateConfig_t;

typedef struct {
    ArmStateConfig_t config;
    uint8_t auto_debug, ch4_armed; /* StateTask 独占 */
    B2BArmAdapter_t adapter;       /* ArmTask 独占 */
} ArmStateMachine_t;

void ArmState_Init(ArmStateMachine_t *sm, const ArmStateConfig_t *config);
void ArmState_Run(ArmStateMachine_t *sm);
void ArmState_Apply(ArmStateMachine_t *sm, Arm_t *arm);

#endif
