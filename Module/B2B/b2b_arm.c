#include "b2b_arm.h"
#include <math.h>
#include <string.h>

void B2B_ArmRead(const B2B_t *link, B2BArmInput_t *input)
{
    const B2BData_t *rx = B2B_Rx(link, B2B_ROLE_CHASSIS);
    input->state = rx->state;
    if (!B2B_Online(link, B2B_ROLE_CHASSIS)) input->state.state = B2B_STATE_PROTECT;
    input->targets = rx->arm_targets;
    memcpy(input->count, link->rx_slot_count[B2B_ROLE_CHASSIS], sizeof input->count);
    memcpy(input->last_ms, link->rx_slot_last_ms[B2B_ROLE_CHASSIS], sizeof input->last_ms);
}

static bool MotorsReady(const Arm_t *arm, uint32_t now_ms)
{
    for (uint8_t i = 0; i < Arm_JointCount(arm); ++i) {
        const Motor_t *motor = arm->config.motor.joint[i];
        if (!motor->feedback_angle_valid || motor->feedback.status >= MOTOR_FAULT ||
            now_ms - motor->last_feedback_ms > MOTOR_FEEDBACK_TIMEOUT_MS ||
            !isfinite(arm->observer.joint_deg[i])) return false;
    }
    return true;
}

/* 协议没有组序号，只接纳时间窗口内三帧均更新的组。 */
static bool CompleteGroup(const B2BArmAdapter_t *adapter, const B2BArmInput_t *input, uint32_t now_ms)
{
    for (unsigned i = 0; i < 3; ++i) {
        if (input->count[i] == adapter->consumed[i] ||
            now_ms - input->last_ms[i] > adapter->pair_window_ms)
            return false;
    }
    return true;
}

static void Protect(B2BArmAdapter_t *adapter, Arm_t *arm, const B2BArmInput_t *input)
{
    adapter->valid = false;
    memcpy(adapter->consumed, input->count, sizeof adapter->consumed);
    (void)Arm_SetState(arm, ARM_PROTECTED);
}

void B2B_ArmApply(B2BArmAdapter_t *adapter, Arm_t *arm, const B2BArmInput_t *input, uint32_t now_ms)
{
    const uint8_t sub = input->state.substate;
    Arm_SetRcOnline(arm, false);
    Arm_SetRcInput(arm, 0, 0, 0, 0, 0);
    if (input->state.state != B2B_STATE_ENABLE ||
        !MotorsReady(arm, now_ms)) {
        Protect(adapter, arm, input);
        return;
    }

    ArmState_t next;
    switch (sub) {
    case B2B_ARM_SUB_SERVANT:
    case B2B_ARM_SUB_PLANNING: next = ARM_SERVANT; break; /* 规划由主板完成 */
    case B2B_ARM_SUB_AUTO1: next = ARM_AUTO1; break;
    case B2B_ARM_SUB_AUTO2: next = ARM_AUTO2; break;
    case B2B_ARM_SUB_AUTO3: next = ARM_AUTO3; break;
    default: /* FEEDBACK / FREE 无对应从机驱动状态，保持失能并继续回报。 */
        Protect(adapter, arm, input);
        return;
    }

    if (CompleteGroup(adapter, input, now_ms)) {
        if (next == ARM_SERVANT) {
            float target[ARM_MAX_JOINTS];
            for (uint8_t i = 0; i < Arm_JointCount(arm); ++i) {
                target[i] = B2B_CdegToDeg(input->targets.joint_cdeg[i]);
                const ArmJointLimit_t *limit = &arm->config.param.limit[i];
                const float offset = arm->observer.joint_deg[i] - arm->observer.joint_abs_deg[i];
                if (!isfinite(offset) || target[i] < offset + limit->min_deg ||
                    target[i] > offset + limit->max_deg) {
                    Protect(adapter, arm, input);
                    return;
                }
            }
            memcpy(arm->servant_target_deg, target, Arm_JointCount(arm) * sizeof(float));
        }
        memcpy(adapter->consumed, input->count, sizeof adapter->consumed);
        adapter->target_ms = input->last_ms[1];
        adapter->substate = sub;
        adapter->valid = true;
    }
    if (!adapter->valid || adapter->substate != sub ||
        now_ms - adapter->target_ms > adapter->target_timeout_ms || !Arm_SetState(arm, next)) {
        /* 跨模式时先停，不消费正在到达的新组。 */
        adapter->valid = false;
        (void)Arm_SetState(arm, ARM_PROTECTED);
    }
}

void B2B_ArmPublish(const B2BArmAdapter_t *adapter, const Arm_t *arm, B2B_t *link, uint32_t now_ms)
{
    B2BData_t tx = {.timestamp_ms = now_ms};
    tx.state.state = arm->state == ARM_PROTECTED ? B2B_STATE_PROTECT : B2B_STATE_ENABLE;
    switch (arm->state) {
    case ARM_SERVANT: tx.state.substate = adapter->substate; break;
    case ARM_AUTO1: tx.state.substate = B2B_ARM_SUB_AUTO1; break;
    case ARM_AUTO2: tx.state.substate = B2B_ARM_SUB_AUTO2; break;
    case ARM_AUTO3: tx.state.substate = B2B_ARM_SUB_AUTO3; break;
    case ARM_FEEDBACK: tx.state.substate = B2B_ARM_SUB_FEEDBACK; break;
    default: tx.state.substate = B2B_ARM_SUB_FREE; break;
    }
    if (arm->gripper.state == ARM_GRIPPER_HELD) tx.state.flags = B2B_ARM_FLAG_GRIPPER;
    /* 六轴仅写 J0..J5，J6 和保留字节保持零。 */
    for (uint8_t i = 0; i < Arm_JointCount(arm); ++i) {
        const float deg = arm->observer.joint_deg[i];
        if (isfinite(deg)) tx.arm_actual.joint_cdeg[i] = B2B_DegToCdeg(deg);
    }
    B2B_Input(link, &tx);
    B2B_Transmit(link, now_ms);
}
