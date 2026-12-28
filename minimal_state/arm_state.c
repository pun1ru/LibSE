#include "arm_state.h"
#include "bsp_timer.h"
#include "task.h"

/* 遥控状态机：
 * 双上拨（左右拨杆都在上挡）-> 保护，全部关节发零指令；
 * 左中 + 右下 -> TEST，CH1 增量调整选中关节，CH4 循环切换 J0~J5；
 * 左中 + 右中 -> ARM_IK，CH1~CH3 调位置，CH4 切换后 CH0/CH2/CH3 调姿态；
 * 左中 + 右上 -> ARM_SPD_TEST，速度测试：CH1 正负超过阈值时被测关节正反转匀速（速度环），CH4 循环切换被测关节，其余关节角度环保持；
 * 左上 + 右下 -> HOST，由上位机设定关节目标；
 * 左下 + 右下 -> TRAJ，关节轨迹调试：拨动 CH4 过阈值触发，从当前角规划到固定测试角；
 * 左下 + 右中 -> TRAJ_CART，笛卡尔轨迹调试：拨动 CH4 过阈值触发，末端从进入时的位姿规划到固定测试角的正解位姿；
 * 左下 + 右上 -> ARM_FORCE_TEST，力矩测试：关节开环，CH1 / CH2 / CH3 分别输出 TCP 系 X / Y / Z 轴力矩（默认 0.5 N*m），CH4 边沿触发夹爪抓取 / 松开；
 * 右拨杆中挡 -> 使能，关节角度环工作，目标默认对齐当前关节角，PID 参数全 0 时不出力；
 * 其余拨杆组合、遥控掉线或没有有效帧 -> 保护。
 *
 * auto 调试锁存：双上拨保护下，CH4 正向超过阈值一次（需先回中才能触发）-> 进入 auto 调试，双上拨仍然是保护；
 * 锁存期间拨杆含义改为：左下 + 右上 -> AUTO1，左下 + 右中 -> AUTO2，左下 + 右下 -> AUTO3，其余组合 -> ENABLE。
 * 退出：双上拨保护下 CH4 反向超过阈值一次，或遥控掉线 / 没有有效帧。 */
static void ReadRemote(ArmStateMachine_t *sm, ArmCmdMail_t *mail)
{
    DT7RecData raw;
    DT7CmdData command;
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * (TickType_t)portTICK_PERIOD_MS);
    uint8_t rc_online = RC_Remote_IsOnline(sm->config.remote, now_ms, RC_DBUS_ONLINE_TIMEOUT_MS);

    /* 没有有效帧、掉线：保护，并清掉 auto 调试锁存 */
    if (rc_online == 0U || RC_Remote_Read(sm->config.remote, &raw, &command) == 0U)
    {
        sm->auto_debug = 0U;
        sm->ch4_armed = 0U;
        mail->state = ARM_PROTECTED;
        return;
    }

    mail->online = true;
    /* 双上拨：保护。CH4 边沿在这里切换 auto 调试锁存 */
    if (command.switch_left == DT7_RC_SW_UP && command.switch_right == DT7_RC_SW_UP)
    {
        if (command.ch4 > ARM_TEST_CH4_SWITCH_THRESHOLD)
        {
            if (sm->ch4_armed != 0U)
            {
                sm->auto_debug = 1U;
                sm->ch4_armed = 0U;
            }
        }
        else if (command.ch4 < -ARM_TEST_CH4_SWITCH_THRESHOLD)
        {
            if (sm->ch4_armed != 0U)
            {
                sm->auto_debug = 0U;
                sm->ch4_armed = 0U;
            }
        }
        else if (command.ch4 < ARM_TEST_CH4_RELEASE_THRESHOLD && command.ch4 > -ARM_TEST_CH4_RELEASE_THRESHOLD)
        {
            sm->ch4_armed = 1U;
        }
        mail->state = ARM_PROTECTED;
        return;
    }
    sm->ch4_armed = 0U;     /* 离开双上拨后，回到保护要先让 CH4 回中 */

    mail->rc = command;

    if (sm->auto_debug != 0U)
    {
        if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_UP)
        {
            mail->state = ARM_AUTO1;
        }
        else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_MID)
        {
            mail->state = ARM_AUTO2;
        }
        else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_DOWN)
        {
            mail->state = ARM_AUTO3;
        }
        else
        {
            mail->state = ARM_PRE_ENABLE;
        }
        return;
    }

    if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_DOWN)
    {
        mail->state = ARM_POS_TEST;
    }
    else if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_MID)
    {
        mail->state = ARM_IK;
    }
    else if (command.switch_left == DT7_RC_SW_UP && command.switch_right == DT7_RC_SW_DOWN)
    {
        mail->state = ARM_HOST;
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_DOWN)
    {
        mail->state = ARM_TRAJ;
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_MID)
    {
        mail->state = ARM_TRAJ_CART;
    }
    else if (command.switch_left == DT7_RC_SW_MID && command.switch_right == DT7_RC_SW_UP)
    {
        mail->state = ARM_SPD_TEST;
    }
    else if (command.switch_left == DT7_RC_SW_DOWN && command.switch_right == DT7_RC_SW_UP)
    {
        mail->state = ARM_FORCE_TEST;
    }
    else
    {
        mail->state = command.switch_right == DT7_RC_SW_MID ? ARM_PRE_ENABLE : ARM_PROTECTED;
    }
}

void ArmState_Init(ArmStateMachine_t *sm, const ArmStateConfig_t *config)
{
    *sm = (ArmStateMachine_t){
        .config = *config,
        .adapter = {.pair_window_ms = config->pair_window_ms,
                    .target_timeout_ms = config->target_timeout_ms},
    };
}

void ArmState_Run(ArmStateMachine_t *sm)
{
    ArmCmdMail_t mail = {.publish_ms = BSP_Timer_GetTickMs(), .state = ARM_PROTECTED};
    if (sm->config.link) {
        B2B_Update(sm->config.link, mail.publish_ms);
        B2B_ArmRead(sm->config.link, &mail.board);
    } else {
        ReadRemote(sm, &mail);
    }
    (void)xQueueOverwrite(sm->config.queue, &mail);
}

void ArmState_Apply(ArmStateMachine_t *sm, Arm_t *arm)
{
    ArmCmdMail_t mail;
    const bool received = xQueuePeek(sm->config.queue, &mail, 0U) == pdPASS;
    const uint32_t now = BSP_Timer_GetTickMs();
    /* Only a fresh explicit local protection request can rearm after an angle fault. */
    arm->protection_requested = !sm->config.link && received && mail.online &&
        now - mail.publish_ms <= sm->config.cmd_timeout_ms && mail.state == ARM_PROTECTED;
    if (!received || now - mail.publish_ms > sm->config.cmd_timeout_ms) {
        sm->adapter.valid = false;
        sm->adapter.pose = 0U;
        sm->adapter.followflag = sm->adapter.stairflag1 = false;
        sm->adapter.stairflag2 = sm->adapter.stairflag3 = false;
        Arm_SetRcOnline(arm, false);
        Arm_SetRcInput(arm, 0, 0, 0, 0, 0);
        (void)Arm_SetState(arm, ARM_PROTECTED);
    } else if (sm->config.link) {
        B2B_ArmApply(&sm->adapter, arm, &mail.board, now);
    } else {
        Arm_SetRcOnline(arm, mail.online);
        Arm_SetRcInput(arm, mail.rc.ch0, mail.rc.ch1, mail.rc.ch2, mail.rc.ch3, mail.rc.ch4);
        if (!Arm_SetState(arm, mail.state)) (void)Arm_SetState(arm, ARM_PROTECTED);
    }
}
