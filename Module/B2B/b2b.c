#include "b2b.h"

#include <string.h>

#include "bsp_critical.h"
#include "bsp_timer.h"

enum {
    BASE_C2G = 0,
    BASE_G2C,
    BASE_C2A,
    BASE_A2C,
    BASE_COUNT
};

static const uint16_t s_base_id[BASE_COUNT] = {
    B2B_ID_C2G_BASE, B2B_ID_G2C_BASE, B2B_ID_C2A_BASE, B2B_ID_A2C_BASE
};

/* 每个角色接收时绑定的发送方与 slot 数量 */
static const struct {
    B2BRole_t sender;
    uint8_t slots;
} s_rx_in[B2B_ROLE_COUNT][2] = {
    [B2B_ROLE_CHASSIS] = {
        {B2B_ROLE_GIMBAL, 3U},  /* state, gimbal_actual, timestamp */
        {B2B_ROLE_ARM, 4U},     /* state, arm_actual×2, timestamp */
    },
    [B2B_ROLE_GIMBAL] = {
        {B2B_ROLE_CHASSIS, 5U}, /* referee, imu, gimbal_target, state, timestamp */
        {B2B_ROLE_COUNT, 0U},
    },
    [B2B_ROLE_ARM] = {
        {B2B_ROLE_CHASSIS, 5U}, /* state(含取矿 flags), arm_targets×2, imu, timestamp */
        {B2B_ROLE_COUNT, 0U},
    },
};

/*--------------------------------------编解码--------------------------------------*/
static void PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void PutI16(uint8_t *p, int16_t v)
{
    PutU16(p, (uint16_t)v);
}

static void PutU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)(v >> 24);
}

static void PutF32(uint8_t *p, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    PutU32(p, bits);
}

static uint16_t GetU16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static int16_t GetI16(const uint8_t *p)
{
    return (int16_t)GetU16(p);
}

static uint32_t GetU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float GetF32(const uint8_t *p)
{
    uint32_t bits = GetU32(p);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static int16_t DegToCdeg(float deg)
{
    float scaled = deg * B2B_ANGLE_SCALE;
    if (scaled > 32767.0f) scaled = 32767.0f;
    if (scaled < -32768.0f) scaled = -32768.0f;
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static float CdegToDeg(int16_t cdeg)
{
    return (float)cdeg / B2B_ANGLE_SCALE;
}

static void PackReferee(const B2BReferee_t *m, uint8_t d[B2B_FRAME_SIZE])
{
    PutU16(d + 0, m->heat_limit);
    PutU16(d + 2, m->heat);
    PutU16(d + 4, m->bullet_speed_cm_s);
    PutU16(d + 6, m->seq);
}

static void UnpackReferee(const uint8_t d[B2B_FRAME_SIZE], B2BReferee_t *m)
{
    m->heat_limit = GetU16(d + 0);
    m->heat = GetU16(d + 2);
    m->bullet_speed_cm_s = GetU16(d + 4);
    m->seq = GetU16(d + 6);
}

static void PackImu(const B2BImu_t *m, uint8_t d[B2B_FRAME_SIZE])
{
    PutI16(d + 0, m->roll_cdeg);
    PutI16(d + 2, m->pitch_cdeg);
    PutI16(d + 4, m->yaw_cdeg);
    PutU16(d + 6, m->seq);
}

static void UnpackImu(const uint8_t d[B2B_FRAME_SIZE], B2BImu_t *m)
{
    m->roll_cdeg = GetI16(d + 0);
    m->pitch_cdeg = GetI16(d + 2);
    m->yaw_cdeg = GetI16(d + 4);
    m->seq = GetU16(d + 6);
}

static void PackAngle(const B2BAngle_t *m, uint8_t d[B2B_FRAME_SIZE])
{
    PutF32(d + 0, m->yaw_deg);
    PutF32(d + 4, m->pitch_deg);
}

static void UnpackAngle(const uint8_t d[B2B_FRAME_SIZE], B2BAngle_t *m)
{
    m->yaw_deg = GetF32(d + 0);
    m->pitch_deg = GetF32(d + 4);
}

static void PackState(const B2BState_t *m, uint32_t stamp_ms, uint8_t d[B2B_FRAME_SIZE])
{
    d[0] = m->state;
    d[1] = m->substate;
    d[2] = m->flags;
    d[3] = m->extra;
    PutU32(d + 4, stamp_ms);
}

static void UnpackState(const uint8_t d[B2B_FRAME_SIZE], B2BState_t *m)
{
    m->state = d[0];
    m->substate = d[1];
    m->flags = d[2];
    m->extra = d[3];
    /* d[4..7] 为本帧发送时刻，链路时间戳以时间戳报文为准 */
}

static void PackArmChunk(const B2BArmAngles_t *m, uint8_t chunk, uint8_t d[B2B_FRAME_SIZE])
{
    memset(d, 0, B2B_FRAME_SIZE);
    if (chunk == 0U)
    {
        for (uint8_t i = 0U; i < 4U; ++i) PutI16(d + i * 2U, m->joint_cdeg[i]);
    }
    else
    {
        for (uint8_t i = 0U; i < 3U; ++i) PutI16(d + i * 2U, m->joint_cdeg[4U + i]);
    }
}

static void UnpackArmChunk(const uint8_t d[B2B_FRAME_SIZE], uint8_t chunk, B2BArmAngles_t *m)
{
    if (chunk == 0U)
    {
        for (uint8_t i = 0U; i < 4U; ++i) m->joint_cdeg[i] = GetI16(d + i * 2U);
    }
    else
    {
        for (uint8_t i = 0U; i < 3U; ++i) m->joint_cdeg[4U + i] = GetI16(d + i * 2U);
    }
}

static void PackTimestamp(uint32_t stamp_ms, uint16_t seq, uint8_t d[B2B_FRAME_SIZE])
{
    PutU32(d + 0, stamp_ms);
    PutU16(d + 4, seq);
    PutU16(d + 6, 0U);
}

static void UnpackTimestamp(const uint8_t d[B2B_FRAME_SIZE], uint32_t *stamp_ms)
{
    *stamp_ms = GetU32(d + 0);
}

int16_t B2B_DegToCdeg(float deg)
{
    return DegToCdeg(deg);
}

float B2B_CdegToDeg(int16_t cdeg)
{
    return CdegToDeg(cdeg);
}

/*--------------------------------------ID 与接收--------------------------------------*/
static bool DecodeRxId(B2BRole_t role, uint16_t id, B2BRole_t *sender, uint8_t *slot)
{
    switch (role)
    {
    case B2B_ROLE_CHASSIS:
        if (id >= B2B_ID_G2C_BASE && id < B2B_ID_G2C_BASE + 3U)
        {
            *sender = B2B_ROLE_GIMBAL;
            *slot = (uint8_t)(id - B2B_ID_G2C_BASE);
            return true;
        }
        if (id >= B2B_ID_A2C_BASE && id < B2B_ID_A2C_BASE + 4U)
        {
            *sender = B2B_ROLE_ARM;
            *slot = (uint8_t)(id - B2B_ID_A2C_BASE);
            return true;
        }
        return false;
    case B2B_ROLE_GIMBAL:
        if (id >= B2B_ID_C2G_BASE && id < B2B_ID_C2G_BASE + 5U)
        {
            *sender = B2B_ROLE_CHASSIS;
            *slot = (uint8_t)(id - B2B_ID_C2G_BASE);
            return true;
        }
        return false;
    case B2B_ROLE_ARM:
        if (id >= B2B_ID_C2A_BASE && id < B2B_ID_C2A_BASE + 5U)
        {
            *sender = B2B_ROLE_CHASSIS;
            *slot = (uint8_t)(id - B2B_ID_C2A_BASE);
            return true;
        }
        return false;
    default:
        return false;
    }
}

static void OnCanRx(void *context, uint16_t id, const uint8_t *data, uint8_t length)
{
    B2B_t *b2b = context;
    B2BRole_t sender;
    uint8_t slot;

    if (!b2b || !data || length != B2B_FRAME_SIZE) return;
    if (!DecodeRxId(b2b->config.role, id, &sender, &slot)) return;

    const UBaseType_t saved = BSP_CRITICAL_ENTER_FROM_ISR();
    B2BRxRaw_t *raw = &b2b->rx_raw[sender][slot];
    memcpy(raw->data, data, B2B_FRAME_SIZE);
    raw->length = length;
    raw->tick_ms = BSP_Timer_GetTickMs();
    ++raw->seq;
    BSP_CRITICAL_EXIT_FROM_ISR(saved);
}

/*--------------------------------------配置--------------------------------------*/
B2BParam_t B2B_ParamDefault(void)
{
    const B2BParam_t param = {
        .referee_ms = 50U,
        .imu_ms = 2U,
        .gimbal_target_ms = 50U,
        .gimbal_actual_ms = 50U,
        .state_ms = 50U,
        .arm_targets_ms = 50U,
        .arm_actual_ms = 50U,
        .timestamp_ms = 50U,
        .peer_timeout_ms = 100U,
    };
    return param;
}

bool B2B_Init(B2B_t *b2b, const B2BConfig_t *config)
{
    if (!b2b || !config || !config->can || config->role >= B2B_ROLE_COUNT) return false;

    memset(b2b, 0, sizeof(*b2b));
    b2b->config = *config;

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const B2BRole_t sender = s_rx_in[config->role][i].sender;
        const uint8_t slots = s_rx_in[config->role][i].slots;
        if (sender >= B2B_ROLE_COUNT) continue;
        uint16_t base;
        if (config->role == B2B_ROLE_CHASSIS)
            base = sender == B2B_ROLE_GIMBAL ? B2B_ID_G2C_BASE : B2B_ID_A2C_BASE;
        else if (config->role == B2B_ROLE_GIMBAL)
            base = B2B_ID_C2G_BASE;
        else
            base = B2B_ID_C2A_BASE;

        for (uint8_t slot = 0U; slot < slots; ++slot)
        {
            if (CAN_BindRx(config->can, (uint16_t)(base + slot), OnCanRx, b2b) != pdPASS)
            {
                return false;
            }
        }
    }
    b2b->bound = true;
    return true;
}

void B2B_Input(B2B_t *b2b, const B2BData_t *data)
{
    if (!b2b || !data) return;
    b2b->tx = *data;
}

/*--------------------------------------接收解析--------------------------------------*/
static void ParseRxFrame(B2B_t *b2b, B2BRole_t sender, uint8_t slot, const uint8_t d[B2B_FRAME_SIZE])
{
    B2BData_t *rx = &b2b->rx[sender];
    const B2BRole_t role = b2b->config.role;

    if (sender == B2B_ROLE_CHASSIS)
    {
        if (role == B2B_ROLE_GIMBAL)
        {
            switch (slot)
            {
            case 0: UnpackReferee(d, &rx->referee); break;
            case 1: UnpackImu(d, &rx->imu); break;
            case 2: UnpackAngle(d, &rx->gimbal_target); break;
            case 3: UnpackState(d, &rx->state); break;
            case 4: UnpackTimestamp(d, &rx->timestamp_ms); break;
            default: break;
            }
        }
        else if (role == B2B_ROLE_ARM)
        {
            switch (slot)
            {
            case 0: UnpackState(d, &rx->state); break;
            case 1: UnpackArmChunk(d, 0U, &rx->arm_targets); break;
            case 2: UnpackArmChunk(d, 1U, &rx->arm_targets); break;
            case 3: UnpackImu(d, &rx->imu); break;
            case 4: UnpackTimestamp(d, &rx->timestamp_ms); break;
            default: break;
            }
        }
    }
    else if (sender == B2B_ROLE_GIMBAL && role == B2B_ROLE_CHASSIS)
    {
        switch (slot)
        {
        case 0: UnpackState(d, &rx->state); break;
        case 1: UnpackAngle(d, &rx->gimbal_actual); break;
        case 2: UnpackTimestamp(d, &rx->timestamp_ms); break;
        default: break;
        }
    }
    else if (sender == B2B_ROLE_ARM && role == B2B_ROLE_CHASSIS)
    {
        switch (slot)
        {
        case 0: UnpackState(d, &rx->state); break;
        case 1: UnpackArmChunk(d, 0U, &rx->arm_actual); break;
        case 2: UnpackArmChunk(d, 1U, &rx->arm_actual); break;
        case 3: UnpackTimestamp(d, &rx->timestamp_ms); break;
        default: break;
        }
    }
}

static uint8_t HeartbeatSlot(B2BRole_t receiver)
{
    return receiver == B2B_ROLE_GIMBAL ? 3U : 0U;
}

void B2B_Update(B2B_t *b2b, uint32_t now_ms)
{
    if (!b2b || !b2b->bound) return;
    uint8_t updated[B2B_ROLE_COUNT] = {0};
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const B2BRole_t sender = s_rx_in[b2b->config.role][i].sender;
        const uint8_t slots = s_rx_in[b2b->config.role][i].slots;
        if (sender >= B2B_ROLE_COUNT) continue;

        bool heartbeat = false;
        for (uint8_t slot = 0U; slot < slots; ++slot)
        {
            B2BRxRaw_t snap;
            bool fresh = false;
            BSP_CRITICAL_ENTER();
            const B2BRxRaw_t *raw = &b2b->rx_raw[sender][slot];
            if (raw->seq != b2b->rx_parsed[sender][slot] && raw->length == B2B_FRAME_SIZE)
            {
                b2b->rx_parsed[sender][slot] = raw->seq;
                snap = *raw;
                fresh = true;
            }
            BSP_CRITICAL_EXIT();

            if (fresh)
            {
                ParseRxFrame(b2b, sender, slot, snap.data);
                updated[sender] |= (uint8_t)(1U << slot);
                b2b->rx_slot_last_ms[sender][slot] = snap.tick_ms;
                ++b2b->rx_slot_count[sender][slot];
                if (slot == HeartbeatSlot(b2b->config.role))
                {
                    heartbeat = true;
                    b2b->rx_last_ms[sender] = snap.tick_ms;
                    ++b2b->rx_frame_count[sender];
                }
            }
        }

        const uint32_t last = b2b->rx_last_ms[sender];
        /* 中断可能在采样 now_ms 后跨毫秒到达；离线后只能由新心跳恢复。 */
        const uint32_t age = now_ms - last;
        b2b->online[sender] = b2b->config.param.peer_timeout_ms > 0U &&
            (heartbeat || b2b->online[sender]) &&
            (age <= b2b->config.param.peer_timeout_ms || (heartbeat && age > UINT32_MAX / 2U));
    }
    if (b2b->config.role == B2B_ROLE_CHASSIS) {
        const bool arm = b2b->online[B2B_ROLE_ARM];
        const bool gimbal = b2b->online[B2B_ROLE_GIMBAL];
        const B2BRole_t peer = arm == gimbal ? B2B_ROLE_CHASSIS :
                               arm ? B2B_ROLE_ARM : B2B_ROLE_GIMBAL;
        if (peer != b2b->active_peer) {
            /* 切换时让状态和目标在同一轮发送，避免沿用探测帧的分频相位。 */
            memset(b2b->tx_started, 0, sizeof b2b->tx_started);
            b2b->peer_slots = 0U;
            b2b->active_peer = peer;
        }
        b2b->peer_slots |= updated[peer];
    }
}

/*--------------------------------------发送--------------------------------------*/
static void Enqueue(B2B_t *b2b, uint8_t base_idx, uint8_t slot,
                    const uint8_t data[B2B_FRAME_SIZE])
{
    ++b2b->tx_count[base_idx][slot];
    if (CANTransmit_EnqueueFD(b2b->config.can->can,
                              (uint16_t)(s_base_id[base_idx] + slot), data,
                              B2B_FRAME_SIZE, 1U) != pdPASS)
    {
        ++b2b->tx_drop[base_idx][slot];
    }
}

static void SendSlot(B2B_t *b2b, uint8_t base_idx, uint8_t slot, uint16_t period_ms,
                     uint32_t now_ms, const uint8_t data[B2B_FRAME_SIZE])
{
    if (period_ms == 0U) return;
    if (b2b->tx_started[base_idx][slot] &&
        (uint32_t)(now_ms - b2b->last_send_ms[base_idx][slot]) < period_ms)
    {
        return;
    }
    b2b->tx_started[base_idx][slot] = 1U;
    b2b->last_send_ms[base_idx][slot] = now_ms;
    Enqueue(b2b, base_idx, slot, data);
}

void B2B_SendImu(B2B_t *b2b, const B2BImu_t *imu)
{
    if (!b2b || !b2b->bound || !imu || b2b->config.role != B2B_ROLE_CHASSIS ||
        !b2b->config.param.imu_ms) return;
    const B2BRole_t peer = b2b->active_peer;
    if (peer != B2B_ROLE_GIMBAL && peer != B2B_ROLE_ARM) return;
    uint8_t d[B2B_FRAME_SIZE];
    PackImu(imu, d);
    if (peer == B2B_ROLE_GIMBAL) Enqueue(b2b, BASE_C2G, 1U, d);
    else Enqueue(b2b, BASE_C2A, 3U, d);
}

static void SendTimestamp(B2B_t *b2b, uint8_t base_idx, uint8_t slot,
                          const B2BParam_t *param, uint32_t now_ms, const B2BData_t *tx)
{
    if (param->timestamp_ms == 0U) return;
    if (b2b->tx_started[base_idx][slot] &&
        (uint32_t)(now_ms - b2b->last_send_ms[base_idx][slot]) < param->timestamp_ms)
    {
        return;
    }
    uint8_t d[B2B_FRAME_SIZE];
    PackTimestamp(tx->timestamp_ms, (uint16_t)b2b->timestamp_seq, d);
    ++b2b->timestamp_seq;
    SendSlot(b2b, base_idx, slot, param->timestamp_ms, now_ms, d);
}

void B2B_Transmit(B2B_t *b2b, uint32_t now_ms)
{
    if (!b2b || !b2b->bound) return;
    const B2BData_t *tx = &b2b->tx;
    const B2BParam_t *param = &b2b->config.param;
    uint8_t d[B2B_FRAME_SIZE];

    switch (b2b->config.role)
    {
    case B2B_ROLE_CHASSIS:
        if (b2b->active_peer == B2B_ROLE_CHASSIS) {
            const B2BState_t protect = {.state = B2B_STATE_PROTECT};
            PackState(&protect, now_ms, d);
            SendSlot(b2b, BASE_C2G, 3U, param->state_ms, now_ms, d);
            SendSlot(b2b, BASE_C2A, 0U, param->state_ms, now_ms, d);
            break;
        }
        if (b2b->active_peer == B2B_ROLE_GIMBAL) {
            PackReferee(&tx->referee, d);
            SendSlot(b2b, BASE_C2G, 0U, param->referee_ms, now_ms, d);
            PackAngle(&tx->gimbal_target, d);
            SendSlot(b2b, BASE_C2G, 2U, param->gimbal_target_ms, now_ms, d);
            PackState(&tx->gimbal_state, tx->timestamp_ms, d);
            SendSlot(b2b, BASE_C2G, 3U, param->state_ms, now_ms, d);
            SendTimestamp(b2b, BASE_C2G, 4U, param, now_ms, tx);
            break;
        }

        /* 取矿标志/矿位已并入 state.flags，见 B2B_ARM_MINE_* */
        PackState(&tx->arm_state, tx->timestamp_ms, d);
        SendSlot(b2b, BASE_C2A, 0U, param->state_ms, now_ms, d);
        PackArmChunk(&tx->arm_targets, 0U, d);
        SendSlot(b2b, BASE_C2A, 1U, param->arm_targets_ms, now_ms, d);
        PackArmChunk(&tx->arm_targets, 1U, d);
        SendSlot(b2b, BASE_C2A, 2U, param->arm_targets_ms, now_ms, d);
        SendTimestamp(b2b, BASE_C2A, 4U, param, now_ms, tx);
        break;
    case B2B_ROLE_GIMBAL:
        PackState(&tx->state, tx->timestamp_ms, d);
        SendSlot(b2b, BASE_G2C, 0U, param->state_ms, now_ms, d);
        PackAngle(&tx->gimbal_actual, d);
        SendSlot(b2b, BASE_G2C, 1U, param->gimbal_actual_ms, now_ms, d);
        SendTimestamp(b2b, BASE_G2C, 2U, param, now_ms, tx);
        break;
    case B2B_ROLE_ARM:
        PackState(&tx->state, tx->timestamp_ms, d);
        SendSlot(b2b, BASE_A2C, 0U, param->state_ms, now_ms, d);
        PackArmChunk(&tx->arm_actual, 0U, d);
        SendSlot(b2b, BASE_A2C, 1U, param->arm_actual_ms, now_ms, d);
        PackArmChunk(&tx->arm_actual, 1U, d);
        SendSlot(b2b, BASE_A2C, 2U, param->arm_actual_ms, now_ms, d);
        SendTimestamp(b2b, BASE_A2C, 3U, param, now_ms, tx);
        break;
    default:
        break;
    }
}

const B2BData_t *B2B_Rx(const B2B_t *b2b, B2BRole_t sender)
{
    if (!b2b || sender >= B2B_ROLE_COUNT) return NULL;
    return &b2b->rx[sender];
}

bool B2B_Online(const B2B_t *b2b, B2BRole_t sender)
{
    if (!b2b || sender >= B2B_ROLE_COUNT) return false;
    return b2b->online[sender];
}
