#include "host.h"

#include <string.h>

#include "bsp_critical.h"
#include "bsp_timer.h"
#include "arm_kinematics.h"
#include "ik_srs7.h"

#define HOST_CRC8_POLY              0x07U
#define HOST_CRC8_INIT              0x00U
#define HOST_CRC16_POLY             0x1021U
#define HOST_CRC16_INIT             0xFFFFU
#define HOST_CRC_MSB8               0x80U
#define HOST_CRC_MSB16              0x8000U
#define HOST_BITS_PER_BYTE          8U
#define HOST_BYTE_MASK              0xFFU
#define HOST_HALF_WORD_MASK         0xFFFFU
#define HOST_HALF_WORD_SHIFT        8U
#define HOST_WORD_SHIFT             16U
#define HOST_HEADER_CRC_SPAN        8U

#define HOST_RAD_TO_DEG             57.29577951f
#define HOST_TEMP_MAX               127.0f
#define HOST_TEMP_MIN               (-128.0f)
#define HOST_MILLISECONDS_PER_SECOND 1000U
#define HOST_TASK_PERIOD_MS         2U
#define HOST_STATION_DEVICE_ROLE    0U
#define HOST_TARGET_PARAM(host, member) \
    ((host)->target_type == HOST_TARGET_ARM ? (host)->target.arm->config.param.member : \
                                             (host)->target.station->config.param.member)

#define HOST_OFFSET_SOF0            0U
#define HOST_OFFSET_SOF1            1U
#define HOST_OFFSET_VERSION         2U
#define HOST_OFFSET_TYPE            3U
#define HOST_OFFSET_SEQUENCE        4U
#define HOST_OFFSET_LENGTH          6U
#define HOST_OFFSET_FLAGS           7U
#define HOST_OFFSET_HEADER_CRC      8U

#define HOST_HEAD_OFFSET_TIME       0U
#define HOST_HEAD_OFFSET_ARM_STATE  4U
#define HOST_HEAD_OFFSET_COUNT      5U
#define HOST_HEAD_OFFSET_REC_SIZE   6U
#define HOST_HEAD_OFFSET_RESERVED   7U
#define HOST_HEAD_OFFSET_FLAGS      8U
#define HOST_HEAD_OFFSET_CMD_AGE    10U

#define HOST_REC_OFFSET_ANGLE       0U
#define HOST_REC_OFFSET_VELOCITY    4U
#define HOST_REC_OFFSET_TORQUE      8U
#define HOST_REC_OFFSET_TARGET      12U
#define HOST_REC_OFFSET_TORQUE_CMD  16U
#define HOST_REC_OFFSET_ENCODER     20U
#define HOST_REC_OFFSET_STATUS      22U
#define HOST_REC_OFFSET_ERROR_ID    23U
#define HOST_REC_OFFSET_TEMP        24U
#define HOST_REC_OFFSET_FLAGS       25U
#define HOST_REC_OFFSET_FEEDBACK    26U

#define HOST_POSTURE_OFFSET_BRANCH      0U
#define HOST_POSTURE_OFFSET_FLAGS       1U
#define HOST_POSTURE_OFFSET_PLAN_TIME   2U
#define HOST_POSTURE_OFFSET_PSI         4U
#define HOST_POSTURE_OFFSET_X           8U
#define HOST_POSTURE_OFFSET_Y           12U
#define HOST_POSTURE_OFFSET_Z           16U
#define HOST_POSTURE_OFFSET_ROLL        20U
#define HOST_POSTURE_OFFSET_PITCH       24U
#define HOST_POSTURE_OFFSET_YAW         28U
#define HOST_POSTURE_OFFSET_PLAN_SEQ    32U
#define HOST_POSTURE_OFFSET_PLAN_STEPS  36U
#define HOST_POSTURE_OFFSET_PLAN_INDEX  38U
#define HOST_POSTURE_OFFSET_PLAN_FAIL   40U
#define HOST_POSTURE_OFFSET_PLAN_LIMIT  41U
#define HOST_POSTURE_OFFSET_TARGET_VALID 44U
#define HOST_POSTURE_OFFSET_TARGET_X    48U
#define HOST_POSTURE_OFFSET_TARGET_Y    52U
#define HOST_POSTURE_OFFSET_TARGET_Z    56U
#define HOST_POSTURE_OFFSET_TARGET_ROLL 60U
#define HOST_POSTURE_OFFSET_TARGET_PITCH 64U
#define HOST_POSTURE_OFFSET_TARGET_YAW  68U

#define HOST_POSTURE_FLAG_VALID          0x01U
#define HOST_POSTURE_FLAG_IK_ACTIVE      0x08U
#define HOST_POSTURE_FLAG_NUMERIC_IK     0x80U

_Static_assert(HOST_JOINT_STATE_MAX_SIZE <= HOST_FRAME_MAX_PAYLOAD, "JOINT_STATE 最大负载超过一帧");

#define HOST_ACK_RESULT_BUSY               7U
#define HOST_ACK_RESULT_OK                 0U
#define HOST_ACK_RESULT_BAD_PARAM          3U
#define HOST_ACK_RESULT_BAD_LENGTH         4U
#define HOST_ACK_RESULT_UNSUPPORTED        5U
#define HOST_PARAM_TYPE_U8                 0U
#define HOST_PARAM_TYPE_I8                 1U
#define HOST_PARAM_TYPE_U16                2U
#define HOST_PARAM_TYPE_F32                6U
#define HOST_FRAME_FLAG_ACK_REQ            0x01U

uint8_t Host_Crc8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = HOST_CRC8_INIT;

    for (uint16_t i = 0U; i < length; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < HOST_BITS_PER_BYTE; ++bit)
        {
            crc = (crc & HOST_CRC_MSB8) != 0U ? (uint8_t)((uint32_t)(crc << 1) ^ HOST_CRC8_POLY) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t Host_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = HOST_CRC16_INIT;

    for (uint16_t i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << HOST_HALF_WORD_SHIFT);
        for (uint8_t bit = 0U; bit < HOST_BITS_PER_BYTE; ++bit)
        {
            crc = (crc & HOST_CRC_MSB16) != 0U ? (uint16_t)((uint32_t)(crc << 1) ^ HOST_CRC16_POLY) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void Host_PutU16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & HOST_BYTE_MASK);
    out[1] = (uint8_t)(value >> HOST_HALF_WORD_SHIFT);
}

static void Host_PutU32(uint8_t *out, uint32_t value)
{
    Host_PutU16(out, (uint16_t)(value & HOST_HALF_WORD_MASK));
    Host_PutU16(out + sizeof(uint16_t), (uint16_t)(value >> HOST_WORD_SHIFT));
}

static uint16_t Host_GetU16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << HOST_HALF_WORD_SHIFT));
}

static void Host_PutFloat(uint8_t *out, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    Host_PutU32(out, bits);
}

#ifndef HOST_STATION_ONLY
static float Host_GetFloat(const uint8_t *in)
{
    uint32_t bits = (uint32_t)in[0] |
                    ((uint32_t)in[1] << 8U) |
                    ((uint32_t)in[2] << 16U) |
                    ((uint32_t)in[3] << 24U);
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

#endif

static int8_t Host_ClampTemperature(float temperature)
{
    if (temperature > HOST_TEMP_MAX)
    {
        return (int8_t)HOST_TEMP_MAX;
    }
    if (temperature < HOST_TEMP_MIN)
    {
        return (int8_t)HOST_TEMP_MIN;
    }
    return (int8_t)temperature;
}

static uint32_t Host_NowMs(void)
{
    return (uint32_t)(BSP_Timer_GetTimeline_us() / HOST_MILLISECONDS_PER_SECOND);
}

static uint32_t Host_ElapsedMs(uint32_t now_ms, uint32_t since_ms)
{
    return (uint32_t)(now_ms - since_ms);
}

static uint16_t Host_PackPayloadFrame(Host_t *host, uint8_t type, const uint8_t *payload,
                                      uint16_t length)
{
    uint8_t *frame = host->frame;
    uint16_t crc16;

    if (length > HOST_FRAME_MAX_PAYLOAD)
    {
        return 0U;
    }
    frame[HOST_OFFSET_SOF0] = HOST_FRAME_SOF0;
    frame[HOST_OFFSET_SOF1] = HOST_FRAME_SOF1;
    frame[HOST_OFFSET_VERSION] = HOST_FRAME_VERSION;
    frame[HOST_OFFSET_TYPE] = type;
    Host_PutU16(frame + HOST_OFFSET_SEQUENCE, host->sequence);
    frame[HOST_OFFSET_LENGTH] = (uint8_t)length;
    frame[HOST_OFFSET_FLAGS] = 0U;
    frame[HOST_OFFSET_HEADER_CRC] = Host_Crc8(frame, HOST_HEADER_CRC_SPAN);
    memcpy(frame + HOST_FRAME_HEADER_SIZE, payload, length);
    crc16 = Host_Crc16(frame, (uint16_t)(HOST_FRAME_HEADER_SIZE + length));
    Host_PutU16(frame + HOST_FRAME_HEADER_SIZE + length, crc16);
    return (uint16_t)(HOST_FRAME_OVERHEAD + length);
}

static uint8_t Host_JointCount(const Host_t *host)
{
    return host->target_type == HOST_TARGET_ARM ?
           host->target.arm->config.param.joint_count : STATION_JOINT_COUNT;
}

static void Host_PackArmJointRecord(const Arm_t *arm, uint8_t joint, uint8_t *out)
{
    const Feedback_t *feedback = &arm->config.motor.joint[joint]->feedback;
    const float direction = arm->config.param.direction[joint] < 0 ? -1.0f : 1.0f;
    const uint8_t bit = (uint8_t)(1U << joint);
    uint8_t flags = feedback->status != MOTOR_NO_FEEDBACK ? HOST_JOINT_FLAG_ONLINE : 0U;

    if ((arm->state == ARM_HOST || arm->state == ARM_IK) &&
        (arm->host.host_target_valid_mask & bit) != 0U)
    {
        flags |= HOST_JOINT_FLAG_HOST_TARGET_VALID;
    }
    if ((arm->state == ARM_HOST || arm->state == ARM_IK) &&
        (arm->host.host_closed_loop_mask & bit) != 0U)
    {
        flags |= HOST_JOINT_FLAG_HOST_CLOSED_LOOP;
    }

    Host_PutFloat(out + HOST_REC_OFFSET_ANGLE, arm->observer.joint_deg[joint]);
    Host_PutFloat(out + HOST_REC_OFFSET_VELOCITY, arm->observer.joint_omega_dps[joint]);
    Host_PutFloat(out + HOST_REC_OFFSET_TORQUE, feedback->torque_nm * direction);
    Host_PutFloat(out + HOST_REC_OFFSET_TARGET, arm->joint_ctrl[joint].target_cmd_deg);
    Host_PutFloat(out + HOST_REC_OFFSET_TORQUE_CMD, arm->joint_ctrl[joint].output);
    Host_PutU16(out + HOST_REC_OFFSET_ENCODER, feedback->encoder);
    out[HOST_REC_OFFSET_STATUS] = (uint8_t)feedback->status;
    out[HOST_REC_OFFSET_ERROR_ID] = feedback->error_id;
    out[HOST_REC_OFFSET_TEMP] = (uint8_t)Host_ClampTemperature(feedback->temp);
    out[HOST_REC_OFFSET_FLAGS] = flags;
    Host_PutU16(out + HOST_REC_OFFSET_FEEDBACK, (uint16_t)(feedback->timestamp & HOST_HALF_WORD_MASK));
}

static void Host_PackStationJointRecord(const Station_t *station, uint8_t joint, uint8_t *out)
{
    const Feedback_t *feedback = &station->config.motor.joint[joint]->base.feedback;
    const float direction = station->config.param.direction[joint] < 0 ? -1.0f : 1.0f;
    const uint8_t flags = (station->observer.feedback_valid_mask & (1U << joint)) ? HOST_JOINT_FLAG_ONLINE : 0U;

    /* Station has no host-target mode yet: HOST_TARGET_VALID / HOST_CLOSED_LOOP stay 0. */
    Host_PutFloat(out + HOST_REC_OFFSET_ANGLE, station->observer.joint_deg[joint]);
    Host_PutFloat(out + HOST_REC_OFFSET_VELOCITY, station->observer.joint_omega_dps[joint]);
    Host_PutFloat(out + HOST_REC_OFFSET_TORQUE, feedback->torque_nm * direction);
    Host_PutFloat(out + HOST_REC_OFFSET_TARGET, station->joint_ctrl[joint].target_deg);
    Host_PutFloat(out + HOST_REC_OFFSET_TORQUE_CMD, station->joint_ctrl[joint].output_torque_nm);
    Host_PutU16(out + HOST_REC_OFFSET_ENCODER, feedback->encoder);
    out[HOST_REC_OFFSET_STATUS] = (uint8_t)feedback->status;
    out[HOST_REC_OFFSET_ERROR_ID] = feedback->error_id;
    out[HOST_REC_OFFSET_TEMP] = (uint8_t)Host_ClampTemperature(feedback->temp);
    out[HOST_REC_OFFSET_FLAGS] = flags;
    Host_PutU16(out + HOST_REC_OFFSET_FEEDBACK, (uint16_t)(feedback->timestamp & HOST_HALF_WORD_MASK));
}

static void Host_PackJointState(Host_t *host, uint8_t *payload)
{
    const uint32_t now_ms = Host_NowMs();
    const uint8_t joint_count = Host_JointCount(host);
    uint16_t flags = 0U;
    uint16_t age = HOST_CMD_AGE_NONE;

    if (host->target_type == HOST_TARGET_ARM)
    {
        const Arm_t *arm = host->target.arm;
        if (arm->host.rc_online != 0U) flags |= HOST_FLAG_RC_ONLINE;
        if (arm->host.ctrl_align_pending != 0U || arm->host.host_align_pending != 0U) flags |= HOST_FLAG_CTRL_ALIGNING;
        if ((arm->state == ARM_HOST || arm->state == ARM_IK) && arm->host.host_closed_loop_mask != 0U)
            flags |= HOST_FLAG_HOST_CLOSED_LOOP;
    }
    BSP_CRITICAL_ENTER();
    if (host->control.remote) flags |= HOST_FLAG_RC_ONLINE;
    if (host->control.owner) flags |= HOST_FLAG_STATION_OWNER;
    if (host->control.alive) flags |= HOST_FLAG_HOST_LINK_OK;
    BSP_CRITICAL_EXIT();
    if (host->target_type == HOST_TARGET_ARM && host->ever_rx != 0U &&
        Host_ElapsedMs(now_ms, host->last_rx_ms) <= HOST_LINK_TIMEOUT_MS)
        flags |= HOST_FLAG_HOST_LINK_OK;
    if (host->ever_cmd != 0U)
    {
        uint32_t age32 = Host_ElapsedMs(now_ms, host->last_cmd_ms);
        age = age32 > HOST_CMD_AGE_NONE ? HOST_CMD_AGE_NONE : (uint16_t)age32;
    }

    Host_PutU32(payload + HOST_HEAD_OFFSET_TIME, (uint32_t)BSP_Timer_GetTimeline_us());
    payload[HOST_HEAD_OFFSET_ARM_STATE] = host->target_type == HOST_TARGET_ARM ?
        (uint8_t)host->target.arm->state : (uint8_t)host->target.station->state;
    payload[HOST_HEAD_OFFSET_COUNT] = joint_count;
    payload[HOST_HEAD_OFFSET_REC_SIZE] = HOST_JOINT_RECORD_SIZE;
    payload[HOST_HEAD_OFFSET_RESERVED] = 0U;
    Host_PutU16(payload + HOST_HEAD_OFFSET_FLAGS, flags);
    Host_PutU16(payload + HOST_HEAD_OFFSET_CMD_AGE, age);

    for (uint8_t i = 0U; i < joint_count; ++i)
    {
        uint8_t *record = payload + HOST_JOINT_STATE_HEAD_SIZE + i * HOST_JOINT_RECORD_SIZE;
        if (host->target_type == HOST_TARGET_ARM) Host_PackArmJointRecord(host->target.arm, i, record);
        else Host_PackStationJointRecord(host->target.station, i, record);
    }
}

#ifndef HOST_STATION_ONLY
static void Host_PackArmTargetPosture(const Arm_t *arm, uint8_t *payload)
{
    IkSrs7Branch_t branch;
    IkSrs7Param_t srs;
    float psi_deg = 0.0f;
    float target_pos[3] = {0.0f, 0.0f, 0.0f};
    float target_euler[3] = {0.0f, 0.0f, 0.0f};
    uint8_t flags = 0U;
    bool branch_valid = arm->ik_topology == IK_TOPO_SRS7 &&
        IkSrs7_ComputeBranch(arm->config.param.dh, arm->observer.joint_deg, &branch);
    bool psi_valid = branch_valid && IkSrs7_MakeSrsParam(arm->config.param.dh, &srs) &&
        IkSrs7_ComputeArmAngle(arm->config.param.dh, &srs, arm->observer.joint_deg, &psi_deg);
    bool target_valid = Arm_GetIkTargetTcpPose(arm, target_pos, target_euler);

    memset(payload, 0, HOST_ARM_POSTURE_SIZE);
    payload[HOST_POSTURE_OFFSET_BRANCH] = branch_valid ? IkSrs7_BranchIndex(&branch) : 0xFFU;
    if (psi_valid) flags |= HOST_POSTURE_FLAG_VALID;
    if (arm->ik.active != 0U)
    {
        flags |= HOST_POSTURE_FLAG_IK_ACTIVE;
        if (arm->ik_type == ARM_IK_TYPE_NUMERIC) flags |= HOST_POSTURE_FLAG_NUMERIC_IK;
    }
    payload[HOST_POSTURE_OFFSET_FLAGS] = flags;
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_PSI, psi_deg);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_X, arm->observer.tcp_position_m[0]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_Y, arm->observer.tcp_position_m[1]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_Z, arm->observer.tcp_position_m[2]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_ROLL, arm->observer.tcp_euler_deg[0]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_PITCH, arm->observer.tcp_euler_deg[1]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_YAW, arm->observer.tcp_euler_deg[2]);
    payload[HOST_POSTURE_OFFSET_TARGET_VALID] = target_valid ? 1U : 0U;
    if (target_valid)
    {
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_X, target_pos[0]);
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_Y, target_pos[1]);
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_Z, target_pos[2]);
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_ROLL, target_euler[0]);
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_PITCH, target_euler[1]);
        Host_PutFloat(payload + HOST_POSTURE_OFFSET_TARGET_YAW, target_euler[2]);
    }
}
#endif
static void Host_PackStationPosture(const Station_t *station, uint8_t *payload)
{
    const StationObserver_t *observer = &station->observer;
    memset(payload, 0, HOST_ARM_POSTURE_SIZE);
    payload[HOST_POSTURE_OFFSET_BRANCH] = 0xFFU;
    payload[HOST_POSTURE_OFFSET_FLAGS] = observer->tcp_pose_valid != 0U ? HOST_POSTURE_FLAG_VALID : 0U;
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_X, observer->tcp_position_m[0]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_Y, observer->tcp_position_m[1]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_Z, observer->tcp_position_m[2]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_ROLL, observer->tcp_euler_deg[0]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_PITCH, observer->tcp_euler_deg[1]);
    Host_PutFloat(payload + HOST_POSTURE_OFFSET_YAW, observer->tcp_euler_deg[2]);
}

static void Host_PackTargetPosture(Host_t *host, uint8_t *payload)
{
#ifndef HOST_STATION_ONLY
    if (host->target_type == HOST_TARGET_ARM)
        Host_PackArmTargetPosture(host->target.arm, payload);
    else
#endif
        Host_PackStationPosture(host->target.station, payload);
}

static void Host_DropRxPrefix(Host_t *host, uint16_t count)
{
    if (count >= host->rx_length)
    {
        host->rx_length = 0U;
        return;
    }
    memmove(host->rx_buffer, host->rx_buffer + count, (size_t)(host->rx_length - count));
    host->rx_length = (uint16_t)(host->rx_length - count);
}

static bool Host_StationFrame(Host_t *host, const uint8_t *frame, uint8_t length)
{
    HostStationLink_t *link = &host->control;
    const uint8_t *data = frame + HOST_FRAME_HEADER_SIZE;
    const TickType_t now = xTaskGetTickCountFromISR();
    if (frame[HOST_OFFSET_TYPE] == HOST_MSG_HEARTBEAT && length == 8U)
    {
        const uint32_t frames = (uint32_t)Host_GetU16(data + 4U) |
                                ((uint32_t)Host_GetU16(data + 6U) << 16U);
        if (!link->seen || frames != link->peer_frames)
        {
            if (!link->alive || now - link->heartbeat_tick >= pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS))
            {
                link->epoch++;
                link->eligible = 0U;
            }
            link->seen = 1U;
            link->peer_frames = frames;
            link->heartbeat_tick = now;
            link->alive = 1U;
        }
        return true;
    }
    if (frame[HOST_OFFSET_TYPE] != HOST_MSG_STATION_MODE)
        return false;
    if (length != 1U || data[0] > STATION_PD)
        return false;
    if (data[0] != STATION_PROTECTED && (link->pending || link->reply))
        return false;
    link->seq = Host_GetU16(frame + HOST_OFFSET_SEQUENCE);
    link->requested = data[0];
    link->eligible = link->alive && !link->remote && now - link->heartbeat_tick < pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS);
    link->command_tick = now;
    link->pending = 1U;
    link->reply = 0U;
    return true;
}

static void Host_EnqueueRequest(Host_t *host, const uint8_t *frame, uint16_t total)
{
    const uint8_t length = frame[HOST_OFFSET_LENGTH];
    HostRequest_t *request;
    UBaseType_t saved;
    uint16_t next;

    (void)total;

    saved = BSP_CRITICAL_ENTER_FROM_ISR();
    if (host->target_type == HOST_TARGET_STATION && Host_StationFrame(host, frame, length))
    {
        BSP_CRITICAL_EXIT_FROM_ISR(saved);
        return;
    }
    next = (uint16_t)((host->rx_head + 1U) % HOST_RX_QUEUE_SIZE);
    if (next == host->rx_tail)
    {
        host->rx_drop_count++;
        BSP_CRITICAL_EXIT_FROM_ISR(saved);
        return;
    }

    request = &host->requests[host->rx_head];
    request->seq = Host_GetU16(frame + HOST_OFFSET_SEQUENCE);
    request->type = frame[HOST_OFFSET_TYPE];
    request->flags = frame[HOST_OFFSET_FLAGS];
    request->length = length <= HOST_MAX_REQUEST_PAYLOAD ? length : 0U;
    request->overflow = length <= HOST_MAX_REQUEST_PAYLOAD ? 0U : 1U;
    if (request->length != 0U)
    {
        memcpy(request->payload, frame + HOST_FRAME_HEADER_SIZE, request->length);
    }
    host->rx_head = next;
    BSP_CRITICAL_EXIT_FROM_ISR(saved);
}

static void Host_ParseRxBuffer(Host_t *host)
{
    for (;;)
    {
        uint16_t start = 0U;
        uint8_t length;
        uint16_t total;
        uint16_t received_crc;

        while (start + 1U < host->rx_length &&
               !(host->rx_buffer[start] == HOST_FRAME_SOF0 && host->rx_buffer[start + 1U] == HOST_FRAME_SOF1))
        {
            ++start;
        }
        if (start != 0U)
        {
            Host_DropRxPrefix(host, start);
        }
        if (host->rx_length < 2U)
        {
            return;
        }
        if (host->rx_buffer[0] != HOST_FRAME_SOF0 || host->rx_buffer[1] != HOST_FRAME_SOF1)
        {
            if (host->rx_buffer[host->rx_length - 1U] == HOST_FRAME_SOF0)
            {
                Host_DropRxPrefix(host, (uint16_t)(host->rx_length - 1U));
            }
            else
            {
                host->rx_length = 0U;
            }
            return;
        }
        if (host->rx_length < HOST_FRAME_HEADER_SIZE)
        {
            return;
        }
        if (Host_Crc8(host->rx_buffer, HOST_HEADER_CRC_SPAN) != host->rx_buffer[HOST_OFFSET_HEADER_CRC])
        {
            Host_DropRxPrefix(host, 1U);
            continue;
        }

        length = host->rx_buffer[HOST_OFFSET_LENGTH];
        if (length > HOST_FRAME_MAX_PAYLOAD)
        {
            Host_DropRxPrefix(host, 1U);
            continue;
        }
        total = (uint16_t)(HOST_FRAME_OVERHEAD + length);
        if (host->rx_length < total)
        {
            return;
        }
        received_crc = Host_GetU16(host->rx_buffer + total - HOST_FRAME_TRAILER_SIZE);
        if (Host_Crc16(host->rx_buffer, (uint16_t)(total - HOST_FRAME_TRAILER_SIZE)) != received_crc)
        {
            Host_DropRxPrefix(host, 1U);
            continue;
        }
        if ((host->rx_buffer[HOST_OFFSET_VERSION] >> 4U) != (HOST_FRAME_VERSION >> 4U))
        {
            Host_DropRxPrefix(host, total);
            continue;
        }

        host->last_rx_ms = Host_NowMs();
        host->ever_rx = 1U;
        Host_EnqueueRequest(host, host->rx_buffer, total);
        Host_DropRxPrefix(host, total);
    }
}

void Host_OnReceive(Host_t *host, const uint8_t *data, uint16_t size)
{
    if (size >= HOST_RX_BUFFER_SIZE)
    {
        memcpy(host->rx_buffer, data + size - HOST_RX_BUFFER_SIZE, HOST_RX_BUFFER_SIZE);
        host->rx_length = HOST_RX_BUFFER_SIZE;
        Host_ParseRxBuffer(host);
        return;
    }
    if ((uint16_t)(host->rx_length + size) > HOST_RX_BUFFER_SIZE)
    {
        Host_DropRxPrefix(host, (uint16_t)(host->rx_length + size - HOST_RX_BUFFER_SIZE));
    }
    memcpy(host->rx_buffer + host->rx_length, data, size);
    host->rx_length = (uint16_t)(host->rx_length + size);
    Host_ParseRxBuffer(host);
}

void Host_ResetRx(Host_t *host)
{
    UBaseType_t saved = BSP_CRITICAL_ENTER_FROM_ISR();
    host->control.epoch++;
    host->control.seen = 0U;
    host->control.alive = 0U;
    host->control.pending = 0U;
    host->control.reply = 0U;
    host->rx_tail = host->rx_head;
    host->ever_rx = 0U;
    host->rx_length = 0U;
    BSP_CRITICAL_EXIT_FROM_ISR(saved);
}

static void Host_OnUartReceive(void *context, const uint8_t *data, uint16_t size)
{
    Host_OnReceive((Host_t *)context, data, size);
}

static void Host_OnUartError(void *context)
{
    Host_ResetRx((Host_t *)context);
}

static bool Host_PopRequest(Host_t *host, HostRequest_t *request)
{
    bool available;

    BSP_CRITICAL_ENTER();
    available = host->rx_tail != host->rx_head;

    if (available)
    {
        *request = host->requests[host->rx_tail];
        host->rx_tail = (uint16_t)((host->rx_tail + 1U) % HOST_RX_QUEUE_SIZE);
    }
    BSP_CRITICAL_EXIT();
    return available;
}

static bool Host_PushResponse(Host_t *host, uint8_t type, const uint8_t *payload, uint8_t length)
{
    HostResponse_t *response;
    uint16_t next = (uint16_t)((host->tx_head + 1U) % HOST_TX_QUEUE_SIZE);

    if (length > HOST_DEVICE_INFO_SIZE || next == host->tx_tail)
    {
        host->tx_drop_count++;
        return false;
    }
    response = &host->responses[host->tx_head];
    response->type = type;
    response->length = length;
    memcpy(response->payload, payload, length);
    host->tx_head = next;
    return true;
}

static HostReplyCache_t *Host_FindReply(Host_t *host, uint8_t type, uint16_t seq)
{
    for (uint8_t i = 0U; i < host->cache_count; ++i)
    {
        if (host->replies[i].seq == seq && host->replies[i].type == type)
        {
            return &host->replies[i];
        }
    }
    return NULL;
}

static void Host_StoreReply(Host_t *host, uint8_t type, uint16_t seq,
                            const uint8_t *payload, uint8_t length)
{
    HostReplyCache_t *entry = &host->replies[host->cache_head];

    entry->seq = seq;
    entry->type = type;
    entry->length = length;
    memcpy(entry->payload, payload, length);
    host->cache_head = (uint16_t)((host->cache_head + 1U) % HOST_REPLY_CACHE_SIZE);
    if (host->cache_count < HOST_REPLY_CACHE_SIZE)
    {
        host->cache_count++;
    }
}

static void Host_QueueReply(Host_t *host, const HostRequest_t *request, uint8_t type,
                            const uint8_t *payload, uint8_t length)
{
    (void)Host_PushResponse(host, type, payload, length);
    Host_StoreReply(host, request->type, request->seq, payload, length);
}

static void Host_MakeAck(Host_t *host, const HostRequest_t *request, uint8_t result, uint32_t detail)
{
    uint8_t payload[HOST_ACK_SIZE];

    Host_PutU16(payload, request->seq);
    payload[2] = request->type;
    payload[3] = result;
    Host_PutU32(payload + 4U, detail);
    Host_QueueReply(host, request, HOST_MSG_ACK, payload, HOST_ACK_SIZE);
}

static bool Host_ParamInfo(uint8_t joint_count, uint16_t param_id, uint8_t *type, uint8_t *count,
                           uint8_t *access)
{
    *access = 1U;
    switch (param_id)
    {
    case HOST_PARAM_STATE_RATE_HZ:
    case HOST_PARAM_STATUS_RATE_HZ:
    case HOST_PARAM_LINK_TIMEOUT:
    case HOST_PARAM_TORQUE_HOLD_MAX:
        *type = HOST_PARAM_TYPE_U16;
        *count = 1U;
        return true;
    case HOST_PARAM_ZERO_POINT:
        *type = HOST_PARAM_TYPE_U16;
        *count = joint_count;
        return true;
    case HOST_PARAM_DIRECTION:
        *type = HOST_PARAM_TYPE_I8;
        *count = joint_count;
        return true;
    case HOST_PARAM_LIMIT_MIN:
    case HOST_PARAM_LIMIT_MAX:
    case HOST_PARAM_GAIN_KP:
    case HOST_PARAM_GAIN_KI:
    case HOST_PARAM_GAIN_KD:
    case HOST_PARAM_GAIN_D_ALPHA:
    case HOST_PARAM_GAIN_SUM_MAX:
    case HOST_PARAM_GAIN_OUTPUT_MAX:
    case HOST_PARAM_HOST_TORQUE_LIMIT:
        *type = HOST_PARAM_TYPE_F32;
        *count = joint_count;
        return true;
    case HOST_PARAM_DH:
        *type = HOST_PARAM_TYPE_F32;
        *count = (uint8_t)(joint_count * 4U);
        return true;
    default:
        *type = 0U;
        *count = 0U;
        *access = 0U;
        return false;
    }
}

static bool Host_ParamValue(const Host_t *host, uint16_t param_id, uint8_t index, uint8_t *type,
                            uint8_t *value)
{
    const bool is_arm = host->target_type == HOST_TARGET_ARM;

    memset(value, 0, 4U);
    switch (param_id)
    {
    case HOST_PARAM_STATE_RATE_HZ:
    {
        uint16_t rate = (uint16_t)(HOST_MILLISECONDS_PER_SECOND /
                                  (HOST_TASK_PERIOD_MS * host->config.param.state_divider));
        Host_PutU16(value, rate);
        break;
    }
    case HOST_PARAM_STATUS_RATE_HZ:
        Host_PutU16(value, 0U);
        break;
    case HOST_PARAM_LINK_TIMEOUT:
        Host_PutU16(value, HOST_LINK_TIMEOUT_MS);
        break;
    case HOST_PARAM_TORQUE_HOLD_MAX:
        Host_PutU16(value, 0U);
        break;
    case HOST_PARAM_ZERO_POINT:
        Host_PutU16(value, is_arm ? host->target.arm->config.param.zero_point[index] :
                                  host->target.station->config.param.zero_point[index]);
        break;
    case HOST_PARAM_DIRECTION:
        value[0] = (uint8_t)(int8_t)(is_arm ? host->target.arm->config.param.direction[index] :
                                              host->target.station->config.param.direction[index]);
        break;
    case HOST_PARAM_LIMIT_MIN:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, limit[index].min_deg));
        break;
    case HOST_PARAM_LIMIT_MAX:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, limit[index].max_deg));
        break;
    case HOST_PARAM_GAIN_KP:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].kp));
        break;
    case HOST_PARAM_GAIN_KI:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].ki));
        break;
    case HOST_PARAM_GAIN_KD:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].kd));
        break;
    case HOST_PARAM_GAIN_D_ALPHA:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].d_alpha));
        break;
    case HOST_PARAM_GAIN_SUM_MAX:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].sum_error_max));
        break;
    case HOST_PARAM_GAIN_OUTPUT_MAX:
        Host_PutFloat(value, HOST_TARGET_PARAM(host, gain[index].output_max));
        break;
    case HOST_PARAM_HOST_TORQUE_LIMIT:
        Host_PutFloat(value, 0.0f);
        break;
    case HOST_PARAM_DH:
    {
        const uint8_t row = (uint8_t)(index / 4U);
        const uint8_t col = (uint8_t)(index % 4U);
        float dh_value = 0.0f;

        if (col == 0U)
        {
            dh_value = HOST_TARGET_PARAM(host, dh[row].alpha_deg);
        }
        else if (col == 1U)
        {
            dh_value = HOST_TARGET_PARAM(host, dh[row].a_m);
        }
        else if (col == 2U)
        {
            dh_value = HOST_TARGET_PARAM(host, dh[row].d_m);
        }
        else
        {
            dh_value = HOST_TARGET_PARAM(host, dh[row].theta_offset_deg);
        }
        Host_PutFloat(value, dh_value);
        break;
    }
    default:
        return false;
    }
    (void)type;
    return true;
}

static void Host_ProcessParamRead(Host_t *host, const HostRequest_t *request)
{
    uint8_t payload[HOST_PARAM_VALUE_SIZE];
    uint8_t type = 0U;
    uint8_t count = 0U;
    uint8_t access = 0U;
    uint8_t value[4] = {0U, 0U, 0U, 0U};
    uint8_t result = HOST_ACK_RESULT_BAD_PARAM;
    uint16_t param_id = 0U;
    uint8_t index = 0U;

    if (request->overflow != 0U || request->length < 3U)
    {
        result = HOST_ACK_RESULT_BAD_LENGTH;
    }
    else
    {
        param_id = Host_GetU16(request->payload);
        index = request->payload[2];
        if (Host_ParamInfo(Host_JointCount(host), param_id, &type, &count, &access) && index < count)
        {
            if (Host_ParamValue(host, param_id, index, &type, value))
            {
                result = HOST_ACK_RESULT_OK;
            }
            else
            {
                access = 0U;
            }
        }
        else if (access == 0U)
        {
            result = HOST_ACK_RESULT_UNSUPPORTED;
        }
    }

    Host_PutU16(payload, request->seq);
    Host_PutU16(payload + 2U, param_id);
    payload[4] = index;
    payload[5] = type;
    payload[6] = result;
    payload[7] = access;
    memcpy(payload + 8U, value, sizeof(value));
    Host_QueueReply(host, request, HOST_MSG_PARAM_VALUE, payload, HOST_PARAM_VALUE_SIZE);
}

static void Host_ProcessSetTarget(Host_t *host, const HostRequest_t *request)
{
    uint8_t action;
#ifndef HOST_STATION_ONLY
    uint8_t joint;
    float target_deg;
#endif
    bool accepted = false;

    if (request->overflow != 0U || request->length != HOST_SET_HOST_TARGET_SIZE)
    {
        if ((request->flags & HOST_FRAME_FLAG_ACK_REQ) != 0U)
        {
            Host_MakeAck(host, request, HOST_ACK_RESULT_BAD_LENGTH, 0U);
        }
        return;
    }

    action = request->payload[1];
#ifndef HOST_STATION_ONLY
    joint = request->payload[0];
    target_deg = Host_GetFloat(request->payload + 4U);
#endif
    if (host->target_type == HOST_TARGET_STATION)
    {
        if (action == HOST_TARGET_ACTION_STOP_ALL) accepted = true;
        else if (action == HOST_TARGET_ACTION_SET_OPEN || action == HOST_TARGET_ACTION_SET_CLOSED)
        {
            if ((request->flags & HOST_FRAME_FLAG_ACK_REQ) != 0U)
                Host_MakeAck(host, request, HOST_ACK_RESULT_UNSUPPORTED, 0U);
            return;
        }
    }
#ifndef HOST_STATION_ONLY
    else if (action == HOST_TARGET_ACTION_STOP_ALL)
    {
        Arm_StopHostControl(host->target.arm);
        accepted = true;
    }
    else if (action == HOST_TARGET_ACTION_SET_OPEN || action == HOST_TARGET_ACTION_SET_CLOSED)
    {
        const uint8_t flags = request->payload[2];
        const bool multi_turn = (flags & HOST_TARGET_FLAG_MULTI_TURN) != 0U;
        if (joint < Host_JointCount(host) &&
            (flags & (uint8_t)~HOST_TARGET_FLAG_MULTI_TURN) == 0U && request->payload[3] == 0U)
        {
            accepted = Arm_SetHostTarget(host->target.arm, joint, target_deg,
                action == HOST_TARGET_ACTION_SET_CLOSED, multi_turn) == ARM_HOST_TARGET_OK;
        }
    }
#endif
    else
    {
        if ((request->flags & HOST_FRAME_FLAG_ACK_REQ) != 0U)
            Host_MakeAck(host, request, HOST_ACK_RESULT_BAD_PARAM, 0U);
        return;
    }

    if (accepted)
    {
        host->last_cmd_ms = Host_NowMs();
        host->ever_cmd = 1U;
    }
    if ((request->flags & HOST_FRAME_FLAG_ACK_REQ) != 0U)
    {
        Host_MakeAck(host, request,
                     accepted ? HOST_ACK_RESULT_OK : HOST_ACK_RESULT_BAD_PARAM, 0U);
    }
}

static void Host_ProcessRequest(Host_t *host, const HostRequest_t *request)
{
    HostReplyCache_t *cached = Host_FindReply(host, request->type, request->seq);
    uint8_t payload[HOST_DEVICE_INFO_SIZE] = {0U};

    if (cached != NULL)
    {
        (void)Host_PushResponse(host, cached->type, cached->payload, cached->length);
        return;
    }

    switch (request->type)
    {
    case HOST_MSG_HEARTBEAT:
        break;
    case HOST_MSG_DEVICE_INFO_REQ:
        payload[0] = HOST_FRAME_VERSION;
        payload[1] = Host_JointCount(host);
        payload[2] = HOST_JOINT_RECORD_SIZE;
        payload[3] = host->target_type == HOST_TARGET_ARM ?
            (uint8_t)host->target.arm->config.state.role : HOST_STATION_DEVICE_ROLE;
        Host_PutU16(payload + 4U, HOST_FRAME_MAX_SIZE);
        Host_PutU16(payload + 6U, (uint16_t)(HOST_MILLISECONDS_PER_SECOND /
                                             (HOST_TASK_PERIOD_MS * host->config.param.state_divider)));
        Host_PutU16(payload + 8U, 0U);
        Host_PutU16(payload + 10U, HOST_LINK_TIMEOUT_MS);
        Host_PutU16(payload + 12U, 0U);
        Host_PutU16(payload + 14U, 1U);
        memcpy(payload + 16U,
               host->target_type == HOST_TARGET_ARM ? "7axisArm" : "station\0", 8U);
        Host_QueueReply(host, request, HOST_MSG_DEVICE_INFO, payload, HOST_DEVICE_INFO_SIZE);
        break;
    case HOST_MSG_STATION_MODE:
        if (request->length != 1U) Host_MakeAck(host, request, HOST_ACK_RESULT_BAD_LENGTH, 0U);
        else if (request->payload[0] > STATION_PD) Host_MakeAck(host, request, HOST_ACK_RESULT_BAD_PARAM, 0U);
        else Host_MakeAck(host, request, HOST_ACK_RESULT_BUSY, 0U);
        break;
    case HOST_MSG_PARAM_READ:
        Host_ProcessParamRead(host, request);
        break;
    case HOST_MSG_SET_HOST_TARGET:
        Host_ProcessSetTarget(host, request);
        break;
    default:
        if ((request->flags & HOST_FRAME_FLAG_ACK_REQ) != 0U)
        {
            Host_MakeAck(host, request, HOST_ACK_RESULT_UNSUPPORTED, 0U);
        }
        break;
    }
}

static void Host_ProcessCommands(Host_t *host)
{
    HostRequest_t request;

    while (Host_PopRequest(host, &request))
    {
        Host_ProcessRequest(host, &request);
    }
#ifndef HOST_STATION_ONLY
    if (host->target_type == HOST_TARGET_ARM)
    {
        Arm_t *arm = host->target.arm;
        const uint32_t now_ms = Host_NowMs();
        if (arm->state == ARM_HOST && arm->host.host_closed_loop_mask != 0U &&
            (host->ever_rx == 0U || Host_ElapsedMs(now_ms, host->last_rx_ms) > HOST_LINK_TIMEOUT_MS))
            Arm_StopHostControl(arm);
    }
#endif

}

static void Host_InitTarget(Host_t *host, const HostConfig_t *config,
                            HostTargetType_t type, void *target)
{
    memset(host, 0, sizeof(*host));
    host->config = *config;
    host->target_type = type;
    host->target.object = target;
    if (host->config.param.state_divider == 0U)
        host->config.param.state_divider = 1U;
}

#ifndef HOST_STATION_ONLY
void Host_InitArm(Host_t *host, const HostConfig_t *config, Arm_t *arm)
{
    Host_InitTarget(host, config, HOST_TARGET_ARM, arm);
}
#endif
void Host_InitStation(Host_t *host, const HostConfig_t *config, Station_t *station)
{
    Host_InitTarget(host, config, HOST_TARGET_STATION, station);
}

static BSP_StatusTypeDef Host_UartSend(void *link, const uint8_t *data, uint16_t size)
{
    return UART_TransmitDMAEx((UartInstance_t *)link, data, size);
}

static bool Host_Fresh(const HostStationLink_t *link, TickType_t now)
{
    return link->alive && now - link->heartbeat_tick < pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS);
}

void Host_StationSync(HostStationControl_t *control, Station_t *station,
                      Host_t *uart, Host_t *ble, bool remote)
{
    Host_t *links[] = {uart, ble};
    HostStationLink_t requests[2] = {0};
    bool lost = control->remote && !remote;
    bool protect = false;
    BSP_CRITICAL_ENTER();
    const TickType_t now = xTaskGetTickCount();
    for (unsigned index = 0; index < 2; ++index)
    {
        if (!links[index]) continue;
        HostStationLink_t *link = &links[index]->control;
        link->remote = remote;
        if (!Host_Fresh(link, now)) link->alive = 0U;
        requests[index] = *link;
        if (link->pending && link->requested == STATION_PROTECTED) protect = true;
        if (control->owner == links[index] && (!link->alive || control->epoch != link->epoch ||
            station->state == STATION_PROTECTED || station->observer.feedback_valid_mask != STATION_ALL_JOINTS_MASK))
            lost = true;
    }
    BSP_CRITICAL_EXIT();
    if (remote || lost || protect)
    {
        if (!remote || control->owner) Station_SetState(station, STATION_PROTECTED);
        control->owner = NULL;
    }
    control->remote = remote;
    for (unsigned index = 0; index < 2; ++index)
    {
        Host_t *host = links[index];
        if (!host) continue;
        const HostStationLink_t *request = &requests[index];
        if (!request->pending) continue;
        uint8_t detail = 0U;
        if (remote) detail = 1U;
        else if (request->requested != STATION_PROTECTED)
        {
            if (lost || protect || !request->eligible || !request->alive || now - request->command_tick >= pdMS_TO_TICKS(HOST_LINK_TIMEOUT_MS)) detail = 2U;
            else if (control->owner && control->owner != host) detail = 3U;
            else if (!Station_SetState(station, (StationState_t)request->requested)) detail = 4U;
            else
            {
                control->owner = host;
                control->epoch = request->epoch;
            }
        }
        BSP_CRITICAL_ENTER();
        HostStationLink_t *link = &host->control;
        const bool current = link->pending && link->epoch == request->epoch &&
                             link->seq == request->seq && link->requested == request->requested;
        if (current)
        {
            link->pending = 0U;
            link->reply = 1U;
            link->result = detail ? HOST_ACK_RESULT_BUSY : HOST_ACK_RESULT_OK;
            link->detail = detail;
        }
        BSP_CRITICAL_EXIT();
        if (!current && control->owner == host)
        {
            control->owner = NULL;
            Station_SetState(station, STATION_PROTECTED);
        }
    }
    BSP_CRITICAL_ENTER();
    uart->control.owner = control->owner == uart;
    if (ble) ble->control.owner = control->owner == ble;
    BSP_CRITICAL_EXIT();
}

static void Host_ModeReply(Host_t *host)
{
    uint8_t payload[HOST_ACK_SIZE];
    const uint32_t now_ms = Host_NowMs();
    BSP_CRITICAL_ENTER();
    HostStationLink_t *link = &host->control;
    if (link->reply)
    {
        Host_PutU16(payload, link->seq);
        payload[2] = HOST_MSG_STATION_MODE;
        payload[3] = link->result;
        Host_PutU32(payload + 4U, link->detail);
        if (link->result == HOST_ACK_RESULT_OK)
        {
            host->last_cmd_ms = now_ms;
            host->ever_cmd = 1U;
        }
        if (Host_PushResponse(host, HOST_MSG_ACK, payload, sizeof(payload)))
            link->reply = 0U;
    }
    BSP_CRITICAL_EXIT();
}

void Host_Dispatch(Host_t *host)
{
    const HostLink_t *link = host->config.periph.link;
    if (link && link->send) Host_Step(host, link->send, link->context);
}

void Host_Step(Host_t *host, HostSendFn_t send, void *link)
{
    uint16_t length;

    Host_ModeReply(host);
    Host_ProcessCommands(host);

    if (host->tx_tail != host->tx_head)
    {
        HostResponse_t *response = &host->responses[host->tx_tail];

        length = Host_PackPayloadFrame(host, response->type, response->payload, response->length);
        if (length != 0U && send(link, host->frame, length) == BSP_OK)
        {
            host->tx_tail = (uint16_t)((host->tx_tail + 1U) % HOST_TX_QUEUE_SIZE);
            host->sequence++;
        }
        return;
    }

    if (host->posture_pending != 0U)
    {
        Host_PackTargetPosture(host, host->posture_payload);
        length = Host_PackPayloadFrame(host, HOST_MSG_ARM_POSTURE, host->posture_payload,
                                       HOST_ARM_POSTURE_SIZE);
        if (length != 0U && send(link, host->frame, length) == BSP_OK)
        {
            host->posture_pending = 0U;
            host->sequence++;
        }
        else
        {
            host->drop_count++;
        }
        return;
    }

    if (++host->divider_count < host->config.param.state_divider)
    {
        return;
    }
    host->divider_count = 0U;

    Host_PackJointState(host, host->joint_payload);
    length = Host_PackPayloadFrame(host, HOST_MSG_JOINT_STATE, host->joint_payload,
                                   (uint16_t)HOST_JOINT_STATE_SIZE_OF(Host_JointCount(host)));
    if (send(link, host->frame, length) != BSP_OK)
    {
        host->drop_count++;
    }
    else
    {
        host->posture_pending = 1U;
    }
    host->sequence++;
}

void Host_Transmit(Host_t *host, UartInstance_t *uart)
{
    Host_Step(host, Host_UartSend, uart);
}

static void Host_OnUartTransmit(void *context, UartInstance_t *uart)
{
    Host_Transmit((Host_t *)context, uart);
}

BaseType_t Host_BindUart(Host_t *host)
{
    BaseType_t tx = UART_BindTx(host->config.periph.uart, Host_OnUartTransmit, host);
    BaseType_t rx = UART_BindRx(host->config.periph.uart, Host_OnUartReceive, Host_OnUartError, host);

    return (tx == pdPASS && rx == pdPASS) ? pdPASS : pdFAIL;
}
