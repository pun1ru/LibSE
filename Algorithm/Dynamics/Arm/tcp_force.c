#include "tcp_force.h"

#include <string.h>

#include "tcp_force6.h"
#include "tcp_force7.h"

TcpForceStatus_t TcpForce_ToJointTorque(const TcpForceContext_t *ctx, const float *q_deg,
                                        const float wrench_tcp[TCP_FORCE_DIM], float *tau_nm)
{
    if (ctx == NULL || tau_nm == NULL)
    {
        return TCP_FORCE_BAD_PARAM;
    }
    switch (ctx->joint_count)
    {
    case 6U:
        return TcpForce6_Solve(ctx, q_deg, wrench_tcp, tau_nm);
    case 7U:
        return TcpForce7_Solve(ctx, q_deg, wrench_tcp, tau_nm);
    default:
        if (ctx->joint_count <= KIN_MAX_JOINTS)
        {
            memset(tau_nm, 0, (size_t)ctx->joint_count * sizeof(float));
        }
        return TCP_FORCE_BAD_PARAM;
    }
}

void TcpForce_DiffTorque(float *tau_nm, uint8_t n, bool use_differential, uint8_t pitch, uint8_t yaw)
{
    if (!use_differential || tau_nm == NULL || pitch >= n || yaw >= n || pitch == yaw)
    {
        return;
    }
    tau_nm[pitch] += tau_nm[yaw];
}
