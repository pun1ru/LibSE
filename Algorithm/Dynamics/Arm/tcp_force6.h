#ifndef TCP_FORCE6_H
#define TCP_FORCE6_H

#include "tcp_force.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 六轴：6x6 雅克比，J^T 唯一确定，没有冗余自由度。
 * 步骤：TCP 系的力和力矩转到基座系 -> 力矩平移到 DH 末端原点 -> tau = J^T * [F; M]。
 * 要求 ctx->joint_count == 6，tau_nm 6 个。失败时 tau_nm 清零 */
TcpForceStatus_t TcpForce6_Solve(const TcpForceContext_t *ctx, const float *q_deg,
                                 const float wrench_tcp[TCP_FORCE_DIM], float tau_nm[6]);

#ifdef __cplusplus
}
#endif

#endif
