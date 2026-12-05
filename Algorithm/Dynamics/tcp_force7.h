#ifndef TCP_FORCE7_H
#define TCP_FORCE7_H

#include "tcp_force.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 七轴：J 是 6x7，J^T 虽然也能直接乘，但零空间（臂角方向）上要不要补力矩、怎么补还没定，
 * 所以先占位：返回 TCP_FORCE_UNSUPPORTED，tau_nm 7 个全部清零，不会输出任何力矩。
 * 要求 ctx->joint_count == 7 */
TcpForceStatus_t TcpForce7_Solve(const TcpForceContext_t *ctx, const float *q_deg,
                                 const float wrench_tcp[TCP_FORCE_DIM], float tau_nm[7]);

#ifdef __cplusplus
}
#endif

#endif
