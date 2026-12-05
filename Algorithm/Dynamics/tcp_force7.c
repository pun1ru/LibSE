#include "tcp_force7.h"

#include <string.h>

TcpForceStatus_t TcpForce7_Solve(const TcpForceContext_t *ctx, const float *q_deg,
                                 const float wrench_tcp[TCP_FORCE_DIM], float tau_nm[7])
{
    (void)ctx;
    (void)q_deg;
    (void)wrench_tcp;

    if (tau_nm == NULL)
    {
        return TCP_FORCE_BAD_PARAM;
    }
    /* TODO：七轴力到关节的映射待定（零空间处理方式未定），在此之前不输出力矩 */
    memset(tau_nm, 0, 7U * sizeof(float));
    return TCP_FORCE_UNSUPPORTED;
}
