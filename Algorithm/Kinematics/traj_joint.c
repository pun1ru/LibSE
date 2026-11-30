#include "traj_joint.h"

#include <math.h>
#include <string.h>

bool TrajCubic_Init(TrajCubic_t *traj, float q0, float qf, float v0, float vf, float T)
{
    if (traj == NULL || !isfinite(q0) || !isfinite(qf) || !isfinite(v0) || !isfinite(vf) ||
        !isfinite(T) || !(T > 0.0f))
    {
        return false;
    }
    {
        const float h = qf - q0;
        const float T2 = T * T;
        const float T3 = T2 * T;

        traj->a[0] = q0;
        traj->a[1] = v0;
        traj->a[2] = (3.0f * h - (2.0f * v0 + vf) * T) / T2;
        traj->a[3] = (-2.0f * h + (v0 + vf) * T) / T3;
        traj->duration_s = T;
    }
    return true;
}

void TrajCubic_Eval(const TrajCubic_t *traj, float t, float *pos, float *vel, float *acc)
{
    const float *a = traj->a;

    if (!(t > 0.0f))        /* 同时挡住 NaN */
    {
        t = 0.0f;
    }
    else if (t > traj->duration_s)
    {
        t = traj->duration_s;
    }
    if (pos != NULL) { *pos = a[0] + t * (a[1] + t * (a[2] + t * a[3])); }
    if (vel != NULL) { *vel = a[1] + t * (2.0f * a[2] + t * 3.0f * a[3]); }
    if (acc != NULL) { *acc = 2.0f * a[2] + 6.0f * a[3] * t; }
}

bool TrajJoint_Init(TrajJoint_t *traj, uint8_t n, const float *q0, const float *qf,
                    const float *v0, const float *vf, float T)
{
    TrajJoint_t tmp;

    if (traj == NULL || q0 == NULL || qf == NULL || v0 == NULL || vf == NULL ||
        n < KIN_MIN_JOINTS || n > KIN_MAX_JOINTS)
    {
        return false;
    }
    memset(&tmp, 0, sizeof(tmp));
    for (unsigned int i = 0U; i < n; ++i)
    {
        if (!TrajCubic_Init(&tmp.joint[i], q0[i], qf[i], v0[i], vf[i], T))
        {
            return false;   /* 任何一个关节非法就整体拒绝，不留半初始化状态 */
        }
    }
    tmp.n = n;
    tmp.duration_s = T;
    *traj = tmp;
    return true;
}

void TrajJoint_Eval(const TrajJoint_t *traj, float t, float *q, float *dq, float *ddq)
{
    for (unsigned int i = 0U; i < traj->n; ++i)
    {
        TrajCubic_Eval(&traj->joint[i], t,
                       q != NULL ? &q[i] : NULL,
                       dq != NULL ? &dq[i] : NULL,
                       ddq != NULL ? &ddq[i] : NULL);
    }
}
