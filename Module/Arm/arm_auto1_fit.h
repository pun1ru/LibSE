#ifndef ARM_AUTO1_FIT_H
#define ARM_AUTO1_FIT_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Entry-relative metres. First and second moments include the origin. */
typedef struct {
    float sum[3], second[3][3];
    float z_est[3], z_cmd[3], offset_m[3];
    float travel_m, line_fraction;
    uint32_t count;
    bool valid; /* At least one accepted direction, not just the prior. */
} Auto1Fit_t;

static inline float Auto1Fit_Dot(const float a[3], const float b[3])
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static inline bool Auto1Fit_Unit(float v[3])
{
    float n = sqrtf(Auto1Fit_Dot(v, v));
    if (!isfinite(n) || n < 1e-10f) return false;
    for (unsigned i = 0; i < 3; ++i) v[i] /= n;
    return true;
}

static inline void Auto1Fit_Init(Auto1Fit_t *f, const float prior[3])
{
    *f = (Auto1Fit_t){0};
    f->count = 1;
    for (unsigned i = 0; i < 3; ++i) f->z_est[i] = f->z_cmd[i] = prior[i];
}

/* Fit through the newest point. A pause or retreat adds no duplicate samples. */
static inline void Auto1Fit_Observe(Auto1Fit_t *f, const float d[3], const float prior[3],
                                    float step_m, float min_m)
{
    float r = sqrtf(Auto1Fit_Dot(d, d));
    if (!isfinite(r) || !(step_m > 0) || r < f->travel_m + step_m) return;
    f->travel_m = r;
    ++f->count;
    float s[3][3], v[3], trace = 0;
    for (unsigned i = 0; i < 3; ++i) f->sum[i] += d[i];
    for (unsigned i = 0; i < 3; ++i) {
        v[i] = d[i] / r;
        for (unsigned j = 0; j < 3; ++j) {
            f->second[i][j] += d[i]*d[j];
            /* Sum (p - d)(p - d)^T without storing the sample history. */
            s[i][j] = f->second[i][j] - f->sum[i]*d[j] - d[i]*f->sum[j]
                      + (float)f->count*d[i]*d[j];
        }
        trace += s[i][i];
    }
    if (r <= min_m || f->count < 4 || !(trace > 0)) return;
    for (unsigned k = 0; k < 6; ++k) {
        float next[3];
        for (unsigned i = 0; i < 3; ++i) next[i] = Auto1Fit_Dot(s[i], v);
        if (!Auto1Fit_Unit(next)) return;
        for (unsigned i = 0; i < 3; ++i) v[i] = next[i];
    }
    float lambda = 0;
    for (unsigned i = 0; i < 3; ++i) lambda += v[i]*Auto1Fit_Dot(s[i], v);
    f->line_fraction = lambda / trace;
    /* The displacement seed resolves the eigenvector sign. Reject reversals. */
    if (!(f->line_fraction > 0.8f) || Auto1Fit_Dot(v, prior) <= 0) return;
    /* With a longer baseline, blend in the chord to reduce sensitivity to tip jitter. */
    float chord = 0.5f * fminf(1.0f, r / 0.060f);
    for (unsigned i = 0; i < 3; ++i) v[i] += chord*(d[i]/r - v[i]);
    if (!Auto1Fit_Unit(v)) return;
    float weight = fminf(1.0f, (r - min_m) / 0.007f);
    for (unsigned i = 0; i < 3; ++i) v[i] = prior[i] + weight*(v[i] - prior[i]);
    if (!Auto1Fit_Unit(v)) return;
    for (unsigned i = 0; i < 3; ++i) f->z_est[i] = v[i];
    f->valid = true;
}

/* CH1 sets speed; CH0 steers toward X cross Z (local -Y). Both axes are
 * deadbanded before mixing. Keep the fitted axis independent of the command. */
static inline bool Auto1Fit_Advance(Auto1Fit_t *f, const float x[3], float ch0,
                                    float ch1, float ds, float dt)
{
    if (!(ch1 > 0 && ds > 0 && dt > 0)) return false;
    const float *z = f->z_est;
    float dir[3] = {z[0], z[1], z[2]};
    if (ch0 != 0.0f) {
        float side[3] = {x[1]*z[2] - x[2]*z[1], x[2]*z[0] - x[0]*z[2],
                         x[0]*z[1] - x[1]*z[0]};
        if (!(Auto1Fit_Dot(side, side) > 1e-6f) || !Auto1Fit_Unit(side)) return false;
        for (unsigned i = 0; i < 3; ++i) dir[i] = ch1*z[i] + ch0*side[i];
        if (!Auto1Fit_Unit(dir)) return false;
    }
    /* Smooth the combined direction, then normalize so diagonals do not speed up. */
    float v[3], a = dt / (0.05f + dt);
    for (unsigned i = 0; i < 3; ++i) v[i] = f->z_cmd[i] + a*(dir[i] - f->z_cmd[i]);
    if (!Auto1Fit_Unit(v)) return false;
    for (unsigned i = 0; i < 3; ++i) {
        f->z_cmd[i] = v[i];
        f->offset_m[i] += ds*v[i];
    }
    return true;
}
#endif
