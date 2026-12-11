#ifndef FOC_MATH_H
#define FOC_MATH_H

/* Reference-frame transforms, single precision as on an MCU with an FPU.
 * Amplitude-invariant Clarke: alpha/beta (and d/q) magnitudes equal phase peaks. */

#define FOC_PI        3.14159265f
#define FOC_TWO_PI    6.28318531f
#define FOC_SQRT3     1.73205081f
#define FOC_INV_SQRT3 0.57735027f

typedef struct { float a, b, c; } abc_t;
typedef struct { float alpha, beta; } ab_t;
typedef struct { float d, q; } dq_t;

/* Two measured phases (two-shunt); c = -a - b. */
static inline ab_t clarke2(float ia, float ib)
{
    ab_t r = { ia, (ia + 2.0f * ib) * FOC_INV_SQRT3 };
    return r;
}

static inline dq_t park(ab_t x, float s, float c)
{
    dq_t r = { c * x.alpha + s * x.beta, -s * x.alpha + c * x.beta };
    return r;
}

static inline ab_t inv_park(dq_t x, float s, float c)
{
    ab_t r = { c * x.d - s * x.q, s * x.d + c * x.q };
    return r;
}

static inline float wrap_2pi(float th)
{
    while (th >= FOC_TWO_PI) th -= FOC_TWO_PI;
    while (th < 0.0f)        th += FOC_TWO_PI;
    return th;
}

static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

#endif /* FOC_MATH_H */
