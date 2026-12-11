#include "svpwm.h"

abc_t svpwm(ab_t v, float vdc)
{
    /* inverse Clarke */
    float va = v.alpha;
    float vb = -0.5f * v.alpha + 0.5f * FOC_SQRT3 * v.beta;
    float vc = -0.5f * v.alpha - 0.5f * FOC_SQRT3 * v.beta;

    float vmax = va > vb ? (va > vc ? va : vc) : (vb > vc ? vb : vc);
    float vmin = va < vb ? (va < vc ? va : vc) : (vb < vc ? vb : vc);
    float vcm  = -0.5f * (vmax + vmin);

    float k = 1.0f / vdc;
    abc_t d = {
        clampf(0.5f + (va + vcm) * k, 0.0f, 1.0f),
        clampf(0.5f + (vb + vcm) * k, 0.0f, 1.0f),
        clampf(0.5f + (vc + vcm) * k, 0.0f, 1.0f),
    };
    return d;
}
