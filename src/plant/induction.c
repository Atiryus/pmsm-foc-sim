#include <complex.h>
#include <math.h>
#include "induction.h"
#include "induction_params.h"

#define TWO_PI   6.283185307179586
#define SQRT3_2  0.8660254037844386

void im_default_params(im_params_t *p)
{
    p->pole_pairs = IM_POLE_PAIRS;
    p->rs  = IM_RS;
    p->rr  = IM_RR;
    p->lls = IM_LLS;
    p->llr = IM_LLR;
    p->lm  = IM_LM;
    p->j   = IM_J;
    p->b   = IM_B;
}

void im_init(im_t *m, const im_params_t *p)
{
    m->p = *p;
    m->x.psa = m->x.psb = m->x.pra = m->x.prb = 0.0;
    m->x.wm = m->x.thm = 0.0;
    m->mech = IM_MECH_FREE;
    m->t_load = 0.0;
    m->open = 0;
}

static void clarke(const double abc[3], double *al, double *be)
{
    *al = (2.0 * abc[0] - abc[1] - abc[2]) / 3.0;
    *be = (abc[1] - abc[2]) / (2.0 * SQRT3_2);
}

/* flux linkages -> currents: inverse of [[Ls, Lm], [Lm, Lr]] */
static void currents(const im_params_t *p, const double x[6], double i[4])
{
    double ls = p->lls + p->lm, lr = p->llr + p->lm;
    double d = ls * lr - p->lm * p->lm;
    i[0] = (lr * x[0] - p->lm * x[2]) / d;   /* i_s alpha */
    i[1] = (lr * x[1] - p->lm * x[3]) / d;   /* i_s beta  */
    i[2] = (ls * x[2] - p->lm * x[0]) / d;   /* i_r alpha */
    i[3] = (ls * x[3] - p->lm * x[1]) / d;   /* i_r beta  */
}

static double load_torque(const im_t *m, double wm)
{
    if (wm > 0.0) return m->t_load;
    if (wm < 0.0) return -m->t_load;
    return 0.0;
}

/* x = [psa, psb, pra, prb, wm, thm] */
static void deriv(const im_t *m, const double x[6], double v_al, double v_be, double dx[6])
{
    const im_params_t *p = &m->p;
    double i[4];
    currents(p, x, i);
    double we = p->pole_pairs * x[4];

    dx[0] = v_al - p->rs * i[0];
    dx[1] = v_be - p->rs * i[1];
    dx[2] = -p->rr * i[2] - we * x[3];
    dx[3] = -p->rr * i[3] + we * x[2];

    if (m->mech == IM_MECH_FIXED) {
        dx[4] = 0.0;
    } else {
        double te = 1.5 * p->pole_pairs * (x[0] * i[1] - x[1] * i[0]);
        /* hold at standstill while the load can still resist the motor torque */
        if (x[4] == 0.0 && fabs(te) <= m->t_load) dx[4] = 0.0;
        else dx[4] = (te - p->b * x[4] - load_torque(m, x[4])) / p->j;
    }
    dx[5] = x[4];
}

/* Open stator: only the rotor flux and the mechanics evolve. */
static void deriv_open(const im_t *m, const double x[6], double dx[6])
{
    const im_params_t *p = &m->p;
    double lr = p->llr + p->lm, we = p->pole_pairs * x[4];
    dx[0] = dx[1] = 0.0;
    dx[2] = -p->rr / lr * x[2] - we * x[3];
    dx[3] = -p->rr / lr * x[3] + we * x[2];
    if (m->mech == IM_MECH_FIXED) dx[4] = 0.0;
    else if (x[4] == 0.0) dx[4] = 0.0;
    else dx[4] = (-p->b * x[4] - load_torque(m, x[4])) / p->j;
    dx[5] = x[4];
}

void im_step(im_t *m, const double v_abc[3], double dt)
{
    if (m->open) {
        double x[6] = { 0, 0, m->x.pra, m->x.prb, m->x.wm, m->x.thm };
        double k1[6], k2[6], k3[6], k4[6], xt[6];
        int n;
        deriv_open(m, x, k1);
        for (n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k1[n];
        deriv_open(m, xt, k2);
        for (n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k2[n];
        deriv_open(m, xt, k3);
        for (n = 0; n < 6; n++) xt[n] = x[n] + dt * k3[n];
        deriv_open(m, xt, k4);
        for (n = 0; n < 6; n++) x[n] += dt / 6.0 * (k1[n] + 2 * k2[n] + 2 * k3[n] + k4[n]);
        if (m->x.wm * x[4] < 0.0) x[4] = 0.0;      /* coasting stops, it does not reverse */
        double kr = m->p.lm / (m->p.llr + m->p.lm);
        m->x.pra = x[2]; m->x.prb = x[3];
        m->x.psa = kr * x[2]; m->x.psb = kr * x[3];  /* i_s = 0 */
        m->x.wm = x[4];
        m->x.thm = fmod(x[5], TWO_PI);
        if (m->x.thm < 0) m->x.thm += TWO_PI;
        return;
    }

    double v_al, v_be;
    double x[6] = { m->x.psa, m->x.psb, m->x.pra, m->x.prb, m->x.wm, m->x.thm };
    double k1[6], k2[6], k3[6], k4[6], xt[6];
    int n;

    clarke(v_abc, &v_al, &v_be);

    deriv(m, x, v_al, v_be, k1);
    for (n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k1[n];
    deriv(m, xt, v_al, v_be, k2);
    for (n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k2[n];
    deriv(m, xt, v_al, v_be, k3);
    for (n = 0; n < 6; n++) xt[n] = x[n] + dt * k3[n];
    deriv(m, xt, v_al, v_be, k4);
    for (n = 0; n < 6; n++) x[n] += dt / 6.0 * (k1[n] + 2 * k2[n] + 2 * k3[n] + k4[n]);

    /* A rotor at rest stays at rest until the torque overcomes the load:
     * stop a speed that just changed sign instead of letting it reverse. */
    if (m->mech == IM_MECH_FREE && m->t_load > 0.0 && m->x.wm * x[4] < 0.0) x[4] = 0.0;

    m->x.psa = x[0]; m->x.psb = x[1]; m->x.pra = x[2]; m->x.prb = x[3];
    m->x.wm = x[4];
    m->x.thm = fmod(x[5], TWO_PI);
    if (m->x.thm < 0) m->x.thm += TWO_PI;
}

double im_open_emf(const im_t *m)
{
    double lr = m->p.llr + m->p.lm, kr = m->p.lm / lr, we = m->p.pole_pairs * m->x.wm;
    /* dpsi_r/dt = (-Rr/Lr + j we) psi_r, and psi_s = kr psi_r */
    return kr * hypot(m->p.rr / lr, we) * hypot(m->x.pra, m->x.prb);
}

void im_currents_ab(const im_t *m, double *isa, double *isb, double *ira, double *irb)
{
    double x[6] = { m->x.psa, m->x.psb, m->x.pra, m->x.prb, m->x.wm, m->x.thm };
    double i[4];
    currents(&m->p, x, i);
    if (isa) *isa = i[0];
    if (isb) *isb = i[1];
    if (ira) *ira = i[2];
    if (irb) *irb = i[3];
}

void im_phase_currents(const im_t *m, double i_abc[3])
{
    double a, b;
    im_currents_ab(m, &a, &b, 0, 0);
    i_abc[0] = a;
    i_abc[1] = -0.5 * a + SQRT3_2 * b;
    i_abc[2] = -0.5 * a - SQRT3_2 * b;
}

double im_torque(const im_t *m)
{
    double a, b;
    im_currents_ab(m, &a, &b, 0, 0);
    return 1.5 * m->p.pole_pairs * (m->x.psa * b - m->x.psb * a);
}

double im_rotor_flux(const im_t *m)
{
    return hypot(m->x.pra, m->x.prb);
}

double im_magnetic_energy(const im_t *m)
{
    double isa, isb, ira, irb;
    im_currents_ab(m, &isa, &isb, &ira, &irb);
    /* 0.5 * i^T L i summed over the two axes, times 1.5 for amplitude-invariant scaling */
    return 0.75 * (isa * m->x.psa + isb * m->x.psb + ira * m->x.pra + irb * m->x.prb);
}

double im_kinetic_energy(const im_t *m)
{
    return 0.5 * m->p.j * m->x.wm * m->x.wm;
}

double im_steady_state(const im_params_t *p, double v_pk, double f, double s,
                       double *i_pk, double *pf)
{
    double w = TWO_PI * f;
    double complex zs = p->rs + I * w * p->lls;
    double complex zm = I * w * p->lm;
    double complex zr = p->rr / s + I * w * p->llr;
    double complex is = v_pk / (zs + zm * zr / (zm + zr));
    double complex ir = (v_pk - is * zs) / zr;
    /* air-gap power 1.5 * |ir|^2 Rr / s (peak quantities), synchronous speed w / p */
    double pag = 1.5 * cabs(ir) * cabs(ir) * p->rr / s;
    if (i_pk) *i_pk = cabs(is);
    if (pf)   *pf = cos(carg(is));
    return pag / (w / p->pole_pairs);
}
