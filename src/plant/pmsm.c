#include <math.h>
#include "pmsm.h"
#include "motor_params.h"

#define TWO_PI   6.283185307179586
#define SQRT3_2  0.8660254037844386

void pmsm_default_params(pmsm_params_t *p)
{
    p->pole_pairs = MOTOR_POLE_PAIRS;
    p->rs    = MOTOR_RS;
    p->ld    = MOTOR_LD;
    p->lq    = MOTOR_LQ;
    p->psi_f = MOTOR_PSI_F;
    p->j     = MOTOR_J;
    p->b     = MOTOR_B;
}

void pmsm_init(pmsm_t *m, const pmsm_params_t *p)
{
    m->p = *p;
    m->x.id = m->x.iq = m->x.wm = m->x.thm = 0.0;
    m->mech = PMSM_MECH_FREE;
    m->open_circuit = 0;
    m->t_load = 0.0;
}

/* Phase voltages (stator frame, constant during the step) -> alpha/beta. */
static void clarke(const double abc[3], double *al, double *be)
{
    *al = (2.0 * abc[0] - abc[1] - abc[2]) / 3.0;
    *be = (abc[1] - abc[2]) / (2.0 * SQRT3_2);   /* (vb - vc) / sqrt(3) */
}

static double load_torque(const pmsm_t *m, double wm)
{
    /* load opposes rotation; at standstill it acts like static friction up to t_load */
    if (wm > 0.0) return m->t_load;
    if (wm < 0.0) return -m->t_load;
    return 0.0;
}

/* dx/dt for x = [id, iq, wm, thm] with alpha/beta voltages fixed in the stator frame */
static void deriv(const pmsm_t *m, const double x[4], double v_al, double v_be, double dx[4])
{
    const pmsm_params_t *p = &m->p;
    double the = p->pole_pairs * x[3];
    double we  = p->pole_pairs * x[2];
    double c = cos(the), s = sin(the);
    double vd =  c * v_al + s * v_be;
    double vq = -s * v_al + c * v_be;

    if (m->open_circuit) {
        dx[0] = dx[1] = 0.0;
    } else {
        dx[0] = (vd - p->rs * x[0] + we * p->lq * x[1]) / p->ld;
        dx[1] = (vq - p->rs * x[1] - we * p->ld * x[0] - we * p->psi_f) / p->lq;
    }

    if (m->mech == PMSM_MECH_FIXED) {
        dx[2] = 0.0;
    } else {
        double te = 1.5 * p->pole_pairs * (p->psi_f * x[1] + (p->ld - p->lq) * x[0] * x[1]);
        double tl = load_torque(m, x[2]);
        /* hold at standstill while the load can still resist the motor torque */
        if (x[2] == 0.0 && fabs(te) <= m->t_load) dx[2] = 0.0;
        else dx[2] = (te - p->b * x[2] - tl) / p->j;
    }
    dx[3] = x[2];
}

void pmsm_step(pmsm_t *m, const double v_abc[3], double dt)
{
    double v_al, v_be;
    double x[4] = { m->x.id, m->x.iq, m->x.wm, m->x.thm };
    double k1[4], k2[4], k3[4], k4[4], xt[4];

    clarke(v_abc, &v_al, &v_be);

    deriv(m, x, v_al, v_be, k1);
    for (int i = 0; i < 4; i++) xt[i] = x[i] + 0.5 * dt * k1[i];
    deriv(m, xt, v_al, v_be, k2);
    for (int i = 0; i < 4; i++) xt[i] = x[i] + 0.5 * dt * k2[i];
    deriv(m, xt, v_al, v_be, k3);
    for (int i = 0; i < 4; i++) xt[i] = x[i] + dt * k3[i];
    deriv(m, xt, v_al, v_be, k4);
    for (int i = 0; i < 4; i++) x[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);

    /* a load that only resists must not drive the rotor backwards through zero */
    if (m->mech == PMSM_MECH_FREE && m->t_load > 0.0 &&
        ((m->x.wm > 0.0 && x[2] < 0.0) || (m->x.wm < 0.0 && x[2] > 0.0))) {
        x[2] = 0.0;
    }

    m->x.id = x[0];
    m->x.iq = x[1];
    m->x.wm = x[2];
    m->x.thm = fmod(x[3], TWO_PI);
    if (m->x.thm < 0.0) m->x.thm += TWO_PI;
}

double pmsm_theta_e(const pmsm_t *m)
{
    double t = fmod(m->p.pole_pairs * m->x.thm, TWO_PI);
    return t < 0.0 ? t + TWO_PI : t;
}

double pmsm_we(const pmsm_t *m)
{
    return m->p.pole_pairs * m->x.wm;
}

void pmsm_phase_currents(const pmsm_t *m, double i_abc[3])
{
    double the = pmsm_theta_e(m);
    double c = cos(the), s = sin(the);
    double ial = c * m->x.id - s * m->x.iq;
    double ibe = s * m->x.id + c * m->x.iq;
    i_abc[0] = ial;
    i_abc[1] = -0.5 * ial + SQRT3_2 * ibe;
    i_abc[2] = -0.5 * ial - SQRT3_2 * ibe;
}

double pmsm_torque(const pmsm_t *m)
{
    const pmsm_params_t *p = &m->p;
    return 1.5 * p->pole_pairs * (p->psi_f * m->x.iq + (p->ld - p->lq) * m->x.id * m->x.iq);
}

double pmsm_magnetic_energy(const pmsm_t *m)
{
    return 1.5 * 0.5 * (m->p.ld * m->x.id * m->x.id + m->p.lq * m->x.iq * m->x.iq);
}

double pmsm_kinetic_energy(const pmsm_t *m)
{
    return 0.5 * m->p.j * m->x.wm * m->x.wm;
}
