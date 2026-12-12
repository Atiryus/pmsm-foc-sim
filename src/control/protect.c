#include "protect.h"

void protect_default_config(prot_config_t *c)
{
    c->ts            = 1e-4f;
    c->i_oc          = 10.4f;   /* 2.5 x rated peak of the 0.75 kW motor */
    c->v_ov          = 400.0f;
    c->v_uv          = 200.0f;
    c->v_ready       = 270.0f;
    c->i_rated       = 2.94f;
    c->ol_tau        = 77.0f;   /* 150 % trips after about 60 s        */
    c->ol_trip       = 1.21f;   /* 110 % continuous                    */
    c->brake_on      = 0;
    c->v_br_on       = 380.0f;
    c->v_br_off      = 370.0f;
    c->restart_mask  = (1 << FAULT_OC) | (1 << FAULT_UV);
    c->restart_delay = 0.1f;
    c->max_retries   = 3;
    c->retry_window  = 10.0f;
}

void protect_init(protect_t *p, const prot_config_t *c)
{
    p->c = *c;
    p->state = PR_CHARGING;
    p->fault = FAULT_NONE;
    p->t_fault = p->t_running = 0.0f;
    p->retries = 0;
    p->run_cmd = 0;
    p->theta = 0.0f;
    p->brake = 0;
    p->restart = 0;
    p->trips = 0;
}

void protect_run(protect_t *p, int on) { p->run_cmd = on; }

void protect_reset(protect_t *p)
{
    if (p->state == PR_LOCKOUT || p->state == PR_FAULT) {
        p->state = PR_READY;
        p->retries = 0;
        p->fault = FAULT_NONE;
    }
}

static void trip(protect_t *p, fault_t f)
{
    p->fault = f;
    p->t_fault = 0.0f;
    p->trips++;
    int may_restart = (p->c.restart_mask >> f) & 1;
    p->state = (may_restart && p->retries < p->c.max_retries) ? PR_FAULT : PR_LOCKOUT;
}

int protect_step(protect_t *p, float i_mag, float vdc)
{
    const prot_config_t *c = &p->c;
    p->restart = 0;

    /* brake chopper: hysteresis, whatever the state */
    if (c->brake_on) {
        if (vdc > c->v_br_on) p->brake = 1;
        else if (vdc < c->v_br_off) p->brake = 0;
    } else {
        p->brake = 0;
    }

    /* thermal image of the motor, also cooling while stopped */
    float x = i_mag / (1.41421356f * c->i_rated);
    p->theta += c->ts / c->ol_tau * (x * x - p->theta);

    switch (p->state) {
    case PR_CHARGING:
        if (vdc >= c->v_ready) p->state = PR_READY;
        return 0;

    case PR_READY:
        if (p->run_cmd && vdc >= c->v_ready) {
            p->state = PR_RUN;
            p->t_running = 0.0f;
            p->restart = 1;
        }
        return p->state == PR_RUN;

    case PR_RUN:
        if (!p->run_cmd) { p->state = PR_READY; return 0; }
        /* order: the fastest, most destructive first */
        if (i_mag > c->i_oc)         { trip(p, FAULT_OC); return 0; }
        if (vdc > c->v_ov)           { trip(p, FAULT_OV); return 0; }
        if (vdc < c->v_uv)           { trip(p, FAULT_UV); return 0; }
        if (p->theta > c->ol_trip)   { trip(p, FAULT_OL); return 0; }
        p->t_running += c->ts;
        if (p->t_running > c->retry_window) p->retries = 0;
        return 1;

    case PR_FAULT:
        p->t_fault += c->ts;
        if (!p->run_cmd) { p->state = PR_READY; p->retries = 0; return 0; }
        if (p->t_fault >= c->restart_delay && vdc >= c->v_ready) {
            p->retries++;
            p->state = PR_RUN;
            p->t_running = 0.0f;
            p->restart = 1;
            return 1;
        }
        return 0;

    case PR_LOCKOUT:
    default:
        p->t_fault += c->ts;
        return 0;
    }
}

const char *fault_name(fault_t f)
{
    switch (f) {
    case FAULT_OC: return "OC";
    case FAULT_OV: return "OV";
    case FAULT_UV: return "UV";
    case FAULT_OL: return "OL";
    default:       return "-";
    }
}
