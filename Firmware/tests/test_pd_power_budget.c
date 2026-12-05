#include "psu.h"
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf("FAIL line=%u\n", (unsigned)__LINE__); } } while (0)

static void ready(psu_t *p, psu_measurement_t *m)
{
    psu_init(p, true);
    memset(m, 0, sizeof(*m));
    p->state = PSU_RUNNING;
    p->requested_output = p->zero_ready = true;
    p->action.input_enable = p->action.pwm_enable = true;
    p->voltage_set_mv = p->soft_voltage_mv = 24000;
    p->current_set_ma = 3000;
    p->startup_limit_ma = 4000;
    p->ovp_ceiling_mv = 25200;
    p->command_mv = p->command_ramp_mv = 23000;
    p->cv_integral_q16 = -1500 * 65536;
    p->cc_integral_q16 = p->input_integral_q16 = 23000 * 65536;
    m->valid = true;
    m->vin_mv = 20000; m->vout_mv = 22000;
    m->iin_ma = 2500; m->vdda_mv = 3370;
    m->temperature_centic = 3000;
}

static void tick(psu_t *p, psu_measurement_t *m, unsigned n)
{
    m->sample_ms = 1000 + n;
    psu_tick(p, m, m->sample_ms, true, true, 0);
}

int main(void)
{
    psu_t p; psu_measurement_t m; unsigned i, pulse_cc = 0;
    ready(&p, &m);
    for (i = 0; i < 128; ++i) {
        m.iout_ma = i & 1U ? 2600 : 1200;
        tick(&p, &m, i);
        if (i >= 32 && p.cc_active) ++pulse_cc;
    }
    CHECK(!p.faults && p.effective_limit_ma == 2083);
    CHECK(p.budget_iout_q8 / 256 > 1800 && p.budget_iout_q8 / 256 < 2000);
    CHECK(pulse_cc == 0); /* 1.9A mean, below budget; each pulse also below user3A. */

    ready(&p, &m);
    p.current_set_ma = 1500; m.iout_ma = 2400;
    tick(&p, &m, 0);
    CHECK(p.cc_active && p.command_mv < 23000); /* User limit remains immediate. */

    ready(&p, &m);
    p.startup_limit_ma = 300; m.iout_ma = 800;
    tick(&p, &m, 0);
    CHECK(p.cc_active && p.effective_limit_ma == 302); /* Startup remains immediate. */

    ready(&p, &m);
    m.iout_ma = 2500;
    for (i = 0; i < 64; ++i) tick(&p, &m, i);
    CHECK(!p.faults && p.budget_iout_q8 / 256 > 2450 && p.cc_active);

    ready(&p, &m);
    m.iout_ma = 4600;
    tick(&p, &m, 0);
    CHECK((p.faults & PSU_F_OCP) && !p.action.pwm_enable);

    ready(&p, &m);
    p.budget_iout_q8 = 1800 * 256;
    psu_request_output(&p, false);
    tick(&p, &m, 0);
    CHECK(!p.budget_iout_q8 && !p.action.pwm_enable);
    printf("CHECKS=%u FAILURES=%u\n", checks, failures);
    return failures ? 1 : 0;
}
