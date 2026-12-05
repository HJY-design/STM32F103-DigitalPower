/* 启动/被动预充边界回归：编译实际psu.c，不模拟GPIO、Q5浪涌或SOA。
 * 配套1kΩ/1W跨Q5 S-D、C39=2.2µF接S-G；电压由测试显式给定。
 */
#include "psu.h"
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
    printf("FAIL line %u: %s\n", (unsigned)__LINE__, #x); } } while (0)
#define START_MS       100U
#define PG_READY_MS    (START_MS + PSU_PD_DEBOUNCE_MS)
#define Q5_ON_MS       (PG_READY_MS + PSU_PRECHARGE_MS)
#define VIN_CHECK_MS   (Q5_ON_MS + PSU_INPUT_SETTLE_MS)

static psu_measurement_t normal(void)
{
    psu_measurement_t m;
    memset(&m, 0, sizeof(m));
    m.valid = true; m.vdda_mv = 3338; m.temperature_centic = 2500;
    m.vin_mv = 19300; m.raw[1] = m.raw[3] = 2048;
    return m;
}
static void tick(psu_t *p, psu_measurement_t *m, uint32_t now,
                 bool pg, bool bkin, uint32_t faults)
{
    m->sample_ms = now;
    psu_tick(p, m, now, pg, bkin, faults);
}
static void off(const psu_t *p)
{
    CHECK(!p->action.input_enable && !p->action.bootstrap &&
          !p->action.pwm_enable && !p->action.synchronous);
}
static void prepare(psu_t *p, psu_measurement_t *m)
{
    uint32_t t;
    psu_init(p, PSU_ENABLE_CONTROL != 0); *m = normal();
    for (t = 0; t < PSU_ZERO_SAMPLES; ++t) tick(p, m, t, false, true, 0);
    CHECK(p->zero_ready); off(p);
}
static void request(psu_t *p, bool on)
{
    CHECK(PSU_ENABLE_CONTROL ? psu_request_output(p, on) : psu_request_input(p, on));
}
static void start(psu_t *p, psu_measurement_t *m, uint32_t at)
{
    prepare(p, m); request(p, true); tick(p, m, at, true, true, 0);
    CHECK(p->state == PSU_WAIT_PD); off(p);
}
static void precharging(psu_t *p, psu_measurement_t *m)
{
    start(p, m, START_MS);
    tick(p, m, PG_READY_MS, true, true, 0);
    CHECK(p->state == PSU_PRECHARGE); off(p);
    tick(p, m, PG_READY_MS + 1U, true, true, 0);
}
static void connected(psu_t *p, psu_measurement_t *m)
{
    precharging(p, m); tick(p, m, Q5_ON_MS, true, true, 0);
    CHECK(p->state == PSU_INPUT_SETTLE && p->action.input_enable);
    CHECK(!p->action.bootstrap && !p->action.pwm_enable);
}
static void test_default_off(void)
{
    psu_t p; psu_measurement_t m; uint32_t t;
    prepare(&p, &m);
    for (t = 100; t < 2000; ++t) { tick(&p, &m, t, true, true, 0); off(&p); }
    CHECK(p.state == PSU_OFF && !p.requested_input && !p.requested_output && !p.faults);
}
static void test_stage_boundaries(void)
{
    psu_t p; psu_measurement_t m;
    start(&p, &m, START_MS);
    tick(&p, &m, PG_READY_MS - 1U, true, true, 0); off(&p);
    CHECK(p.state == PSU_WAIT_PD);
    tick(&p, &m, PG_READY_MS, true, true, 0); off(&p);
    CHECK(p.state == PSU_PRECHARGE);
    tick(&p, &m, PG_READY_MS + 1U, true, true, 0); off(&p);
    tick(&p, &m, Q5_ON_MS - 1U, true, true, 0); off(&p);
    CHECK(p.state == PSU_PRECHARGE); /* VIN已到位也不得跳过2.5s。 */
    tick(&p, &m, Q5_ON_MS, true, true, 0);
    CHECK(p.action.input_enable && p.state == PSU_INPUT_SETTLE);
    CHECK(!p.action.bootstrap && !p.action.pwm_enable && !p.faults);
    m.vin_mv = 20000;
    tick(&p, &m, VIN_CHECK_MS - 1U, true, true, 0);
    CHECK(!p.action.bootstrap && !p.action.pwm_enable);
    tick(&p, &m, VIN_CHECK_MS, true, true, 0);
#if PSU_ENABLE_CONTROL
    CHECK(p.state == PSU_BOOTSTRAP && p.action.bootstrap && !p.action.pwm_enable);
    tick(&p, &m, VIN_CHECK_MS + PSU_BOOTSTRAP_MS - 1U, true, true, 0);
    CHECK(p.action.bootstrap && !p.action.pwm_enable);
    tick(&p, &m, VIN_CHECK_MS + PSU_BOOTSTRAP_MS, true, true, 0);
    CHECK(p.state == PSU_SOFTSTART && !p.action.bootstrap && p.action.pwm_enable);
#else
    tick(&p, &m, VIN_CHECK_MS + 10000U, true, true, 0);
    CHECK(p.state == PSU_INPUT_SETTLE && p.action.input_enable);
    CHECK(!p.action.bootstrap && !p.action.pwm_enable);
#endif
    CHECK(!p.faults);
}
static void test_old_pg_and_restart(void)
{
    psu_t p; psu_measurement_t m; uint32_t ready, opened, restart;
    prepare(&p, &m);
    tick(&p, &m, 100U, true, true, 0); tick(&p, &m, 2000U, true, true, 0);
    request(&p, true); tick(&p, &m, 2001U, true, true, 0); off(&p);
    ready = 2001U + PSU_PD_DEBOUNCE_MS;
    tick(&p, &m, ready - 1U, true, true, 0); off(&p);
    tick(&p, &m, ready, true, true, 0); off(&p);
    CHECK(p.state == PSU_PRECHARGE);
    tick(&p, &m, ready + 1U, true, true, 0);
    opened = ready + PSU_PRECHARGE_MS;
    tick(&p, &m, opened, true, true, 0); CHECK(p.action.input_enable);
    request(&p, false); off(&p); CHECK(p.state == PSU_OFF);
    request(&p, true); restart = opened + 1U;
    tick(&p, &m, restart, true, true, 0); off(&p);
    ready = restart + PSU_PD_DEBOUNCE_MS;
    tick(&p, &m, ready, true, true, 0); off(&p);
    tick(&p, &m, ready + 1U, true, true, 0);
    tick(&p, &m, ready + PSU_PRECHARGE_MS - 1U, true, true, 0); off(&p);
    tick(&p, &m, ready + PSU_PRECHARGE_MS, true, true, 0);
    CHECK(p.action.input_enable && !p.faults);
}
static void test_pg_loss_and_latching(void)
{
    psu_t p; psu_measurement_t m; uint32_t ready, opened;
    start(&p, &m, START_MS);
    tick(&p, &m, PG_READY_MS - 1U, false, true, 0); off(&p);
    tick(&p, &m, 500U, true, true, 0); off(&p);
    ready = 500U + PSU_PD_DEBOUNCE_MS;
    tick(&p, &m, ready - 1U, true, true, 0); off(&p);
    tick(&p, &m, ready, true, true, 0); CHECK(p.state == PSU_PRECHARGE);
    tick(&p, &m, ready + 1U, true, true, 0);
    tick(&p, &m, ready + 1000U, false, true, 0);
    CHECK(p.state == PSU_WAIT_PD && !p.faults); off(&p);
    tick(&p, &m, ready + 1050U, true, true, 0);
    ready += 1050U + PSU_PD_DEBOUNCE_MS;
    tick(&p, &m, ready, true, true, 0); CHECK(p.state == PSU_PRECHARGE);
    tick(&p, &m, ready + 1U, true, true, 0);
    opened = ready + PSU_PRECHARGE_MS;
    tick(&p, &m, opened - 1U, true, true, 0); off(&p);
    tick(&p, &m, opened, true, true, 0); CHECK(p.action.input_enable);
    tick(&p, &m, opened + 1U, false, true, 0); CHECK(p.faults & PSU_F_PD); off(&p);
    tick(&p, &m, opened + 500U, true, true, 0);
    CHECK(p.state == PSU_FAULT && !p.requested_output && !p.requested_input); off(&p);
    CHECK(psu_clear_fault(&p, &m, true, true));
    tick(&p, &m, opened + 501U, true, true, 0); CHECK(p.state == PSU_OFF); off(&p);
}
static void test_precharge_voltage(void)
{
    static const int32_t low[] = {0, 5000, 9000, 15000, PSU_PRECHARGE_VIN_MIN_MV - 1};
    psu_t p; psu_measurement_t m; unsigned i;
    for (i = 0; i < sizeof(low) / sizeof(low[0]); ++i) {
        precharging(&p, &m); m.vin_mv = low[i];
        tick(&p, &m, Q5_ON_MS, true, true, 0); off(&p); CHECK(!p.faults);
        tick(&p, &m, PG_READY_MS + PSU_PRECHARGE_TIMEOUT_MS - 1U, true, true, 0);
        off(&p); CHECK(!p.faults);
        tick(&p, &m, PG_READY_MS + PSU_PRECHARGE_TIMEOUT_MS, true, true, 0);
        CHECK(p.faults & PSU_F_PRECHARGE); off(&p);
        CHECK(strcmp(psu_fault_name(p.faults), "PRECHARGE") == 0);
    }
    precharging(&p, &m); m.vin_mv = PSU_INPUT_MAX_MV + 1;
    tick(&p, &m, PG_READY_MS + 2U, true, true, 0); CHECK(p.faults & PSU_F_INPUT); off(&p);
    /* 19V源经过1k/29k静态负载约18.37V，须允许预充通过再查接通电压。 */
    precharging(&p, &m); m.vin_mv = 18367;
    tick(&p, &m, PG_READY_MS + 2U, true, true, 0);
    tick(&p, &m, Q5_ON_MS, true, true, 0); CHECK(p.action.input_enable);
    m.vin_mv = 19000; tick(&p, &m, VIN_CHECK_MS, true, true, 0); CHECK(!p.faults);
}
static void test_precharge_stability(void)
{
    psu_t p; psu_measurement_t m;
    precharging(&p, &m); m.vin_mv = 15000;
    tick(&p, &m, PG_READY_MS + 2U, true, true, 0);
    m.vin_mv = PSU_PRECHARGE_VIN_MIN_MV;
    tick(&p, &m, Q5_ON_MS - 10U, true, true, 0);
    tick(&p, &m, Q5_ON_MS, true, true, 0); off(&p); /* 仅稳定10ms。 */
    m.vin_mv = PSU_PRECHARGE_VIN_MIN_MV - 1;
    tick(&p, &m, Q5_ON_MS + 10U, true, true, 0); off(&p);
    m.vin_mv = PSU_PRECHARGE_VIN_MIN_MV;
    tick(&p, &m, Q5_ON_MS + 20U, true, true, 0); off(&p);
    tick(&p, &m, Q5_ON_MS + 20U + PSU_PRECHARGE_STABLE_MS - 1U, true, true, 0); off(&p);
    tick(&p, &m, Q5_ON_MS + 20U + PSU_PRECHARGE_STABLE_MS, true, true, 0);
    CHECK(p.action.input_enable && !p.faults);
}
static void test_post_connect_voltage(void)
{
    static const int32_t bad[] = {0, 5000, 9000, 15000, PSU_INPUT_MIN_MV - 1};
    psu_t p; psu_measurement_t m; unsigned i;
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        connected(&p, &m); m.vin_mv = bad[i];
        tick(&p, &m, VIN_CHECK_MS, true, true, 0); CHECK(p.faults & PSU_F_INPUT); off(&p);
    }
    connected(&p, &m); m.vin_mv = PSU_INPUT_MAX_MV + 1;
    tick(&p, &m, Q5_ON_MS + 1U, true, true, 0); CHECK(p.faults & PSU_F_INPUT); off(&p);
#if PSU_ENABLE_CONTROL
    connected(&p, &m); m.vin_mv = 20000;
    tick(&p, &m, VIN_CHECK_MS, true, true, 0); CHECK(p.action.bootstrap);
    m.vin_mv = PSU_INPUT_MIN_MV - 1;
    tick(&p, &m, VIN_CHECK_MS + 1U, true, true, 0); CHECK(p.faults & PSU_F_INPUT); off(&p);
#endif
}
static void test_interruptions(void)
{
    psu_t p; psu_measurement_t m; unsigned phase, fault;
    for (phase = 0; phase < 4; ++phase) {
#if !PSU_ENABLE_CONTROL
        if (phase == 3) continue;
#endif
        for (fault = 0; fault < 7; ++fault) {
            uint32_t now = START_MS;
            if (phase == 0) start(&p, &m, START_MS);
            else if (phase == 1) { precharging(&p, &m); now = PG_READY_MS + 1U; }
            else { connected(&p, &m); now = Q5_ON_MS; }
            if (phase == 3) {
                now = VIN_CHECK_MS; m.vin_mv = 20000;
                tick(&p, &m, now, true, true, 0); CHECK(p.action.bootstrap);
            }
            ++now;
            if (fault == 0) {
                request(&p, false); off(&p);
                tick(&p, &m, now, true, true, 0); CHECK(p.state == PSU_OFF);
            } else if (fault == 1) {
                tick(&p, &m, now, true, false, 0); CHECK(p.faults & PSU_F_BKIN);
            } else if (fault == 2) {
                m.valid = false; tick(&p, &m, now, true, true, 0); CHECK(p.faults & PSU_F_ADC);
            } else if (fault == 3) {
                m.sample_ms = now - PSU_ADC_STALE_MS - 1U;
                psu_tick(&p, &m, now, true, true, 0); CHECK(p.faults & PSU_F_ADC);
            } else if (fault == 4) {
                m.temperature_centic = PSU_OTP_CENTIC;
                tick(&p, &m, now, true, true, 0); CHECK(p.faults & PSU_F_OTP);
            } else if (fault == 5) {
                m.vout_mv = PSU_OVP_ABSOLUTE_MV + 1;
                tick(&p, &m, now, true, true, 0); CHECK(p.faults & PSU_F_OVP);
            } else {
                tick(&p, &m, now, true, true, PSU_F_TIMING); CHECK(p.faults & PSU_F_TIMING);
            }
            off(&p);
        }
    }
}
static void test_wraparound(void)
{
    psu_t p; psu_measurement_t m;
    const uint32_t at = 0xFFFFF800UL;
    const uint32_t ready = at + PSU_PD_DEBOUNCE_MS;
    const uint32_t opened = ready + PSU_PRECHARGE_MS;
    start(&p, &m, at);
    tick(&p, &m, ready, true, true, 0); CHECK(p.state == PSU_PRECHARGE); off(&p);
    tick(&p, &m, ready + 1U, true, true, 0);
    tick(&p, &m, opened - 1U, true, true, 0); off(&p);
    tick(&p, &m, opened, true, true, 0); CHECK(p.action.input_enable && !p.faults);
    m.vin_mv = 20000; tick(&p, &m, opened + PSU_INPUT_SETTLE_MS, true, true, 0);
    CHECK(!p.faults);
#if PSU_ENABLE_CONTROL
    CHECK(p.action.bootstrap);
#else
    CHECK(!p.action.pwm_enable && !p.action.bootstrap);
#endif
}
int main(void)
{
    test_default_off(); test_stage_boundaries(); test_old_pg_and_restart();
    test_pg_loss_and_latching(); test_precharge_voltage(); test_precharge_stability();
    test_post_connect_voltage(); test_interruptions(); test_wraparound();
    printf("STARTUP control=%u maxpower=%u wait_ms=%u settle_ms=%u\n",
           (unsigned)PSU_ENABLE_CONTROL, (unsigned)PSU_MAX_POWER,
           (unsigned)PSU_PD_DEBOUNCE_MS, (unsigned)PSU_INPUT_SETTLE_MS);
    printf("PRECHARGE wait_ms=%u stable_ms=%u timeout_ms=%u threshold_mv=%u\n",
           (unsigned)PSU_PRECHARGE_MS, (unsigned)PSU_PRECHARGE_STABLE_MS,
           (unsigned)PSU_PRECHARGE_TIMEOUT_MS, (unsigned)PSU_PRECHARGE_VIN_MIN_MV);
    printf("CHECKS=%u FAILURES=%u\n", checks, failures);
    return failures ? 1 : 0;
}
