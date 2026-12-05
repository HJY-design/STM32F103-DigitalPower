#include "keys.h"
#include "app.h"

/* KEY1选参数/长按切换主页与信息页；KEY2减；KEY3加；KEY4电压预设；KEY5开关/长按清故障。 */
static uint8_t stable, candidate;
static uint32_t changed_ms, press_ms[5], repeat_ms[5];
static bool long_fired[5];
static void short_press(unsigned k)
{
    app_snapshot_t s; app_snapshot(&s);
    if (k == 0U) app_select_parameter();
    if (k == 1U || k == 2U) {
        int sign = k == 1U ? -1 : 1;
        if (app_selected_parameter()) (void)app_set_current(s.psu.current_set_ma + sign * 50);
        else (void)app_set_voltage(s.psu.voltage_set_mv + sign * 100);
    }
    if (k == 3U) {
        static const int32_t preset[] = {5000,9000,12000,15000,20000,24000,30000};
        unsigned n;
        for (n = 0; n < sizeof(preset) / sizeof(preset[0]); ++n)
            if (preset[n] > s.psu.voltage_set_mv && preset[n] <= PSU_VOLTAGE_MAX_MV) break;
        /* 限定输出范围的目标跳过超出范围的预设，回到5V。 */
        (void)app_set_voltage(n == sizeof(preset) / sizeof(preset[0]) ? preset[0] : preset[n]);
    }
    if (k == 4U) (void)app_output(!s.psu.requested_output);
}
void keys_poll(uint32_t now, uint8_t pressed)
{
    unsigned i;
    if (pressed != candidate) { candidate = pressed; changed_ms = now; }
    if (now - changed_ms >= 25U && stable != candidate) {
        uint8_t old = stable; stable = candidate;
        for (i = 0; i < 5U; ++i) {
            uint8_t bit = (uint8_t)(1U << i);
            if ((stable & bit) && !(old & bit)) {
                press_ms[i] = repeat_ms[i] = now; long_fired[i] = false;
                if (i != 4U) short_press(i); /* 开启只在 KEY5 释放时触发 */
                else { app_snapshot_t s; app_snapshot(&s); if (s.psu.requested_output) { (void)app_output(false); long_fired[i] = true; } }
            }
            if (!(stable & bit) && (old & bit) && i == 4U && !long_fired[i]) short_press(i);
        }
    }
    for (i = 0; i < 5U; ++i) {
        if (!(stable & (1U << i))) continue;
        if (i == 0U && now - press_ms[i] >= 1500U && !long_fired[i]) {
            app_toggle_display_page(); long_fired[i] = true;
        }
        if (i == 4U && now - press_ms[i] >= 1500U && !long_fired[i]) {
            (void)app_clear(); long_fired[i] = true;
        }
        if ((i == 1U || i == 2U) && now - press_ms[i] >= 500U && now - repeat_ms[i] >= 100U) {
            short_press(i); repeat_ms[i] = now;
        }
    }
}
