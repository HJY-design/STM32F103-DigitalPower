#ifndef APP_H
#define APP_H
#include "board.h"
typedef struct { psu_t psu; psu_measurement_t measurement; board_stats_t board; } app_snapshot_t;
void app_init(bool board_ok);
void app_poll(void);
void app_snapshot(app_snapshot_t *out);
bool app_set_voltage(int32_t mv);
bool app_set_current(int32_t ma);
bool app_output(bool on);
bool app_input(bool on);
bool app_clear(void);
bool app_zero(void);
bool app_calibrate(const char *what, int32_t known_value);
#if PSU_BENCH_CURRENT_CAL
bool app_calibrate_input_gain(uint32_t q15);
#endif
bool app_save(void);
bool app_defaults(void);
uint8_t app_selected_parameter(void);
void app_select_parameter(void);
void app_toggle_display_page(void);
#endif
