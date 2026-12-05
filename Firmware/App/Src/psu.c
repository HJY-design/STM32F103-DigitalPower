#include "psu.h"
#include "measurement.h"
#include "power.h"
#include "fast_div.h"
#include <string.h>

static int32_t clamp32(int32_t x, int32_t lo, int32_t hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}
static int32_t maximum(int32_t a, int32_t b) { return a > b ? a : b; }
static int32_t clamp64(int64_t x, int32_t lo, int32_t hi)
{
    return x < lo ? lo : (x > hi ? hi : (int32_t)x);
}

#if PSU_PD_SUPPLY
static void pd_power_budget(psu_t *p, int32_t vin, bool active)
{
    /* 按Q5后实测VIN选择预算，不宣称读取了PD合同。高档上升加250mV
     * 回差；输入掉压立即降档，防止分界附近噪声反复放大功率。
     * 预算还受保守源电流假设约束，不把输入电压当作合同电流。
     */
    static const int32_t floor_mv[] = {6500, 8000, 10500, 14000, 17500};
    static const int32_t output_mw[] = {8000, 15000, 25000, 35000, PSU_PD_TOP_OUTPUT_MW};
    static const int32_t input_mw[] = {12000, 20000, 32000, 45000, PSU_PD_TOP_INPUT_MW};
    unsigned tier = 0;
    int32_t source_mw, output_ceiling;
    while (tier < 4U && vin >= floor_mv[tier + 1U]) ++tier;
    if (!active || tier <= p->power_tier || vin >= floor_mv[tier] + 250)
        p->power_tier = (uint8_t)tier;
    p->output_budget_mw = output_mw[p->power_tier];
    source_mw = vin > 0 ? vin * PSU_PD_SOURCE_CURRENT_MA / 1000 : 0;
    if (source_mw > PSU_PD_SOURCE_CAP_MW) source_mw = PSU_PD_SOURCE_CAP_MW;
    source_mw = maximum(source_mw - PSU_PD_SOURCE_RESERVE_MW, 0);
    p->input_budget_mw = source_mw < input_mw[p->power_tier] ? source_mw : input_mw[p->power_tier];
    output_ceiling = maximum(p->input_budget_mw - PSU_PD_INPUT_HEADROOM_MW, 0) * 920 / 1000;
    if (p->output_budget_mw > output_ceiling) p->output_budget_mw = output_ceiling;
}
#endif

void psu_init(psu_t *p, bool control_build)
{
    memset(p, 0, sizeof(*p));
    p->state = PSU_OFF;
    p->control_build = control_build;
    p->voltage_set_mv = PSU_DEFAULT_VOLTAGE_MV;
    p->current_set_ma = PSU_DEFAULT_CURRENT_MA;
    p->ovp_ceiling_mv = PSU_DEFAULT_VOLTAGE_MV + PSU_OVP_MARGIN_MV;
    measurement_defaults(&p->cal);
}

void psu_latch_fault(psu_t *p, uint32_t reason)
{
    p->faults |= reason;
    p->state = PSU_FAULT;
    p->requested_output = p->requested_input = false;
    memset(&p->action, 0, sizeof(p->action));
    p->cv_integral_q16 = p->cc_integral_q16 = 0;
    p->input_integral_q16 = 0;
    p->sync_good_ticks = 0;
    p->precharge_voltage_good = false;
#if PSU_PD_SUPPLY
    p->command_ramp_mv = 0;
    p->budget_iout_q8 = 0;
    p->input_limited = false;
    p->recovery_track_ticks = 0;
    p->recovery_fixed_mv = 0;
    p->recovery_bias_valid = false;
    p->recovery_learn_ticks = 0;
#endif
#if PSU_BENCH_MODE
    p->bench_active = false;
#endif
}
void psu_rectifier_feedback(psu_t *p, bool actual, bool allowed)
{
    p->synchronous_actual = actual; p->synchronous_allowed = allowed;
}

bool psu_set_voltage(psu_t *p, int32_t mv, int32_t measured)
{
    if (mv < PSU_VOLTAGE_MIN_MV || mv > PSU_VOLTAGE_MAX_MV) return false;
#if PSU_PD_SUPPLY
    if (mv != p->voltage_set_mv) {
        p->recovery_bias_valid = false;
        p->recovery_learn_ticks = 0;
        p->recovery_fixed_mv = 0;
    }
#endif
    p->voltage_set_mv = mv;
    /* 向下调压时电容仍有残压，不能误判为新的调节过冲。 */
    p->ovp_ceiling_mv = maximum(mv, measured) + PSU_OVP_MARGIN_MV;
    return true;
}

bool psu_set_current(psu_t *p, int32_t ma)
{
    if (ma < PSU_CURRENT_MIN_MA || ma > PSU_CURRENT_MAX_MA) return false;
    p->current_set_ma = ma;
    return true;
}

bool psu_request_output(psu_t *p, bool on)
{
    if (on && (!p->control_build || p->faults)) return false;
    p->requested_output = on;
    if (!on) {
        p->requested_input = false;
#if PSU_BENCH_MODE
        p->bench_active = false;
#endif
        p->precharge_voltage_good = false;
        memset(&p->action, 0, sizeof(p->action));
        if (!p->faults) p->state = PSU_OFF;
    }
    return true;
}

bool psu_request_input(psu_t *p, bool on)
{
    /* 检查版和独立Bench版提供“只开Q5”，不自举、不启主PWM。 */
#if PSU_BENCH_MODE
    if (on && (p->faults || p->requested_output)) return false;
#else
    if (p->control_build || (on && p->faults)) return false;
#endif
    p->requested_input = on;
    if (!on) {
#if PSU_BENCH_MODE
        p->requested_output = false;
        p->bench_active = false;
#endif
        memset(&p->action, 0, sizeof(p->action));
        p->precharge_voltage_good = false;
        if (!p->faults) p->state = PSU_OFF; /* 同一控制周期内关/开也重新等待 */
    }
    return true;
}

bool psu_clear_fault(psu_t *p, const psu_measurement_t *m,
                     bool pg_good, bool bkin_good)
{
    if (!p->faults || !pg_good || !bkin_good || !m->valid ||
        m->temperature_centic >= PSU_OTP_RELEASE_CENTIC ||
        (p->faults & (PSU_F_CLOCK | PSU_F_TIMING))) return false;
    p->faults = 0;
    p->state = PSU_OFF;
    p->precharge_voltage_good = false;
    p->requested_output = p->requested_input = false;
    memset(&p->action, 0, sizeof(p->action));
#if PSU_BENCH_MODE
    memset(&p->fault_snapshot, 0, sizeof(p->fault_snapshot));
#endif
    return true;
}

static void zero_collect(psu_t *p, const psu_measurement_t *m)
{
    if (p->zero_ready || !m->valid) return;
    if (m->raw[1] < 1800 || m->raw[1] > 2300 ||
        m->raw[3] < 1800 || m->raw[3] > 2300) {
        p->zero_count = p->zero_out_sum = p->zero_in_sum = 0;
        return;
    }
    p->zero_out_sum += m->raw[1];
    p->zero_in_sum += m->raw[3];
    if (++p->zero_count == PSU_ZERO_SAMPLES) {
        p->cal.zero_iout = p->zero_out_sum / PSU_ZERO_SAMPLES;
        p->cal.zero_iin = p->zero_in_sum / PSU_ZERO_SAMPLES;
        p->zero_ready = true;
    }
}

static void regulate(psu_t *p, const psu_measurement_t *m)
{
    int32_t ev, ei, cv, cc, command, cv_i, cc_i;
    int32_t voltage_for_power = maximum(maximum(p->voltage_set_mv, m->vout_mv), 2000);
    int32_t power_limit = PSU_OUTPUT_LIMIT_MW * 1000L / voltage_for_power;
    int32_t ff_limit = PSU_VOLTAGE_MAX_MV + 1000;
    int32_t ovp_floor = p->voltage_set_mv + PSU_OVP_MARGIN_MV;
    int32_t ramp_step = PSU_SOFTSTART_MV_PER_MS;
#if PSU_PD_SUPPLY
    bool cv_slew_limited = false;
    int32_t instantaneous_limit_ma;
#endif
#if PSU_PD_SUPPLY
    power_limit = p->output_budget_mw * 1000L / voltage_for_power;
#endif
#if PSU_MAX_POWER
    power_limits_t limits;
    int32_t input_error, input_i, input_command, input_limit_ma;
    bool model_limited = false;
    /* 预算按设定/实测较高值保留。升压爬升时不能在低VOUT先放入较大电流，
     * 到目标电压附近再骤减限流；CC时限值仍对应当前电压设定。
     */
    power_limits(m->vin_mv, voltage_for_power, p->command_mv,
                  m->vdda_mv, m->temperature_centic, &limits);
    power_limit = limits.output_ma;
    p->input_budget_mw = limits.input_mw;
    p->output_budget_mw = limits.output_mw;
    p->peak_limit_ma = limits.peak_ma;
    p->ripple_peak_ma = limits.ripple_high_ma;
    p->soft_fraction = (uint16_t)(p->soft_fraction + PSU_SOFTSTART_MV_PER_MS);
    ramp_step = p->soft_fraction / (PSU_CONTROL_HZ / 1000U);
    p->soft_fraction = (uint16_t)(p->soft_fraction % (PSU_CONTROL_HZ / 1000U));
#endif
    p->effective_limit_ma = p->current_set_ma < power_limit ? p->current_set_ma : power_limit;
#if PSU_MAX_POWER || PSU_BENCH_12V
    /* 高电流设定不能在启动时一步全部投入。先300mA建立电压，随后渐增。
     * 低阻负载会在CC下随限流爬升，设置值与实际限流在status中分别显示。
     */
    if (p->state == PSU_RUNNING) {
        p->current_fraction = (uint16_t)(p->current_fraction + PSU_CURRENT_RAMP_MA_PER_MS);
        p->startup_limit_ma += p->current_fraction / (PSU_CONTROL_HZ / 1000U);
        p->current_fraction = (uint16_t)(p->current_fraction % (PSU_CONTROL_HZ / 1000U));
        if (p->startup_limit_ma > PSU_CURRENT_MAX_MA) p->startup_limit_ma = PSU_CURRENT_MAX_MA;
    }
    if (p->effective_limit_ma > p->startup_limit_ma) p->effective_limit_ma = p->startup_limit_ma;
#endif
    if (p->soft_voltage_mv < p->voltage_set_mv)
        p->soft_voltage_mv = clamp32(p->soft_voltage_mv + ramp_step,
                                     0, p->voltage_set_mv);
    else if (p->soft_voltage_mv > p->voltage_set_mv)
        p->soft_voltage_mv = maximum(p->soft_voltage_mv - ramp_step,
                                     p->voltage_set_mv);

    ev = p->soft_voltage_mv - m->vout_mv;
#if PSU_PD_SUPPLY
    /* 用户限流和启动额度仍使用原短时采样；功率预算用稍长的电流均值。
     * 不能把脉动负载的每次电流高点都当作持续满功率，否则会反复切CC、
     * 回算CV积分，平均功率还未到预算便长期欠压。输入环及ADC快保护不变。 */
    instantaneous_limit_ma = p->current_set_ma < p->startup_limit_ma ?
                             p->current_set_ma : p->startup_limit_ma;
    p->budget_iout_q8 += (maximum(m->iout_ma, 0) * 256 - p->budget_iout_q8) /
                         PSU_PD_POWER_CURRENT_FILTER_DIV;
    ei = power_limit - p->budget_iout_q8 / 256;
    if (ei > instantaneous_limit_ma - m->iout_ma)
        ei = instantaneous_limit_ma - m->iout_ma;
#else
    ei = p->effective_limit_ma - m->iout_ma;
#endif
#if PSU_PD_SUPPLY
    /* 仅在已建立的CV工作点估计指令偏置，不写入校准Flash。小幅电压抑制
     * 后可沿用实测工作点，避免把固定二极管压降误当实际所需的补偿。
     * 新设定、输入明显变化、关断及故障均重新学习。 */
    if (p->recovery_bias_valid &&
        (m->vin_mv > p->recovery_bias_vin_mv + 500 || m->vin_mv < p->recovery_bias_vin_mv - 500)) {
        p->recovery_bias_valid = false;
        p->recovery_learn_ticks = 0;
    }
    if (p->state == PSU_RUNNING && p->soft_voltage_mv == p->voltage_set_mv &&
        ev >= -PSU_REGULATION_GUARD_MV / 2 && ev <= 100 &&
        !p->voltage_inhibited && !p->current_inhibited && !p->cc_active &&
        !p->input_limited && !p->recovery_track_ticks &&
        m->iout_ma < p->effective_limit_ma) {
        int32_t bias = clamp32(p->command_ramp_mv - m->vout_mv, 0, PSU_PD_RECOVERY_BIAS_MAX_MV);
        if (!p->recovery_learn_ticks) p->recovery_bias_mv = bias;
        else p->recovery_bias_mv += (bias - p->recovery_bias_mv) / 16;
        p->recovery_bias_vin_mv = m->vin_mv;
        if (p->recovery_learn_ticks < PSU_PD_RECOVERY_LEARN_TICKS) ++p->recovery_learn_ticks;
        if (p->recovery_learn_ticks == PSU_PD_RECOVERY_LEARN_TICKS) p->recovery_bias_valid = true;
    } else p->recovery_learn_ticks = 0;
    if (p->voltage_inhibited || p->current_inhibited ||
        m->vout_mv > p->voltage_set_mv + PSU_REGULATION_GUARD_MV / 2)
        p->recovery_track_ticks = PSU_PD_RECOVERY_TRACK_TICKS;
    if (p->current_inhibited) {
        int32_t tracked_cv;
        p->recovery_fixed_mv = 0;
        p->command_ramp_mv = maximum(p->command_ramp_mv - PSU_PD_CURRENT_FOLDBACK_MV, 0);
        tracked_cv = clamp64(((int64_t)p->command_ramp_mv - p->soft_voltage_mv -
            ev * PSU_CV_KP_Q10 / 1024) * 65536L, -ff_limit * 65536L, ff_limit * 65536L);
        if (p->cv_integral_q16 > tracked_cv) p->cv_integral_q16 = tracked_cv;
        if (p->cc_integral_q16 > p->command_ramp_mv * 65536L)
            p->cc_integral_q16 = p->command_ramp_mv * 65536L;
        if (p->input_integral_q16 > p->command_ramp_mv * 65536L)
            p->input_integral_q16 = p->command_ramp_mv * 65536L;
        if (p->current_foldback_ticks != 0xffffffffUL) ++p->current_foldback_ticks;
    }
    if (p->voltage_inhibited || m->vout_mv > p->voltage_set_mv + PSU_REGULATION_GUARD_MV / 2) {
        int32_t forward_ma = maximum(m->iout_ma, 0);
        int32_t anchor = m->vout_mv < p->soft_voltage_mv ? m->vout_mv : p->soft_voltage_mv;
        int32_t recovery = clamp32(anchor + PSU_RECTIFIER_ENTRY_DROP_MV +
            PSU_DEAD_PATH_FEEDFORWARD_MV + forward_ma * PSU_MODEL_PATH_MOHM / 1000, 0, ff_limit);
        int32_t tracked_cv;
        p->recovery_fixed_mv = 0;
        if (p->recovery_bias_valid && !p->current_inhibited && !p->cc_active && !p->input_limited &&
            m->vout_mv >= p->voltage_set_mv - PSU_PD_RECOVERY_SMALL_MV &&
            m->vout_mv <= p->voltage_set_mv + PSU_PD_RECOVERY_SMALL_MV) {
            recovery = maximum(recovery, anchor + p->recovery_bias_mv);
            p->recovery_fixed_mv = recovery < p->command_ramp_mv ? recovery : p->command_ramp_mv;
        }
        /* 只在过压抑制后下调旧工作点；正常欠流时不持续套用压降模型。
         * 恢复参考与实际零脉冲指令分开，升压恢复也不从VIN以下爬一遍。 */
        if (p->command_ramp_mv > recovery) p->command_ramp_mv = recovery;
        tracked_cv = clamp64(((int64_t)p->command_ramp_mv - p->soft_voltage_mv -
            ev * PSU_CV_KP_Q10 / 1024) * 65536L, -ff_limit * 65536L, ff_limit * 65536L);
        if (p->cv_integral_q16 > tracked_cv) p->cv_integral_q16 = tracked_cv;
        if (p->cc_integral_q16 > p->command_ramp_mv * 65536L)
            p->cc_integral_q16 = p->command_ramp_mv * 65536L;
        if (p->input_integral_q16 > p->command_ramp_mv * 65536L)
            p->input_integral_q16 = p->command_ramp_mv * 65536L;
        if (p->voltage_recovery_ticks != 0xffffffffUL) ++p->voltage_recovery_ticks;
    }
#endif
    /* 卸载抑制以最终目标为界，避免干扰升压软启动。
     * 暂停送能时冻结两个积分，保持卸载前的合理工作点。
     * 不把升压控制指令回算到零，否则会跨越很大的 VIN 无效区。
     */
    if (m->vout_mv + PSU_OVP_MARGIN_MV < p->ovp_ceiling_mv)
        p->ovp_ceiling_mv = maximum(ovp_floor, m->vout_mv + PSU_OVP_MARGIN_MV);
#if PSU_PD_SUPPLY
    if (m->vout_mv > p->voltage_set_mv + PSU_PD_FULL_PAUSE_MARGIN_MV) {
#else
    if (m->vout_mv > p->voltage_set_mv + PSU_REGULATION_GUARD_MV / 2) {
#endif
        p->command_mv = 0;
        p->action.synchronous = false;
        p->sync_good_ticks = 0;
        p->action.pwm_enable = psu_make_pwm(0, m->vin_mv, &p->action.pwm);
        return;
    }

    cv_i = clamp64((int64_t)p->cv_integral_q16 + (int64_t)ev * PSU_CV_KI_Q16,
                   -ff_limit * 65536L, ff_limit * 65536L);
    cc_i = clamp64((int64_t)p->cc_integral_q16 + (int64_t)ei * PSU_CC_KI_Q16,
                   0, ff_limit * 65536L);
    cv = p->soft_voltage_mv + ev * PSU_CV_KP_Q10 / 1024 + cv_i / 65536;
    cc = cc_i / 65536 + ei * PSU_CC_KP_Q10 / 1024;
    command = clamp32(cv < cc ? cv : cc, 0, ff_limit);
    p->cc_active = cc < cv;
#if PSU_BENCH_12V
    {
        /* 电机等变化负载下，不让1ms外环误差一次变成很大的电感压差。
         * 沿用二极管续流的估算补偿；这不是电感峰值电流保护，BKIN/OVP保留。
         * 后面的积分跟踪使用削减后的command，避免旧的大指令反复重新送能。 */
        int32_t forward_ma = m->iout_ma > 0 ? m->iout_ma : 0;
        int32_t ceiling = m->vout_mv + PSU_RECTIFIER_ENTRY_DROP_MV +
            PSU_DEAD_PATH_FEEDFORWARD_MV + forward_ma * PSU_MODEL_PATH_MOHM / 1000 +
            ei * PSU_CURRENT_CEILING_KP_Q10 / 1024;
        /* 该参考压降并非精确的电源模型。稳态欠流时继续按它回算积分，
         * 会把CV/CC都锁在错误工作点（实板1A设定约0.7A）。
         * 启动及明显超流时仍保留抑制，正常运行交还CV/CC闭环。 */
        if ((p->state == PSU_SOFTSTART || m->iout_ma >
#if PSU_PD_SUPPLY
             instantaneous_limit_ma
#else
             p->effective_limit_ma
#endif
             + 100) &&
            command > ceiling) command = clamp32(ceiling, 0, ff_limit);
    }
#endif
#if PSU_PD_SUPPLY
    if (p->recovery_track_ticks) {
        int32_t recovery_ceiling = m->vout_mv + PSU_RECTIFIER_ENTRY_DROP_MV +
            PSU_DEAD_PATH_FEEDFORWARD_MV + maximum(m->iout_ma, 0) * PSU_MODEL_PATH_MOHM / 1000;
        /* 小扰动只在事件发生时下调一次。后续数ms冻结这个参考，不能随着
         * 电容放电把参考连续向下拉。深跌落、CC/输入限流或电流抑制仍使用
         * 原来的逐周期保守跟踪，避免把旧大指令释放到新的负载工作点。 */
        if (p->recovery_fixed_mv && !p->current_inhibited && !p->cc_active && !p->input_limited &&
            m->vout_mv >= p->voltage_set_mv - PSU_PD_RECOVERY_SAG_MV)
            recovery_ceiling = p->recovery_fixed_mv;
        else p->recovery_fixed_mv = 0;
        /* 暂停后电感可能已退磁，VOUT也可能在1ms内下落。只限制旧指令的
         * 上升速度仍会把旧的大电感压差重新投入。短暂跟踪最新工作点，
         * 再交还CV/CC，避免把不准确的压降模型永久变成稳态天花板。 */
        if (command > recovery_ceiling) command = clamp32(recovery_ceiling, 0, ff_limit);
        if (p->command_ramp_mv > command) p->command_ramp_mv = command;
        --p->recovery_track_ticks;
    }
    {
        int32_t input_limit = maximum(p->input_budget_mw - PSU_PD_INPUT_HEADROOM_MW, 0) * 1000 / m->vin_mv;
        int32_t input_error = input_limit - m->iin_ma;
        int32_t input_i = clamp64((int64_t)p->input_integral_q16 + (int64_t)input_error * PSU_PD_INPUT_KI_Q16,
                                 0, ff_limit * 65536L);
        int32_t input_command = input_i / 65536 + input_error * PSU_PD_INPUT_KP_Q10 / 1024;
        p->input_limited = input_command < command;
        if (p->input_limited) command = clamp32(input_command, 0, ff_limit);
        p->input_integral_q16 = p->input_limited ? input_i : command * 65536L;
    }
#endif
#if PSU_MAX_POWER
    /* 输入环使用真实平均输入电流，效率假设偏乐观时仍能逐步减少送能。
     * 剩余硬件保护为独立 BKIN；平均环不能保护每一条电感续流路径。
     */
    input_limit_ma = (p->input_budget_mw - PSU_INPUT_LOOP_HEADROOM_MW) * 1000 / m->vin_mv;
    if (input_limit_ma < 0) input_limit_ma = 0;
    input_error = input_limit_ma - m->iin_ma;
    input_i = clamp64((int64_t)p->input_integral_q16 + (int64_t)input_error * PSU_INPUT_KI_Q16,
                       0, ff_limit * 65536L);
    input_command = input_i / 65536 + input_error * PSU_INPUT_KP_Q10 / 1024;
    p->input_limited = input_command < command;
    if (p->input_limited) command = clamp32(input_command, 0, ff_limit);
    p->input_integral_q16 = p->input_limited ? input_i : command * 65536L;
    {
        int32_t delivered = limits.delivery_ticks ? limits.delivery_ticks : PSU_PWM_TICKS;
        int32_t mean_inductor = m->iout_ma > 0 ?
            (int32_t)psu_div_s64((int64_t)m->iout_ma * PSU_PWM_TICKS, (uint32_t)delivered) : 0;
        int32_t current_ceiling = m->vout_mv + PSU_DEAD_PATH_FEEDFORWARD_MV +
            (p->synchronous_actual ? 0 : PSU_RECTIFIER_ENTRY_DROP_MV) +
            mean_inductor * PSU_MODEL_PATH_MOHM / 1000 +
            ei * PSU_CURRENT_CEILING_KP_Q10 / 1024;
        /* 大设定误差不能变成持续数百us的大电感压差。这个估算天花板
         * 使用实际VOUT和已知导通状态，待实板校正压降/路径电阻。
         * 比较器仍负责独立故障关断，估算不能代替每周期测量电感电流。
         */
        if ((!p->synchronous_actual || p->state == PSU_SOFTSTART || m->iout_ma > p->effective_limit_ma + 100) &&
            command > current_ceiling) {
            command = clamp32(current_ceiling, 0, ff_limit); model_limited = true;
        }
    }
#endif
    /* 12V实板在解除估算天花板后，启动曾触发BKIN。限制每ms增加的
     * 等效指令，下面的积分跟踪仍使用最终指令，避免累积后突然释放。
     */
#if PSU_PD_SUPPLY
    if (command > p->command_ramp_mv + PSU_COMMAND_RISE_MV_PER_MS) {
        cv_slew_limited = !p->cc_active && !p->input_limited && command == cv;
        command = p->command_ramp_mv + PSU_COMMAND_RISE_MV_PER_MS;
    }
#elif PSU_BENCH_12V
    if (p->command_mv > 0 && command > p->command_mv + PSU_COMMAND_RISE_MV_PER_MS)
        command = p->command_mv + PSU_COMMAND_RISE_MV_PER_MS;
#endif
    /* 未控制的环路跟踪选中的输出，防止退出 CC 后积分造成过冲。 */
#if PSU_MAX_POWER
    /* 估算天花板暂时削脉冲时冻结积分。把每个采样纹波谷值都回算到CV积分
     * 会产生持续欠压；真正的CV/CC/输入环选择仍按下面的跟踪规则处理。
     */
    if (!model_limited) {
#endif
#if PSU_PD_SUPPLY
    /* 只有CV上升限速时冻结积分，不能把每次削掉的正比例扰动反向写入。
     * 否则脉动负载下，上升受限而下降直接生效，积分会被反复扣低，
     * 即使持续欠压、未到电流/功率上限，也可能停在错误工作点。
     * CC、输入环、恢复天花板及真正输出边界仍跟踪最终指令。 */
    if (!cv_slew_limited)
#endif
    p->cv_integral_q16 = (p->cc_active || cv != command) ? clamp64((int64_t)(command - p->soft_voltage_mv -
                                          ev * PSU_CV_KP_Q10 / 1024) * 65536L,
                                          -ff_limit * 65536L, ff_limit * 65536L) : cv_i;
#if PSU_PD_SUPPLY
    /* CC受限时积分仍跟踪最终指令，不能后台蓄积。正电流误差保留
     * 比例裕量：再扣去正比例项，会在升压/脉冲量化下反复压低工作点，
     * 即使持续欠流也爬不上去。负误差仍回算比例项，保留超流制动。 */
    if (p->cc_active && cc != command)
        p->cc_integral_q16 = clamp64(((int64_t)command - (ei < 0 ? ei * PSU_CC_KP_Q10 / 1024 : 0)) * 65536L,
                                     0, ff_limit * 65536L);
    else
#endif
    p->cc_integral_q16 = p->cc_active ? cc_i :
                         command * 65536L;
#if PSU_MAX_POWER
    }
#endif
    /* CV 控制时，CC 的积分跟踪最终指令，保留正电流误差的比例裕量。
     * 若把比例项也完全抵消，两个环路会反复抢占，造成稳态欠压。
     * CV 积分允许抵消全部前馈；到零脉冲时也回算积分，避免空载恢复很慢。
     */
    p->command_mv = command;
#if PSU_PD_SUPPLY
    p->command_ramp_mv = command;
    if (!p->input_limited) p->input_integral_q16 = command * 65536L;
#endif
#if PSU_MAX_POWER
    if (!p->input_limited) p->input_integral_q16 = command * 65536L;
#endif
    p->action.pwm_enable = psu_make_pwm(command, m->vin_mv, &p->action.pwm);
#if PSU_MAX_POWER
    {
        int32_t high, low, valley = -30000;
        uint16_t delivery = (uint16_t)(PSU_PWM_TICKS - p->action.pwm.boost_effective_ticks);
        power_ripple(p->action.pwm, m->vin_mv, PSU_L_MIN_NH, &high, &low);
        if (p->action.pwm.input_effective_ticks && delivery)
            valley = (int32_t)psu_div_s64((int64_t)m->iout_ma * PSU_PWM_TICKS, delivery) - low;
        if (!p->synchronous_allowed) {
            p->action.synchronous = false; p->sync_good_ticks = 0;
        } else if (p->synchronous_actual) {
            p->action.synchronous = true;
            if (valley < PSU_SYNC_HOLD_VALLEY_MA || command <= 0) {
                p->action.synchronous = false; p->sync_good_ticks = 0;
            }
        } else if (valley > PSU_SYNC_ENTER_VALLEY_MA && command > 0) {
            p->action.synchronous = false;
            if (++p->sync_good_ticks >= PSU_SYNC_CONFIRM_MS * (PSU_CONTROL_HZ / 1000U)) {
                int32_t drop = command < PSU_RECTIFIER_ENTRY_DROP_MV ? command : PSU_RECTIFIER_ENTRY_DROP_MV;
                /* 体二极管压降突然消失时，旧指令不能直接套到同步桥上。
                 * 同时回算各环积分；板级切换会重装新CCR，清掉排队旧脉冲。
                 */
                command -= drop; p->command_mv = command;
                p->cv_integral_q16 = clamp64((int64_t)p->cv_integral_q16 - drop * 65536L,
                                             -ff_limit * 65536L, ff_limit * 65536L);
                p->cc_integral_q16 = maximum(p->cc_integral_q16 - drop * 65536L, 0);
                p->input_integral_q16 = maximum(p->input_integral_q16 - drop * 65536L, 0);
                (void)psu_make_pwm(command, m->vin_mv, &p->action.pwm);
                p->action.synchronous = command > 0;
            }
        } else { p->action.synchronous = false; p->sync_good_ticks = 0; }
    }
#endif
}

void psu_tick(psu_t *p, const psu_measurement_t *m, uint32_t now,
              bool pg, bool bkin, uint32_t fast_faults)
{
    uint32_t faults = fast_faults;
    bool wanted = p->requested_output || p->requested_input;
    bool active = p->action.input_enable;
    int32_t input_power_limit_mw = PSU_INPUT_LIMIT_MW;
#if PSU_PD_SUPPLY
    pd_power_budget(p, m->vin_mv, active);
    input_power_limit_mw = p->input_budget_mw;
#endif
#if PSU_BENCH_MODE
    /* 受限短测中连发on不能续期；完整版本用0关闭运行时长限制。 */
    if (!wanted) p->bench_active = false;
    else if (!p->bench_active) {
        p->bench_started_ms = now;
        p->bench_active = true;
#if PSU_BENCH_TIMEOUT_MS > 0U
    } else if (now - p->bench_started_ms >= PSU_BENCH_TIMEOUT_MS) {
        (void)psu_request_output(p, false);
        wanted = false;
        active = false;
#endif
    }
#endif
    if (wanted && p->state == PSU_OFF)
        p->ovp_ceiling_mv = maximum(p->voltage_set_mv, m->vout_mv) + PSU_OVP_MARGIN_MV;
    if (pg) {
        if (!p->pg_was_good) p->pg_good_ms = now;
    } else if (active) {
#if !PSU_USE_PHYSICAL_PG
        /* 台式版的pg来自ADC，不是协议丢失。 */
        faults |= PSU_F_INPUT;
#else
        faults |= PSU_F_PD;
#endif
    }
    p->pg_was_good = pg;
    if (active || wanted) {
        if (!bkin) faults |= PSU_F_BKIN;
        if (!m->valid || now - m->sample_ms > PSU_ADC_STALE_MS) faults |= PSU_F_ADC;
        if (m->temperature_centic >= PSU_OTP_CENTIC) faults |= PSU_F_OTP;
        if (m->vout_mv > PSU_OVP_ABSOLUTE_MV || m->vout_mv > p->ovp_ceiling_mv)
            faults |= PSU_F_OVP;
    }
    /* 接通后发现输入过高立即关断，不必等完300ms；低压在接入等待期
     * 允许电容建立，但自举已经开始时必须保持正常输入，不能带欠压启PWM。
     */
    if (active && m->vin_mv > PSU_INPUT_MAX_MV) faults |= PSU_F_INPUT;
    if (p->action.bootstrap && m->vin_mv < PSU_INPUT_MIN_MV) faults |= PSU_F_INPUT;
    if (p->action.pwm_enable) {
        if (m->vin_mv < PSU_INPUT_MIN_MV || m->vin_mv > PSU_INPUT_MAX_MV) faults |= PSU_F_INPUT;
        if (m->iout_ma > PSU_SOFT_OCP_OUT_MA || m->iin_ma > PSU_SOFT_OCP_IN_MA)
            faults |= PSU_F_OCP;
        if (m->iout_ma < PSU_REVERSE_LIMIT_MA || m->iin_ma < PSU_REVERSE_LIMIT_MA)
            faults |= PSU_F_REVERSE;
#if PSU_MAX_POWER
        if (p->input_budget_mw > 0 && (int64_t)m->vin_mv * m->iin_ma >
            (p->input_budget_mw + PSU_INPUT_HARD_MARGIN_MW) * 1000LL) faults |= PSU_F_OCP;
#else
        if ((int64_t)m->vin_mv * m->iin_ma > input_power_limit_mw * 1000LL) faults |= PSU_F_OCP;
#endif
    }
#if PSU_BENCH_MODE
    if (faults && !p->faults && !p->fault_snapshot.valid) {
        /* 在锁定关断清除动作/控制指令前保留第一组采样，后续OFF采样不覆盖。
         * BKIN可早于本控制周期，不能把此记录当成捕获了硬件电流尖峰。 */
        psu_fault_snapshot_t *s = &p->fault_snapshot;
        s->measurement = *m;
        s->ms = now; s->faults = faults; s->phase = p->state;
        s->voltage_set_mv = p->voltage_set_mv; s->current_set_ma = p->current_set_ma;
        s->limit_ma = p->effective_limit_ma; s->command_mv = p->command_mv;
        s->pg_good = pg;
#if PSU_PD_SUPPLY
        s->command_ramp_mv = p->command_ramp_mv;
        s->voltage_recovery_ticks = p->voltage_recovery_ticks;
        s->voltage_inhibited = p->voltage_inhibited;
        s->current_inhibited = p->current_inhibited;
        s->current_foldback_ticks = p->current_foldback_ticks;
        s->input_limited = p->input_limited;
#endif
        s->ocp_sources = 0;
        if (faults & PSU_F_OCP) {
            /* 一次写入原因位图，避免对快照字段多次读改写。 */
            s->ocp_sources = (m->iout_ma > PSU_SOFT_OCP_OUT_MA ? 1U : 0U) |
                (m->iin_ma > PSU_SOFT_OCP_IN_MA ? 2U : 0U) |
                ((int64_t)m->vin_mv * m->iin_ma > input_power_limit_mw * 1000LL ? 4U : 0U);
        }
        s->valid = true;
    }
#endif
    if (faults) psu_latch_fault(p, faults);
    if (p->faults) return;
    if (!wanted) {
        p->state = PSU_OFF;
#if PSU_PD_SUPPLY
        p->command_ramp_mv = 0;
        p->budget_iout_q8 = 0;
        p->input_integral_q16 = 0;
        p->input_limited = false;
        p->recovery_track_ticks = 0;
        p->recovery_fixed_mv = 0;
        p->recovery_bias_valid = false;
        p->recovery_learn_ticks = 0;
#endif
        memset(&p->action, 0, sizeof(p->action));
        p->sync_good_ticks = 0;
        p->precharge_voltage_good = false;
        zero_collect(p, m);
        return;
    }
    if (p->state == PSU_OFF) {
        p->state = PSU_WAIT_PD;
        p->phase_ms = now; /* PG早已有效时，本次请求仍要完整等待，不能跳过阶段 */
        p->ovp_ceiling_mv = maximum(p->voltage_set_mv, m->vout_mv) + PSU_OVP_MARGIN_MV;
    }
    switch (p->state) {
    case PSU_WAIT_PD:
        if (pg && now - p->pg_good_ms >= PSU_PD_DEBOUNCE_MS &&
            now - p->phase_ms >= PSU_PD_DEBOUNCE_MS) {
            /* RPRE为输入电容预充；Q5、自举和主PWM继续关闭。 */
            memset(&p->action, 0, sizeof(p->action));
            p->precharge_voltage_good = false;
            p->phase_ms = now;
            p->state = PSU_PRECHARGE;
        }
        break;
    case PSU_PRECHARGE:
        if (!pg) {
            /* 接通前允许等待重新协商；恢复后重新去抖并完整预充。 */
            memset(&p->action, 0, sizeof(p->action));
            p->precharge_voltage_good = false;
            p->state = PSU_WAIT_PD;
            break;
        }
        if (m->vin_mv > PSU_INPUT_MAX_MV) {
            psu_latch_fault(p, PSU_F_INPUT);
            break;
        }
        if (now - p->phase_ms >= PSU_PRECHARGE_TIMEOUT_MS) {
            psu_latch_fault(p, PSU_F_PRECHARGE);
            break;
        }
        if (m->vin_mv >= PSU_PRECHARGE_VIN_MIN_MV) {
            if (!p->precharge_voltage_good) p->precharge_good_ms = now;
            p->precharge_voltage_good = true;
        } else {
            p->precharge_voltage_good = false;
        }
        /* 即使VIN提前到位，也不能跳过2.5s；最后还须连续稳定50ms。
         * 时间用无符号差值判断，覆盖毫秒计数回绕。
         */
        if (now - p->phase_ms >= PSU_PRECHARGE_MS &&
            p->precharge_voltage_good &&
            now - p->precharge_good_ms >= PSU_PRECHARGE_STABLE_MS) {
            if (p->control_build && !p->zero_ready) {
                zero_collect(p, m);
                if (!p->zero_ready) break;
            }
            /* 预充通过才接通Q5；之后仍检查正常输入，不对Q5进行PWM。 */
            p->action.input_enable = true;
#if PSU_PD_SUPPLY
            p->input_voltage_good = false;
#endif
            p->phase_ms = now;
            p->state = PSU_INPUT_SETTLE;
        }
        break;
    case PSU_INPUT_SETTLE:
#if PSU_PD_SUPPLY
        if (m->vin_mv >= PSU_INPUT_MIN_MV && m->vin_mv <= PSU_INPUT_MAX_MV) {
            if (!p->input_voltage_good || m->vin_mv < p->input_stable_mv - PSU_INPUT_STABLE_DELTA_MV ||
                m->vin_mv > p->input_stable_mv + PSU_INPUT_STABLE_DELTA_MV) {
                p->input_good_ms = now;
                p->input_stable_mv = m->vin_mv;
            }
            p->input_voltage_good = true;
        } else p->input_voltage_good = false;
        if (now - p->phase_ms < PSU_INPUT_SETTLE_MS || !p->input_voltage_good ||
            now - p->input_good_ms < PSU_INPUT_STABLE_MS) {
            if (now - p->phase_ms >= PSU_INPUT_SETTLE_TIMEOUT_MS) psu_latch_fault(p, PSU_F_INPUT);
            break;
        }
#else
        if (now - p->phase_ms < PSU_INPUT_SETTLE_MS) break;
        if (m->vin_mv < PSU_INPUT_MIN_MV || m->vin_mv > PSU_INPUT_MAX_MV) {
            psu_latch_fault(p, PSU_F_INPUT);
            break;
        }
#endif
        if (!p->control_build || !p->requested_output) break; /* 只开输入不启自举/PWM */
        p->action.bootstrap = true;
        p->phase_ms = now;
        p->state = PSU_BOOTSTRAP;
        break;
    case PSU_BOOTSTRAP:
        if (now - p->phase_ms < PSU_BOOTSTRAP_MS) break;
        p->action.bootstrap = false;
        p->soft_voltage_mv = clamp32(m->vout_mv, 0, p->voltage_set_mv);
        p->cv_integral_q16 = 0;
        p->cc_integral_q16 = p->soft_voltage_mv * 65536L;
        p->input_integral_q16 = p->soft_voltage_mv * 65536L;
        p->startup_limit_ma = PSU_START_CURRENT_MA;
#if PSU_PD_SUPPLY
        p->command_ramp_mv = 0;
#endif
        p->current_fraction = 0;
        p->state = PSU_SOFTSTART;
        regulate(p, m);
        break;
    case PSU_SOFTSTART:
    case PSU_RUNNING:
        regulate(p, m);
        if (p->soft_voltage_mv == p->voltage_set_mv) p->state = PSU_RUNNING;
        break;
    default:
        break;
    }
}

const char *psu_state_name(psu_state_t state)
{
    static const char *const names[] =
        {"OFF",
#if !PSU_USE_PHYSICAL_PG
         "WAIT VIN",
#else
         "WAIT PD",
#endif
         "PRECHARGE", "INPUT WAIT", "BOOTSTRAP", "SOFT START", "RUN", "FAULT"};
    return (unsigned)state < sizeof(names) / sizeof(names[0]) ? names[state] : "UNKNOWN";
}

const char *psu_fault_name(uint32_t f)
{
    if (f & PSU_F_BKIN) return "BKIN";
    if (f & PSU_F_PD) return "PD LOST";
    if (f & PSU_F_PRECHARGE) return "PRECHARGE";
    if (f & PSU_F_CLOCK) return "CLOCK";
    if (f & PSU_F_TIMING) return "TIMING";
    if (f & PSU_F_ADC) return "ADC";
    if (f & PSU_F_OVP) return "OVP";
    if (f & PSU_F_OCP) return "OCP";
    if (f & PSU_F_OTP) return "OTP";
    if (f & PSU_F_INPUT) return "VIN";
    if (f & PSU_F_REVERSE) return "REVERSE";
    return "NONE";
}
