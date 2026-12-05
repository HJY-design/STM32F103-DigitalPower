#include "board.h"
#include "psu.h"
#include <string.h>

/* 输出使能集合。实装 U3216C：HIN 正相、LIN 正相（标准半桥逻辑），
 * HIN=CHx、LIN=CHxN 互补驱动，死区由 TIM1 DTG 生成；两者同时为高时
 * 芯片防直通逻辑会同时关断上下管，不能把 HIN/LIN 接成同一信号。 */
#define POWER_OUTPUT_ENABLE (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE)

static ADC_HandleTypeDef hadc;
static DMA_HandleTypeDef hdma;
static volatile uint16_t adc_dma[PSU_ADC_DMA_WORDS]; /* DMA 会在 CPU 之外更新这块内存 */
/* 电流再做配置数量的 DMA 半块平均：Control 6批约1ms，MaxPower 2批约333us。
 * 保留电压的最新4次平均；BKIN 仍直接走硬件，完全不经过此平均。
 */
static uint16_t current_history[PSU_CURRENT_AVERAGE_BATCHES][2];
static uint32_t current_sum[2];
static unsigned current_cursor, current_history_count;
static volatile uint16_t adc_raw[PSU_ADC_CHANNELS];
static volatile uint32_t adc_sample_ms, control_ms, fast_faults;
static uint32_t control_ticks;
/* 连续错过定时器更新事件的次数：单向迟到（更高优先级中断占用）不应停输出，
 * 连续 3 次才说明本中断自己的服务真的超时。 */
#if PSU_MAX_POWER
static uint8_t timing_miss_control;
#else
static uint8_t timing_miss_pwm, timing_miss_control;
#endif
static volatile uint32_t pwm_packed;
#if PSU_PD_SUPPLY
/* 720 ticks的Q7值超过16位。整数与两个小数分别存储，不能沿用
 * 200kHz MaxPower的两个16位Q7压缩格式。读写均在屏蔽IRQ时完成。 */
static volatile uint16_t pwm_fraction_packed;
static volatile uint32_t pd_base_pwm_packed, pd_pwm_generation;
static volatile uint16_t pd_base_fraction_packed, pd_pwm_reference_raw;
static volatile bool pd_recovery_active;
#endif
static volatile bool gate_enabled, pwm_active;
static volatile bool voltage_inhibit;
#if PSU_PD_SUPPLY
static volatile bool voltage_inhibit_seen;
static volatile bool current_inhibit_seen;
#endif
#if PSU_MAX_POWER || PSU_PD_SUPPLY
static volatile uint16_t output_limit_raw = 4095U, input_limit_raw = 4095U;
static volatile bool current_inhibit;
#endif
static volatile uint16_t voltage_upper_raw = 4095U;
static uint8_t timer_mode;  /* 0=停机，1=自举预充，2=异步PWM，3=同步PWM */
static psu_modulator_t modulator;
#if PSU_MAX_POWER
/* TIM1_UP -> DMA1 Channel5；DMAR 每次更新连续写 CCR1、CCR2 两个半字。
 * CPU 只在半缓冲耗尽时补8组数据，保护路径仍能直接清 MOE。
 */
static volatile uint16_t pwm_dma[PSU_PWM_DMA_WORDS];
static volatile bool synchronous_active;
static volatile uint16_t sync_min_raw = 4095U;
static volatile bool pwm_paused;
static volatile uint32_t sync_block_ms;
static void synchronous_set(bool enable);
static void pwm_dma_stop(void);
static void pwm_dma_start(void);
#endif
static board_stats_t stats;
/* 2026-10-16 SCH/PCB：OLED接PB8/PB9；H2串口接PB6/PB7。
 * OLED仍用软件I2C，模块已自带上拉，MCU只输出低或释放总线。
 */
#define OLED_SCL_PIN GPIO_PIN_8
#define OLED_SDA_PIN GPIO_PIN_9
#define UART_BAUD_RATE 115200U
#define UART_RX_SIZE 128U
#define UART_TX_SIZE 1024U
static uint8_t uart_rx[UART_RX_SIZE], uart_tx[UART_TX_SIZE];
static volatile uint16_t rx_head, rx_tail, tx_head, tx_tail;

uint32_t board_lock(void) { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
void board_unlock(uint32_t p) { __set_PRIMASK(p); }
uint32_t board_millis(void) { return control_ms; }
bool board_pg_signal_good(void) { return (GPIOA->IDR & (1U << 5)) == 0; }
bool board_pg_good(void)
{
#if !PSU_USE_PHYSICAL_PG
    uint32_t ref = adc_raw[5], vin = adc_raw[2];
    /* 原始VIN/VREF比值，只用32位乘法；与RAM标定隔离。
     * 这是台式测试输入资格，不是模拟测量值，也不代表真实PD协商成功。
     */
    const uint32_t scale = (PSU_VREFINT_DEFAULT_UV / 1000UL) *
        (PSU_VIN_DIVIDER_TOP_OHM + PSU_VIN_DIVIDER_LOW_OHM) / PSU_VIN_DIVIDER_LOW_OHM;
    return control_ms - adc_sample_ms <= PSU_ADC_STALE_MS && ref >= 900U && ref <= 2400U &&
           vin < 4050U && vin * scale >= ref * PSU_PRECHARGE_VIN_MIN_MV &&
           vin * scale <= ref * PSU_INPUT_MAX_MV;
#else
    return board_pg_signal_good();
#endif
}
bool board_bkin_good(void) { return (GPIOB->IDR & (1U << 12)) != 0; }
void board_led(bool on) { GPIOB->BSRR = on ? (1U << 15) : (1U << 31); }
void board_i2c_scl(bool release) { GPIOB->BSRR = release ? OLED_SCL_PIN : ((uint32_t)OLED_SCL_PIN << 16); }
void board_i2c_sda(bool release) { GPIOB->BSRR = release ? OLED_SDA_PIN : ((uint32_t)OLED_SDA_PIN << 16); }
bool board_i2c_read_scl(void) { return (GPIOB->IDR & OLED_SCL_PIN) != 0; }
bool board_i2c_read_sda(void) { return (GPIOB->IDR & OLED_SDA_PIN) != 0; }
void board_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT, ticks = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) { __NOP(); }
}
uint8_t board_keys_pressed(void)
{
    uint8_t k = 0;
    if (!(GPIOA->IDR & (1U << 6))) k |= 1U;
    if (!(GPIOA->IDR & (1U << 7))) k |= 2U;
    if (!(GPIOB->IDR & (1U << 0))) k |= 4U;
    if (!(GPIOB->IDR & (1U << 1))) k |= 8U;
    if (!(GPIOA->IDR & (1U << 10))) k |= 16U;
    return k;
}

/* 此函数可由最高优先级中断调用。首先清 MOE，让高级定时器关断输出。 */
void board_emergency_off(uint32_t reason)
{
    uint32_t key;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    /* NMI可以打断外层BDTR的读-改-写，外层恢复后可能写回旧MOE。
     * 同时撤掉通道使能；运行路径只在MOE=0的重装阶段恢复这些位。
     */
    TIM1->CCER &= ~POWER_OUTPUT_ENABLE;
    key = board_lock();
    TIM1->DIER &= ~TIM_DIER_UIE;
#if PSU_MAX_POWER
    pwm_dma_stop();
    synchronous_set(false);
#endif
    pwm_active = false;
#if PSU_PD_SUPPLY
    pd_recovery_active = false;
#endif
    GPIOA->BRR = (1U << 15) | (1U << 8) | (1U << 9);
    GPIOB->BRR = (1U << 13) | (1U << 14);
    gate_enabled = false;
    fast_faults |= reason;
    board_unlock(key);
}
uint32_t board_fast_faults(void) { return fast_faults; }
#if PSU_BENCH_MODE
void board_timing_trip(uint32_t source, uint32_t cycles, uint32_t status)
{
    board_emergency_off(PSU_F_TIMING);
    if (!stats.timing_source) {
        stats.timing_source = source;
        stats.timing_cycles = cycles;
        stats.timing_status = status;
    }
}
#endif
void board_clear_fast_faults(void)
{
    uint32_t key = board_lock();
    if (board_pg_good() && board_bkin_good()) {
        fast_faults = 0;
        TIM1->SR = 0;
#if PSU_BENCH_MODE
        stats.bkin_irq_window = 0;
        stats.bkin_first_ms = stats.bkin_last_ms = 0;
        stats.bkin_first_flags = stats.bkin_last_flags = 0;
#endif
    }
    board_unlock(key);
}
bool board_power_is_off(void) { return !gate_enabled && !(TIM1->BDTR & TIM_BDTR_MOE); }
void board_voltage_guard(uint16_t raw) { voltage_upper_raw = raw; }
#if PSU_PD_SUPPLY
bool board_take_voltage_inhibit(void)
{
    uint32_t key = board_lock();
    bool seen = voltage_inhibit_seen;
    voltage_inhibit_seen = false;
    board_unlock(key);
    return seen;
}
bool board_take_current_inhibit(void)
{
    uint32_t key = board_lock();
    bool seen = current_inhibit_seen;
    current_inhibit_seen = false;
    board_unlock(key);
    return seen;
}
void board_pd_pwm_reference(uint16_t raw_vout) { pd_pwm_reference_raw = raw_vout; }

static void pd_recovery_update(uint16_t raw_vout, bool held_before)
{
    uint32_t key, generation, packed;
    uint16_t fractions, reference;
    psu_pwm_request_t request;
    key = board_lock();
    if (!pwm_active) {
        pd_recovery_active = false;
        board_unlock(key);
        return;
    }
    if (held_before || voltage_inhibit || current_inhibit) pd_recovery_active = true;
    if (!pd_recovery_active) { board_unlock(key); return; }
    generation = pd_pwm_generation;
    packed = pd_base_pwm_packed;
    fractions = pd_base_fraction_packed;
    reference = pd_pwm_reference_raw;
    board_unlock(key);
    request.input_effective_ticks = (uint16_t)packed;
    request.boost_effective_ticks = (uint16_t)(packed >> 16);
    request.input_fraction_q7 = (uint8_t)fractions;
    request.boost_fraction_q7 = (uint8_t)(fractions >> 8);
    request = psu_pd_recovery_pwm(request, reference, raw_vout);
    key = board_lock();
    /* TIM2 may have published a new working point during the calculation.
     * Never overwrite that new command with a result based on the old one. */
    if (pwm_active && generation == pd_pwm_generation) {
        pwm_packed = (uint32_t)request.input_effective_ticks |
                     ((uint32_t)request.boost_effective_ticks << 16);
        pwm_fraction_packed = (uint16_t)request.input_fraction_q7 |
                              ((uint16_t)request.boost_fraction_q7 << 8);
    }
    board_unlock(key);
}
#endif
void board_current_guards(uint16_t minimum, uint16_t reverse, uint16_t output, uint16_t input)
{
#if PSU_MAX_POWER
    sync_min_raw = minimum;
    output_limit_raw = output; input_limit_raw = input;
    ADC1->LTR = reverse; ADC1->HTR = 4095U;
#elif PSU_PD_SUPPLY
    (void)minimum; (void)reverse;
    output_limit_raw = output; input_limit_raw = input;
#else
    (void)minimum; (void)reverse; (void)output; (void)input;
#endif
}
bool board_synchronous_active(void)
{
#if PSU_MAX_POWER
    return synchronous_active;
#else
    return false;
#endif
}
bool board_synchronous_allowed(void)
{
#if PSU_MAX_POWER
    return pwm_active && !voltage_inhibit && !current_inhibit && !fast_faults &&
           control_ms - sync_block_ms >= PSU_SYNC_RETRY_MS;
#else
    return false;
#endif
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4;
    g.Mode = GPIO_MODE_ANALOG; HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_10;
    g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP; HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_15;
    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15; HAL_GPIO_Init(GPIOB, &g);
    /* 先预置释放态，再切换开漏输出，避免初始化时主动拉低OLED总线。 */
    GPIOB->BSRR = OLED_SCL_PIN | OLED_SDA_PIN;
    g.Pin = OLED_SCL_PIN | OLED_SDA_PIN; g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);
#if PSU_BENCH_CURRENT_CAL
    /* 独立台式输入没有PD合同；VIN/ADC与BKIN保护继续有效。 */
    EXTI->IMR &= ~EXTI_IMR_MR5;
    EXTI->RTSR &= ~EXTI_RTSR_TR5; EXTI->FTSR &= ~EXTI_FTSR_TR5;
    EXTI->PR = EXTI_PR_PR5;
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
#else
    /* 仅 PG 的上升沿中断，即“协商有效”消失；启动由状态机去抖。 */
    AFIO->EXTICR[1] &= ~AFIO_EXTICR2_EXTI5;
    EXTI->IMR |= EXTI_IMR_MR5;
    EXTI->RTSR |= EXTI_RTSR_TR5; EXTI->FTSR &= ~EXTI_FTSR_TR5;
    EXTI->PR = EXTI_PR_PR5;
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0); HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
#endif
}

static bool clock_init(void)
{
    RCC_OscInitTypeDef o = {0}; RCC_ClkInitTypeDef c = {0};
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    o.HSEState = RCC_HSE_ON; o.PLL.PLLState = RCC_PLL_ON;
    o.PLL.PLLSource = RCC_PLLSOURCE_HSE; o.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&o) != HAL_OK) return false;
    c.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1; c.APB1CLKDivider = RCC_HCLK_DIV2; c.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_2) != HAL_OK) return false;
    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6); /* ADC=12MHz */
    /* HSE 故障产生 NMI，NMI 内直接关闭 MOS，然后锁定 CLOCK 故障。 */
    HAL_RCC_EnableCSS();
    return true;
}

static bool adc_init(void)
{
    ADC_ChannelConfTypeDef ch = {0}; unsigned i;
    __HAL_RCC_DMA1_CLK_ENABLE(); __HAL_RCC_ADC1_CLK_ENABLE();
    hdma.Instance = DMA1_Channel1; hdma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma.Init.PeriphInc = DMA_PINC_DISABLE; hdma.Init.MemInc = DMA_MINC_ENABLE;
    hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma.Init.Mode = DMA_CIRCULAR; hdma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma) != HAL_OK) return false;
    hadc.Instance = ADC1; hadc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc.Init.ContinuousConvMode = ENABLE; hadc.Init.DiscontinuousConvMode = DISABLE;
    hadc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT; hadc.Init.NbrOfConversion = PSU_ADC_CHANNELS;
    __HAL_LINKDMA(&hadc, DMA_Handle, hdma);
    if (HAL_ADC_Init(&hadc) != HAL_OK) return false;
    for (i = 0; i < PSU_ADC_CHANNELS; ++i) {
        ch.Channel = i < 5U ? i : ADC_CHANNEL_VREFINT;
        ch.Rank = i + 1U;
        ch.SamplingTime = i == 5U ? ADC_SAMPLETIME_239CYCLES_5 :
                          (i == 4U ? ADC_SAMPLETIME_71CYCLES_5 : ADC_SAMPLETIME_28CYCLES_5);
        if (HAL_ADC_ConfigChannel(&hadc, &ch) != HAL_OK) return false;
    }
    HAL_Delay(2);
    if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK) return false;
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 4, 0); HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
#if PSU_MAX_POWER
    /* 单独监视 ADC1 通道1（PA1/输出电流）的反向门限，每个扫描都检查。
     * 仅同步整流期间开 AWD 中断。仍经过 INA240 和原 ADC RC，不能称零延迟。
     */
    ADC1->LTR = 0; ADC1->HTR = 4095U;
    ADC1->CR1 = (ADC1->CR1 & ~ADC_CR1_AWDCH) | ADC_CR1_AWDCH_0 | ADC_CR1_AWDSGL | ADC_CR1_AWDEN;
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 0, 0); HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
#endif
    return HAL_ADC_Start_DMA(&hadc, (uint32_t *)adc_dma, PSU_ADC_DMA_WORDS) == HAL_OK;
}

static void adc_publish(unsigned base)
{
    uint16_t averaged[PSU_ADC_CHANNELS]; unsigned c, scan; uint32_t key;
#if PSU_PD_SUPPLY
    bool held_before = voltage_inhibit || current_inhibit;
#endif
#if PSU_MAX_POWER || PSU_PD_SUPPLY
    uint16_t latest_iout, latest_iin;
#endif
    for (c = 0; c < PSU_ADC_CHANNELS; ++c) {
        uint32_t sum = 0;
        for (scan = 0; scan < PSU_ADC_SCANS_PER_HALF; ++scan)
            sum += adc_dma[base + scan * PSU_ADC_CHANNELS + c];
        averaged[c] = (uint16_t)((sum + PSU_ADC_SCANS_PER_HALF / 2U) / PSU_ADC_SCANS_PER_HALF);
    }
#if PSU_MAX_POWER || PSU_PD_SUPPLY
    latest_iout = averaged[1]; /* 快路径用最新约167us一批，不等电流滑动平均 */
    latest_iin = averaged[3];
#endif
    current_sum[0] -= current_history[current_cursor][0];
    current_sum[1] -= current_history[current_cursor][1];
    current_history[current_cursor][0] = averaged[1];
    current_history[current_cursor][1] = averaged[3];
    current_sum[0] += averaged[1]; current_sum[1] += averaged[3];
    current_history_count += (unsigned)(current_history_count < PSU_CURRENT_AVERAGE_BATCHES);
    current_cursor = (current_cursor + 1U) % PSU_CURRENT_AVERAGE_BATCHES;
    averaged[1] = (uint16_t)(current_sum[0] / current_history_count);
    averaged[3] = (uint16_t)(current_sum[1] / current_history_count);
    /* 约6kHz电压抑制路径：卸载上升后立即停发能量脉冲。
     * 硬件过流仍由 BKIN 独立关断；这个软件路径不能取代硬件保护。
     */
    if (!pwm_active) voltage_inhibit = false;
    else if (averaged[0] > voltage_upper_raw) voltage_inhibit = true;
    else if (averaged[0] + 2U < voltage_upper_raw) voltage_inhibit = false;
#if PSU_PD_SUPPLY
    /* 不让1ms控制采样漏掉两次采样之间已触发又释放的快速抑制。 */
#if PSU_BENCH_CURRENT_CAL
    if (pwm_active) {
        if (averaged[0] > stats.adc_vout_max) stats.adc_vout_max = averaged[0];
        if (latest_iout > stats.adc_iout_max) stats.adc_iout_max = latest_iout;
        if (latest_iin > stats.adc_iin_max) stats.adc_iin_max = latest_iin;
        stats.adc_voltage_limit = voltage_upper_raw;
        stats.adc_output_limit = output_limit_raw;
        stats.adc_input_limit = input_limit_raw;
        if (averaged[0] > voltage_upper_raw) ++stats.adc_voltage_holds;
        if (latest_iout > output_limit_raw) ++stats.adc_output_holds;
        if (latest_iin > input_limit_raw) ++stats.adc_input_holds;
    }
#endif
    if (!pwm_active) voltage_inhibit_seen = false;
    else if (voltage_inhibit) voltage_inhibit_seen = true;
    if (!pwm_active) {
        current_inhibit = false; current_inhibit_seen = false;
    } else {
        if (latest_iout > output_limit_raw || latest_iin > input_limit_raw) current_inhibit = true;
        else if (latest_iout + 4U < output_limit_raw && latest_iin + 4U < input_limit_raw) current_inhibit = false;
        if (current_inhibit) current_inhibit_seen = true;
    }
    {
        /* Four scans share a DMA callback. The last scan's VOUT is newer
         * than their mean; use the lower value only for recovery limiting.
         * Keep the existing averaged voltage/current fault paths intact. */
        uint16_t latest_vout = adc_dma[base + (PSU_ADC_SCANS_PER_HALF - 1U) * PSU_ADC_CHANNELS];
        if (latest_vout > averaged[0]) latest_vout = averaged[0];
        pd_recovery_update(latest_vout, held_before);
    }
#endif
#if PSU_MAX_POWER
    if (!pwm_active) current_inhibit = false;
    else if (latest_iout > output_limit_raw || latest_iin > input_limit_raw) {
        current_inhibit = true; board_emergency_off(PSU_F_OCP);
    }
    else if (latest_iout + 4U < output_limit_raw && latest_iin + 4U < input_limit_raw) current_inhibit = false;
    if (pwm_active && (voltage_inhibit || latest_iout < sync_min_raw)) {
        key = board_lock();
        synchronous_set(false); sync_block_ms = control_ms;
        board_unlock(key);
    }
    if (pwm_active && (voltage_inhibit || current_inhibit)) {
        /* 不能等 DMA 中排好的16周期都结束才停发新能量。
         * 停 DMA，写零预装载；下一个 UEV 后高侧/升压脉冲停止。
         * 电感已有能量仍按二极管路径续流；BKIN 独立保留。
         */
        key = board_lock();
        if (pwm_active) {
            synchronous_set(false); pwm_dma_stop();
            TIM1->CCR1 = PSU_Q4_OFF_COMPARE; TIM1->CCR2 = 0; pwm_paused = true;
        }
        board_unlock(key);
    }
#endif
    /* 仅六个半字的复制不可打断，避免控制中断读取半新半旧的数据。 */
    key = board_lock();
    for (c = 0; c < PSU_ADC_CHANNELS; ++c) adc_raw[c] = averaged[c];
    adc_sample_ms = control_ms;
    ++stats.adc_batches;
    board_unlock(key);
}
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h) { if (h == &hadc) adc_publish(0); }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h) { if (h == &hadc) adc_publish(PSU_ADC_HALF_WORDS); }
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h) { (void)h; board_emergency_off(PSU_F_ADC); }
void board_adc_read(uint16_t raw[PSU_ADC_CHANNELS], uint32_t *ms)
{
    unsigned i; uint32_t key = board_lock();
    for (i = 0; i < PSU_ADC_CHANNELS; ++i) raw[i] = adc_raw[i];
    *ms = adc_sample_ms; board_unlock(key);
}

static void timer_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM2_CLK_ENABLE();
    TIM1->CR1 = TIM_CR1_ARPE; TIM1->PSC = 0; TIM1->ARR = PSU_PWM_TICKS - 1U;
    TIM1->CR2 = 0; /* OIS1/OIS1N/OIS2/OIS2N 全部为低 */
    /* CC1E 内部也启用以保留死区发生器，PA8 仍是 GPIO 低，不输出 CH1。 */
    TIM1->CCER = POWER_OUTPUT_ENABLE;
    TIM1->CCMR1 = (7U << 4) | TIM_CCMR1_OC1PE | (6U << 12) | TIM_CCMR1_OC2PE;
    TIM1->CCR1 = PSU_Q4_OFF_COMPARE; TIM1->CCR2 = 0;
    /* BKP=0：低有效。AOE=0：故障恢复后禁止自动开回输出。 */
    TIM1->BDTR = PSU_DEAD_TICKS | TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR;
    TIM1->EGR = TIM_EGR_UG; TIM1->SR = 0; TIM1->DIER = TIM_DIER_BIE;
    HAL_NVIC_SetPriority(TIM1_BRK_IRQn, 0, 0); HAL_NVIC_EnableIRQ(TIM1_BRK_IRQn);
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 1, 0); HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
#if PSU_MAX_POWER
    HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 1, 0); HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);
#endif
    TIM2->PSC = SystemCoreClock / 1000000U - 1U; TIM2->ARR = 1000000U / PSU_CONTROL_HZ - 1U;
    TIM2->EGR = TIM_EGR_UG; TIM2->SR = 0; TIM2->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0); HAL_NVIC_EnableIRQ(TIM2_IRQn);
}
static void pwm_pin_mode(bool alternate)
{
    /* PA8/Q3 保持 GPIO 低；只让 PA9、PB13、PB14 接入 TIM1。 */
    GPIOA->CRH = (GPIOA->CRH & ~0xF0UL) | (alternate ? 0xB0UL : 0x20UL);
    GPIOB->CRH = (GPIOB->CRH & ~0x0FF00000UL) | (alternate ? 0x0BB00000UL : 0x02200000UL);
}
#if PSU_MAX_POWER
static void synchronous_set(bool enable)
{
    if (enable == synchronous_active) return;
    if (!enable) {
        ADC1->CR1 &= ~ADC_CR1_AWDIE;
        GPIOA->BRR = 1U << 8;
        GPIOA->CRH = (GPIOA->CRH & ~0xFUL) | 0x2UL;
    } else {
        ADC1->SR = (uint32_t)~ADC_SR_AWD;
        GPIOA->CRH = (GPIOA->CRH & ~0xFUL) | 0xBUL;
        ADC1->CR1 |= ADC_CR1_AWDIE;
    }
    synchronous_active = enable;
}
static void pwm_dma_stop(void)
{
    TIM1->DIER &= ~TIM_DIER_UDE;
    DMA1_Channel5->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = DMA_IFCR_CGIF5;
}
static void pwm_dma_fill(unsigned first)
{
    unsigned i; psu_pwm_request_t r; uint16_t c1, c2;
    uint32_t packed = (voltage_inhibit || current_inhibit) ? 0 : pwm_packed;
    r.input_effective_ticks = (uint16_t)packed;
    r.boost_effective_ticks = (uint16_t)(packed >> 16);
    r.input_fraction_q7 = (uint8_t)(r.input_effective_ticks & 127U);
    r.boost_fraction_q7 = (uint8_t)(r.boost_effective_ticks & 127U);
    r.input_effective_ticks >>= 7; r.boost_effective_ticks >>= 7;
    for (i = first; i < first + PSU_PWM_DMA_WORDS / 2U; i += 2U) {
        psu_modulate(&modulator, r, &c1, &c2);
        pwm_dma[i] = c1; pwm_dma[i+1U] = c2;
    }
    __DMB();
}
static void pwm_dma_start(void)
{
    pwm_dma_stop();
    pwm_dma_fill(0); pwm_dma_fill(PSU_PWM_DMA_WORDS / 2U);
    /* RM0008: DBA=CCR1 偏移0x34/4=13；DBL=1 表示连续2次传输。 */
    TIM1->DCR = 13U | (1U << 8);
    DMA1_Channel5->CPAR = (uint32_t)&TIM1->DMAR;
    DMA1_Channel5->CMAR = (uint32_t)pwm_dma;
    DMA1_Channel5->CNDTR = PSU_PWM_DMA_WORDS;
    DMA1_Channel5->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_CIRC |
        DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_PL_1 |
        DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    TIM1->DIER |= TIM_DIER_UDE;
    pwm_paused = false;
}
/* 必须在 MOE=0、CEN=0、Q3关闭期间调用。首组 CCR 先经 UG 装载，
 * 不能在两个CCR仍为零时先打开Q3：那会把输出经电感接到输入低侧。
 * UEV先装预载再请求DMA，因此启动首帧会重复一次；延长导通区的
 * 首帧特意选自举刷新帧，该重复减少输入送能，不延长高侧保持时间。
 */
static void pwm_dma_prime(void)
{
    psu_pwm_request_t r; uint16_t c1,c2;
    memset(&modulator, 0, sizeof(modulator));
    r.input_effective_ticks = (uint16_t)pwm_packed;
    r.boost_effective_ticks = (uint16_t)(pwm_packed >> 16);
    r.input_fraction_q7 = (uint8_t)(r.input_effective_ticks & 127U);
    r.boost_fraction_q7 = (uint8_t)(r.boost_effective_ticks & 127U);
    r.input_effective_ticks >>= 7; r.boost_effective_ticks >>= 7;
    if (voltage_inhibit || current_inhibit) memset(&r,0,sizeof(r));
    psu_modulate(&modulator,r,&c1,&c2);
    TIM1->CCR1 = c1; TIM1->CCR2 = c2; TIM1->CNT = 0;
    TIM1->EGR = TIM_EGR_UG; TIM1->SR = (uint16_t)~TIM_SR_UIF;
    pwm_dma_start();
}
#endif
/* 装载CCR/DMA时IRQ被屏蔽，但PG仍可能变化，NMI也仍可锁存故障。
 * 每次设置MOE之前重查；不能只依赖进入board_apply时的那一次检查。
 */
static bool outputs_may_start(void)
{
    uint32_t reason = fast_faults;
    if ((TIM1->SR & TIM_SR_BIF) || !board_bkin_good()) reason |= PSU_F_BKIN;
    if (!board_pg_good()) {
#if !PSU_USE_PHYSICAL_PG
        reason |= PSU_F_INPUT;
#else
        reason |= PSU_F_PD;
#endif
    }
    if (reason) { board_emergency_off(reason); return false; }
    return true;
}
void board_apply(const psu_actuation_t *a)
{
    uint32_t key = board_lock();
    bool run = a->bootstrap || a->pwm_enable;
    uint8_t wanted_mode = a->bootstrap ? 1U : 2U;
#if PSU_MAX_POWER
    bool want_sync = !a->bootstrap && a->synchronous && !voltage_inhibit && !current_inhibit &&
                     control_ms - sync_block_ms >= PSU_SYNC_RETRY_MS;
    if (want_sync) wanted_mode = 3U;
#endif
    /* 临界区内再次核对 PG/BKIN，避免故障中断关闭后被主流程重新开启。 */
    if (!a->input_enable || fast_faults || !board_pg_good() || !board_bkin_good()) {
        board_emergency_off(0);
        TIM1->CR1 &= ~TIM_CR1_CEN; pwm_pin_mode(false); timer_mode = 0;
        board_unlock(key); return;
    }
    GPIOA->BSRR = 1U << 15; gate_enabled = true;
#if !PSU_ENABLE_CONTROL
    run = false; /* 检查版编译时移除主功率输出路径 */
#endif
    if (!run) {
        TIM1->BDTR &= ~TIM_BDTR_MOE; TIM1->DIER &= ~TIM_DIER_UIE;
        TIM1->CR1 &= ~TIM_CR1_CEN; pwm_active = false;
#if PSU_MAX_POWER
        pwm_dma_stop(); synchronous_set(false);
#endif
        pwm_pin_mode(false); timer_mode = 0; board_unlock(key); return;
    }
#if PSU_MAX_POWER
    pwm_packed = ((uint32_t)a->pwm.input_effective_ticks * 128U + a->pwm.input_fraction_q7) |
                 (((uint32_t)a->pwm.boost_effective_ticks * 128U + a->pwm.boost_fraction_q7) << 16);
#else
    pwm_packed = (uint32_t)a->pwm.input_effective_ticks |
                 ((uint32_t)a->pwm.boost_effective_ticks << 16);
#if PSU_PD_SUPPLY
    pwm_fraction_packed = (uint16_t)a->pwm.input_fraction_q7 |
                         ((uint16_t)a->pwm.boost_fraction_q7 << 8);
    pd_base_pwm_packed = pwm_packed;
    pd_base_fraction_packed = pwm_fraction_packed;
    pd_recovery_active = false;
    ++pd_pwm_generation;
#endif
#endif
    if (timer_mode != wanted_mode) {
        TIM1->BDTR &= ~TIM_BDTR_MOE; TIM1->DIER &= ~TIM_DIER_UIE;
        TIM1->CR1 &= ~TIM_CR1_CEN; pwm_active = false;
#if PSU_MAX_POWER
        pwm_dma_stop(); synchronous_set(false);
#endif
        /* 预充：强制 OC1/2 为低，只有互补低侧开启。BKIN 仍然有效。 */
        TIM1->CCMR1 = a->bootstrap ? ((4U << 4) | (4U << 12)) :
                       ((7U << 4) | TIM_CCMR1_OC1PE | (6U << 12) | TIM_CCMR1_OC2PE);
        TIM1->CCR1 = PSU_Q4_OFF_COMPARE; TIM1->CCR2 = 0; TIM1->CNT = 0;
        memset(&modulator, 0, sizeof(modulator));
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR = (uint16_t)~TIM_SR_UIF; /* 保留启动期间的 BIF，不能顺手抹掉 Break */
        pwm_pin_mode(true);
        timer_mode = wanted_mode; pwm_active = !a->bootstrap;
        if (pwm_active) {
#if PSU_MAX_POWER
            pwm_dma_prime();
#else
            TIM1->DIER |= TIM_DIER_UIE;
#endif
        }
        TIM1->CCER |= POWER_OUTPUT_ENABLE;
        TIM1->CR1 |= TIM_CR1_CEN;
        if (!outputs_may_start()) { board_unlock(key); return; }
        TIM1->BDTR |= TIM_BDTR_MOE;
        if (!outputs_may_start()) { board_unlock(key); return; }
    }
#if PSU_MAX_POWER
    if (pwm_active && pwm_paused && !voltage_inhibit && !current_inhibit) {
        TIM1->BDTR &= ~TIM_BDTR_MOE; TIM1->CR1 &= ~TIM_CR1_CEN;
        synchronous_set(false); pwm_dma_prime();
        TIM1->CCER |= POWER_OUTPUT_ENABLE;
        TIM1->CR1 |= TIM_CR1_CEN;
        if (!outputs_may_start()) { board_unlock(key); return; }
        TIM1->BDTR |= TIM_BDTR_MOE;
        if (!outputs_may_start()) { board_unlock(key); return; }
    }
    synchronous_set(pwm_active && !pwm_paused && want_sync);
#endif
    board_unlock(key);
}

static void uart_init(void)
{
    GPIO_InitTypeDef g = {0}; __HAL_RCC_USART1_CLK_ENABLE();
    /* USART1默认占PA9/PA10，与PWM/KEY5冲突，必须重映射到PB6/PB7。
     * SWJ_CFG读回值不能用于恢复调试配置；本次写MAPR时明确保留SWD、
     * 关闭JTAG，使PA15继续作为PWR-EN。其余外设映射位保持原值。
     */
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) |
                 AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_USART1_REMAP;
    GPIOB->BSRR = GPIO_PIN_6; /* TX空闲为高；先设置输出锁存值。 */
    g.Pin = GPIO_PIN_6; g.Mode = GPIO_MODE_AF_PP; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_7; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP; HAL_GPIO_Init(GPIOB, &g);
    /* USART1属于APB2；正常72MHz时BRR=625，不沿用USART3的APB1时钟。 */
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + UART_BAUD_RATE / 2U) / UART_BAUD_RATE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    /* 115200每字节约87us。实板TIM2约480us，UART须能抢占控制计算以免ORE。
     * Break/PG仍为0，PWM为1；UART只搬运环形缓冲，优先级2不解析命令。
     */
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0); HAL_NVIC_EnableIRQ(USART1_IRQn);
}
int board_uart_getchar(void)
{
    int c; if (rx_tail == rx_head) return -1;
    c = uart_rx[rx_tail]; rx_tail = (rx_tail + 1U) & (UART_RX_SIZE - 1U); return c;
}
void board_uart_write(const char *s)
{
    /* 非阻塞环形发送队列。打印或 OLED 故障均不能延长控制中断。 */
    while (*s) {
        uint16_t next = (tx_head + 1U) & (UART_TX_SIZE - 1U);
        if (next == tx_tail) { ++stats.uart_tx_dropped; return; }
        uart_tx[tx_head] = (uint8_t)*s++; tx_head = next;
        USART1->CR1 |= USART_CR1_TXEIE;
    }
}
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t c = (uint8_t)USART1->DR;
        uint16_t next = (rx_head + 1U) & (UART_RX_SIZE - 1U);
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) ++stats.uart_rx_overflow;
        else if (next != rx_tail) { uart_rx[rx_head] = c; rx_head = next; }
        else ++stats.uart_rx_overflow;
    }
    if ((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        if (tx_tail != tx_head) { USART1->DR = uart_tx[tx_tail]; tx_tail = (tx_tail + 1U) & (UART_TX_SIZE - 1U); }
        else USART1->CR1 &= ~USART_CR1_TXEIE;
    }
}

bool board_init(void)
{
    bool ok;
    HAL_Init(); stats.reset_flags = RCC->CSR; __HAL_RCC_CLEAR_RESET_FLAGS();
    ok = clock_init();
    if (!ok) { SystemCoreClockUpdate(); fast_faults |= PSU_F_CLOCK; }
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    gpio_init(); uart_init(); timer_init();
    if (!adc_init()) { fast_faults |= PSU_F_ADC; ok = false; }
    /* 独立看门狗约 0.5s，LSI 有误差。不冻结调试时的看门狗/定时器。 */
    DBGMCU->CR &= ~(DBGMCU_CR_DBG_IWDG_STOP | DBGMCU_CR_DBG_TIM1_STOP | DBGMCU_CR_DBG_TIM2_STOP);
    IWDG->KR = 0x5555U; IWDG->PR = 4U; IWDG->RLR = 312U;
    IWDG->KR = 0xAAAAU; IWDG->KR = 0xCCCCU;
    return ok;
}
void board_start_control_tick(void) { TIM2->CR1 |= TIM_CR1_CEN; }
void board_watchdog_feed(void) { IWDG->KR = 0xAAAAU; }
void board_get_stats(board_stats_t *out) { uint32_t k = board_lock(); *out = stats; board_unlock(k); }
void DMA1_Channel1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma); }
void TIM1_BRK_IRQHandler(void)
{
    if (TIM1->SR & TIM_SR_BIF) {
#if PSU_BENCH_MODE
        /* BKE仍由硬件异步清MOE；只快照入口软件状态，计数在紧急关断后完成。 */
        uint32_t now = control_ms;
        uint32_t flags = (gate_enabled ? 1U : 0U) | (pwm_active ? 2U : 0U) |
                         (timer_mode == 1U ? 4U : 0U) | (board_bkin_good() ? 8U : 0U);
#endif
        board_emergency_off(PSU_F_BKIN);
#if PSU_BENCH_MODE
        if (!stats.bkin_irq_window) {
            stats.bkin_first_ms = now;
            stats.bkin_first_flags = flags;
        }
        if (stats.bkin_irq_total != 0xffffffffUL) ++stats.bkin_irq_total;
        if (stats.bkin_irq_window != 0xffffffffUL) ++stats.bkin_irq_window;
        stats.bkin_last_ms = now;
        stats.bkin_last_flags = flags;
#endif
        TIM1->SR = (uint16_t)~TIM_SR_BIF;
    }
}
void EXTI9_5_IRQHandler(void)
{
    if (EXTI->PR & EXTI_PR_PR5) {
        EXTI->PR = EXTI_PR_PR5;
#if PSU_USE_PHYSICAL_PG
        if (!board_pg_good() && gate_enabled) board_emergency_off(PSU_F_PD);
#endif
    }
}
void TIM1_UP_IRQHandler(void)
{
#if PSU_MAX_POWER
    TIM1->SR = (uint16_t)~TIM_SR_UIF; /* MaxPower 的定时器更新不启用 CPU 中断 */
#else
    uint32_t start = DWT->CYCCNT, packed = pwm_packed, elapsed;
#if PSU_PD_SUPPLY
    uint16_t fractions = pwm_fraction_packed;
#endif
    uint16_t c1, c2; psu_pwm_request_t request = {0};
    TIM1->SR = (uint16_t)~TIM_SR_UIF;
    if (!pwm_active) return;
    if (voltage_inhibit) packed = 0;
#if PSU_PD_SUPPLY
    if (voltage_inhibit || current_inhibit) { packed = 0; fractions = 0; }
    request.input_fraction_q7 = (uint8_t)fractions;
    request.boost_fraction_q7 = (uint8_t)(fractions >> 8);
#endif
    request.input_effective_ticks = (uint16_t)packed;
    request.boost_effective_ticks = (uint16_t)(packed >> 16);
    psu_modulate(&modulator, request, &c1, &c2);
    TIM1->CCR1 = c1; TIM1->CCR2 = c2;
    elapsed = DWT->CYCCNT - start;
    if (elapsed > stats.pwm_max_cycles) stats.pwm_max_cycles = elapsed;
    /* 服务结束时又出现更新事件，说明本次更新被拖到一个周期之后。单次可能是
     * 更高优先级中断占用导致的迟到（正常），连续 3 次才判为真超时；耗时本身
     * 超限则立即跳闸。 */
    if (elapsed > PSU_PWM_TICKS - 80U) board_timing_trip(1U, elapsed, TIM1->SR);
    else if (TIM1->SR & TIM_SR_UIF) {
        if (++timing_miss_pwm >= 3U) board_timing_trip(1U, elapsed, TIM1->SR);
    } else timing_miss_pwm = 0U;
#endif
}
#if PSU_MAX_POWER
void DMA1_Channel5_IRQHandler(void)
{
    uint32_t start = DWT->CYCCNT, flags = DMA1->ISR, elapsed;
    /* 两半都用完，说明错过补充期限；不继续使用可能陈旧的满功率占空比。 */
    if ((flags & DMA_ISR_TEIF5) ||
        (flags & (DMA_ISR_HTIF5 | DMA_ISR_TCIF5)) == (DMA_ISR_HTIF5 | DMA_ISR_TCIF5)) {
        board_emergency_off(PSU_F_TIMING); return;
    }
    DMA1->IFCR = DMA_IFCR_CGIF5;
    if (!pwm_active) return;
    if (flags & DMA_ISR_HTIF5) pwm_dma_fill(0);
    if (flags & DMA_ISR_TCIF5) pwm_dma_fill(PSU_PWM_DMA_WORDS / 2U);
    elapsed = DWT->CYCCNT - start;
    if (elapsed > stats.pwm_max_cycles) stats.pwm_max_cycles = elapsed;
    if (elapsed > PSU_PWM_TICKS * PSU_PWM_DMA_HALF_FRAMES - 120U ||
        (DMA1->ISR & (DMA_ISR_HTIF5 | DMA_ISR_TCIF5 | DMA_ISR_TEIF5)))
        board_emergency_off(PSU_F_TIMING);
}
void ADC1_2_IRQHandler(void)
{
    if (ADC1->SR & ADC_SR_AWD) {
        ADC1->SR = (uint32_t)~ADC_SR_AWD;
        if (pwm_active && synchronous_active) board_emergency_off(PSU_F_REVERSE);
    }
}
#endif
void TIM2_IRQHandler(void)
{
    uint32_t start = DWT->CYCCNT, elapsed;
    TIM2->SR = (uint16_t)~TIM_SR_UIF;
    /* 先给毫秒分频再累加，不能把整个32位4kHz计数直接除4：
     * 后者会在约12.4天时从1073741823ms突然跳到0，破坏超时差值。
     * 计数器本身回绕时分频相位仍成立，毫秒计数保持完整uint32回绕。
     */
    if (++control_ticks % (PSU_CONTROL_HZ / 1000U) == 0U) ++control_ms;
    app_control_tick(control_ms);
    elapsed = DWT->CYCCNT - start;
    if (elapsed > stats.control_max_cycles) stats.control_max_cycles = elapsed;
    /* 同 PWM：迟到可由更高优先级中断造成，连续 3 次错过更新才判超时。 */
    if (elapsed > SystemCoreClock / PSU_CONTROL_HZ * 4U / 5U)
        board_timing_trip(2U, elapsed, TIM2->SR);
    else if (TIM2->SR & TIM_SR_UIF) {
        if (++timing_miss_control >= 3U) board_timing_trip(2U, elapsed, TIM2->SR);
    } else timing_miss_control = 0U;
}
void SysTick_Handler(void) { HAL_IncTick(); }
void NMI_Handler(void)
{
    board_emergency_off(PSU_F_CLOCK);
    if (RCC->CIR & RCC_CIR_CSSF) RCC->CIR |= RCC_CIR_CSSC;
}
void HardFault_Handler(void) { board_timing_trip(4U, 0U, SCB->CFSR); for (;;) {} }
void MemManage_Handler(void) { HardFault_Handler(); }
void BusFault_Handler(void) { HardFault_Handler(); }
void UsageFault_Handler(void) { HardFault_Handler(); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}
