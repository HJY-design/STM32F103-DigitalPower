#ifndef PSU_CONFIG_H
#define PSU_CONFIG_H

/* 默认检查版。Control/MaxPower 编译目标设为1；上电仍默认关闭输出。 */
#ifndef PSU_ENABLE_CONTROL
#define PSU_ENABLE_CONTROL 0
#endif
#ifndef PSU_MAX_POWER
#define PSU_MAX_POWER 0
#endif
#ifndef PSU_BENCH_MODE
#define PSU_BENCH_MODE 0
#endif
#ifndef PSU_BENCH_FULL_RANGE
#define PSU_BENCH_FULL_RANGE 0
#endif
#ifndef PSU_BENCH_12V
#define PSU_BENCH_12V 0
#endif
#ifndef PSU_BENCH_HIGH_POWER
#define PSU_BENCH_HIGH_POWER 0
#endif
#ifndef PSU_PD_SUPPLY
#define PSU_PD_SUPPLY 0
#endif
#ifndef PSU_BENCH_CURRENT_CAL
#define PSU_BENCH_CURRENT_CAL 0
#endif
#if PSU_BENCH_CURRENT_CAL && (!PSU_PD_SUPPLY || !PSU_BENCH_MODE)
#error Current calibration requires the full-range asynchronous bench build
#endif
/* 台式测试沿用PD控制，但输入资格来自ADC，不声称PD协商成功。 */
#define PSU_USE_PHYSICAL_PG (!PSU_BENCH_MODE || (PSU_PD_SUPPLY && !PSU_BENCH_CURRENT_CAL))
#if PSU_PD_SUPPLY && (!PSU_BENCH_12V || !PSU_BENCH_FULL_RANGE || PSU_MAX_POWER)
#error PDControl requires the full-range 100kHz asynchronous control build
#endif
#if PSU_BENCH_MODE && (!PSU_ENABLE_CONTROL || (PSU_MAX_POWER && !PSU_BENCH_HIGH_POWER))
#error BenchControl requires the ordinary 1kHz control build
#endif
#if PSU_BENCH_HIGH_POWER && (!PSU_BENCH_MODE || !PSU_BENCH_FULL_RANGE || !PSU_MAX_POWER)
#error High power bench requires the DMA/synchronous build and full bench qualification
#endif
#if PSU_BENCH_FULL_RANGE && !PSU_BENCH_MODE
#error Full-range bench qualification requires PSU_BENCH_MODE
#endif
#if PSU_BENCH_12V && !PSU_BENCH_FULL_RANGE
#error 12V input qualification requires a full bench control build
#endif

/* 以下是首板调试参考参数，集中修改，不能据此认定硬件额定性能。 */
#define PSU_CLOCK_HZ               72000000UL
#if PSU_BENCH_MODE && !PSU_BENCH_FULL_RANGE
/* 仅供20V限流台式源首板测试；不读取/保存Flash设置，不证明PD协商。 */
#define PSU_PWM_HZ                 100000UL
#define PSU_CURRENT_MAX_MA         100
#define PSU_OUTPUT_LIMIT_MW        500
#define PSU_INPUT_LIMIT_MW         4000
#define PSU_SOFT_OCP_OUT_MA        250
#define PSU_SOFT_OCP_IN_MA         200
#define PSU_MAX_BOOST_TICKS        432U
#define PSU_CONTROL_HZ             1000UL
#define PSU_CURRENT_AVERAGE_BATCHES 6U
/* 单次台式短测最多5s，包含预充等待；本地关断不依赖串口连接。 */
#define PSU_BENCH_TIMEOUT_MS       5000U
#define PSU_DEFAULT_VOLTAGE_MV     2000
#define PSU_DEFAULT_CURRENT_MA     100
#else
#if PSU_BENCH_FULL_RANGE
/* 用户要求启动后持续运行；0仅关闭时长限制，故障关断仍有效。 */
#define PSU_BENCH_TIMEOUT_MS       0U
#if PSU_BENCH_12V || PSU_BENCH_HIGH_POWER
#define PSU_DEFAULT_VOLTAGE_MV     2000
#else
#define PSU_DEFAULT_VOLTAGE_MV     5000
#endif
#define PSU_DEFAULT_CURRENT_MA     100
#else
#define PSU_DEFAULT_VOLTAGE_MV     5000
#define PSU_DEFAULT_CURRENT_MA     300
#endif
#if PSU_MAX_POWER
/* MaxPower 是另一个编译目标；原 Control 的限值和开关行为保持原值。 */
#define PSU_PWM_HZ                 200000UL
#if PSU_BENCH_HIGH_POWER
/* 现板R39=16k/L1=22uH；45W只是预算上限，实际还受峰值/输入/温度限制。 */
#define PSU_CURRENT_MAX_MA         3000
#define PSU_OUTPUT_LIMIT_MW        45000
#define PSU_INPUT_LIMIT_MW         55000
#define PSU_SOFT_OCP_OUT_MA        3500
#else
#define PSU_CURRENT_MAX_MA         5000
#define PSU_OUTPUT_LIMIT_MW        61000
#define PSU_INPUT_LIMIT_MW         65500
#define PSU_SOFT_OCP_OUT_MA        5600
#endif
#define PSU_SOFT_OCP_IN_MA         (PSU_PD_CONTRACT_MA + 300)
#define PSU_MAX_BOOST_TICKS        216U
#define PSU_CONTROL_HZ             4000UL
#define PSU_CURRENT_AVERAGE_BATCHES 2U
#else
#define PSU_PWM_HZ                 100000UL
#if PSU_BENCH_12V
/* 12V台式验证版；20W为软件预算，不是已验证的持续额定功率。 */
#if PSU_PD_SUPPLY
/* 兼容输入窗口不代表PD合同或实板额定值；实际预算按VIN分档。 */
#define PSU_CURRENT_MAX_MA         4000
#define PSU_OUTPUT_LIMIT_MW        45000
#define PSU_INPUT_LIMIT_MW         56000
#define PSU_SOFT_OCP_IN_MA         3500
#define PSU_SOFT_OCP_OUT_MA        4500
#else
#define PSU_CURRENT_MAX_MA         2000
#define PSU_OUTPUT_LIMIT_MW        20000
#define PSU_INPUT_LIMIT_MW         25000
#define PSU_SOFT_OCP_IN_MA         2500
#define PSU_SOFT_OCP_OUT_MA        2500
#endif
/* 输入桥仍预留自举时间；12V升30V需约66%以上的升压占空比。
 * 72%覆盖10.8V输入端点与整流压降，保持Q4每周期有明确关断区间。 */
#if PSU_PD_SUPPLY
/* 6.5V至31V指令需约591/720；600仍留120tick=1.67us关断窗口。
 * 此处仅保证调制范围，低压满升压的温升/瞬态须实测。 */
#define PSU_MAX_BOOST_TICKS        600U
#else
#define PSU_MAX_BOOST_TICKS        518U
#endif
#else
#define PSU_CURRENT_MAX_MA         1000
#define PSU_OUTPUT_LIMIT_MW        20000
#define PSU_INPUT_LIMIT_MW         25000
#define PSU_SOFT_OCP_IN_MA         2000
#define PSU_SOFT_OCP_OUT_MA        1500
#define PSU_MAX_BOOST_TICKS        432U
#endif
#define PSU_CONTROL_HZ             1000UL
#define PSU_CURRENT_AVERAGE_BATCHES 6U
#endif
#endif
#if PSU_PD_SUPPLY
/* 3A是当前保守的软件源电流假设，尚未读取PD合同。20V/3.25A来自
 * MDY-12-EF铭牌，不代表当前线材已协商到65W。辅助支路绕过R14：
 * 预留2W给辅助/前端损耗，再在主路输入闭环内留500mW余量。
 * 这些均为预算假设，须在IIN校准后验证，不是输入功率计量结果。 */
#define PSU_PD_CONTROL_REVISION     11
#define PSU_PD_POWER_CURRENT_FILTER_DIV 8
#ifndef PSU_PD_TOP_OUTPUT_MW
#define PSU_PD_TOP_OUTPUT_MW        50000
#endif
#ifndef PSU_PD_TOP_INPUT_MW
#define PSU_PD_TOP_INPUT_MW         56000
#endif
#ifndef PSU_PD_SOURCE_CURRENT_MA
#define PSU_PD_SOURCE_CURRENT_MA    3000
#endif
#ifndef PSU_PD_SOURCE_CAP_MW
#define PSU_PD_SOURCE_CAP_MW        65000
#endif
#define PSU_PD_SOURCE_RESERVE_MW    2000
#define PSU_PD_INPUT_HEADROOM_MW    500
#define PSU_PD_INPUT_KP_Q10         512
#define PSU_PD_INPUT_KI_Q16         6553
/* 4A为待实板验收的设定上限，仍受电压分档/功率预算限制。
 * 输出最新ADC批次4.3A先暂停，平均4.5A锁存；输入软件OCP仍3.5A。
 * 该快路径不能捕获所有电流尖峰，独立BKIN仍保留。 */
#define PSU_PD_FAST_IOUT_MA         4300
#ifndef PSU_PD_FAST_IIN_MA
#define PSU_PD_FAST_IIN_MA          3000
#endif
#define PSU_PD_CURRENT_FOLDBACK_MV  100
#define PSU_PD_RECOVERY_TRACK_TICKS 5U
#define PSU_PD_RECOVERY_LEARN_TICKS 32U
#define PSU_PD_RECOVERY_BIAS_MAX_MV 1500
#define PSU_PD_RECOVERY_SMALL_MV    200
#define PSU_PD_RECOVERY_SAG_MV      400
/* 小超调由原+50mV ADC快路径自行暂停/释放，不再整1ms切断。
 * 明显超调仍使用外环全停；独立OVP锁存门限不变。 */
#define PSU_PD_FULL_PAUSE_MARGIN_MV 200
#endif
#define PSU_PWM_TICKS              (PSU_CLOCK_HZ / PSU_PWM_HZ)
#define PSU_DEAD_TICKS             22U       /* 22/72MHz = 305.6ns，DTG 第一档 */
/* PWM2/CH1N 的关断帧避开 CCR1=0 端点。RM0008 14.3.11：
 * 小于死区的有效脉冲不会输出；1 tick < 22 tick，Q4仍应关闭。
 * 必须同时保留CC1E/CC1NE与死区；实板波形仍需单独验证。 */
#if PSU_MAX_POWER
/* 200kHz同步整流目标先保留已建模的端点；1 tick会改变Q3的续流窗口，
 * 负载阶跃模型出现OCP，不能把100kHz异步版实板修复直接套用到这里。 */
#define PSU_Q4_OFF_COMPARE         0U
#else
#define PSU_Q4_OFF_COMPARE         1U
#endif
#if !PSU_MAX_POWER && (PSU_Q4_OFF_COMPARE >= PSU_DEAD_TICKS || PSU_Q4_OFF_COMPARE == 0)
#error Q4 off compare must be nonzero and strictly shorter than dead time
#endif
#define PSU_ANCHOR_TICKS           640U      /* 输入桥预留自举刷新时间 */
#define PSU_MIN_EFFECTIVE_PULSE    45U       /* 小指令用每周期脉冲密度调制 */
#define PSU_VOLTAGE_MIN_MV          2000
#if PSU_BENCH_MODE && !PSU_BENCH_FULL_RANGE
#define PSU_VOLTAGE_MAX_MV          5000
#define PSU_OVP_ABSOLUTE_MV         6500
#define PSU_OVP_MARGIN_MV           500
#else
#define PSU_VOLTAGE_MAX_MV          30000
#define PSU_OVP_ABSOLUTE_MV         31500
#define PSU_OVP_MARGIN_MV           1200
#endif
#define PSU_CURRENT_MIN_MA         50
#if PSU_PD_SUPPLY
#define PSU_INPUT_MIN_MV            6500
#define PSU_INPUT_MAX_MV            23000
#elif PSU_BENCH_HIGH_POWER
/* 限流台式源验证12V与20V；源能力仍须人工确认，不能由ADC推断PDO。 */
#define PSU_INPUT_MIN_MV            10800
#define PSU_INPUT_MAX_MV            21500
#elif PSU_BENCH_12V
#define PSU_INPUT_MIN_MV            10800
#define PSU_INPUT_MAX_MV            13500
#else
#define PSU_INPUT_MIN_MV            18500
#define PSU_INPUT_MAX_MV            21500
#endif
#define PSU_REGULATION_GUARD_MV     50 /* 最终目标以上的卸载脉冲抑制门限 */
#define PSU_REVERSE_LIMIT_MA        (-200)
#define PSU_OTP_CENTIC              8000
#define PSU_OTP_RELEASE_CENTIC      7000
/* 配套硬件：2026-10-16导出已核对R44=1kΩ跨Q5 S-D，
 * C39=2.2µF接S-G，R32标注1kΩ；实装阻值/额定和浪涌仍待上板验证。
 * PG和本次请求均等待250ms，然后保持PA15低至少2.5s进行被动预充。
 * 1kΩ与实装29kΩ采样分压使19V源约读18.37V，预充下限用18.0V；
 * 开Q5后仍须通过18.5～21.5V检查。等待/ADC检查不证明浪涌或SOA合格。
 */
#define PSU_PD_DEBOUNCE_MS          250U
#define PSU_PRECHARGE_MS            2500U
#define PSU_PRECHARGE_TIMEOUT_MS    5000U
#if PSU_PD_SUPPLY
/* VIN在Q5后。接通前仅作预充下限检查，接通后另验6.5~23V和稳定性。
 * 不能用Q5关闭时的VIN判断充电头的输出档位。 */
#define PSU_PRECHARGE_VIN_MIN_MV    5500
#elif PSU_BENCH_12V || PSU_BENCH_HIGH_POWER
/* 本板在适配器接入、Q5关闭时ADC约9.7V；12V模式先要求9V预充
 * 和原有稳定时间，Q5接通后仍必须达到10.8V。
 * 不把20V测试中未查明的接通前压降外推成12V的实测结果。 */
#define PSU_PRECHARGE_VIN_MIN_MV    9000
#elif PSU_BENCH_MODE
/* 2026-11-08台式源实测20.3V/17mA，Q5关闭时ADC报告VIN-PWR约14.8V；
 * 压降来源尚未确认。仅Bench将接通前资格门槛设为14V，保持2.5s预充与50ms稳定检查。
 * Q5接通后仍须达到18.5~21.5V才允许自举/主PWM；正式版预充门槛仍为18V。 */
#define PSU_PRECHARGE_VIN_MIN_MV    14000
#else
#define PSU_PRECHARGE_VIN_MIN_MV    18000
#endif
#define PSU_PRECHARGE_STABLE_MS     50U
#define PSU_INPUT_SETTLE_MS         300U
#define PSU_INPUT_STABLE_MS         100U
#define PSU_INPUT_STABLE_DELTA_MV   500
#define PSU_INPUT_SETTLE_TIMEOUT_MS 2000U
#define PSU_BOOTSTRAP_MS            2U
#define PSU_ADC_STALE_MS            5U
#define PSU_CONTROL_STALE_MS        10U /* 主循环使用独立SysTick检查控制ISR心跳。 */
#define PSU_SOFTSTART_MV_PER_MS     5
#define PSU_ZERO_SAMPLES            32U

/* 定点 PI：输出单位是“等效输出电压 mV”，而不是直接占空比。 */
#if PSU_MAX_POWER
#define PSU_CV_KP_Q10               51       /* 约0.05，先降低外环带宽 */
#define PSU_CV_KI_Q16               131      /* 约8/s @4kHz */
#define PSU_CC_KP_Q10               51       /* 约0.05mV/mA */
#define PSU_CC_KI_Q16               655      /* 约40mV/(mA*s) @4kHz */
#else
#if PSU_PD_SUPPLY
/* 修订10降低比例项实板收益有限、抑制波动增加；恢复已验证的比例项。
 * 脉动电流的功率预算与用户瞬时限流在regulate中分别计算。 */
#define PSU_CV_KP_Q10               256      /* Kp = 0.25 */
#else
#define PSU_CV_KP_Q10               256      /* Kp = 0.25 */
#endif
#define PSU_CV_KI_Q16               1311     /* Ki ≈20/s @1kHz */
#define PSU_CC_KP_Q10               2048     /* 2mV/mA */
#define PSU_CC_KI_Q16               6554     /* 100mV/(mA*s) @1kHz */
#endif

#define PSU_ADC_CHANNELS           6U
#define PSU_ADC_SCANS_PER_HALF     4U
#define PSU_ADC_HALF_WORDS         (PSU_ADC_CHANNELS * PSU_ADC_SCANS_PER_HALF)
#define PSU_ADC_DMA_WORDS          (PSU_ADC_HALF_WORDS * 2U)
#define PSU_ADC_FULL_SCALE         4095U
#define PSU_GAIN_ONE_Q15           32768UL
/* 实装R18/R20改为27kΩ 1%，R19/R21仍为2kΩ，电压倍率14.5。
 * 实装分压/分流改变时先改这里，再做小幅实测增益校准。
 */
#define PSU_VIN_DIVIDER_TOP_OHM    27000UL
#define PSU_VIN_DIVIDER_LOW_OHM    2000UL
#define PSU_VOUT_DIVIDER_TOP_OHM   27000UL
#define PSU_VOUT_DIVIDER_LOW_OHM   2000UL
#define PSU_IIN_SHUNT_UOHM         2000UL
#define PSU_IOUT_SHUNT_UOHM        2000UL
#define PSU_CURRENT_AMP_GAIN       50UL
#define PSU_IIN_UV_PER_MA          (PSU_IIN_SHUNT_UOHM * PSU_CURRENT_AMP_GAIN / 1000UL)
#define PSU_IOUT_UV_PER_MA         (PSU_IOUT_SHUNT_UOHM * PSU_CURRENT_AMP_GAIN / 1000UL)
#define PSU_VREFINT_DEFAULT_UV     1200000UL

/* 高功率版的输入/峰值预算。PG 只给出状态，不告诉 MCU 实际 PDO 电流。
 * 先按 20V/3A 工作；只有确认充电器、线材和协议均支持后才改为 3350mA。
 * AUX 是辅助电源预留，EFFICIENCY 是预算假设，均应在实板上复核。
 */
#ifndef PSU_PD_CONTRACT_MA
#define PSU_PD_CONTRACT_MA         3000
#endif
#define PSU_SOURCE_MAX_MW          67000
#define PSU_AUX_RESERVE_MW          1500
#define PSU_BUDGET_EFFICIENCY_PERMILLE 920
#define PSU_INPUT_LOOP_HEADROOM_MW 500
#define PSU_INPUT_HARD_MARGIN_MW   5000
#define PSU_DERATE_START_CENTIC     6500
#ifndef PSU_L_REFERENCE_NH
#define PSU_L_REFERENCE_NH         22000UL
#endif
#ifndef PSU_L_MIN_NH
#define PSU_L_MIN_NH               17600UL /* 参考值减 20%，不代表最终电感 */
#endif
#define PSU_BKIN_TOP_OHM           10000UL /* R38 */
#ifndef PSU_BKIN_BOTTOM_OHM
#define PSU_BKIN_BOTTOM_OHM        16000UL /* R39，必须与实际焊接值一致 */
#endif
#define PSU_PEAK_MARGIN_MA         500     /* 静态门限下预留；不是延迟最坏值保证 */
#define PSU_SYNC_ENTER_VALLEY_MA   400
#define PSU_SYNC_HOLD_VALLEY_MA    200
#define PSU_SYNC_CONFIRM_MS        16U
#define PSU_SYNC_RETRY_MS          20U
#define PSU_RECTIFIER_ENTRY_DROP_MV 650 /* 转入同步时减少的等效指令，按实测体二极管压降校正 */
#define PSU_DEAD_PATH_FEEDFORWARD_MV 100 /* 二极管在死区送能的参考补偿，需实测 */
#define PSU_MODEL_PATH_MOHM        50   /* 两桥+电感的参考等效电阻，需实测 */
#define PSU_CURRENT_CEILING_KP_Q10 51   /* 约0.05mV/mA，限制突发的电感过驱动 */
#define PSU_START_CURRENT_MA       300
#define PSU_CURRENT_RAMP_MA_PER_MS 2
#define PSU_COMMAND_RISE_MV_PER_MS 20
#define PSU_INPUT_KP_Q10           512      /* 输入预算环：0.5mV/mA */
#define PSU_INPUT_KI_Q16           1638     /* 约100mV/(mA*s) @4kHz */
#define PSU_RIPPLE_BUCK_NEIGHBORS  12U
#define PSU_RIPPLE_BOOST_NEIGHBORS 6U
#define PSU_FAST_SYNC_MIN_MA       100
/* 输入桥高侧延长导通，间歇刷新自举；低侧有效刷新约 0.5us。
 * 输出桥小升压脉冲每至多 8 周期刷新一次；严禁删掉刷新改成永久高侧 ON。
 */
#define PSU_INPUT_REFRESH_OFF_TICKS 58U
#define PSU_INPUT_REFRESH_LOSS_TICKS (PSU_INPUT_REFRESH_OFF_TICKS + PSU_DEAD_TICKS)
#define PSU_INPUT_REGULAR_MAX_TICKS (PSU_PWM_TICKS - PSU_INPUT_REFRESH_LOSS_TICKS)
#define PSU_INPUT_MAX_EFFECTIVE_TICKS (PSU_PWM_TICKS - (PSU_INPUT_REFRESH_LOSS_TICKS + 7U) / 8U)
#define PSU_OUTPUT_REFRESH_AVG_TICKS ((PSU_MIN_EFFECTIVE_PULSE + 7U) / 8U)
#define PSU_PWM_DMA_HALF_FRAMES     8U
#define PSU_PWM_DMA_WORDS           (PSU_PWM_DMA_HALF_FRAMES * 4U)

/* 防止单独改频率/分流参数后形成静默错误。单位为ms的状态机不随采样率漂移。 */
#if (!PSU_MAX_POWER && PSU_CONTROL_HZ != 1000UL) || (PSU_MAX_POWER && PSU_CONTROL_HZ != 4000UL)
#error Update control timebase, debounce, PI and ramp together before changing CONTROL_HZ
#endif
#if PSU_DEAD_TICKS > 127U || (!PSU_MAX_POWER && (PSU_ANCHOR_TICKS >= PSU_PWM_TICKS || PSU_ANCHOR_TICKS <= PSU_DEAD_TICKS))
#error Invalid first-range deadtime or PWM/bootstrap timing
#endif
#if PSU_MAX_BOOST_TICKS + PSU_DEAD_TICKS >= PSU_PWM_TICKS
#error Boost compare must leave a per-cycle off interval
#endif
#if PSU_MAX_POWER && (PSU_PWM_TICKS != 360U || PSU_INPUT_REFRESH_OFF_TICKS != 58U || PSU_DEAD_TICKS != 22U || PSU_MIN_EFFECTIVE_PULSE != 45U)
#error Regenerate the ripple table and verify PWM scheduling after timing changes
#endif
#if PSU_BKIN_BOTTOM_OHM <= PSU_BKIN_TOP_OHM || PSU_L_MIN_NH == 0 || PSU_PD_CONTRACT_MA <= 0 || PSU_BUDGET_EFFICIENCY_PERMILLE > 1000
#error Invalid power budget, inductance or positive BKIN threshold
#endif
#if PSU_VIN_DIVIDER_LOW_OHM == 0 || PSU_VOUT_DIVIDER_LOW_OHM == 0 || PSU_IIN_UV_PER_MA == 0 || PSU_IOUT_UV_PER_MA == 0
#error ADC divider and current conversion scales must be positive
#endif
#if PSU_PD_DEBOUNCE_MS == 0U || PSU_INPUT_SETTLE_MS == 0U || PSU_BOOTSTRAP_MS == 0U
#error Startup stage waits must be nonzero
#endif
#if PSU_PRECHARGE_MS == 0U || PSU_PRECHARGE_STABLE_MS == 0U || PSU_PRECHARGE_TIMEOUT_MS <= (PSU_PRECHARGE_MS + PSU_PRECHARGE_STABLE_MS)
#error Precharge needs nonzero wait/stability times and a longer timeout
#endif
#if PSU_PRECHARGE_VIN_MIN_MV <= 0 || PSU_PRECHARGE_VIN_MIN_MV > PSU_INPUT_MIN_MV
#error Precharge threshold must allow the passive resistor voltage drop
#endif

/* 后两页用于双备份保存参数；GCC/Keil 链接文件均保留这 2KB。 */
#define PSU_NV_PAGE0               0x0800F800UL
#define PSU_NV_PAGE1               0x0800FC00UL
#define PSU_NV_PAGE_BYTES          1024UL

#endif


