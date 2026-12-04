#ifndef WATCH_BRIGHTNESS_POLICY_H
#define WATCH_BRIGHTNESS_POLICY_H
/*
 *  自动亮度策略模块
 *
 * 调用者提供当前配置、ALS 观测、单调时间和可选的临时覆盖动作，
 * 并独占 brightness_policy_t 上下文，按周期调用策略处理函数。
 *
 * 策略先根据自动开关、手动覆盖和临时覆盖选择亮度来源。
 * 进入自动模式后，检查 ALS 状态、样本有效性、年龄和配置版本，
 * 对有效新样本执行中值滤波和档位滞回。ALS 失效时采用安全亮度，
 * 恢复后收齐连续有效的新样本，再按环境光调节。
 *
 * 策略对亮度目标执行发布限频，并限制自动跟踪时的单次变化幅度。
 * 输出包含本轮期望值、已发布目标、来源和原因。显示控制模块
 * 消费已发布目标，并负责确认屏幕实际亮度。
 *
 * 即使没有新 ALS 样本，调用者也应继续按周期调用，
 * 以推进样本过期判断、临时覆盖到期和待发布的亮度调整。
*/
#include <stdbool.h>
#include <stdint.h>

// 本轮读取 ALS 快照的结果，用于判断是否取得新的观测。
typedef enum
{
    BRIGHTNESS_ALS_UNAVAILABLE = 0,  // 服务未运行，或本轮没有可读取的数据源
    BRIGHTNESS_ALS_READ_OK,          // 成功复制快照，序号可能与上次相同
    BRIGHTNESS_ALS_READ_BUSY         // 暂时无法复制快照，例如快照锁忙
} brightness_als_read_t;

// ALS 传感器当前的运行状态。故障期间快照可能仍保留上一份成功样本。
typedef enum
{
    BRIGHTNESS_ALS_WAITING = 0,     // 尚未初始化完成，或正在等待首份样本
    BRIGHTNESS_ALS_READY,           // 传感器就绪，仍需检查样本年龄和估算结果
    BRIGHTNESS_ALS_TEMP_FAILED,     // 最近一次采样失败，服务将按退避间隔重试
    BRIGHTNESS_ALS_OFFLINE          // 连续失败后进入离线状态，等待重新探测
} brightness_als_state_t;

// 当前样本的照度估算分类，用于判断 lux_mlux 能否参与自动亮度计算
typedef enum
{
    BRIGHTNESS_ESTIMATE_INVALID = 0,  // 没有可用估算，或估算因其他原因无效
    BRIGHTNESS_ESTIMATE_OK,           // 双通道估算有效，可使用 lux_mlux
    BRIGHTNESS_ESTIMATE_ZERO_COUNTS,  // 两通道原始计数均为 0，有效照度为 0 mlux
    BRIGHTNESS_ESTIMATE_IR_DOMINANT,  // 红外占优，照度估算无效
    BRIGHTNESS_ESTIMATE_SATURATED     // 至少一个通道饱和，照度估算无效
} brightness_estimate_t;

// 本轮提交给亮度策略的临时覆盖动作。
typedef enum
{
    BRIGHTNESS_OVERRIDE_NONE = 0,     // 本轮无覆盖操作，已有临时覆盖按原计时继续
    BRIGHTNESS_OVERRIDE_START_TIMED,  // 启动一次限时手动覆盖
    BRIGHTNESS_OVERRIDE_CANCEL_TIMED  // 主动取消临时覆盖，再按当前配置决定亮度
} brightness_override_action_t;

// 自动亮度当前选定的档位，用于滞回判断和计算档位目标。
typedef enum
{
    BRIGHTNESS_BAND_DARK = 0,  // 暗档，目标亮度为 20%
    BRIGHTNESS_BAND_MIDDLE,    // 中档，目标亮度为 50%
    BRIGHTNESS_BAND_BRIGHT     // 亮档，目标亮度为 80%
} brightness_band_t;

// 当前亮度目标的来源，用于说明此刻由哪条策略控制亮度。
typedef enum
{
    BRIGHTNESS_SOURCE_FALLBACK = 0,     // 等待配置、自动预热或 ALS 失效时采用安全目标
    BRIGHTNESS_SOURCE_MANUAL,           // 自动亮度关闭，使用配置中的手动亮度
    BRIGHTNESS_SOURCE_LOCKED_OVERRIDE,  // 自动亮度开启，配置中的手动覆盖开关已打开
    BRIGHTNESS_SOURCE_TIMED_OVERRIDE,   // 临时手动覆盖正在生效
    BRIGHTNESS_SOURCE_AUTO              // 根据有效 ALS 样本自动调整亮度
} brightness_source_t;

// 本轮亮度决策的原因，用于区分配置等待、ALS 异常和自动预热。
typedef enum
{
    BRIGHTNESS_REASON_NONE = 0,              // 正常处理，无额外诊断原因
    BRIGHTNESS_REASON_WAIT_CONFIG,           // 尚未取得可用的配置目标
    BRIGHTNESS_REASON_BAD_CONFIG,            // 配置字段非法，例如手动亮度超出允许范围
    BRIGHTNESS_REASON_ALS_UNAVAILABLE,       // ALS 服务未运行，或当前没有可读取的数据源
    BRIGHTNESS_REASON_ALS_WAITING,           // 传感器尚未就绪，或仍在等待首份样本
    BRIGHTNESS_REASON_ALS_BUSY,              // 暂时无法复制快照，按缓存样本的年龄决定是否保持
    BRIGHTNESS_REASON_ALS_TEMP_FAILED,       // 最近一次采样失败，等待服务重试
    BRIGHTNESS_REASON_ALS_OFFLINE,           // 传感器已离线，等待重新探测
    BRIGHTNESS_REASON_ALS_STALE,             // 样本年龄达到过期阈值
    BRIGHTNESS_REASON_ALS_RAW_INVALID,       // 原始双通道样本未通过有效性检查
    BRIGHTNESS_REASON_ALS_CONFIG_MISMATCH,   // 样本的配置版本或采样参数与策略预期不符
    BRIGHTNESS_REASON_ALS_SATURATED,         // 至少一个光通道饱和，照度估算不可用
    BRIGHTNESS_REASON_ALS_IR_DOMINANT,       // 红外占优，照度估算不可用
    BRIGHTNESS_REASON_ALS_LUX_INVALID,       // 照度估算因其他原因无效
    BRIGHTNESS_REASON_ALS_OLD_SEQ,           // 收到早于最近已见序号的样本，忽略该样本
    BRIGHTNESS_REASON_AUTO_WARMUP            // 正在等待足够的连续有效新样本
} brightness_reason_t;

// ALS 观测输入，包含本轮读取结果、器件状态和最近样本的内容。
typedef struct
{
    brightness_als_read_t read;         // 本轮是否成功取得快照
    brightness_als_state_t state;       // 快照中的传感器运行状态
    brightness_estimate_t estimate;     // 该样本的照度估算分类

    bool status_valid;              // 服务已有完整的 last-good 样本
    bool sample_valid;              // 原始样本完整且通过驱动检查
    bool stale;                     // 传感器服务已将该样本判为过期
    bool lux_valid;                 // 样本的照度估算可用
    bool saturated;                 // 至少一个光通道达到饱和

    uint32_t seq;                   // ALS 样本序号，0 是合法回绕值
    uint32_t sample_ms;             // 样本读取完成时刻，与 now_ms 使用同一单调时基
    uint32_t status_config_version; // 服务状态记录的最近成功样本配置版本
    uint32_t sample_config_version; // 样本自身携带的配置版本
    uint32_t lux_mlux;              // 照度估算值，单位 mlux，需通过有效性检查才使用

    uint16_t gain;                  // 样本的实际增益倍数，例如 1 表示 1X
    uint16_t integration_ms;        // 样本的积分时间，单位 ms
    uint16_t repeat_ms;             // 传感器的测量更新周期，单位 ms
} brightness_als_input_t;


// 一轮策略计算的完整输入，包含当前设置、ALS 观测和可选的临时覆盖动作。
typedef struct
{
    uint32_t now_ms;                // 本轮计算时刻，单位为单调时钟 ms
    bool config_valid;              // app 已选定可用的配置目标
    bool auto_enabled;              // 当前配置是否开启自动亮度
    bool locked_override;           // 自动模式下是否使用持久手动覆盖
    uint8_t manual_pct;             // 配置中的手动亮度，合法范围 1～100

    brightness_als_input_t als;     // 本轮 ALS 观测副本

    brightness_override_action_t override_action; // 本轮的临时覆盖动作
    uint8_t override_pct;           // 临时覆盖亮度，仅 START_TIMED 使用，合法范围 1～100
} brightness_policy_input_t;


// 一轮策略计算的输出，供后续模块读取亮度目标，并用于回放诊断。
typedef struct
{
    uint32_t target_seq;            // 首次发布或已发布目标数值变化时递增
    uint8_t target_pct;             // 经限频和斜率处理后已发布的亮度目标
    uint8_t requested_pct;          // 本轮策略希望达到的亮度，可用于观察尚未完成的调整
    bool target_changed;            // 本轮是否首次发布，或更新了已发布目标的数值

    brightness_source_t source;     // 本轮 requested_pct 的来源，可先于 target_pct 更新
    brightness_reason_t reason;     // 本轮决策的诊断原因，例如过期回退或自动预热
    brightness_band_t band;         // 策略记录的自动档位，手动时仅供诊断

    bool age_known;                 // 是否有可用于计算样本年龄的时间戳
    uint32_t age_ms;                // 样本年龄，单位 ms，仅 age_known 为 true 时有效
    bool filtered_valid;            // 当前滤波值是否可用于自动档位判断
    uint32_t filtered_mlux;         // 三样本中值，单位 mlux，仅 filtered_valid 为 true 时有效
    uint8_t window_count;           // 窗口内已收集的有效新样本数，范围 0～3
    uint32_t override_remaining_ms; // 临时覆盖的剩余时间，单位 ms，0 表示当前无有效临时覆盖
} brightness_policy_output_t;

// 亮度策略的跨轮状态，由调用者独占，只在同一执行上下文中读写。
typedef struct
{
    bool seq_known;                 // 是否已记录过样本序号，true 时 last_seq 有效
    uint32_t last_seq;              // 最近观察到的样本序号，跨故障和模式切换保留

    bool has_usable_sample;         // 是否保留了可用于计算年龄的有效样本时间
    uint32_t usable_sample_ms;      // 最近有效样本的采样时刻，快照锁忙时用它继续计算年龄

    bool auto_active;               // 上一轮是否进入自动策略分支，包含预热和故障回退
    brightness_band_t band;         // 当前自动档位，下一轮用它选择升档或降档阈值
    uint32_t window[3];             // 最近的有效照度样本，单位 mlux，按从旧到新排列
    uint8_t window_count;           // 窗口内的有效样本数，达到 3 后可计算中值
    uint32_t window_sample_ms;      // 最后一份入窗样本的采样时刻，用于判断采样间隔
    uint32_t filtered_mlux;         // 最近算出的三样本中值，窗口凑满后才使用

    bool timed_override_active;     // 是否已启动临时覆盖，需要继续检查到期或取消
    uint8_t timed_override_pct;     // 临时覆盖指定的亮度百分比
    uint32_t override_start_ms;     // 临时覆盖开始的单调时刻，用于计算剩余时间

    bool target_published;          // 是否已首次发布亮度目标
    uint8_t target_pct;             // 上次发布的亮度目标，也是下一次斜率计算的起点
    uint32_t target_seq;            // 首次发布或目标数值变化时递增
    uint32_t last_publish_ms;       // 上次发布目标的单调时刻，用于计算限频间隔
} brightness_policy_t;

void brightness_policy_init(brightness_policy_t *policy);

bool brightness_policy_step(brightness_policy_t *policy,const brightness_policy_input_t *input,
                            brightness_policy_output_t *output);

#endif