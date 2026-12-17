#ifndef WATCH_HEALTH_POLICY_H
#define WATCH_HEALTH_POLICY_H

#include <stdbool.h>
#include <stdint.h>

/* 每个监测项最多追踪一项当前义务。可以并行的阶段使用不同项。 */
typedef enum
{
    HEALTH_LANE_IMU = 0,         // 惯性传感器的采样进展。
    HEALTH_LANE_MAG,             // 磁力计的采样进展。
    HEALTH_LANE_ALS,             // 环境光传感器的采样进展。
    HEALTH_LANE_MOTION,          // 运动服务消费样本和推进计步的情况。
    HEALTH_LANE_APP,             // App 线程处理已接收事件的进展。
    HEALTH_LANE_UI,              // UI 线程处理界面工作的进展。
    HEALTH_LANE_DISPLAY_SUBMIT,  // 面板转换请求等待提交或受理的阶段。
    HEALTH_LANE_DISPLAY_RESULT,  // 已受理的面板转换请求等待执行结果的阶段。
    HEALTH_LANE_BLE_RX,          // BLE 接收工作的处理进展。
    HEALTH_LANE_BLE_TX,          // BLE RESULT 向 SDK 提交的进展。
    HEALTH_LANE_CONFIG_PICK,     // 配置工作线程取走待保存批次的进展。
    HEALTH_LANE_CONFIG_COMMIT,   // 已取走的配置批次提交到存储的进展。
    HEALTH_LANE_BLE_STATUS_TX,   // BLE STATUS 向 SDK 提交的进展。
    HEALTH_LANE_COUNT            // 监测项总数，也用于表示报告没有主要异常项。
} health_lane_t;

/* 数值顺序用于汇总。多个监测项同时异常时，保留各项独立结果。 */
typedef enum
{
    HEALTH_LEVEL_NORMAL = 0,           // 工作正常、合法空闲或仍在允许期限内等待。
    HEALTH_LEVEL_STARTING,             // 处于启动宽限内，等待业务就绪。
    HEALTH_LEVEL_DEGRADED,             // 存在观测缺口、退避或上游阻塞等降级情况。
    HEALTH_LEVEL_RECOVERABLE_FAILURE,  // 工作已有失败终态，或终态在期限之后发生。
    HEALTH_LEVEL_CRITICAL_STALL        // 启动或待办已到期限，仍缺少预期进展。
} health_level_t;

typedef enum
{
    HEALTH_REASON_NONE = 0,             // 本轮没有记录具体原因。
    HEALTH_REASON_DISABLED,             // 该监测项未启用。
    HEALTH_REASON_WAIT_STARTUP,         // 启动宽限内，正在等待就绪。
    HEALTH_REASON_STARTUP_TIMEOUT,      // 启动宽限已到，业务仍处于启动状态。
    HEALTH_REASON_NO_WORK,              // 当前没有待处理的工作。
    HEALTH_REASON_WAIT_WORK,            // 已有待办，仍在原期限内等待结果。
    HEALTH_REASON_BACKOFF,              // 当前处于重试退避。
    HEALTH_REASON_UPSTREAM_BLOCKED,     // 当前在等待上游条件满足。
    HEALTH_REASON_OBSERVATION_MISSING,  // 本轮没有取得快照。
    HEALTH_REASON_OBSERVATION_INVALID,  // 快照中的字段或时间关系违反判定约定。
    HEALTH_REASON_TERMINAL_MISSING,     // 已追踪的待办消失或被替换，缺少匹配的终态。
    HEALTH_REASON_COMPLETED,            // 工作在期限内成功完成。
    HEALTH_REASON_CANCELLED,            // 工作在期限内取消。
    HEALTH_REASON_WORK_FAILED,          // 工作在期限内返回了失败终态。
    HEALTH_REASON_WORK_TIMEOUT,         // 待办到期时仍没有终态。
    HEALTH_REASON_TERMINAL_LATE,        // 终态实际发生时间超过原截止期限。
    HEALTH_REASON_PROGRESS_CURRENT,     // 已有进展锚点，仍在预算内。
    HEALTH_REASON_PROGRESS_TIMEOUT,     // 连续业务到期仍无新进展。
    HEALTH_REASON_RECOVERY_TIMEOUT,     // 原重试时点及恢复余量均已到期。
    HEALTH_REASON_SOURCE_FAULT          // 来源明确报告自身故障。
} health_reason_t;

/* 本轮必须是一次真实取样。取样失败时使用 MISSING。 */
typedef enum
{
    HEALTH_VIEW_MISSING = 0,  // 本轮未取到业务快照。
    HEALTH_VIEW_STARTING,     // 快照显示业务仍在初始化。
    HEALTH_VIEW_READY         // 快照显示业务已就绪，可核对待办和终态。
} health_view_state_t;

/* 由业务所有者说明本轮允许怎样等待。 */
typedef enum
{
    HEALTH_MODE_RUNNING = 0,      // 业务处于运行模式。
    HEALTH_MODE_IDLE,             // 业务允许空闲，当前可以没有待办。
    HEALTH_MODE_BACKOFF,          // 业务按退避策略等待重试。
    HEALTH_MODE_UPSTREAM_BLOCKED, // 业务允许等待上游条件就绪。
    HEALTH_MODE_SOURCE_FAULT      // 连续进展来源明确报告自身故障。
} health_mode_t;

typedef enum
{
    HEALTH_TERMINAL_NONE = 0,  // 本轮没有可关联的终态记录。
    HEALTH_TERMINAL_SUCCESS,   // 该笔工作已成功完成。
    HEALTH_TERMINAL_FAILED,    // 该笔工作以失败结束。
    HEALTH_TERMINAL_CANCELLED  // 该笔工作已取消。
} health_terminal_kind_t;

typedef struct
{
    uint32_t generation;  // 业务代际，例如 BLE 连接代际或运动运行代际。
    uint32_t id;          // 本监测项内的请求号、待保存批次号或待办序号。
} health_key_t;

typedef struct
{
    health_key_t key;       // 这笔待办的代际和 ID。
    uint32_t started_tick;  // 业务所有者记录的待办实际起始 tick。
    uint32_t budget_ticks;  // 这笔待办允许的耗时，有效范围为 1～0x7fffffff tick。
} health_work_t;

typedef struct
{
    health_terminal_kind_t kind;   // 完成、失败或取消。NONE 表示本轮没有可关联的终态。
    health_work_t work;            // 已结束待办的原身份、起点和预算。
    uint32_t happened_tick;        // 终态实际生效的 tick。
} health_terminal_t;

typedef enum
{
    HEALTH_OBSERVATION_TRANSACTION = 0, // 等待离散请求的对应终态。
    HEALTH_OBSERVATION_PROGRESS         // 等待持续采样、消费或恢复进展。
} health_observation_kind_t;

typedef enum
{
    HEALTH_PROGRESS_SAMPLE = 0,    // Sensor 最近一次完整样本。
    HEALTH_PROGRESS_FIRST_ENQUEUE, // Motion 本代际首个成功入队的样本。
    HEALTH_PROGRESS_CONSUMED,      // Motion 最近一次有效消费。
    HEALTH_PROGRESS_RECOVERY_DUE, // Sensor 本轮最初安排的重试时点。
    HEALTH_PROGRESS_WAIT_FIRST_ENQUEUE, // Motion 已打开接纳门，等待第一帧入队。
    HEALTH_PROGRESS_WAIT_RECOVERY_CONSUME // IMU 恢复后等待新样本被 Motion 有效消费。
} health_progress_kind_t;

typedef struct
{
    bool valid;                  // 锚点、预算和序号都来自有效业务证据。
    health_progress_kind_t kind; // 锚点来源，参与身份比较。
    uint32_t sequence;           // 样本序号、恢复 ID，或首帧固定值 0。
    uint32_t anchor_tick;        // 业务所有者记录的原始时点。
    uint32_t budget_ticks;       // 从锚点开始的预算，必须小于 tick 半范围。
} health_progress_t;

typedef struct
{
    health_view_state_t state;  // 本轮快照的取样和就绪状态。
    health_mode_t mode;         // 业务当前允许的运行或等待模式。
    uint32_t generation;        // 本轮业务快照所属的代际。

    bool pending_valid;          // 为 true 时，pending 保存本轮待办。
    health_work_t pending;       // 本轮仍待处理的工作。
    health_terminal_t terminal;  // 本轮观察到的事务终态，是否有效由 kind 表示。
    health_observation_kind_t kind; // 输入类型，零值保留现有事务调用的语义。
    health_progress_t progress;     // 连续进展证据，仅用于 PROGRESS 类型。
} health_observation_t;

typedef struct
{
    bool enabled;                   // 是否启用这一监测项。
    uint32_t startup_budget_ticks;  // 从启动起点计算的宽限 tick 数，0 表示无需启动宽限。
} health_lane_config_t;

typedef struct
{
    health_lane_config_t lanes[HEALTH_LANE_COUNT];  // 按 health_lane_t 索引保存配置。
} health_policy_config_t;

/* 本轮已结算、且同轮出现新待办的旧工作。 */
typedef struct
{
    bool valid;              // 为 true 时，其余字段可读。
    health_work_t work;      // 旧工作的代际、ID、原起点和预算。
    health_level_t level;    // 旧工作的结算等级。
    health_reason_t reason;  // 完成、取消、失败或终态超期。
    uint32_t age_ticks;      // 从旧工作起点到终态发生的实际耗时。
} health_settlement_t;

typedef struct
{
    health_level_t level;    // 该监测项在本轮的健康等级。
    health_reason_t reason;  // 产生该等级的判定原因。
    health_mode_t mode;      // 判定时观察到的业务模式。

    bool work_valid;         // 为 true 时，work 保存本轮判定涉及的工作。
    health_work_t work;      // 本轮所评价的工作，保留原身份、起点和预算。
    uint32_t age_ticks;      // 有有效终态时为实际耗时，仍待办时为当前已等待的 tick 数。

    bool previous_missing;    // 旧待办消失或被替换且缺少对应终态，可与当前判定同时记录。
    health_key_t previous_key; // previous_missing 为 true 时，保存缺终态的旧待办身份。
    health_settlement_t previous_settlement; // 同轮结算的旧项，与当前工作并存。

    health_progress_t progress;   // 本轮采用的连续进展证据。
    uint32_t progress_generation; // 该证据所属运行代际。
    bool progress_age_valid;       // 为 true 时，age_ticks 为锚点年龄。退避未到期时为 false。
} health_lane_result_t;

typedef struct
{
    bool enabled;                   // 该监测项是否参与评估。
    uint32_t startup_budget_ticks;  // 初始化时复制的启动宽限 tick 数。
    bool ready_seen;                // 首次 READY 后锁存，后续轮询沿用本次启动状态。

    bool open_valid;     // 为 true 时，open 保存仍在追踪的待办。
    health_work_t open;  // 首次见到该身份时锁存的原始待办，后续使用同一起点和预算。

    health_progress_t last_progress; // 最近接受的锚点，跨 MISSING 与空闲保留。
    uint32_t progress_generation;    // 最近接受的连续进展所属代际。
} health_lane_state_t;

typedef struct
{
    bool initialized;                             // 策略实例是否已成功初始化。
    uint32_t boot_tick;                           // 本次启动在单调时基上的起点。
    health_lane_state_t lanes[HEALTH_LANE_COUNT];  // 按 health_lane_t 索引保存各项运行状态。
} health_policy_t;

typedef struct
{
    uint32_t observed_tick;                        // 这份报告对应的观测 tick。
    health_level_t overall_level;                   // 各监测项汇总后的整体等级。
    health_lane_t primary_lane;                     // 主要异常项，整体正常时为 HEALTH_LANE_COUNT。
    health_lane_result_t lanes[HEALTH_LANE_COUNT];  // 按 health_lane_t 索引保存各项判定。
} health_report_t;

typedef enum
{
    HEALTH_POLICY_OK = 0,
    HEALTH_POLICY_BAD_ARGUMENT = -1,
    HEALTH_POLICY_NOT_IMPLEMENTED = -2
} health_policy_rc_t;

/* 配置按值复制。boot_tick 使用观察对象所在这次启动的单调时基。 */
health_policy_rc_t health_policy_init(health_policy_t *policy,
                                      const health_policy_config_t *config,
                                      uint32_t boot_tick);

/* observations 至少包含 HEALTH_LANE_COUNT 项。报告由调用者提供。 */
health_policy_rc_t health_policy_step(health_policy_t *policy,
                                      uint32_t now,
                                      const health_observation_t *observations,
                                      health_report_t *report);

#endif
