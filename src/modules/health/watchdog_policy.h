#ifndef WATCH_WATCHDOG_POLICY_H
#define WATCH_WATCHDOG_POLICY_H

#include <stdbool.h>
#include <stdint.h>
#include "health_policy.h"

// 条件喂狗策略的运行状态。
typedef enum
{
    WATCHDOG_DISARMED = 0,      // 策略已初始化，等待 begin() 开始启动宽限。
    WATCHDOG_WAIT_READY,        // 在启动宽限内等待业务就绪和首份合格的健康报告。
    WATCHDOG_ARM_REQUESTED,     // 已发出 ARM 请求，等待执行层确认硬件启动结果。
    WATCHDOG_ARMED,             // 执行层已确认硬件启动，按健康租约和最小间隔决定是否授权喂狗。
    WATCHDOG_STARTUP_FAILED,    // 启动阶段超时或 ARM 确认失败，记录首因并停止授权。
    WATCHDOG_WITHHOLD           // 运行阶段判定不能继续喂狗，记录首因并停止发出 FEED。
} watchdog_state_t;

// 策略交给执行层的动作。
typedef enum
{
    WATCHDOG_ACTION_NONE = 0, // 本轮没有硬件操作请求。
    WATCHDOG_ACTION_ARM,      // 请求启用硬件看门狗，等待 finish_arm() 确认结果。
    WATCHDOG_ACTION_FEED      // 授权执行层刷新一次已启用看门狗的倒计时。
} watchdog_action_t;

// 策略首次终止授权的原因。
typedef enum
{
    WATCHDOG_REASON_NONE = 0,          // 尚未记录终止原因。
    WATCHDOG_REASON_STARTUP_TIMEOUT,   // 启动宽限已到，仍未满足发出 ARM 的条件。
    WATCHDOG_REASON_LEASE_EXPIRED,     // 上一份合格报告的租约已到期，没有新的合格报告续租。
    WATCHDOG_REASON_CRITICAL_LANE,     // 选中的健康分项已确认关键停滞。
    WATCHDOG_REASON_ARM_FAILED,        // 执行层回报硬件启用失败。
    WATCHDOG_REASON_ARM_LATE,          // 硬件回报启用成功，但回执时间无效或原期限已到。
    WATCHDOG_REASON_DRIVER_FAILURE,    // 执行层报告看门狗驱动操作失败。
    WATCHDOG_REASON_CLOCK_INVALID     // 策略发现调用时间倒退或 tick 的先后关系无法判定。
} watchdog_reason_t;

// 策略函数对本次调用的处理结果。
typedef enum
{
    WATCHDOG_POLICY_OK = 0,              // 调用已处理，具体结果查看策略状态或输出决策。
    WATCHDOG_POLICY_BAD_ARGUMENT = -1,   // 参数为空或配置不合法。
    WATCHDOG_POLICY_BAD_STATE = -2,      // 当前状态不允许此调用，或策略尚未初始化。
    WATCHDOG_POLICY_NOT_IMPLEMENTED = -3 // 实现阶段的占位返回值。
} watchdog_policy_rc_t;

typedef struct
{
    uint32_t startup_ticks;       // begin 后允许等待首份合格报告的固定时长。
    uint32_t freshness_ticks;     // 单份报告允许的年龄，同时作为运行租约长度。
    uint32_t feed_period_ticks;   // 两次喂狗授权之间的最小间隔。
    uint32_t lane_mask;           // 每位对应 health_lane_t 中一个参与判定的分项。
} watchdog_policy_config_t;

typedef struct
{
    bool startup_ready;            // 启动就绪前提，仅用于 WAIT_READY。
    health_policy_rc_t report_rc;  // 任务14本轮判定返回码。
    const health_report_t *report; // 可为空，仅在 step 调用期间有效。
} watchdog_observation_t;

typedef struct
{
    watchdog_state_t state;
    watchdog_action_t action;
    watchdog_reason_t first_fault; // 第一次终止本轮授权的原因。
    health_lane_t fault_lane;      // 无具体分项时为 HEALTH_LANE_COUNT。
} watchdog_decision_t;

// 看门狗策略上下文，保存配置副本、当前状态、报告与租约记录，以及首次故障。
typedef struct
{
    watchdog_policy_config_t config; // 初始化时保存的配置副本。
    watchdog_state_t state;          // 当前策略状态，如等待就绪、已启用或停止授权。
    bool initialized;                // 是否已通过配置校验并完成初始化。

    uint32_t begin_tick;             // 启动宽限的固定起点。
    uint32_t last_now_tick;          // 上一次接受的调用时间，用于检测时钟倒退。
    bool report_seen;                // 是否已处理过至少一份新报告。
    uint32_t last_report_tick;       // 最近已处理的新报告的观测时间，包含不合格报告。
    bool lease_valid;                // 是否已取得有效租约，是否到期仍需用当前 tick 判断。
    uint32_t lease_anchor_tick;      // 最近合格报告的观测时间，用来计算租约何时到期。
    uint32_t last_grant_tick;         // 最近一次确认 ARM 成功或发出 FEED 授权的时间。

    watchdog_reason_t first_fault;   // 首次终止授权的原因，尚无故障时为 WATCHDOG_REASON_NONE。
    health_lane_t fault_lane;        // 首次故障关联的健康分项，无具体分项时为 HEALTH_LANE_COUNT。
} watchdog_policy_t;

watchdog_policy_rc_t watchdog_policy_init(watchdog_policy_t *policy, const watchdog_policy_config_t *config);

watchdog_policy_rc_t watchdog_policy_begin(watchdog_policy_t *policy, uint32_t now_tick);

watchdog_policy_rc_t watchdog_policy_step( watchdog_policy_t *policy, uint32_t now_tick,
                                        const watchdog_observation_t *observation, watchdog_decision_t *out);

watchdog_policy_rc_t watchdog_policy_finish_arm(watchdog_policy_t *policy, uint32_t now_tick, bool armed_ok);

watchdog_policy_rc_t watchdog_policy_driver_failed(watchdog_policy_t *policy);

#endif
