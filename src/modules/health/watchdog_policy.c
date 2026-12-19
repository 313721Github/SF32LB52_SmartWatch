#include "watchdog_policy.h"

#include <stddef.h>

#define WATCHDOG_TICK_HALF_RANGE UINT32_C(0x80000000)

typedef enum
{
    WATCHDOG_REPORT_GAP = 0,     // 证据不足，本轮不续租。
    WATCHDOG_REPORT_ELIGIBLE,    // 本轮分项允许续租。
    WATCHDOG_REPORT_CRITICAL     // 已确认关键停滞，立即停止授权。
} watchdog_report_grade_t;

_Static_assert(HEALTH_LANE_COUNT < 32, "watchdog lane mask exceeds uint32_t");

//公开函数声明
watchdog_policy_rc_t watchdog_policy_init(watchdog_policy_t *policy, const watchdog_policy_config_t *config);   //初始化本次开机的策略实例

watchdog_policy_rc_t watchdog_policy_begin(watchdog_policy_t *policy, uint32_t now_tick);                       //从 DISARMED 启动一次有界等待

watchdog_policy_rc_t watchdog_policy_step( watchdog_policy_t *policy, uint32_t now_tick,
                                        const watchdog_observation_t *observation, watchdog_decision_t *out);   //推进本轮判定并交付一次性动作

watchdog_policy_rc_t watchdog_policy_finish_arm(watchdog_policy_t *policy, uint32_t now_tick, bool armed_ok);   //结算本次 ARM 请求

watchdog_policy_rc_t watchdog_policy_driver_failed(watchdog_policy_t *policy);      //登记一次已授权喂狗的执行失败

//私有函数声明
static bool watchdog_tick_age(uint32_t now, uint32_t start, uint32_t *age);     //计算同一单调时基内的经过时间
static bool watchdog_config_valid(const watchdog_policy_config_t *config);      //校验配置的时间参数及分项掩码
static bool watchdog_sensor_backoff_eligible(const health_lane_result_t *result);//判断传感器是否处于有有效恢复证据的合法退避
static bool watchdog_take_report(watchdog_policy_t *policy, uint32_t now_tick,
                                 const watchdog_observation_t *observation);    //接收一份时间合法、新鲜且未处理过的健康报告
static watchdog_report_grade_t watchdog_grade_report(const watchdog_policy_config_t *config,
                    const health_report_t *report,health_lane_t *fault_lane);   //按分项检查健康报告是否允许续租
static void watchdog_latch(watchdog_policy_t *policy, watchdog_state_t state,
                           watchdog_reason_t reason, health_lane_t lane);       //终止本轮授权并保留首次原因

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：初始化本次开机的策略实例。
 * 输入：policy 为调用者独占的可写空间，config 为只读配置。
 * 返回值：成功返回 OK，参数或配置非法返回 BAD_ARGUMENT。
 * 说明：按值复制配置，初态为 DISARMED。每次开机仅初始化一次。
 */
watchdog_policy_rc_t watchdog_policy_init(watchdog_policy_t *policy, const watchdog_policy_config_t *config)
{
    /* 配置校验函数也负责检查 config 是否为空。 */
    if (policy == NULL || !watchdog_config_valid(config))
        return WATCHDOG_POLICY_BAD_ARGUMENT;

    /* 从干净的初态开始，清空报告、租约和计时记录。 */
    watchdog_policy_t initial = {0};
    initial.config = *config;
    initial.initialized = true;
    initial.state = WATCHDOG_DISARMED;
    initial.first_fault = WATCHDOG_REASON_NONE;
    initial.fault_lane = HEALTH_LANE_COUNT;

    *policy = initial;
    return WATCHDOG_POLICY_OK;
}
/*
 * 简介：从 DISARMED 启动一次有界等待。
 * 输入：policy 为已初始化实例，now_tick 为启动等待的起点。
 * 返回值：成功返回 OK，非法状态返回 BAD_STATE。
 * 说明：锁定 begin_tick。重复调用不能延长启动宽限。
 */
watchdog_policy_rc_t watchdog_policy_begin( watchdog_policy_t *policy, uint32_t now_tick)
{
    if (policy == NULL) return WATCHDOG_POLICY_BAD_ARGUMENT;

    if (!policy->initialized || policy->state != WATCHDOG_DISARMED)
        return WATCHDOG_POLICY_BAD_STATE;

    policy->begin_tick = now_tick;
    policy->last_now_tick = now_tick;
    policy->state = WATCHDOG_WAIT_READY;

    return WATCHDOG_POLICY_OK;
}
/*
 * 简介：推进本轮判定并交付一次性动作。
 * 输入：policy 为独占实例，now_tick 为当前时间，observation 可为空，
 *       out 为非空输出。
 * 返回值：正常判定返回 OK，接口误用返回 BAD_ARGUMENT 或 BAD_STATE。
 * 说明：先检查原截止，再接收本轮报告，过期后不能补续。
 */
watchdog_policy_rc_t watchdog_policy_step(watchdog_policy_t *policy, uint32_t now_tick,
                                          const watchdog_observation_t *observation, watchdog_decision_t *out)
{
    if (out == NULL)
        return WATCHDOG_POLICY_BAD_ARGUMENT;

    // 每轮先清空动作。只有满足本轮条件时才发出 ARM 或 FEED。
    *out = (watchdog_decision_t)
    {
        .action = WATCHDOG_ACTION_NONE,
        .fault_lane = HEALTH_LANE_COUNT
    };

    if (policy == NULL)
        return WATCHDOG_POLICY_BAD_ARGUMENT;

    if (!policy->initialized)
        return WATCHDOG_POLICY_BAD_STATE;

    // 启动等待、等待 ARM 回执和运行监测都属于活动期。
    // 终止状态允许查询，后续轮询沿用已经锁存的首错。
    const watchdog_state_t state = policy->state;
    const bool active = state == WATCHDOG_WAIT_READY ||
                        state == WATCHDOG_ARM_REQUESTED ||
                        state == WATCHDOG_ARMED;
    const bool terminal = state == WATCHDOG_STARTUP_FAILED ||
                          state == WATCHDOG_WITHHOLD;

    if (!active && !terminal)
        return WATCHDOG_POLICY_BAD_STATE;

    uint32_t age;

    // 先检查活动期的时间是否向前或保持在同一 tick。
    // 等待就绪时的时钟异常属于启动失败。
    // ARM 已发出或硬件已启用时，时钟异常后停止授权。
    if (active && !watchdog_tick_age(now_tick, policy->last_now_tick, &age))
    {
        watchdog_latch(policy,
                       state == WATCHDOG_WAIT_READY
                           ? WATCHDOG_STARTUP_FAILED
                           : WATCHDOG_WITHHOLD,
                       WATCHDOG_REASON_CLOCK_INVALID, HEALTH_LANE_COUNT);
    }
    else if (active)
    {
        // 保存最近一次接受的调用时间，供下一轮检查时序。
        policy->last_now_tick = now_tick;

        if (state == WATCHDOG_WAIT_READY)
        {
            // 启动宽限从 begin_tick 固定起算。恰好到期也算超时。
            if (!watchdog_tick_age(now_tick, policy->begin_tick, &age) ||
                age >= policy->config.startup_ticks)
            {
                watchdog_latch(policy, WATCHDOG_STARTUP_FAILED,
                               WATCHDOG_REASON_STARTUP_TIMEOUT,
                               HEALTH_LANE_COUNT);
            }
            else if (observation != NULL && observation->startup_ready &&
                     watchdog_take_report(policy, now_tick, observation))
            {
                // take_report 检查报告的新鲜度和身份。
                // grade_report 检查这份报告中的业务结论。
                health_lane_t fault_lane;
                const watchdog_report_grade_t grade =
                watchdog_grade_report(&policy->config,
                                          observation->report, &fault_lane);

                if (grade == WATCHDOG_REPORT_ELIGIBLE)
                {
                    // 记录首份合格报告的原始时间，供 finish_arm() 复查。
                    // 发出一次 ARM，后续等待执行层回执。
                    policy->lease_anchor_tick = observation->report->observed_tick;
                    policy->lease_valid = true;
                    policy->state = WATCHDOG_ARM_REQUESTED;
                    out->action = WATCHDOG_ACTION_ARM;
                }
            }
        }
        else if (state == WATCHDOG_ARMED)
        {
            // 先检查旧租约。已经到期时，本轮新报告也无法恢复授权。
            if (!policy->lease_valid ||
                !watchdog_tick_age(now_tick, policy->lease_anchor_tick, &age) ||
                age >= policy->config.freshness_ticks)
            {
                watchdog_latch(policy, WATCHDOG_WITHHOLD,
                               WATCHDOG_REASON_LEASE_EXPIRED,
                               HEALTH_LANE_COUNT);
            }
            else if (watchdog_take_report(policy, now_tick, observation))
            {
                health_lane_t fault_lane;
                const watchdog_report_grade_t grade =
                    watchdog_grade_report(&policy->config,
                                          observation->report, &fault_lane);

                // 关键停滞立即停止授权，并记录出问题的分项。
                if (grade == WATCHDOG_REPORT_CRITICAL)
                {
                    watchdog_latch(policy, WATCHDOG_WITHHOLD,
                                   WATCHDOG_REASON_CRITICAL_LANE, fault_lane);
                }
                else if (grade == WATCHDOG_REPORT_ELIGIBLE)
                {
                    // 续租从报告生成时算，避免读取缓存时延长旧报告的期限。
                    policy->lease_anchor_tick = observation->report->observed_tick;

                    // 喂狗间隔从上次 ARM 确认或 FEED 授权的时间算。
                    if (!watchdog_tick_age(now_tick, policy->last_grant_tick, &age))
                    {
                        watchdog_latch(policy, WATCHDOG_WITHHOLD,
                                       WATCHDOG_REASON_CLOCK_INVALID,
                                       HEALTH_LANE_COUNT);
                    }
                    else if (age >= policy->config.feed_period_ticks)
                    {
                        // 本轮同时满足“收到新合格报告”和“喂狗间隔已到”。
                        policy->last_grant_tick = now_tick;
                        out->action = WATCHDOG_ACTION_FEED;
                    }
                }
                // GAP 保留旧租约，本轮没有喂狗授权。
            }
        }
        // ARM_REQUESTED 期间只更新调用时间，等待 finish_arm() 结算。
    }

    // 返回处理后的状态。即使没有动作，调用方也能读取首次故障。
    out->state = policy->state;
    out->first_fault = policy->first_fault;
    out->fault_lane = policy->fault_lane;
    return WATCHDOG_POLICY_OK;
}

/*
 * 简介：结算本次 ARM 请求。
 * 输入：policy 为 ARM_REQUESTED 实例，now_tick 为回执时间，
 *       armed_ok 表示硬件已确认启用。
 * 返回值：成功接收回执返回 OK，身份或状态不符返回 BAD_STATE。
 * 说明：成功且原启动期限、报告租约仍有效才进入 ARMED。
 */
watchdog_policy_rc_t watchdog_policy_finish_arm(watchdog_policy_t *policy, uint32_t now_tick, bool armed_ok)
{
    uint32_t age;

    if (policy == NULL) return WATCHDOG_POLICY_BAD_ARGUMENT;

    if (!policy->initialized || policy->state != WATCHDOG_ARM_REQUESTED)
        return WATCHDOG_POLICY_BAD_STATE;

    // 驱动未确认启动成功，优先记录明确的启动失败。
    if (!armed_ok)
    {
        watchdog_latch(policy, WATCHDOG_STARTUP_FAILED,WATCHDOG_REASON_ARM_FAILED, HEALTH_LANE_COUNT);
        return WATCHDOG_POLICY_OK;
    }

    // 依次确认回执时间没有倒退、启动宽限仍有效、原租约仍有效。
    if (!watchdog_tick_age(now_tick, policy->last_now_tick, &age) ||
        !watchdog_tick_age(now_tick, policy->begin_tick, &age) ||
        age >= policy->config.startup_ticks ||
        !policy->lease_valid ||
        !watchdog_tick_age(now_tick, policy->lease_anchor_tick, &age) ||
        age >= policy->config.freshness_ticks)
    {
        watchdog_latch(policy, WATCHDOG_WITHHOLD,
                       WATCHDOG_REASON_ARM_LATE, HEALTH_LANE_COUNT);
        return WATCHDOG_POLICY_OK;
    }

    // 以回执时间开始计算下一次喂狗间隔，原报告的租约起点保持原值。
    policy->last_now_tick = now_tick;
    policy->last_grant_tick = now_tick;
    policy->state = WATCHDOG_ARMED;

    return WATCHDOG_POLICY_OK;
}

/*
 * 简介：登记一次已授权喂狗的执行失败。
 * 输入：policy 为已启用实例。
 * 返回值：登记成功返回 OK，实例或状态非法返回对应错误。
 * 说明：所有者在驱动失败后立即调用，保留此前首错。
 */
watchdog_policy_rc_t watchdog_policy_driver_failed(watchdog_policy_t *policy)
{
    if (policy == NULL)
        return WATCHDOG_POLICY_BAD_ARGUMENT;

    if (!policy->initialized || policy->state != WATCHDOG_ARMED)
        return WATCHDOG_POLICY_BAD_STATE;

    // 驱动喂狗失败，记录首因并使租约失效。
    // 这次故障来自驱动，没有对应的健康分项。
    watchdog_latch(policy, WATCHDOG_WITHHOLD,
                   WATCHDOG_REASON_DRIVER_FAILURE, HEALTH_LANE_COUNT);

    return WATCHDOG_POLICY_OK;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：计算同一单调时基内的经过时间。
 * 输入：now 和 start 为 uint32_t tick，age 为非空输出。
 * 返回值：差值小于半范围返回 true，否则返回 false。
 * 说明：允许 tick 回绕及同 tick，拒绝倒退或方向不明的时间差。
 */
static bool watchdog_tick_age(uint32_t now, uint32_t start, uint32_t *age)
{
    const uint32_t elapsed = now - start;
    if (elapsed >= WATCHDOG_TICK_HALF_RANGE)
    {
        return false;
    }

    *age = elapsed;
    return true;
}

/*
 * 简介：校验配置的时间参数及分项掩码。
 * 输入：config 为待校验配置，可为空。
 * 返回值：配置合法返回 true。
 * 说明：时间参数的单位均为 tick，所有阈值都在半范围内。
 */
static bool watchdog_config_valid(const watchdog_policy_config_t *config)
{
    /* lane_mask 有 32 位，每个健康分项占一位。 */
    _Static_assert(HEALTH_LANE_COUNT > 0 && HEALTH_LANE_COUNT <= 32, "health lanes must fit in a uint32_t mask");

    const uint32_t half_range = UINT32_C(0x80000000);
    const uint32_t valid_lane_mask = UINT32_MAX >> (32U - HEALTH_LANE_COUNT);

    if (config == NULL)
        return false;

    /* 有效预算为 1～0x7FFFFFFF tick，供回绕判定使用。 */
    if (config->startup_ticks == 0U || config->startup_ticks >= half_range ||
        config->freshness_ticks == 0U || config->freshness_ticks >= half_range ||
        config->feed_period_ticks == 0U || config->feed_period_ticks >= half_range)
    {
        return false;
    }

    /* 喂狗间隔必须短于一份健康报告的有效期。 */
    if (config->feed_period_ticks >= config->freshness_ticks)
        return false;

    /* 至少监测一个分项，并且所有选中的分项都在定义范围内。 */
    return config->lane_mask != 0U && (config->lane_mask & ~valid_lane_mask) == 0U;
}

/*
 * 简介：接收一份时间合法、新鲜且未处理过的健康报告。
 * 输入：policy 为活动实例，now_tick 为本轮时间，observation 可为空。
 * 返回值：报告通过身份与时间校验返回 true。
 * 说明：接收报告与允许续租分开。报告通过此函数后仍需检查分项。
 */
static bool watchdog_take_report(watchdog_policy_t *policy,uint32_t now_tick, const watchdog_observation_t *observation)
{
    uint32_t age;

    if (observation == NULL ||
        observation->report_rc != HEALTH_POLICY_OK ||
        observation->report == NULL)
    {
        return false;
    }

    const uint32_t observed_tick = observation->report->observed_tick;

    // 允许报告与 begin() 同 tick，拒绝早于本次 begin() 的报告。
    // 报告属于本次启动之后
    /* 首份报告必须属于本次启动。后续报告以上一份的时间为基准。 */
    if (!policy->report_seen &&
        !watchdog_tick_age(observed_tick, policy->begin_tick, &age))
    {
        return false;
    }

    // 排除未来报告。年龄恰好等于 freshness_ticks 时已经过期。
    // 报告已产生，且仍然新鲜
    if (!watchdog_tick_age(now_tick, observed_tick, &age) ||
        age >= policy->config.freshness_ticks)
    {
        return false;
    }

    // 已处理过报告时，新报告必须严格向前。同一 tick 视为重复。
    // 报告比上次处理的更新
    if (policy->report_seen &&
        (!watchdog_tick_age(observed_tick, policy->last_report_tick, &age) ||
         age == 0U))
    {
        return false;
    }

    // 这里只登记报告身份。分项合格后，才由调用方更新租约。
    policy->last_report_tick = observed_tick;
    policy->report_seen = true;

    return true;
}

/* 判断传感器是否处于有有效恢复证据的合法退避。 */
static bool watchdog_sensor_backoff_eligible(const health_lane_result_t *result)
{
    return result->level == HEALTH_LEVEL_DEGRADED &&
           result->reason == HEALTH_REASON_BACKOFF &&
           result->mode == HEALTH_MODE_BACKOFF &&
           result->progress.valid &&
           result->progress.kind == HEALTH_PROGRESS_RECOVERY_DUE;
}

/*
 * 简介：按分项检查健康报告是否允许续租。
 * 输入：config、report 和 fault_lane 均非空。
 * 返回值：ELIGIBLE、GAP 或 CRITICAL。
 * 说明：扫描 lane_mask 指定的分项。关键停滞优先于普通证据缺口。
 * fault_lane 返回第一个关键停滞分项，或第一个证据缺口分项，所有选中分项都合格时，fault_lane 为 HEALTH_LANE_COUNT
 */
static watchdog_report_grade_t watchdog_grade_report(const watchdog_policy_config_t *config,const health_report_t *report,
                                                    health_lane_t *fault_lane)
{
    // 先记下第一个普通缺口，继续扫描是否有更严重的关键停滞。
    health_lane_t first_gap = HEALTH_LANE_COUNT;
    *fault_lane = HEALTH_LANE_COUNT;

    for (uint32_t i = 0U; i < HEALTH_LANE_COUNT; ++i)
    {
        // 掩码的第 i 位对应 report->lanes[i]，未选中的分项直接跳过
        if ((config->lane_mask & (UINT32_C(1) << i)) == 0U)continue;

        const health_lane_t lane = (health_lane_t)i;
        const health_lane_result_t *result = &report->lanes[i];
        const health_settlement_t *previous = &result->previous_settlement;
        const bool config_lane = lane == HEALTH_LANE_CONFIG_PICK || lane == HEALTH_LANE_CONFIG_COMMIT;

        // 当前工作或同轮结算的旧工作确认关键停滞时，立即拒绝续租。
        // 按编号扫描，因此返回的一定是第一个关键停滞分项。
        if (result->level == HEALTH_LEVEL_CRITICAL_STALL ||
            (previous->valid && previous->level == HEALTH_LEVEL_CRITICAL_STALL))
        {
            *fault_lane = lane;
            return WATCHDOG_REPORT_CRITICAL;
        }

        // 当前分项按“等级 + 原因”检查。
        // 正常进展、合法空闲、有界等待、成功完成或取消均可接受。
        // 合法退避和上游受阻也可接受。
        // 配置工作已有明确失败终态时，允许本轮续租。
        const bool sensor_lane = lane == HEALTH_LANE_IMU ||
                                lane == HEALTH_LANE_MAG ||
                                lane == HEALTH_LANE_ALS;

        const bool normal_eligible =
            result->level == HEALTH_LEVEL_NORMAL &&
            (result->reason == HEALTH_REASON_NO_WORK ||
            result->reason == HEALTH_REASON_WAIT_WORK ||
            result->reason == HEALTH_REASON_COMPLETED ||
            result->reason == HEALTH_REASON_CANCELLED ||
            result->reason == HEALTH_REASON_PROGRESS_CURRENT);

        /*
        * Motion 的上游受阻须由同一报告中的 IMU 合法退避支持。
        * 配置事务在 READY 且无当前待办时才会得到 UPSTREAM_BLOCKED。
        * work_valid 仍可能携带已结案工作的身份和耗时，供诊断对账。
        */
        const bool upstream_blocked_eligible =
            result->level == HEALTH_LEVEL_DEGRADED &&
            result->reason == HEALTH_REASON_UPSTREAM_BLOCKED &&
            ((lane == HEALTH_LANE_MOTION &&
            watchdog_sensor_backoff_eligible(&report->lanes[HEALTH_LANE_IMU])) ||
            (config_lane && result->mode == HEALTH_MODE_UPSTREAM_BLOCKED));

        /* 当前提交失败只有关联到具体工作时，才算已明确结算。 */
        const bool config_commit_failed =
            lane == HEALTH_LANE_CONFIG_COMMIT &&
            result->level == HEALTH_LEVEL_RECOVERABLE_FAILURE &&
            result->reason == HEALTH_REASON_WORK_FAILED &&
            result->work_valid;

        const bool current_eligible =
            normal_eligible ||
            (sensor_lane && watchdog_sensor_backoff_eligible(result)) ||
            upstream_blocked_eligible ||
            config_commit_failed;

        // 同一轮可能既结算旧工作，又出现新待办。
        // 有旧结算时，也要检查它是否满足续租条件。
        const bool previous_eligible =!previous->valid ||
                                        (previous->level == HEALTH_LEVEL_NORMAL &&
                                        (previous->reason == HEALTH_REASON_COMPLETED ||
                                        previous->reason == HEALTH_REASON_CANCELLED)) ||
                                        (config_lane &&
                                        previous->level == HEALTH_LEVEL_RECOVERABLE_FAILURE &&
                                        previous->reason == HEALTH_REASON_WORK_FAILED);
        // 旧待办缺终态、当前判定不合格或旧结算不合格，都属于缺口。
        // 只记录第一个缺口，后续同级分项不覆盖它。
        if (first_gap == HEALTH_LANE_COUNT &&
            (result->previous_missing || !current_eligible ||!previous_eligible))
        {
            first_gap = lane;
        }
    }

    if (first_gap != HEALTH_LANE_COUNT)
    {
        *fault_lane = first_gap;
        return WATCHDOG_REPORT_GAP;
    }

    return WATCHDOG_REPORT_ELIGIBLE;
}

/*
 * 简介：进入终止状态，停止后续喂狗授权并保留首次原因。
 * 输入：policy 非空，state 为终止状态，reason 和 lane 为首错证据。
 * 返回值：无。
 * 说明：所有者独占调用。已锁存的原因和分项保持原值。
 */
static void watchdog_latch(watchdog_policy_t *policy, watchdog_state_t state, watchdog_reason_t reason, health_lane_t lane)
{
    // 已进入终止状态，保留第一次记录的状态、原因和分项。
    if (policy->state == WATCHDOG_STARTUP_FAILED ||
        policy->state == WATCHDOG_WITHHOLD)
    {
        return;
    }

    // 首次终止授权，保存故障证据并使当前租约失效。
    policy->state = state;
    policy->first_fault = reason;
    policy->fault_lane = lane;
    policy->lease_valid = false;
}
