#include "health_policy.h"

#include <stddef.h>

#define HEALTH_TICK_HALF_RANGE UINT32_C(0x80000000)


//公开函数声明
health_policy_rc_t health_policy_init(health_policy_t *policy,const health_policy_config_t *config,
                                      uint32_t boot_tick);

/* observations 至少包含 HEALTH_LANE_COUNT 项。报告由调用者提供。 */
health_policy_rc_t health_policy_step(health_policy_t *policy, uint32_t now, const health_observation_t *observations,
                                      health_report_t *report);
//私有函数声明
static bool health_key_equal(health_key_t left, health_key_t right);        //比较两个业务身份
static bool health_work_equal(const health_work_t *left,
                              const health_work_t *right);                  //核对两个记录是否描述同一项原始义务
static bool health_tick_age(uint32_t end, uint32_t start, uint32_t *age);   //求同一单调时基上的经过 tick，支持 uint32_t 回绕
static bool health_classify_work(const health_work_t *work,
                                 const health_terminal_t *terminal, uint32_t now,
                                 health_lane_result_t *result);             //按原始义务判定等待、按时终态或超期
static bool health_evaluate_lane(health_lane_state_t *lane, uint32_t boot_tick,
                                  uint32_t now, const health_observation_t *view,
                                  health_lane_result_t *result);            //将一个监测项的只读副本转换为本轮判定

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：建立策略实例并复制每项启动配置。
 * 输入：policy 为调用者独占的可写对象，config 为只读配置，
 *       两者不可为 NULL，也不可重叠；boot_tick 为本次启动的起点。
 * 返回值：成功为 HEALTH_POLICY_OK，参数或启动预算非法为 BAD_ARGUMENT。
 * 说明：调用者在首次 step 前完成一次初始化，禁止用重新初始化复位期限。
 */
health_policy_rc_t health_policy_init(health_policy_t *policy, const health_policy_config_t *config, uint32_t boot_tick)
{
    bool any_enabled = false;

    if (policy == NULL || config == NULL)
    {
        return HEALTH_POLICY_BAD_ARGUMENT;
    }

    policy->initialized = false;
    for (unsigned int index = 0U; index < HEALTH_LANE_COUNT; ++index)
    {
        const health_lane_config_t *source = &config->lanes[index];

        if (source->enabled)
        {
            if (source->startup_budget_ticks >= HEALTH_TICK_HALF_RANGE)
            {
                return HEALTH_POLICY_BAD_ARGUMENT;
            }
            any_enabled = true;
        }
    }

    if (!any_enabled)
    {
        return HEALTH_POLICY_BAD_ARGUMENT;
    }

    *policy = (health_policy_t){0};
    policy->boot_tick = boot_tick;
    for (unsigned int index = 0U; index < HEALTH_LANE_COUNT; ++index)
    {
        policy->lanes[index].enabled = config->lanes[index].enabled;
        policy->lanes[index].startup_budget_ticks =
            config->lanes[index].startup_budget_ticks;
    }
    policy->initialized = true;

    return HEALTH_POLICY_OK;
}

/*
 * 简介：评估一轮健康观测并写出各项和整体判定。
 * 输入：policy 为已初始化的独占策略，now 为单调 tick，
 *       observations 至少有 HEALTH_LANE_COUNT 项，report 为可写输出。
 * 返回值：完成为 HEALTH_POLICY_OK，参数非法为 BAD_ARGUMENT，
 *         存在未实现判定时为 NOT_IMPLEMENTED。
 * 说明：调用期间输入副本须有效，函数不保留其指针。
 *       仅 HEALTH_POLICY_OK 时报告可完整使用。
 */
health_policy_rc_t health_policy_step(health_policy_t *policy, uint32_t now, const health_observation_t *observations, health_report_t *report)
{
    if (policy == NULL || !policy->initialized ||
        observations == NULL || report == NULL)
    {
        return HEALTH_POLICY_BAD_ARGUMENT;
    }

    report->observed_tick = now;
    report->overall_level = HEALTH_LEVEL_NORMAL;
    report->primary_lane = HEALTH_LANE_COUNT;

    for (unsigned int index = 0U; index < HEALTH_LANE_COUNT; ++index)
    {
        const health_observation_t *view = &observations[index];
        health_lane_result_t *result = &report->lanes[index];

        if (!health_evaluate_lane(&policy->lanes[index], policy->boot_tick,
                                  now, view, result))
        {
            return HEALTH_POLICY_NOT_IMPLEMENTED;
        }

        /*
         * READY 且无当前待办时，低等级结论需要反映当前业务模式。
         * 只调整等级和原因，保留已有工作的身份及耗时供诊断。
         */
        if (policy->lanes[index].enabled &&
            view->kind == HEALTH_OBSERVATION_TRANSACTION &&
            view->state == HEALTH_VIEW_READY &&
            !view->pending_valid &&
            result->level < HEALTH_LEVEL_DEGRADED)
        {
            if (view->mode == HEALTH_MODE_BACKOFF)
            {
                result->level = HEALTH_LEVEL_DEGRADED;
                result->reason = HEALTH_REASON_BACKOFF;
            }
            else if (view->mode == HEALTH_MODE_UPSTREAM_BLOCKED)
            {
                result->level = HEALTH_LEVEL_DEGRADED;
                result->reason = HEALTH_REASON_UPSTREAM_BLOCKED;
            }
        }

        /* 逐项报告保留两笔工作的判定，整体取本项贡献的最高等级。 */
        health_level_t lane_level = result->level;

        if (result->previous_settlement.valid &&
            result->previous_settlement.level > lane_level)
        {
            lane_level = result->previous_settlement.level;
        }

        /* 旧待办缺少终态时，汇总至少按降级处理，保留本轮工作的原始判定。 */
        if (result->previous_missing && lane_level < HEALTH_LEVEL_DEGRADED)
        {
            lane_level = HEALTH_LEVEL_DEGRADED;
        }

        /* 严格比较让同级时保留首个监测项，整体正常时保留 COUNT。 */
        if (lane_level > report->overall_level)
        {
            report->overall_level = lane_level;
            report->primary_lane = (health_lane_t)index;
        }
    }

    return HEALTH_POLICY_OK;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：比较两个业务身份。
 * 输入：left、right 为按值传入的身份，身份只在同一个监测项内比较。
 * 返回值：代际和 ID 均相同返回 true，否则返回 false。
 * 说明：数值 0 可用。不要通过比较 ID 大小判断新旧。
 */
static bool health_key_equal(health_key_t left, health_key_t right)
{
    return left.generation == right.generation && left.id == right.id;
}

/*
 * 简介：核对两个记录是否描述同一项原始义务。
 * 输入：left、right 指向有效只读记录，均不可为 NULL。
 * 返回值：身份、起点和预算均一致返回 true，否则返回 false。
 * 说明：请求 ID 一致时仍需核对时序，防止轮询或重复提交续期。
 */
static bool health_work_equal(const health_work_t *left, const health_work_t *right)
{
    return health_key_equal(left->key, right->key) &&
           left->started_tick == right->started_tick &&
           left->budget_ticks == right->budget_ticks;
}

/*
 * 简介：求同一单调时基上的经过 tick，支持 uint32_t 回绕。
 * 输入：end 为终点，start 为起点，age 为不可为 NULL 的输出。
 * 返回值：差值位于半范围内时返回 true，并写入 age。
 * 说明：调用者保证真实间隔小于半范围。失败时不改 age。
 */
static bool health_tick_age(uint32_t end, uint32_t start, uint32_t *age)
{
    uint32_t elapsed = end - start;

    if (elapsed >= HEALTH_TICK_HALF_RANGE)
    {
        return false;
    }

    *age = elapsed;
    return true;
}

/*
 * 简介：按原始义务判定等待、按时终态或超期。
 * 输入：work 为原义务，terminal 为已核对身份的终态，仍待办时可为 NULL。
 *       now 为本轮单调 tick，result 为当前监测项的可写输出。
 * 返回值：本笔判定已写入 result，返回 true，等级和原因由 result 表达。
 * 说明：用实际发生时间核算终态；本函数不修改义务起点和预算。
 */
static bool health_classify_work(const health_work_t *work, const health_terminal_t *terminal,
                                 uint32_t now, health_lane_result_t *result)
{
    uint32_t age = 0U;
    uint32_t terminal_age = 0U;

    /* 保留原始义务供诊断，仅更新本笔工作的判定字段。 */
    result->work_valid = true;
    result->work = *work;
    result->age_ticks = 0U;
    result->level = HEALTH_LEVEL_DEGRADED;
    result->reason = HEALTH_REASON_OBSERVATION_INVALID;

    /* 使用半范围规则检查 tick，并从原起点核算当前年龄。 */
    if (work->budget_ticks == 0U ||
        work->budget_ticks >= HEALTH_TICK_HALF_RANGE ||
        !health_tick_age(now, work->started_tick, &age))
    {
        return true;
    }

    if (terminal == NULL)
    {
        /* 到达期限时仍待办，立即报告停滞。 */
        result->age_ticks = age;
        if (age < work->budget_ticks)
        {
            result->level = HEALTH_LEVEL_NORMAL;
            result->reason = HEALTH_REASON_WAIT_WORK;
        }
        else
        {
            result->level = HEALTH_LEVEL_CRITICAL_STALL;
            result->reason = HEALTH_REASON_WORK_TIMEOUT;
        }
        return true;
    }

    const health_terminal_kind_t kind = terminal->kind;
    /* 终态必须在起点到本轮观测之间实际发生。 */
    if ((kind != HEALTH_TERMINAL_SUCCESS &&
         kind != HEALTH_TERMINAL_FAILED &&
         kind != HEALTH_TERMINAL_CANCELLED) ||
        !health_tick_age(terminal->happened_tick, work->started_tick, &terminal_age) ||
        terminal_age > age)
    {
        return true;
    }

    /* 以实际终态时间结算，等于预算时仍算按期。 */
    result->age_ticks = terminal_age;
    if (terminal_age > work->budget_ticks)
    {
        result->level = HEALTH_LEVEL_RECOVERABLE_FAILURE;
        result->reason = HEALTH_REASON_TERMINAL_LATE;
    }
    else if (kind == HEALTH_TERMINAL_FAILED)
    {
        result->level = HEALTH_LEVEL_RECOVERABLE_FAILURE;
        result->reason = HEALTH_REASON_WORK_FAILED;
    }
    else
    {
        result->level = HEALTH_LEVEL_NORMAL;
        result->reason = (kind == HEALTH_TERMINAL_SUCCESS)
                         ? HEALTH_REASON_COMPLETED
                         : HEALTH_REASON_CANCELLED;
    }

    return true;
}

/*
 * 简介：用业务提供的锚点判定持续采样、消费或恢复。
 * 输入：lane 保存跨轮锚点，view 是 READY 的进展观测，now 为本轮判定 tick。
 * 返回值：无。非法观测沿用调用者预置的 OBSERVATION_INVALID。
 * 说明：只有恢复计划时点允许位于未来。轮询时间只用于计算年龄，不写回锚点。
 */
static void health_evaluate_progress(health_lane_state_t *lane, uint32_t now,
                                     const health_observation_t *view,
                                     health_lane_result_t *result)
{
    const health_progress_t *progress = &view->progress;
    const bool recovery = progress->kind == HEALTH_PROGRESS_RECOVERY_DUE;
    uint32_t age = 0U;

    switch (view->mode)
    {
        case HEALTH_MODE_IDLE:
            lane->ready_seen = true;
            result->level = HEALTH_LEVEL_NORMAL;
            result->reason = HEALTH_REASON_NO_WORK;
            return;

        case HEALTH_MODE_UPSTREAM_BLOCKED:
            lane->ready_seen = true;
            result->reason = HEALTH_REASON_UPSTREAM_BLOCKED;
            return;

        case HEALTH_MODE_SOURCE_FAULT:
            lane->ready_seen = true;
            result->level = HEALTH_LEVEL_RECOVERABLE_FAILURE;
            result->reason = HEALTH_REASON_SOURCE_FAULT;
            return;

        case HEALTH_MODE_RUNNING:
        case HEALTH_MODE_BACKOFF:
            break;

        default:
            return;
    }

    if (!progress->valid ||
        (unsigned int)progress->kind > HEALTH_PROGRESS_WAIT_RECOVERY_CONSUME ||
        recovery != (view->mode == HEALTH_MODE_BACKOFF) ||
        progress->budget_ticks == 0U || progress->budget_ticks >= HEALTH_TICK_HALF_RANGE)
    {
        return;
    }

    const health_progress_t *previous = &lane->last_progress;
    if (previous->valid && lane->progress_generation == view->generation &&
        previous->kind == progress->kind)
    {
        // 同身份的快照可重复出现。起点或预算变化时拒绝续期，也拒绝倒退的序号。
        const uint32_t sequence_delta = progress->sequence - previous->sequence;
        if (sequence_delta >= HEALTH_TICK_HALF_RANGE ||
            (sequence_delta == 0U &&
             (progress->anchor_tick != previous->anchor_tick ||
              progress->budget_ticks != previous->budget_ticks)))
        {
            return;
        }
    }

    const bool age_valid = health_tick_age(now, progress->anchor_tick, &age);
    if (!age_valid)
    {
        uint32_t remaining = 0U;
        if (!recovery || !health_tick_age(progress->anchor_tick, now, &remaining))
        {
            return;
        }
    }

    lane->ready_seen = true;
    lane->last_progress = *progress;
    lane->progress_generation = view->generation;
    result->progress = *progress;
    result->progress_generation = view->generation;
    result->progress_age_valid = age_valid;
    result->age_ticks = age;

    if (age_valid && age >= progress->budget_ticks)
    {
        result->level = HEALTH_LEVEL_CRITICAL_STALL;
        result->reason = recovery ? HEALTH_REASON_RECOVERY_TIMEOUT : HEALTH_REASON_PROGRESS_TIMEOUT;
    }
    else if (recovery)
    {
        result->reason = HEALTH_REASON_BACKOFF;
    }
    else
    {
        result->level = HEALTH_LEVEL_NORMAL;
        result->reason = HEALTH_REASON_PROGRESS_CURRENT;
    }
}

/*
 * 简介：将一个监测项的只读副本转换为本轮判定。
 * 输入：lane 为策略独占的状态，boot_tick、now 使用同一时基，
 *       view 和 result 分别为不可为 NULL 的输入和输出。
 * 返回值：已写入本轮判定时返回 true，健康等级和原因由 result 表达。
 * 说明：view->pending 是本轮快照里的待办，lane->open 是策略此前锁存的待办。
 *       先确认快照可信，再用快照结算 open，最后接纳新待办或判定空闲。
 *       result 只记录本轮结论，跨轮需要保留的信息写在 lane 里。
 */
static bool health_evaluate_lane(health_lane_state_t *lane, uint32_t boot_tick,
                                  uint32_t now, const health_observation_t *view,
                                  health_lane_result_t *result)
{
    uint32_t startup_age = 0U;

    /* 每轮从空报告开始，上一轮的工作和缺口标志不会带入本轮。 */
    *result = (health_lane_result_t){0};
    result->mode = view->mode;
    if (!lane->enabled)
    {
        result->reason = HEALTH_REASON_DISABLED;
        return true;
    }

    /* 先设置非法快照的默认结论，后面的校验失败可直接返回。 */
    result->level = HEALTH_LEVEL_DEGRADED;
    result->reason = HEALTH_REASON_OBSERVATION_INVALID;

    if (view->state == HEALTH_VIEW_MISSING || view->state == HEALTH_VIEW_STARTING)
    {
        /* startup_valid 表示允许计算启动宽限，within_startup 表示宽限尚未用完。 */
        const bool startup_valid = !lane->ready_seen &&
                                   lane->startup_budget_ticks != 0U &&
                                   health_tick_age(now, boot_tick, &startup_age);
        const bool within_startup = startup_valid &&
                                    startup_age < lane->startup_budget_ticks;

        if (view->state == HEALTH_VIEW_MISSING)
        {
            /* MISSING 只说明本轮没有快照。保留 open，等待有效快照提供后续证据。 */
            result->level = within_startup ? HEALTH_LEVEL_STARTING : HEALTH_LEVEL_DEGRADED;
            result->reason = HEALTH_REASON_OBSERVATION_MISSING;
        }
        else if (startup_valid)
        {
            /* 启动宽限从 boot_tick 起算，后续轮询沿用同一起点。 */
            result->level = within_startup ? HEALTH_LEVEL_STARTING : HEALTH_LEVEL_CRITICAL_STALL;
            result->reason = within_startup ? HEALTH_REASON_WAIT_STARTUP : HEALTH_REASON_STARTUP_TIMEOUT;
        }
        /* 显式 STARTING 缺少有效宽限时，沿用 OBSERVATION_INVALID。 */
        return true;
    }

    if (view->state == HEALTH_VIEW_READY && view->kind == HEALTH_OBSERVATION_PROGRESS)
    {
        health_evaluate_progress(lane, now, view, result);
        return true;
    }

    /* 当前 pending 必须属于快照代际。终态可能属于前一代，稍后按身份对账。 */
    if (view->state != HEALTH_VIEW_READY ||
        view->kind != HEALTH_OBSERVATION_TRANSACTION ||
        (unsigned int)view->mode > HEALTH_MODE_UPSTREAM_BLOCKED ||
        (unsigned int)view->terminal.kind > HEALTH_TERMINAL_CANCELLED ||
        (view->pending_valid && view->pending.key.generation != view->generation))
    {
        return true;
    }

    /* 假如待办和终态指向同一笔工作，二者的原始起点和预算也必须一致。 */
    const bool has_terminal = view->terminal.kind != HEALTH_TERMINAL_NONE;
    const bool terminal_matches_pending = has_terminal && view->pending_valid &&
        health_key_equal(view->terminal.work.key, view->pending.key);
    if (terminal_matches_pending && !health_work_equal(&view->terminal.work, &view->pending))
    {
        return true;
    }
    /* 快照通过上述检查后锁存 READY，直到下一次策略初始化。 */
    lane->ready_seen = true;

    //lane->open	我之前记下、还在追踪的工作
    //view->pending	业务说本轮还在处理的工作
    //view->terminal	业务说已经结束的工作，结果可以是成功、失败或取消

    //先处理旧工作A
    if (lane->open_valid)
    {
        /* 先比身份（代际 + ID），命中后再核对原始起点和预算。 */
        //业务给出的结束记录是不是 A 的（即 lane->open 对应的工作）
        const bool terminal_matches_open = has_terminal &&
            health_key_equal(view->terminal.work.key, lane->open.key);
        //业务给出的仍待处理记录是不是 A 的
        const bool pending_matches_open = view->pending_valid &&
            health_key_equal(view->pending.key, lane->open.key);

        /* 同一身份的记录必须沿用首次锁存的起点和预算。 */
        if ((terminal_matches_open && !health_work_equal(&view->terminal.work, &lane->open)) ||
            (pending_matches_open && !health_work_equal(&view->pending, &lane->open)))
        {
            return true;
        }

        //有旧记录的终态
        if (terminal_matches_open)
        {
            /*
             * 用 open 的原始期限结算，旧代际的匹配终态也可以在这里收尾。
             * 终态时序有效才清除 open，按期、失败和超期终态都可以结束追踪。
             */
            const bool classified = health_classify_work(&lane->open, &view->terminal, now, result);
            if (!classified || result->reason == HEALTH_REASON_OBSERVATION_INVALID)
            {
                return classified;
            }

            lane->open_valid = false;
            /*
             * 同一笔工作若在快照中同时有 pending 和终态，保留终态判定。
             * 只有快照还有不同的 pending 时，才往下接纳新待办。
             */
            if (!view->pending_valid || pending_matches_open)
            {
                return true;
            }

            /* result 现在仍保存旧项结算，先复制，再让下方代码评价新待办。 */
            result->previous_settlement = (health_settlement_t){
                .valid = true,
                .work = result->work,
                .level = result->level,
                .reason = result->reason,
                .age_ticks = result->age_ticks,
            };

        }
        else if (pending_matches_open)
        {
            //无旧记录的终态，但旧记录A仍待办
            /* 传 NULL 表示仍待办。即使当前退避或阻塞，也沿用 open 的原期限。 */
            return health_classify_work(&lane->open, NULL, now, result);
        }
        else
        {
            /*
             * READY 快照里既没有对应待办，也没有对应终态。
             * 记下旧工作的身份后腾出 open。若有新待办，它和旧缺口可同时写入结果。
             */
            //两条记录都对不上 A
            result->previous_missing = true;
            result->previous_key = lane->open.key;
            lane->open_valid = false;
        }
    }

    //前面的分支已经处理完旧工作。现在可以看 B
    if (view->pending_valid)
    {
        /*
         * 先按待办核对起点和预算，再复制到 open。
         * WORK_TIMEOUT 表示期限已用完，仍可追踪这笔工作以等待结算证据。
         */
        const bool classified = health_classify_work(&view->pending, NULL, now, result);
        if (!classified || result->reason == HEALTH_REASON_OBSERVATION_INVALID)
        {
            return classified;
        }

        lane->open = view->pending;
        lane->open_valid = true;
        if (terminal_matches_pending)
        {
            /*
             * 同一轮已有匹配终态时，用 happened_tick 重新判定。
             * 终态时序无效时，前面已确认过的待办仍保留在 open 里。
             */
            const bool settled = health_classify_work(&lane->open, &view->terminal, now, result);
            if (settled && result->reason != HEALTH_REASON_OBSERVATION_INVALID)
            {
                lane->open_valid = false;
            }
            return settled;
        }
        return true;
    }

    /*
     * 本轮没有待办。当前代际的终态可用于评价两次轮询之间已结束的工作，
     * 耗时仍按终态原有的 happened_tick 计算。
     */
    if (has_terminal && view->terminal.work.key.generation == view->generation)
    {
        return health_classify_work(&view->terminal.work, &view->terminal, now, result);
    }

    /* 本轮没有可结算的工作时，先报告旧待办的证据缺口，再看业务等待模式。 */
    if (result->previous_missing)
    {
        result->level = HEALTH_LEVEL_DEGRADED;
        result->reason = HEALTH_REASON_TERMINAL_MISSING;
    }
    else if (view->mode == HEALTH_MODE_BACKOFF)
    {
        result->level = HEALTH_LEVEL_DEGRADED;
        result->reason = HEALTH_REASON_BACKOFF;
    }
    else if (view->mode == HEALTH_MODE_UPSTREAM_BLOCKED)
    {
        result->level = HEALTH_LEVEL_DEGRADED;
        result->reason = HEALTH_REASON_UPSTREAM_BLOCKED;
    }
    else
    {
        result->level = HEALTH_LEVEL_NORMAL;
        result->reason = HEALTH_REASON_NO_WORK;
    }
    return true;
}
