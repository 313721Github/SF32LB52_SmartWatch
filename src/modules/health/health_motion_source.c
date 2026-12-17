#include "health_motion_source.h"

#include "motion_service.h"

/* 观察候选预算，按 Motion 现有 250 ms 输入新鲜度加一轮监测余量。 */
#define HEALTH_MOTION_FIRST_MS   350U
#define HEALTH_MOTION_CONSUME_MS 350U
#define HEALTH_MOTION_ADMISSION_MS 350U // 开门到首帧入队的候选预算。
#define HEALTH_MOTION_HALF_RANGE UINT32_C(0x80000000)

/*
 * 简介：采集 Motion 状态并选择本轮健康监测使用的时间锚点。
 * 输入：source 为监测线程独占的跨轮状态，imu 为本轮 IMU 副本，out 为输出，均非空。
 *       imu_available 表示该副本含新鲜样本。
 * 返回值：成功为 RT_EOK，统计读取失败返回原错误，状态不同步时返回 -RT_EBUSY。
 * 说明：只操作值副本。恢复期间沿用首次观测的样本时间，直到取得本代际的新消费。
 */
rt_err_t health_motion_read(health_motion_source_state_t *source,
                            const health_observation_t *imu, bool imu_available,
                            health_observation_t *out)
{
    *out = (health_observation_t){
        .state = HEALTH_VIEW_MISSING,
        .kind = HEALTH_OBSERVATION_PROGRESS,
    };

    motion_service_stats_t stats;
    const rt_err_t rc = motion_service_get_stats(&stats);
    if (rc != RT_EOK)
    {
        return rc;
    }

    if (stats.published_run_generation != stats.admitted_generation)
    {
        return -RT_EBUSY;
    }

    out->state = HEALTH_VIEW_READY;
    out->generation = stats.admitted_generation;
    if (source->generation != out->generation ||
        stats.published_run_state != MOTION_SERVICE_RUNNING)
    {
        *source = (health_motion_source_state_t){.generation = out->generation};
    }

    if (stats.published_run_state == MOTION_SERVICE_STOPPED)
    {
        out->mode = HEALTH_MODE_IDLE;
        return RT_EOK;
    }
    if (stats.published_run_state == MOTION_SERVICE_FAULT)
    {
        out->mode = HEALTH_MODE_SOURCE_FAULT;
        return RT_EOK;
    }
    if (stats.published_run_state != MOTION_SERVICE_RUNNING)
    {
        out->state = HEALTH_VIEW_STARTING;
        return RT_EOK;
    }

    // 只有闭合统计可以证明队列为空；未知余量的默认 0 不能用于宣布受阻。
    const bool has_queued_work = stats.accounting_stable && stats.outstanding_frames != 0U;
    const bool imu_known = imu->state != HEALTH_VIEW_MISSING;
    if ((!imu_known || !imu_available) && !has_queued_work)
    {
        if (imu_known && stats.accounting_stable)
        {
            out->mode = HEALTH_MODE_UPSTREAM_BLOCKED;
            source->upstream_blocked = true;
            source->recovery_wait.valid = false;
        }
        else
        {
            out->state = HEALTH_VIEW_MISSING;
        }
        return RT_EOK;
    }

    const bool consumed_in_generation = stats.effective_progress_valid &&
        stats.effective_generation == stats.admitted_generation;

    if (source->upstream_blocked && imu_available)
    {
        if (!stats.admission_open)
        {
            out->state = HEALTH_VIEW_MISSING;
            return -RT_EBUSY;
        }

        source->upstream_blocked = false;
        source->recovery_wait = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_WAIT_RECOVERY_CONSUME,
            .sequence = imu->progress.sequence,
            .anchor_tick = imu->progress.anchor_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_MOTION_FIRST_MS),
        };
    }

    if (source->recovery_wait.valid)
    {
        const health_progress_t *wait = &source->recovery_wait;
        const bool consumed_after_recovery = consumed_in_generation &&
            (stats.effective_sample_seq - wait->sequence) < HEALTH_MOTION_HALF_RANGE &&
            (stats.effective_progress_tick - wait->anchor_tick) < HEALTH_MOTION_HALF_RANGE;
        if (!consumed_after_recovery)
        {
            out->progress = *wait;
            return RT_EOK;
        }

        source->recovery_wait.valid = false;
    }

    if (consumed_in_generation)
    {
        out->progress = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_CONSUMED,
            .sequence = stats.effective_sample_seq,
            .anchor_tick = stats.effective_progress_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_MOTION_CONSUME_MS),
        };
    }
    else if (stats.first_enqueue_valid)
    {
        out->progress = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_FIRST_ENQUEUE,
            .sequence = 0U, // 一代只登记一次首帧，以代际和锚点类型区分。
            .anchor_tick = stats.first_enqueue_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_MOTION_FIRST_MS),
        };
    }
    else if (has_queued_work)
    {
        // 消费有需求但取不到可验证锚点，交给策略报告非法观测。
        out->mode = HEALTH_MODE_RUNNING;
    }
    else if (stats.admission_open)
    {
        // 上游已有新鲜样本，沿用本代际原始开门时点等待首帧。
        out->progress = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_WAIT_FIRST_ENQUEUE,
            .sequence = 0U,
            .anchor_tick = stats.admission_open_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_MOTION_ADMISSION_MS),
        };
    }
    else
    {
        // RUNNING 副本与当前接纳门未对齐，等待下一次采集。
        out->state = HEALTH_VIEW_MISSING;
        return -RT_EBUSY;
    }

    return RT_EOK;
}
