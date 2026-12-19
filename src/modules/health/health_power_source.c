#include "health_power_source.h"

#include "app_main.h"


static health_work_t health_power_map_work(const power_phase_work_t *work);
static void health_power_map_phase(const power_phase_progress_t *phase, health_observation_t *out);
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：从同一份 App 电源快照生成显示提交、显示结果两条健康观测。
 * 输入：submit、result 为两个不同的非空可写输出。
 * 返回值：成功返回 RT_EOK，参数非法返回 -RT_EINVAL，
 *         读取失败时返回 App 快照接口的原错误码。
 * 说明：供健康监测线程调用。参数有效但快照读取失败时，两项均为 MISSING。
 */
rt_err_t health_power_read(health_observation_t *submit,health_observation_t *result, bool *startup_ready)
{
    if (startup_ready != RT_NULL)
    {
        *startup_ready = false;
    }
    // 两个输出必须独立，避免写入结果阶段时覆盖提交阶段的观测。
    if (submit == RT_NULL || result == RT_NULL || submit == result)
    {
        return -RT_EINVAL;
    }

    // 先把两项重置为 MISSING，读取失败时可直接返回，避免沿用上一轮证据。
    *submit = (health_observation_t){ .state = HEALTH_VIEW_MISSING };
    *result = (health_observation_t){ .state = HEALTH_VIEW_MISSING };

    app_power_snapshot_t snapshot; // 本轮从 App 取得的完整值副本。
    const rt_err_t rc = app_power_get_snapshot(&snapshot); // 两条观测共用这一次读取。
    if (rc != RT_EOK)
    {
        return rc;
    }
    /* 在已有快照读取成功后，为启动窗口提供一次明确的 UI 就绪证据。 */
    if (startup_ready != RT_NULL)
    {
        *startup_ready = snapshot.state == POWER_STATE_ACTIVE &&
                        snapshot.input_ready &&
                        !snapshot.release_pending &&
                        snapshot.ui_snapshot_rc == RT_EOK;
    }

    // 从同一次发布拆出两条观测，保留 UI 受理当轮的提交终态和结果待办。
    health_power_map_phase(&snapshot.submit_progress, submit);
    health_power_map_phase(&snapshot.result_progress, result);
    return RT_EOK;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */


/*
 * 简介：将一笔电源阶段工作转换为健康策略使用的工作记录。
 * 输入：work 为非空的只读工作记录，来源可以是当前待办或已结束的工作。
 * 返回值：按值返回健康工作记录，保留原身份、起点和预算。
 * 说明：提交阶段的 UI ID 0 是有效身份，起点和预算直接沿用原 tick。
 */
static health_work_t health_power_map_work(const power_phase_work_t *work)
{
    return (health_work_t){
        .key = {
            .generation = work->generation, // 原电源转换代际。
            .id = work->ui_id,              // 原阶段 ID，提交阶段使用 0。
        },
        .started_tick = work->started_tick, // 业务登记的阶段起点。
        .budget_ticks = work->budget_ticks, // 登记时的原始期限，单位为 tick。
    };
}

/*
 * 简介：将一份电源阶段副本转换为一项健康观测。
 * 输入：phase 为非空的只读阶段副本，out 为非空可写输出。
 * 返回值：无。通过 out 写出业务模式、当前待办和可用终态。
 * 说明：READY 表示本轮拿到了快照。当前待办和最近终态可同时输出，
 *       两笔工作的原代际、身份及时间分别保留。
 */
static void health_power_map_phase(const power_phase_progress_t *phase, health_observation_t *out)
{
    *out = (health_observation_t){
        .state = HEALTH_VIEW_READY, // App 快照已成功读取。
        .mode = HEALTH_MODE_IDLE,   // 缺省允许空闲，有待办时再置为 RUNNING。
    };

    if (phase->pending_valid)
    {
        out->mode = HEALTH_MODE_RUNNING;
        out->pending_valid = true;
        out->pending = health_power_map_work(&phase->pending);
        out->generation = out->pending.key.generation; // 本轮观测优先跟随当前待办。
    }

    // 电源阶段和健康策略各有自己的终态枚举，按语义逐项映射。
    switch (phase->last_outcome)
    {
        case POWER_PHASE_SUCCEEDED:
            out->terminal.kind = HEALTH_TERMINAL_SUCCESS;
            break;

        case POWER_PHASE_CANCELLED:
            out->terminal.kind = HEALTH_TERMINAL_CANCELLED;
            break;

        case POWER_PHASE_FAILED:
            out->terminal.kind = HEALTH_TERMINAL_FAILED;
            break;

        case POWER_PHASE_NONE:
        default:
            // 保留已填好的待办或空闲观测，终态沿用默认的 NONE。
            return;
    }

    // 最近终态可能属于旧代际，身份和期限从该终态自己的工作记录复制。
    out->terminal.work = health_power_map_work(&phase->last_work);
    out->terminal.happened_tick = phase->last_happened_tick; // App 确认结案的原始 tick。

    if (!out->pending_valid)
    {
        // 没有当前待办时，用终态代际作为本轮观测代际。
        out->generation = out->terminal.work.key.generation;
    }
}

