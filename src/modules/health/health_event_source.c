#include "health_event_source.h"
#include "rthw.h"
#include <string.h>

#define HEALTH_EVENT_TERMINAL_KEEP_MS 5000U // 未被显式追踪的终态可供空闲期诊断读取的时长。

/*
 * 简介：比较两个事件凭据是否属于同一请求。
 * 输入：a 和 b 为按值传入的事件身份。
 * 返回值：代际和 ID 均相同返回 true，否则返回 false。
 * 说明：队列重新建立后，即使 ID 重用，新旧请求也各自结算。
 */
static bool same_key(health_key_t a, health_key_t b)
{
    return a.generation == b.generation && a.id == b.id;
}

/*
 * 简介：将累计统计饱和递增。
 * 输入：counter 为非空计数地址。
 * 返回值：无。
 * 说明：累计值到达 UINT32_MAX 后保持饱和。调用者负责并发保护。
 */
static void increment(uint32_t *counter)
{
    if (*counter != UINT32_MAX)
    {
        ++*counter;
    }
}

/*
 * 简介：按原代际和 ID 查找仍占用的跟踪槽。
 * 输入：source 为已初始化来源，key 为私有队列消息中的身份。
 * 返回值：命中返回槽位地址，未命中返回 RT_NULL。
 * 说明：调用时须持有短临界区。槽位地址只在本次临界区内使用。
 */
static health_event_slot_t *find_live(health_event_source_t *source, health_key_t key)
{
    for (unsigned int i = 0; i < HEALTH_EVENT_LIVE_CAPACITY; ++i)
    {
        if (source->live[i].state != HEALTH_EVENT_FREE &&
            same_key(source->live[i].work.key, key))
        {
            return &source->live[i];
        }
    }
    return RT_NULL;
}

/*
 * 简介：为新建队列开始一代独立的事件跟踪。
 * 输入：source 为所有者的静态来源，首次使用前须零初始化。
 * 返回值：无。
 * 说明：由所有者在发布新队列前调用。此时来源不可被并发访问。
 */
void health_event_start(health_event_source_t *source)
{
    const uint32_t generation = source->generation + 1U;
    memset(source, 0, sizeof(*source));
    source->generation = generation == 0U ? 1U : generation;
}

/*
 * 简介：在尝试投递前预留事件身份并冻结时间预算。
 * 输入：source 为已初始化来源，budget_ticks 为本事件预算，单位为单调 tick。
 * 返回值：返回要随消息复制的凭据。ID 为 0 表示槽位不足。
 * 说明：预留项须由发送结果或成功取件确认。容量不足时普通事件仍可投递。
 */
health_work_t health_event_reserve(health_event_source_t *source, uint32_t budget_ticks)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    health_work_t work = {
        .key.generation = source->generation,
        .started_tick = (uint32_t)rt_tick_get(),
        .budget_ticks = budget_ticks,
    };

    for (unsigned int i = 0; i < HEALTH_EVENT_LIVE_CAPACITY; ++i)
    {
        health_event_slot_t *slot = &source->live[i];
        if (slot->state == HEALTH_EVENT_FREE)
        {
            if (++source->next_id == 0U)
            {
                ++source->next_id;
            }
            work.key.id = source->next_id;
            *slot = (health_event_slot_t){HEALTH_EVENT_RESERVED, work};
            rt_hw_interrupt_enable(level);
            return work;
        }
    }
    /* 监测容量不足只留下计数缺口，消息仍按原队列规则处理。 */
    increment(&source->stats.tracking_overflow);
    ++source->stats.untracked;
    rt_hw_interrupt_enable(level);
    return work;
}

/*
 * 简介：用消息队列发送结果结算本次预留。
 * 输入：source 为事件来源，work 为本次原始凭据，send_rc 为 rt_mq_send() 的返回码。
 * 返回值：无。
 * 说明：仅更新原 ID 仍处于 RESERVED 的槽。消费线程先取件或已结案时保留其结果。
 */
void health_event_post_result(health_event_source_t *source, const health_work_t *work,
                              rt_err_t send_rc)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    if (work->key.id == 0U)
    {
        /* 未跟踪消息仍可先消费完。仅发送失败在这里撤销预留。 */
        if (send_rc != RT_EOK)
        {
            --source->stats.untracked;
        }
    }
    else
    {
        health_event_slot_t *slot = find_live(source, work->key);
        if (slot != RT_NULL && slot->state == HEALTH_EVENT_RESERVED)
        {
            slot->state = send_rc == RT_EOK ? HEALTH_EVENT_QUEUED : HEALTH_EVENT_FREE;
        }
    }
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：在消费线程成功出队时确认事件进入处理阶段。
 * 输入：source 为队列来源，work 为随原消息出队的凭据。
 * 返回值：无。
 * 说明：成功出队本身即可证明已入队，因此 RESERVED 也可以直接进入 ACTIVE。
 */
void health_event_claim(health_event_source_t *source, const health_work_t *work)
{
    if (work->key.id == 0U)
    {
        return;
    }

    const rt_base_t level = rt_hw_interrupt_disable();
    health_event_slot_t *slot = find_live(source, work->key);
    if (slot != RT_NULL)
    {
        /* 消费者可能在发送函数返回前就取得消息。 */
        slot->state = HEALTH_EVENT_ACTIVE;
    }
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：按原请求发布一次处理终态。
 * 输入：source 为事件来源，work 为原凭据，kind 为成功、失败或取消，
 *       happened_tick 为处理实际结束时的单调 tick。
 * 返回值：无。
 * 说明：已跟踪请求先写终态再释放槽位。ID 为 0 时只结算未跟踪计数和结果统计。
 */
void health_event_finish(health_event_source_t *source, const health_work_t *work,
                         health_terminal_kind_t kind, uint32_t happened_tick)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    health_event_slot_t *slot = work->key.id == 0U ? RT_NULL : find_live(source, work->key);
    if (work->key.id == 0U)
    {
        --source->stats.untracked;
    }
    else if (slot != RT_NULL && slot->state == HEALTH_EVENT_ACTIVE)
    {
        if (source->history_count < HEALTH_EVENT_HISTORY_CAPACITY)
        {
            ++source->history_count;
        }
        else
        {
            increment(&source->stats.history_overwrite);
        }
        /* 同一临界区先写终态，再归还在途槽，读者可直接按原 ID 对账。 */
        source->history[source->history_next] = (health_terminal_t){
            .kind = kind, .work = slot->work, .happened_tick = happened_tick,
        };
        source->history_next = (source->history_next + 1U) % HEALTH_EVENT_HISTORY_CAPACITY;
        slot->state = HEALTH_EVENT_FREE;
    }
    else
    {
        rt_hw_interrupt_enable(level);
        return;
    }

    if (kind == HEALTH_TERMINAL_SUCCESS)
    {
        increment(&source->stats.completed);
    }
    else if (kind == HEALTH_TERMINAL_CANCELLED)
    {
        increment(&source->stats.cancelled);
    }
    else
    {
        increment(&source->stats.failed);
    }

    /* 以实际结束时刻计算耗时。无符号差值支持 tick 回绕。 */
    const uint32_t elapsed = happened_tick - work->started_tick;
    if (elapsed > source->stats.max_elapsed_ticks)
    {
        source->stats.max_elapsed_ticks = elapsed;
    }
    if (elapsed > work->budget_ticks)
    {
        increment(&source->stats.late);
    }
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：复制同一时点的待办、可用终态和来源统计。
 * 输入：source 为队列来源，state 为所有者当前可用状态，tracked 为可空的已追踪身份，
 *       out 和 stats 为非空输出。
 * 返回值：可用或启动中返回 RT_EOK，来源未就绪返回 -RT_EBUSY，
 *         无法确认空闲的跟踪缺口返回 -RT_EFULL，输出指针非法返回 -RT_EINVAL。
 * 说明：优先给出 tracked 对应的待办或终态。其他待办按等待时长选择，同 tick 以 ID 顺序区分。
 */
rt_err_t health_event_read(const health_event_source_t *source, health_view_state_t state,
                           const health_key_t *tracked, health_observation_t *out,
                           health_event_stats_t *stats)
{
    if (out == RT_NULL || stats == RT_NULL)
    {
        return -RT_EINVAL;
    }

    *out = (health_observation_t){.state = state};
    const uint32_t keep_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_EVENT_TERMINAL_KEEP_MS);
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t now = (uint32_t)rt_tick_get();
    *stats = source->stats;
    if (state != HEALTH_VIEW_READY)
    {
        rt_hw_interrupt_enable(level);
        return state == HEALTH_VIEW_STARTING ? RT_EOK : -RT_EBUSY;
    }

    out->generation = source->generation;
    /* 已追踪且仍在途的事件优先，避免其他待办使原请求丢失。 */
    for (unsigned int i = 0; i < HEALTH_EVENT_LIVE_CAPACITY; ++i)
    {
        const health_event_slot_t *slot = &source->live[i];
        if (slot->state != HEALTH_EVENT_QUEUED && slot->state != HEALTH_EVENT_ACTIVE)
        {
            continue;
        }
        if (tracked != RT_NULL && same_key(*tracked, slot->work.key))
        {
            out->pending = slot->work;
            out->pending_valid = true;
            break;
        }

        const uint32_t age = now - slot->work.started_tick;
        const uint32_t current_age = now - out->pending.started_tick;
        const bool earlier_id = out->pending.key.id - slot->work.key.id < 0x80000000U;
        if (!out->pending_valid || age > current_age || (age == current_age && earlier_id))
        {
            out->pending = slot->work;
            out->pending_valid = true;
        }
    }

    /* 从最新往回找。已追踪 ID 的终态优先，其余只提供尚在保留期的最近终态。 */
    for (unsigned int i = 0; i < source->history_count; ++i)
    {
        const unsigned int index =
            (source->history_next + HEALTH_EVENT_HISTORY_CAPACITY - 1U - i) %
            HEALTH_EVENT_HISTORY_CAPACITY;
        const health_terminal_t *terminal = &source->history[index];
        if (tracked != RT_NULL && same_key(*tracked, terminal->work.key))
        {
            out->terminal = *terminal;
            break;
        }
        if (out->terminal.kind == HEALTH_TERMINAL_NONE &&
            now - terminal->happened_tick < keep_ticks)
        {
            out->terminal = *terminal;
        }
    }

    /* 缺少记录的在途请求不能证明空闲。已知待办仍维持原截止时间。 */
    if (source->stats.untracked != 0U && !out->pending_valid &&
        (tracked == RT_NULL || out->terminal.kind == HEALTH_TERMINAL_NONE ||
         !same_key(*tracked, out->terminal.work.key)))
    {
        out->state = HEALTH_VIEW_MISSING;
        rt_hw_interrupt_enable(level);
        return -RT_EFULL;
    }
    out->mode = out->pending_valid ? HEALTH_MODE_RUNNING : HEALTH_MODE_IDLE;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}
