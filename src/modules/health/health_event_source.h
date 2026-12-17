#ifndef WATCH_HEALTH_EVENT_SOURCE_H
#define WATCH_HEALTH_EVENT_SOURCE_H

#include <rtthread.h>
#include "health_policy.h"

#define HEALTH_EVENT_LIVE_CAPACITY    16U  // 队列深度 8 外，另留执行、UI 暂存和发送预留空间。
#define HEALTH_EVENT_HISTORY_CAPACITY 16U  // 每个来源保留的最近终态数，满后覆盖最早记录。
#define HEALTH_EVENT_BUDGET_MS        300U // 普通事件从投递到处理终态的候选预算。

typedef enum
{
    HEALTH_EVENT_FREE = 0, // 槽位可复用。
    HEALTH_EVENT_RESERVED, // 已分配身份，尚未确认入队。
    HEALTH_EVENT_QUEUED, // 投递成功，等待消费者取件。
    HEALTH_EVENT_ACTIVE // 已取件，等待本地处理或延迟探针到期。
} health_event_state_t;

typedef struct
{
    health_event_state_t state; // 槽位当前阶段，监测只把 QUEUED 和 ACTIVE 当作待办。
    health_work_t work; // 原始代际、ID、投递起点及预算，随队列消息按值保存。
} health_event_slot_t;

typedef struct
{
    uint32_t untracked; // 当前因容量不足未取得 ID 的工作数，含投递结果未确认的预留。
    uint32_t tracking_overflow; // 申请跟踪槽失败的累计次数。
    uint32_t history_overwrite; // 终态环写满后覆盖旧记录的累计次数。
    uint32_t completed; // 成功结案的累计次数。
    uint32_t failed; // 失败结案的累计次数。
    uint32_t cancelled; // 被输入门等业务规则取消的累计次数。
    uint32_t late; // 终态时间超过原预算的累计次数，可与前三种终态统计重叠。
    uint32_t max_elapsed_ticks; // 投递到实际结案的最大耗时，单位为单调 tick。
} health_event_stats_t;

typedef struct
{
    uint32_t generation; // 队列生命周期代际，每次建立队列递增并跳过 0。
    uint32_t next_id; // 最近分配的本代际请求 ID，下一次递增分配。
    uint32_t history_next; // 终态环下一写入位置。
    uint32_t history_count; // 终态环已写入的有效项数，上限为环容量。
    health_event_slot_t live[HEALTH_EVENT_LIVE_CAPACITY]; // 在途表，按原请求身份查找。终态发布后槽位可复用。
    health_terminal_t history[HEALTH_EVENT_HISTORY_CAPACITY]; // 已结算记录，保存原请求身份、期限和实际完成 tick。
    health_event_stats_t stats; // 来源统计，与待办和终态在同一短临界区复制。
} health_event_source_t;

/* 所有者在发布新队列前调用。此时旧队列和生产者均不可访问来源。 */
void health_event_start(health_event_source_t *source);
/* ID 为 0 表示记账容量不足。业务仍可投递，并结算观测缺口。 */
health_work_t health_event_reserve(health_event_source_t *source, uint32_t budget_ticks);
void health_event_post_result(health_event_source_t *source, const health_work_t *work,
                              rt_err_t send_rc);
void health_event_claim(health_event_source_t *source, const health_work_t *work);
void health_event_finish(health_event_source_t *source, const health_work_t *work,
                         health_terminal_kind_t kind, uint32_t happened_tick);
/* 在同一短临界区复制待办、终态和统计。tracked 可空。 */
rt_err_t health_event_read(const health_event_source_t *source, health_view_state_t state,
                           const health_key_t *tracked, health_observation_t *out,
                           health_event_stats_t *stats);
rt_err_t app_event_health_read(const health_key_t *tracked, health_observation_t *out,
                               health_event_stats_t *stats);
rt_err_t ui_event_health_read(const health_key_t *tracked, health_observation_t *out,
                              health_event_stats_t *stats);

#endif
