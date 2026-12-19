#ifndef WATCH_WATCHDOG_TEST_H
#define WATCH_WATCHDOG_TEST_H

#include <rtthread.h>

#ifdef WATCH_HCPU_WDT_TEST
#include "watchdog_hcpu.h"

typedef enum
{
    WATCHDOG_TEST_MOTION = 1,
    WATCHDOG_TEST_MONITOR
} watchdog_test_kind_t;

typedef enum
{
    WATCHDOG_TEST_EMPTY = 0,
    WATCHDOG_TEST_QUEUED,
    WATCHDOG_TEST_RUNNING,
    WATCHDOG_TEST_ENDED,
    WATCHDOG_TEST_EXPIRED,
    WATCHDOG_TEST_REJECTED
} watchdog_test_state_t;

typedef struct
{
    uint32_t id;                  // 本次开机的原请求 ID，0 表示无请求。
    watchdog_test_kind_t kind;
    watchdog_test_state_t state;
    uint32_t expected_generation; // Motion 当前运行代际，monitor 请求填 0。
    uint32_t queued_tick;
    uint32_t started_tick;        // 曾经领取成功才有效。
    uint32_t ended_tick;          // 只有终态已发布时有效。
    uint32_t last_feed_tick;      // 领取时记录最后一笔已校验的喂狗。
    uint32_t idle_hits_at_start;   // 领取时的 idle 运行凭据。
} watchdog_test_record_t;

rt_err_t watchdog_test_init(void);
void watchdog_test_update_gate(const watchdog_hcpu_status_t *wdt);
rt_err_t watchdog_test_request(watchdog_test_kind_t kind, uint32_t generation, uint32_t *id);
bool watchdog_test_take(watchdog_test_kind_t kind, uint32_t generation,
                        bool ready, watchdog_test_record_t *out);
void watchdog_test_finish(uint32_t id);
rt_err_t watchdog_test_read(watchdog_test_record_t *out, uint32_t *idle_hits);
#endif

#endif
