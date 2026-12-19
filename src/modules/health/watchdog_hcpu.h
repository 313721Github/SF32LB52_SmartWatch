#ifndef WATCH_WATCHDOG_HCPU_H
#define WATCH_WATCHDOG_HCPU_H

#include <rtthread.h>
#include "watchdog_policy.h"

typedef struct
{
    watchdog_decision_t decision;
    watchdog_policy_rc_t policy_rc;
    rt_err_t arm_rc;                // ARM 的驱动操作及读回结果。
    rt_err_t feed_rc;               // 最近一次 KEEPALIVE 的校验结果。
    bool arm_attempted;
    bool wdt1_active;
    bool iwdt_active;
    bool residual_active;          // 启用失败且回退后仍有计数器活动。
    bool last_feed_valid;
    uint32_t last_feed_tick;       // 最近一次执行并通过校验的喂狗时点。
    uint32_t feed_count;
    uint32_t max_feed_gap_ticks;   // 首次喂狗只建立计时基线。
    uint32_t wdt1_reload[2];       // CVR0 / CVR1 原始读回。
    uint32_t iwdt_reload[2];
} watchdog_hcpu_status_t;

watchdog_policy_rc_t watchdog_hcpu_owner_begin(uint32_t now_tick, uint32_t lane_mask);

void watchdog_hcpu_owner_step(uint32_t now_tick, const watchdog_observation_t *observation,
                             watchdog_hcpu_status_t *out);
bool watchdog_hcpu_get_irq(uint32_t *tick);

#endif