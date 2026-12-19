#include "watchdog_hcpu.h"
#include <rtdevice.h>
#include <drivers/watchdog.h>
#include "drv_wdt.h"
#include "bf0_hal.h"
#include "bf0_hal_rtc.h"

#define WATCH_WDT_ARM_ENABLED 1    // 本批保持 0。
#define WATCH_WDT_TIMEOUT_S   10U  // 后续资格验证的候选值。

static watchdog_policy_t g_wdt_policy;
static watchdog_hcpu_status_t g_wdt_status;
static volatile uint32_t g_wdt_irq_hook_tick;
static volatile uint32_t g_wdt_irq_hook_seen;
#if WATCH_WDT_ARM_ENABLED
static rt_device_t g_hcpu_wdt;
#endif

void wdt_store_exception_information(void);


//公开函数声明
watchdog_policy_rc_t watchdog_hcpu_owner_begin(uint32_t now_tick, uint32_t lane_mask);      //为健康线程建立一次固定长度的启动等待

void watchdog_hcpu_owner_step(uint32_t now_tick, const watchdog_observation_t *observation,
                             watchdog_hcpu_status_t *out);  //消费本轮健康结论，执行至多一个策略动作并复制诊断
//私有函数声明
static rt_err_t watchdog_hcpu_arm_checked(void);        //启用并核验项目拥有的 WDT1 与 IWDT
static rt_err_t watchdog_hcpu_feed_checked(void);       //按本轮授权执行一次 KEEPALIVE喂狗 并校验可观测状态

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：为健康线程建立一次固定长度的启动等待。
 * 输入：now_tick 为启动等待起点，lane_mask 为任务14已启用的分项。
 * 返回值：纯策略初始化或 begin 的原返回码。
 * 说明：仅由 health 线程启动时调用一次，此处不访问 WDT 寄存器。
 */
watchdog_policy_rc_t watchdog_hcpu_owner_begin(uint32_t now_tick, uint32_t lane_mask)
{
    if (WATCH_WDT_ARM_ENABLED == 0)
    {
        g_wdt_status.decision = (watchdog_decision_t){
            .state = WATCHDOG_DISARMED,
            .action = WATCHDOG_ACTION_NONE,
            .first_fault = WATCHDOG_REASON_NONE,
            .fault_lane = HEALTH_LANE_COUNT
        };
        return WATCHDOG_POLICY_OK;
    }
    // 启动已经失败时，保留并返回第一次失败的错误码。
    if (g_wdt_status.policy_rc != WATCHDOG_POLICY_OK)
        return g_wdt_status.policy_rc;

    // 启动成功后拒绝重复 begin，避免重算启动宽限。
    if (g_wdt_policy.initialized) return WATCHDOG_POLICY_BAD_STATE;

    const watchdog_policy_config_t config =
    {
        .startup_ticks = rt_tick_from_millisecond(15000),
        .freshness_ticks = rt_tick_from_millisecond(1000),
        .feed_period_ticks = rt_tick_from_millisecond(500),
        .lane_mask = lane_mask
    };

    // 先在局部对象上初始化。配置合法后才开始计算启动宽限。
    watchdog_policy_t initial = {0};
    watchdog_policy_rc_t rc = watchdog_policy_init(&initial, &config);
    if (rc == WATCHDOG_POLICY_OK)
        rc = watchdog_policy_begin(&initial, now_tick);

    // 保存原始返回码。两步都成功后才发布可运行的策略对象。
    g_wdt_status.policy_rc = rc;
    if (rc == WATCHDOG_POLICY_OK)
        g_wdt_policy = initial;

    // 成功时是 WAIT_READY，失败时仍是 DISARMED。
    g_wdt_status.decision = (watchdog_decision_t){
        .state = g_wdt_policy.state,
        .action = WATCHDOG_ACTION_NONE,
        .first_fault = WATCHDOG_REASON_NONE,
        .fault_lane = HEALTH_LANE_COUNT
    };

    return rc;
}


/*
 * 简介：消费本轮健康结论，执行至多一个策略动作并复制诊断。
 * 输入：now_tick 为执行时点，observation 为本轮报告，out 为可写副本。
 * 返回值：无。
 * 说明：仅由 health 线程调用。硬件操作在发布快照的临界区之外。
 */
void watchdog_hcpu_owner_step( uint32_t now_tick, const watchdog_observation_t *observation, watchdog_hcpu_status_t *out)
{
    if (WATCH_WDT_ARM_ENABLED == 0)
    {
        if (out != RT_NULL)
            *out = g_wdt_status;
        return;
    }
    watchdog_decision_t decision =
    {
        .action = WATCHDOG_ACTION_NONE,
        .fault_lane = HEALTH_LANE_COUNT
    };

    // 启动阶段未成功，或已有策略调用错误时，只发布诊断。
    if (g_wdt_policy.initialized &&
        g_wdt_status.policy_rc == WATCHDOG_POLICY_OK)
    {
        watchdog_policy_rc_t rc = watchdog_policy_step(&g_wdt_policy, now_tick, observation, &decision);

        if (rc != WATCHDOG_POLICY_OK)
        {
            // 策略调用失败，本轮没有可执行的授权。
            decision.action = WATCHDOG_ACTION_NONE;
        }
        else if (WATCH_WDT_ARM_ENABLED == 1)
        {
            if (decision.action == WATCHDOG_ACTION_ARM)
            {
                g_wdt_status.arm_rc = watchdog_hcpu_arm_checked();

                // 驱动调用和读回都有耗时，用完成后的 tick 结算 ARM。
                const uint32_t arm_done_tick = (uint32_t)rt_tick_get();
                rc = watchdog_policy_finish_arm( &g_wdt_policy, arm_done_tick, g_wdt_status.arm_rc == RT_EOK);
            }
            else if (decision.action == WATCHDOG_ACTION_FEED)
            {
                g_wdt_status.feed_rc = watchdog_hcpu_feed_checked();

                if (g_wdt_status.feed_rc == RT_EOK)
                {
                    // 记录本次喂狗通过校验的时点。
                    const uint32_t feed_done_tick = (uint32_t)rt_tick_get();

                    // 第一次成功只建立基线，从第二次开始统计间隔。
                    if (g_wdt_status.last_feed_valid)
                    {
                        const uint32_t gap =feed_done_tick - g_wdt_status.last_feed_tick;

                        if (gap > g_wdt_status.max_feed_gap_ticks)
                            g_wdt_status.max_feed_gap_ticks = gap;
                    }

                    g_wdt_status.last_feed_tick = feed_done_tick;
                    g_wdt_status.last_feed_valid = true;
                    ++g_wdt_status.feed_count;
                }
                else
                {
                    // 本轮喂狗失败，立即锁存停喂原因。
                    rc = watchdog_policy_driver_failed(&g_wdt_policy);
                }
            }
        }

        // 只在出现错误时写入，保留首次非 OK 的策略返回码。
        if (rc != WATCHDOG_POLICY_OK)
            g_wdt_status.policy_rc = rc;
    }

    // action 表示策略本轮发出的动作，state 和故障是结算后的结果。
    decision.state = g_wdt_policy.state;
    decision.first_fault = g_wdt_policy.first_fault;
    decision.fault_lane = g_wdt_policy.initialized ? g_wdt_policy.fault_lane : HEALTH_LANE_COUNT;

    g_wdt_status.decision = decision;
    if (out != NULL)
        *out = g_wdt_status;
}

/*
 * 简介：记录 SDK WDT IRQ 处理到达回调位置的见证。
 * 输入：无。
 * 返回值：无。
 * 说明：由 SDK IRQ 调用，只写 RAM。该回调位于 SDK 重装之后。
 */
void wdt_store_exception_information(void)
{
    g_wdt_irq_hook_tick = (uint32_t)rt_tick_get();
    g_wdt_irq_hook_seen = 1U;
}

/*
 * 简介：复制当前上电周期的 IRQ 回调见证。
 * 输入：tick 为非空的时点输出。
 * 返回值：已记录回调时返回 true，否则返回 false 并输出 0。
 * 说明：供 Shell 在线读取，普通 RAM 标记在复位后失效。
 */
bool watchdog_hcpu_get_irq(uint32_t *tick)
{
    if (tick == RT_NULL)
    {
        return false;
    }
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool seen = g_wdt_irq_hook_seen != 0U;
    *tick = seen ? g_wdt_irq_hook_tick : 0U;
    rt_hw_interrupt_enable(level);
    return seen;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：启用并核验项目拥有的 WDT1 与 IWDT。
 * 输入：无，由持有本轮 ARM 授权的 health 线程调用。
 * 返回值：两路启用且读回符合预期返回 RT_EOK，失败保留首个错误。
 * 说明：本函数可改变硬件状态。只允许同一次开机尝试一次。
 */
static rt_err_t watchdog_hcpu_arm_checked(void)
{
#if !WATCH_WDT_ARM_ENABLED
    return -RT_ENOSYS;
#else
    const uint32_t active_bit = WDT_WDT_SR_WDT_ACTIVE;
    const uint32_t response_bit = WDT_WDT_CR_RESPONSE_MODE;
    const uint32_t wdt_clock_hz = LXT_FREQ;
    uint32_t timeout_s = WATCH_WDT_TIMEOUT_S;
    uint32_t enabled = 0U;

    // 本次开机只允许尝试一次，失败后也保留这次尝试记录。
    if (g_wdt_status.arm_attempted)
        return -RT_EBUSY;

    g_wdt_status.arm_attempted = true;

    // 如果已有计数器运行或 wdt 已注册，保留现场并拒绝接管。
    g_wdt_status.wdt1_active = (hwp_wdt1->WDT_SR & active_bit) != 0U;
    g_wdt_status.iwdt_active = (hwp_iwdt->WDT_SR & active_bit) != 0U;

    if (g_wdt_status.wdt1_active ||
        g_wdt_status.iwdt_active ||
        rt_device_find("wdt") != RT_NULL)
    {
        return -RT_EBUSY;
    }

    // ENOSYS 表示默认喂狗回调未挂入。EOK 表示找到并移除了它，
    // 这说明现场和预期不同，因此本次仍拒绝 ARM。
    rt_err_t rc = rt_thread_idle_delhook(rt_hw_watchdog_pet);
    if (rc == RT_EOK)
        return -RT_EBUSY;
    if (rc != -RT_ENOSYS)
        return rc;

    rc = rt_wdt_init();
    if (rc != RT_EOK)
        return rc;

    rt_device_t dev = rt_device_find("wdt");
    if (dev == RT_NULL)
        return -RT_ENOSYS;

    rc = rt_device_open(dev, RT_DEVICE_FLAG_RDWR);
    if (rc != RT_EOK)
        return rc;

    // GET_STATUS 读取驱动启用标志。活动位要在启用后另行读回。
    rc = rt_device_control(dev, RT_DEVICE_CTRL_WDT_GET_STATUS, &enabled);
    if (rc != RT_EOK)
        return rc;
    if (enabled != 1U)
        return -RT_ERROR;

    // 固定 SDK 的 SET_TIMEOUT 会初始化并启动计数。
    // 两路可能只成功一路，即使返回错误也要读回活动位。
    const rt_err_t set_rc = rt_device_control(dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout_s);

    g_wdt_status.wdt1_active = (hwp_wdt1->WDT_SR & active_bit) != 0U;
    g_wdt_status.iwdt_active = (hwp_iwdt->WDT_SR & active_bit) != 0U;
    g_wdt_status.wdt1_reload[0] = hwp_wdt1->WDT_CVR0;
    g_wdt_status.wdt1_reload[1] = hwp_wdt1->WDT_CVR1;
    g_wdt_status.iwdt_reload[0] = hwp_iwdt->WDT_CVR0;
    g_wdt_status.iwdt_reload[1] = hwp_iwdt->WDT_CVR1;

    const bool wdt1_ok =
        g_wdt_status.wdt1_active &&
        (hwp_wdt1->WDT_CR & response_bit) != 0U &&
        g_wdt_status.wdt1_reload[0] == wdt_clock_hz * timeout_s &&
        g_wdt_status.wdt1_reload[1] == wdt_clock_hz * WDT_REBOOT_TIMEOUT;

    const bool iwdt_ok =
        g_wdt_status.iwdt_active &&
        (hwp_iwdt->WDT_CR & response_bit) != 0U &&
        g_wdt_status.iwdt_reload[0] ==
            wdt_clock_hz * (timeout_s + IWDT_RELOAD_DIFFTIME) &&
        g_wdt_status.iwdt_reload[1] == wdt_clock_hz * IWDT_RELOAD_DIFFTIME;

    if (set_rc == RT_EOK && wdt1_ok && iwdt_ok)
    {
        // 两路都验证通过后，才把句柄交给后续 FEED 使用。
        g_hcpu_wdt = dev;
        return RT_EOK;
    }

    // 预检确认两路原本都停着。失败时只停止本次启用后仍活动的计数器。
    if (g_wdt_status.wdt1_active)
    {
        WDT_HandleTypeDef wdt1 = { .Instance = hwp_wdt1 };
        __HAL_WDT_STOP(&wdt1);
    }

    if (g_wdt_status.iwdt_active)
    {
        WDT_HandleTypeDef iwdt = { .Instance = hwp_iwdt };
        __HAL_WDT_STOP(&iwdt);
    }

    // 停止宏没有返回码。重新读活动位，记录是否还有计数器在运行。
    g_wdt_status.wdt1_active = (hwp_wdt1->WDT_SR & active_bit) != 0U;
    g_wdt_status.iwdt_active = (hwp_iwdt->WDT_SR & active_bit) != 0U;
    g_wdt_status.residual_active =
        g_wdt_status.wdt1_active || g_wdt_status.iwdt_active;

    return set_rc != RT_EOK ? set_rc : -RT_ERROR;
#endif
}

/*
 * 简介：按本轮授权执行一次 KEEPALIVE喂狗 并校验可观测状态。
 * 输入：无，由持有 FEED 授权的 health 线程调用。
 * 返回值：控制与可观测状态校验通过返回 RT_EOK，否则返回原错误。
 * 说明：设备和两路活动位必须有效。本函数不补喂、不重试。
 */
static rt_err_t watchdog_hcpu_feed_checked(void)
{
#if !WATCH_WDT_ARM_ENABLED
    return -RT_ENOSYS;
#else
    if (g_hcpu_wdt == RT_NULL)
        return -RT_ENOSYS;

    const uint32_t active_bit = WDT_WDT_SR_WDT_ACTIVE;
    uint32_t enabled = 0U;

    // 喂狗前确认驱动允许喂狗，且两路硬件都在计数。
    rt_err_t rc = rt_device_control( g_hcpu_wdt, RT_DEVICE_CTRL_WDT_GET_STATUS, &enabled);

    g_wdt_status.wdt1_active = (hwp_wdt1->WDT_SR & active_bit) != 0U;
    g_wdt_status.iwdt_active = (hwp_iwdt->WDT_SR & active_bit) != 0U;

    if (rc != RT_EOK)
        return rc;

    if (enabled != 1U ||
        !g_wdt_status.wdt1_active ||
        !g_wdt_status.iwdt_active)
    {
        return -RT_ERROR;
    }

    // SDK 已进入超时处理时，不再发出新的刷新请求。
    if (g_wdt_irq_hook_seen != 0U)
    {
        return -RT_ERROR;
    }

    // 每份 FEED 授权只发一次请求，HCPU 驱动在内部刷新两路。
    const rt_err_t feed_rc = rt_device_control(g_hcpu_wdt, RT_DEVICE_CTRL_WDT_KEEPALIVE, RT_NULL);

    // 复读驱动标志和硬件活动位，供状态诊断。
    enabled = 0U;
    rc = rt_device_control(g_hcpu_wdt, RT_DEVICE_CTRL_WDT_GET_STATUS, &enabled);

    g_wdt_status.wdt1_active = (hwp_wdt1->WDT_SR & active_bit) != 0U;
    g_wdt_status.iwdt_active = (hwp_iwdt->WDT_SR & active_bit) != 0U;

    // 如果 KEEPALIVE 本身失败，优先保留它的原始错误码。
    if (feed_rc != RT_EOK)
        return feed_rc;

    if (rc != RT_EOK)
        return rc;

    if (enabled != 1U ||
        !g_wdt_status.wdt1_active ||
        !g_wdt_status.iwdt_active)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
#endif
}
