#include "watchdog_test.h"

#ifdef WATCH_HCPU_WDT_TEST
#include <rthw.h>
#ifdef RT_USING_FINSH
#include <finsh.h>
#include <string.h>
#endif

#define WATCHDOG_TEST_TTL_MS 2000U     // 目标线程领取请求的最长等待。
#define WATCHDOG_TEST_FEED_AGE_MS 1000U // 注入准入使用近期已校验的喂狗。

static watchdog_test_record_t g_test; // 从 EMPTY 离开后，本次开机不再接受新请求。
static bool g_idle_hook_ready;
static volatile uint32_t g_idle_hits;
static bool g_test_armed;
static bool g_test_last_feed_valid;
static uint32_t g_test_last_feed_tick;

static void watchdog_test_idle_hook(void);
static bool watchdog_test_gate_open(uint32_t now);
static void watchdog_test_expire(uint32_t now);
#ifdef RT_USING_FINSH
static bool watchdog_test_parse_generation(const char *text, uint32_t *generation);
static int watchdog_test_shell(int argc, char **argv);
#endif

/*
 * 简介：提供 idle 持续运行的计数证据。
 * 输入：无。
 * 返回值：无。
 * 说明：由诊断候选的 idle hook 调用。只累加 RAM 计数。
 */
static void watchdog_test_idle_hook(void)
{
    ++g_idle_hits;
}

/*
 * 简介：初始化本次开机的诊断观测。
 * 输入：无。
 * 返回值：成功返回 RT_EOK，注册失败返回原错误。
 * 说明：由 health 线程入口调用一次。失败时拒绝注入，健康监测继续。
 */
rt_err_t watchdog_test_init(void)
{
    const rt_err_t rc = rt_thread_idle_sethook(watchdog_test_idle_hook);
    const rt_base_t level = rt_hw_interrupt_disable();
    g_idle_hook_ready = rc == RT_EOK;
    rt_hw_interrupt_enable(level);
    return rc;
}

/*
 * 简介：复制当前允许注入所需的最少看门狗状态。
 * 输入：wdt 为本轮已结算的非空状态副本。
 * 返回值：无。
 * 说明：由 health 所有者在 owner_step() 后调用，复制后不保留指针。
 */
void watchdog_test_update_gate(const watchdog_hcpu_status_t *wdt)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    g_test_armed = wdt->policy_rc == WATCHDOG_POLICY_OK &&
                   wdt->decision.state == WATCHDOG_ARMED &&
                   wdt->wdt1_active && wdt->iwdt_active && !wdt->residual_active;
    g_test_last_feed_valid = wdt->last_feed_valid;
    g_test_last_feed_tick = wdt->last_feed_tick;
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：投递本次开机唯一的一笔停滞请求。
 * 输入：kind 为合法目标，generation 为目标代际，id 为非空输出。
 * 返回值：投递成功为 RT_EOK，非法为 -RT_EINVAL，门控不满足为 -RT_EBUSY。
 * 说明：由 Shell 调用。投递成功表示排队，实际开始以目标线程领取为准。
 */
rt_err_t watchdog_test_request(watchdog_test_kind_t kind, uint32_t generation, uint32_t *id)
{
    if (id == RT_NULL ||
        !((kind == WATCHDOG_TEST_MOTION && generation != 0U) ||
          (kind == WATCHDOG_TEST_MONITOR && generation == 0U)))
    {
        return -RT_EINVAL;
    }

    rt_err_t rc = -RT_EBUSY;
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t now = (uint32_t)rt_tick_get();
    if (g_test.state == WATCHDOG_TEST_EMPTY && watchdog_test_gate_open(now))
    {
        g_test = (watchdog_test_record_t){
            .id = 1U, // 每次开机只受理一笔，与主机轮次和启动边界联合对账。
            .kind = kind,
            .state = WATCHDOG_TEST_QUEUED,
            .expected_generation = generation,
            .queued_tick = now
        };
        *id = g_test.id;
        rc = RT_EOK;
    }
    rt_hw_interrupt_enable(level);
    return rc;
}

/*
 * 简介：由目标线程领取仍有效的请求。
 * 输入：kind 为本线程目标，generation 为本线程代际，ready 为当前准入条件，
 *       out 为非空领取记录。
 * 返回值：成功领取返回 true。
 * 说明：按单调 tick 核对排队期限，错误目标不能消费该请求。
 */
bool watchdog_test_take(watchdog_test_kind_t kind, uint32_t generation,
                        bool ready, watchdog_test_record_t *out)
{
    if (out == RT_NULL)
    {
        return false;
    }

    bool taken = false;
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t now = (uint32_t)rt_tick_get();
    watchdog_test_expire(now);
    if (g_test.state == WATCHDOG_TEST_QUEUED && g_test.kind == kind)
    {
        if (g_test.expected_generation != generation || !watchdog_test_gate_open(now))
        {
            g_test.state = WATCHDOG_TEST_REJECTED;
            g_test.ended_tick = now;
        }
        else if (ready)
        {
            g_test.state = WATCHDOG_TEST_RUNNING;
            g_test.started_tick = now;
            g_test.last_feed_tick = g_test_last_feed_tick;
            g_test.idle_hits_at_start = g_idle_hits;
            *out = g_test;
            taken = true;
        }
    }
    rt_hw_interrupt_enable(level);

    if (taken)
    {
        rt_kprintf("[WDT][TEST_BEGIN] id=%u kind=%u gen=%u tick=%u feed_tick=%u\n",
                   (unsigned int)out->id, (unsigned int)out->kind,
                   (unsigned int)out->expected_generation, (unsigned int)out->started_tick,
                   (unsigned int)out->last_feed_tick);
    }
    return taken;
}

/*
 * 简介：归还仍属于本线程的原请求。
 * 输入：id 为领取时得到的原请求 ID。
 * 返回值：无。
 * 说明：只结束同 ID 的 RUNNING，保留开始与结束证据。
 */
void watchdog_test_finish(uint32_t id)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    if (g_test.state == WATCHDOG_TEST_RUNNING && g_test.id == id)
    {
        g_test.ended_tick = (uint32_t)rt_tick_get();
        g_test.state = WATCHDOG_TEST_ENDED;
    }
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：复制一次性注入状态和独立 idle 计数。
 * 输入：out、idle_hits 为两个非空输出。
 * 返回值：成功返回 RT_EOK，参数非法返回 -RT_EINVAL。
 * 说明：只读设备状态。快照同时结算从未领取的过期请求。
 */
rt_err_t watchdog_test_read(watchdog_test_record_t *out, uint32_t *idle_hits)
{
    if (out == RT_NULL || idle_hits == RT_NULL)
    {
        return -RT_EINVAL;
    }

    const rt_base_t level = rt_hw_interrupt_disable();
    watchdog_test_expire((uint32_t)rt_tick_get());
    *out = g_test;
    *idle_hits = g_idle_hits;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

/*
 * 简介：检查停滞试验的启用、喂狗和 idle 见证条件。
 * 输入：now 为当前单调 tick。
 * 返回值：允许投递或领取返回 true。
 * 说明：调用者持短临界区，使用同一次快照中的最后喂狗时点。
 */
static bool watchdog_test_gate_open(uint32_t now)
{
    return g_idle_hook_ready && g_idle_hits != 0U && g_test_armed &&
           g_test_last_feed_valid &&
           (now - g_test_last_feed_tick) < (uint32_t)rt_tick_from_millisecond(WATCHDOG_TEST_FEED_AGE_MS);
}

/*
 * 简介：终止超过领取期限且仍在排队的请求。
 * 输入：now 为当前单调 tick。
 * 返回值：无。
 * 说明：调用者持短临界区。领取成功的请求由原所有者结算。
 */
static void watchdog_test_expire(uint32_t now)
{
    if (g_test.state == WATCHDOG_TEST_QUEUED &&
        (now - g_test.queued_tick) >= (uint32_t)rt_tick_from_millisecond(WATCHDOG_TEST_TTL_MS))
    {
        g_test.ended_tick = now;
        g_test.state = WATCHDOG_TEST_EXPIRED;
    }
}

#ifdef RT_USING_FINSH
/*
 * 简介：解析 Motion 当前运行代际。
 * 输入：text 为十进制字符串，generation 为非空输出。
 * 返回值：完整非零且未溢出返回 true。
 * 说明：仅在 Shell 中使用，拒绝符号、尾缀及越界。
 */
static bool watchdog_test_parse_generation(const char *text, uint32_t *generation)
{
    uint32_t value = 0U;
    for (; *text != '\0'; ++text)
    {
        if (*text < '0' || *text > '9')
        {
            return false;
        }
        const uint32_t digit = (uint32_t)(*text - '0');
        if (value > (UINT32_MAX - digit) / 10U)
        {
            return false;
        }
        value = value * 10U + digit;
    }
    if (value == 0U)
    {
        return false;
    }
    *generation = value;
    return true;
}

/*
 * 简介：查看诊断状态或投递一次停滞请求。
 * 输入：argc、argv 为 Shell 参数。
 * 返回值：读取和投递返回原错误码，参数非法为 -RT_EINVAL。
 * 说明：不直接暂停线程、改动喂狗或访问 Flash。
 */
static int watchdog_test_shell(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "status") == 0)
    {
        watchdog_test_record_t record;
        uint32_t idle_hits;
        uint32_t irq_tick;
        const rt_err_t rc = watchdog_test_read(&record, &idle_hits);
        if (rc != RT_EOK)
        {
            return rc;
        }

        const bool irq_seen = watchdog_hcpu_get_irq(&irq_tick);
        rt_kprintf("[WDT][TEST] id=%u kind=%u state=%u gen=%u\n",
                   (unsigned int)record.id, (unsigned int)record.kind,
                   (unsigned int)record.state, (unsigned int)record.expected_generation);
        rt_kprintf("[WDT][TEST_TICKS] queued=%u started=%u ended=%u feed=%u\n",
                   (unsigned int)record.queued_tick, (unsigned int)record.started_tick,
                   (unsigned int)record.ended_tick, (unsigned int)record.last_feed_tick);
        rt_kprintf("[WDT][TEST_WITNESS] idle_start=%u idle_now=%u irq_hook_seen=%u irq_tick=%u\n",
                   (unsigned int)record.idle_hits_at_start, (unsigned int)idle_hits,
                   (unsigned int)irq_seen, (unsigned int)irq_tick);
        return RT_EOK;
    }

    uint32_t generation = 0U;
    watchdog_test_kind_t kind;
    if (argc == 2 && strcmp(argv[1], "monitor") == 0)
    {
        kind = WATCHDOG_TEST_MONITOR;
    }
    else if (argc == 3 && strcmp(argv[1], "motion") == 0 &&
             watchdog_test_parse_generation(argv[2], &generation))
    {
        kind = WATCHDOG_TEST_MOTION;
    }
    else
    {
        rt_kprintf("usage: wdt_test status | motion <run_gen> | monitor\n");
        return -RT_EINVAL;
    }

    uint32_t id = 0U;
    const rt_err_t rc = watchdog_test_request(kind, generation, &id);
    rt_kprintf("[WDT][TEST_REQUEST] rc=%d id=%u kind=%u gen=%u\n",
               (int)rc, (unsigned int)id, (unsigned int)kind, (unsigned int)generation);
    return rc;
}

MSH_CMD_EXPORT_ALIAS(watchdog_test_shell, wdt_test, bounded watchdog diagnostics);
#endif
#endif
