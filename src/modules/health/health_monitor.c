#include "health_monitor.h"
#include "health_power_source.h"
#include "health_sensor_source.h"
#include "health_motion_source.h"
#ifdef WATCH_HCPU_WDT_TEST
#include "watchdog_test.h"
#endif
#include "rthw.h"
#include <string.h>

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#define HEALTH_MONITOR_POLL_MS     100U // 每轮完成后休眠的毫秒数，实际间隔由报告统计。
#define HEALTH_MONITOR_STACK_BYTES 2048U // 静态线程栈大小，单位为字节。
#define HEALTH_MONITOR_PRIORITY   25U  // RT-Thread 线程优先级。
#define HEALTH_MONITOR_SLICE       5U  // 同优先级线程的时间片，单位为 tick。
#define HEALTH_MONITOR_STARTUP_MS 2000U // Sensor 和 Motion 的观察候选启动宽限。
#define HEALTH_MONITOR_CFG_STARTUP_MS 3000U // 配置服务首次加载的候选观察宽限。
#ifdef BSP_BLE_SIBLES
#define HEALTH_MONITOR_BLE_STARTUP_MS 12000U // 覆盖 SDK READY 的 10 秒预算及服务启动余量。
#endif

static struct rt_thread g_health_thread; // 由启动流程初始化的静态线程对象。
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t g_health_stack[HEALTH_MONITOR_STACK_BYTES]; // 满足 RT-Thread 对齐要求的静态栈。

/* 启动完成后，监测线程独占这三个工作对象。 */
static health_policy_t g_health_policy; // 跨轮保留待办身份和原始期限。
static health_observation_t g_health_observations[HEALTH_LANE_COUNT]; // 本轮输入，按监测项索引。
static health_report_t g_health_report; // 纯策略输出的工作报告。

static bool g_health_started;      // 启动流程使用的标志，成功启动后避免重复创建。
static bool g_health_status_valid; // 是否已发布首份报告，与发布副本一起受临界区保护。
static health_monitor_status_t g_health_published; // 最近一次发布的完整状态副本。

static void health_monitor_entry(void *parameter);

/*
 * 简介：初始化并启动显示、采样、计步和事件处理的观察线程。
 * 输入：无。
 * 返回值：启动成功或已启动返回 RT_EOK，策略配置无效返回 -RT_EINVAL，
 *         线程初始化或启动失败返回原错误码。
 * 说明：由 main 启动流程串行调用。启动失败时回收已初始化的静态线程对象。
 */
rt_err_t health_monitor_start(void)
{
    if (g_health_started)
    {
        return RT_EOK;
    }

    // 仅启用本轮确有来源的项目。显示继续沿用原来的零启动宽限。
    health_policy_config_t config = {0};
    const uint32_t startup_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_MONITOR_STARTUP_MS);
    config.lanes[HEALTH_LANE_IMU] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_MAG] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_ALS] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_MOTION] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_APP] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_UI] = (health_lane_config_t){true, startup_ticks};
    config.lanes[HEALTH_LANE_DISPLAY_SUBMIT].enabled = true;
    config.lanes[HEALTH_LANE_DISPLAY_RESULT].enabled = true;
#ifdef BSP_BLE_SIBLES
    const uint32_t ble_startup_ticks =
        (uint32_t)rt_tick_from_millisecond(HEALTH_MONITOR_BLE_STARTUP_MS);
    config.lanes[HEALTH_LANE_BLE_RX] = (health_lane_config_t){true, ble_startup_ticks};
    config.lanes[HEALTH_LANE_BLE_TX] = (health_lane_config_t){true, ble_startup_ticks};
    config.lanes[HEALTH_LANE_BLE_STATUS_TX] = (health_lane_config_t){true, ble_startup_ticks};
#endif
    const uint32_t cfg_startup_ticks =
        (uint32_t)rt_tick_from_millisecond(HEALTH_MONITOR_CFG_STARTUP_MS);
    config.lanes[HEALTH_LANE_CONFIG_PICK] = (health_lane_config_t){true, cfg_startup_ticks};
    config.lanes[HEALTH_LANE_CONFIG_COMMIT] = (health_lane_config_t){true, cfg_startup_ticks};
    if (health_policy_init(&g_health_policy, &config,
                           (uint32_t)rt_tick_get()) != HEALTH_POLICY_OK)
    {
        return -RT_EINVAL;
    }

    rt_err_t rc = rt_thread_init(&g_health_thread, "health", health_monitor_entry,
                                 RT_NULL, g_health_stack, sizeof(g_health_stack),
                                 HEALTH_MONITOR_PRIORITY, HEALTH_MONITOR_SLICE);
    if (rc != RT_EOK)
    {
        return rc;
    }

    rc = rt_thread_startup(&g_health_thread);
    if (rc != RT_EOK)
    {
        // 初始化成功但启动失败时，释放静态线程对象，允许启动流程重试。
        (void)rt_thread_detach(&g_health_thread);
        return rc;
    }

    g_health_started = true;
    return RT_EOK;
}

/*
 * 简介：复制最近一次监测报告。
 * 输入：out 为调用者提供的非空输出。
 * 返回值：成功为 RT_EOK，未发布为 -RT_EBUSY，参数无效为 -RT_EINVAL。
 * 说明：和发布端使用同一短临界区。失败时保留 out 原值。
 */
rt_err_t health_monitor_get_status(health_monitor_status_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_err_t rc = -RT_EBUSY;
    const rt_base_t level = rt_hw_interrupt_disable();
    if (g_health_status_valid)
    {
        *out = g_health_published;
        rc = RT_EOK;
    }
    rt_hw_interrupt_enable(level);
    return rc;
}

/*
 * 简介：周期采集显示、采样、计步和事件处理进展，运行纯策略并发布状态。
 * 输入：parameter 未使用。
 * 返回值：无。
 * 说明：监测线程独占工作缓冲。各来源在短临界区复制证据，策略判定在锁外执行。
 */
static void health_monitor_entry(void *parameter)
{
    health_motion_source_state_t motion_source = {0};
    static health_monitor_status_t next; // 唯一监测线程的工作副本，避免大报告占用线程栈。
    (void)parameter;

#ifdef WATCH_HCPU_WDT_OWNER
    uint32_t lane_mask = 0U;

    for (uint32_t i = 0U; i < HEALTH_LANE_COUNT; ++i)
    {
        if (g_health_policy.lanes[i].enabled)
            lane_mask |= UINT32_C(1) << i;
    }

    const watchdog_policy_rc_t wdt_begin_rc =watchdog_hcpu_owner_begin((uint32_t)rt_tick_get(), lane_mask);

    if (wdt_begin_rc != WATCHDOG_POLICY_OK)
        rt_kprintf("[HEALTH][WDT_BEGIN] rc=%d\n", (int)wdt_begin_rc);
#endif

#ifdef WATCH_HCPU_WDT_TEST
    const rt_err_t test_rc = watchdog_test_init();
    if (test_rc != RT_EOK)
    {
        rt_kprintf("[WDT][TEST_INIT] rc=%d\n", (int)test_rc);
    }
#endif

    while (1)
    {
#ifdef WATCH_HCPU_WDT_TEST
        watchdog_test_record_t request;
        if (watchdog_test_take(WATCHDOG_TEST_MONITOR, 0U, true, &request))
        {
            // 保持调度和 IRQ 开放，仅暂停本线程的健康采样及喂狗。
            rt_thread_mdelay(90000);
            watchdog_test_finish(request.id);
        }
#endif
        const uint32_t read_begin = (uint32_t)rt_tick_get();

        bool display_ready = false;
        next.power_read_rc = health_power_read(
            &g_health_observations[HEALTH_LANE_DISPLAY_SUBMIT],
            &g_health_observations[HEALTH_LANE_DISPLAY_RESULT],
            &display_ready);

        bool imu_available = false;
        next.sensor_read_rc = health_sensor_read(
            &g_health_observations[HEALTH_LANE_IMU],
            &g_health_observations[HEALTH_LANE_MAG],
            &g_health_observations[HEALTH_LANE_ALS],
            &imu_available);
        next.motion_read_rc = health_motion_read(&motion_source,
                                                 &g_health_observations[HEALTH_LANE_IMU],
                                                 imu_available,
                                                 &g_health_observations[HEALTH_LANE_MOTION]);

        /* 将原待办身份交还给来源，优先取回同 ID 终态后再接下一笔工作。 */
        const health_lane_state_t *app = &g_health_policy.lanes[HEALTH_LANE_APP];
        const health_lane_state_t *ui = &g_health_policy.lanes[HEALTH_LANE_UI];
        next.app_read_rc = app_event_health_read(app->open_valid ? &app->open.key : RT_NULL,
                                                &g_health_observations[HEALTH_LANE_APP],
                                                &next.app_events);
        next.ui_read_rc = ui_event_health_read(ui->open_valid ? &ui->open.key : RT_NULL,
                                              &g_health_observations[HEALTH_LANE_UI],
                                              &next.ui_events);

#ifdef BSP_BLE_SIBLES
        /* BLE 三项用同一副本。静态暂存区由监测线程独占，节省线程栈。 */
        static watch_ble_health_snapshot_t ble;
        const health_lane_state_t *rx = &g_health_policy.lanes[HEALTH_LANE_BLE_RX];
        const health_lane_state_t *result_tx = &g_health_policy.lanes[HEALTH_LANE_BLE_TX];
        const health_lane_state_t *status_tx = &g_health_policy.lanes[HEALTH_LANE_BLE_STATUS_TX];
        next.ble_read_rc = ble_service_health_read(rx->open_valid ? &rx->open.key : RT_NULL,
                           result_tx->open_valid ? &result_tx->open.key : RT_NULL,
                           status_tx->open_valid ? &status_tx->open.key : RT_NULL, &ble);
        g_health_observations[HEALTH_LANE_BLE_RX] = ble.rx;
        g_health_observations[HEALTH_LANE_BLE_TX] = ble.result_tx;
        g_health_observations[HEALTH_LANE_BLE_STATUS_TX] = ble.status_tx;
        next.ble_link = ble.link;
        next.ble_result_diag = ble.result_diag;
        next.ble_status_diag = ble.status_diag;
#endif

        /* 两阶段从同一份配置快照对账；监测线程不等待配置锁。 */
        static config_health_snapshot_t cfg;
        const health_lane_state_t *pick_open = &g_health_policy.lanes[HEALTH_LANE_CONFIG_PICK];
        const health_lane_state_t *commit_open = &g_health_policy.lanes[HEALTH_LANE_CONFIG_COMMIT];
        next.cfg_read_rc = config_service_health_read(pick_open->open_valid ? &pick_open->open.key : RT_NULL,
                              commit_open->open_valid ? &commit_open->open.key : RT_NULL, &cfg);
        g_health_observations[HEALTH_LANE_CONFIG_PICK] = cfg.pick;
        g_health_observations[HEALTH_LANE_CONFIG_COMMIT] = cfg.commit;
        next.cfg_pick_diag = cfg.pick_diag;
        next.cfg_commit_diag = cfg.commit_diag;
        next.cfg_omit = cfg.omit;
        next.cfg_phase = cfg.phase;
        next.cfg_backend = cfg.backend;
        next.cfg_desired_generation = cfg.desired_generation;
        next.cfg_result_generation = cfg.result_generation;
        next.cfg_last_commit = cfg.last_commit;
        next.cfg_load_error = cfg.load_error;

        // 所有来源取完才取同一个判定 tick，使新发布的锚点可正常比较。
        const uint32_t observed = (uint32_t)rt_tick_get();
        const uint32_t collect_ticks = (uint32_t)(observed - read_begin);

        if (collect_ticks > next.max_collect_ticks)
        {
            next.max_collect_ticks = collect_ticks;
        }

        // 首轮没有上一个观测点。后续用无符号差值计算间隔，支持 tick 回绕。
        if (next.samples != 0U)
        {
            const uint32_t gap_ticks = (uint32_t)(observed - next.observed_tick);
            if (gap_ticks > next.max_gap_ticks)
            {
                next.max_gap_ticks = gap_ticks;
            }
        }
        if (next.samples != UINT32_MAX)
        {
            ++next.samples;
        }
        next.observed_tick = observed;

        // 取样失败也运行策略，对应来源已填 MISSING，其余来源独立评估。
        next.policy_rc = health_policy_step(&g_health_policy, observed,
                                             g_health_observations, &g_health_report);
        if (next.policy_rc == HEALTH_POLICY_OK)
        {
            next.overall_level = g_health_report.overall_level;
            next.primary_lane = g_health_report.primary_lane;
            next.submit = g_health_report.lanes[HEALTH_LANE_DISPLAY_SUBMIT];
            next.result = g_health_report.lanes[HEALTH_LANE_DISPLAY_RESULT];
            next.imu = g_health_report.lanes[HEALTH_LANE_IMU];
            next.mag = g_health_report.lanes[HEALTH_LANE_MAG];
            next.als = g_health_report.lanes[HEALTH_LANE_ALS];
            next.motion = g_health_report.lanes[HEALTH_LANE_MOTION];
            next.app = g_health_report.lanes[HEALTH_LANE_APP];
            next.ui = g_health_report.lanes[HEALTH_LANE_UI];
            next.cfg_pick = g_health_report.lanes[HEALTH_LANE_CONFIG_PICK];
            next.cfg_commit = g_health_report.lanes[HEALTH_LANE_CONFIG_COMMIT];
#ifdef BSP_BLE_SIBLES
            next.ble_rx = g_health_report.lanes[HEALTH_LANE_BLE_RX];
            next.ble_tx = g_health_report.lanes[HEALTH_LANE_BLE_TX];
            next.ble_status_tx = g_health_report.lanes[HEALTH_LANE_BLE_STATUS_TX];
#endif
        }
        else
        {
            // 清掉上一轮的判定字段，调用者通过 policy_rc 确认本轮有效性。
            next.overall_level = HEALTH_LEVEL_NORMAL;
            next.primary_lane = HEALTH_LANE_COUNT;
            next.submit = (health_lane_result_t){0};
            next.result = (health_lane_result_t){0};
            next.imu = (health_lane_result_t){0};
            next.mag = (health_lane_result_t){0};
            next.als = (health_lane_result_t){0};
            next.motion = (health_lane_result_t){0};
            next.app = (health_lane_result_t){0};
            next.ui = (health_lane_result_t){0};
            next.cfg_pick = (health_lane_result_t){0};
            next.cfg_commit = (health_lane_result_t){0};
#ifdef BSP_BLE_SIBLES
            next.ble_rx = (health_lane_result_t){0};
            next.ble_tx = (health_lane_result_t){0};
            next.ble_status_tx = (health_lane_result_t){0};
#endif
        }

#ifdef WATCH_HCPU_WDT_OWNER
        const watchdog_observation_t wdt_observation = {
            .startup_ready = display_ready && imu_available &&
                             next.app_read_rc == RT_EOK &&
                             next.ui_read_rc == RT_EOK,
            .report_rc = next.policy_rc,
            .report = next.policy_rc == HEALTH_POLICY_OK
                      ? &g_health_report
                      : RT_NULL
        };

        // 驱动操作在临界区外执行，随后和健康报告一起发布。
        watchdog_hcpu_owner_step((uint32_t)rt_tick_get(),
                                &wdt_observation, &next.watchdog);
#ifdef WATCH_HCPU_WDT_TEST
        watchdog_test_update_gate(&next.watchdog);
#endif
#endif

        // 短临界区只发布值副本和有效标志，Shell 从 getter 复制后再打印。
        const rt_base_t level = rt_hw_interrupt_disable();
        g_health_published = next;
        g_health_status_valid = true;
        rt_hw_interrupt_enable(level);

        rt_thread_mdelay(HEALTH_MONITOR_POLL_MS);
    }
}

#ifdef RT_USING_FINSH
/*
 * 简介：打印一个监测项的当前判定、锚点和可用的旧项证据。
 * 输入：name 为分项名称，lane 为已复制报告中的有效分项。
 * 返回值：无。
 * 说明：字段使用固定的 key=value。只有相应有效标志置位时才读取工作证据。
 */
static void health_diag_print_lane(const char *name, const health_lane_result_t *lane)
{
    rt_kprintf("[HEALTH][LANE] lane=%s level=%u reason=%u mode=%u work_valid=%u\n",
               name, (unsigned int)lane->level, (unsigned int)lane->reason,
               (unsigned int)lane->mode, (unsigned int)lane->work_valid);
    if (lane->work_valid)
    {
        rt_kprintf("[HEALTH][WORK] lane=%s generation=%u id=%u age_ticks=%u budget_ticks=%u started_tick=%u\n",
                   name, (unsigned int)lane->work.key.generation,
                   (unsigned int)lane->work.key.id, (unsigned int)lane->age_ticks,
                   (unsigned int)lane->work.budget_ticks,
                   (unsigned int)lane->work.started_tick);
    }

    if (lane->progress.valid)
    {
        rt_kprintf("[HEALTH][PROGRESS] lane=%s kind=%u generation=%u seq=%u anchor_tick=%u budget_ticks=%u\n",
                   name, (unsigned int)lane->progress.kind, (unsigned int)lane->progress_generation,
                   (unsigned int)lane->progress.sequence, (unsigned int)lane->progress.anchor_tick,
                   (unsigned int)lane->progress.budget_ticks);
        rt_kprintf("[HEALTH][AGE] lane=%s age_valid=%u age_ticks=%u\n", name,
                   (unsigned int)lane->progress_age_valid, (unsigned int)lane->age_ticks);
    }

    if (lane->previous_missing)
    {
        rt_kprintf("[HEALTH][PREVIOUS_MISSING] lane=%s generation=%u id=%u\n",
                   name, (unsigned int)lane->previous_key.generation,
                   (unsigned int)lane->previous_key.id);
    }
    if (lane->previous_settlement.valid)
    {
        const health_settlement_t *previous = &lane->previous_settlement;
        rt_kprintf("[HEALTH][PREVIOUS_SETTLEMENT] lane=%s generation=%u id=%u level=%u reason=%u age_ticks=%u\n",
                   name, (unsigned int)previous->work.key.generation,
                   (unsigned int)previous->work.key.id, (unsigned int)previous->level,
                   (unsigned int)previous->reason, (unsigned int)previous->age_ticks);
    }
}

/*
 * 简介：打印 App 或 UI 队列的事件跟踪统计。
 * 输入：lane 为分项名称，stats 为已复制的统计，read_rc 为本轮来源读取结果。
 * 返回值：无。
 * 说明：在 Shell 中打印值副本，观察正常结案、超期和跟踪容量缺口。
 */
static void health_diag_print_events(const char *lane, const health_event_stats_t *stats,
                                     rt_err_t read_rc)
{
    rt_kprintf("[HEALTH][EVENTS] lane=%s read_rc=%d done=%u failed=%u cancelled=%u late=%u "
               "max_ticks=%u untracked=%u tracking_overflow=%u history_overwrite=%u\n",
               lane, (int)read_rc, (unsigned int)stats->completed,
               (unsigned int)stats->failed, (unsigned int)stats->cancelled,
               (unsigned int)stats->late, (unsigned int)stats->max_elapsed_ticks,
               (unsigned int)stats->untracked, (unsigned int)stats->tracking_overflow,
               (unsigned int)stats->history_overwrite);
}

#ifdef BSP_BLE_SIBLES
/*
 * 简介：输出一个 BLE TX 分项的发送历史和实际终态。
 * 输入：name 为分项名，diag 为当前报告中的只读发送诊断副本。
 * 返回值：无。
 * 说明：按短行输出，避免 128 字节控制台缓冲截掉尾部字段。
 */
static void health_diag_print_ble_tx(const char *name, const watch_ble_health_tx_diag_t *diag)
{
    rt_kprintf("[HEALTH][BLE_TX] lane=%s pending_protocol_id=%u overwrites=%u\n",
               name, (unsigned int)diag->pending_protocol_id,
               (unsigned int)diag->history_overwrites);
    const health_terminal_t *last = &diag->last.terminal;
    if (last->kind != HEALTH_TERMINAL_NONE)
    {
        rt_kprintf("[HEALTH][BLE_END] lane=%s gen=%u id=%u tick=%u\n", name,
                   (unsigned int)last->work.key.generation, (unsigned int)last->work.key.id,
                   (unsigned int)last->happened_tick);
        rt_kprintf("[HEALTH][BLE_END_KIND] lane=%s kind=%u cause=%u protocol_id=%u\n", name,
                   (unsigned int)last->kind, (unsigned int)diag->last.reason,
                   (unsigned int)diag->last.protocol_id);
    }
}
#endif

/*
 * 简介：分行打印配置阶段的真实终态诊断。
 * 输入：name 为阶段名称，diag 为同轮采集的诊断副本。
 * 返回值：无。
 * 说明：输出原批次 ID、实际目标代际和终态 tick，避免控制台长行截断。
 */
static void health_diag_print_config_stage(const char *name, const config_health_lane_diag_t *diag)
{
    rt_kprintf("[HEALTH][CFG_STAGE] lane=%s target=%u overwrites=%u\n", name,
               (unsigned int)diag->target_generation, (unsigned int)diag->history_overwrites);
    const health_terminal_t *last = &diag->last.terminal;
    if (last->kind != HEALTH_TERMINAL_NONE)
    {
        rt_kprintf("[HEALTH][CFG_END] lane=%s gen=%u id=%u tick=%u\n", name,
                   (unsigned int)last->work.key.generation, (unsigned int)last->work.key.id,
                   (unsigned int)last->happened_tick);
        rt_kprintf("[HEALTH][CFG_END_KIND] lane=%s kind=%u cause=%u target=%u\n", name,
                   (unsigned int)last->kind, (unsigned int)diag->last.cause,
                   (unsigned int)diag->last.target_generation);
    }
}

/*
 * 简介：输出一次当前健康报告。
 * 输入：argc 和 argv 来自 FinSH，仅接受 health_diag status。
 * 返回值：成功为 RT_EOK，参数错误或报告未就绪返回相应错误。
 * 说明：先复制后打印。策略调用失败时，只输出采样统计和返回码。
 */
static int health_diag(int argc, char **argv)
{
    if (argc != 2 || argv == RT_NULL || argv[1] == RT_NULL ||
        strcmp(argv[1], "status") != 0)
    {
        rt_kprintf("usage: health_diag status\n");
        return -RT_EINVAL;
    }

    health_monitor_status_t status;
    const rt_err_t rc = health_monitor_get_status(&status);
    if (rc != RT_EOK)
    {
        rt_kprintf("[HEALTH][STATUS] rc=%d\n", (int)rc);
        return rc;
    }

    // 采集线程与 Shell 各持有自己的副本，打印耗时不会延长采集端的临界区。
    rt_kprintf("[HEALTH][STATUS] samples=%u observed_tick=%u power_read_rc=%d policy_rc=%d\n",
               (unsigned int)status.samples, (unsigned int)status.observed_tick,
               (int)status.power_read_rc, (int)status.policy_rc);
    rt_kprintf("[HEALTH][SOURCE] sensor_read_rc=%d motion_read_rc=%d\n",
               (int)status.sensor_read_rc, (int)status.motion_read_rc);
    rt_kprintf("[HEALTH][TIMING] max_gap_ticks=%u max_collect_ticks=%u\n",
               (unsigned int)status.max_gap_ticks, (unsigned int)status.max_collect_ticks);

#ifdef WATCH_HCPU_WDT_OWNER
    const watchdog_hcpu_status_t *wdt = &status.watchdog;

    rt_kprintf("[HEALTH][WDT] state=%u action=%u first_fault=%u fault_lane=%u policy_rc=%d\n",
               (unsigned int)wdt->decision.state,
               (unsigned int)wdt->decision.action,
               (unsigned int)wdt->decision.first_fault,
               (unsigned int)wdt->decision.fault_lane,
               (int)wdt->policy_rc);

    rt_kprintf("[HEALTH][WDT_HW] arm_attempted=%u arm_rc=%d feed_rc=%d wdt1=%u iwdt=%u residual=%u\n",
               (unsigned int)wdt->arm_attempted,
               (int)wdt->arm_rc, (int)wdt->feed_rc,
               (unsigned int)wdt->wdt1_active,
               (unsigned int)wdt->iwdt_active,
               (unsigned int)wdt->residual_active);

    rt_kprintf("[HEALTH][WDT_RELOAD] wdt1=%u/%u iwdt=%u/%u\n",
               (unsigned int)wdt->wdt1_reload[0], (unsigned int)wdt->wdt1_reload[1],
               (unsigned int)wdt->iwdt_reload[0], (unsigned int)wdt->iwdt_reload[1]);

    rt_kprintf("[HEALTH][WDT_FEED] count=%u last_valid=%u last_tick=%u max_gap_ticks=%u\n",
               (unsigned int)wdt->feed_count,
               (unsigned int)wdt->last_feed_valid,
               (unsigned int)wdt->last_feed_tick,
               (unsigned int)wdt->max_feed_gap_ticks);
#endif

    if (status.policy_rc == HEALTH_POLICY_OK)
    {
        rt_kprintf("[HEALTH][OVERALL] overall_level=%u primary_lane=%u\n",
                   (unsigned int)status.overall_level, (unsigned int)status.primary_lane);
        health_diag_print_lane("submit", &status.submit);
        health_diag_print_lane("result", &status.result);
        health_diag_print_lane("imu", &status.imu);
        health_diag_print_lane("mag", &status.mag);
        health_diag_print_lane("als", &status.als);
        health_diag_print_lane("motion", &status.motion);
        health_diag_print_lane("app", &status.app);
        health_diag_print_lane("ui", &status.ui);
        health_diag_print_events("app", &status.app_events, status.app_read_rc);
        health_diag_print_events("ui", &status.ui_events, status.ui_read_rc);
        health_diag_print_lane("cfg_pick", &status.cfg_pick);
        health_diag_print_lane("cfg_commit", &status.cfg_commit);
        health_diag_print_config_stage("cfg_pick", &status.cfg_pick_diag);
        health_diag_print_config_stage("cfg_commit", &status.cfg_commit_diag);
        rt_kprintf("[HEALTH][CFG] read_rc=%d phase=%u backend=%u load_err=%d\n",
                   (int)status.cfg_read_rc, (unsigned int)status.cfg_phase,
                   (unsigned int)status.cfg_backend, status.cfg_load_error);
        rt_kprintf("[HEALTH][CFG_RESULT] desired=%u result=%u stage=%u err=%d\n",
                   (unsigned int)status.cfg_desired_generation,
                   (unsigned int)status.cfg_result_generation,
                   (unsigned int)status.cfg_last_commit.stage, status.cfg_last_commit.error);
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
        rt_kprintf("[HEALTH][CFG_OMIT] armed=%u hits=%u gen=%u id=%u\n",
                   (unsigned int)status.cfg_omit.armed, (unsigned int)status.cfg_omit.hits,
                   (unsigned int)status.cfg_omit.key.generation, (unsigned int)status.cfg_omit.key.id);
        rt_kprintf("[HEALTH][CFG_OMIT_RESULT] target=%u tick=%u\n",
                   (unsigned int)status.cfg_omit.target_generation,
                   (unsigned int)status.cfg_omit.finished_tick);
#endif
#ifdef BSP_BLE_SIBLES
        health_diag_print_lane("ble_rx", &status.ble_rx);
        health_diag_print_lane("ble_tx", &status.ble_tx);
        health_diag_print_lane("ble_status_tx", &status.ble_status_tx);
        rt_kprintf("[HEALTH][BLE] read_rc=%d err=%d epoch=%u connected=%u result_sub=%u status_sub=%u\n",
                   (int)status.ble_read_rc, (int)status.ble_link.error,
                   (unsigned int)status.ble_link.conn_epoch, (unsigned int)status.ble_link.connected,
                   (unsigned int)status.ble_link.result_subscribed,
                   (unsigned int)status.ble_link.status_subscribed);
        health_diag_print_ble_tx("ble_tx", &status.ble_result_diag);
        health_diag_print_ble_tx("ble_status_tx", &status.ble_status_diag);
#endif
    }
    return RT_EOK;
}

MSH_CMD_EXPORT(health_diag, show health monitoring status);
#endif
