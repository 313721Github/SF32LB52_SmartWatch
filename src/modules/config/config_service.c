#include "config_service.h"
#include "config_service_health.h"
#include "lfs.h"
#include "config_codec.h"
#include "config_select.h"
#include "ptab.h"
#include "config_ram_bd.h"
#include <rthw.h>
#include <string.h>

#define CFG_WORK_STACK_SIZE    4096u        // 配置 worker 的线程栈大小，单位字节
#define CFG_WORK_PRIORITY        22u        // 配置 worker 的 RT-Thread 线程优先级
#define CFG_EVENT_WORK          (1u << 0)   // 有配置工作待检查的事件位，可合并多次唤醒
#define CFG_QUIET_MS            500         // 最后一次更新后等待的静默期，单位毫秒
#define CFG_MAX_DELAY_MS       3000         // 从首个待保存变更起算的合并期限，单位毫秒
#define CFG_WAKE_FALLBACK_MS    100         // 未收到唤醒事件时，worker 的兜底检查间隔，单位毫秒
#define CFG_WORK_SLICE_TICKS 10u            // 配置 worker 的调度时间片，单位 tick
#define CFG_EDIT_BRIGHTNESS_STEP_PCT  5     // 每次编辑增减的亮度百分点

#define CFG_HEALTH_SERVICE_EPOCH 1U // 本次上电唯一一次成功启动的配置服务。
#define CFG_HEALTH_PICK_MS    3200  // 原 3000 ms 合并上限加 200 ms 观察余量。
#define CFG_HEALTH_COMMIT_MS  1000  // 从取件到终态发布的候选预算。
#define CFG_HEALTH_HISTORY       8U // 每阶段保留的原 ID 终态数量。
#define CFG_HEALTH_HISTORY_MS 5000  // 未追踪的近期终态展示期限。
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
#define CFG_HEALTH_ARM_MS       5000   // 一次性布防的有效期。
#define CFG_HEALTH_DIAG_HOLD_MS  500   // 仅选中 RAM 作业的观察窗口。
#endif

// worker 从待保存状态中复制出的一次提交任务。
// 任务取出后，本次提交始终使用这份副本。期间收到的新目标留待后续处理。
typedef struct
{
    config_values_t values;   // 本次写入 A/B 文件的完整配置值副本
    uint32_t generation;      // 该值对应的 RAM 请求代际，用于归属提交结果
    uint32_t sequence;        // 写入文件的磁盘序号，回绕到 0 仍有效
    config_slot_id_t target;  // 本次提交选中的非活动副本，取 A 或 B
    bool is_migration;
    bool health_tracked;      // 通过普通取件流程领取的作业才结算该批健康记录。
    health_key_t health_key;  // 与取件阶段相同的原批次身份。

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
    bool omit_health_terminal; // 仅这笔 RAM 诊断保存可省略成功健康终态。
#endif
#if WATCH_CONFIG_TEST_ENABLE
    config_test_case_t test_case;  // 随作业领取的用例，NONE 表示普通保存
    uint32_t test_id;              // Shell 受理时分配的测试 ID
    uint32_t expected_generation;  // 测试准备阶段绑定的目标代际
#endif
} config_job_t;

static struct rt_mutex g_cfg_lock;  // 保护配置服务上下文，保证状态快照和关联字段一致
static struct rt_event g_cfg_event; // 唤醒配置 worker 检查待办，多个请求可合并到同一事件位
static rt_thread_t g_cfg_thread;    // 配置 worker 的线程句柄，用于管理线程生命周期
static bool g_cfg_ipc_ready;        // 启动成功后置 true，表示服务 IPC 对象已可安全使用

// 配置服务的私有上下文。请求方和 worker 通过 g_cfg_lock 访问共享字段。
typedef struct
{
    config_service_status_t status; // 对外提供的状态快照，包含目标值、已保存值和最近提交结果

    bool pending;                   // 有一批尚未被 worker 取走的保存请求
    bool reload_pending;            // 有一项尚未被 worker 取走的重载请求

    rt_tick_t pending_since;        // 当前待保存批次首次入待办的 tick，用于最大合并期限
    rt_tick_t last_change;          // 当前待保存批次最近一次更新的 tick，用于静默期

#if WATCH_CONFIG_TEST_ENABLE
    config_test_case_t test_pending;  // 等待领取的用例，NONE 表示空闲
    bool test_running;                // worker 已领取，正在执行或读回
    config_test_status_t test_status;  // 最近一次受理的测试及其结果
#endif
    config_test_case_t startup_test; // 本次上电的启动用例，仅首次加载使用

    config_save_stats_t save_stats;
} config_service_context_t;

static config_service_context_t g_cfg_ctx;

typedef struct
{
    bool active_valid;        // 活动凭据有效，ID 可回绕到 0。
    health_work_t active;     // 原身份、起点和预算。
    uint32_t target_generation; // 当前目标或取件后冻结的实际目标代际。
    config_health_terminal_t history[CFG_HEALTH_HISTORY];
    unsigned int next;       // 终态环下一写入位置。
    unsigned int count;      // 当前保留记录数。
    uint32_t overwrites;     // 已覆盖的终态记录数。
} cfg_health_stage_t;

/* 健康证据由配置锁保护。重挂载不清除本次上电的历史。 */
static struct
{
    cfg_health_stage_t pick;
    cfg_health_stage_t commit;
    bool initial_load_done; // 区分首次加载和已经就绪后的显式重挂载。
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
    bool omit_armed;
    rt_tick_t armed_tick;
    config_health_omit_diag_t omit; // 已省略的健康终态审计证据。
#endif
} g_cfg_health;

static void cfg_health_queue_locked(uint32_t generation, rt_tick_t now);
static void cfg_health_clear_pending_locked(health_terminal_kind_t kind,
                                             config_health_end_t cause);
static void cfg_health_take_locked(config_job_t *job, rt_tick_t now);
static void cfg_health_finish_locked(const config_job_t *job,
                                     config_commit_result_t result, rt_tick_t now);
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
static void cfg_health_hold_diagnostic_job(const config_job_t *job);
#endif

//公开函数声明
rt_err_t config_service_start_ram(void);        //选择 RAM 后端并启动配置 worker
rt_err_t config_service_start_nor(void);        //选择 NOR 后端并启动配置 worker
rt_err_t config_service_request_nor_init(uint32_t confirmed_start); //登记一次专用 NOR 的首次初始化请求
rt_err_t config_service_submit(const config_values_t *values,uint32_t *generation);//受理一个完整配置值，并安排合并保存
rt_err_t config_service_submit_edit(config_edit_action_t action, uint32_t *generation);//基于服务内最新目标原子地应用一次相对编辑
rt_err_t config_service_get_status(config_service_status_t *out);   //按原等待语义取得配置快照
rt_err_t config_service_request_reload_ram(void);   //请求 worker 正常重挂载 RAM 卷并重选 A/B
rt_err_t config_service_try_get_status(config_service_status_t *out);   //立即尝试取得配置快照

//私有函数声明
static rt_err_t config_service_start(config_backend_t backend,config_test_case_t startup_test);         //启动指定后端的唯一配置 worker
static void config_worker_entry(void *parameter);                       //独占 LittleFS，串行执行加载、重挂载和提交
static void config_worker_load(config_backend_t backend, bool reload,
                                bool after_init,config_test_case_t startup_test);//挂载或重挂载指定后端，读取 A/B 并发布选择结果
static bool config_worker_take_job(config_job_t *job, rt_tick_t *wait_ticks);   //在期限满足时取出一个不可变的提交快照
static void config_worker_finish(const config_job_t *job,config_commit_result_t result);//发布一次提交的终态
static rt_err_t config_service_copy_status(config_service_status_t *out,rt_int32_t wait_ticks); //按指定等待策略复制配置服务的一致快照
static rt_err_t config_apply_edit(config_edit_action_t action,config_values_t *candidate);      //把一条设置动作应用到配置候选副本

static rt_err_t config_service_submit_impl(const config_values_t *values, config_edit_action_t action,
                                           uint32_t *generation, rt_int32_t wait_ticks);        //在同一把锁下生成候选配置并登记保存状态
static void config_save_count_inc(uint32_t *counter);// 调用方已持有 g_cfg_lock。计数达到上限后保持最大值
static void config_schedule_migration_locked(config_service_status_t *loaded, rt_tick_t now);  // 为选中的 V0 副本登记一次 V1 迁移


#if WATCH_CONFIG_TEST_ENABLE
static void config_worker_fill_job_locked(config_job_t *job);           //根据当前目标和活动副本填写一次提交作业
static int config_worker_test_ram_fallback(config_test_case_t test);    //构造坏 B，重挂载 RAM 卷并验证回退到 A
static int config_worker_test_compat(config_test_status_t *test);       //安装并验证 RAM 试件，必要时绑定一笔后续提交
static bool config_worker_process_test(void);                           //领取并执行一笔待办测试，再发布测试终态
static int config_worker_test_ram_write_fail(config_test_status_t *test_status);//从 B/2/60% 发起一次写 A/3/50% 的故障提交，并重挂载验证旧 B
static bool config_test_is_compat_case(config_test_case_t test);   //第四批 B 的六个编号连续追加。任务 08 编号沿用原值
static int config_worker_verify_compat_commit(config_test_status_t *test);  //验证兼容性提交的结果，必要时重挂载 RAM 卷并验证回退到 A
static void config_worker_run_compat_commit(config_backend_t backend,
                                            const config_job_t *job);  //在指定后端执行一次兼容性提交，必要时重挂载 RAM 卷并验证回退到 A
static rt_err_t config_worker_test_cut_before_open(const config_job_t *job);    //在 NOR 提交取件后、打开目标文件前软件复位，验证回退到 A
static bool config_test_active_matches(const config_test_status_t *test,
                                       const config_record_t *record);  //检查当前活动副本是否与测试记录匹配
static int config_worker_prepare_cut(config_test_status_t *test);  //在 NOR 提交取件后、打开目标文件前软件复位，验证回退到 A
static int config_worker_test_space(config_test_status_t *test);  //在已挂载的 RAM 卷执行空间不足演练，验证提交失败和旧副本保留
#endif

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：选择 RAM 后端并启动配置 worker。
 * 输入：无。
 * 返回值：返回共享启动流程的结果。
 * 说明：实际挂载和加载结果通过配置快照读取。
 */
rt_err_t config_service_start_ram(void)
{
    return config_service_start(CONFIG_BACKEND_RAM, CONFIG_TEST_NONE);
}

/*
 * 简介：选择 NOR 后端并启动配置 worker。
 * 输入：无。
 * 返回值：返回共享启动流程的结果。
 * 说明：worker 首次执行普通只读挂载，初始化由单独请求触发。
 */
rt_err_t config_service_start_nor(void)
{
     return config_service_start(CONFIG_BACKEND_NOR, CONFIG_TEST_NONE);
}

#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：以指定的首次加载故障用例启动 NOR worker。
 * 输入：startup_test 为两种 NOR 启动故障用例之一。
 * 返回值：worker 启动成功返回 RT_EOK，准入或启动失败返回对应错误。
 * 说明：注入命中和加载结果通过 nor_status 查看。
 */
rt_err_t config_service_start_nor_test(config_test_case_t startup_test)
{
    if (startup_test != CONFIG_TEST_NOR_REGISTER_FAIL &&
        startup_test != CONFIG_TEST_NOR_MOUNT_FAIL)
    {
        return -RT_EINVAL;
    }

    return config_service_start(CONFIG_BACKEND_NOR, startup_test);
}
#endif

/*
 * 简介：登记一次专用 NOR 的首次初始化请求。
 * 输入：confirmed_start 为开发者确认的配置区起始地址。
 * 返回值：RT_EOK 表示已登记；地址不符返回 -RT_EINVAL；
 *         后端、阶段或待办条件不满足返回 -RT_EBUSY。
 * 说明：仅线程调用。锁内登记，锁外唤醒，执行结果由 worker 发布。
 */
rt_err_t config_service_request_nor_init(uint32_t confirmed_start)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    bool ipc_ready;
    rt_err_t rc;

    if (confirmed_start != WATCH_CFG_REGION_START_ADDR)
    {
        return -RT_EINVAL;
    }

    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 只有只读核验已经得出 NEEDS_INIT，且 worker 空闲时，才可登记一次。
    if (status->backend != CONFIG_BACKEND_NOR ||
        status->phase != CONFIG_SERVICE_NEEDS_INIT ||
        status->init_pending || status->init_attempted ||
        status->dirty || status->committing ||
        g_cfg_ctx.startup_test != CONFIG_TEST_NONE ||
        g_cfg_ctx.pending || g_cfg_ctx.reload_pending)
    {
        rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    status->init_pending = true;
    rt_mutex_release(&g_cfg_lock);

    // 事件可合并，worker 也会按现有 100 ms 等待上限复查待办。
    (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);
    return RT_EOK;
}
/*
 * 简介：受理一份完整配置并安排合并保存。
 * 输入：values 为调用期间保持有效的配置，generation 为可空输出。
 * 返回值：RAM 受理或去重返回 RT_EOK，其他情况返回错误。
 * 说明：保留现有 Shell 和诊断调用的等待语义。
 *       空卷首次显式提交默认值仍会登记保存。
 */
rt_err_t config_service_submit(const config_values_t *values,
                               uint32_t *generation)
{
    if (!config_values_valid(values))
    {
        return -RT_EINVAL;
    }

    return config_service_submit_impl(values, CONFIG_EDIT_NONE,
                                      generation, RT_WAITING_FOREVER);
}

/*
 * 简介：基于服务内最新目标原子地应用一次相对编辑。
 * 输入：action 为有效设置动作，generation 为可空输出。
 * 返回值：RAM 受理或去重返回 RT_EOK，锁忙返回 -RT_EBUSY。
 * 说明：仅线程调用。成功时才填写请求代际。
 */
rt_err_t config_service_submit_edit(config_edit_action_t action,
                                    uint32_t *generation)
{
    if (action <= CONFIG_EDIT_NONE || action >= CONFIG_EDIT_COUNT)
    {
        return -RT_EINVAL;
    }

    return config_service_submit_impl(RT_NULL, action, generation, 0);
}
/*
 * 简介：按原等待语义取得配置快照。
 * 输入：out 为调用者提供的非空输出缓冲。
 * 返回值：成功返回 RT_EOK，失败返回相应错误。
 * 说明：供现有 Shell 和配置内部调用。
 */
rt_err_t config_service_get_status(config_service_status_t *out)
{
    return config_service_copy_status(out, RT_WAITING_FOREVER);
}
/*
 * 简介：立即尝试取得配置快照。
 * 输入：out 为调用者提供的非空输出缓冲。
 * 返回值：成功返回 RT_EOK；锁忙返回 -RT_EBUSY；其余错误原样返回。
 * 说明：供 app 线程轮询。调用方只在返回 RT_EOK 时采用输出。
 */
rt_err_t config_service_try_get_status(config_service_status_t *out)
{
    const rt_err_t rc = config_service_copy_status(out, 0);

    return (rc == -RT_ETIMEOUT) ? -RT_EBUSY : rc;
}

/*
 * 简介：请求 worker 正常重挂载 RAM 卷并重选 A/B。
 * 返回值：RT_EOK 表示请求已登记，结果由 worker 发布。
 * 说明：仅干净且空闲的 READY 状态可受理。
 *       有未保存目标、提交或重载正在处理或等待时，返回 -RT_EBUSY。
 *       FAULT 状态同样返回 -RT_EBUSY。
 */
rt_err_t config_service_request_reload_ram(void)
{
    const config_service_status_t *status = &g_cfg_ctx.status;
    bool ipc_ready;
    rt_err_t rc;

    // 与 submit() 一样，先确认服务 IPC 已初始化并发布就绪。
    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

#if WATCH_CONFIG_TEST_ENABLE
    // 测试需要独占这段服务流程，防止普通请求改变试件和代际。
    if (g_cfg_ctx.test_pending != CONFIG_TEST_NONE || g_cfg_ctx.test_running)
    {
        rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }
#endif

    // 在同一把锁内检查空闲条件并登记请求。
    // dirty 即使没有待办也要检查，避免重载覆盖尚未保存的 RAM 目标。
    if (status->backend != CONFIG_BACKEND_RAM ||
        status->phase != CONFIG_SERVICE_READY ||
        status->dirty ||status->committing ||
        g_cfg_ctx.pending ||g_cfg_ctx.reload_pending)
    {
        rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    g_cfg_ctx.reload_pending = true;
    rt_mutex_release(&g_cfg_lock);

    // 请求已登记。事件用于及时唤醒，发送失败时由 worker 的超时检查接手。
    (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);

    return RT_EOK;
}

/* ------------------------------------------------------------ 写入测试模块 ------------------------------------------------------------ */
#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：登记一次 RAM 整次提交写失败测试。
 * 输入：test 为 CONFIG_TEST_RAM_WRITE_FAIL；id 为非空请求编号输出。
 * 返回值：受理返回 RT_EOK，参数错误返回 -RT_EINVAL，
 *         后端、盘面或待办条件不符返回 -RT_EBUSY。
 * 说明：Shell 在锁内登记。实际文件核验、注入和提交由 cfgwork 完成。
 */
rt_err_t config_service_request_test(config_test_case_t test, uint32_t *id)
{
    const config_service_status_t *status = &g_cfg_ctx.status;
    bool ipc_ready;
    rt_err_t rc;
    uint32_t request_id;

    // 单槽入口受理三种 RAM 用例。NOR 启动注入有独立入口。
    if (id == RT_NULL ||(test != CONFIG_TEST_RAM_CRC &&
                        test != CONFIG_TEST_RAM_TRUNC &&
                        test != CONFIG_TEST_RAM_WRITE_FAIL&&
         !config_test_is_compat_case(test)))
    {
        return -RT_EINVAL;
    }

    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 准入要求 RAM 卷空闲，且 B/2/60% 已经通过正常提交和读回。
    if (status->backend != CONFIG_BACKEND_RAM ||
        status->phase != CONFIG_SERVICE_READY ||
        status->dirty || status->committing ||
        status->active_schema != CONFIG_SCHEMA_V1 ||
        g_cfg_ctx.pending || g_cfg_ctx.reload_pending ||
        g_cfg_ctx.test_pending != CONFIG_TEST_NONE || g_cfg_ctx.test_running ||
        !status->saved_valid || status->active_slot != CONFIG_SLOT_ID_B ||
        status->active_sequence != UINT32_C(2) ||
        status->saved.brightness_pct != UINT8_C(60))
    {
        rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    request_id = g_cfg_ctx.test_status.id + UINT32_C(1);
    g_cfg_ctx.test_status = (config_test_status_t)
    {
        .test = test,
        .id = request_id,
        .readback_b = { .state = CONFIG_SLOT_IO_ERROR }
    };
    g_cfg_ctx.test_pending = test;

    rt_mutex_release(&g_cfg_lock);

    *id = request_id;
    (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);
    return RT_EOK;
}

/*
 * 登记一次提交前复位或真实空间不足测试。
 * 锁内保留当前活动记录和请求 ID。Flash 与文件操作由 cfgwork 执行。
 */
rt_err_t config_service_request_storage_test(config_test_case_t test,
                                            uint32_t confirmed_start,
                                            uint32_t *id)
{
    const config_service_status_t *status = &g_cfg_ctx.status;
    config_backend_t expected;
    bool ipc_ready;
    uint32_t request_id;
    rt_err_t rc;

    if (id == RT_NULL)
    {
        return -RT_EINVAL;
    }

    switch (test)
    {
        case CONFIG_TEST_RAM_SPACE:
            if (confirmed_start != 0u)
            {
                return -RT_EINVAL;
            }
            expected = CONFIG_BACKEND_RAM;
            break;

        case CONFIG_TEST_NOR_CUT_BEFORE_OPEN:
            expected = CONFIG_BACKEND_NOR;
            break;

#if WATCH_CONFIG_TEST_NOR_SPACE
        case CONFIG_TEST_NOR_SPACE:
            expected = CONFIG_BACKEND_NOR;
            break;
#endif

        default:
            return -RT_EINVAL;
    }

    if (expected == CONFIG_BACKEND_NOR &&
        (confirmed_start != CONFIG_TEST_NOR_START ||
         confirmed_start != WATCH_CFG_REGION_START_ADDR))
    {
        return -RT_EINVAL;
    }

    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();
    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    if (status->backend != expected ||
        status->phase != CONFIG_SERVICE_READY ||
        !status->saved_valid || status->active_schema != CONFIG_SCHEMA_V1 ||
        (status->active_slot != CONFIG_SLOT_ID_A &&
         status->active_slot != CONFIG_SLOT_ID_B) ||
        status->dirty || status->committing ||
        status->init_pending || status->migration_pending ||
        g_cfg_ctx.pending || g_cfg_ctx.reload_pending ||
        g_cfg_ctx.test_pending != CONFIG_TEST_NONE || g_cfg_ctx.test_running ||
        (expected == CONFIG_BACKEND_NOR &&
         (status->nor_diag.probe_stage != CONFIG_NOR_STAGE_READY ||
          status->nor_diag.probe_rc != 0 ||
          !status->nor_diag.mount_attempted ||
          status->nor_diag.mount_rc != 0)))
    {
        (void)rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    request_id = g_cfg_ctx.test_status.id + UINT32_C(1);
    g_cfg_ctx.test_status = (config_test_status_t)
    {
        .test = test,
        .id = request_id,
        .confirmed_start = confirmed_start,
        .before_slot = status->active_slot,
        .before_sequence = status->active_sequence,
        .before_values = status->saved
    };
    g_cfg_ctx.test_pending = test;

    (void)rt_mutex_release(&g_cfg_lock);
    *id = request_id;
    (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);
    return RT_EOK;
}

/*
 * 简介：复制最近一次受理的配置测试快照。
 * 输入：out 为调用者提供的非空输出缓冲。
 * 返回值：复制成功返回 RT_EOK；参数错误返回 -RT_EINVAL；
 *         服务 IPC 未就绪返回 -RT_EBUSY；加锁失败返回原错误。
 * 说明：仅线程上下文调用。锁内只复制，Shell 在锁外打印。
 */
rt_err_t config_service_get_test_status(config_test_status_t *out)
{
    bool ipc_ready;
    rt_err_t rc;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 使用与常规状态查询相同的 IPC 就绪检查。
    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 整体复制，保证 id、done 和测试结果来自同一份快照。
    *out = g_cfg_ctx.test_status;
    return rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：根据当前目标和活动副本填写一次提交作业。
 * 输入：job 为调用者提供的可写作业。
 * 返回值：无。
 * 说明：调用者已持有 g_cfg_lock。这里只复制作业字段。
 */
static void config_worker_fill_job_locked(config_job_t *job)
{
    const config_service_status_t *status = &g_cfg_ctx.status;

    job->values = status->desired;
    job->generation = status->desired_generation;
    job->is_migration = status->migration_pending;
    // 直接构造的旧诊断作业未经过取件，不得结算普通保存的健康 ID。
    job->health_tracked = false;
#if WATCH_CONFIG_HEALTH_TEST_ENABLE
    job->omit_health_terminal = false;
#endif
    job->test_case = CONFIG_TEST_NONE;
    job->test_id = 0u;
    job->expected_generation = 0u;

    if (status->active_slot == CONFIG_SLOT_ID_NONE)
    {
        job->target = CONFIG_SLOT_ID_A;
        job->sequence = UINT32_C(1);
    }
    else
    {
        job->target = (status->active_slot == CONFIG_SLOT_ID_A)
                    ? CONFIG_SLOT_ID_B
                    : CONFIG_SLOT_ID_A;
        job->sequence = status->active_sequence + UINT32_C(1);
    }
}
/*
 * 简介：构造坏 B，重挂载 RAM 卷并验证回退到 A。
 * 输入：test 为 CONFIG_TEST_RAM_CRC 或 CONFIG_TEST_RAM_TRUNC。
 * 返回值：回退验收通过返回 0；制作或加载失败保留原错误；
 *         实际回退结果与预期不符时返回 LFS_ERR_IO。
 * 说明：只由已领取测试的 cfgwork 调用。文件操作在共享锁外执行。
 */
static int config_worker_test_ram_fallback(config_test_case_t test)
{
    config_service_status_t loaded;
    int rc;

    // 文件层先核对合法 A/B，再改写 RAM 卷中的 /cfg.b。
    rc = config_store_test_damage_ram_b(test);
    if (rc != 0)
    {
        return rc;
    }

    // 复用正常加载路径，实际执行卸载、挂载、读两槽和选择。
    config_worker_load(CONFIG_BACKEND_RAM, true, false, CONFIG_TEST_NONE);

    rc = config_service_get_status(&loaded);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 优先保留真实挂载或读取错误。
    if (loaded.load_error != 0)
    {
        return loaded.load_error;
    }

    // 两种坏文件都应被分类为 CORRUPT，服务应选回合法的 A/1/50%。
    if (loaded.backend != CONFIG_BACKEND_RAM ||
        loaded.phase != CONFIG_SERVICE_READY ||
        loaded.slot_a_state != CONFIG_SLOT_VALID ||
        loaded.slot_b_state != CONFIG_SLOT_CORRUPT ||
        !loaded.saved_valid ||
        loaded.active_slot != CONFIG_SLOT_ID_A ||
        loaded.active_sequence != UINT32_C(1) ||
        loaded.saved.brightness_pct != UINT8_C(50) ||
        !config_values_equal(&loaded.desired, &loaded.saved) ||
        loaded.dirty || loaded.committing)
    {
        return LFS_ERR_IO;
    }

    return 0;
}

/*
 * 简介：安装并验证 RAM 试件，必要时绑定一笔后续提交。
 * 说明：由 cfgwork 独占执行。等待提交期间继续占用测试单槽。
 */
static int config_worker_test_compat(config_test_status_t *test)
{
    config_service_status_t cfg;
    config_values_t expected = config_values_defaults();
    bool selected_a;
    int rc;

    rc = config_store_test_install_ram_fixture(test->test);
    if (rc != 0)
    {
        return rc;
    }

    if (test->test != CONFIG_TEST_RAM_NOSPC)
    {
        // 正常加载负责选槽；选中 V0 时也由它登记迁移。
        config_worker_load(CONFIG_BACKEND_RAM, true, false, CONFIG_TEST_NONE);
    }

    rc = config_service_get_status(&cfg);
    if (rc != RT_EOK)
    {
        return rc;
    }

    test->loaded_valid = true;
    test->loaded_phase = cfg.phase;
    test->loaded_reason = cfg.load_reason;
    test->loaded_slot = cfg.active_slot;
    test->loaded_a_state = cfg.slot_a_state;
    test->loaded_b_state = cfg.slot_b_state;
    test->loaded_saved_valid = cfg.saved_valid;
    test->loaded_schema = cfg.active_schema;
    test->loaded_sequence = cfg.active_sequence;

    selected_a = cfg.saved_valid &&
                 cfg.active_slot == CONFIG_SLOT_ID_A &&
                 cfg.slot_a_state == CONFIG_SLOT_VALID &&
                 cfg.active_schema == CONFIG_SCHEMA_V1 &&
                 cfg.active_sequence == UINT32_C(1) &&
                 cfg.saved.brightness_pct == UINT8_C(50) &&
                 config_values_equal(&cfg.desired, &cfg.saved);

    switch (test->test)
    {
    case CONFIG_TEST_RAM_RANGE:
        if (!selected_a || cfg.phase != CONFIG_SERVICE_READY ||
            cfg.slot_b_state != CONFIG_SLOT_CORRUPT || cfg.save_pending)
        {
            return LFS_ERR_CORRUPT;
        }
        break;

    case CONFIG_TEST_RAM_FUTURE_PAIR:
        if (!selected_a || cfg.phase != CONFIG_SERVICE_READ_ONLY ||
            cfg.load_reason != CONFIG_CHOICE_READ_ONLY ||
            cfg.slot_b_state != CONFIG_SLOT_UNSUPPORTED_SCHEMA ||
            cfg.save_pending)
        {
            return LFS_ERR_CORRUPT;
        }
        break;

    case CONFIG_TEST_RAM_FUTURE_ONLY:
        if (cfg.phase != CONFIG_SERVICE_READ_ONLY ||
            cfg.load_reason != CONFIG_CHOICE_READ_ONLY ||
            cfg.active_slot != CONFIG_SLOT_ID_NONE || cfg.saved_valid ||
            cfg.slot_a_state != CONFIG_SLOT_EMPTY ||
            cfg.slot_b_state != CONFIG_SLOT_UNSUPPORTED_SCHEMA ||
            cfg.save_pending || !config_values_equal(&cfg.desired, &expected))
        {
            return LFS_ERR_CORRUPT;
        }
        break;

    case CONFIG_TEST_RAM_LEGACY:
    case CONFIG_TEST_RAM_LEGACY_NOSPC:
        expected.brightness_pct = UINT8_C(60);
        expected.motion_enabled = 0u;

        if (cfg.phase != CONFIG_SERVICE_READY || !cfg.saved_valid ||
            cfg.active_slot != CONFIG_SLOT_ID_B ||
            cfg.slot_b_state != CONFIG_SLOT_VALID ||
            cfg.active_schema != CONFIG_SCHEMA_V0 ||
            cfg.active_sequence != UINT32_C(2) ||
            !cfg.migration_pending || !cfg.save_pending ||
            !config_values_equal(&cfg.saved, &expected) ||
            !config_values_equal(&cfg.desired, &expected))
        {
            return LFS_ERR_CORRUPT;
        }

        // 单个 cfgwork 会先发布此绑定，再进入下一轮取件。
        test->generation = cfg.desired_generation;
        test->awaiting_commit = true;
        return 0;

    case CONFIG_TEST_RAM_NOSPC:
    {
        rt_tick_t now;
        config_service_status_t *status = &g_cfg_ctx.status;

        rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
        if (rc != RT_EOK)
        {
            return rc;
        }

        // 基线已由文件层核对。排一笔普通 A/3 提交以测试 open 前失败。
        now = rt_tick_get();
        status->desired = status->saved;
        status->desired.brightness_pct = UINT8_C(50);
        ++status->desired_generation;
        status->dirty = true;
        cfg_health_queue_locked(status->desired_generation, now);
        g_cfg_ctx.last_change = now;

        test->generation = status->desired_generation;
        test->awaiting_commit = true;
        (void)rt_mutex_release(&g_cfg_lock);
        return 0;
    }

    default:
        return LFS_ERR_INVAL;
    }

    rc = config_store_test_verify_ram_fixture(test->test);
    test->fixture_b_verified = (rc == 0);
    return rc;
}
/*
 * 确认读出的活动记录仍是受理测试时的 V1 记录。
 */
static bool config_test_active_matches(const config_test_status_t *test,
                                       const config_record_t *record)
{
    return record->state == CONFIG_SLOT_VALID &&
           record->schema == CONFIG_SCHEMA_V1 &&
           record->sequence == test->before_sequence &&
           config_values_equal(&record->values, &test->before_values);
}

/*
 * 准备一笔由测试 ID 持有的提交。复用正常取件和目标槽选择。
 * 所有可能失败的读盘检查都在登记待办前完成。
 */
static int config_worker_prepare_cut(config_test_status_t *test)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    config_record_t before;
    rt_tick_t now;
    int rc;

    rc = config_store_test_check_nor(test->confirmed_start);
    if (rc != 0)
    {
        return rc;
    }

    before = config_store_read_slot(test->before_slot, &rc);
    if (rc != 0)
    {
        return rc;
    }
    if (!config_test_active_matches(test, &before))
    {
        return LFS_ERR_CORRUPT;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    if (!g_cfg_ctx.test_running || g_cfg_ctx.test_status.id != test->id ||
        g_cfg_ctx.test_status.test != test->test ||
        status->backend != CONFIG_BACKEND_NOR ||
        status->phase != CONFIG_SERVICE_READY ||
        status->dirty || status->committing || g_cfg_ctx.pending ||
        !status->saved_valid || status->active_schema != CONFIG_SCHEMA_V1 ||
        status->active_slot != test->before_slot ||
        status->active_sequence != test->before_sequence ||
        !config_values_equal(&status->saved, &before.values))
    {
        (void)rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    // 制作一个可辨认的新目标。旧槽和已保存快照继续保留。
    status->desired = before.values;
    if (status->desired.brightness_pct == CONFIG_BRIGHTNESS_MAX_PCT)
    {
        --status->desired.brightness_pct;
    }
    else
    {
        ++status->desired.brightness_pct;
    }

    ++status->desired_generation;
    status->dirty = true;
    now = rt_tick_get();
    cfg_health_queue_locked(status->desired_generation, now);
    g_cfg_ctx.last_change = now;
    test->generation = status->desired_generation;
    test->awaiting_commit = true;

    (void)rt_mutex_release(&g_cfg_lock);
    return 0;
}

/*
 * 通过固定文件制造真实 ENOSPC，再确认 A/B 没有变化。
 * 仅接受可完整校验的 V1/V0 记录或已明确不存在的槽作为基线。
 */
static int config_worker_test_space(config_test_status_t *test)
{
    const config_slot_id_t slots[] = {CONFIG_SLOT_ID_A, CONFIG_SLOT_ID_B};
    config_record_t before[2];
    config_record_t after;
    size_t active_index = (test->before_slot == CONFIG_SLOT_ID_A) ? 0u : 1u;
    int rc;
    int read_rc;

    for (size_t i = 0u; i < 2u; ++i)
    {
        before[i] = config_store_read_slot(slots[i], &read_rc);
        if (read_rc != 0)
        {
            return read_rc;
        }
        if (before[i].state != CONFIG_SLOT_VALID &&
            before[i].state != CONFIG_SLOT_EMPTY)
        {
            return LFS_ERR_CORRUPT;
        }
    }

    if (!config_test_active_matches(test, &before[active_index]))
    {
        return LFS_ERR_CORRUPT;
    }

#if WATCH_CONFIG_TEST_NOR_SPACE
    if (test->test == CONFIG_TEST_NOR_SPACE)
    {
        rc = config_store_test_nor_space(test->confirmed_start, &test->space);
    }
    else
#endif
    {
        rc = config_store_test_ram_space(&test->space);
    }

    // 填充返回错误时仍复查两个槽，保留真实的清理与读回结果。
    test->space_ab_checked = true;
    test->space_ab_ok = true;
    for (size_t i = 0u; i < 2u; ++i)
    {
        after = config_store_read_slot(slots[i], &read_rc);
        if (read_rc != 0 || after.state != before[i].state ||
            (after.state == CONFIG_SLOT_VALID &&
             (after.schema != before[i].schema ||
              after.sequence != before[i].sequence ||
              !config_values_equal(&after.values, &before[i].values))))
        {
            test->space_ab_ok = false;
            if (rc == 0)
            {
                rc = (read_rc != 0) ? read_rc : LFS_ERR_CORRUPT;
            }
        }
    }

    return rc;
}
/*
 * 简介：领取并执行一笔待办测试，再发布测试终态。
 * 输入：无。
 * 返回值：本轮领取了测试返回 true，无待测工作返回 false。
 * 说明：领取和发布使用 g_cfg_lock，实际提交和读回均在锁外。
 */
static bool config_worker_process_test(void)
{
    config_test_status_t test_status;

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return false;
    }

    if (g_cfg_ctx.test_pending == CONFIG_TEST_NONE)
    {
        rt_mutex_release(&g_cfg_lock);
        return false;
    }

    // 同一次加锁内，把占用状态从“等待”转为“执行中”。
    test_status = g_cfg_ctx.test_status;
    g_cfg_ctx.test_pending = CONFIG_TEST_NONE;
    g_cfg_ctx.test_running = true;
    rt_mutex_release(&g_cfg_lock);

    switch (test_status.test)
    {
        case CONFIG_TEST_RAM_CRC:
        case CONFIG_TEST_RAM_TRUNC:
            test_status.rc = config_worker_test_ram_fallback(test_status.test);
            break;

        case CONFIG_TEST_RAM_WRITE_FAIL:
            test_status.rc = config_worker_test_ram_write_fail(&test_status);
            break;
        case CONFIG_TEST_RAM_RANGE:
        case CONFIG_TEST_RAM_LEGACY:
        case CONFIG_TEST_RAM_FUTURE_PAIR:
        case CONFIG_TEST_RAM_FUTURE_ONLY:
        case CONFIG_TEST_RAM_NOSPC:
        case CONFIG_TEST_RAM_LEGACY_NOSPC:
            test_status.rc = config_worker_test_compat(&test_status);
            break;
        case CONFIG_TEST_NOR_CUT_BEFORE_OPEN:
            test_status.rc = config_worker_prepare_cut(&test_status);
            break;

        case CONFIG_TEST_RAM_SPACE:
        #if WATCH_CONFIG_TEST_NOR_SPACE
        case CONFIG_TEST_NOR_SPACE:
        #endif
            test_status.rc = config_worker_test_space(&test_status);
            break;

        default:
            test_status.rc = -RT_EINVAL;
            break;
    }

    test_status.done = true;

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) == RT_EOK)
    {
        if (test_status.rc != 0)
        {
            test_status.awaiting_commit = false;

            if (config_test_is_compat_case(test_status.test) ||
                test_status.test == CONFIG_TEST_RAM_CRC ||
                test_status.test == CONFIG_TEST_RAM_TRUNC)
            {
                // 试件可能已改写，或加载已经登记迁移。冻结剩余自动保存。
                g_cfg_ctx.status.phase = CONFIG_SERVICE_FAULT;
                cfg_health_clear_pending_locked(HEALTH_TERMINAL_FAILED, CONFIG_HEALTH_END_SERVICE_FAULT);
            }
        }

        /* 放在发布 test_status.done 之前，此时已持有 g_cfg_lock。 */
        if ((test_status.test == CONFIG_TEST_RAM_SPACE ||
            test_status.test == CONFIG_TEST_NOR_SPACE) &&
            ((test_status.space.cleanup_required &&
            !test_status.space.cleanup_verified) ||
            (test_status.space_ab_checked && !test_status.space_ab_ok) ||
            test_status.space.blocks_before < 0 ||
            test_status.space.blocks_after < 0))
        {
            // 保留已保存值和错误报告，冻结后续普通保存。
            g_cfg_ctx.status.phase = CONFIG_SERVICE_FAULT;
            cfg_health_clear_pending_locked(HEALTH_TERMINAL_FAILED, CONFIG_HEALTH_END_SERVICE_FAULT);
        }

        test_status.done = !test_status.awaiting_commit;
        g_cfg_ctx.test_status = test_status;
        g_cfg_ctx.test_running = !test_status.done;

        (void)rt_mutex_release(&g_cfg_lock);
    }

    return true;
}

/*
 * 简介：从 B/2/60% 发起一次写 A/3/50% 的故障提交，并重挂载验证旧 B。
 * 输入：test_status 为当前 worker 持有的测试结果副本。
 * 返回值：所有断言通过返回 0；试件、注入或读回失败返回负错误。
 * 说明：真实提交返回后立即关闭故障窗口，再走正常的提交结果发布。
 *       重挂载结果单独记入测试快照，保留服务中的 FAULT 和原提交错误。
 */
static int config_worker_test_ram_write_fail(config_test_status_t *test_status)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    config_service_status_t failed;
    config_record_t before;
    config_job_t job;
    int rc;

    // 准入已经核对服务快照，这里从实际文件确认旧 B 可用。
    before = config_store_read_slot(CONFIG_SLOT_ID_B, &rc);
    if (rc != 0)
    {
        return rc;
    }

    if (before.state != CONFIG_SLOT_VALID ||
        before.sequence != UINT32_C(2) ||
        before.values.brightness_pct != UINT8_C(60))
    {
        return LFS_ERR_INVAL;
    }

    rc = config_ram_bd_test_begin_write_fail();
    if (rc != 0)
    {
        return rc;
    }

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        // 窗口已开启。即使后续准备失败，也要关闭并取回计数。
        config_ram_bd_test_end_write_fail(&test_status->blocked_prog,
                                          &test_status->blocked_erase);
        return rc;
    }

    // 保留 B 的其他配置字段，生成一个亮度为 50% 的真实提交作业。
    status->desired = before.values;
    status->desired.brightness_pct = UINT8_C(50);
    ++status->desired_generation;
    status->dirty = true;
    status->committing = true;
    config_worker_fill_job_locked(&job);

    rt_mutex_release(&g_cfg_lock);

    // 在锁外走正常提交路径。故障窗口覆盖写入、同步和文件关闭。
    test_status->generation = job.generation;
    test_status->commit =
        config_store_commit(job.target, &job.values, job.sequence);

    config_ram_bd_test_end_write_fail(&test_status->blocked_prog,
                                      &test_status->blocked_erase);

    // 用真实错误发布提交终态。服务应冻结并保留先前确认的 B。
    config_worker_finish(&job, test_status->commit);

    rc = config_service_get_status(&failed);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 直接做文件层重挂载和只读查询。证据只写进 test_status。
    test_status->readback_attempted = true;
    test_status->readback_rc = config_store_remount_ram();
    if (test_status->readback_rc == 0)
    {
        test_status->readback_b =
            config_store_read_slot(CONFIG_SLOT_ID_B, &test_status->readback_rc);
    }

    if (test_status->readback_rc != 0)
    {
        return test_status->readback_rc;
    }

    // 同时验证故障实际命中、服务终态正确，以及旧 B 的全部字段仍可读。
    if (job.target != CONFIG_SLOT_ID_A ||
        job.sequence != UINT32_C(3) ||
        (test_status->blocked_prog == 0u && test_status->blocked_erase == 0u) ||
        test_status->commit.error >= 0 ||
        failed.result_generation != job.generation ||
        failed.phase != CONFIG_SERVICE_FAULT ||
        failed.committing || !failed.dirty || !failed.saved_valid ||
        failed.active_slot != CONFIG_SLOT_ID_B ||
        failed.active_sequence != before.sequence ||
        !config_values_equal(&failed.saved, &before.values) ||
        !config_values_equal(&failed.desired, &job.values) ||
        test_status->readback_b.state != CONFIG_SLOT_VALID ||
        test_status->readback_b.sequence != before.sequence ||
        !config_values_equal(&test_status->readback_b.values, &before.values))
    {
        return LFS_ERR_IO;
    }

    return 0;
}
// 第四批 B 的六个编号连续追加。任务 08 编号沿用原值。
static bool config_test_is_compat_case(config_test_case_t test)
{
    return test >= CONFIG_TEST_RAM_RANGE &&
           test <= CONFIG_TEST_RAM_LEGACY_NOSPC;
}

/*
 * 简介：复核测试提交后的服务状态和原 B 文件。
 * 说明：在文件层重挂载，服务快照保留已发布的提交终态。
 */
static int config_worker_verify_compat_commit(config_test_status_t *test)
{
    config_service_status_t cfg;
    config_values_t expected = config_values_defaults();
    const bool legacy = test->test != CONFIG_TEST_RAM_NOSPC;
    int rc;

    test->readback_attempted = true;
    test->readback_rc = config_store_remount_ram();

    if (test->readback_rc == 0)
    {
        test->readback_b =
            config_store_read_slot(CONFIG_SLOT_ID_B, &test->readback_rc);
    }
    if (test->readback_rc == 0)
    {
        test->readback_rc = config_store_test_verify_ram_fixture(test->test);
    }

    test->fixture_b_verified = (test->readback_rc == 0);
    if (test->readback_rc != 0)
    {
        return test->readback_rc;
    }

    expected.brightness_pct = UINT8_C(60);
    if (legacy)
    {
        expected.motion_enabled = 0u;
    }

    if (test->readback_b.state != CONFIG_SLOT_VALID ||
        test->readback_b.schema != (legacy ? CONFIG_SCHEMA_V0 : CONFIG_SCHEMA_V1) ||
        test->readback_b.sequence != UINT32_C(2) ||
        !config_values_equal(&test->readback_b.values, &expected))
    {
        return LFS_ERR_CORRUPT;
    }

    rc = config_service_get_status(&cfg);
    if (rc != RT_EOK)
    {
        return rc;
    }
    if (cfg.result_generation != test->generation || !cfg.saved_valid ||
        cfg.committing || cfg.save_pending ||
        !config_values_equal(&cfg.saved, &expected))
    {
        return LFS_ERR_CORRUPT;
    }

    if (test->test == CONFIG_TEST_RAM_LEGACY)
    {
        if (test->commit.error != 0)
        {
            return test->commit.error;
        }

        return (test->commit.stage == CONFIG_COMMIT_DONE &&
                cfg.phase == CONFIG_SERVICE_READY && !cfg.dirty &&
                !cfg.migration_pending && cfg.active_slot == CONFIG_SLOT_ID_A &&
                cfg.active_schema == CONFIG_SCHEMA_V1 &&
                cfg.active_sequence == UINT32_C(3) &&
                cfg.saved_generation == test->generation)
             ? 0 : LFS_ERR_CORRUPT;
    }

    return (test->nospc_injected &&
            test->commit.stage == CONFIG_COMMIT_OPEN &&
            test->commit.error == LFS_ERR_NOSPC &&
            !test->commit.storage_touched &&
            cfg.phase == CONFIG_SERVICE_FAULT && cfg.dirty &&
            cfg.active_slot == CONFIG_SLOT_ID_B &&
            cfg.active_sequence == UINT32_C(2) &&
            cfg.active_schema == (legacy ? CONFIG_SCHEMA_V0 : CONFIG_SCHEMA_V1) &&
            cfg.migration_pending == legacy)
         ? 0 : LFS_ERR_CORRUPT;
}

/*
 * 简介：执行已取件的测试提交，并在盘面复核后释放单槽。
 * 说明：ENOSPC 在打开目标文件之前合成，仍调用正常的提交终态处理。
 */
static void config_worker_run_compat_commit(config_backend_t backend,
                                            const config_job_t *job)
{
    config_test_status_t test;
    config_commit_result_t result =
    {
        .stage = CONFIG_COMMIT_OPEN,
        .error = LFS_ERR_INVAL
    };
    const bool inject = job->test_case == CONFIG_TEST_RAM_NOSPC ||
                        job->test_case == CONFIG_TEST_RAM_LEGACY_NOSPC;
    const bool migration = job->test_case == CONFIG_TEST_RAM_LEGACY ||
                           job->test_case == CONFIG_TEST_RAM_LEGACY_NOSPC;
    bool same_test;
    bool valid_job;
    int rc;

    rc = config_service_get_test_status(&test);
    same_test = rc == RT_EOK && !test.done &&
                test.id == job->test_id && test.test == job->test_case;

    valid_job = same_test && !test.awaiting_commit &&
                backend == CONFIG_BACKEND_RAM && (inject || migration) &&
                test.generation == job->expected_generation &&
                job->generation == job->expected_generation &&
                job->target == CONFIG_SLOT_ID_A &&
                job->sequence == UINT32_C(3) &&
                job->is_migration == migration;

    if (valid_job && inject)
    {
        test.nospc_injected = true;
        result.error = LFS_ERR_NOSPC;
        // storage_touched 保持 false，本作业没有打开 A。
    }
    else if (valid_job)
    {
        result = config_store_commit(job->target, &job->values, job->sequence);
    }

    config_worker_finish(job, result);

    if (same_test)
    {
        test.commit = result;
        test.rc = valid_job ? config_worker_verify_compat_commit(&test)
                            : LFS_ERR_INVAL;
        test.done = true;
    }

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return;
    }

    if (g_cfg_ctx.test_running &&
        g_cfg_ctx.test_status.id == job->test_id &&
        g_cfg_ctx.test_status.test == job->test_case)
    {
        if (same_test)
        {
            g_cfg_ctx.test_status = test;
        }
        else
        {
            // 取得测试证据失败时结案为失败，归属仍是原测试 ID。
            g_cfg_ctx.test_status.commit = result;
            g_cfg_ctx.test_status.rc = LFS_ERR_INVAL;
            g_cfg_ctx.test_status.awaiting_commit = false;
            g_cfg_ctx.test_status.done = true;
        }
        g_cfg_ctx.test_running = false;
    }

    if (!same_test || test.rc != 0)
    {
        g_cfg_ctx.status.phase = CONFIG_SERVICE_FAULT;
        cfg_health_clear_pending_locked(HEALTH_TERMINAL_FAILED, CONFIG_HEALTH_END_SERVICE_FAULT);
    }

    (void)rt_mutex_release(&g_cfg_lock);
}

#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：在专属诊断作业打开目标文件前请求一次软件复位。
 * 输入：job 为 cfgwork 已取出的不可变作业。
 * 返回值：身份核对失败或复位请求返回后仍能执行时，返回负错误。
 * 说明：仅由复位用例分支调用。先校验身份，解锁后打印和复位。
 */
static rt_err_t config_worker_test_cut_before_open(const config_job_t *job)
{
    const config_test_status_t *test = &g_cfg_ctx.test_status;
    const config_service_status_t *status = &g_cfg_ctx.status;
    config_slot_id_t expected_target;
    bool matched;
    rt_err_t rc;

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    expected_target = (test->before_slot == CONFIG_SLOT_ID_A)
                    ? CONFIG_SLOT_ID_B : CONFIG_SLOT_ID_A;

    // take_job() 已消费 awaiting_commit，单槽仍归本次测试持有。
    matched = g_cfg_ctx.test_running &&
              !test->awaiting_commit &&
              test->test == CONFIG_TEST_NOR_CUT_BEFORE_OPEN &&
              job->test_case == test->test &&
              job->test_id == test->id &&
              job->generation == test->generation &&
              job->expected_generation == test->generation &&
              status->backend == CONFIG_BACKEND_NOR &&
              status->phase == CONFIG_SERVICE_READY &&
              status->committing && status->saved_valid &&
              status->active_slot == test->before_slot &&
              status->active_sequence == test->before_sequence &&
              job->target == expected_target &&
              job->sequence == test->before_sequence + UINT32_C(1);

    (void)rt_mutex_release(&g_cfg_lock);
    if (!matched)
    {
        return -RT_EINVAL;
    }

    rt_kprintf("[CFG][TEST] BEFORE_OPEN id=%u gen=%u target=%u seq=%u\n",
               (unsigned int)job->test_id,
               (unsigned int)job->generation,
               (unsigned int)job->target,
               (unsigned int)job->sequence);
    rt_hw_cpu_reset();
    return -RT_EIO;
}
#endif
#endif

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：启动指定后端的唯一配置 worker。
 * 输入：backend 取 RAM 或 NOR。当前由同一个 Shell 串行调用。
 * 返回值：线程已启动或复用同后端线程时返回 RT_EOK；
 *         参数无效、试图切换后端或资源创建失败时返回对应错误。
 * 说明：worker 异步发布挂载结果；启动前填好后端和初始快照。
 */
static rt_err_t config_service_start(config_backend_t backend,config_test_case_t startup_test)
{
    bool ipc_ready;
    rt_err_t rc;

    // 本批由 Shell 串行调用。启动成功后再次调用，复用已有 worker。
    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    // 放在现有 IPC 就绪标志检查之前。
    if (backend != CONFIG_BACKEND_RAM && backend != CONFIG_BACKEND_NOR)
    {
        return -RT_EINVAL;
    }
    // 诊断启动要求一次新鲜的 NOR 首次注册和挂载流程。
    if (startup_test != CONFIG_TEST_NONE)
    {
        if (backend != CONFIG_BACKEND_NOR ||
            (startup_test != CONFIG_TEST_NOR_REGISTER_FAIL &&
             startup_test != CONFIG_TEST_NOR_MOUNT_FAIL))
        {
            return -RT_EINVAL;
        }

        if (ipc_ready || rt_device_find(CONFIG_NOR_DEVICE_NAME) != RT_NULL)
        {
            return -RT_EBUSY;
        }
    }

    // 诊断启动后的这次上电始终保留诊断身份。
    if (ipc_ready && g_cfg_ctx.startup_test != CONFIG_TEST_NONE)
    {
        return -RT_EBUSY;
    }

    // 替换原来的 if (ipc_ready) 分支。
    if (ipc_ready)
    {
        config_service_status_t status;

        rc = config_service_get_status(&status);
        if (rc != RT_EOK)
        {
            return rc;
        }

        return (status.backend == backend) ? RT_EOK : -RT_EBUSY;
    }

    // 先填好 worker 启动时要读取的状态。其余字段清零，
    // 表示还没有已确认的保存记录、提交结果或待处理请求。
    memset(&g_cfg_health, 0, sizeof(g_cfg_health));
    g_cfg_ctx = (config_service_context_t)
    {
        .startup_test = startup_test,
        .status =
        {
            .backend = backend,  // 在线程启动前记录本次上电选择的存储后端
            .phase = CONFIG_SERVICE_STARTING,
            .active_slot = CONFIG_SLOT_ID_NONE,
            .desired = config_values_defaults()
        }
    };

    // 初始化静态互斥锁，供 worker 和请求方访问共享上下文。
    rc = rt_mutex_init(&g_cfg_lock, "cfglock", RT_IPC_FLAG_PRIO);
    if (rc != RT_EOK)
    {
        goto fail_state;
    }

    // 初始化静态事件对象，供请求方唤醒 worker。
    rc = rt_event_init(&g_cfg_event, "cfgevt", RT_IPC_FLAG_PRIO);
    if (rc != RT_EOK)
    {
        goto fail_mutex;
    }

    // 创建动态线程及其栈。创建成功后，要调用 startup 才可被调度。
    g_cfg_thread = rt_thread_create("cfgwork",
                                   config_worker_entry,
                                   RT_NULL,
                                   CFG_WORK_STACK_SIZE,
                                   CFG_WORK_PRIORITY,
                                   CFG_WORK_SLICE_TICKS);
    if (g_cfg_thread == RT_NULL)
    {
        rc = -RT_ENOMEM;
        goto fail_event;
    }

    // startup() 期间 worker 就可能开始执行，因此 IPC 和初始快照必须已就绪。
    rc = rt_thread_startup(g_cfg_thread);
    if (rc != RT_EOK)
    {
        goto fail_thread;
    }

    // 启动成功后，允许公开接口使用 IPC。当前 phase 由 worker 管理。
    rt_enter_critical();
    g_cfg_ipc_ready = true;
    rt_exit_critical();

    return RT_EOK;

fail_thread:
    // 线程由 create() 动态创建，回收时使用 delete()。
    (void)rt_thread_delete(g_cfg_thread);
    g_cfg_thread = RT_NULL;

fail_event:
    // 事件和互斥锁是静态对象，使用 detach() 解除内核注册。
    (void)rt_event_detach(&g_cfg_event);

fail_mutex:
    (void)rt_mutex_detach(&g_cfg_lock);

fail_state:
    g_cfg_ctx.status.phase = CONFIG_SERVICE_STOPPED;
    return rc;
}

/*
 * 简介：挂载或重挂载指定后端，读取 A/B 并发布选择结果。
 * 输入：backend 为本次上电选择的后端；
 *       reload 表示 RAM 重挂载；after_init 表示 NOR 显式格式化后的加载。
 * 返回值：无。结果一次性发布至服务快照。
 * 说明：文件操作在锁外。只有普通 NOR 挂载的空白候选可以进入 NEEDS_INIT。
 */
static void config_worker_load(config_backend_t backend, bool reload, bool after_init,config_test_case_t startup_test)
{
    config_service_status_t loaded =
    {
        .backend = backend,
        .phase = CONFIG_SERVICE_FAULT,
        .active_slot = CONFIG_SLOT_ID_NONE,
        .load_reason = CONFIG_CHOICE_INVALID_INPUT,
        .slot_a_state = CONFIG_SLOT_IO_ERROR,
        .slot_b_state = CONFIG_SLOT_IO_ERROR,
        .desired = config_values_defaults()
    };
    config_record_t slot_a;
    config_record_t slot_b;
    config_selection_t choice;
    int io_a = 0;
    int io_b = 0;
    int rc;

    if (backend == CONFIG_BACKEND_NOR)
    {
#if WATCH_CONFIG_TEST_ENABLE
        if (startup_test != CONFIG_TEST_NONE)
        {
            rc = config_store_mount_nor_test(startup_test);

            // 诊断启动预期在指定位置失败。意外得到成功时保留故障态。
            if (rc == 0)
            {
                rc = LFS_ERR_IO;
            }
        }
        else
#endif
        {
            rc = config_store_mount_nor();
        }
        loaded.load_error = rc;
        loaded.nor_diag = config_store_get_nor_diag();

        if (!after_init &&
            loaded.nor_diag.step == CONFIG_STORE_NOR_MOUNT &&
            rc == LFS_ERR_CORRUPT)
        {
            bool blank;
            const int scan_rc = config_store_scan_blank_nor(&blank);

            // 同时保留挂载错误、扫描结果和实际扫描长度。
            loaded.nor_diag = config_store_get_nor_diag();
            if (scan_rc != 0)
            {
                // 扫描错误是本轮最终未能判空的直接原因。
                loaded.load_error = scan_rc;
            }
            else if (blank && startup_test == CONFIG_TEST_NONE)
            {
                // 普通启动确认全空后，才允许进入显式初始化阶段。
                loaded.phase = CONFIG_SERVICE_NEEDS_INIT;
            }
        }
    }
    else
    {
        rc = reload ? config_store_remount_ram() : config_store_mount_ram();
        loaded.load_error = rc;
    }

    if (rc == 0)
    {
        if (backend == CONFIG_BACKEND_NOR)
        {
            loaded.nor_diag.step = CONFIG_STORE_NOR_SLOTS;
        }

        // 分别读取两个固定路径，允许选择器使用仍可读取的合法副本。
        slot_a = config_store_read_slot(CONFIG_SLOT_ID_A, &io_a);
        slot_b = config_store_read_slot(CONFIG_SLOT_ID_B, &io_b);
        loaded.slot_a_state = slot_a.state;
        loaded.slot_b_state = slot_b.state;
        loaded.load_error = (io_a != 0) ? io_a : io_b;

        if (after_init &&
            (slot_a.state != CONFIG_SLOT_EMPTY ||
             slot_b.state != CONFIG_SLOT_EMPTY))
        {
            // 首次初始化的预期结果是空卷。保留实际槽状态供诊断。
            if (loaded.load_error == 0)
            {
                loaded.load_error = LFS_ERR_CORRUPT;
            }
        }
        else
        {
            choice = config_select(&slot_a, &slot_b);
            loaded.load_reason = choice.reason;
            loaded.desired = choice.values;
            loaded.phase = choice.allow_save
                         ? CONFIG_SERVICE_READY
                         : CONFIG_SERVICE_READ_ONLY;

            // 只有选中合法副本，才有可报告的已保存值及磁盘序号。
            if (choice.slot == CONFIG_SLOT_ID_A ||
                choice.slot == CONFIG_SLOT_ID_B)
            {
                loaded.active_slot = choice.slot;
                loaded.active_sequence = choice.sequence;
                loaded.active_schema = choice.schema;
                loaded.saved = choice.values;
                loaded.saved_valid = true;
            }
        }
    }

    if (rc == 0 && backend == CONFIG_BACKEND_NOR)
    {
        int clean_rc = config_store_check_space_clean();

        if (clean_rc != 0)
        {
            // 保留已选中配置。卷存在残留或查询失败时禁止保存和迁移。
            if (loaded.phase == CONFIG_SERVICE_READY)
            {
                loaded.phase = CONFIG_SERVICE_READ_ONLY;
            }

            if (loaded.load_error == 0)
            {
                loaded.load_error = clean_rc;
            }
        }
    }

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return;
    }

    // 挂载和重载更新当前盘面信息，保留本次上电的提交及初始化历史。
    loaded.desired_generation = g_cfg_ctx.status.desired_generation;
    loaded.saved_generation = g_cfg_ctx.status.saved_generation;
    loaded.result_generation = g_cfg_ctx.status.result_generation;
    loaded.last_commit = g_cfg_ctx.status.last_commit;
    loaded.init_attempted = g_cfg_ctx.status.init_attempted;
    loaded.init_rc = g_cfg_ctx.status.init_rc;

    config_schedule_migration_locked(&loaded, rt_tick_get());
    g_cfg_ctx.status = loaded;
    g_cfg_health.initial_load_done = true;
    rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：期限到达时取出提交快照，否则计算本轮允许等待的 tick 数。
 * 输入：job 为作业输出，wait_ticks 为等待时长输出，两者均非空。
 * 返回值：成功取件返回 true，其余情况返回 false。
 * 说明：配置 worker 调用。待办状态和计时在 g_cfg_lock 内检查。
 */
static bool config_worker_take_job(config_job_t *job, rt_tick_t *wait_ticks)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    const rt_tick_t quiet_ticks = rt_tick_from_millisecond(CFG_QUIET_MS);
    const rt_tick_t max_delay_ticks = rt_tick_from_millisecond(CFG_MAX_DELAY_MS);
    rt_tick_t now;
    rt_tick_t quiet_elapsed;
    rt_tick_t pending_elapsed;

    if (job == RT_NULL || wait_ticks == RT_NULL)
    {
        return false;
    }

    // 没有可取的待办时，沿用原来的兜底等待。
    *wait_ticks = rt_tick_from_millisecond(CFG_WAKE_FALLBACK_MS);

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return false;
    }

    // 只有 READY 状态下尚未取走的保存请求，才能转为提交任务。
    if (status->phase != CONFIG_SERVICE_READY ||
        !g_cfg_ctx.pending || status->committing ||
        g_cfg_ctx.reload_pending)
    {
        rt_mutex_release(&g_cfg_lock);
        return false;
    }

    // 在锁内采样，与登记待办时使用的时间戳保持一致。
    // 使用无符号差计算经过的 tick，覆盖短时计时跨 tick 回绕。
    now = rt_tick_get();
    quiet_elapsed = (rt_tick_t)(now - g_cfg_ctx.last_change);
    pending_elapsed = (rt_tick_t)(now - g_cfg_ctx.pending_since);

    if (quiet_elapsed < quiet_ticks && pending_elapsed < max_delay_ticks)
    {
        // 两项均未到期，此时做减法不会下溢。
        const rt_tick_t quiet_left = quiet_ticks - quiet_elapsed;
        const rt_tick_t max_delay_left = max_delay_ticks - pending_elapsed;

        if (quiet_left < *wait_ticks)
        {
            *wait_ticks = quiet_left;
        }
        if (max_delay_left < *wait_ticks)
        {
            *wait_ticks = max_delay_left;
        }

        rt_mutex_release(&g_cfg_lock);
        return false;
    }

    // 固定本次提交的完整值和请求代际。后续请求可以继续更新 desired。
    job->values = status->desired;
    job->generation = status->desired_generation;
    job->is_migration = status->migration_pending;

    if (status->active_slot == CONFIG_SLOT_ID_NONE)
    {
        // 首次保存使用 A，磁盘序号从 1 开始。
        job->target = CONFIG_SLOT_ID_A;
        job->sequence = UINT32_C(1);
    }
    else
    {
        // 已有活动副本时始终写另一份。磁盘序号允许从 UINT32_MAX 回绕到 0。
        job->target = (status->active_slot == CONFIG_SLOT_ID_A)
                    ? CONFIG_SLOT_ID_B
                    : CONFIG_SLOT_ID_A;
        job->sequence = status->active_sequence + UINT32_C(1);
    }

    // 记录普通保存成功取件，以及本批从首次待办起算的等待时间。
    config_save_count_inc(&g_cfg_ctx.save_stats.commit_taken);

    if (pending_elapsed > g_cfg_ctx.save_stats.max_pending_age_ticks)
    {
        g_cfg_ctx.save_stats.max_pending_age_ticks = pending_elapsed;
    }

    // 本批已被取走，释放待办槽。dirty 留给 finish() 根据提交结果和代际处理。
    g_cfg_ctx.pending = false;
    status->committing = true;

#if WATCH_CONFIG_TEST_ENABLE
    job->test_case = CONFIG_TEST_NONE;
    job->test_id = 0u;
    job->expected_generation = 0u;

    if (g_cfg_ctx.test_running && g_cfg_ctx.test_status.awaiting_commit)
    {
        job->test_case = g_cfg_ctx.test_status.test;
        job->test_id = g_cfg_ctx.test_status.id;
        job->expected_generation = g_cfg_ctx.test_status.generation;

        // 只有本次领取获得测试身份，测试单槽继续保持占用。
        g_cfg_ctx.test_status.awaiting_commit = false;
    }
#endif

    // 取件成功和提交起点在同一锁内发布，沿用原批次 ID。
    cfg_health_take_locked(job, now);
    rt_mutex_release(&g_cfg_lock);
    return true;
}

/*
 * 简介：发布一次提交的终态。
 * 输入：job 为借用的提交快照；result 为文件层返回的结果。
 * 返回值：无。
 * 说明：短锁内发布。读回通过才更新已保存字段及活动副本。
 */
static void config_worker_finish(const config_job_t *job, config_commit_result_t result)
{
    config_service_status_t *status = &g_cfg_ctx.status;

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return;
    }

    // 发布本次实际提交的终态。保留 store 返回的首错和关闭错误。
    status->result_generation = job->generation;
    status->last_commit = result;
    status->committing = false;

    if (result.stage == CONFIG_COMMIT_DONE && result.error == 0)
    {
        // 目标副本已通过读回核验，可以切换活动副本。
        status->saved = job->values;
        status->saved_valid = true;
        status->saved_generation = job->generation;
        status->active_slot = job->target;
        status->active_sequence = job->sequence;
        status->active_schema = CONFIG_SCHEMA_V1;
        status->migration_pending = false;

        if (job->target == CONFIG_SLOT_ID_A)
        {
            status->slot_a_state = CONFIG_SLOT_VALID;
        }
        else
        {
            status->slot_b_state = CONFIG_SLOT_VALID;
        }

        // 提交期间 desired 可能已经变化。比较当前目标与本次确认的值。
        status->dirty = !config_values_equal(&status->desired, &status->saved);

        if (!status->dirty)
        {
            // 最新目标已由本次提交满足，按下一批的原 ID 记录取消。
            cfg_health_clear_pending_locked(HEALTH_TERMINAL_CANCELLED, CONFIG_HEALTH_END_SAVED_MATCH);
        }
        // 仍有差异时，保留下一批的 pending、pending_since 和 last_change。
    }
    else
    {
        // 提交失败，保留上一份已确认副本和当前 RAM 目标。
        status->dirty = true;

        if (job->is_migration || status->backend == CONFIG_BACKEND_NOR ||
            result.error == LFS_ERR_NOSPC || result.storage_touched)
        {
            // 冻结后续自动保存。首错和关闭错误已记录在 last_commit。
            status->phase = CONFIG_SERVICE_FAULT;
            cfg_health_clear_pending_locked(HEALTH_TERMINAL_FAILED, CONFIG_HEALTH_END_SERVICE_FAULT);
        }
    }

    // 与真实 last_commit、saved_generation 同一次发布。诊断不改变它们。
    cfg_health_finish_locked(job, result, rt_tick_get());
    rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：按指定等待策略复制配置服务的一致快照。
 * 输入：out 为调用者提供的非空输出缓冲；wait_ticks 为互斥锁等待参数。
 * 返回值：成功返回 RT_EOK；参数错误或互斥锁操作失败时返回相应错误。
 * 说明：配置 IPC 就绪前返回 STOPPED 和默认值。就绪后在锁内整体复制。
 */
static rt_err_t config_service_copy_status(config_service_status_t *out, rt_int32_t wait_ticks)
{
    bool ipc_ready;
    rt_err_t rc;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 在单核 HCPU 的线程上下文中，短暂锁住调度读取启动标志。
    // 启动入口也在同样的临界区内发布该标志。
    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        // 默认值可作为运行目标使用。其余字段零初始化，
        // saved_valid 为 false，表示还没有已确认的已保存配置。
        *out = (config_service_status_t)
        {
            .phase = CONFIG_SERVICE_STOPPED,
            .active_slot = CONFIG_SLOT_ID_NONE,
            .desired = config_values_defaults()
        };

        return RT_EOK;
    }

    rc = rt_mutex_take(&g_cfg_lock, wait_ticks);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 整体复制，确保配置值、代际和最近提交结果来自同一次快照。
    *out = g_cfg_ctx.status;
    // 让取件状态与配置值来自同一次加锁读取。
    out->save_pending = g_cfg_ctx.pending;
    out->save_stats = g_cfg_ctx.save_stats;

    return rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：把一条设置动作应用到配置候选副本。
 * 输入：action 为设置动作，candidate 为调用者持有的可写副本。
 * 返回值：成功返回 RT_EOK，动作或指针非法返回 -RT_EINVAL。
 * 说明：只修改动作对应的字段。亮度先用 int 运算，
 *       夹紧到合法范围后再写回 uint8_t 字段。
 */
static rt_err_t config_apply_edit(config_edit_action_t action, config_values_t *candidate)
{
    static const uint32_t screen_off_steps_s[] =
    {
        0U, 15U, 30U, 60U, 120U, 300U
    };
    int brightness;

    if (candidate == RT_NULL)
    {
        return -RT_EINVAL;
    }

    switch (action)
    {
        case CONFIG_EDIT_BRIGHTNESS_DOWN:
        case CONFIG_EDIT_BRIGHTNESS_UP:
            brightness = (int)candidate->brightness_pct;
            brightness += (action == CONFIG_EDIT_BRIGHTNESS_UP)
                        ? CFG_EDIT_BRIGHTNESS_STEP_PCT
                        : -CFG_EDIT_BRIGHTNESS_STEP_PCT;

            if (brightness < (int)CONFIG_BRIGHTNESS_MIN_PCT)
            {
                brightness = (int)CONFIG_BRIGHTNESS_MIN_PCT;
            }
            else if (brightness > (int)CONFIG_BRIGHTNESS_MAX_PCT)
            {
                brightness = (int)CONFIG_BRIGHTNESS_MAX_PCT;
            }

            candidate->brightness_pct = (uint8_t)brightness;
            return RT_EOK;

        case CONFIG_EDIT_TOGGLE_AUTO:
            candidate->auto_brightness ^= UINT8_C(1);
            return RT_EOK;

        case CONFIG_EDIT_TOGGLE_OVERRIDE:
            candidate->manual_override ^= UINT8_C(1);
            return RT_EOK;

        case CONFIG_EDIT_CYCLE_SCREEN_OFF:
            /*
            * 取第一个严格大于当前值的档位。
            * 例如旧配置中保存了 45 秒，下次编辑会选到 60 秒。
            */
            for (size_t i = 0U;
                i < sizeof(screen_off_steps_s) / sizeof(screen_off_steps_s[0]);
                ++i)
            {
                if (screen_off_steps_s[i] > candidate->screen_off_timeout_s)
                {
                    candidate->screen_off_timeout_s = screen_off_steps_s[i];
                    return RT_EOK;
                }
            }

            // 当前值已到末档，回到禁用息屏超时。
            candidate->screen_off_timeout_s = screen_off_steps_s[0];
            return RT_EOK;

        case CONFIG_EDIT_TOGGLE_MOTION:
            candidate->motion_enabled ^= UINT8_C(1);
            return RT_EOK;

        default:
            return -RT_EINVAL;
    }
}


/*
 * 简介：在同一把锁下生成候选配置并登记保存状态。
 * 输入：values 非空时提交整份配置，否则按 action 编辑最新目标。
 *       generation 为可空输出，wait_ticks 为取配置锁的等待策略。
 * 返回值：RAM 受理或去重返回 RT_EOK，其他情况返回相应错误。
 * 说明：锁内只做准入、值计算和待办登记。唤醒 worker 在解锁后执行。
 */
static rt_err_t config_service_submit_impl(const config_values_t *values,
                                           config_edit_action_t action,
                                           uint32_t *generation,
                                           rt_int32_t wait_ticks)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    const bool is_edit = (values == RT_NULL);
    config_values_t candidate;
    bool ipc_ready;
    bool same_target;
    bool matches_saved;
    bool notify_worker = false;
    uint32_t accepted_generation = 0U;
    rt_err_t rc;

    rt_enter_critical();
    ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();

    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    rc = rt_mutex_take(&g_cfg_lock, wait_ticks);
    if (rc != RT_EOK)
    {
        return (wait_ticks == 0 && rc == -RT_ETIMEOUT) ? -RT_EBUSY : rc;
    }

#if WATCH_CONFIG_TEST_ENABLE
    if (g_cfg_ctx.test_pending != CONFIG_TEST_NONE || g_cfg_ctx.test_running)
    {
        rc = -RT_EBUSY;
        goto unlock;
    }
#endif

    // 保留原有准入规则。重载登记后也暂停接收配置变更。
    if (status->phase != CONFIG_SERVICE_READY ||
        g_cfg_ctx.startup_test != CONFIG_TEST_NONE ||
        g_cfg_ctx.reload_pending)
    {
        rc = -RT_EBUSY;
        goto unlock;
    }

    if (is_edit)
    {
        // 在锁内取得最新目标，紧接着在同一把锁下计算编辑结果。
        candidate = status->desired;
        rc = config_apply_edit(action, &candidate);
        if (rc != RT_EOK)
        {
            goto unlock;
        }

        if (!config_values_valid(&candidate))
        {
            rc = -RT_EINVAL;
            goto unlock;
        }
    }
    else
    {
        // 完整配置已经由公开入口校验。
        candidate = *values;
    }

    same_target = config_values_equal(&status->desired, &candidate);
    matches_saved = status->saved_valid &&
                    config_values_equal(&status->saved, &candidate);

    /*
     * 编辑结果没变时沿用原目标代际和期限。
     * 整份提交保留空卷上显式保存默认值的能力。
     */
    if (same_target &&
        (is_edit || g_cfg_ctx.pending || status->committing ||
         (matches_saved && !status->dirty)))
    {
        accepted_generation = status->desired_generation;
        // 复用已有目标代际，原来的静默期和合并期限照常推进。
        config_save_count_inc(&g_cfg_ctx.save_stats.submit_dedup);
        goto unlock;
    }

    status->desired = candidate;
    ++status->desired_generation;
    accepted_generation = status->desired_generation;

    if (is_edit && !status->committing && matches_saved&&
        status->active_schema == CONFIG_SCHEMA_V1)
    {
        /*
         * 编辑回到已确认的保存值，且 worker 还未开始提交。
         * 取消待办，保存代际、提交终态和磁盘序号保留原值。
         */
                // 确实撤掉一批待保存请求时才记一次取消。
        if (g_cfg_ctx.pending)
        {
            config_save_count_inc(&g_cfg_ctx.save_stats.pending_cancelled);
        }

        cfg_health_clear_pending_locked(HEALTH_TERMINAL_CANCELLED, CONFIG_HEALTH_END_SAVED_MATCH);
        status->dirty = false;
    }
    else
    {
        const rt_tick_t now = rt_tick_get();

        /*
         * 提交正在进行时，即使目标回到旧 saved，也要登记下一批。
         * 本次提交结束后，worker 会用新的 saved 再判断是否需要写。
         */
        cfg_health_queue_locked(accepted_generation, now);

        // 真正登记变更才刷新静默期，批次起点继续沿用。
        g_cfg_ctx.last_change = now;
        status->dirty = true;
        notify_worker = true;
    }

unlock:
    (void)rt_mutex_release(&g_cfg_lock);

    if (rc != RT_EOK)
    {
        return rc;
    }

    if (generation != RT_NULL)
    {
        *generation = accepted_generation;
    }

    if (notify_worker)
    {
        // 待办已经登记。即使通知未送达，worker 还有 100 ms 兜底检查。
        (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);
    }

    return RT_EOK;
}

// 调用方已持有 g_cfg_lock。计数达到上限后保持最大值。
static void config_save_count_inc(uint32_t *counter)
{
    if (*counter != UINT32_MAX)
    {
        ++(*counter);
    }
}
/*
 * 简介：独占 LittleFS，串行执行加载、重挂载和提交。
 * 输入：parameter 未使用。
 * 返回值：无。
 * 说明：worker 从不持共享锁执行 LittleFS 操作。
 */
static void config_worker_entry(void *parameter)
{
    rt_tick_t wait_ticks;
    config_job_t job;
    rt_uint32_t received;

    (void)parameter;

    const config_backend_t backend = g_cfg_ctx.status.backend;

    /* 保留原有 wait_ticks、job、received 的声明和 parameter 处理。 */

    // 第一次加载由 worker 完成，NOR 默认尝试只读挂载。
    config_worker_load(backend, false, false, g_cfg_ctx.startup_test);

    for (;;)
    {
        bool init = false;
        bool reload = false;

#if WATCH_CONFIG_TEST_ENABLE
        if (config_worker_process_test())
        {
            continue;
        }
#endif

        if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) == RT_EOK)
        {
            if (g_cfg_ctx.status.init_pending)
            {
                // 领取初始化请求，同时关闭普通保存和再次初始化的受理窗口。
                g_cfg_ctx.status.init_pending = false;
                g_cfg_ctx.status.init_attempted = true;
                g_cfg_ctx.status.phase = CONFIG_SERVICE_STARTING;
                init = true;
            }
            else if (g_cfg_ctx.reload_pending)
            {
                // 同一次加锁内领取 RAM 重载并切换阶段。
                g_cfg_ctx.reload_pending = false;
                g_cfg_ctx.status.phase = CONFIG_SERVICE_STARTING;
                reload = true;
            }

            rt_mutex_release(&g_cfg_lock);
        }

        if (init)
        {
            // 全区复扫和格式化都在锁外执行。
            int init_rc = config_store_init_blank_nor();

            if (init_rc == 0)
            {
                // 格式化已完成且写窗口已关闭。重新挂载并确认双 EMPTY。
                config_worker_load(backend, false, true, CONFIG_TEST_NONE);
            }
            else if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) == RT_EOK)
            {
                // 保留此前的 load_error，init_rc 单独记录本次初始化失败。
                g_cfg_ctx.status.init_rc = init_rc;
                g_cfg_ctx.status.nor_diag = config_store_get_nor_diag();
                g_cfg_ctx.status.phase = CONFIG_SERVICE_FAULT;
                rt_mutex_release(&g_cfg_lock);
            }

            continue;
        }

        if (reload)
        {
            // RAM 重挂载重新选择 A/B，继续借用同一份 RAM 镜像。
            config_worker_load(backend, true, false, CONFIG_TEST_NONE);
            continue;
        }

        if (config_worker_take_job(&job, &wait_ticks))
        {
            config_commit_result_t result;

#if WATCH_CONFIG_TEST_ENABLE
            if (job.test_case == CONFIG_TEST_NOR_CUT_BEFORE_OPEN)
            {
                rt_err_t rc = config_worker_test_cut_before_open(&job);

                // 运行到这里表示未完成复位。此时尚未进入实际文件提交。
                result = (config_commit_result_t)
                {
                    .stage = CONFIG_COMMIT_GATE,
                    .error = rc,
                    .storage_touched = false
                };
                config_worker_finish(&job, result);

                if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) == RT_EOK)
                {
                    config_test_status_t *test = &g_cfg_ctx.test_status;
                    config_service_status_t *status = &g_cfg_ctx.status;

                    if (test->test == job.test_case && test->id == job.test_id)
                    {
                        // 撤销本次诊断目标。保留 FAULT、原活动槽和提交首错。
                        if (status->desired_generation == job.generation)
                        {
                            status->desired = status->saved;
                            status->dirty = false;
                            cfg_health_clear_pending_locked(HEALTH_TERMINAL_FAILED,
                                                            CONFIG_HEALTH_END_SERVICE_FAULT);
                        }

                        test->rc = rc;
                        test->commit = result;
                        test->awaiting_commit = false;
                        test->done = true;
                        g_cfg_ctx.test_running = false;
                    }

                    (void)rt_mutex_release(&g_cfg_lock);
                }

                continue;
            }

            if (job.test_case != CONFIG_TEST_NONE)
            {
                config_worker_run_compat_commit(backend, &job);
                continue;
            }
#endif

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
            cfg_health_hold_diagnostic_job(&job);
#endif
            // take_job() 已释放共享锁。用固定的 job 副本写非活动文件，
            // 文件层负责依次完成写入、同步、关闭和重新打开核验。
            result = config_store_commit(job.target, &job.values, job.sequence);

            // 发布本次提交结果。期间收到的新目标由 finish() 按状态处理。
            config_worker_finish(&job, result);
            continue;
        }

        // 等待下次工作事件，最长等到本轮算出的期限。
        // 事件到达或超时后，回到循环顶部按最新状态重新检查。
        (void)rt_event_recv(&g_cfg_event,
                            CFG_EVENT_WORK,
                            RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                            (rt_int32_t)wait_ticks,
                            &received);
    }
}

/*
 * 简介：为选中的 V0 副本登记一次 V1 迁移。
 * 输入：loaded 为即将发布的配置状态，now 为单调 tick。
 * 返回值：无。
 * 说明：调用方已持有 g_cfg_lock。只登记待办，Flash 操作由原保存流程完成。
 */
static void config_schedule_migration_locked(config_service_status_t *loaded, rt_tick_t now)
{
    if (loaded->phase != CONFIG_SERVICE_READY ||
        !loaded->saved_valid ||
        loaded->active_schema != CONFIG_SCHEMA_V0)
    {
        return;
    }

    // 保留旧活动槽和已确认的 V0 值，等 V1 读回通过后再切换。
    ++loaded->desired_generation;
    loaded->migration_pending = true;
    loaded->dirty = true;

    cfg_health_queue_locked(loaded->desired_generation, now);
    g_cfg_ctx.last_change = now;
}

/*
 * 简介：比较两个配置健康凭据是否指向同一批次。
 * 输入：a、b 为按值传入的生命周期和首个受理代际。
 * 返回值：两个字段均相同返回 true，否则返回 false。
 * 说明：回绕后的 ID 0 仍有效，活动状态由独立有效位表示。
 */
static bool cfg_health_same_key(health_key_t a, health_key_t b)
{
    return a.generation == b.generation && a.id == b.id;
}

/*
 * 简介：建立保存待办，冻结批次身份和首次等待时刻。
 * 输入：generation 为最新被接纳的目标代际，now 为记录时的单调 tick。
 * 返回值：无。
 * 说明：调用者持有配置锁。合并只更新目标代际，首次起点和 ID 持续有效。
 */
static void cfg_health_queue_locked(uint32_t generation, rt_tick_t now)
{
    cfg_health_stage_t *pick = &g_cfg_health.pick;
    if (!g_cfg_ctx.pending)
    {
        g_cfg_ctx.pending = true;
        g_cfg_ctx.pending_since = now;
        pick->active_valid = true;
        pick->active = (health_work_t){
            .key = {.generation = CFG_HEALTH_SERVICE_EPOCH, .id = generation},
            .started_tick = (uint32_t)now,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(CFG_HEALTH_PICK_MS),
        };
    }
    pick->target_generation = generation;
}

/*
 * 简介：将一个活动阶段写入终态环并释放活动记录。
 * 输入：stage 为该阶段，kind 和 cause 为真实结果，now 为终态 tick。
 * 返回值：无。
 * 说明：调用者持有配置锁。环满时覆盖最旧证据并累积覆盖计数。
 */
static void cfg_health_archive_locked(cfg_health_stage_t *stage, health_terminal_kind_t kind,
                                      config_health_end_t cause, rt_tick_t now)
{
    if (!stage->active_valid)
    {
        return;
    }

    stage->history[stage->next] = (config_health_terminal_t){
        .terminal = { .kind = kind, .work = stage->active, .happened_tick = (uint32_t)now },
        .target_generation = stage->target_generation,
        .cause = cause,
    };
    stage->next = (stage->next + 1U) % CFG_HEALTH_HISTORY;
    if (stage->count < CFG_HEALTH_HISTORY)
    {
        ++stage->count;
    }
    else
    {
        config_save_count_inc(&stage->overwrites);
    }
    stage->active_valid = false;
}

/*
 * 简介：撤销还未取件的保存，并记录其真实结束原因。
 * 输入：kind 为取消或失败，cause 对应撤销或服务故障。
 * 返回值：无。
 * 说明：调用者持有配置锁。取件成功走独立的阶段交接函数。
 */
static void cfg_health_clear_pending_locked(health_terminal_kind_t kind,
                                             config_health_end_t cause)
{
    cfg_health_archive_locked(&g_cfg_health.pick, kind, cause, rt_tick_get());
    g_cfg_ctx.pending = false;
}

/*
 * 简介：结束取件阶段，并使用原批次身份开始提交阶段。
 * 输入：job 为已冻结实际目标的作业，now 是成功取件时的 tick。
 * 返回值：无。
 * 说明：调用者持有配置锁，只有普通取件路径调用。
 */
static void cfg_health_take_locked(config_job_t *job, rt_tick_t now)
{
    cfg_health_stage_t *pick = &g_cfg_health.pick;
    cfg_health_stage_t *commit = &g_cfg_health.commit;
    job->health_tracked = pick->active_valid;
    if (job->health_tracked)
    {
        job->health_key = pick->active.key;
        pick->target_generation = job->generation;
        cfg_health_archive_locked(pick, HEALTH_TERMINAL_SUCCESS, CONFIG_HEALTH_END_TAKEN, now);
        commit->active_valid = true;
        commit->active = (health_work_t){
            .key = job->health_key,
            .started_tick = (uint32_t)now,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(CFG_HEALTH_COMMIT_MS),
        };
        commit->target_generation = job->generation;
    }

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
    job->omit_health_terminal = false;
    if (g_cfg_health.omit_armed &&
        (rt_tick_t)(now - g_cfg_health.armed_tick) >= rt_tick_from_millisecond(CFG_HEALTH_ARM_MS))
    {
        g_cfg_health.omit_armed = false;
    }
    if (g_cfg_health.omit_armed && job->health_tracked &&
        g_cfg_ctx.status.backend == CONFIG_BACKEND_RAM && !job->is_migration &&
        job->test_case == CONFIG_TEST_NONE)
    {
        // 在取件时只领取一次。后续保存不会继承这笔作业的标记。
        job->omit_health_terminal = true;
        g_cfg_health.omit_armed = false;
    }
#endif
}

/*
 * 简介：根据真实保存结果结算原提交阶段。
 * 输入：job 为冻结的原作业，result 为文件提交结果，now 为发布终态的 tick。
 * 返回值：无。
 * 说明：调用者持有配置锁。实际失败始终归档，诊断只可省略指定的成功健康终态。
 */
static void cfg_health_finish_locked(const config_job_t *job,
                                     config_commit_result_t result, rt_tick_t now)
{
    cfg_health_stage_t *commit = &g_cfg_health.commit;
    if (!job->health_tracked || !commit->active_valid ||
        !cfg_health_same_key(commit->active.key, job->health_key))
    {
        return;
    }

    const bool success = result.stage == CONFIG_COMMIT_DONE && result.error == 0;
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
    if (success && job->omit_health_terminal && g_cfg_ctx.status.backend == CONFIG_BACKEND_RAM)
    {
        config_save_count_inc(&g_cfg_health.omit.hits);
        g_cfg_health.omit.key = job->health_key;
        g_cfg_health.omit.target_generation = job->generation;
        g_cfg_health.omit.finished_tick = (uint32_t)now;
        // 真实配置状态由调用者照常发布，此处只省去健康终态入环。
        commit->active_valid = false;
        return;
    }
#endif
    cfg_health_archive_locked(commit, success ? HEALTH_TERMINAL_SUCCESS : HEALTH_TERMINAL_FAILED,
                               success ? CONFIG_HEALTH_END_COMMIT_DONE : CONFIG_HEALTH_END_COMMIT_FAILED,
                               now);
}

/*
 * 简介：复制一个阶段的活动待办和可匹配终态。
 * 输入：stage 为阶段，open 为可空旧身份，now 为取样 tick，
 *       view 和 diag 为已清零输出。
 * 返回值：无。
 * 说明：调用者持有配置锁。追踪旧 ID 时不以另一笔旧终态代替缺失证据。
 */
static void cfg_health_project_locked(const cfg_health_stage_t *stage,
                                      const health_key_t *open, uint32_t now,
                                      health_observation_t *view,
                                      config_health_lane_diag_t *diag)
{
    view->generation = CFG_HEALTH_SERVICE_EPOCH;
    view->state = HEALTH_VIEW_READY;
    if (stage->active_valid)
    {
        view->pending_valid = true;
        view->pending = stage->active;
        view->mode = HEALTH_MODE_RUNNING;
        diag->target_generation = stage->target_generation;
    }
    else
    {
        view->mode = (g_cfg_ctx.status.phase == CONFIG_SERVICE_FAULT ||
                      g_cfg_ctx.status.phase == CONFIG_SERVICE_NEEDS_INIT)
                     ? HEALTH_MODE_UPSTREAM_BLOCKED : HEALTH_MODE_IDLE;
        // 初次加载后，重挂载期间若没有保存事务，仍属于合法空闲。
        if (!g_cfg_health.initial_load_done && g_cfg_ctx.status.phase == CONFIG_SERVICE_STARTING)
        {
            view->state = HEALTH_VIEW_STARTING;
        }
    }

    diag->history_overwrites = stage->overwrites;
    const uint32_t keep = (uint32_t)rt_tick_from_millisecond(CFG_HEALTH_HISTORY_MS);
    for (unsigned int i = 0U; i < stage->count; ++i)
    {
        const unsigned int index = (stage->next + CFG_HEALTH_HISTORY - 1U - i) % CFG_HEALTH_HISTORY;
        const config_health_terminal_t *record = &stage->history[index];
        if ((open != RT_NULL && cfg_health_same_key(*open, record->terminal.work.key)) ||
            (open == RT_NULL && now - record->terminal.happened_tick < keep))
        {
            diag->last = *record;
            view->terminal = record->terminal;
            break;
        }
    }
}

/*
 * 简介：用立即取锁复制配置健康观测和真实提交状态。
 * 输入：pick_open 和 commit_open 为可空的旧身份，out 为非空输出。
 * 返回值：成功为 RT_EOK，锁忙或参数错误返回对应错误。
 * 说明：IPC 尚未就绪时报告启动中。锁忙保留 MISSING 默认值，供策略继续追踪旧 ID。
 */
rt_err_t config_service_health_read(const health_key_t *pick_open,
                                    const health_key_t *commit_open,
                                    config_health_snapshot_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    memset(out, 0, sizeof(*out));
    rt_enter_critical();
    const bool ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();
    if (!ipc_ready)
    {
        out->pick.state = HEALTH_VIEW_STARTING;
        out->commit.state = HEALTH_VIEW_STARTING;
        return RT_EOK;
    }

    const rt_err_t rc = rt_mutex_take(&g_cfg_lock, 0);
    if (rc != RT_EOK)
    {
        return rc == -RT_ETIMEOUT ? -RT_EBUSY : rc;
    }

    const uint32_t now = (uint32_t)rt_tick_get();
    cfg_health_project_locked(&g_cfg_health.pick, pick_open, now, &out->pick, &out->pick_diag);
    cfg_health_project_locked(&g_cfg_health.commit, commit_open, now, &out->commit, &out->commit_diag);
    out->phase = g_cfg_ctx.status.phase;
    out->backend = g_cfg_ctx.status.backend;
    out->desired_generation = g_cfg_ctx.status.desired_generation;
    out->result_generation = g_cfg_ctx.status.result_generation;
    out->last_commit = g_cfg_ctx.status.last_commit;
    out->load_error = g_cfg_ctx.status.load_error;
#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
    out->omit = g_cfg_health.omit;
    out->omit.armed = g_cfg_health.omit_armed &&
        (rt_tick_t)(now - g_cfg_health.armed_tick) < rt_tick_from_millisecond(CFG_HEALTH_ARM_MS);
#endif
    return rt_mutex_release(&g_cfg_lock);
}

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
/*
 * 简介：为下一笔普通 RAM 保存布防一次健康终态缺失。
 * 输入：无。
 * 返回值：成功为 RT_EOK，后端或作业活动状态不符时为 -RT_EBUSY。
 * 说明：在配置锁内检查空闲及诊断互斥，布防有效期固定为 5 秒。
 */
rt_err_t config_service_health_arm_omit_once(void)
{
    rt_enter_critical();
    const bool ipc_ready = g_cfg_ipc_ready;
    rt_exit_critical();
    if (!ipc_ready)
    {
        return -RT_EBUSY;
    }

    const rt_err_t rc = rt_mutex_take(&g_cfg_lock, 0);
    if (rc != RT_EOK)
    {
        return rc == -RT_ETIMEOUT ? -RT_EBUSY : rc;
    }

    const rt_tick_t now = rt_tick_get();
    const bool already_armed = g_cfg_health.omit_armed &&
        (rt_tick_t)(now - g_cfg_health.armed_tick) < rt_tick_from_millisecond(CFG_HEALTH_ARM_MS);
    rt_err_t result = -RT_EBUSY;
    if (!already_armed && g_cfg_ctx.status.backend == CONFIG_BACKEND_RAM &&
        g_cfg_ctx.status.phase == CONFIG_SERVICE_READY && !g_cfg_ctx.pending &&
        !g_cfg_ctx.status.committing && !g_cfg_ctx.status.init_pending && !g_cfg_ctx.reload_pending &&
        g_cfg_ctx.startup_test == CONFIG_TEST_NONE && g_cfg_ctx.test_pending == CONFIG_TEST_NONE &&
        !g_cfg_ctx.test_running)
    {
        g_cfg_health.omit_armed = true;
        g_cfg_health.armed_tick = now;
        result = RT_EOK;
    }
    (void)rt_mutex_release(&g_cfg_lock);
    return result;
}

/*
 * 简介：给已领取诊断标记的 RAM 作业留一个有限观测窗口。
 * 输入：job 为普通取件流程冻结的作业。
 * 返回值：无。
 * 说明：仅 worker 在锁外等待 500 ms，原始提交期限继续计时。
 */
static void cfg_health_hold_diagnostic_job(const config_job_t *job)
{
    if (job->omit_health_terminal)
    {
        rt_thread_mdelay(CFG_HEALTH_DIAG_HOLD_MS);
    }
}
#endif
