#include "config_service.h"
#include "lfs.h"
#include "config_codec.h"
#include "config_select.h"
#include "ptab.h"
#include "config_ram_bd.h"

#define CFG_WORK_STACK_SIZE    4096u        // 配置 worker 的线程栈大小，单位字节
#define CFG_WORK_PRIORITY        22u        // 配置 worker 的 RT-Thread 线程优先级
#define CFG_EVENT_WORK          (1u << 0)   // 有配置工作待检查的事件位，可合并多次唤醒
#define CFG_QUIET_MS            500         // 最后一次更新后等待的静默期，单位毫秒
#define CFG_MAX_DELAY_MS       3000         // 从首个待保存变更起算的合并期限，单位毫秒
#define CFG_WAKE_FALLBACK_MS    100         // 未收到唤醒事件时，worker 的兜底检查间隔，单位毫秒
#define CFG_WORK_SLICE_TICKS 10u            // 配置 worker 的调度时间片，单位 tick

// worker 从待保存状态中复制出的一次提交任务。
// 任务取出后，本次提交始终使用这份副本。期间收到的新目标留待后续处理。
typedef struct
{
    config_values_t values;   // 本次写入 A/B 文件的完整配置值副本
    uint32_t generation;      // 该值对应的 RAM 请求代际，用于归属提交结果
    uint32_t sequence;        // 写入文件的磁盘序号，回绕到 0 仍有效
    config_slot_id_t target;  // 本次提交选中的非活动副本，取 A 或 B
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

} config_service_context_t;

static config_service_context_t g_cfg_ctx;

//公开函数声明
rt_err_t config_service_start_ram(void);        //选择 RAM 后端并启动配置 worker
rt_err_t config_service_start_nor(void);        //选择 NOR 后端并启动配置 worker
rt_err_t config_service_request_nor_init(uint32_t confirmed_start); //登记一次专用 NOR 的首次初始化请求
rt_err_t config_service_submit(const config_values_t *values,uint32_t *generation);//受理一个完整配置值，并安排合并保存
rt_err_t config_service_get_status(config_service_status_t *out);   //复制一次一致的状态快照
rt_err_t config_service_request_reload_ram(void);   //请求 worker 正常重挂载 RAM 卷并重选 A/B
//私有函数声明
static rt_err_t config_service_start(config_backend_t backend,config_test_case_t startup_test);         //启动指定后端的唯一配置 worker
static void config_worker_entry(void *parameter);                       //独占 LittleFS，串行执行加载、重挂载和提交
static void config_worker_load(config_backend_t backend, bool reload,
                                bool after_init,config_test_case_t startup_test);//挂载或重挂载指定后端，读取 A/B 并发布选择结果
static bool config_worker_take_job(rt_tick_t now, config_job_t *job);   //在期限满足时取出一个不可变的提交快照
static void config_worker_finish(const config_job_t *job,config_commit_result_t result);//发布一次提交的终态

#if WATCH_CONFIG_TEST_ENABLE
static void config_worker_fill_job_locked(config_job_t *job);           //根据当前目标和活动副本填写一次提交作业
static int config_worker_test_ram_fallback(config_test_case_t test);    //构造坏 B，重挂载 RAM 卷并验证回退到 A
static bool config_worker_process_test(void);                           //领取并执行一笔待办测试，再发布测试终态
static int config_worker_test_ram_write_fail(config_test_status_t *test_status);//从 B/2/60% 发起一次写 A/3/50% 的故障提交，并重挂载验证旧 B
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
 * 简介：受理一个完整配置值，并安排合并保存。
 * 输入：values 借用且非空；generation 为可空的代际输出。
 * 返回值：RT_EOK 表示 RAM 受理或合并，尚未确认保存。
 * 说明：仅线程调用。锁内复制并更新待办，锁外发送事件。
 */
rt_err_t config_service_submit(const config_values_t *values, uint32_t *generation)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    bool ipc_ready;
    bool same_target;
    bool already_saved;
    bool notify_worker = false;
    uint32_t accepted_generation;
    rt_err_t rc;
    rt_tick_t now;

    // 检查完整配置。config_values_valid() 已处理空指针。
    if (!config_values_valid(values))
    {
        return -RT_EINVAL;
    }

    // 与 start_ram() 和 get_status() 使用同一临界区访问 IPC 就绪标志。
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

    // reload_pending 覆盖重载已登记、尚未被 worker 取走的窗口。
    // worker 取走重载时会把 phase 切到 STARTING，继续挡住保存请求。
    if (status->phase != CONFIG_SERVICE_READY ||
        g_cfg_ctx.startup_test != CONFIG_TEST_NONE ||
        g_cfg_ctx.reload_pending)
    {
        rt_mutex_release(&g_cfg_lock);
        return -RT_EBUSY;
    }

    same_target = config_values_equal(&status->desired, values);
    already_saved = status->saved_valid &&
                    !status->dirty &&
                    config_values_equal(&status->saved, values);

    // 重复提交同一目标时，沿用已有代际和原来的合并期限。
    if (same_target && (g_cfg_ctx.pending || status->committing || already_saved))
    {
        accepted_generation = status->desired_generation;
    }
    else
    {
        now = rt_tick_get();

        status->desired = *values;
        ++status->desired_generation;
        accepted_generation = status->desired_generation;

        // 首次进入待办时记录批次起点。后续更新沿用这个起点，
        // 以便 worker 从首个待办起计算 3000 ms 的合并期限。
        if (!g_cfg_ctx.pending)
        {
            g_cfg_ctx.pending = true;
            g_cfg_ctx.pending_since = now;
        }

        // 每次真正登记新代际时刷新静默期起点。
        g_cfg_ctx.last_change = now;
        status->dirty = true;
        notify_worker = true;
    }

    rt_mutex_release(&g_cfg_lock);

    if (generation != RT_NULL)
    {
        *generation = accepted_generation;
    }

    if (notify_worker)
    {
        // RAM 待办已受理。事件负责及时唤醒，发送失败时由 worker
        // 的 100 ms 超时检查接手，因此这里仍返回受理成功。
        (void)rt_event_send(&g_cfg_event, CFG_EVENT_WORK);
    }

    return RT_EOK;
}

/*
 * 简介：复制一次一致的状态快照。
 * 输入：out 为调用者拥有的非空缓冲。
 * 返回值：成功为 RT_EOK。
 * 说明：短锁内只做值复制，外部打印在锁外。
 */
rt_err_t config_service_get_status(config_service_status_t *out)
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

    rc = rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 整体复制，确保配置值、代际和最近提交结果来自同一次快照。
    *out = g_cfg_ctx.status;

    return rt_mutex_release(&g_cfg_lock);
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
                        test != CONFIG_TEST_RAM_WRITE_FAIL))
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

        default:
            test_status.rc = -RT_EINVAL;
            break;
    }

    test_status.done = true;

    if (rt_mutex_take(&g_cfg_lock, RT_WAITING_FOREVER) == RT_EOK)
    {
        // 试件制作失败时 B 可能已经变化。回退不符合预期时也冻结服务。
        // 原错误留在 test_status.rc，实际加载错误仍由 load_error 表达。
        if (test_status.rc != 0 &&
            (test_status.test == CONFIG_TEST_RAM_CRC ||
             test_status.test == CONFIG_TEST_RAM_TRUNC))
        {
            g_cfg_ctx.status.phase = CONFIG_SERVICE_FAULT;
        }

        // 先发布原 id 对应的终态，再释放单槽，普通请求随后才能重新受理。
        g_cfg_ctx.test_status = test_status;
        g_cfg_ctx.test_running = false;
        rt_mutex_release(&g_cfg_lock);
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
                loaded.saved = choice.values;
                loaded.saved_valid = true;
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

    g_cfg_ctx.status = loaded;
    rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：在期限满足时取出一个不可变的提交快照。
 * 输入：now 为当前 tick；job 为可写、非空的输出。
 * 返回值：取到提交任务时返回 true。
 * 说明：短锁内完成选择、快照复制及 committing 发布。
 */
static bool config_worker_take_job(rt_tick_t now, config_job_t *job)
{
    config_service_status_t *status = &g_cfg_ctx.status;
    const rt_tick_t quiet_ticks = rt_tick_from_millisecond(CFG_QUIET_MS);
    const rt_tick_t max_delay_ticks = rt_tick_from_millisecond(CFG_MAX_DELAY_MS);
    const rt_tick_t tick_max = (rt_tick_t)-1;
    const rt_tick_t max_forward_ticks = tick_max / 2u;
    rt_tick_t quiet_elapsed;
    rt_tick_t pending_elapsed;
    bool quiet_due;
    bool max_delay_due;

    if (job == RT_NULL)
    {
        return false;
    }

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

    // 用无符号差计算经过的 tick，允许 tick 计数跨过最大值后回绕。
    quiet_elapsed = (rt_tick_t)(now - g_cfg_ctx.last_change);
    pending_elapsed = (rt_tick_t)(now - g_cfg_ctx.pending_since);

    // now 是调用方在加锁前采样的。若其他线程随后登记了新时间，
    // 旧 now 减去新时间会得到很大的无符号差。半圈判断可排除这种情况。
    quiet_due = quiet_elapsed <= max_forward_ticks &&
                quiet_elapsed >= quiet_ticks;
    max_delay_due = pending_elapsed <= max_forward_ticks &&
                    pending_elapsed >= max_delay_ticks;

    if (!quiet_due && !max_delay_due)
    {
        rt_mutex_release(&g_cfg_lock);
        return false;
    }

    // 固定本次提交的完整值和请求代际。后续请求可以继续更新 desired。
    job->values = status->desired;
    job->generation = status->desired_generation;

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

    // 本批已被取走，释放待办槽。dirty 留给 finish() 根据提交结果和代际处理。
    g_cfg_ctx.pending = false;
    status->committing = true;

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
            // 最新目标已经有合法副本。即使期间登记过新代际，也可合并这批待办。
            g_cfg_ctx.pending = false;
        }
        // 仍有差异时，保留下一批的 pending、pending_since 和 last_change。
    }
    else
    {
        // 提交失败，保留上一份已确认副本和当前 RAM 目标。
        status->dirty = true;

        if (status->backend == CONFIG_BACKEND_NOR || result.storage_touched)
        {
            // 冻结后续自动保存。首错和关闭错误已记录在 last_commit。
            status->phase = CONFIG_SERVICE_FAULT;
            g_cfg_ctx.pending = false;
        }
    }

    rt_mutex_release(&g_cfg_lock);
}

/*
 * 简介：独占 LittleFS，串行执行加载、重挂载和提交。
 * 输入：parameter 未使用。
 * 返回值：无。
 * 说明：worker 从不持共享锁执行 LittleFS 操作。
 */
static void config_worker_entry(void *parameter)
{
    const rt_tick_t wait_ticks =
    rt_tick_from_millisecond(CFG_WAKE_FALLBACK_MS);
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

        if (config_worker_take_job(rt_tick_get(), &job))
        {
            config_commit_result_t result;

            // take_job() 已释放共享锁。用固定的 job 副本写非活动文件，
            // 文件层负责依次完成写入、同步、关闭和重新打开核验。
            result = config_store_commit(job.target, &job.values, job.sequence);

            // 发布本次提交结果。期间收到的新目标由 finish() 按状态处理。
            config_worker_finish(&job, result);
            continue;
        }

        // 当前没有可执行的工作，等待工作事件或 100 ms 超时。
        // OR 表示任一指定事件位满足即可，CLEAR 表示接收成功后清除该事件位。
        // 唤醒和超时都回到循环顶部，以共享状态为准重新检查。
        (void)rt_event_recv(&g_cfg_event,
                            CFG_EVENT_WORK,
                            RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                            (rt_int32_t)wait_ticks,
                            &received);
    }
}
