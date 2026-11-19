#include "ble_service.h"
#include "ble_service_internal.h"
#include "ble_port.h"

#include <rthw.h>
#include <string.h>

#define BLE_WAKE_CHANGED          (UINT32_C(1) << 0)
#define BLE_WORKER_POLL_MS        50U

typedef enum
{
    BLE_INIT_IDLE = 0,
    BLE_INIT_BUSY,
    BLE_INIT_DONE
} ble_init_state_t;

/*
 * BLE有限故障注入的内部状态。
 * 起点和持续时间均使用单调tick，不受RTC校时影响。
 * 跨上下文访问应遵守服务统一的临界区保护规则。
 */
typedef struct
{
    uint32_t generation; // 测试配置代际，用于区分配置轮次，不与手机写入request_id混用。

    uint8_t pause_active;      // RX消费暂停是否启用；实际生效还需检查持续时间是否已到期。
    rt_tick_t pause_start;     // 本轮暂停开始的单调tick，仅在pause_active非0时解释。
    rt_tick_t pause_duration;  // 本轮暂停持续的tick数，不是秒数，也不是截止时刻。

    uint8_t suppress_active;      // 跳过唤醒是否启用，实际生效还受持续时间及剩余次数限制。
    rt_tick_t suppress_start;     // 本轮跳过唤醒配置开始的单调tick。
    rt_tick_t suppress_duration;  // 本轮跳过唤醒配置有效的tick数，不是截止时刻。
    uint32_t suppress_remaining;  // 本轮配置剩余可跳过的唤醒次数，用尽后应停止跳过。

    uint32_t suppressed_control; // 控制路径累计主动跳过唤醒的次数，不表示控制事实被丢弃。
    uint32_t suppressed_rx;      // RX路径累计主动跳过唤醒的次数，不表示已受理请求被删除。
} ble_test_context_t;

// 回调侧事实。
// 所有读写均使用同一套短临界区保护。
// sequence用于识别事实更新，不能代替各类事件的累计计数。
typedef struct
{
    uint32_t sequence; // 事实更新序号，供worker判断是否有新变化，不等于事件总数。

    // 项目已接纳的READY锁存标志；测试抑制时可以收到READY但不置位。
    uint8_t ready;       // 已观察到SDK READY的锁存标志，不因普通断连而清零。
    uint8_t connected;   // 当前连接是否有效，不代表订阅或产品业务已经就绪。
    uint8_t conn_idx;    // 当前SDK连接索引，仅在connected有效时解释。
    uint16_t mtu;        // 当前连接的ATT MTU，包含ATT协议开销。
    uint32_t conn_epoch; // 连接代际，新连接推进，用于区分复用同一索引的不同连接。

    uint8_t advertising;       // 当前广播是否处于已确认启动状态。
    uint8_t adv_status;        // 最近记录的广播启动结果原始SDK状态。
    uint8_t adv_reason;        // 最近记录的广播停止原因，按对应SDK定义解释。
    uint8_t disconnect_reason; // 最近记录的断连原因，不代表当前一定处于断连状态。

    uint16_t interval;    // 当前连接间隔的SDK原始值，单位1.25ms。
    uint16_t latency;     // Peripheral允许跳过的连接事件数量，不是毫秒。
    uint16_t supervision; // 当前连接监督超时的SDK原始值，单位10ms。
    uint8_t peer_addr_type; // 对端地址类型，按SDK定义解释。
    uint8_t peer_addr[6];   // SDK报告的对端地址副本，显示时遵循SDK字节顺序。
    uint8_t role;           // 本机在该连接中的角色，按SDK枚举解释。

    uint8_t fault;           // 已锁存故障的标志，服务据此限制后续业务。
    watch_ble_error_t error; // 与故障关联的阶段、项目错误及有效SDK原始状态。
} ble_control_facts_t;


typedef struct
{
    // 初始化状态与RT资源。
    ble_init_state_t init_state; // 初始化状态，用于防止并发初始化并支持重复调用幂等返回。
    rt_event_t event;            // worker唤醒事件对象；事件位用于提醒，不保存完整业务数据。
    rt_thread_t thread;          // 唯一BLE worker的线程句柄。

    // 资源可用状态与业务准入控制。
    uint8_t resources_ready; // 项目资源已准备好的标志，不等于SDK协议栈已经READY。
    uint8_t accept_writes;   // 项目是否开放新写入；受理时仍需检查连接、故障和容量。

    // 初始化阶段建立初值；worker运行后由worker维护。
    uint8_t registration_attempted; // 是否已尝试服务注册，防止重复READY触发重复注册。
    watch_ble_snapshot_t work;      // worker整理状态的工作副本，不直接供其他线程读取。

    // 对外发布状态及跨上下文共享数据。
    // 必须继续遵守短临界区保护和一致性复制契约。
    watch_ble_snapshot_t published; // 已发布的完整快照，查询接口从这里复制。
    watch_ble_stats_t stats;         // 累计统计、当前量和峰值，查询时整体一致性复制。
    ble_control_facts_t facts;       // 回调保存的最新控制事实，worker复制后再解释处理。

    // 写入请求ID环形队列：只保存ID，实际数据保存在results中。
    //rx_ids队列：决定“接下来处理哪个请求”
    uint32_t rx_ids[WATCH_BLE_RX_QUEUE_CAPACITY]; // 等待worker处理的请求ID数组。
    uint16_t rx_head;  // 队列读取位置，成功出队后按容量环绕推进。
    uint16_t rx_tail;  // 队列写入位置，成功入队后按容量环绕推进。
    uint16_t rx_count; // 当前排队请求数，用于判断空、满并维护统计。

    // 写入结果槽及分配状态。
    // results数组：保存“请求的数据、归属和处理状态”
    watch_ble_write_result_t results[WATCH_BLE_RESULT_CAPACITY]; // 请求数据及状态记录，不得覆盖PENDING槽。
    uint16_t result_cursor;  // 结果槽轮转选择游标，用于有界查找和淘汰终态记录。
    uint32_t next_request_id; // 请求编号生成状态；生成有效ID时跳过0并避免与保留记录碰撞。

    // 接收队列唤醒失败统计。
    uint32_t rx_wake_failures; // 写入入队后唤醒worker失败的累计次数，不代表请求未受理或已丢失。

    /* 默认全0，只用于有限诊断，不属于SDK连接事实。 */
    ble_test_context_t test;
    /*
    * 启动诊断历史。
    * 回调/worker写入及Shell查询复制均沿用短临界区保护。
    * 不由运行测试OFF或进入FAULT时清除。
    */
    uint32_t init_ready_dropped;
    rt_tick_t init_ready_timeout_elapsed_ticks;
} ble_service_context_t;

// BLE服务的唯一静态实例，仅在本文件内访问。
// 各成员仍按自身所有权和同步规则访问，结构体本身不提供线程安全保证。
// BLE服务唯一实例。
// 未显式指定的字段自动初始化为0。
static ble_service_context_t g_ble =
{
    .init_state = BLE_INIT_IDLE,

    .work =
    {
        .format_version = WATCH_BLE_FORMAT_VERSION,
        .state = WATCH_BLE_STATE_BOOT,
        .stage = WATCH_BLE_STAGE_NONE,
        .conn_idx = WATCH_BLE_INVALID_CONN_IDX
    },

    .published =
    {
        .format_version = WATCH_BLE_FORMAT_VERSION,
        .state = WATCH_BLE_STATE_BOOT,
        .stage = WATCH_BLE_STAGE_NONE,
        .conn_idx = WATCH_BLE_INVALID_CONN_IDX
    },

    .facts =
    {
        .conn_idx = WATCH_BLE_INVALID_CONN_IDX
    }
};

//公开函数声明
//建立BLE服务资源并启动唯一worker。
rt_err_t ble_service_init(void);
//取得BLE业务状态的一致性值副本。
rt_err_t ble_service_get_snapshot(watch_ble_snapshot_t *snapshot);
//取得BLE累计统计和当前队列状态副本。
rt_err_t ble_service_get_stats(watch_ble_stats_t *stats);
//按本次启动内的请求ID查询测试写入结果。
rt_err_t ble_service_get_result(uint32_t request_id, watch_ble_write_result_t *result);
//私有函数声明
static void ble_worker_entry(void *parameter);          //执行唯一BLE业务循环
static void ble_wake_worker(rt_bool_t control);         //提醒worker检查控制事实和写入队列
static void ble_set_phase(watch_ble_state_t state, watch_ble_stage_t stage);    //更新worker当前状态和阶段
static void ble_publish(void);                          //发布worker已经整理完成的完整业务快照
static void ble_apply_facts(void);                      //把回调事实同步到worker状态
static rt_err_t ble_start_services(void);               //READY后编排一次服务注册、身份核对和广播启动
static rt_err_t ble_process_next(void);                 //取出并完成一个最小测试请求
static int ble_reserve_result_locked(void);             //选择可用结果槽
// 仅由worker调用：关闭写入，保留故障，同步事实并发布。
static void ble_worker_enter_fault(const watch_ble_error_t *source);//统一处理worker观察到的故障


////内部测试与诊断契约
static void ble_test_update_locked(rt_tick_t now, rt_bool_t force_off);             //清理已到期、已耗尽或被强制取消的测试配置
static rt_bool_t ble_test_rx_paused_locked(rt_tick_t now);                          //判断是否暂停领取新请求
static rt_bool_t ble_test_suppress_wake_locked(rt_bool_t control, rt_tick_t now);   //按有限配置决定是否跳过本次唤醒
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：建立项目BLE资源并启动唯一worker。
 * 输入：无。
 * 返回值：资源建立成功或已经初始化成功返回RT_EOK；
 *         初始化忙返回-RT_EBUSY；其余失败返回对应RT错误。
 * 说明：
 *   1. 只能在普通线程上下文调用。
 *   2. SDK启动由worker执行，本函数不等待READY。
 *   3. 一旦worker启动成功，不再通过本函数删除或重建资源。
 */
rt_err_t ble_service_init(void)
{
    rt_base_t level;
    rt_err_t result;
    rt_err_t cleanup_result = RT_EOK;
    rt_err_t release_result;

    // 创建阶段先由本函数持有，启动前再交给g_ble。
    rt_event_t event = RT_NULL;
    rt_thread_t thread = RT_NULL;

    watch_ble_snapshot_t initial =
    {
        .format_version = WATCH_BLE_FORMAT_VERSION,
        .state = WATCH_BLE_STATE_STARTING,
        .stage = WATCH_BLE_STAGE_RESOURCE_INIT,
        .conn_idx = WATCH_BLE_INVALID_CONN_IDX
    };

    // RT资源创建和删除不能在ISR中执行。
    if (rt_interrupt_get_nest() != 0U || rt_thread_self() == RT_NULL)
    {
        return -RT_EINVAL;
    }

    /*
     * 第一步：取得本轮初始化资格。
     * 这里只检查和修改状态，不在关中断期间创建RT资源。
     */
    level = rt_hw_interrupt_disable();

    g_ble.stats.init_attempts++;

    if (g_ble.init_state == BLE_INIT_DONE)
    {
        rt_hw_interrupt_enable(level);

        // 幂等返回，不清空已运行的状态、队列或统计。
        return RT_EOK;
    }

    if (g_ble.init_state == BLE_INIT_BUSY)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    g_ble.init_state = BLE_INIT_BUSY;

    rt_hw_interrupt_enable(level);

    /*
     * 第二步：先创建唤醒事件。
     * 创建失败时，worker尚未存在，更没有启用SDK。
     */
    event = rt_event_create("ble_evt", RT_IPC_FLAG_FIFO);
    if (event == RT_NULL)
    {
        result = -RT_ENOMEM;
        goto failed;
    }

    /*
     * 第三步：创建线程，但此时还不启动。
     * 新线程不会执行ble_worker_entry()。
     */
    thread = rt_thread_create( "ble_work",
                                ble_worker_entry,
                                RT_NULL,
                                WATCH_BLE_THREAD_STACK_SIZE,
                                WATCH_BLE_THREAD_PRIORITY,
                                WATCH_BLE_THREAD_TIMESLICE);

    if (thread == RT_NULL)
    {
        result = -RT_ENOMEM;
        goto failed;
    }

    /*
     * 第四步：在线程启动前提交全部资源和初始状态。
     *
     * g_ble为静态对象：
     *   - 首次启动时，ID队列、结果槽和游标已经为0。
     *   - 创建失败的重试尚未启动SDK，不可能受理写入。
     * 因此不需要清零整个context或重复清空results。
     *
     * 保留累计统计和已经保存的回调事实。
     */
    initial.resource_ready = 1U;
    initial.state_enter_tick = rt_tick_get();

    level = rt_hw_interrupt_disable();

    g_ble.event = event;
    g_ble.thread = thread;

    g_ble.accept_writes = 0U;
    g_ble.registration_attempted = 0U;

    // 保持初始化失败、重试期间的发布序号连续推进。
    initial.publish_seq = g_ble.published.publish_seq + 1U;

    g_ble.work = initial;
    g_ble.published = initial;

    // 必须在startup之前置位，worker入口会立即检查。
    g_ble.resources_ready = 1U;

    rt_hw_interrupt_enable(level);

    /*
     * 第五步：启动worker。
     *
     * 当前SDK在这里可能发生线程切换：
     * worker可能已经进入WAIT_READY，甚至完成更后面的步骤，
     * 本函数才从rt_thread_startup()返回。
     */
    result = rt_thread_startup(thread);
    if (result != RT_EOK)
    {
        /*
         * 当前固定SDK对合法INIT线程的startup实现正常返回RT_EOK。
         * 保留返回值检查；本清理分支仅用于尚未启动的资源。
         */
        goto failed;
    }

    /*
     * 成功后只提交初始化完成标志。
     * 不再覆盖work、published、facts或accept_writes。
     */
    level = rt_hw_interrupt_disable();

    g_ble.init_state = BLE_INIT_DONE;

    rt_hw_interrupt_enable(level);

    return RT_EOK;

failed:
    /*
     * 只清理本轮尚未投入运行的资源。
     * 先处理线程，再处理它可能使用的事件。
     */
    if (thread != RT_NULL)
    {
        release_result = rt_thread_delete(thread);

        if (release_result == RT_EOK)
        {
            thread = RT_NULL;
        }
        else
        {
            cleanup_result = release_result;
        }
    }

    // 若线程清理失败，保留事件，避免留下悬空资源引用。
    if (thread == RT_NULL && event != RT_NULL)
    {
        release_result = rt_event_delete(event);

        if (release_result == RT_EOK)
        {
            event = RT_NULL;
        }
        else
        {
            cleanup_result = release_result;
        }
    }

    initial.state = WATCH_BLE_STATE_FAULT;
    initial.stage = WATCH_BLE_STAGE_RESOURCE_INIT;
    initial.resource_ready = 0U;
    initial.state_enter_tick = rt_tick_get();

    initial.last_error.stage = WATCH_BLE_STAGE_RESOURCE_INIT;
    initial.last_error.project_error = result;
    initial.last_error.sdk_code_valid = 0U;
    initial.last_error.sdk_code = 0U;

    level = rt_hw_interrupt_disable();

    g_ble.stats.init_failures++;

    g_ble.resources_ready = 0U;
    g_ble.accept_writes = 0U;

    // 通常均为空；清理异常时保留未释放句柄以便定位。
    g_ble.thread = thread;
    g_ble.event = event;

    initial.publish_seq = g_ble.published.publish_seq + 1U;

    // 此分支没有运行中的worker，初始化函数可以整理初值。
    g_ble.work = initial;
    g_ble.published = initial;

    /*
     * 完整清理成功才允许重新初始化。
     * 清理异常时保留BUSY，禁止盲目重建资源；需排查或复位。
     */
    g_ble.init_state =
        (cleanup_result == RT_EOK) ? BLE_INIT_IDLE : BLE_INIT_BUSY;

    rt_hw_interrupt_enable(level);

    if (cleanup_result != RT_EOK)
    {
        // 普通线程中的一次故障日志，保留原始失败和清理失败。
        rt_kprintf("[BLE][INIT] error=%d cleanup=%d\n",
                   (int)result,
                   (int)cleanup_result);

        return cleanup_result;
    }

    return result;
}

/*
 * 简介：复制一次一致的业务快照。
 * 输入：snapshot不可为空。
 * 返回值：成功RT_EOK；空指针-RT_EINVAL。
 * 说明：短临界区复制；不得等待worker、SDK或Flash。
 */
rt_err_t ble_service_get_snapshot(watch_ble_snapshot_t *snapshot)
{
    rt_base_t level;

    if (snapshot == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 与ble_publish使用相同的保护方式。
    // 确保整个副本来自一次完整发布。
    level = rt_hw_interrupt_disable();

    *snapshot = g_ble.published;

    rt_hw_interrupt_enable(level);

    // 只修改调用者的输出副本，不修改内部发布状态。
    snapshot->query_tick = rt_tick_get();

    return RT_EOK;
}

/*
 * 简介：取得BLE累计统计和当前队列状态的一致性副本。
 * 输入：stats不可为空，由调用者提供存储空间。
 * 返回值：成功RT_EOK；空指针-RT_EINVAL。
 * 调用位置：Shell诊断、测试采集及其他普通线程。
 * 说明：初始化前也可查询，不清零统计，不等待worker。
 */
rt_err_t ble_service_get_stats(watch_ble_stats_t *stats)
{
    rt_base_t level;

    if (stats == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 累计量和当前量在同一个窗口复制，避免混合不同时间点。
    level = rt_hw_interrupt_disable();

    *stats = g_ble.stats;

    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/*
 * 简介：按请求ID查找仍被保留的结果记录。
 * 输入：request_id必须非0；result不可为空。
 * 返回值：找到RT_EOK；参数非法-RT_EINVAL；
 *         记录不存在或已被淘汰返回-RT_EEMPTY。
 * 调用位置：Shell、测试流程或app等普通线程。
 * 说明：只复制，不等待请求完成；失败时不修改输出对象。
 */
rt_err_t ble_service_get_result( uint32_t request_id, watch_ble_write_result_t *result)
{
    rt_base_t level;
    rt_err_t status = -RT_EEMPTY;
    uint32_t index;

    // 0表示空槽，不能作为有效请求ID查询。
    if (request_id == 0U || result == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 查找与复制放在同一个保护窗口，避免期间记录被更新或淘汰。
    level = rt_hw_interrupt_disable();

    for (index = 0U; index < WATCH_BLE_RESULT_CAPACITY; index++)
    {
        if (g_ble.results[index].request_id == request_id)
        {
            // 完整复制，包括状态、数据、时间及关联错误。
            *result = g_ble.results[index];

            status = RT_EOK;
            break;
        }
    }

    // 所有完成路径统一恢复进入前的中断状态。
    rt_hw_interrupt_enable(level);

    return status;
}

/*
 * 简介：保存控制事实、更新统计，并提醒worker处理。
 * 输入：event不可为空，仅在本次调用期间借用。
 * 返回值：无。
 * 调用位置：项目SDK事件回调、广播回调。
 * 说明：共享修改均在同一个短临界区内完成；
 *       不调用SDK，不等待worker，不直接修改work或published。
 */
void ble_service_note_control(const watch_ble_control_event_t *event)
{
    rt_base_t level;
    rt_bool_t changed = RT_FALSE;
    rt_bool_t fault_requested = RT_FALSE;
    watch_ble_error_t fault_error = {0};

    if (event == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();

    switch (event->kind)
    {
    case WATCH_BLE_CTRL_READY:
        g_ble.stats.ready_events++;
        #if WATCH_BLE_INIT_TEST_DROP_READY
            /*
            * SDK确实报告过READY，因此上面的接收计数照常增加。
            * 仅抑制项目接纳，不置ready、不制造fault、不直接改worker状态。
            *
            * 此处已经在短临界区内。
            * break只退出switch，继续执行函数末尾的中断恢复。
            * 不能直接return。
            */
            g_ble.init_ready_dropped++;
            break;
        #endif
        if (g_ble.facts.ready != 0U)
        {
            // READY已经锁存，不重复改变事实或触发注册。
            g_ble.stats.duplicate_ready_events++;
        }
        else
        {
            g_ble.facts.ready = 1U;
            changed = RT_TRUE;
        }
        break;

    case WATCH_BLE_CTRL_CONNECTED:
        g_ble.stats.connected_events++;

        if (event->conn_idx == WATCH_BLE_INVALID_CONN_IDX)
        {
            // 无效索引不能建立项目连接记录。
            fault_error.stage = WATCH_BLE_STAGE_NONE;
            fault_error.project_error = -RT_EINVAL;
            fault_requested = RT_TRUE;
            break;
        }

        if (g_ble.facts.connected != 0U)
        {
            /*
             * 当前只支持跟踪一个连接。
             * 即使索引相同，也不据此认定可以安全覆盖原连接。
             * 这里只锁存项目故障，没有向SDK请求断开空口连接。
             */
            fault_error.stage = WATCH_BLE_STAGE_NONE;
            fault_error.project_error = -RT_EBUSY;
            fault_requested = RT_TRUE;
            break;
        }

        // 新连接推进代际；0保留为尚无有效连接代际。
        g_ble.facts.conn_epoch++;
        if (g_ble.facts.conn_epoch == 0U)
        {
            g_ble.facts.conn_epoch = 1U;
        }

        g_ble.facts.connected = 1U;
        g_ble.facts.conn_idx = event->conn_idx;

        // 当前普通ATT通道从默认MTU开始，后续由MTU事件更新。
        g_ble.facts.mtu = 23U;

        g_ble.facts.interval = event->interval;
        g_ble.facts.latency = event->latency;
        g_ble.facts.supervision = event->supervision;
        g_ble.facts.peer_addr_type = event->peer_addr_type;
        memcpy(g_ble.facts.peer_addr,
               event->peer_addr,
               sizeof(g_ble.facts.peer_addr));
        g_ble.facts.role = event->role;

        /*
         * 不在此打开accept_writes。
         * 服务级准入由服务启动流程管理。
         * 广播标志仍由广播事件维护。
         */
        changed = RT_TRUE;
        break;

    case WATCH_BLE_CTRL_DISCONNECTED:
        g_ble.stats.disconnected_events++;

        if (g_ble.facts.connected != 0U &&
            g_ble.facts.conn_idx == event->conn_idx)
        {
            g_ble.facts.disconnect_reason = event->reason;

            // 立即使当前连接不再满足写入受理条件。
            g_ble.facts.connected = 0U;
            g_ble.facts.conn_idx = WATCH_BLE_INVALID_CONN_IDX;
            g_ble.facts.mtu = 0U;

            g_ble.facts.interval = 0U;
            g_ble.facts.latency = 0U;
            g_ble.facts.supervision = 0U;
            g_ble.facts.peer_addr_type = 0U;
            memset(g_ble.facts.peer_addr,
                   0,
                   sizeof(g_ble.facts.peer_addr));
            g_ble.facts.role = 0U;

            /*
             * 保留conn_epoch，不能重连后又从相同初值开始。
             * 不清READY，不关闭服务级accept_writes。
             * 不在回调中删除旧请求，交给worker判定终态。
             */
            changed = RT_TRUE;
        }
        break;

    case WATCH_BLE_CTRL_MTU:
        g_ble.stats.mtu_events++;

        if (g_ble.facts.connected != 0U &&
            g_ble.facts.conn_idx == event->conn_idx)
        {
            if (event->mtu < 23U)
            {
                // 本项目普通ATT通道不接受低于默认值的MTU事实。
                fault_error.stage = WATCH_BLE_STAGE_NONE;
                fault_error.project_error = -RT_EINVAL;
                fault_requested = RT_TRUE;
            }
            else if (g_ble.facts.mtu != event->mtu)
            {
                g_ble.facts.mtu = event->mtu;
                changed = RT_TRUE;
            }
        }
        break;

    case WATCH_BLE_CTRL_CONN_PARAM:
        if (g_ble.facts.connected != 0U &&
            g_ble.facts.conn_idx == event->conn_idx)
        {
            if (g_ble.facts.interval != event->interval ||
                g_ble.facts.latency != event->latency ||
                g_ble.facts.supervision != event->supervision)
            {
                // 保留SDK原始单位，显示时再换算。
                g_ble.facts.interval = event->interval;
                g_ble.facts.latency = event->latency;
                g_ble.facts.supervision = event->supervision;
                changed = RT_TRUE;
            }
        }
        break;

    case WATCH_BLE_CTRL_ADV_STARTED:
        g_ble.facts.adv_status = event->status;

        /*
         * 仅针对当前固定SDK广播启动结果：
         * status来自hl_err，HL_ERR_NO_ERROR为0。
         * 不能把这个判断泛化到所有SDK接口。
         */
        if (event->status == 0U)
        {
            g_ble.stats.adv_started_events++;
            g_ble.facts.advertising = 1U;
        }
        else
        {
            g_ble.stats.adv_start_failures++;
            g_ble.facts.advertising = 0U;

            fault_error.stage = WATCH_BLE_STAGE_ADV_START;
            fault_error.project_error = -RT_ERROR;
            fault_error.sdk_code_valid = 1U;
            fault_error.sdk_code = event->status;
            fault_requested = RT_TRUE;
        }

        changed = RT_TRUE;
        break;

    case WATCH_BLE_CTRL_ADV_STOPPED:
        g_ble.stats.adv_stopped_events++;
        g_ble.facts.advertising = 0U;
        g_ble.facts.adv_reason = event->reason;

        // 正常连接建立等过程也可能停止广播，不直接当成故障。
        changed = RT_TRUE;
        break;

    case WATCH_BLE_CTRL_FAULT:
        fault_error = event->error;

        // FAULT事件不能保留“项目处理成功”这一矛盾结果。
        if (fault_error.project_error == RT_EOK)
        {
            fault_error.project_error = -RT_ERROR;
        }

        fault_requested = RT_TRUE;
        break;

    default:
        // 未定义的项目事件类型不更新事实，也不访问不相关字段。
        break;
    }

    if (fault_requested != RT_FALSE)
    {
        // 保留首个故障，避免后续派生错误覆盖最初原因。
        if (g_ble.facts.fault == 0U)
        {
            g_ble.facts.fault = 1U;
            g_ble.facts.error = fault_error;
            changed = RT_TRUE;
        }

        // 故障锁存后立即禁止受理新的写入。
        if (g_ble.accept_writes != 0U)
        {
            g_ble.accept_writes = 0U;
            changed = RT_TRUE;
        }
    }

    if (changed != RT_FALSE)
    {
        // 更新序号不是SDK事件累计数，允许自然回绕。
        g_ble.facts.sequence++;
    }

    rt_hw_interrupt_enable(level);

    // 必须在退出项目临界区之后唤醒。
    if (changed != RT_FALSE)
    {
        ble_wake_worker(RT_TRUE);
    }
}

/*
 * 简介：校验、复制并受理一次最小测试写入。
 * 输入：input是回调期间有效的临时视图；
 *       request_id不可为空，失败时输出0。
 * 返回值：
 *   RT_EOK      已受理并入队；
 *   -RT_EINVAL  输入非法；
 *   -RT_EBUSY   当前资源或连接状态不允许；
 *   -RT_EFULL   队列或结果槽没有可用容量；
 *   -RT_ERROR   内部不变量异常。
 * 调用位置：ble_port_set_cb。
 * 说明：所有共享提交在同一个有界短临界区内完成；
 *       不保存SDK数据指针，不等待worker，不调用SDK。
 */
rt_err_t ble_service_receive_write( const watch_ble_write_input_t *input, uint32_t *request_id)
{
    watch_ble_write_result_t new_result = {0};
    rt_base_t level;
    rt_err_t status = -RT_ERROR;
    uint32_t candidate;
    uint32_t attempt;
    uint32_t index;
    rt_bool_t collision;
    rt_bool_t id_found = RT_FALSE;
    int slot;

    // 失败时不留下一个看似已受理的请求编号。
    if (request_id != RT_NULL)
    {
        *request_id = 0U;
    }

    level = rt_hw_interrupt_disable();

    // 每次进入本接口只计一次，包括非法输入。
    g_ble.stats.write_calls++;

    /*
     * C的||短路求值保证：
     * input为空时，不会继续解引用其字段。
     */
    if (request_id == RT_NULL || input == RT_NULL || input->attribute_valid == 0U || input->offset != 0U ||
        input->length == 0U || input->length > WATCH_BLE_PROBE_MAX_LEN || input->data == RT_NULL)
    {
        g_ble.stats.write_rejected_invalid++;
        status = -RT_EINVAL;
        goto out;
    }

    /*
     * 使用实时控制事实，不使用可能滞后的published
     * accept_writes只是服务级总开关，不能代替连接检查。
     */
    if (g_ble.resources_ready == 0U || g_ble.accept_writes == 0U || g_ble.facts.fault != 0U ||
        g_ble.facts.connected == 0U || g_ble.facts.conn_idx == WATCH_BLE_INVALID_CONN_IDX ||
        g_ble.facts.conn_epoch == 0U || input->conn_idx != g_ble.facts.conn_idx)
    {
        g_ble.stats.write_rejected_state++;
        status = -RT_EBUSY;
        goto out;
    }

    // 检查环形队列及当前排队统计的基本不变量。
    if (g_ble.rx_head >= WATCH_BLE_RX_QUEUE_CAPACITY || g_ble.rx_tail >= WATCH_BLE_RX_QUEUE_CAPACITY ||
        g_ble.rx_count > WATCH_BLE_RX_QUEUE_CAPACITY || g_ble.stats.write_queued != g_ble.rx_count)
    {
        g_ble.stats.write_rejected_internal++;
        status = -RT_ERROR;
        goto out;
    }

    if (g_ble.rx_count == WATCH_BLE_RX_QUEUE_CAPACITY)
    {
        g_ble.stats.write_rejected_full++;
        status = -RT_EFULL;
        goto out;
    }

    /*
     * next_request_id保存最近一次成功分配的编号。
     * 从下一个候选开始，跳过0，并避开所有仍保留的记录。
     *
     * 最多有CAPACITY个保留ID，因此检查CAPACITY+1个 不同的非0候选，就应能找到一个可用ID。
     */
    candidate = g_ble.next_request_id;

    for (attempt = 0U; attempt < WATCH_BLE_RESULT_CAPACITY + 1U; attempt++)
    {
        candidate++;
        if (candidate == 0U)
        {
            candidate = 1U;
        }

        // 检查所有保留记录，避免与仍在使用的ID碰撞
        collision = RT_FALSE;

        for (index = 0U; index < WATCH_BLE_RESULT_CAPACITY; index++)
        {
            if (g_ble.results[index].request_id == candidate)
            {
                collision = RT_TRUE;
                break;
            }
        }

        if (collision == RT_FALSE)
        {
            id_found = RT_TRUE;
            break;
        }
    }

    // 如果所有CAPACITY+1个候选都碰撞，说明结果槽已满。
    if (id_found == RT_FALSE)
    {
        g_ble.stats.write_rejected_internal++;
        status = -RT_ERROR;
        goto out;
    }

    // 调用者已经持有临界区；此函数只选位置，不覆盖记录。
    slot = ble_reserve_result_locked();

    if (slot < 0)
    {
        g_ble.stats.write_rejected_full++;
        status = -RT_EFULL;
        goto out;
    }

    /*
     * 所有可失败检查已经完成。
     * 从这里开始，在同一临界区内完成整个受理提交。
     */
    new_result.request_id = candidate;
    new_result.conn_epoch = g_ble.facts.conn_epoch;
    new_result.conn_idx = g_ble.facts.conn_idx;
    new_result.state = WATCH_BLE_WRITE_PENDING;
    new_result.length = input->length;

    // 作为受理提交附近的时间基准，后续用于等待及终态耗时统计。
    new_result.received_tick = rt_tick_get();

    memcpy(new_result.data, input->data, input->length);

    // 完整替换空槽或允许淘汰的终态槽。
    g_ble.results[slot] = new_result;

    // 队列只保存请求ID。
    g_ble.rx_ids[g_ble.rx_tail] = candidate;
    g_ble.rx_tail = (uint16_t)(((uint32_t)g_ble.rx_tail + 1U) % WATCH_BLE_RX_QUEUE_CAPACITY);
    g_ble.rx_count++;

    // 同步提交累计计数、当前量和编号。
    g_ble.stats.write_accepted++;
    g_ble.stats.write_queued = g_ble.rx_count;
    g_ble.stats.last_accepted_id = candidate;

    if (g_ble.rx_count > g_ble.stats.rx_queue_high_water)
    {
        g_ble.stats.rx_queue_high_water = g_ble.rx_count;
    }

    g_ble.next_request_id = candidate;
    *request_id = candidate;
    status = RT_EOK;

out:
    rt_hw_interrupt_enable(level);

    if (status == RT_EOK)
    {
        /*
         * 已经受理，唤醒失败只登记统计。
         * 不能撤销请求，也不能改为返回“未受理”。
         */
        ble_wake_worker(RT_FALSE);
    }

    return status;
}

/*
 * 简介：登记GET回调次数，并更新各类回调的最大软件耗时。
 * 输入：kind为有效回调类别；
 *       start_tick为进入该回调时记录的单调tick。
 * 返回值：无；非法类别直接忽略。
 * 调用位置：各SDK适配回调结束前，每次回调调用一次。
 * 说明：SET次数由receive_write统一统计，本函数不重复增加。
 */
void ble_service_note_callback(watch_ble_callback_kind_t kind,rt_tick_t start_tick)
{
    rt_tick_t elapsed;
    rt_base_t level;

    // 拒绝COUNT及越界值；无符号转换也能拒绝错误传入的负值。
    if ((rt_uint32_t)kind >= (rt_uint32_t)WATCH_BLE_CALLBACK_COUNT)
    {
        return;
    }

    // 使用单调tick的无符号差值，允许跨一次计数边界。
    // 前提是实际测量时长小于一个完整tick计数周期。
    elapsed = (rt_tick_t)(rt_tick_get() - start_tick);

    // 与其他统计更新及查询使用同一套短临界区保护。
    level = rt_hw_interrupt_disable();

    if (kind == WATCH_BLE_CALLBACK_GET)
    {
        // 统计进入GET回调的次数，不仅统计成功读取。
        g_ble.stats.get_calls++;
    }

    // 记录所有有效回调类别中的最大耗时。
    if (elapsed > g_ble.stats.max_callback_ticks)
    {
        g_ble.stats.max_callback_ticks = elapsed;
    }

    rt_hw_interrupt_enable(level);
}
/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：执行唯一BLE业务循环。
 * 输入：parameter暂不使用。
 * 返回值：无，正常情况下持续运行。
 * 调用位置：由ble_service_init创建并启动的RT线程执行。
 * 说明：
 *   仅调用一次SDK启用；
 *   READY和控制事实通过回调保存；
 *   每轮有界消费请求；
 *   不持有项目临界区调用port或等待事件。
 */
static void ble_worker_entry(void *parameter)
{
    watch_ble_error_t error = {0};
    rt_event_t event;
    rt_base_t level;
    rt_err_t result;
    rt_tick_t poll_ticks;
    rt_tick_t ready_timeout_ticks;
    rt_tick_t ready_start_tick = 0U;
    rt_uint32_t received;
    uint32_t processed;
    uint8_t resources_ready;

    rt_bool_t waiting_ready = RT_FALSE;
    rt_bool_t ready_expired;
    rt_bool_t pending;
    rt_bool_t queue_broken = RT_FALSE;
    rt_bool_t event_wait_broken = RT_FALSE;

    rt_tick_t test_now;    // 本轮检查测试配置时的单调tick。
    rt_bool_t rx_paused;  // 本轮是否仍暂停领取RX请求。

    (void)parameter;

    poll_ticks = rt_tick_from_millisecond((rt_int32_t)BLE_WORKER_POLL_MS);
    ready_timeout_ticks = rt_tick_from_millisecond((rt_int32_t)WATCH_BLE_READY_TIMEOUT_MS);

    // 防止换算结果为0而形成非预期忙轮询。
    if (poll_ticks == 0U)
    {
        poll_ticks = 1U;
    }

    if (ready_timeout_ticks == 0U)
    {
        ready_timeout_ticks = 1U;
    }

    /*
     * 初始化函数必须在线程启动前建立这些资源。
     * 运行期间不能随意删除event，因此worker可以保存句柄。
     */
    level = rt_hw_interrupt_disable();

    event = g_ble.event;
    resources_ready = g_ble.resources_ready;

    rt_hw_interrupt_enable(level);

    if (resources_ready == 0U || event == RT_NULL)
    {
        error = (watch_ble_error_t)
        {
            .stage = WATCH_BLE_STAGE_RESOURCE_INIT,
            .project_error = -RT_ERROR
        };

        // 不再使用不满足启动契约的事件等待路径。
        event_wait_broken = RT_TRUE;
        ble_worker_enter_fault(&error);
    }
    else
    {
        ble_set_phase(WATCH_BLE_STATE_STARTING,WATCH_BLE_STAGE_STACK_ENABLE);
        ble_publish();

        level = rt_hw_interrupt_disable();

        g_ble.stats.enable_calls++;

        rt_hw_interrupt_enable(level);

        // 唯一一次启用调用，不持有项目临界区。
        result = ble_port_enable_once(&error);

        if (result != RT_EOK)
        {
            if (error.project_error == RT_EOK)
            {
                error.project_error = result;
            }

            ble_worker_enter_fault(&error);
        }
        else
        {
            ble_set_phase(WATCH_BLE_STATE_WAIT_READY, WATCH_BLE_STAGE_WAIT_READY);

            // READY观察预算从进入WAIT_READY开始计算。
            ready_start_tick = g_ble.work.state_enter_tick;
            waiting_ready = RT_TRUE;

            /*
             * READY或FAULT可能在enable调用期间就已经到达。
             * 不清facts，立即应用已有事实。
             */
            ble_apply_facts();
            ble_publish();
        }
    }

    for (;;)
    {
        // 先处理控制事实，再决定是否启动服务或消费请求。
        ble_apply_facts();

        if (g_ble.work.stack_ready != 0U ||g_ble.work.state == WATCH_BLE_STATE_FAULT)
        {
            waiting_ready = RT_FALSE;
        }

        /*
         * READY超时：在最终判定前再次检查实时事实
         * 避免旧的工作副本造成误判。
         */
        if (waiting_ready != RT_FALSE &&
            (rt_tick_t)(rt_tick_get() - ready_start_tick) >=
            ready_timeout_ticks)
        {
            ready_expired = RT_FALSE;

            level = rt_hw_interrupt_disable();

            if (g_ble.facts.ready == 0U &&g_ble.facts.fault == 0U)
            {
                g_ble.accept_writes = 0U;
                ready_expired = RT_TRUE;
            }

            rt_hw_interrupt_enable(level);

            waiting_ready = RT_FALSE;

            if (ready_expired != RT_FALSE)
            {
                /*
                * 记录实际经过时间，不把配置的10000ms直接当成测量结果。
                * ready_start_tick属于worker，诊断字段由短临界区保护。
                */
                level = rt_hw_interrupt_disable();

                g_ble.init_ready_timeout_elapsed_ticks = (rt_tick_t)(rt_tick_get() - ready_start_tick);

                rt_hw_interrupt_enable(level);
                error = (watch_ble_error_t)
                {
                    .stage = WATCH_BLE_STAGE_WAIT_READY,
                    .project_error = -RT_ETIMEOUT
                };

                ble_worker_enter_fault(&error);
            }
            else
            {
                // READY或FAULT已经到达，使用真实事实继续判断。
                ble_apply_facts();
            }
        }

        // READY后仅尝试一次注册和首次广播启动。
        if (g_ble.work.state != WATCH_BLE_STATE_FAULT &&
            g_ble.work.stack_ready != 0U &&
            g_ble.registration_attempted == 0U)
        {
            result = ble_start_services();

            /*
             * 正常失败路径由ble_start_services保存完整错误。
             * 若它返回错误但没有进入FAULT，按项目契约异常处理。
             */
            if (result != RT_EOK && g_ble.work.state != WATCH_BLE_STATE_FAULT)
            {
                error = (watch_ble_error_t)
                {
                    .stage = WATCH_BLE_STAGE_SERVICE_REGISTER,
                    .project_error = result
                };

                ble_worker_enter_fault(&error);
            }
        }

        /*
         * 每轮最多处理队列容量数量的请求。
         * 普通FAULT下仍允许给已受理请求提交失败/丢弃终态。
         * 队列结构异常后则停止消费，保留现场。
         */
        if (queue_broken == RT_FALSE)
        {
            for (processed = 0U; processed < WATCH_BLE_RX_QUEUE_CAPACITY; processed++)
            {
                ble_apply_facts();

                result = ble_process_next();

                if (result == -RT_EEMPTY || result == -RT_EBUSY)
                {
                    /*
                    * EEMPTY：暂时没有请求。
                    * EBUSY ：测试暂停，本轮不再领取。
                    *
                    * 两者都不表示队列结构损坏。
                    */
                    break;
                }

                if (result != RT_EOK)
                {
                    queue_broken = RT_TRUE;

                    error = (watch_ble_error_t)
                    {
                        .stage = WATCH_BLE_STAGE_PROBE_PROCESS,
                        .project_error = result
                    };

                    // 不覆盖process_next已经记录的首个FAULT。
                    ble_worker_enter_fault(&error);
                    break;
                }
            }
        }

        ble_apply_facts();
        ble_publish();

        level = rt_hw_interrupt_disable();

        test_now = rt_tick_get();

        ble_test_update_locked(test_now,(g_ble.work.state == WATCH_BLE_STATE_FAULT)
                                 ? RT_TRUE : RT_FALSE);

        pending = (g_ble.rx_count != 0U) ? RT_TRUE : RT_FALSE;
        rx_paused = ble_test_rx_paused_locked(test_now);

        rt_hw_interrupt_enable(level);

        if (queue_broken == RT_FALSE &&
            pending != RT_FALSE &&
            rx_paused == RT_FALSE)
        {
            /*
            * 有请求且允许消费，短暂让出后继续处理，
            * 不额外等待完整50ms。
            */
            rt_thread_delay(1U);
            continue;
        }

        if (event_wait_broken != RT_FALSE)
        {
            /*
             * 事件等待路径异常后，保留周期检查和诊断发布。
             * 不对同一个异常等待路径无限立即重试。
             */
            rt_thread_delay(poll_ticks);
            continue;
        }

        received = 0U;

        result = rt_event_recv(event, BLE_WAKE_CHANGED,
            RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
            (rt_int32_t)poll_ticks,
            &received);

        if (result == RT_EOK || result == -RT_ETIMEOUT)
        {
            // 有提醒或兜底超时，都回到循环重新检查事实和队列。
            continue;
        }

        if (result == -RT_EINTR)
        {
            // 被中断的等待不直接当作BLE故障，短暂让出后重查。
            rt_thread_delay(1U);
            continue;
        }

        event_wait_broken = RT_TRUE;

        error = (watch_ble_error_t)
        {
            .stage = WATCH_BLE_STAGE_RESOURCE_INIT,
            .project_error = result
        };

        ble_worker_enter_fault(&error);
    }
}

/*
 * 简介：提醒worker检查控制事实和写入队列。
 * 输入：control非0表示控制事实唤醒；为0表示写入队列唤醒。
 * 返回值：无。
 * 调用位置：控制事实保存完成，或写入请求提交完成之后。
 * 说明：调用者不得持有项目临界区。
 *       唤醒失败只登记统计，不撤销事实或已受理请求。
 */
static void ble_wake_worker(rt_bool_t control)
{
    rt_event_t event;
    rt_err_t result = -RT_ERROR;
    rt_base_t level;
    rt_tick_t now;
    rt_bool_t suppressed;

    // 短临界区内取得事件句柄，随后退出临界区再调用RT接口。
    level = rt_hw_interrupt_disable();

    now = rt_tick_get();

    event = g_ble.event;
    // 清理失效配置，并在有效时原子消耗一次抑制额度。
    suppressed = ble_test_suppress_wake_locked(control, now);

    rt_hw_interrupt_enable(level);

    if (suppressed != RT_FALSE)
    {
        /*
         * 主动测试跳过，没有执行rt_event_send。
         * 对应suppressed计数已由辅助函数增加。
         * 不能再增加真实唤醒失败计数。
         */
        return;
    }

    if (event != RT_NULL)
    {
        // 事件位只表示“需要检查”，不携带请求ID或控制事件内容。
        result = rt_event_send(event, BLE_WAKE_CHANGED);
    }

    if (result == RT_EOK)
    {
        return;
    }

    // 句柄尚不可用或发送失败，都按本次唤醒失败登记。
    // 不在这里删除队列数据、回收结果槽或清除控制事实。
    level = rt_hw_interrupt_disable();

    if (control != RT_FALSE)
    {
        g_ble.stats.control_wake_failures++;
    }
    else
    {
        g_ble.rx_wake_failures++;
    }

    rt_hw_interrupt_enable(level);
}

/*
 * 简介：更新worker当前状态和阶段。
 * 输入：state、stage为调用者已经判定的目标状态与阶段。
 * 返回值：无。
 * 调用位置：worker处理启动、控制事实和服务注册等流程时。
 * 说明：worker独占；本函数不调用SDK，也不自动发布快照。
 */
static void ble_set_phase(watch_ble_state_t state, watch_ble_stage_t stage)
{
    rt_tick_t now;

    // 没有实际变化时，不重置进入时间，也不增加进展次数。
    if (g_ble.work.state == state && g_ble.work.stage == stage)
    {
        return;
    }

    now = rt_tick_get();

    // 维护状态、阶段和进入时间。
    g_ble.work.state = state;
    g_ble.work.stage = stage;
    g_ble.work.state_enter_tick = now;

    // 初始状态和故障状态不作为有效业务进展。
    // 其余真实、合法的阶段变更记录为一次流程推进。
    if (state != WATCH_BLE_STATE_BOOT && state != WATCH_BLE_STATE_FAULT)
    {
        g_ble.work.progress_seq++;
        g_ble.work.last_progress_tick = now;
    }
}

/*
 * 简介：发布worker已经整理完成的完整业务快照。
 * 输入：无。
 * 返回值：无。
 * 调用位置：worker完成状态整理后，以及可能等待SDK的操作之前。
 * 说明：只有发布副本的复制需要短临界区保护。
 *       发布本身不代表业务产生有效进展。
 */
static void ble_publish(void)
{
    rt_base_t level;

    // worker独占工作副本，发布序号在这里统一推进。
    g_ble.work.publish_seq++;

    // 与查询函数使用同一套保护，避免读到复制一半的快照。
    level = rt_hw_interrupt_disable();

    g_ble.published = g_ble.work;

    rt_hw_interrupt_enable(level);
}

/*
 * 简介：将回调保存的控制事实同步到worker工作副本。
 * 输入：无。
 * 返回值：无。
 * 调用位置：BLE worker循环中，以及需要重新关注控制事实时。
 * 说明：先短临界区复制，退出后解释；
 *       不调用SDK，不等待，不直接发布快照。
 */
static void ble_apply_facts(void)
{
    ble_control_facts_t facts;
    uint8_t resources_ready;
    rt_base_t level;
    rt_bool_t observation_changed;
    uint32_t progress_before;

    // 一次取得事实副本，后续不再零散读取共享facts。
    level = rt_hw_interrupt_disable();
    /*
    * worker周期维护测试配置。
    * 回调FAULT由辅助函数检查facts.fault；
    * worker自身FAULT通过force_off传入。
    */
    ble_test_update_locked( rt_tick_get(), (g_ble.work.state == WATCH_BLE_STATE_FAULT)
                             ? RT_TRUE : RT_FALSE);

    facts = g_ble.facts;
    resources_ready = g_ble.resources_ready;

    /*
     * FAULT可能来自回调，也可能由worker自己的启动流程产生。
     * 两种情况都禁止新写入。
     */
    if (facts.fault != 0U || g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        g_ble.accept_writes = 0U;
    }

    rt_hw_interrupt_enable(level);

    /*
     * work由worker独占。
     * 先比较旧副本，识别与快照相关的有效事实变化。
     * 不因重复复制或空循环而记录进展。
     */
    observation_changed =(g_ble.work.stack_ready != facts.ready ||
                          g_ble.work.advertising != facts.advertising ||
                          g_ble.work.connected != facts.connected ||
                          g_ble.work.conn_epoch != facts.conn_epoch ||
                         (facts.connected != 0U &&
                         (g_ble.work.conn_idx != facts.conn_idx || g_ble.work.mtu != facts.mtu)))
                         ? RT_TRUE : RT_FALSE;

    progress_before = g_ble.work.progress_seq;

    // READY、广播和连接信息均来自同一份事实副本。
    g_ble.work.resource_ready = resources_ready;
    g_ble.work.stack_ready = facts.ready;
    g_ble.work.advertising = facts.advertising;
    g_ble.work.connected = facts.connected;

    // 断连时保留最近连接代际，不能重新清零。
    g_ble.work.conn_epoch = facts.conn_epoch;

    if (facts.connected != 0U)
    {
        g_ble.work.conn_idx = facts.conn_idx;
        g_ble.work.mtu = facts.mtu;
    }
    else
    {
        g_ble.work.conn_idx = WATCH_BLE_INVALID_CONN_IDX;
        g_ble.work.mtu = 0U;
    }

    /*
     * 已进入的worker FAULT不能被后续正常事件自动解除。
     * 上面的实际READY、连接等字段仍然更新，保留真实观察结果。
     * 同时保留原来的故障阶段、错误和进入时间。
     */
    if (g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        return;
    }

    // 将首次观察到的锁存故障应用到worker状态。
    if (facts.fault != 0U)
    {
        g_ble.work.last_error = facts.error;

        ble_set_phase(WATCH_BLE_STATE_FAULT, facts.error.stage);

        // 故障不计为健康业务进展。
        return;
    }

    if (facts.connected != 0U)
    {
        // 连接优先，迟到的广播停止事件不能覆盖CONNECTED。
        ble_set_phase(WATCH_BLE_STATE_CONNECTED, WATCH_BLE_STAGE_NONE);
    }
    else if (facts.advertising != 0U)
    {
        // 只有无连接且广播成功事实有效时，才进入ADVERTISING。
        ble_set_phase(WATCH_BLE_STATE_ADVERTISING, WATCH_BLE_STAGE_NONE);
    }
    else if (g_ble.work.state == WATCH_BLE_STATE_CONNECTED ||
             g_ble.work.state == WATCH_BLE_STATE_ADVERTISING)
    {
        /*
         * 已离开连接或广播状态，尚未观察到广播恢复。
         * 当前设计由SDK广播helper负责恢复，这里只记录等待。
         */
        ble_set_phase(WATCH_BLE_STATE_ADV_STARTING, WATCH_BLE_STAGE_ADV_START);
    }

    /*
     * 启动、WAIT_READY、REGISTERING等阶段由worker流程推进。
     * 没有新连接或广播事实时，不在这里随意改写这些阶段。
     *
     * 如果事实发生变化，但set_phase没有记录进展，
     * 在这里补记一次。例如：
     *   仍为CONNECTED，但连接代际或MTU已经变化。
     */
    if (observation_changed != RT_FALSE && g_ble.work.progress_seq == progress_before)
    {
        g_ble.work.progress_seq++;
        g_ble.work.last_progress_tick = rt_tick_get();
    }
}

/*
 * 简介：READY后编排一次服务注册、身份核对和广播启动。
 * 输入：无。
 * 返回值：
 *   RT_EOK      本阶段请求已按约定提交，不代表广播已经成功；
 *   -RT_EBUSY   前置条件不足，或已经尝试过本流程；
 *   其他错误    启动失败，已进入或保持FAULT。
 * 调用位置：唯一BLE worker。
 * 说明：不在临界区调用port；不自动重试，不清空SDK事件事实。
 */
static rt_err_t ble_start_services(void)
{
    watch_ble_error_t error = {0};
    uint8_t identity[6] = {0};
    rt_base_t level;
    rt_err_t result = -RT_ERROR;

    // 先同步已经到达的READY或FAULT等事实。
    ble_apply_facts();

    if (g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        goto failed;
    }

    // worker独占该标志，重复READY不能触发重复注册。
    if (g_ble.registration_attempted != 0U)
    {
        return -RT_EBUSY;
    }

    level = rt_hw_interrupt_disable();

    // 再检查一次实时FAULT，覆盖刚才复制事实之后到达的事件。
    if (g_ble.facts.fault != 0U)
    {
        rt_hw_interrupt_enable(level);
        goto failed;
    }

    if (g_ble.resources_ready == 0U || g_ble.facts.ready == 0U)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    // 先认领本次启动流程；失败后也不盲目重新注册。
    g_ble.registration_attempted = 1U;
    g_ble.accept_writes = 0U;

    rt_hw_interrupt_enable(level);

    /*
     * 第一步：注册最小服务。
     * 调用可能等待，所以必须先发布当前阶段。
     */
    g_ble.work.service_handle_available = 0U;
    g_ble.work.identity_addr_valid = 0U;

    ble_set_phase(WATCH_BLE_STATE_REGISTERING, WATCH_BLE_STAGE_SERVICE_REGISTER);
    ble_publish();

    result = ble_port_register_probe(&error);
    if (result != RT_EOK)
    {
        goto failed;
    }

    // 只表示取得句柄并绑定回调，不宣称手机已确认服务可用。
    g_ble.work.service_handle_available = 1U;

    // 注册等待期间可能收到FAULT，继续下一步前先应用。
    ble_apply_facts();

    if (g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        goto failed;
    }

    /*
     * 第二步：读取并核对身份地址。
     * 当前没有专用身份读取stage，用NONE表示；
     * 具体调用位置由port诊断的API_ADDRESS记录。
     */
    ble_set_phase(WATCH_BLE_STATE_REGISTERING,WATCH_BLE_STAGE_NONE);
    ble_publish();

    result = ble_port_read_identity(identity, &error);
    if (result != RT_EOK)
    {
        goto failed;
    }

    memcpy(g_ble.work.identity_addr,identity,sizeof(g_ble.work.identity_addr));
    g_ble.work.identity_addr_valid = 1U;

    ble_apply_facts();

    if (g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        goto failed;
    }

    /*
     * 固定SDK中GAPM_STATIC_ADDR的原始值为0。
     * port使用该配置；这里仅记录诊断值，不控制SDK地址策略。
     */
    g_ble.work.own_addr_type = 0U;

    /*
     * 第三步：提交广播启动。
     * 此时不设置work.advertising，等待异步成功事实。
     */
    ble_set_phase(WATCH_BLE_STATE_ADV_STARTING, WATCH_BLE_STAGE_ADV_START);
    ble_publish();

    /*
     * 服务和身份准备完成，在提交广播前开放服务级准入。
     * receive_write仍须检查实时连接、代际和容量。
     */
    level = rt_hw_interrupt_disable();

    if (g_ble.resources_ready == 0U || g_ble.facts.ready == 0U ||
        g_ble.facts.fault != 0U || g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        rt_hw_interrupt_enable(level);

        // 本次没有调用广播接口，不能沿用上次SDK读取的状态码。
        memset(&error, 0, sizeof(error));
        error.stage = WATCH_BLE_STAGE_ADV_START;
        error.project_error = -RT_EBUSY;
        result = -RT_EBUSY;
        goto failed;
    }

    g_ble.accept_writes = 1U;

    rt_hw_interrupt_enable(level);

    result = ble_port_start_advertising(&error);
    if (result != RT_EOK)
    {
        goto failed;
    }

    /*
     * 调用期间可能已经收到广播成功、连接或FAULT。
     * 应用真实事实，不能无条件重新设置ADV_STARTING，
     * 更不能在这里再次无条件打开accept_writes。
     */
    ble_apply_facts();

    if (g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        goto failed;
    }

    ble_publish();
    return RT_EOK;

failed:
    // 无论失败来自port还是异步回调，都先关闭新写入。
    level = rt_hw_interrupt_disable();

    g_ble.accept_writes = 0U;

    rt_hw_interrupt_enable(level);

    // 优先接纳已锁存的回调故障，保留已经进入的FAULT。
    ble_apply_facts();

    if (g_ble.work.state != WATCH_BLE_STATE_FAULT)
    {
        if (error.project_error == RT_EOK)
        {
            error.project_error =
                (result != RT_EOK) ? result : -RT_ERROR;
        }

        g_ble.work.last_error = error;

        ble_set_phase(
            WATCH_BLE_STATE_FAULT,
            error.stage
        );
    }

    ble_publish();

    result = g_ble.work.last_error.project_error;
    return (result != RT_EOK) ? result : -RT_ERROR;
}

/*
 * 简介：领取并完成一个最小测试请求。
 * 输入：无。
 * 返回值：
 *   RT_EOK      已提交一个请求的终态，不等于该请求成功；
 *   -RT_EEMPTY  当前队列为空；
 *   -RT_ERROR   内部不变量异常，已禁止新写入并进入FAULT。
 *   -RT_EBUSY   测试暂停有效，本次未领取请求；
 * 调用位置：唯一BLE worker。
 * 说明：领取和终态提交各使用一个短临界区；
 *       中间处理使用局部副本，不访问RTC、UI或Flash。
 */
static rt_err_t ble_process_next(void)
{
    watch_ble_write_result_t record = {0};
    watch_ble_error_t internal_error = {0};
    rt_base_t level;
    rt_tick_t now;
    rt_tick_t elapsed;
    rt_err_t process_error = RT_EOK;
    rt_bool_t progress_allowed;
    uint32_t request_id;
    uint32_t index;
    int slot = -1;

    /*
     * 第一阶段：查找记录并领取请求。
     * 所有失败检查先于出队，避免取出ID后找不到对应数据。
     */
    level = rt_hw_interrupt_disable();

    if (g_ble.rx_head >= WATCH_BLE_RX_QUEUE_CAPACITY ||
        g_ble.rx_tail >= WATCH_BLE_RX_QUEUE_CAPACITY ||
        g_ble.rx_count > WATCH_BLE_RX_QUEUE_CAPACITY ||
        g_ble.stats.write_queued != g_ble.rx_count ||
        g_ble.stats.write_processing != 0U)
    {
        goto fault_locked;
    }

    if (g_ble.rx_count == 0U)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EEMPTY;
    }

    // 先查看队首ID，验证对应记录后才真正出队。
    request_id = g_ble.rx_ids[g_ble.rx_head];
    /*
    * 暂停只阻止领取新请求。
    * 到这里尚未修改队首、queued或processing。
    *
    * 若已进入真实FAULT，则取消测试，让已受理请求能够
    * 按原有逻辑进入FAILED或DISCARDED终态。
    */
    now = rt_tick_get();

    ble_test_update_locked(now, (g_ble.work.state == WATCH_BLE_STATE_FAULT)? RT_TRUE : RT_FALSE);

    if (ble_test_rx_paused_locked(now) != RT_FALSE)
    {
        rt_hw_interrupt_enable(level);

        // 正常测试暂停，不属于队列损坏或BLE故障。
        return -RT_EBUSY;
    }

    if (request_id == 0U)
    {
        goto fault_locked;
    }

    for (index = 0U; index < WATCH_BLE_RESULT_CAPACITY; index++)
    {
        if (g_ble.results[index].request_id == request_id)
        {
            slot = (int)index;
            break;
        }
    }

    if (slot < 0 || g_ble.results[slot].state != WATCH_BLE_WRITE_PENDING)
    {
        goto fault_locked;
    }

    // 复制完整请求；原槽继续保持PENDING，不能被回收。
    record = g_ble.results[slot];

    now = rt_tick_get();
    elapsed = (rt_tick_t)(now - record.received_tick);

    if (elapsed > g_ble.stats.max_queue_wait_ticks)
    {
        g_ble.stats.max_queue_wait_ticks = elapsed;
    }

    // 领取队首请求。
    g_ble.rx_ids[g_ble.rx_head] = 0U;
    g_ble.rx_head =(uint16_t)(((uint32_t)g_ble.rx_head + 1U) % WATCH_BLE_RX_QUEUE_CAPACITY);
    g_ble.rx_count--;

    // queued -> processing在同一个保护窗口提交。
    g_ble.stats.write_queued = g_ble.rx_count;
    g_ble.stats.write_processing++;

    rt_hw_interrupt_enable(level);

    /*
     * 第二阶段：在临界区外处理局部副本。
     *
     * 任务05只验证有界二进制载荷已被业务接收，
     * 不解释为字符串，也不执行产品业务操作。
     */
    memset(&record.error, 0, sizeof(record.error));

    if (record.length == 0U || record.length > WATCH_BLE_PROBE_MAX_LEN)
    {
        // 正常受理路径不会产生这种记录，保留防御性失败判断。
        process_error = -RT_EINVAL;
    }

    /*
     * 第三阶段：重新检查实时连接并提交唯一终态。
     * 不能根据领取时的连接状态直接判定成功。
     */
    level = rt_hw_interrupt_disable();

    if (g_ble.results[slot].request_id != request_id ||
        g_ble.results[slot].state != WATCH_BLE_WRITE_PENDING ||
        g_ble.results[slot].conn_idx != record.conn_idx ||
        g_ble.results[slot].conn_epoch != record.conn_epoch ||
        g_ble.stats.write_processing != 1U ||
        g_ble.rx_count > WATCH_BLE_RX_QUEUE_CAPACITY ||
        g_ble.stats.write_queued != g_ble.rx_count)
    {
        goto fault_locked;
    }

    if (g_ble.facts.connected == 0U ||
        g_ble.facts.conn_idx != record.conn_idx ||
        g_ble.facts.conn_epoch != record.conn_epoch)
    {
        // 已断连或已经换成新连接，旧请求不能记为新连接的成功。
        record.state = WATCH_BLE_WRITE_DISCARDED;
        record.error.stage = WATCH_BLE_STAGE_PROBE_PROCESS;
        record.error.project_error = -RT_EBUSY;
    }
    else if (g_ble.facts.fault != 0U || g_ble.work.state == WATCH_BLE_STATE_FAULT)
    {
        // 连接可能仍在，但项目故障已经不允许正常完成业务。
        record.state = WATCH_BLE_WRITE_FAILED;

        if (g_ble.facts.fault != 0U)
        {
            record.error = g_ble.facts.error;
        }
        else
        {
            record.error = g_ble.work.last_error;
        }

        if (record.error.project_error == RT_EOK)
        {
            record.error.project_error = -RT_ERROR;
        }
    }
    else if (process_error != RT_EOK || g_ble.resources_ready == 0U || g_ble.accept_writes == 0U)
    {
        record.state = WATCH_BLE_WRITE_FAILED;
        record.error.stage = WATCH_BLE_STAGE_PROBE_PROCESS;
        record.error.project_error = (process_error != RT_EOK) ? process_error : -RT_EBUSY;
    }
    else
    {
        // 本任务的最小接收检查完成。
        record.state = WATCH_BLE_WRITE_SUCCEEDED;
    }

    now = rt_tick_get();
    record.completed_tick = now;

    // 原槽从PENDING变为终态，之后才允许被轮转淘汰。
    g_ble.results[slot] = record;

    g_ble.stats.write_processing--;

    switch (record.state)
    {
        case WATCH_BLE_WRITE_SUCCEEDED:
            g_ble.stats.write_succeeded++;
            break;

        case WATCH_BLE_WRITE_FAILED:
            g_ble.stats.write_failed++;
            break;

        case WATCH_BLE_WRITE_DISCARDED:
            g_ble.stats.write_discarded++;
            break;

        default:
            // 上面的分支已经保证这里只会出现三个终态。
            break;
    }

    g_ble.stats.last_completed_id = request_id;

    // 口径：受理记录的时间基准到终态提交，包含排队等待。
    elapsed = (rt_tick_t)(now - record.received_tick);
    if (elapsed > g_ble.stats.max_process_ticks)
    {
        g_ble.stats.max_process_ticks = elapsed;
    }

    // FAULT期间的排队清理，不作为健康业务进展。
    progress_allowed = (g_ble.facts.fault == 0U && g_ble.work.state != WATCH_BLE_STATE_FAULT) ? RT_TRUE : RT_FALSE;

    rt_hw_interrupt_enable(level);

    // work由worker独占，在临界区外更新。
    if (progress_allowed != RT_FALSE)
    {
        g_ble.work.progress_seq++;
        g_ble.work.last_progress_tick = now;
    }

    return RT_EOK;

fault_locked:
    /*
     * 所有跳入此处的路径都持有当前临界区。
     * 不伪造终态、不重置队列，也不强行修复计数。
     */
    g_ble.accept_writes = 0U;

    if (g_ble.facts.fault != 0U)
    {
        internal_error = g_ble.facts.error;
    }
    else
    {
        internal_error.stage = WATCH_BLE_STAGE_PROBE_PROCESS;
        internal_error.project_error = -RT_ERROR;
    }

    if (internal_error.project_error == RT_EOK)
    {
        internal_error.project_error = -RT_ERROR;
    }

    rt_hw_interrupt_enable(level);

    // 保留已经进入的worker FAULT，不覆盖原故障。
    if (g_ble.work.state != WATCH_BLE_STATE_FAULT)
    {
        g_ble.work.last_error = internal_error;
        ble_set_phase(WATCH_BLE_STATE_FAULT, internal_error.stage);
    }

    return -RT_ERROR;
}

/*
 * 简介：选择一个可以保存新请求的结果槽。
 * 输入：无；调用者必须已经持有项目短临界区。
 * 返回值：可用槽下标；无可用槽返回-1。
 * 调用位置：ble_service_receive_write受理新请求时。
 * 说明：优先空槽，否则从游标开始轮转选择终态槽；
 *       最多检查CAPACITY个槽，不覆盖有效PENDING。
 *       本函数只选择位置并推进游标，不改写结果记录。
 */
static int ble_reserve_result_locked(void)
{
    uint32_t start;
    uint32_t offset;
    uint32_t index;
    int selected = -1;
    const watch_ble_write_result_t *slot;

    // 从轮转游标开始，确保起点位于数组范围内。
    start = (uint32_t)g_ble.result_cursor %
            WATCH_BLE_RESULT_CAPACITY;

    for (offset = 0U; offset < WATCH_BLE_RESULT_CAPACITY; offset++)
    {
        index = (start + offset) % WATCH_BLE_RESULT_CAPACITY;
        slot = &g_ble.results[index];

        // 空槽优先；不能仅凭state==PENDING判断空槽。
        if (slot->request_id == 0U)
        {
            selected = (int)index;
            break;
        }

        /*
         * 暂存遇到的第一个终态候选，但继续寻找空槽。
         * 如果后面存在空槽，应使用空槽而不是淘汰历史结果。
         */
        if (selected < 0 &&(slot->state == WATCH_BLE_WRITE_SUCCEEDED ||
                            slot->state == WATCH_BLE_WRITE_FAILED ||
                            slot->state == WATCH_BLE_WRITE_DISCARDED))
        {
            selected = (int)index;
        }

        // 有效PENDING及未识别状态都不作为淘汰候选。
    }

    if (selected >= 0)
    {
        // 下次从所选槽的后一项开始，末尾自动环绕。
        g_ble.result_cursor = (uint16_t)(((uint32_t)selected + 1U) % WATCH_BLE_RESULT_CAPACITY);
    }

    return selected;
}
/*
 * 简介：统一处理worker观察到的故障。
 * 输入：source为本次故障；为空时使用通用项目错误。
 * 返回值：无。
 * 调用位置：仅BLE worker。
 * 说明：不停止SDK、不删除资源；保留已经进入的FAULT。
 */
static void ble_worker_enter_fault(const watch_ble_error_t *source)
{
    watch_ble_error_t error = {0};
    rt_base_t level;

    if (source != RT_NULL)
    {
        error = *source;
    }

    level = rt_hw_interrupt_disable();

    g_ble.accept_writes = 0U;

    // 真实故障优先，立即取消测试，保留历史注入计数。
    ble_test_update_locked(rt_tick_get(), RT_TRUE);

    // 优先保留已经锁存的回调故障。
    if (g_ble.facts.fault != 0U)
    {
        error = g_ble.facts.error;
    }

    rt_hw_interrupt_enable(level);

    if (g_ble.work.state != WATCH_BLE_STATE_FAULT)
    {
        if (error.project_error == RT_EOK)
        {
            error.project_error = -RT_ERROR;
        }

        g_ble.work.last_error = error;
        ble_set_phase(WATCH_BLE_STATE_FAULT, error.stage);
    }

    // FAULT下仍同步真实READY、连接等字段，但不自动解除FAULT。
    ble_apply_facts();
    ble_publish();
}
/* ------------------------------------------------------------ 测试函数 ------------------------------------------------------------ */
/*
 * 简介：提交或取消有限测试配置。
 * 输入：
 *   kind：OFF、PAUSE_RX或SUPPRESS_WAKE。
 *   value：OFF必须为0；PAUSE_RX为1..60秒；
 *          SUPPRESS_WAKE为1..32次。
 *   generation：不可为空，成功时输出新的非0测试配置代际。
 * 返回值：成功RT_EOK；参数或上下文非法-RT_EINVAL；
 *         当前状态不允许启用测试时返回-RT_EBUSY。
 * 说明：仅普通线程调用。
 *       参数和状态检查失败不修改测试配置。
 *       不清历史注入计数，不修改真实连接事实及业务结果。
 */
rt_err_t ble_service_test_set(watch_ble_test_kind_t kind, uint32_t value, uint32_t *generation)
{
    rt_base_t level;
    rt_tick_t duration = 0U;
    rt_tick_t now;
    rt_bool_t wake_after_off = RT_FALSE;

    // 失败时不向调用者留下看似有效的新代际。
    if (generation != RT_NULL)
    {
        *generation = 0U;
    }

    if (generation == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 本接口只提供给Shell等普通线程，不在SDK回调或ISR中配置测试。
    if (rt_interrupt_get_nest() != 0U ||
        rt_thread_self() == RT_NULL)
    {
        return -RT_EINVAL;
    }

    /*
     * 先检查所有参数，再进入配置提交阶段。
     * 非法调用不能顺带清理或改变原有测试配置。
     */
    switch (kind)
    {
    case WATCH_BLE_TEST_OFF:
        if (value != 0U)
        {
            return -RT_EINVAL;
        }
        break;

    case WATCH_BLE_TEST_PAUSE_RX:
        if (value == 0U || value > WATCH_BLE_TEST_MAX_PAUSE_S)
        {
            return -RT_EINVAL;
        }

        // value已限制到最多60，毫秒换算不会超出rt_int32_t范围。
        duration = rt_tick_from_millisecond(
            (rt_int32_t)(value * 1000U));

        if (duration == 0U)
        {
            return -RT_EINVAL;
        }
        break;

    case WATCH_BLE_TEST_SUPPRESS_WAKE:
        if (value == 0U || value > WATCH_BLE_TEST_MAX_SUPPRESS)
        {
            return -RT_EINVAL;
        }

        duration = rt_tick_from_millisecond(
            (rt_int32_t)(WATCH_BLE_TEST_SUPPRESS_TTL_S * 1000U));

        if (duration == 0U)
        {
            return -RT_EINVAL;
        }
        break;

    default:
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    /*
     * OFF可在初始化前、启动中或FAULT状态下调用。
     * 启用测试则必须处于允许的业务阶段。
     */
    if (kind != WATCH_BLE_TEST_OFF)
    {
        if (g_ble.resources_ready == 0U ||
            g_ble.accept_writes == 0U ||
            g_ble.facts.fault != 0U ||
            (g_ble.published.state != WATCH_BLE_STATE_ADVERTISING &&
             g_ble.published.state != WATCH_BLE_STATE_CONNECTED))
        {
            rt_hw_interrupt_enable(level);
            return -RT_EBUSY;
        }
    }

    // 在实际提交窗口记录起点，避免锁外等待缩短测试时长。
    now = rt_tick_get();

    // 至此已通过参数和状态检查，可以整理失效的旧配置。
    ble_test_update_locked(
        now,
        (kind == WATCH_BLE_TEST_OFF) ? RT_TRUE : RT_FALSE);

    switch (kind)
    {
    case WATCH_BLE_TEST_PAUSE_RX:
        g_ble.test.pause_start = now;
        g_ble.test.pause_duration = duration;
        g_ble.test.pause_active = 1U;
        break;

    case WATCH_BLE_TEST_SUPPRESS_WAKE:
        g_ble.test.suppress_start = now;
        g_ble.test.suppress_duration = duration;
        g_ble.test.suppress_remaining = value;
        g_ble.test.suppress_active = 1U;
        break;

    case WATCH_BLE_TEST_OFF:
        // 配置已由update_locked强制清理，历史计数仍保留。
        wake_after_off =
            (g_ble.resources_ready != 0U &&
             g_ble.event != RT_NULL)
            ? RT_TRUE : RT_FALSE;
        break;

    default:
        // kind已在临界区外严格校验。
        break;
    }

    // 每次成功配置均推进代际，包括重复OFF；跳过保留值0。
    g_ble.test.generation++;
    if (g_ble.test.generation == 0U)
    {
        g_ble.test.generation = 1U;
    }

    *generation = g_ble.test.generation;

    rt_hw_interrupt_enable(level);

    /*
     * 非OFF不主动唤醒，避免刚配置的抑制消耗自己的额度。
     * OFF后提醒worker尽快重新检查队列；RT调用在临界区外。
     */
    if (wake_after_off != RT_FALSE)
    {
        ble_wake_worker(RT_TRUE);
    }

    return RT_EOK;
}

/*
 * 简介：复制同一采样窗口内的服务内部诊断。
 * 输入：debug不可为空，由调用者提供输出存储。
 * 返回值：成功RT_EOK；空指针返回-RT_EINVAL。
 * 说明：供普通线程查询。
 *       统计、队列、事实、测试配置及结果槽数量在同一临界区采集。
 *       不修改内部配置，不等待worker，不调用SDK。
 *       deadline仅用于显示，到期判断使用无符号经过时间。
 */
rt_err_t ble_service_get_debug(watch_ble_service_debug_t *debug)
{
    watch_ble_service_debug_t sample = {0};
    ble_test_context_t test;
    rt_base_t level;
    rt_tick_t now;
    uint32_t index;
    rt_bool_t faulted;

    if (debug == RT_NULL)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    // 与本次状态采集使用同一个时间基准。
    now = rt_tick_get();

    sample.stats = g_ble.stats;

    sample.fact_sequence = g_ble.facts.sequence;
    sample.resources_ready = g_ble.resources_ready;
    sample.accept_writes = g_ble.accept_writes;
    sample.registration_attempted = g_ble.registration_attempted;

    sample.init_drop_ready =(uint8_t)WATCH_BLE_INIT_TEST_DROP_READY;

    sample.init_ready_dropped =g_ble.init_ready_dropped;

    sample.init_ready_timeout_elapsed_ticks = g_ble.init_ready_timeout_elapsed_ticks;

    sample.rx_head = g_ble.rx_head;
    sample.rx_tail = g_ble.rx_tail;
    sample.rx_count = g_ble.rx_count;

    sample.rx_wake_failures = g_ble.rx_wake_failures;

    sample.fact_ready = g_ble.facts.ready;
    sample.fact_connected = g_ble.facts.connected;
    sample.fact_conn_idx = g_ble.facts.conn_idx;
    sample.fact_conn_epoch = g_ble.facts.conn_epoch;

    sample.interval = g_ble.facts.interval;
    sample.latency = g_ble.facts.latency;
    sample.supervision = g_ble.facts.supervision;
    sample.disconnect_reason = g_ble.facts.disconnect_reason;

    test = g_ble.test;

    // 结合回调故障和已发布的worker故障解释测试有效性。
    faulted =(g_ble.facts.fault != 0U || g_ble.published.state == WATCH_BLE_STATE_FAULT)
        ? RT_TRUE : RT_FALSE;

    /*
     * 有界扫描固定结果槽。
     * request_id==0表示空槽，此时不解释state。
     */
    for (index = 0U; index < WATCH_BLE_RESULT_CAPACITY; index++)
    {
        if (g_ble.results[index].request_id != 0U)
        {
            sample.retained_records++;

            if (g_ble.results[index].state == WATCH_BLE_WRITE_PENDING)
            {
                sample.pending_records++;
            }
        }
    }

    rt_hw_interrupt_enable(level);

    /*
     * 以下只处理局部副本，缩短关中断时间。
     * 即使内部活动标志尚未清理，也不把到期配置显示为有效。
     */
    sample.test.generation = test.generation;
    sample.test.suppressed_control = test.suppressed_control;
    sample.test.suppressed_rx = test.suppressed_rx;

    if (faulted == RT_FALSE &&
        test.pause_active != 0U &&
        (rt_tick_t)(now - test.pause_start) < test.pause_duration)
    {
        sample.test.pause_active = 1U;
        sample.test.pause_deadline =
            (rt_tick_t)(test.pause_start + test.pause_duration);
    }

    if (faulted == RT_FALSE &&
        test.suppress_active != 0U &&
        test.suppress_remaining != 0U &&
        (rt_tick_t)(now - test.suppress_start) < test.suppress_duration)
    {
        sample.test.suppress_active = 1U;
        sample.test.suppress_deadline =
            (rt_tick_t)(test.suppress_start + test.suppress_duration);
        sample.test.suppress_remaining = test.suppress_remaining;
    }

    // 非活动配置的deadline及剩余额度保持为0。
    *debug = sample;

    return RT_EOK;
}

/*
 * 简介：清理已到期、已耗尽或被强制取消的测试配置。
 * 输入：now为当前单调tick；force_off非0时取消全部活动配置。
 * 返回值：无。
 * 说明：调用者已持有短临界区。
 *       只清活动配置，保留generation和历史注入计数。
 *       不修改业务快照、真实故障、连接事实或请求结果。
 */
static void ble_test_update_locked(rt_tick_t now, rt_bool_t force_off)
{
    ble_test_context_t *test = &g_ble.test;
    rt_bool_t cancel_all;

    // 真实控制故障优先，测试注入不能继续妨碍故障处理。
    cancel_all =(force_off != RT_FALSE || g_ble.facts.fault != 0U) ? RT_TRUE : RT_FALSE;

    /*
     * 暂停关闭、到期或被强制取消时，清理对应配置。
     * duration为0时，经过时间必然>=0，因此也会立即失效。
     */
    if (cancel_all != RT_FALSE || test->pause_active == 0U ||
        (rt_tick_t)(now - test->pause_start) >= test->pause_duration)
    {
        test->pause_active = 0U;
        test->pause_start = 0U;
        test->pause_duration = 0U;
    }

    // 抑制还受剩余次数约束，额度用尽后立即失效。
    if (cancel_all != RT_FALSE || test->suppress_active == 0U ||
        test->suppress_remaining == 0U || (rt_tick_t)(now - test->suppress_start) >= test->suppress_duration)
    {
        test->suppress_active = 0U;
        test->suppress_start = 0U;
        test->suppress_duration = 0U;
        test->suppress_remaining = 0U;
    }

    /*
     * 不清理：
     *   generation
     *   suppressed_control
     *   suppressed_rx
     *
     * 不增加真实RT发送失败统计。
     */
}

/*
 * 简介：判断是否暂停领取新请求。
 * 输入：now为当前单调tick。
 * 返回值：仍处于有效暂停窗口返回RT_TRUE，否则RT_FALSE。
 * 说明：调用者已持有短临界区。
 *       本函数只读取测试配置，不清理配置、不改变统计或队列。
 */
static rt_bool_t ble_test_rx_paused_locked(rt_tick_t now)
{
    const ble_test_context_t *test = &g_ble.test;

    if (test->pause_active == 0U)
    {
        return RT_FALSE;
    }

    // 无符号经过时间小于持续时间，才仍处于暂停窗口。
    if ((rt_tick_t)(now - test->pause_start) < test->pause_duration)
    {
        return RT_TRUE;
    }

    return RT_FALSE;
}

/*
 * 简介：按有限配置决定是否跳过本次唤醒。
 * 输入：control非0表示控制路径，为0表示RX路径；
 *       now为当前单调tick。
 * 返回值：本次应主动跳过唤醒返回RT_TRUE，否则RT_FALSE。
 * 说明：调用者已持有短临界区。
 *       先清理失效配置，再原子消耗一次额度并登记测试统计。
 *       不调用RT或SDK，不修改真实发送失败统计。
 */
static rt_bool_t ble_test_suppress_wake_locked( rt_bool_t control, rt_tick_t now)
{
    ble_test_context_t *test = &g_ble.test;

    // 取消已到期、已耗尽或因真实控制故障失效的配置。
    ble_test_update_locked(now, RT_FALSE);

    if (test->suppress_active == 0U || test->suppress_remaining == 0U)
    {
        return RT_FALSE;
    }

    // 此处开始认领本次跳过操作，额度与统计在同一临界区提交。
    test->suppress_remaining--;

    if (control != RT_FALSE)
    {
        test->suppressed_control++;
    }
    else
    {
        test->suppressed_rx++;
    }

    /*
     * 最后一次额度已经用于本次唤醒。
     * 立即关闭耗尽的配置，但本次仍然返回RT_TRUE。
     * 清理函数不会清除刚增加的历史计数。
     */
    if (test->suppress_remaining == 0U)
    {
        ble_test_update_locked(now, RT_FALSE);
    }

    return RT_TRUE;
}
