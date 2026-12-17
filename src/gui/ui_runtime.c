#include "app_main.h"
#include "ui_runtime.h"
#include "ui_page.h"
#include "rthw.h"
#include "littlevgl2rtt.h"
#include "lvgl.h"
#include "lv_ex_data.h"
#include "ui_touch_diag.h"
#include "ui_notification.h"
#include "ui_display.h"
#include <string.h>

#ifndef UI_HEALTH_TEST_ENABLED
#define UI_HEALTH_TEST_ENABLED 0 // 仅在诊断候选中启用，普通观测由板型开关控制。
#endif

#if defined(WATCH_EVENT_HEALTH_ENABLED) && UI_HEALTH_TEST_ENABLED && defined(RT_USING_FINSH)
#define UI_HEALTH_PROBE_ENABLED 1
#else
#define UI_HEALTH_PROBE_ENABLED 0
#endif

#ifdef WATCH_EVENT_HEALTH_ENABLED
#include "health_event_source.h"

typedef struct
{
    ui_event_t event;          // 原业务事件与手势时间戳，按值传递。
    health_work_t health;      // 当前 UI 请求的原始身份、起点和预算。
#if UI_HEALTH_PROBE_ENABLED
    uint32_t delay_ticks;      // 诊断探针的总延迟，普通消息为 0。
#endif
} ui_queue_msg_t;

static health_event_source_t g_ui_event_health; // UI 队列的待办、终态和统计。
#else
typedef ui_event_t ui_queue_msg_t;
#endif

#if UI_HEALTH_PROBE_ENABLED
#define UI_HEALTH_DELAY_MIN_MS 800U
#define UI_HEALTH_DELAY_MAX_MS 1000U

/* occupied 跨生产者与消费者，暂存消息和释放点只由 UI 线程访问。 */
static bool g_ui_health_probe_occupied; // 从探针预置到完成结案持续占用，防止同时接纳第二条。
static bool g_ui_health_deferred; // 探针已经出队，UI 线程正在等它到期。
static ui_queue_msg_t g_ui_health_message; // 暂存的原私有队列消息，含原 ID。
static uint32_t g_ui_health_release_tick; // 原投递 tick 加诊断延迟得到的释放点。
#endif

#ifdef RT_USING_FINSH
#include "finsh.h"
#endif

//ui线程相关宏
#define UI_THREAD_NAME          "ui"
#define UI_THREAD_STACK_SIZE    (16U * 1024U)
#define UI_THREAD_PRIORITY      RT_THREAD_PRIORITY_MIDDLE
#define UI_THREAD_TIMESLICE     10U

#define UI_EXPECTED_WIDTH       390U
#define UI_EXPECTED_HEIGHT      450U

#define UI_WAIT_MIN_MS          1U
#define UI_WAIT_MAX_MS          20U
//ui事件队列相关宏
#define UI_EVENT_QUEUE_NAME        "ui_evt"
#define UI_EVENT_QUEUE_DEPTH       8U
#define UI_EVENT_BATCH_MAX         4U
#define UI_EVENT_LATE_MS           100U
//ui事件压力测试宏
#define UI_EVENT_STRESS_ATTEMPTS       16U
#define UI_EVENT_STRESS_TIMEOUT_MS     2000U
#define UI_EVENT_STRESS_POLL_MS        10U

//ui线程
static struct rt_thread g_ui_thread;
//ui队列
static rt_mq_t g_ui_event_queue = RT_NULL;

ALIGN(RT_ALIGN_SIZE)
//ui线程栈
static rt_uint8_t g_ui_thread_stack[UI_THREAD_STACK_SIZE];

typedef struct
{
    lv_disp_t *disp;              /* 安装包装时绑定的显示器。 */
    lv_timer_t *timer;            /* 该显示器原有的刷新 timer。 */
    lv_timer_cb_t original_cb;    /* 安装包装前的 LVGL 刷新回调。 */
    rt_bool_t invalidation_held;  /* 本模块是否扣过一次 invalidation 计数。 */
} ui_lcd_refresh_gate_t;

static ui_lcd_refresh_gate_t g_lcd_refresh_gate;

static struct
{
    lv_indev_drv_t *driver;
    void (*original_read)(lv_indev_drv_t *drv, lv_indev_data_t *data);
    rt_bool_t applied_blocked;
    rt_bool_t wait_for_release;
    rt_bool_t capture_isolated;  /* 当前隔离期间已撤销旧的页面触摸捕获。 */
    rt_bool_t reopen_tick_valid;
    rt_tick_t reopen_tick;
} g_ui_input_gate;

static ui_runtime_power_view_t g_ui_power_view;
static bool g_ui_power_view_valid;

//ui运行时上下文
typedef struct
{
    ui_runtime_event_handler_t g_ui_event_handler;  //回调函数句柄
    void *g_ui_event_user_data;                     //回调函数私有资源

    rt_bool_t g_ui_event_queue_ready;               //事件队列是否就绪
    rt_bool_t g_ui_wait_sample_valid;               //线程等待时间样本值是否有效
    ui_runtime_stats_t stats;                       //统计信息

} ui_runtime_context_t;
static ui_runtime_context_t g_ui_runtime_context =
{
    .stats.state = UI_RUNTIME_STATE_STOPPED,

    .g_ui_event_handler=RT_NULL,
    .g_ui_event_user_data=RT_NULL,

    .g_ui_event_queue_ready=RT_FALSE,
    .g_ui_wait_sample_valid=RT_FALSE,

    .stats.last_error = RT_EOK,
    .stats.failure_stage = UI_FAILURE_NONE

};



//公开函数声明
rt_err_t ui_runtime_init(void);                                                                     //启动静态线程
rt_err_t ui_runtime_register_handler(ui_runtime_event_handler_t handler,void *user_data);           //回调注册函数
ui_runtime_state_t ui_runtime_get_state(void);                                                      //查询ui模块状态
rt_err_t ui_runtime_get_stats(ui_runtime_stats_t *stats);                                           //获取ui模块信息
//线程安全的ui事件入口
rt_err_t ui_event_post(const ui_event_t *event);                                                    //ui事件投递入口

//私有函数声明
static void ui_thread_entry(void *parameter);                                                       //ui线程入口
static void ui_runtime_touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data);                   //控制原始触摸样本能不能形成 LVGL 手势
static rt_err_t ui_runtime_install_touch_read_gate(void);                                           //安装触摸读回调包装
static void ui_runtime_sync_input_gate(void);                                                       //把显示状态机的门状态应用到 UI
static void ui_runtime_publish_power_view(void);
static void ui_runtime_record_error(ui_failure_stage_t stage,rt_err_t error);                       //记录第一处错误
static void ui_runtime_set_state(ui_runtime_state_t state);                                         //设置运行状态
static rt_err_t ui_runtime_notify(ui_runtime_event_t event,ui_failure_stage_t stage,rt_err_t error);//生命周期通知
static rt_uint32_t ui_runtime_normalize_wait(rt_uint32_t handler_return_ms);                        //归一化等待时间
static void ui_runtime_update_handler_stats(rt_uint32_t handler_return_ms,rt_uint32_t wait_ms);     //更新handler统计
static rt_err_t ui_runtime_capture_display_info(void);                                              //捕获显示信息
static void ui_runtime_thread_fail(ui_failure_stage_t stage,rt_err_t error);                        //ui线程失败处理
static int ui_stats(void);                                                                          //shell函数声明

static rt_err_t ui_runtime_handle_event(const ui_event_t *event, bool *cancelled);                  //ui事件处理函数
static void ui_runtime_update_event_stats(
    const ui_event_t *event,
    rt_tick_t queue_latency_ticks,
    rt_tick_t complete_latency_ticks,
    rt_bool_t event_valid,
    rt_bool_t input_suppressed,
    rt_err_t handle_result);                                                                        //更新事件统计
static rt_err_t ui_runtime_page_action_handler(ui_action_t action,rt_tick_t request_tick,rt_uint32_t value,void *user_data);//页面动作回调函数
static void ui_runtime_stat_increment(rt_uint32_t *counter);                                        //线程安全地增加一个32位统计计数
static rt_bool_t ui_event_is_valid(const ui_event_t *event);                                        //ui事件合法性判断
static void ui_runtime_release_event_queue(void);                                                   //队列清理函数
static void ui_runtime_record_post_success(const ui_event_t *event);                                //记录一次成功投递的UI事件，并更新最大未完成事件数
static rt_err_t ui_runtime_handle_notice_ready(rt_uint32_t request_id);                             //领取并处理一条已就绪的通知请求
static void ui_runtime_lcd_refresh_cb(lv_timer_t *timer);                                           //在真正进入 LVGL 显示刷新前检查渲染门
static void ui_runtime_sync_lcd_refresh_gate(void);                                                 //在 UI 循环中将面板事务的渲染标记同步到 LVGL
static rt_bool_t ui_runtime_should_suppress_input(const ui_event_t *event);                         //判断已经进入 UI 队列的动作要不要执行
#ifdef RT_USING_FINSH
static int ui_event_stress(void);                                                                   //ui事件压力测试
static int ui_display_diag(int argc, char **argv);                                                  //打印 UI 显示控制的最新诊断快照
#endif
//---------------------------------------------------------------公开函数---------------------------------------------------------------

/*简介：启动静态线程:注册ui线程并启动
  输入：无
  返回值：无
*/
rt_err_t ui_runtime_init(void)
{
    rt_err_t result;
    /*
     * TODO 1：
     * 检查当前状态必须为STOPPED。
     * 检查生命周期回调已注册。
     */
    if(g_ui_runtime_context.stats.state!=UI_RUNTIME_STATE_STOPPED)
    {
        rt_kprintf("[UI][WARN] ui_runtime_init called when state=%d\n",(int)g_ui_runtime_context.stats.state);
        return -RT_EBUSY;
    }
    if(g_ui_runtime_context.g_ui_event_handler==RT_NULL)
    {
        rt_kprintf("[UI][WARN] g_ui_event_handler not registered!!!");
        return -RT_EINVAL;
    }
    /*
     * TODO 2：
     * 清理本次运行统计：
     * failure_stage = NONE
     * last_error = RT_EOK
     * g_ui_wait_sample_valid = RT_FALSE
     *
     * 不要清掉刚注册的回调。
     */
    g_ui_runtime_context.stats.failure_stage=UI_FAILURE_NONE;
    g_ui_runtime_context.stats.last_error=RT_EOK;
    g_ui_runtime_context.g_ui_wait_sample_valid=RT_FALSE;

    //创建ui队列
#ifdef WATCH_EVENT_HEALTH_ENABLED
    health_event_start(&g_ui_event_health);
#endif
    g_ui_event_queue = rt_mq_create(UI_EVENT_QUEUE_NAME, sizeof(ui_queue_msg_t), UI_EVENT_QUEUE_DEPTH, RT_IPC_FLAG_FIFO);
    if (g_ui_event_queue == RT_NULL)
    {
        ui_runtime_thread_fail(UI_FAILURE_QUEUE_CREATE,-RT_ENOMEM);
        return -RT_ENOMEM;
    }
    else
    {
        g_ui_runtime_context.g_ui_event_queue_ready=RT_TRUE;
    }

    //注册线程
    result = rt_thread_init(
        &g_ui_thread,
        UI_THREAD_NAME,
        ui_thread_entry,
        RT_NULL,
        g_ui_thread_stack,
        sizeof(g_ui_thread_stack),
        UI_THREAD_PRIORITY,
        UI_THREAD_TIMESLICE);

    if (result != RT_EOK)
    {
        /*
        * rt_thread_init()没有成功，因此不能对g_ui_thread调用rt_thread_detach()。这里只释放已经创建的UI队列。
        */
        ui_runtime_release_event_queue();
        ui_runtime_thread_fail(UI_FAILURE_THREAD_INIT,result);
        return result;
    }

    /*
     * TODO：
     * 保存thread地址；
     * 设置STARTING。
     */
    g_ui_runtime_context.stats.thread=&g_ui_thread;
    g_ui_runtime_context.stats.state=UI_RUNTIME_STATE_STARTING;

    //启动UI线程
    result = rt_thread_startup(&g_ui_thread);
    if (result != RT_EOK)
    {
        rt_base_t level;

        /*
        * rt_thread_init()已经成功，可以脱离静态线程对象。
        * 当前线程尚未启动，因此可以安全释放UI队列。
        */
        (void)rt_thread_detach(&g_ui_thread);

        level = rt_hw_interrupt_disable();
        g_ui_runtime_context.stats.thread = RT_NULL;
        rt_hw_interrupt_enable(level);

        ui_runtime_release_event_queue();
        ui_runtime_thread_fail(UI_FAILURE_THREAD_STARTUP,result);
        return result;
    }

    return RT_EOK;

}




#if UI_HEALTH_PROBE_ENABLED
/*
 * 简介：归还唯一的 UI 延迟探针占用权。
 * 输入：无。
 * 返回值：无。
 * 说明：发送失败由生产者归还。探针完成后由 UI 消费者归还。
 */
static void ui_health_probe_release(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    g_ui_health_probe_occupied = false;
    rt_hw_interrupt_enable(level);
}
#endif

/*
 * 简介：校验并投递普通 UI 消息或专用健康探针。
 * 输入：event 为非空业务事件。诊断版中 delay_ticks 为非零探针延迟，
 *       accepted 为可空输出，成功入队时返回原请求凭据。
 * 返回值：接纳返回 RT_EOK，非法消息、来源未就绪、探针忙或队列拒绝时返回对应错误。
 * 说明：短临界区只更新状态。队列发送始终在临界区外，探针发送失败会归还占用。
 */
static rt_err_t ui_event_post_internal(const ui_event_t *event
#if UI_HEALTH_PROBE_ENABLED
                                      , uint32_t delay_ticks, health_work_t *accepted
#endif
                                      )
{
    rt_mq_t queue;
    rt_bool_t queue_ready;
    ui_runtime_state_t state;
    ui_queue_msg_t message;
    rt_err_t result;
    rt_base_t level;

    /* 空指针不进入post_attempt统计。 */
    if(event==RT_NULL)
    {
        return -RT_EINVAL;
    }

    ui_runtime_stat_increment(&g_ui_runtime_context.stats.post_attempt);

    //检查事件合法性
    if (ui_event_is_valid(event) != RT_TRUE
#if UI_HEALTH_PROBE_ENABLED
        || ((event->type == UI_ACTION_HEALTH_PROBE) != (delay_ticks != 0U))
#endif
       )
    {
        ui_runtime_stat_increment(&g_ui_runtime_context.stats.invalid);

        return -RT_EINVAL;
    }

    /*
     * 对共享运行状态进行一次短临界区快照。
     * 临界区内不能调用rt_mq_send()。
     */
    level = rt_hw_interrupt_disable();

    queue = g_ui_event_queue;
    queue_ready =g_ui_runtime_context.g_ui_event_queue_ready;
    state =g_ui_runtime_context.stats.state;

    rt_hw_interrupt_enable(level);

    //检查队列是否就绪
    if(queue_ready!=RT_TRUE||queue == RT_NULL)
    {
        ui_runtime_stat_increment(&g_ui_runtime_context.stats.dropped);
        return -RT_ERROR;
    }
    //检查UI状态是否READY
    if(state !=UI_RUNTIME_STATE_READY)
    {
        ui_runtime_stat_increment(&g_ui_runtime_context.stats.dropped);
        return -RT_EBUSY;
    }
#if UI_HEALTH_PROBE_ENABLED
    if (delay_ticks != 0U)
    {
        level = rt_hw_interrupt_disable();
        if (g_ui_health_probe_occupied)
        {
            rt_hw_interrupt_enable(level);
            ui_runtime_stat_increment(&g_ui_runtime_context.stats.dropped);
            return -RT_EBUSY;
        }
        g_ui_health_probe_occupied = true;
        rt_hw_interrupt_enable(level);
    }
#endif

#ifdef WATCH_EVENT_HEALTH_ENABLED
    message.event = *event;
    message.health = health_event_reserve(&g_ui_event_health,
                        (uint32_t)rt_tick_from_millisecond(HEALTH_EVENT_BUDGET_MS));
#else
    message = *event;
#endif
#if UI_HEALTH_PROBE_ENABLED
    message.delay_ticks = delay_ticks;
    /* 探针必须能按 ID 关联超时和恢复。缺少跟踪槽时撤销本次诊断。 */
    if (delay_ticks != 0U && message.health.key.id == 0U)
    {
        health_event_post_result(&g_ui_event_health, &message.health, -RT_EFULL);
        ui_health_probe_release();
        ui_runtime_stat_increment(&g_ui_runtime_context.stats.dropped);
        return -RT_EFULL;
    }
#endif

    result = rt_mq_send(queue, &message, sizeof(message));
#ifdef WATCH_EVENT_HEALTH_ENABLED
    health_event_post_result(&g_ui_event_health, &message.health, result);
#endif
#if UI_HEALTH_PROBE_ENABLED
    if (delay_ticks != 0U && result != RT_EOK)
    {
        ui_health_probe_release();
    }
    if (result == RT_EOK && accepted != RT_NULL)
    {
        *accepted = message.health;
    }
#endif
    if(result!=RT_EOK)
    {
        /*
         * 包括预期的-RT_EFULL及其他底层发送错误。
         * 不重试、不覆盖旧消息、不阻塞调用线程。
         */
        ui_runtime_stat_increment(&g_ui_runtime_context.stats.dropped);
        return result;
    }

    ui_runtime_record_post_success(event);

    return RT_EOK;

}

/*
 * 简介：公开的非阻塞 UI 事件投递入口。
 * 输入：event 为调用者持有的非空事件，队列按值复制。
 * 返回值：成功入队返回 RT_EOK，其他情况返回投递错误。
 * 说明：公开入口只投递普通事件。延迟探针由专用诊断入口提交。
 */
rt_err_t ui_event_post(const ui_event_t *event)
{
#if UI_HEALTH_PROBE_ENABLED
    return ui_event_post_internal(event, 0U, RT_NULL);
#else
    return ui_event_post_internal(event);
#endif
}

#ifdef WATCH_EVENT_HEALTH_ENABLED
/*
 * 简介：将 UI 生命周期和队列进展转换成健康观测。
 * 输入：tracked 为可空的待对账身份，out 和 stats 为非空输出。
 * 返回值：UI 初始化失败时优先返回保存的错误码，其他情况返回公共来源的读取结果。
 * 说明：启动中发布 STARTING，初始化失败发布 MISSING，并保留 UI 的实际错误。
 */
rt_err_t ui_event_health_read(const health_key_t *tracked, health_observation_t *out,
                              health_event_stats_t *stats)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const ui_runtime_state_t state = g_ui_runtime_context.stats.state;
    const rt_err_t runtime_error = g_ui_runtime_context.stats.last_error;
    rt_hw_interrupt_enable(level);

    health_view_state_t view = HEALTH_VIEW_MISSING;
    if (state == UI_RUNTIME_STATE_READY)
    {
        view = HEALTH_VIEW_READY;
    }
    else if (state == UI_RUNTIME_STATE_STARTING || state == UI_RUNTIME_STATE_STOPPED)
    {
        view = HEALTH_VIEW_STARTING;
    }

    const rt_err_t rc = health_event_read(&g_ui_event_health, view, tracked, out, stats);
    return state == UI_RUNTIME_STATE_FAILED && runtime_error != RT_EOK ? runtime_error : rc;
}
#endif

/*简介：回调注册函数
  输入：handler:回调函数句柄
        user_data：回调函数私有资源
  返回值：无
*/
rt_err_t ui_runtime_register_handler(ui_runtime_event_handler_t handler,void *user_data)
{
    rt_base_t level;

    if (handler == RT_NULL)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    /*
     * TODO：
     * 只允许在STOPPED状态注册。如果已经STARTING/READY/FAILED，恢复中断后返回-RT_EBUSY。
     */
    if(g_ui_runtime_context.stats.state!=UI_RUNTIME_STATE_STOPPED)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    /*
     * TODO：
     * 保存handler和user_data。
     */
    g_ui_runtime_context.g_ui_event_handler=handler;
    g_ui_runtime_context.g_ui_event_user_data=user_data;


    rt_hw_interrupt_enable(level);

    return RT_EOK;

}

/*简介：查询ui模块状态
  输入：无
  返回值：ui_runtime_state_t：ui模块状态
*/
ui_runtime_state_t ui_runtime_get_state(void)
{
    ui_runtime_state_t state;
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    state = g_ui_runtime_context.stats.state;
    rt_hw_interrupt_enable(level);

    return state;
}


/*简介：获取ui模块信息
  输入：stats：ui模块信息
  返回值：rt_err_t：错误类型
*/
rt_err_t ui_runtime_get_stats(ui_runtime_stats_t *stats)
{
    rt_base_t level;

    if (stats == RT_NULL)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    *stats = g_ui_runtime_context.stats;

    /*
     * 队列句柄和ready标志的权威存储位于ui_runtime私有状态。
     * 这里只生成查询快照，不建立第二份权威状态。
     */
    stats->event_queue = g_ui_event_queue;
    stats->queue_depth = UI_EVENT_QUEUE_DEPTH;
    stats->queue_ready =g_ui_runtime_context.g_ui_event_queue_ready;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/*
 * 简介：按值读取 UI 最近一次发布的电源观察，供 app 推进息屏或恢复事务。
 * 输入：out 指向调用者持有的快照。
 * 返回值：复制成功返回 RT_EOK，空指针返回 -RT_EINVAL，
 *         暂无有效快照返回 -RT_EBUSY。失败时保留 out 原有内容。
 * 说明：在短临界区内复制整份快照，归还 ID、面板和输入事实来自同一轮发布。
 */
rt_err_t ui_runtime_get_power_view(ui_runtime_power_view_t *out)
{
    rt_err_t rc = -RT_EBUSY;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    const rt_base_t level = rt_hw_interrupt_disable();
    if (g_ui_power_view_valid)
    {
        *out = g_ui_power_view;
        rc = RT_EOK;
    }
    rt_hw_interrupt_enable(level);
    return rc;
}
//---------------------------------------------------------------私有函数---------------------------------------------------------------
/*
 * 简介：执行通过渲染门的 LVGL 刷新，并通知恢复事务。
 * 输入：timer 为当前显示器的刷新定时器。
 * 返回值：无。
 * 说明：每次执行前检查门状态，恢复事务只放行一次刷新回调。
 */
static void ui_runtime_lcd_refresh_cb(lv_timer_t *timer)
{
    if (ui_display_render_blocked())
    {
        lv_timer_pause(timer);
        return;
    }

    g_lcd_refresh_gate.original_cb(timer);
    /* 回调返回仅表示本轮已提交，实际传输由恢复首帧凭据确认。 */
    ui_display_panel_after_refresh();
}

/*
 * 简介：将回调包装安装到当前显示器的原有刷新 timer。
 * 返回值：安装成功返回 RT_EOK，找不到有效入口返回 -RT_ENOSYS。
 *         已绑定的入口发生变化时返回 -RT_EBUSY。
 * 说明：仅由 UI 线程在首轮 LVGL handler 之前调用。
 */
static rt_err_t ui_runtime_install_lcd_refresh_gate(void)
{
    ui_lcd_refresh_gate_t *gate = &g_lcd_refresh_gate;
    lv_disp_t *disp = lv_disp_get_default();

    if (disp == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    lv_timer_t *timer = _lv_disp_get_refr_timer(disp);
    if (timer == RT_NULL || timer->timer_cb == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    /* 重复安装时确认仍是同一个显示器和同一个包装。 */
    if (gate->timer != RT_NULL)
    {
        return (gate->disp == disp && gate->timer == timer &&
                timer->timer_cb == ui_runtime_lcd_refresh_cb)
               ? RT_EOK : -RT_EBUSY;
    }

    if (timer->timer_cb == ui_runtime_lcd_refresh_cb)
    {
        return -RT_EBUSY;
    }

    /* 先保存原回调，再安装包装，沿用 timer 原有的 user_data。 */
    gate->disp = disp;
    gate->timer = timer;
    gate->original_cb = timer->timer_cb;
    lv_timer_set_cb(timer, ui_runtime_lcd_refresh_cb);

    return RT_EOK;
}

/*
 * 简介：在 UI 循环中将面板事务的渲染标记同步到 LVGL。
 * 说明：每次关门只扣一次 invalidation 计数，开门时配对归还。
 *       恢复全屏刷新沿用原定时器和 LVGL 刷新管线。
 */
static void ui_runtime_sync_lcd_refresh_gate(void)
{
    ui_lcd_refresh_gate_t *gate = &g_lcd_refresh_gate;
    const rt_bool_t blocked = ui_display_render_blocked();

    if (gate->timer == RT_NULL || blocked == gate->invalidation_held)
    {
        return;
    }

    if (blocked)
    {
        /* 先阻止新增无效区，再暂停 timer。回调包装仍负责最后一道检查。 */
        lv_disp_enable_invalidation(gate->disp, false);
        gate->invalidation_held = RT_TRUE;
        lv_timer_pause(gate->timer);
        return;
    }

    /* 先归还本模块持有的计数，再按当前显示器尺寸登记全屏无效区。 */
    lv_disp_enable_invalidation(gate->disp, true);
    gate->invalidation_held = RT_FALSE;

    const lv_coord_t width = lv_disp_get_hor_res(gate->disp);
    const lv_coord_t height = lv_disp_get_ver_res(gate->disp);
    if (width > 0 && height > 0)
    {
        const lv_area_t full_area =
        {
            .x1 = 0,
            .y1 = 0,
            .x2 = width - 1,
            .y2 = height - 1
        };
        _lv_inv_area(gate->disp, &full_area);
    }

    /* 让下一轮 handler 运行原刷新回调。实际出屏完成由后端确认。 */
    lv_timer_resume(gate->timer);
    lv_timer_ready(gate->timer);
}

/*
 * 简介：包装 LVGL 指针读取回调，在息屏和恢复期间屏蔽产品触摸。
 * 输入：drv 为已安装包装的指针驱动，data 为本次读取结果。
 * 返回值：无。通过 data 向 LVGL 交付过滤后的触摸样本。
 * 说明：仅由 UI 线程中的 LVGL 输入定时器调用。安装时须先保存原 read_cb。
 */
static void ui_runtime_touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    /* 持续调用 SDK 原回调消费触摸缓冲，保留原有的 continue_reading。 */
    g_ui_input_gate.original_read(drv, data);

    const rt_tick_t sample_tick = rt_tick_get();
    const rt_bool_t pressed = (data->state == LV_INDEV_STATE_PRESSED);
    const rt_bool_t more = data->continue_reading;
    const rt_bool_t local_blocked = g_ui_input_gate.applied_blocked ||
                                    g_ui_input_gate.wait_for_release;
    const rt_bool_t allow = app_power_touch_sample(pressed, more, local_blocked,
                                                   sample_tick);
    const rt_bool_t isolated = local_blocked || !allow;

    if (isolated && !g_ui_input_gate.capture_isolated)
    {
        /* LVGL 在处理本次样本前应用 reset，旧按压不会变成一次点击。 */
        ui_page_reset_product_touch();
    }
    g_ui_input_gate.capture_isolated = isolated;

    if (g_ui_input_gate.wait_for_release && !pressed && !more)
    {
        /* 用原始释放清理 UI 等待，即使 App 仍关门，本帧也保持隔离。 */
        g_ui_input_gate.wait_for_release = RT_FALSE;
    }

    if (isolated)
    {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

/*
 * 简介：将输入门包装安装到当前显示器的指针读取回调。
 * 输入：无。使用 LVGL 当前默认显示器。
 * 返回值：成功 RT_EOK，入口不可用 -RT_ENOSYS，绑定冲突 -RT_EBUSY。
 * 说明：仅由 UI 线程在首次 LVGL handler 前调用。
 */
static rt_err_t ui_runtime_install_touch_read_gate(void)
{
    lv_disp_t *disp = lv_disp_get_default();
    lv_indev_t *indev = RT_NULL;
    lv_indev_drv_t *driver = RT_NULL;

    if (disp == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    while ((indev = lv_indev_get_next(indev)) != RT_NULL)
    {
        lv_indev_drv_t *candidate = indev->driver;

        if (candidate == RT_NULL ||
            candidate->disp != disp ||
            lv_indev_get_type(indev) != LV_INDEV_TYPE_POINTER)
        {
            continue;
        }

        /* 确认唯一指针后再安装，避免只包装其中一条输入路径。 */
        if (driver != RT_NULL)
        {
            return -RT_EBUSY;
        }

        driver = candidate;
    }

    if (driver == RT_NULL || driver->read_cb == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    if (g_ui_input_gate.driver != RT_NULL)
    {
        /* 重复安装只核对原绑定，避免把包装自身保存成原回调。 */
        return (g_ui_input_gate.driver == driver &&
                driver->read_cb == ui_runtime_touch_read_cb)
               ? RT_EOK : -RT_EBUSY;
    }

    if (driver->read_cb == ui_runtime_touch_read_cb)
    {
        return -RT_EBUSY;
    }

    g_ui_input_gate.driver = driver;
    g_ui_input_gate.original_read = driver->read_cb;
    driver->read_cb = ui_runtime_touch_read_cb;
    return RT_EOK;
}

/*
 * 简介：将显示状态机的输入门同步到 UI 运行时。
 * 输入：无。从显示模块读取目标门状态，并读取当前单调 tick。
 * 返回值：无。门状态切换时更新触摸捕获和旧输入时间边界。
 * 说明：由 UI 线程在每轮 LVGL handler 前调用，独立维护 LCD 输入门。
 */
static void ui_runtime_sync_input_gate(void)
{
    const rt_bool_t blocked = ui_display_input_blocked();
    const rt_tick_t now = rt_tick_get();

    if (g_ui_input_gate.reopen_tick_valid &&
        (rt_tick_t)(now - g_ui_input_gate.reopen_tick) >= RT_TICK_MAX / 2U)
    {
        /* 超出无符号半周期比较窗口，旧 UI 事件早已完成消费。 */
        g_ui_input_gate.reopen_tick_valid = RT_FALSE;
    }

    if (blocked == g_ui_input_gate.applied_blocked)
    {
        return;
    }

    g_ui_input_gate.applied_blocked = blocked;
    if (!blocked || !g_ui_input_gate.capture_isolated)
    {
        /* App 已触发隔离时，LCD 随后关门无需再清一次捕获。 */
        ui_page_reset_product_touch();
    }
    if (blocked)
    {
        g_ui_input_gate.capture_isolated = RT_TRUE;
    }

    if (!blocked)
    {
        /* 恢复后先消化残留触摸，再收下一次完整操作。 */
        g_ui_input_gate.wait_for_release = RT_TRUE;
        /* 记录逻辑开门时刻，供队列消费者丢弃恢复前生成的输入。 */
        g_ui_input_gate.reopen_tick = now;
        g_ui_input_gate.reopen_tick_valid = RT_TRUE;
    }
}

/*
 * 简介：合并面板请求结果、归还 ID、可信读回和运行时的两道门状态。
 * 调用时机：仅由 UI 线程在首次 READY 通知前和每轮 LVGL 处理后调用。
 * 说明：门已就绪和触摸待释放分别发布，供 app 区分显示恢复与手势消化。
 *       先在临界区外构造副本，再连同有效标记一次发布。
 *       显示快照读取失败时标记本轮无效，避免继续使用旧观察。
 */
static void ui_runtime_publish_power_view(void)
{
    ui_display_snapshot_t display;
    ui_runtime_power_view_t next = {0};
    const rt_err_t rc = ui_display_get_snapshot(&display);

    if (rc == RT_EOK)
    {
        next.result = display.last_result;
        next.released_power_id = display.released_power_id;
        next.backend_rc = display.power_backend_rc;

        next.panel_valid = display.panel_readback_valid &&
                           !display.panel_bus_fault;
        next.confirmed_power = next.panel_valid
                               ? display.confirmed_power
                               : UI_DISPLAY_POWER_UNKNOWN;

        /* 这是尝试恢复的条件。UI 仍会按实时状态和请求槽做最终准入。 */
        next.can_recover_on = next.backend_rc == RT_EOK &&
                              display.panel_cleanup_rc == RT_EOK &&
                              !display.panel_bus_fault &&
                              !display.brightness_bus_fault;

        /* 显示门目标和实际应用状态都须开放，且两道门已成功安装。 */
        next.input_ready = display.refresh_gate_rc == RT_EOK &&
                           display.touch_gate_rc == RT_EOK &&
                           g_lcd_refresh_gate.timer != RT_NULL &&
                           g_ui_input_gate.driver != RT_NULL &&
                           !display.render_blocked &&
                           !display.input_blocked &&
                           !g_lcd_refresh_gate.invalidation_held &&
                           !g_ui_input_gate.applied_blocked;

        /* 门已开时，触摸包装仍可能在消费同一笔手势的残留。 */
        next.touch_release_pending = g_ui_input_gate.wait_for_release;
    }

    const rt_base_t level = rt_hw_interrupt_disable();
    if (rc == RT_EOK)
    {
        g_ui_power_view = next;
    }
    g_ui_power_view_valid = (rc == RT_EOK);
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：执行一条已领取的 UI 消息，并记录实际处理终态。
 * 输入：message 为当前出队或到期取回的私有队列消息。
 * 返回值：无。
 * 说明：只有处理函数返回后才按原 ID 结案。探针结案后归还专用槽。
 */
static void ui_runtime_execute_message(const ui_queue_msg_t *message)
{
    bool cancelled = false;
#ifdef WATCH_EVENT_HEALTH_ENABLED
    const rt_err_t rc = ui_runtime_handle_event(&message->event, &cancelled);
    const health_terminal_kind_t kind = rc != RT_EOK ? HEALTH_TERMINAL_FAILED :
        (cancelled ? HEALTH_TERMINAL_CANCELLED : HEALTH_TERMINAL_SUCCESS);
    const uint32_t completed = (uint32_t)rt_tick_get();
    health_event_finish(&g_ui_event_health, &message->health, kind, completed);
#if UI_HEALTH_PROBE_ENABLED
    if (message->delay_ticks != 0U)
    {
        ui_health_probe_release();
        rt_kprintf("[UI][HEALTH_PROBE][DONE] generation=%u id=%u tick=%u rc=%d\n",
                   (unsigned int)message->health.key.generation,
                   (unsigned int)message->health.key.id, (unsigned int)completed, (int)rc);
    }
#endif
#else
    (void)ui_runtime_handle_event(message, &cancelled);
#endif
}

/*
 * 简介：统一派发首条及批量出队的 UI 消息。
 * 输入：message 为本次已成功出队的消息。
 * 返回值：无。
 * 说明：普通消息立即执行。延迟探针保持 ACTIVE，并暂存原消息和绝对释放 tick。
 */
static void ui_runtime_dispatch_message(const ui_queue_msg_t *message)
{
#ifdef WATCH_EVENT_HEALTH_ENABLED
    health_event_claim(&g_ui_event_health, &message->health);
#endif
#if UI_HEALTH_PROBE_ENABLED
    if (message->delay_ticks != 0U)
    {
        /* 延迟从原投递时刻起算，排队时间已包含在内，原预算继续计时。 */
        g_ui_health_message = *message;
        g_ui_health_release_tick = message->health.started_tick + message->delay_ticks;
        g_ui_health_deferred = true;
        return;
    }
#endif
    ui_runtime_execute_message(message);
}

#if UI_HEALTH_PROBE_ENABLED
/*
 * 简介：处理到期诊断探针并调整下一次队列等待。
 * 输入：wait_ticks 为根据 LVGL 节拍算出的原等待长度。
 * 返回值：无待处理探针或已执行到期探针时返回原等待长度，仍需等待时返回较短的期限。
 * 说明：仅 UI 线程访问暂存槽。到期后只执行原消息一次，支持单调 tick 回绕。
 */
static rt_tick_t ui_health_service_probe(rt_tick_t wait_ticks)
{
    if (!g_ui_health_deferred)
    {
        return wait_ticks;
    }

    const uint32_t now = (uint32_t)rt_tick_get();
    /* 半范围比较支持回绕。先清除等待标记，再走统一执行路径。 */
    if (now - g_ui_health_release_tick < 0x80000000U)
    {
        g_ui_health_deferred = false;
        ui_runtime_execute_message(&g_ui_health_message);
        return wait_ticks;
    }

    const uint32_t remaining = g_ui_health_release_tick - now;
    return remaining < wait_ticks ? (rt_tick_t)remaining : wait_ticks;
}
#endif

/*简介：ui线程入口
  输入：parameter:用户参数
  返回值：无
*/
static void ui_thread_entry(void *parameter)
{
    rt_err_t result;
    rt_uint32_t handler_return_ms;
    rt_uint32_t wait_ms;
    rt_base_t level;
    rt_tick_t wait_ticks;
    ui_queue_msg_t message;
    rt_uint32_t batch_count;

    (void)parameter;

    rt_kprintf("[UI][THREAD] started\n");

    //统计信息更新
    level = rt_hw_interrupt_disable();
    g_ui_runtime_context.stats.init_attempt++;
    rt_hw_interrupt_enable(level);

    //初始化ui模块
    result = littlevgl2rtt_init("lcd");
    if (result != RT_EOK)
    {
        ui_runtime_thread_fail(
            UI_FAILURE_LVGL_PORT_INIT,
            result);
        return;
    }

    lv_ex_data_pool_init();
    rt_kprintf("[UI][INIT] LVGL extension data pool initialized\n");

    result = ui_runtime_capture_display_info();
    if (result != RT_EOK)
    {
        /*
         * capture函数已经记录了精确阶段。
         * TODO：取得已经保存的failure_stage和last_error，再调用统一失败处理。
         *      在此处发生错误说明之前初始化阶段未发生错误即未退出，
         *      此时记录的failure_stage和last_error便都是ui_runtime_capture_display_info()的错误
         * 注意不要把阶段统一覆盖成DRAW_BUFFER。
         */
        ui_runtime_thread_fail(g_ui_runtime_context.stats.failure_stage,g_ui_runtime_context.stats.last_error);
        return;
    }

    // 注册页面动作回调函数
    result = ui_page_register_action_handler(
        ui_runtime_page_action_handler,
        RT_NULL);

    if (result != RT_EOK)
    {
        ui_runtime_thread_fail(
            UI_FAILURE_HANDLER_REGISTER,
            result);
        return;
    }

    //创建LVGL界面
    result = ui_page_create();
    if (result != RT_EOK)
    {
        ui_runtime_thread_fail(
            UI_FAILURE_PAGE_CREATE,
            result);
        return;
    }

    result = ui_touch_diag_create(lv_scr_act());
    if (result != RT_EOK)
    {
        rt_kprintf("[UI][TOUCH][CREATE_FAIL] error=%d\n", (int)result);

        /* 使用当前页面创建失败处理路径，然后return退出初始化。 */
        ui_runtime_thread_fail(UI_FAILURE_PAGE_CREATE, result);
        return;
    }

    /*
     * 页面和触摸诊断对象已创建，从这里开始由 UI 线程维护显示控制状态。
     * 初始化面板事务、亮度轮询时基和首份诊断快照。
     * 此时面板状态为 UNKNOWN，两道门默认开放，保留正常显示和输入。
     */
    ui_display_init(rt_tick_get());
    /*
     * 安装刷新门。找到默认显示器现有的刷新 timer，保存它的原回调，
     * 再把 timer 回调替换为 ui_runtime_lcd_refresh_cb()。
     *
     * 开门时，包装回调继续执行原刷新逻辑。关门时，包装回调先检查门状态，
     * 暂停 timer 并跳过本次刷新。即使 LVGL 因对象变化重新唤起 timer，
     * 也会在进入原刷新回调前再次检查门状态。
     *
     * 安装只接管回调入口。已提交的 EPIC、FB 和 LCD 工作仍由原管线收尾。
     */
    const rt_err_t refresh_gate_rc = ui_runtime_install_lcd_refresh_gate();
    if (refresh_gate_rc != RT_EOK)
    {
        /* 保留具体安装错误，继续现有的 UI 启动流程。 */
        rt_kprintf("[UI][DISPLAY][REFRESH_GATE] rc=%d\n", (int)refresh_gate_rc);
    }

    /*
     * 安装触摸读取门。遍历绑定到当前显示器的输入设备，确认只有一个指针设备，
     * 保存它原来的 read_cb，再换成 ui_runtime_touch_read_cb()。
     *
     * 包装回调始终先调用 SDK 原读取函数，使触摸缓冲继续被消费。
     * 关门时只向 LVGL 报告释放。重新开门后，等到读到真实释放且本批样本
     * 已消费完，再允许下一次手势进入页面，避免旧手势在恢复时误点。
     */
    const rt_err_t touch_gate_rc = ui_runtime_install_touch_read_gate();
    if (touch_gate_rc != RT_EOK)
    {
        /* 保留具体安装错误，继续现有的 UI 启动流程。 */
        rt_kprintf("[UI][DISPLAY][TOUCH_GATE] rc=%d\n", (int)touch_gate_rc);
    }

    ui_display_set_gate_results(refresh_gate_rc, touch_gate_rc);
    /*
     * 首次运行 LVGL handler 前，先推进一轮显示控制，再同步两道门。
     * step() 回收已受理的亮度结果，按轮询周期读取策略目标，
     * 推进面板事务，并在满足条件时提交最新亮度目标。
     */
    ui_display_step(rt_tick_get());

    /*
     * 将渲染门同步到 LVGL。关门时暂停刷新并禁止登记新的无效区，
     * 开门时恢复无效区登记并请求一次全屏重绘。
     */
    ui_runtime_sync_lcd_refresh_gate();

    /*
     * 将输入门同步到触摸包装和页面。只在关门或开门时清理旧按压捕获，
     * 开门时记录恢复 tick，供事件消费者过滤恢复前排队的旧动作。
     */
    ui_runtime_sync_input_gate();

    /*
     * 第一次handler：
     * TODO 1：调用lv_timer_handler()。
     * TODO 2：归一化等待时间。
     * TODO 3：更新handler统计。
     */
    handler_return_ms=lv_task_handler();
    wait_ms=ui_runtime_normalize_wait(handler_return_ms);
    //更新handle统计信息
    ui_runtime_update_handler_stats(handler_return_ms,wait_ms);

    /*
     * TODO：
     * init_success加1；
     * 保存ready_tick；
     * state改为READY。
     */

    level = rt_hw_interrupt_disable();

    g_ui_runtime_context.stats.init_success++;
    g_ui_runtime_context.stats.ready_tick=rt_tick_get();
    g_ui_runtime_context.stats.state=UI_RUNTIME_STATE_READY;

    rt_hw_interrupt_enable(level);

    rt_kprintf("[UI][INIT][READY] runtime initialized\n");

    ui_runtime_publish_power_view();

    ui_runtime_notify(
        UI_RUNTIME_EVENT_READY,
        UI_FAILURE_NONE,
        RT_EOK);


    while (1)
    {

        /* 到期时读取一次 app 目标，随后继续正常处理 LVGL。 */
        ui_display_step(rt_tick_get());
        ui_runtime_sync_lcd_refresh_gate();
        ui_runtime_sync_input_gate();
        /*
        * 1. 运行LVGL定时处理器。
        *
        * 无论当前是否存在UI事件，每轮都必须回到这里，
        * 保证LVGL刷新、定时器和输入设备处理不会停止。
        */
        handler_return_ms=lv_task_handler();
        ui_runtime_publish_power_view();

        /*
        * 2. 将LVGL建议的等待时间限制在1～20 ms，
        * 并更新原有handler运行统计。
        */
        wait_ms=ui_runtime_normalize_wait(handler_return_ms);
        //更新handle统计信息
        ui_runtime_update_handler_stats(handler_return_ms,wait_ms);

        /*
        * 3. 将毫秒转换为RT-Thread tick。
        *
        * 在系统tick频率较低时，较小的毫秒值可能被转换成0，
        * 因此必须保证至少等待1 tick。
        */
        wait_ticks=rt_tick_from_millisecond(wait_ms);
        if (wait_ticks == 0)
        {
            wait_ticks = 1;
        }

        /*
        * 4. 等待第一条UI事件。
        *
        * 等待时间使用LVGL handler建议的时间：
        * - 有事件时，消息队列立即唤醒UI线程；
        * - 没有事件时，等待超时后重新运行LVGL handler；
        * - 禁止使用RT_WAITING_FOREVER。
        *
        * 该消息队列等待替代原来的rt_thread_mdelay()，
        * 不能在本轮末尾再进行一次相同延时。
        */
#if UI_HEALTH_PROBE_ENABLED
        /* 只缩短本轮队列等待，下一轮仍会正常推进显示和输入。 */
        wait_ticks = ui_health_service_probe(wait_ticks);
#endif
        result=rt_mq_recv(g_ui_event_queue,&message,sizeof(message),wait_ticks);
        if (result == RT_EOK)
        {
            /*
            * 5. 第一条事件已经成功出队。
            *
            * consumed、延迟、late、handled和handle_fail
            * 由ui_runtime_handle_event()统一更新。
            */
            ui_runtime_dispatch_message(&message);
            /*
            * 第一条已经处理，因此batch_count从1开始。
            * UI_EVENT_BATCH_MAX为4时，本轮最多再处理3条。
            */
            for (batch_count = 1;batch_count < UI_EVENT_BATCH_MAX;batch_count++)
            {
                /*
                * 后续事件使用非阻塞接收。
                *
                * 这样可以处理短时突发，但不会因为队列中持续有消息
                * 而长时间阻止下一次lv_task_handler()运行。
                */
                result = rt_mq_recv(g_ui_event_queue,&message,sizeof(message),0);

                if (result == RT_EOK)
                {
                    ui_runtime_dispatch_message(&message);
                }
                else if (result == -RT_ETIMEOUT)
                {
                    /*
                    * 队列已经为空。
                    * timeout=0时返回-RT_ETIMEOUT表示当前没有消息，
                    * 属于正常结束本轮批处理，不计入recv_fail。
                    */
                    break;
                }
                else
                {
                    /*
                    * 出现了除“队列为空”之外的接收错误。
                    * 记录错误后结束本轮批处理，让线程重新运行handler。
                    */
                    ui_runtime_stat_increment(
                        &g_ui_runtime_context.stats.recv_fail);

                    rt_kprintf(
                        "[UI][QUEUE][ERROR] "
                        "non-blocking receive failed: %d\n",
                        (int)result);

                    break;
                }
            }

        }
        else if (result == -RT_ETIMEOUT)
        {
            /*
            * 在LVGL建议的等待时间内没有收到UI事件。
            *
            * 这是正常运行路径：
            * 不增加recv_fail，直接进入下一轮handler。
            */
        }
        else
        {
            /*
            * 第一条消息的有限等待接收出现异常。
            * 不能把它当作普通队列为空。
            */
            ui_runtime_stat_increment(
                &g_ui_runtime_context.stats.recv_fail);

            rt_kprintf(
                "[UI][QUEUE][ERROR] receive failed: %d\n",
                (int)result);

            /*
            * 防止消息队列对象异常时立即反复返回错误，
            * 导致UI线程形成高速日志循环。
            */
            rt_thread_mdelay(UI_WAIT_MIN_MS);
        }

    }
}

/*
 * 简介：判断一条已出队的输入事件是否应被门控。
 * 输入：event 为已通过合法性检查的 UI 事件。
 * 返回值：RT_TRUE 表示消耗该事件并跳过页面分发，RT_FALSE 表示继续正常分发。
 * 说明：仅 UI 线程在事件分发前调用。使用恢复 tick 识别输入门打开前的旧动作。
 */
static rt_bool_t ui_runtime_should_suppress_input(const ui_event_t *event)
{
    /* 只门控会操作页面的输入。通知到达等业务事件继续正常分发。 */
    switch (event->type)
    {
        case UI_ACTION_HOME:
        case UI_ACTION_BACK:
        case UI_ACTION_OPEN_MENU:
        case UI_ACTION_SWIPE_LEFT:
        case UI_ACTION_SWIPE_RIGHT:
        case UI_ACTION_OPEN_DETAIL:
        case UI_ACTION_TOUCH_DIAG_ENABLE:
        case UI_ACTION_TOUCH_DIAG_DISABLE:
            break;

        case UI_ACTION_NOTICE_CLOSE:
            /* 只拦截触摸发起的关闭，保留非触摸来源的关闭语义。 */
            if (event->source != UI_EVENT_SOURCE_TOUCH)
            {
                return RT_FALSE;
            }
            break;

        default:
            return RT_FALSE;
    }

    /* 任一门关闭都拦截上述动作。业务事件已从上面的分支返回。 */
    const app_power_input_gate_t app_gate = app_power_input_gate_get();
    if (ui_display_input_blocked() || app_gate.blocked)
    {
        return RT_TRUE;
    }

    /* KEY1 可能先在 app 队列中等待一轮，按事件产生时间判定。 */
    const rt_tick_t input_tick = (event->source == UI_EVENT_SOURCE_KEY)
                               ? event->key_event_tick
                               : event->tick;

    /* 两个恢复时刻独立检查。OFF 提交前撤销时，可能只更新 App 的时刻。 */
    /* 无符号差值兼容回绕。同一 tick 按旧输入处理。 */
    const rt_bool_t old_for_ui = g_ui_input_gate.reopen_tick_valid &&
                                 (rt_tick_t)(g_ui_input_gate.reopen_tick - input_tick)
                                     < RT_TICK_MAX / 2U;
    const rt_bool_t old_for_app = app_gate.reopen_tick_valid &&
                                  (rt_tick_t)(app_gate.reopen_tick - input_tick)
                                      < RT_TICK_MAX / 2U;
    return old_for_ui || old_for_app;
}

/*
 * 简介：处理一条已出队的 UI 事件并标记预期取消。
 * 输入：event 为本轮事件，cancelled 为非空输出，用于标记输入门或触摸诊断模式主动忽略。
 * 返回值：处理成功或按规则忽略返回 RT_EOK，处理失败返回相应错误。
 * 说明：页面处理返回是 UI 事件的结案点。面板读回及首帧由显示监测路径确认。
 */
static rt_err_t ui_runtime_handle_event(const ui_event_t *event, bool *cancelled)
{

    rt_tick_t dequeue_tick;
    rt_tick_t complete_tick;
    rt_tick_t queue_latency_ticks;
    rt_tick_t complete_latency_ticks;
    rt_bool_t event_valid;
    rt_err_t handle_result;
    rt_bool_t input_suppressed = RT_FALSE;  //每条出队事件独立判断
    *cancelled = false;


    /*
     * 空指针不可能代表一条正常出队消息，
     * 因此不增加consumed。
     */
    if (event == RT_NULL)
    {
        ui_runtime_stat_increment(
            &g_ui_runtime_context.stats.invalid);

        return -RT_EINVAL;
    }

    /*
     * 使用无符号tick减法计算延迟。
     * 在事件延迟未超过tick计数周期的前提下，
     * 可以自然处理rt_tick_t回绕。
     */
    dequeue_tick = rt_tick_get();
    queue_latency_ticks = dequeue_tick - event->tick;

    /* 消费端再次进行防御性合法性检查。 */
    event_valid = ui_event_is_valid(event);

    if (event_valid != RT_TRUE)
    {
        /*
         * 非法事件不得进入ui_page，
         * 防止错误动作访问LVGL页面对象。
         */
        handle_result = -RT_EINVAL;
    }
    else if (ui_runtime_should_suppress_input(event))
    {
        /* 合法事件已消费，按门控策略忽略。继续走统一出队统计。 */
        handle_result = RT_EOK;
         /* 合法事件已消费。统一统计时按门控终态记账。 */
        input_suppressed = RT_TRUE;
        *cancelled = true;
    }
    else
    {
        /*
         * 事件合法，进入页面处理。
        * 其中触摸诊断事件需要特殊处理：
         */
        switch (event->type)
        {
#if UI_HEALTH_PROBE_ENABLED
        case UI_ACTION_HEALTH_PROBE:
            handle_result = RT_EOK;
            break;
#endif
        case UI_ACTION_TOUCH_DIAG_ENABLE:
            {
                ui_touch_diag_stats_t before;

                /* UI线程串行处理，先判断是否发生真正的启用转换。 */
                handle_result = ui_touch_diag_get_stats(&before);
                if (handle_result != RT_EOK)
                {
                    break;
                }

                if (before.enabled == RT_TRUE)
                {
                    /* 重复on保持幂等，不打断正在进行的诊断触摸。 */
                    break;
                }

                handle_result = ui_touch_diag_set_enabled(RT_TRUE);
                if (handle_result == RT_EOK)
                {
                    handle_result = ui_page_on_touch_diag_enabled();

                    if (handle_result != RT_EOK)
                    {
                        rt_kprintf(
                            "[UI][TOUCH][PRODUCT_CLEANUP_FAIL] error=%d\n",
                            (int)handle_result);
                    }
                }

                break;
            }
        case UI_ACTION_TOUCH_DIAG_DISABLE:
            handle_result = ui_touch_diag_set_enabled(RT_FALSE);

            // 触摸诊断界面关闭后，返回主界面
            if (handle_result == RT_EOK)
            {
                ui_event_t home_event = *event;

                home_event.type = UI_ACTION_HOME;
                home_event.value = 0;

                handle_result = ui_page_handle_event(&home_event);
            }
            break;

        case UI_ACTION_HOME:
        case UI_ACTION_BACK:
        case UI_ACTION_OPEN_MENU:
        case UI_ACTION_SWIPE_LEFT:
        case UI_ACTION_SWIPE_RIGHT:
        case UI_ACTION_OPEN_DETAIL:
            {
                ui_touch_diag_stats_t touch_stats;

                handle_result = ui_touch_diag_get_stats(&touch_stats);
                if (handle_result == RT_EOK)
                {
                    if (touch_stats.enabled == RT_TRUE)
                    {
                        *cancelled = true;
                    }
                    else
                    {
                        handle_result = ui_page_handle_event(event);
                    }
                }
                break;
            }
        case UI_ACTION_NOTICE_READY:
            {
                handle_result = ui_runtime_handle_notice_ready(event->value);

                break;
            }
        case UI_ACTION_NOTICE_CLOSE:
            handle_result = ui_page_notification_close(event->value, UI_NOTICE_CLOSE_MANUAL);
            break;
        default:
            handle_result = ui_page_handle_event(event);
            break;
        }
    }

    /*
     * 重要：页面处理函数返回后，页面可见性和current_page
     * 才已经完成项目侧状态提交。
     *
     * 这不是AMOLED物理扫描完成时间。
     */
    complete_tick = rt_tick_get();
    complete_latency_ticks = complete_tick - event->tick;

    ui_runtime_update_event_stats(
        event,
        queue_latency_ticks,
        complete_latency_ticks,
        event_valid,
        input_suppressed,
        handle_result);

    /*
     * TEST来源可能由压力测试大量产生，避免日志过密。
     */
    if ((event_valid == RT_TRUE) &&
        (event->source != UI_EVENT_SOURCE_TEST))
    {
        rt_kprintf(
            "[UI][INPUT] source=%d action=%d "
            "queue_ticks=%u complete_ticks=%u result=%d suppressed=%d\n",
            (int)event->source,
            (int)event->type,
            (unsigned int)queue_latency_ticks,
            (unsigned int)complete_latency_ticks,
            (int)handle_result,
            (int)input_suppressed);
    }
    return handle_result;

}


/* 简介：统一更新一条已出队UI事件的统计信息
 * 输入：
 *     latency_ticks：事件从产生到UI线程消费的延迟tick数
 *     event_valid：事件类型、来源和载荷是否合法
 *     handle_result：页面事件处理函数的返回值
 * 返回值：无
 *
 * 说明：
 * 1. 本函数只针对已经由rt_mq_recv()成功取出的事件调用；
 * 2. 因此无论事件是否合法，consumed都需要增加；
 * 3. 非法事件不进入页面处理成功/失败统计；
 * 4. 所有关联字段在同一个短临界区中更新，避免查询到半更新状态。
 */
static void ui_runtime_update_event_stats(
    const ui_event_t *event,
    rt_tick_t queue_latency_ticks,
    rt_tick_t complete_latency_ticks,
    rt_bool_t event_valid,
    rt_bool_t input_suppressed,
    rt_err_t handle_result)
{
    rt_base_t level;
    rt_tick_t late_threshold_ticks;

    /*
     * 将100 ms阈值转换成当前RT-Thread tick。
     * 不直接假设1 tick等于1 ms。
     */
    late_threshold_ticks =
        rt_tick_from_millisecond(UI_EVENT_LATE_MS);

    /*
     * 在低tick频率配置下，毫秒转换理论上可能得到0。
     * 至少使用1 tick，避免所有非零延迟都被误判为超时。
     */
    if (late_threshold_ticks == 0)
    {
        late_threshold_ticks = 1;
    }

    /*
     * 以下字段属于同一条事件的统计结果，
     * 必须在同一个短临界区内完成更新。
     *
     * 临界区内只进行整数比较和赋值：
     * 不打印日志；
     * 不调用消息队列；
     * 不调用LVGL；
     * 不执行可能阻塞的函数。
     */
    level = rt_hw_interrupt_disable();

    /*
     * 调用本函数意味着消息已经成功从ui_evt中取出。
     * 即使消息内容非法，也属于已消费消息。
     */
    g_ui_runtime_context.stats.consumed++;

    /* 保存最近一次事件的排队延迟。 */
    g_ui_runtime_context.stats.last_latency_ticks =queue_latency_ticks;

    /* 更新启动以来观测到的最大排队延迟。 */
    if (queue_latency_ticks >
        g_ui_runtime_context.stats.max_latency_ticks)
    {
        g_ui_runtime_context.stats.max_latency_ticks =
            queue_latency_ticks;
    }

    if (event_valid == RT_TRUE)
    {
        g_ui_runtime_context.stats.last_action = event->type;
        g_ui_runtime_context.stats.last_source = event->source;

        g_ui_runtime_context.stats.last_complete_latency_ticks =
            complete_latency_ticks;

        if (complete_latency_ticks >
            g_ui_runtime_context.stats.max_complete_latency_ticks)
        {
            g_ui_runtime_context.stats.max_complete_latency_ticks =
                complete_latency_ticks;
        }
    }
    /*
     * 超过约定的100 ms阈值时增加late。
     * 事件超时只用于诊断，不表示必须丢弃该事件。
     */
    if (queue_latency_ticks > late_threshold_ticks)
    {
        g_ui_runtime_context.stats.late++;
    }

    if (event_valid != RT_TRUE)
    {
        /*
         * 消费端的防御性校验失败。
         * 不把非法事件计入handled或handle_fail。
         */
        g_ui_runtime_context.stats.invalid++;
    }
    else if (input_suppressed == RT_TRUE)
    {
        g_ui_runtime_context.stats.input_suppressed++;
    }
    else if (handle_result == RT_EOK)
    {
        /* 合法事件已经由ui_page成功处理。 */
        g_ui_runtime_context.stats.handled++;
    }
    else
    {
        /* 合法事件进入页面层，但页面处理失败。 */
        g_ui_runtime_context.stats.handle_fail++;
    }

    rt_hw_interrupt_enable(level);
}


/* 简介：页面动作回调函数，将用户动作转换为UI事件并投递到事件队列。
 * 输入：action：用户动作
 *        request_tick：请求时间戳
 *        user_data：用户数据
 * 返回值：无
 */
static rt_err_t ui_runtime_page_action_handler(ui_action_t action,rt_tick_t request_tick, rt_uint32_t value, void *user_data)
{
    ui_event_t event = {0};

    (void)user_data;

    if ((action <= UI_ACTION_NONE) ||
        (action >= UI_ACTION_COUNT))
    {
        return -RT_EINVAL;
    }

    event.type = action;
    event.source = UI_EVENT_SOURCE_TOUCH;
    event.tick = request_tick;
    event.value = value;

    /*
     * 即使当前调用者就是UI线程，也只进行非阻塞投递。
     * 页面切换将在当前LVGL回调返回后由UI消费点执行。
     */
    return ui_event_post(&event);
}

/* 简介：线程安全地增加一个32位统计计数
 * 输入：counter：需要递增的统计字段
 * 返回值：无
 */
static void ui_runtime_stat_increment(rt_uint32_t *counter)
{
    rt_base_t level;

    if (counter == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    (*counter)++;
    rt_hw_interrupt_enable(level);
}


/*简介：保存ui的第一次错误
  输入：stage：错误字段
        rt_err_t：错误类型
  返回值：无
*/
static void ui_runtime_record_error(ui_failure_stage_t stage,rt_err_t error)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    if((g_ui_runtime_context.stats.failure_stage==UI_FAILURE_NONE)&&(error!=RT_EOK))
    {
        g_ui_runtime_context.stats.last_error=error;
        g_ui_runtime_context.stats.failure_stage=stage;
    }

    rt_hw_interrupt_enable(level);
}

/*简介：设置ui运行状态
  输入：state：新的运行状态
  返回值：无
*/
static void ui_runtime_set_state(ui_runtime_state_t state)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    if(state>=UI_RUNTIME_STATE_COUNT)
    {
        rt_hw_interrupt_enable(level);
        rt_kprintf("[UI][ERR] ui_runtime_set_state called with invalid state=%d\n",(int)state);
        return;
    }
    g_ui_runtime_context.stats.state = state;

    rt_hw_interrupt_enable(level);
}

/*简介：生命周期通知
  输入：event：事件类型
        stage：错误阶段
        error：错误码
  返回值：无
*/
static rt_err_t ui_runtime_notify(
    ui_runtime_event_t event,
    ui_failure_stage_t stage,
    rt_err_t error)
{
    ui_runtime_event_handler_t handler;
    void *user_data;
    rt_base_t level;
    rt_err_t result;

    result=RT_EOK;
    level = rt_hw_interrupt_disable();

    /*
     * TODO：
     * 取得g_ui_event_handler和g_ui_event_user_data快照。
     */
    handler = g_ui_runtime_context.g_ui_event_handler;
    user_data = g_ui_runtime_context.g_ui_event_user_data;

    rt_hw_interrupt_enable(level);

    if (handler == RT_NULL)
    {
        rt_kprintf("[UI][EVENT][WARN] handler not registered\n");
        return -RT_ERROR;
    }

    /*
     * TODO：
     * 调用handler(event, stage, error, user_data)。
     * 检查返回值。
     * 投递失败只打印日志，不覆盖LVGL初始化的第一处错误。
     */
    result=handler(event,stage,error,user_data);
    if(result!=RT_EOK)
    {

        rt_kprintf("[UI][EVENT][error] Message delivery failed!! event:%d stage:%d result:%d\n",event,stage,result);
        return result;
    }

    return RT_EOK;

}

/*简介：归一化等待时间
  输入：handler_return_ms：等待时间ms
  返回值：无
*/
static rt_uint32_t ui_runtime_normalize_wait(
    rt_uint32_t handler_return_ms)
{
    rt_uint32_t wait_ms;

    if (handler_return_ms == 0U)
    {
        wait_ms = UI_WAIT_MIN_MS;
    }
    else if (handler_return_ms == LV_NO_TIMER_READY)
    {
        wait_ms = UI_WAIT_MAX_MS;
    }
    else if (handler_return_ms > UI_WAIT_MAX_MS)
    {
        wait_ms = UI_WAIT_MAX_MS;
    }
    else
    {
        wait_ms = handler_return_ms;
    }

    return wait_ms;

}

/*简介：更新handler统计
  输入：handler_return_ms上一次处理器调用返回耗时
        wait_ms:         上一次处理器调用等待耗时
  返回值：无
*/
static void ui_runtime_update_handler_stats(
    rt_uint32_t handler_return_ms,
    rt_uint32_t wait_ms)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    /*
     * TODO 1：
     * handler_count加1。
     */
    g_ui_runtime_context.stats.handler_count++;
    /*
     * TODO 2：
     * 保存last_handler_return_ms和last_wait_ms。
     */
    g_ui_runtime_context.stats.last_handler_return_ms=handler_return_ms;
    g_ui_runtime_context.stats.last_wait_ms=wait_ms;

    /*
     * TODO 3：
     * 如果这是第一个等待样本：
     *     min_wait_ms = wait_ms；
     *     max_wait_ms = wait_ms；
     *     g_ui_wait_sample_valid = RT_TRUE。
     *
     * 否则分别更新min和max。
     */
    if (g_ui_runtime_context.g_ui_wait_sample_valid==RT_FALSE)
    {
        g_ui_runtime_context.stats.max_wait_ms=wait_ms;
        g_ui_runtime_context.stats.min_wait_ms=wait_ms;
        g_ui_runtime_context.g_ui_wait_sample_valid=RT_TRUE;
    }
    else
    {
        if(wait_ms>g_ui_runtime_context.stats.max_wait_ms)
        {
            g_ui_runtime_context.stats.max_wait_ms=wait_ms;
        }
        else if(wait_ms<g_ui_runtime_context.stats.min_wait_ms)
        {
            g_ui_runtime_context.stats.min_wait_ms=wait_ms;
        }
    }

    rt_hw_interrupt_enable(level);
}

/*简介：捕获显示信息
  输入：无
  返回值：rt_err_t：错误类型
*/
static rt_err_t ui_runtime_capture_display_info(void)
{
    lv_disp_t *display;
    lv_disp_draw_buf_t *draw_buf;
    rt_uint16_t hor_res;
    rt_uint16_t ver_res;
    rt_base_t level;

    display = lv_disp_get_default();
    if (display == RT_NULL)
    {
        ui_runtime_record_error(
            UI_FAILURE_DEFAULT_DISPLAY,
            -RT_ERROR);
        rt_kprintf("[UI][error] lv_disp_get_default failed!!\n");
        return -RT_ERROR;
    }

    draw_buf = lv_disp_get_draw_buf(display);
    if ((draw_buf == RT_NULL) ||
        (draw_buf->buf1 == RT_NULL))
    {
        ui_runtime_record_error(
            UI_FAILURE_DRAW_BUFFER,
            -RT_ERROR);
        rt_kprintf("[UI][error] lv_disp_get_draw_buf failed!!\n");
        return -RT_ERROR;
    }

    /*
     * TODO 1：
     * 使用LVGL接口取得水平和垂直分辨率。
     */
    hor_res=lv_disp_get_hor_res(display);
    ver_res=lv_disp_get_ver_res(display);
    if ((hor_res != UI_EXPECTED_WIDTH) ||
        (ver_res != UI_EXPECTED_HEIGHT))
    {
        ui_runtime_record_error(
            UI_FAILURE_RESOLUTION,
            -RT_ERROR);
        rt_kprintf("[UI][error] lv_disp_get_hor_res&ver_res failed!!\n");
        return -RT_ERROR;
    }

    level = rt_hw_interrupt_disable();

    /*
     * TODO 2：
     * 保存：
     * display
     * draw_buf
     * draw_buf->buf1
     * draw_buf->buf2
     * draw_buf->size
     * draw_buf->size * sizeof(lv_color_t)
     * hor_res
     * ver_res
     */
    g_ui_runtime_context.stats.display=display;

    g_ui_runtime_context.stats.draw_buf=draw_buf;
    g_ui_runtime_context.stats.buf1=draw_buf->buf1;
    g_ui_runtime_context.stats.buf2=draw_buf->buf2;
    g_ui_runtime_context.stats.draw_buf_pixels=draw_buf->size;
    g_ui_runtime_context.stats.draw_buf_bytes=draw_buf->size*sizeof(lv_color_t);

    g_ui_runtime_context.stats.hor_res=hor_res;
    g_ui_runtime_context.stats.ver_res=ver_res;

    rt_hw_interrupt_enable(level);

    /*
     * TODO 3：
     * 退出临界区后打印缓冲地址、像素数、字节数和分辨率。
     */
    rt_kprintf("[UI][INFO] draw buf  : buf1=%p buf2=%p\n",
               g_ui_runtime_context.stats.buf1,
               g_ui_runtime_context.stats.buf2);
    rt_kprintf("[UI][INFO] draw size : pixels=%u bytes=%u\n",
               (unsigned int)g_ui_runtime_context.stats.draw_buf_pixels,
               (unsigned int)g_ui_runtime_context.stats.draw_buf_bytes);
    rt_kprintf("[UI][INFO] resolution: %ux%u\n",
               (unsigned int)g_ui_runtime_context.stats.hor_res,
               (unsigned int)g_ui_runtime_context.stats.ver_res);

    return RT_EOK;
}

/*简介：ui线程失败处理
  输入：stage：错误字段
        error：错误类型
  返回值：rt_err_t：错误类型
*/
static void ui_runtime_thread_fail(
    ui_failure_stage_t stage,
    rt_err_t error)
{
    rt_base_t level;

    ui_runtime_record_error(stage, error);

    level = rt_hw_interrupt_disable();

    /*
     * TODO:
     * init_fail加1；
     * state改为UI_RUNTIME_FAILED。
     */
    g_ui_runtime_context.stats.init_fail++;
    g_ui_runtime_context.stats.state=UI_RUNTIME_STATE_FAILED;

    rt_hw_interrupt_enable(level);

    /*
     * TODO：
     * 打印stage和error。
     * 通知UI_RUNTIME_EVENT_FAILED。
     */

    rt_kprintf(
        "[UI][INIT][ERROR] stage=%d error=%d\n",
        (int)stage,
        (int)error);

    ui_runtime_notify(UI_RUNTIME_EVENT_FAILED,stage,error);

    /*
     * 本函数既可能由app初始化线程调用，也可能由UI线程调用。
     * 因此这里不脱离线程、不删除队列、不关闭LCD。
     *
     * UI线程中的调用者随后直接return，使线程自然结束；
     * FAILED状态会阻止新的UI事件进入队列。
     */
}

/*简介：ui事件合法性检查
  输入：event：ui事件
  返回值：rt_err_t：错误类型
*/
static rt_bool_t ui_event_is_valid(const ui_event_t *event)
{

    if (event == RT_NULL ||
        event->source < UI_EVENT_SOURCE_APP ||
        event->source >= UI_EVENT_SOURCE_COUNT)
    {
        return RT_FALSE;
    }

    switch (event->type)
    {
#if UI_HEALTH_PROBE_ENABLED
    case UI_ACTION_HEALTH_PROBE:
        return event->source == UI_EVENT_SOURCE_TEST && event->value == 0U;
#endif
    case UI_ACTION_HOME:
    case UI_ACTION_BACK:
    case UI_ACTION_OPEN_MENU:
    case UI_ACTION_TOUCH_DIAG_ENABLE:
    case UI_ACTION_TOUCH_DIAG_DISABLE:
        return event->value == 0U;

    case UI_ACTION_SWIPE_LEFT:
    case UI_ACTION_SWIPE_RIGHT:
        return event->value == (rt_uint32_t)UI_PAGE_WATCHFACE ||
               event->value == (rt_uint32_t)UI_PAGE_MOTION ||
               event->value == (rt_uint32_t)UI_PAGE_RECENT_NOTIFICATIONS;

    case UI_ACTION_OPEN_DETAIL:
        return event->value == (rt_uint32_t)UI_PAGE_SENSOR_DIAG ||
               event->value == (rt_uint32_t)UI_PAGE_SETTINGS ||
               event->value == (rt_uint32_t)UI_PAGE_SYSTEM_INFO;

    case UI_ACTION_REFRESH_STATUS:
        return RT_TRUE;

    case UI_ACTION_NOTICE_READY:
    case UI_ACTION_NOTICE_CLOSE:
        return event->value != 0U;

    default:
        return RT_FALSE;
    }

}

/*简介：ui队列清理函数
        只用于UI线程尚未成功启动时的初始化失败清理。
         UI线程已经运行后，不得由通用失败函数异步删除队列。
  输入：无
  返回值：无
*/
static void ui_runtime_release_event_queue(void)
{
    rt_mq_t queue;
    rt_base_t level;

    level = rt_hw_interrupt_disable();

    queue = g_ui_event_queue;
    g_ui_event_queue = RT_NULL;
    g_ui_runtime_context.g_ui_event_queue_ready = RT_FALSE;

    rt_hw_interrupt_enable(level);

    if (queue != RT_NULL)
    {
        (void)rt_mq_delete(queue);
    }

}

 /* 简介：记录一次成功投递的UI事件，并更新最大未完成事件数。
  输入：event：成功投递的UI事件
  返回值：无
*/
static void ui_runtime_record_post_success(const ui_event_t *event)
{
    rt_uint32_t inflight;
    rt_base_t level;

    if (event == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();

    g_ui_runtime_context.stats.posted++;

    /*
     * consumed在事件处理完成后增加，因此inflight包含：
     * 1. 仍在队列中的事件；
     * 2. 已经出队但尚未完成处理的一条事件。
     */
    inflight =
        g_ui_runtime_context.stats.posted -
        g_ui_runtime_context.stats.consumed;

    if (inflight > g_ui_runtime_context.stats.max_inflight)
    {
        g_ui_runtime_context.stats.max_inflight = inflight;
    }

    rt_hw_interrupt_enable(level);
}

#ifdef RT_USING_FINSH

/*
 * 简介：受控验证UI消息队列满路径和压力后恢复能力
 *
 * 测试过程：
 * 1. 确认UI已经READY且队列为空；
 * 2. 锁住调度，在UI线程无法消费期间连续发布16条事件；
 * 3. 深度8的队列应当接受8条并安全丢弃8条；
 * 4. 恢复调度，等待成功发布的事件全部被消费；
 * 5. 再发布一条HOME事件，验证队列和页面处理已经恢复。
 *
 * 注意：
 * - 临界区内不打印、不延时、不调用LVGL；
 * - 所有发送均通过公开的ui_event_post()；
 * - 不直接访问或修改消息队列内部链表。
 */
static int ui_event_stress(void)
{
    ui_runtime_stats_t before;
    ui_runtime_stats_t after_burst;
    ui_runtime_stats_t after_drain;
    ui_runtime_stats_t final_stats;
    ui_event_t event = {0};
    rt_err_t result;
    rt_uint32_t index;
    rt_uint32_t send_success;
    rt_uint32_t send_full;
    rt_uint32_t send_other_fail;
    rt_uint32_t attempts_delta;
    rt_uint32_t posted_delta;
    rt_uint32_t consumed_delta;
    rt_uint32_t dropped_delta;
    rt_uint32_t recovery_posted_delta;
    rt_uint32_t recovery_consumed_delta;
    rt_tick_t start_tick;
    rt_tick_t timeout_ticks;
    rt_bool_t drained;
    rt_bool_t recovered;
    rt_bool_t burst_result_ok;

    result = ui_runtime_get_stats(&before);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] get initial stats failed: %d\n",
            (int)result);

        return (int)result;
    }

    if (before.state != UI_RUNTIME_STATE_READY)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] UI is not ready: state=%d\n",
            (int)before.state);

        return -RT_EBUSY;
    }

    if ((before.queue_ready != RT_TRUE) ||
        (before.event_queue == RT_NULL))
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] queue is not ready: "
            "queue=%p ready=%u\n",
            before.event_queue,
            (unsigned int)before.queue_ready);

        return -RT_ERROR;
    }

    /*
     * 测试开始前要求队列为空。
     * 避免已有正常业务事件改变预期的8成功、8丢弃结果。
     */
    if (before.posted != before.consumed)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] queue is not empty: "
            "posted=%u consumed=%u pending=%u\n",
            (unsigned int)before.posted,
            (unsigned int)before.consumed,
            (unsigned int)(before.posted - before.consumed));

        return -RT_EBUSY;
    }

    send_success = 0;
    send_full = 0;
    send_other_fail = 0;

    event.type = UI_ACTION_REFRESH_STATUS;
    event.source = UI_EVENT_SOURCE_TEST;
    event.tick = 0;
    event.value = 0;

    /*
     * 锁住调度但不长时间关闭硬件中断。
     *
     * ui_event_post()仍可执行非阻塞rt_mq_send()，
     * 但UI线程在rt_exit_critical()前不能运行和消费消息，
     * 因而可以确定性填满深度为8的队列。
     */
    rt_enter_critical();

    for (index = 0;
         index < UI_EVENT_STRESS_ATTEMPTS;
         index++)
    {
        event.tick = rt_tick_get();
        event.value = index;

        result = ui_event_post(&event);

        if (result == RT_EOK)
        {
            send_success++;
        }
        else if (result == -RT_EFULL)
        {
            send_full++;
        }
        else
        {
            send_other_fail++;
        }
    }

    /*
     * 必须先恢复调度，再打印日志或等待UI线程消费。
     */
    rt_exit_critical();

    result = ui_runtime_get_stats(&after_burst);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] get burst stats failed: %d\n",
            (int)result);

        return (int)result;
    }

    attempts_delta =
        after_burst.post_attempt - before.post_attempt;
    posted_delta =
        after_burst.posted - before.posted;
    dropped_delta =
        after_burst.dropped - before.dropped;

    rt_kprintf(
        "[UI][STRESS] burst attempts=%u "
        "success=%u full=%u other_fail=%u\n",
        (unsigned int)UI_EVENT_STRESS_ATTEMPTS,
        (unsigned int)send_success,
        (unsigned int)send_full,
        (unsigned int)send_other_fail);

    rt_kprintf(
        "[UI][STRESS] counter delta: "
        "attempts=%u posted=%u dropped=%u\n",
        (unsigned int)attempts_delta,
        (unsigned int)posted_delta,
        (unsigned int)dropped_delta);

    burst_result_ok = RT_TRUE;

    if (attempts_delta != UI_EVENT_STRESS_ATTEMPTS)
    {
        burst_result_ok = RT_FALSE;
    }

    if (send_success != UI_EVENT_QUEUE_DEPTH)
    {
        burst_result_ok = RT_FALSE;
    }

    if (send_full !=
        (UI_EVENT_STRESS_ATTEMPTS -
         UI_EVENT_QUEUE_DEPTH))
    {
        burst_result_ok = RT_FALSE;
    }

    if (send_other_fail != 0U)
    {
        burst_result_ok = RT_FALSE;
    }

    if (posted_delta != send_success)
    {
        burst_result_ok = RT_FALSE;
    }

    if (dropped_delta != send_full)
    {
        burst_result_ok = RT_FALSE;
    }

    /*
     * 恢复调度后，等待本轮成功发布的消息全部消费。
     */
    timeout_ticks =
        rt_tick_from_millisecond(
            UI_EVENT_STRESS_TIMEOUT_MS);

    if (timeout_ticks == 0)
    {
        timeout_ticks = 1;
    }

    start_tick = rt_tick_get();
    drained = RT_FALSE;

    while ((rt_tick_get() - start_tick) <
           timeout_ticks)
    {
        result = ui_runtime_get_stats(&after_drain);
        if (result != RT_EOK)
        {
            rt_kprintf(
                "[UI][STRESS][ERROR] "
                "get drain stats failed: %d\n",
                (int)result);

            return (int)result;
        }

        consumed_delta =
            after_drain.consumed - before.consumed;

        if (consumed_delta >= send_success)
        {
            drained = RT_TRUE;
            break;
        }

        rt_thread_mdelay(
            UI_EVENT_STRESS_POLL_MS);
    }

    if (drained != RT_TRUE)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] drain timeout: "
            "expected=%u consumed_delta=%u\n",
            (unsigned int)send_success,
            (unsigned int)(
                after_drain.consumed -
                before.consumed));

        return -RT_ETIMEOUT;
    }

    consumed_delta =
        after_drain.consumed - before.consumed;

    rt_kprintf(
        "[UI][STRESS] drain complete: "
        "posted_delta=%u consumed_delta=%u "
        "handler_delta=%u\n",
        (unsigned int)posted_delta,
        (unsigned int)consumed_delta,
        (unsigned int)(
            after_drain.handler_count -
            before.handler_count));

    if (consumed_delta != send_success)
    {
        burst_result_ok = RT_FALSE;
    }

    if (after_drain.posted !=
        after_drain.consumed)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "queue did not return to empty: "
            "posted=%u consumed=%u\n",
            (unsigned int)after_drain.posted,
            (unsigned int)after_drain.consumed);

        burst_result_ok = RT_FALSE;
    }

    if (after_drain.handler_count <=
        before.handler_count)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "handler_count did not increase\n");

        burst_result_ok = RT_FALSE;
    }

    /*
     * 压力结束后再发布一条正常HOME事件。
     * 屏幕最终应显示“UI HOME”。
     */
    event.type = UI_ACTION_HOME;
    event.source = UI_EVENT_SOURCE_TEST;
    event.tick = rt_tick_get();
    event.value = 0;

    result = ui_event_post(&event);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "recovery HOME post failed: %d\n",
            (int)result);

        return (int)result;
    }

    start_tick = rt_tick_get();
    recovered = RT_FALSE;

    while ((rt_tick_get() - start_tick) <
           timeout_ticks)
    {
        result = ui_runtime_get_stats(&final_stats);
        if (result != RT_EOK)
        {
            rt_kprintf(
                "[UI][STRESS][ERROR] "
                "get recovery stats failed: %d\n",
                (int)result);

            return (int)result;
        }

        if (final_stats.consumed >
            after_drain.consumed)
        {
            recovered = RT_TRUE;
            break;
        }

        rt_thread_mdelay(
            UI_EVENT_STRESS_POLL_MS);
    }

    if (recovered != RT_TRUE)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "recovery HOME consume timeout\n");

        return -RT_ETIMEOUT;
    }

    recovery_posted_delta =
        final_stats.posted -
        after_drain.posted;
    recovery_consumed_delta =
        final_stats.consumed -
        after_drain.consumed;

    rt_kprintf(
        "[UI][STRESS] recovery: "
        "posted_delta=%u consumed_delta=%u "
        "dropped_delta=%u\n",
        (unsigned int)recovery_posted_delta,
        (unsigned int)recovery_consumed_delta,
        (unsigned int)(
            final_stats.dropped -
            after_drain.dropped));

    if ((recovery_posted_delta != 1U) ||
        (recovery_consumed_delta != 1U) ||
        (final_stats.dropped !=
         after_drain.dropped))
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "recovery counters do not match\n");

        return -RT_ERROR;
    }

    if (final_stats.posted !=
        final_stats.consumed)
    {
        rt_kprintf(
            "[UI][STRESS][ERROR] "
            "pending event remains after recovery\n");

        return -RT_ERROR;
    }

    if (burst_result_ok != RT_TRUE)
    {
        rt_kprintf(
            "[UI][STRESS][FAIL] "
            "burst result does not match "
            "depth=%u attempts=%u\n",
            (unsigned int)UI_EVENT_QUEUE_DEPTH,
            (unsigned int)UI_EVENT_STRESS_ATTEMPTS);

        return -RT_ERROR;
    }

    rt_kprintf(
        "[UI][STRESS][PASS] "
        "success=%u dropped=%u consumed=%u "
        "recovery=ok\n",
        (unsigned int)send_success,
        (unsigned int)send_full,
        (unsigned int)consumed_delta);

    return 0;
}

#endif

/*简介：shell函数
  输入：无
  返回值：rt_err_t：错误类型
*/
static int ui_stats(void)
{
    ui_runtime_stats_t stats;
    ui_page_stats_t ui_page_stats;
    ui_sensor_diag_stats_t sensor_diag_stats;
    rt_err_t result;

    rt_uint32_t pending;
    rt_uint32_t inflight;
    result = ui_runtime_get_stats(&stats);

    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][STATS][ERROR] get stats failed: %d\n",
            (int)result);
        return (int)result;
    }

    /*
     * 只复制诊断页值类型统计。
     * 本命令不读取或修改任何LVGL对象。
     */
    result =ui_page_get_sensor_diag_stats(&sensor_diag_stats);

    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][SENSOR_DIAG][ERROR] "
            "get stats failed: %d\n",
            (int)result);

        return (int)result;
    }

    rt_kprintf(
        "[UI][STATS] state=%d thread=%p ready_tick=%u\n",
        (int)stats.state,
        stats.thread,
        (unsigned int)stats.ready_tick);

    rt_kprintf(
        "[UI][STATS] init_attempt=%u init_success=%u init_fail=%u\n",
        (unsigned int)stats.init_attempt,
        (unsigned int)stats.init_success,
        (unsigned int)stats.init_fail);

    rt_kprintf(
        "[UI][STATS] handler_count=%u "
        "last_return=%u last_wait=%u min_wait=%u max_wait=%u\n",
        (unsigned int)stats.handler_count,
        (unsigned int)stats.last_handler_return_ms,
        (unsigned int)stats.last_wait_ms,
        (unsigned int)stats.min_wait_ms,
        (unsigned int)stats.max_wait_ms);

    rt_kprintf(
        "[UI][STATS] failure_stage=%d last_error=%d\n",
        (int)stats.failure_stage,
        (int)stats.last_error);

    rt_kprintf(
        "[UI][STATS] display=%p draw_buf=%p buf1=%p buf2=%p\n",
        stats.display,
        stats.draw_buf,
        stats.buf1,
        stats.buf2);

    rt_kprintf(
        "[UI][STATS] pixels=%u bytes=%u resolution=%ux%u\n",
        (unsigned int)stats.draw_buf_pixels,
        (unsigned int)stats.draw_buf_bytes,
        (unsigned int)stats.hor_res,
        (unsigned int)stats.ver_res);


    /*
     * 正常稳定状态应当posted >= consumed。
     * 并发查询瞬间可能观察到消费者先更新的短暂窗口，
     * 因此这里避免无符号减法下溢。
     */
    if (stats.posted >= stats.consumed)
    {
        pending = stats.posted - stats.consumed;
    }
    else
    {
        pending = 0;
    }
    /*
     * inflight和pending在本命令中使用同一安全语义。
     * 避免并发读取瞬间发生无符号下溢。
     */
    inflight = pending;

    rt_kprintf(
        "[UI][EVENT] queue=%p ready=%u depth=%u\n",
        stats.event_queue,
        (unsigned int)stats.queue_ready,
        (unsigned int)stats.queue_depth);

    rt_kprintf(
        "[UI][EVENT] attempts=%u posted=%u "
        "consumed=%u pending=%u\n",
        (unsigned int)stats.post_attempt,
        (unsigned int)stats.posted,
        (unsigned int)stats.consumed,
        (unsigned int)pending);

    rt_kprintf(
        "[UI][EVENT] dropped=%u invalid=%u "
        "handled=%u handle_fail=%u\n",
        (unsigned int)stats.dropped,
        (unsigned int)stats.invalid,
        (unsigned int)stats.handled,
        (unsigned int)stats.handle_fail);
    /* 从同一份统计快照输出输入门的累计拦截次数。 */
    rt_kprintf(
        "[UI][EVENT] input_suppressed=%u\n",
        (unsigned int)stats.input_suppressed);

        rt_kprintf(
        "[UI][EVENT] late=%u recv_fail=%u "
        "last_latency_ticks=%u max_latency_ticks=%u\n",
        (unsigned int)stats.late,
        (unsigned int)stats.recv_fail,
        (unsigned int)stats.last_latency_ticks,
        (unsigned int)stats.max_latency_ticks);

    result = ui_page_get_stats(&ui_page_stats);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[UI][STATS][ERROR] ui page get stats failed: %d\n",
            (int)result);
        return (int)result;
    }

    rt_kprintf("[UI][PAGE] created=%d current=%d\n",
               (int)ui_page_stats.created,
               (int)ui_page_stats.current_page);

    rt_kprintf("[UI][PAGE] create attempt=%u success=%u fail=%u\n",
               (unsigned int)ui_page_stats.create_attempt,
               (unsigned int)ui_page_stats.create_success,
               (unsigned int)ui_page_stats.create_fail);

    rt_kprintf("[UI][PAGE] switch attempt=%u success=%u fail=%u noop=%u\n",
               (unsigned int)ui_page_stats.switch_attempt,
               (unsigned int)ui_page_stats.switch_success,
               (unsigned int)ui_page_stats.switch_fail,
               (unsigned int)ui_page_stats.switch_noop);

    rt_kprintf(
                "[UI][QUEUE] posted=%u consumed=%u dropped=%u "
                "inflight=%u max_inflight=%u\n",
                (unsigned int)stats.posted,
                (unsigned int)stats.consumed,
                (unsigned int)stats.dropped,
                (unsigned int)inflight,
                (unsigned int)stats.max_inflight);

    rt_kprintf(
                "[UI][LATENCY] source=%d action=%d "
                "queue_last=%u queue_max=%u "
                "complete_last=%u complete_max=%u\n",
                (int)stats.last_source,
                (int)stats.last_action,
                (unsigned int)stats.last_latency_ticks,
                (unsigned int)stats.max_latency_ticks,
                (unsigned int)stats.last_complete_latency_ticks,
                (unsigned int)stats.max_complete_latency_ticks);
    /*
     * timer、可见刷新和隐藏跳过用于证明：
     * 页面隐藏时UI没有持续读取快照或更新对象。
     */
    rt_kprintf(
        "[UI][SENSOR_DIAG] "
        "timer=%u visible=%u hidden_skip=%u\n",
        (unsigned int)
            sensor_diag_stats.timer_fire_count,
        (unsigned int)
            sensor_diag_stats.visible_refresh_count,
        (unsigned int)
            sensor_diag_stats.hidden_skip_count);

    /*
     * snapshot_success/failure描述内存快照接口结果。
     * 它们不等同于底层I2C事务成功或失败次数。
     */
    rt_kprintf(
        "[UI][SENSOR_DIAG] "
        "snapshot_ok=%u snapshot_fail=%u "
        "last_error=%d\n",
        (unsigned int)
            sensor_diag_stats.snapshot_success_count,
        (unsigned int)
            sensor_diag_stats.snapshot_failure_count,
        (int)
            sensor_diag_stats.last_snapshot_error);

    /*
     * UI最多以2Hz显示最新状态。
     * 两次刷新之间的高频sensor发布由快照语义自然合并，
     * 不会逐条塞入8槽ui_evt队列。
     */
    rt_kprintf(
        "[UI][SENSOR_DIAG] "
        "render=%u unchanged=%u coalesced=%u "
        "last_publish=%u\n",
        (unsigned int)
            sensor_diag_stats.render_count,
        (unsigned int)
            sensor_diag_stats.unchanged_skip_count,
        (unsigned int)
            sensor_diag_stats.coalesced_publish_count,
        (unsigned int)
            sensor_diag_stats.last_publish_seq);

    /*
     * copy_ticks是取得一致快照的代码耗时；
     * render_ticks是更新LVGL对象的代码耗时；
     * 两者都不是AMOLED物理出屏延迟。
     */
    rt_kprintf(
        "[UI][SENSOR_DIAG] "
        "copy_ticks last=%u max=%u "
        "render_ticks last=%u max=%u\n",
        (unsigned int)
            sensor_diag_stats.last_snapshot_copy_ticks,
        (unsigned int)
            sensor_diag_stats.max_snapshot_copy_ticks,
        (unsigned int)
            sensor_diag_stats.last_render_ticks,
        (unsigned int)
            sensor_diag_stats.max_render_ticks);

    rt_kprintf("[UI][CLOCK] timer=%u hidden=%u render=%u fail=%u\n",
           (unsigned int)ui_page_stats.clock_timer_fire_count,
           (unsigned int)ui_page_stats.clock_hidden_skip_count,
           (unsigned int)ui_page_stats.clock_render_count,
           (unsigned int)ui_page_stats.clock_refresh_failure_count);
    return 0;
}
static int ui_touch_diag(int argc, char **argv)
{
    ui_event_t event = {0};
    ui_touch_diag_stats_t stats;
    rt_err_t result;
    rt_uint32_t index;

    if (argc != 2)
    {
        rt_kprintf("usage: ui_touch_diag on|off|stats\n");
        return -RT_EINVAL;
    }

    if (strcmp(argv[1], "stats") == 0)
    {
        result = ui_touch_diag_get_stats(&stats);
        if (result != RT_EOK)
        {
            return result;
        }

        rt_kprintf(
            "[UI][TOUCH][STATS] created=%d enabled=%d active=%d\n",
            (int)stats.created, (int)stats.enabled,
            (int)stats.pressed_active);

        rt_kprintf(
            "[UI][TOUCH][STATS] seq=%u pressed=%u pressing=%u "
            "released=%u completed=%u\n",
            (unsigned int)stats.event_sequence,
            (unsigned int)stats.pressed_count,
            (unsigned int)stats.pressing_count,
            (unsigned int)stats.released_count,
            (unsigned int)stats.completed_sequence_count);

        rt_kprintf(
            "[UI][TOUCH][STATS] out_of_range=%u press_lost=%u "
            "press_without_release=%u release_without_press=%u\n",
            (unsigned int)stats.out_of_range_count,
            (unsigned int)stats.press_lost_count,
            (unsigned int)stats.press_without_release_count,
            (unsigned int)stats.release_without_press_count);

        for (index = 0; index < UI_TOUCH_DIAG_TARGET_COUNT; index++)
        {
            rt_kprintf("[UI][TOUCH][HIT] target_id=%u count=%u\n",
                       (unsigned int)index,
                       (unsigned int)stats.target_hit_count[index]);
        }

        rt_kprintf(
            "[UI][TOUCH][STATS] none_hit=%u last_event=%d "
            "last=(%d,%d) target=%d error=%d\n",
            (unsigned int)stats.none_hit_count,
            (int)stats.last_event,
            (int)stats.last_x, (int)stats.last_y,
            (int)stats.last_target, (int)stats.last_error);

        return RT_EOK;
    }

    if (strcmp(argv[1], "on") == 0)
    {
        event.type = UI_ACTION_TOUCH_DIAG_ENABLE;
    }
    else if (strcmp(argv[1], "off") == 0)
    {
        event.type = UI_ACTION_TOUCH_DIAG_DISABLE;
    }
    else
    {
        rt_kprintf("usage: ui_touch_diag on|off|stats\n");
        return -RT_EINVAL;
    }

    event.source = UI_EVENT_SOURCE_TEST;
    event.tick = rt_tick_get();
    event.value = 0;

    result = ui_event_post(&event);

    rt_kprintf("[UI][TOUCH][REQUEST] action=%s post_result=%d\n",
               argv[1], (int)result);

    return result;
}


/*
 * 简介：领取并处理一条已就绪的通知请求。
 * 输入：request_id为UI事件携带的非零请求ID。
 * 返回值：成功返回RT_EOK，否则返回领取、显示或完成处理的错误。
 * 说明：仅UI线程调用。
 *       领取失败时保留等待槽；领取成功后，无论显示还是拒绝，
 *       都提交一次终态结果。完成处理失败时优先返回该错误。
 */
static rt_err_t ui_runtime_handle_notice_ready(rt_uint32_t request_id)
{
    ui_notice_message_t message;
    ui_touch_diag_stats_t touch_stats;
    ui_notice_outcome_t outcome = UI_NOTICE_REJECTED;
    rt_err_t result;
    rt_err_t display_result;
    rt_err_t complete_result;

    result = ui_notification_take(request_id, &message);
    if (result != RT_EOK)
    {
        /* 未取得消费所有权，不能释放等待槽。 */
        return result;
    }

    display_result = ui_touch_diag_get_stats(&touch_stats);
    if (display_result == RT_EOK)
    {
        if (touch_stats.enabled == RT_TRUE)
        {
            display_result = -RT_EBUSY;
        }
        else
        {
            display_result =
                ui_page_notification_present(&message, &outcome);
        }
    }

    if (display_result != RT_EOK)
    {
        outcome = UI_NOTICE_REJECTED;
    }
    else if (outcome != UI_NOTICE_SHOWN &&
             outcome != UI_NOTICE_REPLACED &&
             outcome != UI_NOTICE_MERGED)
    {
        /* 成功返回必须对应一个有效的显示处理终态。 */
        display_result = -RT_ERROR;
        outcome = UI_NOTICE_REJECTED;
    }

    /*
     * 已取得消费所有权，所有处理分支均在此提交终态。
     * complete负责保存结果并释放等待槽。
     */
    complete_result =
        ui_notification_complete(request_id, outcome, display_result);

    if (complete_result != RT_EOK)
    {
        rt_kprintf(
            "[UI][NOTICE][COMPLETE_FAIL] "
            "id=%lu display=%d complete=%d\n",
            (unsigned long)request_id,
            (int)display_result,
            (int)complete_result);

        return complete_result;
    }

    return display_result;
}

#ifdef RT_USING_FINSH
#if UI_DISPLAY_PANEL_TEST_ENABLED
#define UI_DISPLAY_DIAG_USAGE "usage: ui_display_diag status|off|on|off_live|fault_off|test_status\n"

/* 每行只放一组证据，保持 FINSH 输出有界。seq=0 表示该事件尚未记录。 */
static void ui_display_diag_test_event(const char *group, const char *name,
                                       const lcd_panel_test_event_t *event)
{
    rt_kprintf("[UI][DISPLAY][%s] %s seq=%u tick=%u\n", group, name,
               (unsigned int)event->seq, (unsigned int)event->tick);
}

static void ui_display_diag_test_sample(const char *name,
                                        const lcd_panel_test_draw_sample_t *sample)
{
    rt_kprintf("[UI][DISPLAY][LIVE] %s status=0x%08X single=0x%08X\n",
               name, (unsigned int)sample->status, (unsigned int)sample->lcd_single);
    rt_kprintf("[UI][DISPLAY][LIVE] %s busy=%d irq_done=%d irq_error=%d\n",
               name, (int)sample->pixel_busy, (int)sample->irq_done,
               (int)sample->irq_error);
}

static void ui_display_diag_test_off(const char *group, const lcd_panel_test_off_t *off)
{
    rt_kprintf("[UI][DISPLAY][%s] ui_id=%u sdk_id=%u fence=%u\n", group,
               (unsigned int)off->ui_id, (unsigned int)off->sdk_id,
               (unsigned int)off->fence_id);
    ui_display_diag_test_event(group, "queued", &off->queued);
    ui_display_diag_test_event(group, "execute", &off->execute);
    ui_display_diag_test_event(group, "injected", &off->injected);
    ui_display_diag_test_event(group, "done", &off->done);
    ui_display_diag_test_event(group, "taken", &off->taken);
    rt_kprintf("[UI][DISPLAY][%s] result_id=%u op=%d rc=%d raw_0a=0x%02X\n",
               group, (unsigned int)off->result.request_id, (int)off->result.op,
               (int)off->result.rc, (unsigned int)off->result.raw_0a);
    rt_kprintf("[UI][DISPLAY][%s] valid=%d output=%d write=%d fault=%d\n",
               group, (int)off->result.readback_valid, (int)off->result.output,
               (int)off->result.write_may_have_run, (int)off->result.bus_fault);
}

static int ui_display_diag_test_status(void)
{
    ui_panel_test_arm_t arm;
    lcd_panel_test_snapshot_t sdk;
    rt_err_t rc = ui_display_test_get_arm(&arm);
    if (rc == RT_EOK)
        rc = lcd_panel_test_get_snapshot(&sdk);
    if (rc != RT_EOK)
    {
        rt_kprintf("[UI][DISPLAY][TEST_STATUS] rc=%d\n", (int)rc);
        return (int)rc;
    }

    /* UI 与 SDK 分别复制自身快照。跨记录关联使用 UI ID。 */
    rt_kprintf("[UI][DISPLAY][TEST_ARM] state=%d ui_id=%u armed=%u window=%u\n",
               (int)arm.state, (unsigned int)arm.ui_id, (unsigned int)arm.armed_tick,
               (unsigned int)arm.window_ticks);
    rt_kprintf("[UI][DISPLAY][LIVE] ui_id=%u draw_seq=%u\n",
               (unsigned int)sdk.live.ui_id, (unsigned int)sdk.live.draw_seq);
    ui_display_diag_test_sample("before", &sdk.live.before);
    ui_display_diag_test_sample("after", &sdk.live.after);
    ui_display_diag_test_event("LIVE", "offer", &sdk.live.offer);
    ui_display_diag_test_event("LIVE", "irq", &sdk.live.irq);
    ui_display_diag_test_event("LIVE", "fb_released", &sdk.live.fb_released);
    ui_display_diag_test_off("LIVE_OFF", &sdk.live_off);
    ui_display_diag_test_off("FAIL_OFF", &sdk.fail_off);
    rt_kprintf("[UI][DISPLAY][TEST_PAINT] completed=%u errors=%u\n",
               (unsigned int)sdk.paint_completed, (unsigned int)sdk.paint_errors);
    return RT_EOK;
}
#else
#define UI_DISPLAY_DIAG_USAGE "usage: ui_display_diag status|off|on\n"
#endif

/*
 * 简介：查询显示控制快照，或提交面板开关请求。
 * 说明：普通固件的 off/on 通过 App 入队，post_rc=0 表示入队成功。
 *       App 的代际、UI 请求 ID 和终态通过 power_diag status 查询。
 *       面板实况通过 ui_display_diag status 查询。
 *       任务11专项固件的 off/on 直接返回 UI 受理 ID。
 */
static int ui_display_diag(int argc, char **argv)
{
    ui_display_snapshot_t snapshot;
    rt_err_t rc;

    if (argc != 2 || argv == RT_NULL || argv[1] == RT_NULL)
    {
        rt_kprintf(UI_DISPLAY_DIAG_USAGE);
        return -RT_EINVAL;
    }

#if UI_DISPLAY_PANEL_TEST_ENABLED
    if (strcmp(argv[1], "off_live") == 0)
    {
        rc = ui_display_test_arm_live();
        rt_kprintf("[UI][DISPLAY][TEST_ARM] rc=%d\n", (int)rc);
        return (int)rc;
    }
    if (strcmp(argv[1], "fault_off") == 0)
    {
        rt_uint32_t id = 0U;
        rc = ui_display_test_request_fault_off(&id);
        rt_kprintf("[UI][DISPLAY][TEST_FAULT] id=%u rc=%d\n",
                   (unsigned int)id, (int)rc);
        return (int)rc;
    }
    if (strcmp(argv[1], "test_status") == 0)
        return ui_display_diag_test_status();
#endif

    if (strcmp(argv[1], "status") != 0)
    {
        ui_display_power_t power;

        if (strcmp(argv[1], "off") == 0)
        {
            power = UI_DISPLAY_POWER_OFF;
        }
        else if (strcmp(argv[1], "on") == 0)
        {
            power = UI_DISPLAY_POWER_ON;
        }
        else
        {
            rt_kprintf(UI_DISPLAY_DIAG_USAGE);
            return -RT_EINVAL;
        }

#if UI_DISPLAY_PANEL_TEST_ENABLED
        /* 任务11专项固件沿用直接取得 UI ID 的诊断入口。 */
        rt_uint32_t request_id = 0U;
        rc = ui_display_request_power(power, &request_id);
        rt_kprintf("[UI][DISPLAY][REQUEST] power=%d id=%u rc=%d\n",
                   (int)power, (unsigned int)request_id, (int)rc);
#else
        /* 普通固件通过 App 队列提交，App 统一登记代际和 UI ID。 */
        const power_command_t command = (power == UI_DISPLAY_POWER_OFF)
                                      ? POWER_COMMAND_OFF
                                      : POWER_COMMAND_ON;
        rc = app_power_post_manual(command);
        rt_kprintf("[UI][DISPLAY][POST] command=%d post_rc=%d\n",
                   (int)command, (int)rc);
#endif
        return (int)rc;
    }

    rc = ui_display_get_snapshot(&snapshot);
    if (rc != RT_EOK)
    {
        rt_kprintf("[UI][DISPLAY][SNAPSHOT] rc=%d\n", (int)rc);
        return (int)rc;
    }

    rt_kprintf("[UI][DISPLAY][STATE] state=%d power_req=%d backend_rc=%d\n",
               (int)snapshot.state,
               (int)snapshot.requested_power,
               (int)snapshot.backend_rc);

    rt_kprintf("[UI][DISPLAY][PANEL] phase=%u driver_id=%u confirmed=%d\n",
            (unsigned int)snapshot.panel_phase,
            (unsigned int)snapshot.panel_driver_id,
            (int)snapshot.confirmed_power);

    /* 将 SDK 命令终态和首帧统计分行输出，便于关联请求和回收。 */
    rt_kprintf("[UI][DISPLAY][PANEL_IO] fence=%u raw_0a=0x%02X valid=%d "
               "sdk_rc=%d cleanup_rc=%d fault=%d\n",
               (unsigned int)snapshot.panel_fence_id,
               (unsigned int)snapshot.panel_raw_0a,
               (int)snapshot.panel_readback_valid,
               (int)snapshot.panel_sdk_rc,
               (int)snapshot.panel_cleanup_rc,
               (int)snapshot.panel_bus_fault);

    rt_kprintf("[UI][DISPLAY][FRAME] ticket=%u submits=%u completed=%u "
               "lcd_errors=%u fb_errors=%u\n",
               (unsigned int)snapshot.panel_frame_ticket,
               (unsigned int)snapshot.panel_frame_submits,
               (unsigned int)snapshot.panel_frame_completed,
               (unsigned int)snapshot.panel_frame_lcd_errors,
               (unsigned int)snapshot.panel_frame_fb_errors);

    rt_kprintf("[UI][DISPLAY][GATE] render_blocked=%d input_blocked=%d\n",
            (int)snapshot.render_blocked,
            (int)snapshot.input_blocked);

    rt_kprintf("[UI][DISPLAY][CAP] refresh_gate_rc=%d touch_gate_rc=%d "
               "power_backend_rc=%d\n",
               (int)snapshot.refresh_gate_rc,
               (int)snapshot.touch_gate_rc,
               (int)snapshot.power_backend_rc);

    rt_kprintf("[UI][DISPLAY][TARGET] valid=%d pct=%u seq=%u policy_rc=%d\n",
               (int)snapshot.target_valid,
               (unsigned int)snapshot.target_pct,
               (unsigned int)snapshot.target_seq,
               (int)snapshot.policy_rc);

    if (snapshot.applied_valid)
    {
        rt_kprintf("[UI][DISPLAY][APPLIED] valid=1 pct=%u seq=%u\n",
                   (unsigned int)snapshot.applied_pct,
                   (unsigned int)snapshot.applied_target_seq);
    }
    else
    {
        rt_kprintf("[UI][DISPLAY][APPLIED] valid=0 pct=--\n");
    }
    rt_kprintf("[UI][DISPLAY][BR] id=%u seq=%u stage=%u outcome=%d rc=%d\n",
               (unsigned int)snapshot.brightness_result.request_id,
               (unsigned int)snapshot.brightness_target_seq,
               (unsigned int)snapshot.brightness_stage,
               (int)snapshot.brightness_result.outcome,
               (int)snapshot.brightness_result.error);

    if (snapshot.brightness_readback_valid)
    {
        rt_kprintf("[UI][DISPLAY][RAW] expected=0x%02X readback=0x%02X valid=1 bus_fault=%d\n",
                   (unsigned int)snapshot.brightness_expected_raw,
                   (unsigned int)snapshot.brightness_readback_raw,
                   (int)snapshot.brightness_bus_fault);
    }
    else
    {
        rt_kprintf("[UI][DISPLAY][RAW] expected=0x%02X readback=-- valid=0 bus_fault=%d\n",
                   (unsigned int)snapshot.brightness_expected_raw,
                   (int)snapshot.brightness_bus_fault);
    }

    rt_kprintf("[UI][DISPLAY][RESULT] id=%u outcome=%d rc=%d first=%d\n",
               (unsigned int)snapshot.last_result.request_id,
               (int)snapshot.last_result.outcome,
               (int)snapshot.last_result.error,
               (int)snapshot.first_error);

    return RT_EOK;
}

#if UI_HEALTH_PROBE_ENABLED
/*
 * 简介：从 FinSH 投递一次有限延迟的 UI 健康探针。
 * 输入：argc 和 argv 为 Shell 参数，命令接受 delay 及 800～1000 ms 的十进制延迟。
 * 返回值：投递成功返回 RT_EOK，参数非法返回 -RT_EINVAL，队列和单槽错误原样返回。
 * 说明：成功时打印原 ID、起点、预算与释放点，供后续超时和恢复记录对照。
 */
static int ui_health_diag(int argc, char **argv)
{
    if (argc != 3 || strcmp(argv[1], "delay") != 0)
    {
        rt_kprintf("usage: ui_health_diag delay <800..1000 ms>\n");
        return -RT_EINVAL;
    }

    uint32_t delay_ms = 0U;
    for (const char *digit = argv[2]; *digit != '\0'; ++digit)
    {
        if (*digit < '0' || *digit > '9' || delay_ms > UI_HEALTH_DELAY_MAX_MS / 10U)
        {
            return -RT_EINVAL;
        }
        delay_ms = delay_ms * 10U + (uint32_t)(*digit - '0');
    }
    if (delay_ms < UI_HEALTH_DELAY_MIN_MS || delay_ms > UI_HEALTH_DELAY_MAX_MS)
    {
        return -RT_EINVAL;
    }

    const uint32_t delay_ticks = (uint32_t)rt_tick_from_millisecond(delay_ms);
    const ui_event_t event = {
        .type = UI_ACTION_HEALTH_PROBE, .source = UI_EVENT_SOURCE_TEST,
        .tick = rt_tick_get(),
    };
    health_work_t accepted;
    const rt_err_t rc = ui_event_post_internal(&event, delay_ticks, &accepted);
    if (rc == RT_EOK)
    {
        rt_kprintf("[UI][HEALTH_PROBE][ACCEPT] generation=%u id=%u start=%u budget=%u release=%u\n",
                   (unsigned int)accepted.key.generation, (unsigned int)accepted.key.id,
                   (unsigned int)accepted.started_tick, (unsigned int)accepted.budget_ticks,
                   (unsigned int)(accepted.started_tick + delay_ticks));
    }
    else
    {
        rt_kprintf("[UI][HEALTH_PROBE][REJECT] rc=%d\n", (int)rc);
    }
    return rc;
}
MSH_CMD_EXPORT(ui_health_diag, delay one UI health probe);
#endif

MSH_CMD_EXPORT(ui_display_diag, show UI display status or request panel on off);

MSH_CMD_EXPORT(
    ui_stats,
    show UI runtime and LVGL buffer statistics);

MSH_CMD_EXPORT(
    ui_event_stress,
    verify UI event queue full and recovery paths);

    MSH_CMD_EXPORT(
    ui_touch_diag,
    touch diagnostic on off stats);

#endif
