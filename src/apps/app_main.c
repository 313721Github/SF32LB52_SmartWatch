#include "app_main.h"
#include "indicator_port.h"
#include "button_port.h"
#include "rthw.h"
#include "ui_runtime.h"
#include "ui_event.h"
#include "sensor_service.h"
#include "time_service.h"
#include "motion_service.h"
#include "brightness_policy.h"

#ifdef BSP_BLE_SIBLES
#include "ble_service.h"
#endif
#define APP_EVENT_QUEUE_DEPTH  8U
#define APP_THREAD_STACK_SIZE  2048U
#define APP_THREAD_PRIORITY    18U
#define APP_THREAD_TIMESLICE   10U

// Event stress test parameters
#define APP_EVENT_STRESS_ATTEMPTS   (APP_EVENT_QUEUE_DEPTH * 2U)
#define APP_EVENT_STRESS_TIMEOUT_MS 1000U
#define APP_EVENT_STRESS_POLL_MS    10U
#define APP_EVENT_RECOVERY_VALUE    0xA1100001U

#ifdef WATCH_APP_CONFIG_ENABLED
#include "config_codec.h"

#define APP_CFG_POLL_MS             100U  // app 轮询配置快照和计步应用进度的间隔
#define APP_CFG_BOOT_WAIT_MS       1000U  // 从配置服务启动起等待首份可用结果的最长时间
#define APP_CFG_MOTION_RESULT_MS   2000U  // 从计步启停请求受理起等待请求终态的最长时间
#define APP_CFG_MOTION_VERIFY_MS    500U  // 从收到成功终态起等待实际计步状态确认的最长时间

// 启动流程交给 app 的一次性信息，用于记录服务启动结果和计算启动等待期限。
typedef struct
{
    bool ready;                    // 启动交接数据已发布，app 可以领取
    rt_err_t cfg_start_rc;         // 配置服务启动接口的返回值
    rt_err_t motion_init_rc;       // 运动服务初始化接口的返回值
    rt_tick_t cfg_start_tick;      // 配置服务启动等待的起点，单位为系统 tick
} app_config_boot_t;

// app 线程持有的私有工作上下文，跟踪配置目标和计步启停请求的应用进度。
typedef struct
{
    app_config_snapshot_t view;    // 正在更新的工作快照，由 app 完成后统一发布
    bool boot_adopted;             // app 已领取启动交接数据
    bool goal_valid;               // 已从配置恢复目标，或已选定默认目标
    rt_tick_t cfg_start_tick;      // 从启动交接复制的等待起点

    uint32_t goal_revision;        // 计步目标修订号，首次确定目标或启停值实际变化时递增
    uint32_t request_revision;     // 当前在途请求受理时对应的目标修订号
    bool request_enable;           // 当前在途请求受理时冻结的目标，true 表示启用计步
    rt_tick_t request_tick;        // 请求受理时的 tick，用于判断等待终态是否超时
    bool timeout_reported;         // 当前请求的终态等待超时是否已经报告
    bool verify_pending;           // 已收到成功终态，正在等待实际状态确认
    rt_tick_t verify_tick;         // 进入状态确认阶段时的 tick
    motion_request_result_t terminal; // 待实况确认的成功终态，仅 verify_pending 时使用

    bool failed_revision_valid;    // failed_revision 是否记录了一次明确失败的目标
    uint32_t failed_revision;      // 已失败的目标修订号，用于避免轮询时重复提交同一目标
} app_config_context_t;

static app_config_boot_t g_app_cfg_boot;               // 启动流程发布的一次性交接数据
static app_config_context_t g_app_cfg;                 // app 线程使用的私有工作状态
static app_config_snapshot_t g_app_cfg_published;      // 最近一次发布的完整快照，供外部复制
static bool g_app_cfg_published_valid;                 // 是否已发布首份有效快照

// 发布配置和运动服务的启动结果，以及配置等待的起始 tick。
static void app_config_boot_publish(rt_err_t cfg_rc, rt_err_t motion_rc, rt_tick_t cfg_start_tick);
// 执行一轮 app 配置处理，更新目标、推进计步应用并发布快照。
static void app_config_step(rt_tick_t now);
// 尝试读取配置服务快照，根据加载结果和启动等待期限确定当前目标。
static void app_config_update_target(rt_tick_t now);
// 根据计步目标和在途请求状态，决定是否提交启停请求。
static void app_motion_step(rt_tick_t now);
// 查询当前请求的终态，并在成功后回读实际计步状态。
static void app_motion_check_result(rt_tick_t now);
// 发布本轮完整的应用层状态，供 UI 和 BLE 按值读取。
static void app_config_publish(rt_tick_t now);
// 消费设置编辑事件，并记录配置服务的接纳结果。
static void app_handle_settings_edit(const app_event_t *event);

//自动亮度

/* policy 和时间基准仅由 app 线程推进。 */
static brightness_policy_t g_app_brightness_policy;
static rt_tick_t g_app_brightness_last_tick;
static uint64_t g_app_brightness_clock_ticks;

/* 发布区供其他线程按值复制。 */
static app_brightness_snapshot_t g_app_brightness_published;
static bool g_app_brightness_published_valid;

static void app_brightness_init(void);  //初始化 app 线程独占的亮度策略状态和单调时基
static void app_brightness_step(void);

static brightness_als_state_t app_brightness_als_state(sensor_device_state_t state);    //将传感器服务报告的器件状态转换为亮度策略使用的 ALS 状态
static brightness_estimate_t app_brightness_als_estimate(sensor_als_estimate_reason_t reason);  //将传感器服务的照度估算原因转换为亮度策略使用的估算分类
static uint32_t app_brightness_ticks_to_ms(uint64_t ticks); //将 RT-Thread 单调 tick 换算为亮度策略使用的毫秒时间戳

#endif

/* ------------------------------------------------------------ app ------------------------------------------------------------ */

static rt_mq_t g_event_queue=RT_NULL;
static rt_thread_t g_app_thread=RT_NULL;

static rt_uint32_t g_event_post_count;
static rt_uint32_t g_event_drop_count;
static rt_uint32_t g_consume_count;             //接收队列消息数量
static rt_uint32_t g_event_post_attempt_count;  //尝试投递事件次数
static rt_uint32_t g_event_invalid_count;       //无效事件数量
static rt_uint32_t g_event_max_inflight;        //最大在途事件数

static rt_bool_t g_indicator_available=RT_FALSE;                    // 硬件能不能控制
static indicator_state_t g_app_indicator_state=INDICATOR_STATE_OFF; // 当前显示什么状态

static rt_bool_t g_button_available = RT_FALSE;                     //按键初始化完成
static rt_bool_t g_app_initialized = RT_FALSE;                      //应用核心初始化成功
static rt_bool_t g_ui_available = RT_FALSE;                         //ui模块是否初始化完成

//公开函数声明
rt_err_t app_main_init(void);
rt_err_t app_event_post(const app_event_t *event);
rt_err_t app_config_get_snapshot(app_config_snapshot_t *out);
rt_err_t app_brightness_get_snapshot(app_brightness_snapshot_t *out);
// 由 UI 线程调用，返回本次设置动作的队列投递结果。
rt_err_t app_settings_post_edit(config_edit_action_t action);

//私有函数声明
static rt_err_t app_ui_event_handler(ui_runtime_event_t event,ui_failure_stage_t stage,rt_err_t error,void *user_data);//ui层回调
static rt_err_t app_button_event_handler(const button_event_t *button_event,void *user_data);//应用层按键回调
static void app_thread_entry(void *parameter);          //g_app_thread线程入口,接收mq
static void app_handle_event(const app_event_t *event); //接收消息后的处理函数
static rt_err_t app_indicator_selftest(void);            //RGB自检
static rt_err_t indicator_selftest(void);                //向队列投递RGB自检
static rt_err_t app_request_ui_action(ui_action_t action,ui_event_source_t source,rt_uint32_t value ,rt_tick_t key_event_tick);    //构造局部ui_event_t

static void app_record_post_attempt(void);
static void app_record_post_success(void);
static void app_record_post_drop(void);
static void app_record_invalid(void);
static void app_record_consumed(void);

//shell测试
static rt_err_t app_diag_request(void);
static int app_stats(void);
static int task11_resources(void);
static int app_event_flood(void);

/*
 * 简介：启动应用核心和各业务服务，向 app 线程发布配置启动交接。
 * 输入：无。
 * 返回值：应用核心已启动时返回 RT_EOK，队列或 app 线程启动失败时返回错误。
 * 说明：配置、运动、UI、传感器等服务启动失败时记录错误并继续降级运行。
 *       启用配置协调时，由 app 线程根据配置目标提交计步启停。
 */
rt_err_t app_main_init(void)
{
    rt_err_t result;
    rt_err_t motion_result;
#ifdef WATCH_APP_CONFIG_ENABLED
    rt_err_t cfg_start_rc;
    rt_tick_t cfg_start_tick;
#else
    uint32_t motion_start_request_id = 0U;
#endif

    if (g_app_initialized == RT_TRUE)
    {
        rt_kprintf("[APP][INIT][WARN] application already initialized\n");
        return RT_EOK;
    }

    g_button_available = RT_FALSE;
    g_indicator_available = RT_FALSE;
    g_app_indicator_state = INDICATOR_STATE_OFF;

    rt_kprintf("[APP][INIT] start\n");

    /*
     * 1. 先创建队列。
     * 每条消息大小为sizeof(app_event_t)，最多存放APP_EVENT_QUEUE_DEPTH条消息。
     */
    g_event_queue=rt_mq_create("app_evt",sizeof(app_event_t),
                                APP_EVENT_QUEUE_DEPTH,
                                RT_IPC_FLAG_FIFO);
    if(g_event_queue==RT_NULL)
    {
        rt_kprintf("[APP][INIT][ERROR] event queue create failed\n");
        return -RT_ENOMEM;
    }
    /*
     * 2. 初始化RGB指示模块。
     * RGB失败不阻止系统继续启动，但要保存错误日志。
     */
    result=indicator_init();
    if (result != RT_EOK)
    {
        rt_kprintf("[APP][INIT][WARN] indicator init failed: %d\n",
                   result);
        g_indicator_available = RT_FALSE;
    }
    else
    {
        g_indicator_available = RT_TRUE;

    }
    /*
     * 3. 创建应用线程。
     * 队列必须在线程和按键初始化之前创建。
     */
    g_app_thread=rt_thread_create("app",app_thread_entry,
                                        RT_NULL,
                                        APP_THREAD_STACK_SIZE,
                                        APP_THREAD_PRIORITY,
                                        APP_THREAD_TIMESLICE
                                    );
    if (g_app_thread == RT_NULL)
    {
        rt_kprintf("[APP][INIT][ERROR] app thread create failed\n");

        rt_mq_delete(g_event_queue);
        g_event_queue = RT_NULL;

        return -RT_ENOMEM;
    }

    result=rt_thread_startup(g_app_thread);
    if (result != RT_EOK)
    {
        rt_kprintf("[APP][INIT][ERROR] app thread startup failed: %d\n",
                   result);

        rt_thread_delete(g_app_thread);
        g_app_thread = RT_NULL;

        rt_mq_delete(g_event_queue);
        g_event_queue = RT_NULL;

        return result;
    }

    /*
     * 4. 最后初始化按键。
     * 此时队列和消费者线程都已经准备完成。
     */
    result = button_port_register_handler(app_button_event_handler, RT_NULL);
    if (result != RT_EOK)
    {
        g_button_available=RT_FALSE;
        rt_kprintf("[APP][INIT][WARN] button handler register failed: %d\n", result);
    }
    else
    {
        result = button_port_init();
        if (result != RT_EOK)
        {
            g_button_available=RT_FALSE;
            rt_kprintf("[APP][INIT][WARN] button init failed: %d\n",
                    result);
        }
        else
        {
            g_button_available=RT_TRUE;
        }
    }

    g_app_initialized=RT_TRUE;
    if ((g_indicator_available == RT_TRUE) &&
        (g_button_available == RT_TRUE))
    {
        rt_kprintf("[APP][INIT][OK] application core ready, starting UI\n");
    }
    else
    {
        rt_kprintf("[APP][INIT][WARN] "
                "application ready in degraded mode "
                "button=%u indicator=%u\n",
                (unsigned int)g_button_available,
                (unsigned int)g_indicator_available);
    }

    // 初始化时间服务
    result = time_service_init();

    if (result != RT_EOK)
    {
        rt_kprintf("[APP][TIME][WARN] service start failed: %d\n",
                (int)result);
    }

#ifdef WATCH_APP_CONFIG_ENABLED
    /*
     * 从调用配置启动接口之前开始计时。
     * RT_EOK 表示配置 worker 启动请求成功，挂载和 A/B 读取结果随后发布。
     */
    cfg_start_tick = rt_tick_get();

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_TEST_RAM_BOOT
    cfg_start_rc = config_service_start_ram();
#else
    cfg_start_rc = config_service_start_nor();
#endif

    if (cfg_start_rc != RT_EOK)
    {
        rt_kprintf("[APP][CFG][WARN] worker start failed: %d\n",
                   (int)cfg_start_rc);
    }
#endif

    //ui模块初始化
    g_ui_available = RT_FALSE;

    result = ui_runtime_register_handler(app_ui_event_handler,RT_NULL);

    if (result != RT_EOK)
    {
        app_event_t ui_event;
        rt_err_t post_result;
        /*
        * TODO：
        * 打印注册失败。
        * 因为回调没有注册成功，这种情况无法由ui_runtime回调通知。
        * 由app_main主动向app_evt投递一次UI_FAILED。
        * 不要直接在这里宣称系统READY。
        */
        rt_kprintf("[APP][ui][WARN] ui handler register failed: %d\n",result);
        ui_event.source=APP_EVENT_SOURCE_UI;
        ui_event.tick=rt_tick_get();
        ui_event.type=APP_EVENT_UI_FAILED;
        ui_event.value=UI_FAILURE_HANDLER_REGISTER;
        post_result= app_event_post(&ui_event);
        if(post_result!=RT_EOK)
        {
            rt_kprintf("[APP][ui][WARN] ui handler register Msg post failed: %d\n",post_result);
        }
    }
    else
    {
        result = ui_runtime_init();

        if (result != RT_EOK)
        {
            /*
            * 只打印启动失败。
            * ui_runtime_init已经通过已注册回调发送UI_FAILED，
            * 这里不要重复投递。
            */
            rt_kprintf(
            "[APP][UI][ERROR] runtime start failed: %d\n",
            result);
        }
    }

    /*
    * motion先建立接收资源和回调，再启动sensor生产。
    * 时间服务已经在前面初始化；未校时不阻断运动业务。
    */
    motion_result = motion_service_init();

    if (motion_result != RT_EOK)
    {
        rt_kprintf("[APP][MOTION][WARN] init failed: %d\n",
                   (int)motion_result);
    }

#ifdef WATCH_APP_CONFIG_ENABLED
    /*
     * 启动交接发布点。此时两个服务调用都已有返回值。
     * app 领取后按恢复值、默认值或超时默认值决定计步启停。
     */
    app_config_boot_publish(cfg_start_rc, motion_result, cfg_start_tick);
#else
    // 未启用配置协调的板型沿用原来的开机计步启动行为。
    if (motion_result == RT_EOK)
    {
        result = motion_service_request_start(&motion_start_request_id);
        if (result != RT_EOK)
        {
            rt_kprintf("[APP][MOTION][WARN] start request rejected: %d\n",
                       (int)result);
        }
        else
        {
            // 这里只确认请求入队，执行结果由运动 worker 发布。
            rt_kprintf("[APP][MOTION] start accepted id=%lu\n",
                       (unsigned long)motion_start_request_id);
        }
    }
#endif

    /*
     * 启动统一sensor服务。
     *
     * 设计边界：
     * 1. app层只启动服务，不访问I2C或具体器件驱动；
     * 2. RT_EOK只表示sensor线程和服务资源已经启动，
     *    不表示三颗器件均已READY或已有有效样本；
     * 3. sensor启动失败属于降级运行，不能破坏已经建立的
     *    app队列、按键、UI线程和触摸功能；
     * 4. UI诊断页会在500ms刷新中显示WAIT或快照错误；
     * 5. sensor_service_init()具有幂等语义，服务已经运行时
     *    再次调用仍返回RT_EOK，不会创建第二个sensor线程。
     */
    result = sensor_service_init();

    if (result != RT_EOK)
    {
        rt_kprintf(
            "[APP][SENSOR][WARN] "
            "service start failed: %d, "
            "application remains available\n",
            (int)result);
    }
    else
    {
        rt_kprintf(
            "[APP][SENSOR][OK] "
            "service thread started, "
            "device readiness is asynchronous\n");
    }
#ifdef BSP_BLE_SIBLES
    /*
     * 本地业务已经启动，再建立独立BLE服务。
     * RT_EOK只表示项目资源与worker建立，不表示栈READY或广播成功。
     * BLE失败属于降级，不破坏现有输入、UI、时间和运动业务。
     */
    result = ble_service_init();

    if (result != RT_EOK)
    {
        rt_kprintf("[APP][BLE][WARN] init failed: %d, "
                   "local services remain available\n",
                   (int)result);
    }
    else
    {
        rt_kprintf("[APP][BLE] worker started; "
                   "stack readiness is asynchronous\n");
    }
#endif
    return RT_EOK;

}


//应用层按键回调
static rt_err_t app_button_event_handler(const button_event_t *button_event,void *user_data)
{
    app_event_t app_event={0};
    (void)user_data;

    if (button_event == RT_NULL)
    {
        return -RT_EINVAL;
    }


    app_event.value=button_event->duration_ms;

    if(button_event->key==BUTTON_PORT_KEY1)
    {
        app_event.source=APP_EVENT_SOURCE_KEY1;
        app_event.tick=button_event->tick;
        if(button_event->type==BUTTON_EVENT_SHORT)
        {
            app_event.type=APP_EVENT_KEY_SHORT;
        }
        else if(button_event->type==BUTTON_EVENT_LONG)
        {
            app_event.type=APP_EVENT_KEY_LONG;

        }
        else if(button_event->type==BUTTON_EVENT_DOWN)
        {
            app_event.type=APP_EVENT_KEY_DOWN;
        }
        else if(button_event->type==BUTTON_EVENT_UP)
        {
            app_event.type=APP_EVENT_KEY_UP;
        }
        else
        {
            return RT_EOK;
        }


    }
    else if(button_event->key==BUTTON_PORT_KEY2)
    {
         app_event.source=APP_EVENT_SOURCE_KEY2;
         app_event.tick=button_event->tick;
        if(button_event->type==BUTTON_EVENT_SHORT)
        {
            app_event.type=APP_EVENT_KEY_SHORT;
        }
        else if(button_event->type==BUTTON_EVENT_LONG)
        {
            app_event.type=APP_EVENT_KEY_LONG;

        }
        else if(button_event->type==BUTTON_EVENT_DOWN)
        {
            app_event.type=APP_EVENT_KEY_DOWN;
        }
        else if(button_event->type==BUTTON_EVENT_UP)
        {
            app_event.type=APP_EVENT_KEY_UP;
        }
        else
        {
            return RT_EOK;
        }


    }
    else
    {
        return RT_EOK;
    }

    return app_event_post(&app_event);




}

//ui层回调函数
static rt_err_t app_ui_event_handler(ui_runtime_event_t event,ui_failure_stage_t stage,rt_err_t error,void *user_data)
{
    app_event_t app_event = {0};

    (void)error;
    (void)user_data;

    app_event.source = APP_EVENT_SOURCE_UI;
    app_event.tick = rt_tick_get();

    if (event == UI_RUNTIME_EVENT_READY)
    {
        app_event.type = APP_EVENT_UI_READY;
        app_event.value = 0U;
    }
    else if (event == UI_RUNTIME_EVENT_FAILED)
    {
        app_event.type = APP_EVENT_UI_FAILED;
        app_event.value = (rt_uint32_t)stage;
    }
    else
    {
        return -RT_EINVAL;
    }

    return app_event_post(&app_event);
}


//消息队列投递
rt_err_t app_event_post(const app_event_t *event)
{
    rt_err_t result;
    app_event_t event_copy;

    /* 防止调用者传入空指针 */
    if(event==RT_NULL)
    {
        return -RT_EINVAL;
    }


    app_record_post_attempt();

    if ((event->source >= APP_EVENT_SOURCE_COUNT) ||
    (event->type <= APP_EVENT_NONE) ||
    (event->type >= APP_EVENT_TYPE_COUNT))
    {
        app_record_invalid();
        return -RT_EINVAL;
    }

    /* 队列尚未创建，说明应用层没有完成初始化 */
    if(g_event_queue==RT_NULL)
    {
        app_record_post_drop();
        return -RT_ERROR;
    }
    /*
     * rt_mq_send()不等待空闲空间。
     * 队列已满时立即返回错误，适合按键回调或定时器回调。
     */
    event_copy=*event;

    /*
     * 重要：正常业务发送必须保持非阻塞。
     * 队列满时安全丢弃，不重试、不覆盖旧消息。
     */
    result =rt_mq_send(
        g_event_queue,
        &event_copy,
        sizeof(app_event_t)
    );
    if(result != RT_EOK)
    {
        app_record_post_drop();
        return result;

    }

    app_record_post_success();
    return RT_EOK;

}

/*
 * 简介：把一条设置编辑动作投递给 app 线程。
 * 输入：action 为有效的配置编辑动作。
 * 返回值：RT_EOK 表示已入队，参数错误或队列拒绝返回对应错误。
 *         未启用配置协调的板型返回 -RT_ENOSYS。
 * 说明：由 UI 线程调用。队列复制动作编号，配置接纳结果稍后发布。
 */
rt_err_t app_settings_post_edit(config_edit_action_t action)
{
#ifdef WATCH_APP_CONFIG_ENABLED
    app_event_t event = {0};

    if (action <= CONFIG_EDIT_NONE || action >= CONFIG_EDIT_COUNT)
    {
        return -RT_EINVAL;
    }

    event.type = APP_EVENT_SETTINGS_EDIT;
    event.source = APP_EVENT_SOURCE_UI;
    event.tick = rt_tick_get();
    event.value = (rt_uint32_t)action;

    return app_event_post(&event);
#else
    (void)action;
    return -RT_ENOSYS;
#endif
}

//g_app_thread线程入口,接收mq
static void app_thread_entry(void *parameter)
{
    app_event_t event;
    rt_err_t result;

#ifdef WATCH_APP_CONFIG_ENABLED
    const rt_tick_t poll_ticks = rt_tick_from_millisecond(APP_CFG_POLL_MS);

    // 让首次循环立即检查启动交接。无符号 tick 减法支持回绕。
    rt_tick_t last_poll_tick = (rt_tick_t)(rt_tick_get() - poll_ticks);

    // 由 app 线程在首次策略计算前建立初始状态和单调时基。
    app_brightness_init();
#endif

    (void)parameter;

    rt_kprintf("[APP][THREAD] started\n");

    while (1)
    {
        rt_int32_t wait_ticks = RT_WAITING_FOREVER;

#ifdef WATCH_APP_CONFIG_ENABLED
        rt_tick_t now = rt_tick_get();
        rt_tick_t elapsed = (rt_tick_t)(now - last_poll_tick);

        // 无论上次因事件还是超时返回，都先检查配置轮询是否到期。
        if (elapsed >= poll_ticks)
        {
            last_poll_tick = now;
            app_config_step(now);
            app_brightness_step();

            // 将本轮协调用掉的时间计入间隔，重新计算队列等待时间。
            now = rt_tick_get();
            elapsed = (rt_tick_t)(now - last_poll_tick);
        }

        // 若协调已用完整个周期，先非阻塞取一次消息，再回到循环顶部。
        wait_ticks = (elapsed < poll_ticks)
                   ? (rt_int32_t)(poll_ticks - elapsed)
                   : 0;
#endif
        /* code */
        result = rt_mq_recv(g_event_queue, &event, sizeof(event), wait_ticks);

        if(result==RT_EOK)
        {
            app_record_consumed();
            rt_kprintf("[APP][EVENT] seq=%u type=%d source=%d "
           "tick=%u value=%u\n",
           (unsigned int)g_consume_count,
           (int)event.type,
           (int)event.source,
           (unsigned int)event.tick,
           (unsigned int)event.value);
            app_handle_event(&event);
        }
        else if (result != -RT_ETIMEOUT)
        {
            rt_kprintf("[APP][QUEUE][ERROR] receive failed: %d\n",
                       result);

        }

    }


}


//接收消息后的处理函数
static void app_handle_event(const app_event_t *event)
{

    indicator_state_t new_state;
    rt_err_t set_state_result;
    rt_err_t ui_result;
    if(event==RT_NULL)
    {
        return;
    }

    switch (event->type)
    {
        case APP_EVENT_KEY_SHORT:
            if(event->source==APP_EVENT_SOURCE_KEY1)
            {
                /*
                * KEY1保留HOME/PWRKEY语义。
                * 当前只记录，不控制RGB。
                * app线程只发布UI语义事件，不直接操作LVGL对象
                */
                rt_kprintf("[APP][KEY1] OPEN_MENU short press\n");
                //进行ui动作
                ui_result=app_request_ui_action(UI_ACTION_OPEN_MENU,UI_EVENT_SOURCE_KEY,0U,event->tick);
                if(ui_result!=RT_EOK)
                {
                    rt_kprintf("[APP][KEY1][WARN] ui action failed:%d\n",(int)ui_result);
                }
                break;
            }
            else if(event->source==APP_EVENT_SOURCE_KEY2)
            {
                if (g_app_indicator_state == INDICATOR_STATE_OFF)
                {
                    new_state = INDICATOR_STATE_READY;
                }
                else
                {
                    new_state = INDICATOR_STATE_OFF;
                }
                if (g_indicator_available == RT_TRUE)
                {
                    set_state_result=indicator_set_state(new_state);
                    if ( set_state_result== RT_EOK)
                    {
                        g_app_indicator_state = new_state;
                    }
                    else
                    {
                        rt_kprintf("[APP][KEY2][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,new_state);
                    }
                }
                else
                {
                    rt_kprintf("[APP][INDICATOR][WARN] device unavailable\n");
                }

                break;
            }
            else
            {
                /*
                 * APP_EVENT_KEY_SHORT只接受KEY1或KEY2来源。
                 * 不向UI队列发送来源不明的动作。
                 */
                rt_kprintf(
                    "[APP][KEY][WARN] "
                    "short event has invalid source: %d\n",
                    (int)event->source);
            }

            break;
        case APP_EVENT_KEY_LONG:
            if(event->source==APP_EVENT_SOURCE_KEY1)
            {
                rt_kprintf("[APP][KEY1] long press -> UI BACK\n");
                ui_result=app_request_ui_action(UI_ACTION_BACK,UI_EVENT_SOURCE_KEY,0U,event->tick);
                if(ui_result!=RT_EOK)
                {
                    rt_kprintf("[APP][KEY1][WARN] ui action failed:%d\n",ui_result);
                }
                break;
            }
            else if(event->source==APP_EVENT_SOURCE_KEY2)
            {
                if (g_indicator_available == RT_TRUE)
                {
                    set_state_result=indicator_set_state(INDICATOR_STATE_OFF);
                    if ( set_state_result== RT_EOK)
                    {
                        g_app_indicator_state = INDICATOR_STATE_OFF;
                    }
                    else
                    {
                        rt_kprintf("[APP][KEY2][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,INDICATOR_STATE_OFF);

                    }
                }
                break;
            }
            break;
        case APP_EVENT_DIAG_REQUEST:
            rt_kprintf("[APP][DIAG] posted=%u dropped=%u\n",
                    g_event_post_count,
                    g_event_drop_count);
            break;
        case APP_EVENT_INDICATOR_SELF_TEST:
            app_indicator_selftest();
            break;
        case APP_EVENT_UI_READY:
            /*
            * TODO：
            * g_ui_available = RT_TRUE；打印UI ready；
            * indicator可用时设置READY；
            * 成功后更新g_app_indicator_state。
            */
           g_ui_available=RT_TRUE;
           rt_kprintf("[APP][UI][READY] runtime available\n");
           if(g_indicator_available == RT_TRUE)
           {
                set_state_result=indicator_set_state(INDICATOR_STATE_READY);
                if ( set_state_result== RT_EOK)
                {
                    g_app_indicator_state = INDICATOR_STATE_READY;
                }
                else
                {
                    rt_kprintf("[APP][UI][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,INDICATOR_STATE_READY);
                }
           }

            break;

        case APP_EVENT_UI_FAILED:
            /*
            * TODO：
            * g_ui_available = RT_FALSE；
            * 打印event->value中的失败阶段；
            * indicator可用时设置DEGRADED；
            * 成功后更新g_app_indicator_state。
            */
           g_ui_available=RT_FALSE;
           rt_kprintf("[APP][UI] UI failed; failed stage:%u\n", (unsigned int)event->value);
           if(g_indicator_available == RT_TRUE)
           {
            set_state_result=indicator_set_state(INDICATOR_STATE_DEGRADED);
            if (set_state_result== RT_EOK)
            {
                g_app_indicator_state = INDICATOR_STATE_DEGRADED;
            }
            else
            {
                 rt_kprintf("[APP][UI][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,INDICATOR_STATE_DEGRADED);

            }
           }
            break;
#ifdef WATCH_APP_CONFIG_ENABLED
        case APP_EVENT_SETTINGS_EDIT:
            app_handle_settings_edit(event);
            break;
#endif
        default:
            /* DOWN和UP现阶段可以只记录，不产生业务动作 */
            break;
    }



}

//RGB自检
static rt_err_t app_indicator_selftest(void)
{
    indicator_state_t state;
    indicator_state_t saved_state;
    rt_err_t result;
    rt_err_t restore_result;

    if (g_indicator_available != RT_TRUE)
    {
        rt_kprintf(
            "[APP][SELFTEST][ERROR] indicator unavailable\n");
        return -RT_ERROR;
    }

    saved_state = g_app_indicator_state;

    rt_kprintf(
        "[APP][SELFTEST] indicator test start, saved_state=%d\n",
        (int)saved_state);

    result = RT_EOK;

    for (state = INDICATOR_STATE_BOOTING;
         state < INDICATOR_STATE_COUNT;
         state++)
    {
        rt_kprintf(
            "[APP][SELFTEST] set state=%d\n",
            (int)state);

        result = indicator_set_state(state);
        if (result != RT_EOK)
        {
            rt_kprintf(
                "[APP][SELFTEST][ERROR] "
                "set state=%d failed: %d\n",
                (int)state,
                (int)result);
            break;
        }

        rt_thread_mdelay(100);
    }

    /*
     * 自检状态只是临时显示。
     * 无论自检成功还是失败，都尝试恢复应用状态。
     */
    restore_result = indicator_set_state(saved_state);
    if (restore_result != RT_EOK)
    {
        rt_kprintf(
            "[APP][SELFTEST][ERROR] "
            "restore state=%d failed: %d\n",
            (int)saved_state,
            (int)restore_result);

        g_indicator_available = RT_FALSE;
        return restore_result;
    }

    rt_kprintf(
        "[APP][SELFTEST][OK] restored state=%d\n",
        (int)saved_state);

    return result;
}

//-----------------------------------------------------shell测试-----------------------------------------------------

static rt_err_t app_diag_request(void)
{
    app_event_t event=
    {
        .type   = APP_EVENT_DIAG_REQUEST,
        .source = APP_EVENT_SOURCE_SYSTEM,
        .tick   = rt_tick_get(),
        .value  = 0
    };

    return app_event_post(&event);

}


static int app_stats(void)
{
    rt_bool_t initialized;
    rt_bool_t queue_ready;
    rt_bool_t thread_ready;
    rt_bool_t button_available;
    rt_bool_t indicator_available;
    rt_bool_t ui_available;

    indicator_state_t indicator_state;

    rt_uint32_t posted;
    rt_uint32_t consumed;
    rt_uint32_t dropped;

    rt_uint32_t post_attempt;
    rt_uint32_t invalid;
    rt_uint32_t max_inflight;
    rt_uint32_t inflight;

    rt_bool_t sensor_running;

    rt_base_t level;

    //短暂关闭中断取得快照
    level = rt_hw_interrupt_disable();

    initialized = g_app_initialized;
    queue_ready = (g_event_queue != RT_NULL) ?
                  RT_TRUE : RT_FALSE;
    thread_ready = (g_app_thread != RT_NULL) ?
                   RT_TRUE : RT_FALSE;

    button_available = g_button_available;
    indicator_available = g_indicator_available;
    indicator_state = g_app_indicator_state;
    ui_available=g_ui_available;

    post_attempt = g_event_post_attempt_count;
    invalid = g_event_invalid_count;
    max_inflight = g_event_max_inflight;

    posted = g_event_post_count;
    consumed = g_consume_count;
    dropped = g_event_drop_count;

    inflight = posted - consumed;

    rt_hw_interrupt_enable(level);

    //sensor_running只表示统一服务线程处于RUNNING，不表示IMU、MMC和ALS全部READY
    sensor_running =sensor_service_is_running();

    rt_kprintf(
        "[APP][STATS] initialized=%u queue=%u thread=%u\n",
        (unsigned int)initialized,
        (unsigned int)queue_ready,
        (unsigned int)thread_ready);

    rt_kprintf(
        "[APP][STATS] "
        "button=%u indicator=%u ui=%u sensor=%u "
        "indicator_state=%d\n",
        (unsigned int)button_available,
        (unsigned int)indicator_available,
        (unsigned int)ui_available,
        (unsigned int)sensor_running,
        (int)indicator_state);

    rt_kprintf(
        "[APP][QUEUE] attempt=%u posted=%u consumed=%u "
        "dropped=%u invalid=%u inflight=%u max_inflight=%u\n",
        (unsigned int)post_attempt,
        (unsigned int)posted,
        (unsigned int)consumed,
        (unsigned int)dropped,
        (unsigned int)invalid,
        (unsigned int)inflight,
        (unsigned int)max_inflight);

    return 0;
}

/*
 * 简介：输出任务11资源快照
 *
 * 输出：
 * 1. RT-Thread堆当前使用量和历史峰值；
 * 2. app/UI队列累计统计和当前inflight；
 * 3. app/UI线程句柄和配置栈大小；
 * 4. UI排队延迟和动作完成延迟；
 * 5. 提醒使用list_thread读取真实栈高水位。
 *
 * 本函数只读取项目状态，不调用任何LVGL对象API。
 */
static int task11_resources(void)
{
    ui_runtime_stats_t ui_stats_snapshot;
    rt_thread_t ui_thread;
    rt_err_t result;
    rt_base_t level;

    rt_uint32_t heap_total;
    rt_uint32_t heap_used;
    rt_uint32_t heap_max_used;
    rt_uint32_t heap_free;

    rt_uint32_t app_posted;
    rt_uint32_t app_consumed;
    rt_uint32_t app_dropped;
    rt_uint32_t app_invalid;
    rt_uint32_t app_max_inflight;
    rt_uint32_t app_inflight;

    rt_uint32_t ui_inflight;
    rt_uint32_t app_stack_size;
    rt_uint32_t ui_stack_size;

    /*
     * rt_memory_info()由RT-Thread堆实现提供同步保护。
     * max_used是启动以来历史峰值，不会在释放内存后下降。
     */
    rt_memory_info(
        &heap_total,
        &heap_used,
        &heap_max_used);

    heap_free = heap_total - heap_used;

    result = ui_runtime_get_stats(&ui_stats_snapshot);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[TASK11][RESOURCE][ERROR] "
            "get UI stats failed: %d\n",
            (int)result);

        return (int)result;
    }

    /*
     * 只在短临界区中复制共享计数和线程字段。
     * 临界区内不打印、不访问LVGL。
     */
    level = rt_hw_interrupt_disable();

    app_posted = g_event_post_count;
    app_consumed = g_consume_count;
    app_dropped = g_event_drop_count;
    app_invalid = g_event_invalid_count;
    app_max_inflight = g_event_max_inflight;

    app_stack_size =
        (g_app_thread != RT_NULL) ?
        g_app_thread->stack_size : 0U;

    ui_thread =
        (rt_thread_t)ui_stats_snapshot.thread;

    ui_stack_size =
        (ui_thread != RT_NULL) ?
        ui_thread->stack_size : 0U;

    rt_hw_interrupt_enable(level);

    app_inflight = app_posted - app_consumed;
    ui_inflight =
        ui_stats_snapshot.posted -
        ui_stats_snapshot.consumed;

    rt_kprintf(
        "[TASK11][HEAP] total=%u used=%u free=%u max_used=%u\n",
        (unsigned int)heap_total,
        (unsigned int)heap_used,
        (unsigned int)heap_free,
        (unsigned int)heap_max_used);

    rt_kprintf(
        "[TASK11][APP_QUEUE] posted=%u consumed=%u "
        "dropped=%u invalid=%u inflight=%u max_inflight=%u\n",
        (unsigned int)app_posted,
        (unsigned int)app_consumed,
        (unsigned int)app_dropped,
        (unsigned int)app_invalid,
        (unsigned int)app_inflight,
        (unsigned int)app_max_inflight);

    rt_kprintf(
        "[TASK11][UI_QUEUE] posted=%u consumed=%u "
        "dropped=%u invalid=%u inflight=%u max_inflight=%u\n",
        (unsigned int)ui_stats_snapshot.posted,
        (unsigned int)ui_stats_snapshot.consumed,
        (unsigned int)ui_stats_snapshot.dropped,
        (unsigned int)ui_stats_snapshot.invalid,
        (unsigned int)ui_inflight,
        (unsigned int)ui_stats_snapshot.max_inflight);

    rt_kprintf(
        "[TASK11][LATENCY] tick_hz=%u "
        "queue_last=%u queue_max=%u "
        "complete_last=%u complete_max=%u\n",
        (unsigned int)RT_TICK_PER_SECOND,
        (unsigned int)ui_stats_snapshot.last_latency_ticks,
        (unsigned int)ui_stats_snapshot.max_latency_ticks,
        (unsigned int)
            ui_stats_snapshot.last_complete_latency_ticks,
        (unsigned int)
            ui_stats_snapshot.max_complete_latency_ticks);

    rt_kprintf(
        "[TASK11][THREAD] app=%p stack=%u "
        "ui=%p stack=%u\n",
        g_app_thread,
        (unsigned int)app_stack_size,
        ui_thread,
        (unsigned int)ui_stack_size);

    /*
     * max used需要使用RT-Thread现有高水位扫描结果。
     * 紧接着执行list_thread，并保存app和ui两行。
     */
    rt_kprintf(
        "[TASK11][THREAD] run list_thread "
        "and record app/ui max used\n");

    return 0;
}
/*
 * 简介：受控验证app消息队列满路径、排空能力和压力后恢复能力
 *
 * 测试步骤：
 * 1. 要求测试开始前app队列为空；
 * 2. 锁住调度，连续发送队列深度两倍的事件；
 * 3. 验证队列只接受APP_EVENT_QUEUE_DEPTH条，其余安全丢弃；
 * 4. 恢复调度并有界等待成功事件全部消费；
 * 5. 再发送一条恢复标记事件；
 * 6. 验证恢复事件能够正常进入并被消费；
 * 7. 最终确认队列重新回到空状态。
 *
 * 注意：
 * - 测试期间不要操作实体按键；
 * - 临界区内不打印、不延时；
 * - 不直接修改消息队列内部字段；
 * - 正常发送仍使用公开的app_event_post()。
 */
static int app_event_flood(void)
{
    app_event_t event;
    rt_err_t result;
    rt_base_t level;
    rt_tick_t start_tick;
    rt_tick_t timeout_ticks;

    rt_uint32_t index;
    rt_uint32_t send_success;
    rt_uint32_t send_full;
    rt_uint32_t send_other_fail;

    rt_uint32_t before_attempt;
    rt_uint32_t before_posted;
    rt_uint32_t before_consumed;
    rt_uint32_t before_dropped;

    rt_uint32_t after_attempt;
    rt_uint32_t after_posted;
    rt_uint32_t after_consumed;
    rt_uint32_t after_dropped;

    rt_uint32_t final_posted;
    rt_uint32_t final_consumed;
    rt_uint32_t final_dropped;

    rt_bool_t drained;
    rt_bool_t recovered;
    rt_bool_t burst_ok;

    if ((g_app_initialized != RT_TRUE) ||
        (g_event_queue == RT_NULL) ||
        (g_app_thread == RT_NULL))
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] app is not ready\n");

        return -RT_EBUSY;
    }

    /* 取得测试前的一致统计快照。 */
    level = rt_hw_interrupt_disable();

    before_attempt = g_event_post_attempt_count;
    before_posted = g_event_post_count;
    before_consumed = g_consume_count;
    before_dropped = g_event_drop_count;

    rt_hw_interrupt_enable(level);

    /*
     * 测试前必须为空，避免正常业务事件改变
     * “8条成功、8条丢弃”的确定性结果。
     */
    if (before_posted != before_consumed)
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] queue is not empty: "
            "posted=%u consumed=%u inflight=%u\n",
            (unsigned int)before_posted,
            (unsigned int)before_consumed,
            (unsigned int)(before_posted - before_consumed));

        return -RT_EBUSY;
    }

    event.type = APP_EVENT_DIAG_REQUEST;
    event.source = APP_EVENT_SOURCE_TEST;
    event.tick = 0;
    event.value = 0;

    send_success = 0;
    send_full = 0;
    send_other_fail = 0;

    /*
     * 重要：只锁调度，不长时间关闭硬件中断。
     * app线程暂时不能消费，因此可确定性填满队列。
     */
    rt_enter_critical();

    for (index = 0;
         index < APP_EVENT_STRESS_ATTEMPTS;
         index++)
    {
        event.tick = rt_tick_get();
        event.value = index;

        result = app_event_post(&event);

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

    /* 必须先恢复调度，再打印和等待。 */
    rt_exit_critical();

    level = rt_hw_interrupt_disable();

    after_attempt = g_event_post_attempt_count;
    after_posted = g_event_post_count;
    after_consumed = g_consume_count;
    after_dropped = g_event_drop_count;

    rt_hw_interrupt_enable(level);

    rt_kprintf(
        "[APP][STRESS] burst attempts=%u "
        "success=%u full=%u other_fail=%u\n",
        (unsigned int)APP_EVENT_STRESS_ATTEMPTS,
        (unsigned int)send_success,
        (unsigned int)send_full,
        (unsigned int)send_other_fail);

    rt_kprintf(
        "[APP][STRESS] counter delta: "
        "attempt=%u posted=%u dropped=%u\n",
        (unsigned int)(after_attempt - before_attempt),
        (unsigned int)(after_posted - before_posted),
        (unsigned int)(after_dropped - before_dropped));

    burst_ok = RT_TRUE;

    if ((after_attempt - before_attempt) !=
        APP_EVENT_STRESS_ATTEMPTS)
    {
        burst_ok = RT_FALSE;
    }

    if (send_success != APP_EVENT_QUEUE_DEPTH)
    {
        burst_ok = RT_FALSE;
    }

    if (send_full !=
        (APP_EVENT_STRESS_ATTEMPTS -
         APP_EVENT_QUEUE_DEPTH))
    {
        burst_ok = RT_FALSE;
    }

    if (send_other_fail != 0U)
    {
        burst_ok = RT_FALSE;
    }

    if ((after_posted - before_posted) != send_success)
    {
        burst_ok = RT_FALSE;
    }

    if ((after_dropped - before_dropped) != send_full)
    {
        burst_ok = RT_FALSE;
    }

    timeout_ticks =
        rt_tick_from_millisecond(
            APP_EVENT_STRESS_TIMEOUT_MS);

    if (timeout_ticks == 0)
    {
        timeout_ticks = 1;
    }

    /*
     * 等待本轮成功投递的事件全部消费。
     * Shell线程可以等待，但正常app_event_post()仍然不阻塞。
     */
    start_tick = rt_tick_get();
    drained = RT_FALSE;

    while ((rt_tick_get() - start_tick) < timeout_ticks)
    {
        level = rt_hw_interrupt_disable();

        after_posted = g_event_post_count;
        after_consumed = g_consume_count;

        rt_hw_interrupt_enable(level);

        if (after_consumed >=
            (before_consumed + send_success))
        {
            drained = RT_TRUE;
            break;
        }

        rt_thread_mdelay(APP_EVENT_STRESS_POLL_MS);
    }

    if (drained != RT_TRUE)
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] drain timeout: "
            "expected=%u consumed_delta=%u\n",
            (unsigned int)send_success,
            (unsigned int)(
                after_consumed - before_consumed));

        return -RT_ETIMEOUT;
    }

    if (after_posted != after_consumed)
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] queue did not return empty: "
            "posted=%u consumed=%u\n",
            (unsigned int)after_posted,
            (unsigned int)after_consumed);

        burst_ok = RT_FALSE;
    }

    rt_kprintf(
        "[APP][STRESS] drain complete: "
        "posted_delta=%u consumed_delta=%u\n",
        (unsigned int)(after_posted - before_posted),
        (unsigned int)(after_consumed - before_consumed));

    /*
     * 压力结束后发送单独的恢复事件。
     * 特殊value用于在UART日志中识别本条消息。
     */
    event.type = APP_EVENT_DIAG_REQUEST;
    event.source = APP_EVENT_SOURCE_TEST;
    event.tick = rt_tick_get();
    event.value = APP_EVENT_RECOVERY_VALUE;

    result = app_event_post(&event);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] recovery post failed: %d\n",
            (int)result);

        return (int)result;
    }

    start_tick = rt_tick_get();
    recovered = RT_FALSE;

    while ((rt_tick_get() - start_tick) < timeout_ticks)
    {
        level = rt_hw_interrupt_disable();

        final_posted = g_event_post_count;
        final_consumed = g_consume_count;
        final_dropped = g_event_drop_count;

        rt_hw_interrupt_enable(level);

        if (final_consumed > after_consumed)
        {
            recovered = RT_TRUE;
            break;
        }

        rt_thread_mdelay(APP_EVENT_STRESS_POLL_MS);
    }

    if (recovered != RT_TRUE)
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] "
            "recovery event consume timeout\n");

        return -RT_ETIMEOUT;
    }

    rt_kprintf(
        "[APP][STRESS] recovery posted=%u consumed=%u "
        "dropped=%u\n",
        (unsigned int)(final_posted - after_posted),
        (unsigned int)(final_consumed - after_consumed),
        (unsigned int)(final_dropped - after_dropped));

    if (((final_posted - after_posted) != 1U) ||
        ((final_consumed - after_consumed) != 1U) ||
        (final_dropped != after_dropped) ||
        (final_posted != final_consumed))
    {
        rt_kprintf(
            "[APP][STRESS][ERROR] "
            "recovery counters do not match\n");

        return -RT_ERROR;
    }

    if (burst_ok != RT_TRUE)
    {
        rt_kprintf(
            "[APP][STRESS][FAIL] "
            "burst result does not match "
            "depth=%u attempts=%u\n",
            (unsigned int)APP_EVENT_QUEUE_DEPTH,
            (unsigned int)APP_EVENT_STRESS_ATTEMPTS);

        return -RT_ERROR;
    }

    rt_kprintf(
        "[APP][STRESS][PASS] "
        "success=%u dropped=%u recovery=ok\n",
        (unsigned int)send_success,
        (unsigned int)send_full);

    return 0;
}


static rt_err_t indicator_selftest(void)
{
    app_event_t event =
    {
        .type   = APP_EVENT_INDICATOR_SELF_TEST,
        .source = APP_EVENT_SOURCE_SYSTEM,
        .tick   = rt_tick_get(),
        .value  = 0
    };

    return app_event_post(&event);
}

/* 简介：构造并发布一条UI语义事件
 * 输入：
 *     action：UI动作类型
 *     source：UI事件的抽象来源
 *     value：动作需要的值类型载荷
 * 返回值：
 *     RT_EOK：事件成功进入UI队列
 *     其他：ui_event_post()返回的真实错误码
 */
static rt_err_t app_request_ui_action(ui_action_t action,ui_event_source_t source,rt_uint32_t value,rt_tick_t key_event_tick)
{
    ui_event_t event =
    {
        .type = action,
        .source = source,
        .key_event_tick = key_event_tick,

        /*
         * 重要：任务11测量的是统一语义进入UI路径，
         * 到项目页面状态处理完成的时间。
         * 原始GPIO事件tick仍保留在app事件日志中。
         */
        .tick = rt_tick_get(),

        .value = value
    };

    return ui_event_post(&event);
}

/*
 * 重要：以下函数只保护统计字段。
 * 临界区内不得调用消息队列、日志或任何可能阻塞的接口。
 */
static void app_record_post_attempt(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    g_event_post_attempt_count++;

    rt_hw_interrupt_enable(level);
}

static void app_record_invalid(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    g_event_invalid_count++;

    rt_hw_interrupt_enable(level);
}

static void app_record_post_drop(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    g_event_drop_count++;

    rt_hw_interrupt_enable(level);
}

static void app_record_post_success(void)
{
    rt_uint32_t inflight;
    rt_base_t level = rt_hw_interrupt_disable();

    g_event_post_count++;

    /*
     * max_inflight是“尚未完成处理的事件数”高水位，
     * 不是直接读取RT-Thread消息队列内部entry字段。
     */
    inflight = g_event_post_count - g_consume_count;
    if (inflight > g_event_max_inflight)
    {
        g_event_max_inflight = inflight;
    }

    rt_hw_interrupt_enable(level);
}

static void app_record_consumed(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    g_consume_count++;

    rt_hw_interrupt_enable(level);
}



/*
 * 简介：复制最近发布的应用配置及计步应用状态。
 * 输入：out 为调用者提供的非空可写缓冲，仅在本次调用使用。
 * 返回值：成功 RT_EOK，尚未发布 -RT_EBUSY，参数错误 -RT_EINVAL，
 *         当前板型未接入配置协调时返回 -RT_ENOSYS。
 * 说明：应用线程发布，读取方在短临界区复制，随后独立处理副本。
 */
rt_err_t app_config_get_snapshot(app_config_snapshot_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

#ifdef WATCH_APP_CONFIG_ENABLED
    rt_err_t rc = -RT_EBUSY;

    rt_enter_critical();

    // 有效标志和整份快照在同一临界区内读取。
    if (g_app_cfg_published_valid)
    {
        *out = g_app_cfg_published;
        rc = RT_EOK;
    }

    rt_exit_critical();
    return rc;
#else
    return -RT_ENOSYS;
#endif
}

/*
 * 简介：读取 app 线程最近一次发布的亮度策略快照。
 * 输入：out 为调用者提供的非空输出缓冲区。
 * 返回值：成功返回 RT_EOK。out 为空返回 -RT_EINVAL，
 *         首份快照尚未发布返回 -RT_EBUSY，
 *         当前板型未接入配置协调时返回 -RT_ENOSYS。
 * 说明：由线程上下文调用。在短临界区内检查发布标记并复制整份快照。
 *       快照中的亮度值是策略目标。返回错误时保留 out 原有内容。
 */
rt_err_t app_brightness_get_snapshot(app_brightness_snapshot_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

#ifdef WATCH_APP_CONFIG_ENABLED
    // 首份快照尚未发布时，调用者可以稍后重读。
    rt_err_t rc = -RT_EBUSY;

    // 与发布端使用同一临界区，确保可读标记与快照内容一致。
    rt_enter_critical();
    if (g_app_brightness_published_valid)
    {
        *out = g_app_brightness_published;
        rc = RT_EOK;
    }
    rt_exit_critical();
    return rc;
#else
    return -RT_ENOSYS;
#endif
}

#ifdef WATCH_APP_CONFIG_ENABLED
/*
 * 简介：读取配置服务快照，确定 app 当前采用的配置目标。
 * 输入：now 为本轮 app 处理使用的 RT-Thread 单调 tick。
 * 返回值：无。结果写入 app 线程独占的 g_app_cfg.view。
 * 说明：取锁使用零等待。启动等待达到 1000 ms 时先采用默认值，
 *       后续仍轮询并接纳迟到的配置结果。计步目标首次确定或实际变化时，
 *       递增 goal_revision，供计步请求处理识别目标变化。
 */
static void app_config_update_target(rt_tick_t now)
{
    app_config_snapshot_t *view = &g_app_cfg.view;
    config_service_status_t cfg;
    config_values_t target;
    app_config_source_t source = APP_CFG_SOURCE_WAIT;
    bool have_target = false;

    // 等 app 领取启动交接后，再使用启动返回值和计时起点。
    if (!g_app_cfg.boot_adopted)
    {
        return;
    }

    // 锁忙立即返回。只有取快照成功时才读取 cfg 的内容。
    view->cfg_snapshot_rc = config_service_try_get_status(&cfg);
    if (view->cfg_snapshot_rc == RT_EOK)
    {
        // 复制加载、保存和提交状态，供 UI 和 BLE 诊断读取。
        view->cfg_phase = cfg.phase;
        view->load_reason = cfg.load_reason;
        view->saved = cfg.saved;
        view->saved_valid = cfg.saved_valid;
        view->dirty = cfg.dirty;
        view->committing = cfg.committing;
        view->save_pending = cfg.save_pending;
        view->desired_generation = cfg.desired_generation;
        view->result_generation = cfg.result_generation;
        view->active_sequence = cfg.active_sequence;
        view->load_error = cfg.load_error;
        view->save_stage = cfg.last_commit.stage;
        view->save_error = cfg.last_commit.error;

        switch (cfg.phase)
        {
        case CONFIG_SERVICE_READY:
        case CONFIG_SERVICE_READ_ONLY:
        case CONFIG_SERVICE_NEEDS_INIT:
        case CONFIG_SERVICE_FAULT:
            /*
             * 这些阶段的 desired 已由配置服务确定。
             * 启动加载失败时它可以是默认值。保存失败时它仍可能是
             * 之前已接纳的 RAM 目标，继续采用它可保留本地设置。
             */
            target = cfg.desired;
            have_target = true;

            if (cfg.saved_valid && config_values_equal(&target, &cfg.saved))
            {
                source = APP_CFG_SOURCE_SAVED;
            }
            else if (cfg.saved_valid || cfg.dirty || cfg.committing)
            {
                source = APP_CFG_SOURCE_RAM_TARGET;
            }
            else
            {
                source = APP_CFG_SOURCE_DEFAULT;
            }
            break;

        default:
            // STOPPED 或 STARTING 时继续使用已有目标，或等待首次加载。
            break;
        }
    }

    if (!have_target)
    {
        // 已有可用目标时，遇到暂时锁忙或服务仍在加载就沿用它。
        if (g_app_cfg.goal_valid)
        {
            return;
        }

        if (view->cfg_start_rc != RT_EOK)
        {
            // worker 启动直接失败，本轮即可采用安全默认值。
            source = APP_CFG_SOURCE_DEFAULT;
        }
        else
        {
            const rt_tick_t wait_ticks = rt_tick_from_millisecond(APP_CFG_BOOT_WAIT_MS);
            const rt_tick_t elapsed = (rt_tick_t)(now - g_app_cfg.cfg_start_tick);
            const rt_tick_t tick_max = (rt_tick_t)-1;

            /*
             * 无符号差值支持 tick 回绕。若 now 恰好采在启动交接前，
             * 差值会落到后半圈，本轮继续等待。
             */
            if (elapsed > tick_max / 2u || elapsed < wait_ticks)
            {
                return;
            }

            source = APP_CFG_SOURCE_TIMEOUT;
        }

        target = config_values_defaults();
    }

    // 先比较旧目标，再覆盖 view。来源和亮度变化无需重投计步请求。
    if (!g_app_cfg.goal_valid ||
        view->target.motion_enabled != target.motion_enabled)
    {
        ++g_app_cfg.goal_revision;
    }

    view->target = target;
    view->source = source;
    g_app_cfg.goal_valid = true;
}

/*
 * 简介：发布一次启动结果，允许 app 线程开始协调本地配置。
 * 输入：cfg_rc 和 motion_rc 是服务启动返回值；cfg_start_tick 是配置启动起点。
 * 返回值：无。
 * 说明：由主启动路径调用一次，临界区只发布交接字段，ready 最后写入。
 */
static void app_config_boot_publish(rt_err_t cfg_rc, rt_err_t motion_rc, rt_tick_t cfg_start_tick)
{
    rt_enter_critical();

    // 先写入完整的启动交接数据。
    g_app_cfg_boot.cfg_start_rc = cfg_rc;
    g_app_cfg_boot.motion_init_rc = motion_rc;
    g_app_cfg_boot.cfg_start_tick = cfg_start_tick;

    // 最后标记可领取。即使某个服务启动失败，也要把结果交给 app。
    g_app_cfg_boot.ready = true;

    rt_exit_critical();
}

/*
 * 简介：发布应用线程已经组装好的配置与运动状态。
 * 输入：now 为本次发布的单调系统 tick。
 * 返回值：无。
 * 说明：仅 app 线程调用。先更新工作快照的时间，
 *       再在短临界区内发布整份快照和有效标志。
 */
static void app_config_publish(rt_tick_t now)
{
    // view 由 app 线程独占，可以在临界区外更新发布时间。
    g_app_cfg.view.published_tick = now;

    rt_enter_critical();

    // 发布同一轮处理完成的状态，最后标记快照可读。
    g_app_cfg_published = g_app_cfg.view;
    g_app_cfg_published_valid = true;

    rt_exit_critical();
}


/*
 * 简介：根据最新计步目标和运动服务实况，按需提交一次启停请求。
 * 输入：now 为本轮 app 处理使用的 RT-Thread 单调 tick。
 * 返回值：无。请求受理结果和应用状态写入 g_app_cfg.view。
 * 说明：仅 app 线程调用。同一时间只跟踪一条启停请求。
 *       受理时冻结请求目标和修订号，后续由 app_motion_check_result()
 *       查询终态并确认实际状态。
 */
static void app_motion_step(rt_tick_t now)
{
    app_config_snapshot_t *view = &g_app_cfg.view;
    motion_snapshot_t snapshot;
    motion_service_state_t expected_state;
    uint32_t request_id = 0U;
    bool enable;
    rt_err_t rc;

    if (!g_app_cfg.goal_valid)
    {
        view->motion_apply_state = APP_MOTION_WAIT_CONFIG;
        return;
    }

    /*
     * 已有请求等待终态，或成功终态仍在等待实况确认。
     * 即使配置目标已变化，也先保留原请求的 ID、修订号和启停值。
     * 在途期间的应用状态由 app_motion_check_result() 推进。
     */
    if (view->motion_request_id != 0U || g_app_cfg.verify_pending)
    {
        return;
    }

    if (view->motion_init_rc != RT_EOK)
    {
        view->motion_state_valid = false;
        view->motion_apply_state = APP_MOTION_FAILED;
        view->motion_apply_rc = view->motion_init_rc;
        return;
    }

    /*
     * 读取运动 worker 发布的状态。现有接口有约 5 ms 的取锁上限。
     * 只有本轮读回成功，才使用 snapshot.state 判断是否需要提交。
     */
    rc = motion_service_get_snapshot(&snapshot);
    view->motion_state_valid = (rc == RT_EOK);
    if (view->motion_state_valid)
    {
        view->motion_state = snapshot.state;
    }

    /*
     * 当前修订已经失败，保留该次应用结果，避免每轮重复投递。
     * 仍更新实况字段，方便诊断。目标翻转并产生新修订后可重新评估。
     */
    if (g_app_cfg.failed_revision_valid &&
        g_app_cfg.failed_revision == g_app_cfg.goal_revision)
    {
        return;
    }

    if (rc != RT_EOK)
    {
        view->motion_apply_state = APP_MOTION_WAIT_SERVICE;
        view->motion_apply_rc = rc;
        return;
    }

    if (snapshot.state == MOTION_SERVICE_FAULT)
    {
        view->motion_apply_state = APP_MOTION_FAILED;
        view->motion_apply_rc = -RT_ERROR;
        return;
    }

    if (snapshot.state != MOTION_SERVICE_RUNNING &&
        snapshot.state != MOTION_SERVICE_STOPPED)
    {
        // 例如状态还是 BOOT，等 worker 发布可用的运行状态。
        view->motion_apply_state = APP_MOTION_WAIT_SERVICE;
        view->motion_apply_rc = RT_EOK;
        return;
    }

    enable = (view->target.motion_enabled != 0U);
    expected_state = enable ? MOTION_SERVICE_RUNNING : MOTION_SERVICE_STOPPED;

    if (snapshot.state == expected_state)
    {
        // 实际状态已经满足最新目标，直接确认应用成功。
        view->motion_apply_state = APP_MOTION_APPLIED;
        view->motion_apply_rc = RT_EOK;
        return;
    }

    // 只有 STOPPED→启用或 RUNNING→停用才需要提交控制请求。
    rc = enable ? motion_service_request_start(&request_id)
                : motion_service_request_stop(&request_id);
    view->motion_apply_rc = rc;

    if (rc != RT_EOK)
    {
        // 本次投递被拒绝。记录对应修订，防止轮询重复提交同一目标。
        g_app_cfg.failed_revision = g_app_cfg.goal_revision;
        g_app_cfg.failed_revision_valid = true;
        view->motion_apply_state = APP_MOTION_FAILED;
        return;
    }

    // RT_EOK 表示请求已入队。保存本次请求的身份和受理时对应的目标。
    g_app_cfg.request_revision = g_app_cfg.goal_revision;
    g_app_cfg.request_enable = enable;
    g_app_cfg.request_tick = now;
    g_app_cfg.timeout_reported = false;
    view->motion_request_id = request_id;
    view->motion_apply_state = APP_MOTION_PENDING;
}

/*
 * 简介：按请求 ID 跟踪计步启停终态，成功后读回运动服务实况。
 * 输入：now 为本轮 app 处理使用的 RT-Thread 单调 tick。
 * 返回值：无。更新请求跟踪字段和 app 工作快照。
 * 说明：仅 app 线程调用。等待终态超时后保留在途 ID。
 *       旧修订的请求结束后，由 app_motion_step() 处理最新目标。
 */
static void app_motion_check_result(rt_tick_t now)
{
    app_config_snapshot_t *view = &g_app_cfg.view;
    motion_request_result_t result;
    motion_snapshot_t snapshot;
    motion_service_state_t expected_state;
    app_motion_apply_state_t outcome = APP_MOTION_UNCONFIRMED;
    rt_err_t outcome_rc = -RT_ETIMEOUT;
    rt_err_t rc;
    const bool current_revision = (g_app_cfg.request_revision == g_app_cfg.goal_revision);

    if (view->motion_request_id == 0U)
    {
        return;
    }

    /*
    * 旧请求继续占用在途位置，等待原 ID 返回终态。
    * 当前目标先显示等待协调，并清除上一轮留下的旧请求错误。
    */
    if (!current_revision)
    {
        view->motion_apply_state = APP_MOTION_WAIT_SERVICE;
        view->motion_apply_rc = RT_EOK;
    }

    if (!g_app_cfg.verify_pending)
    {
        rc = motion_service_get_result(view->motion_request_id, &result);

        if (rc == -RT_EEMPTY)
        {
            /*
             * 该 ID 已经受理过，且运动服务只回收已完成的结果槽。
             * 如果结果已被回收，可以结束跟踪，但无法确认执行结果。
             */
            outcome_rc = rc;
            goto finish;
        }

        if (rc != RT_EOK ||
            (result.state != MOTION_RESULT_OK &&
             result.state != MOTION_RESULT_FAILED))
        {
            /*
             * 查询暂时失败，或请求仍处于 PENDING/RUNNING。
             * 2000 ms 到期只报告一次，保留 ID 以接收迟到的终态。
             */
            if (!g_app_cfg.timeout_reported &&
                (rt_tick_t)(now - g_app_cfg.request_tick) >=
                    rt_tick_from_millisecond(APP_CFG_MOTION_RESULT_MS))
            {
                // 到期标记属于这条在途请求，保留原 ID 继续查询。
                g_app_cfg.timeout_reported = true;

                // 只有该请求仍对应当前目标，才在应用快照中显示超时。
                if (current_revision)
                {
                    view->motion_apply_state = APP_MOTION_UNCONFIRMED;
                    view->motion_apply_rc = -RT_ETIMEOUT;
                }
            }
            return;
        }

        if (result.state == MOTION_RESULT_FAILED)
        {
            outcome = APP_MOTION_FAILED;
            outcome_rc = (rt_err_t)result.error;
            goto finish;
        }

        /*
         * 已收到成功终态。保存该请求的会话和运行代际，
         * 从本轮开始计算独立的 500 ms 实况确认期限。
         */
        g_app_cfg.terminal = result;
        g_app_cfg.verify_pending = true;
        g_app_cfg.verify_tick = now;
        view->motion_apply_state = APP_MOTION_VERIFY;
        view->motion_apply_rc = RT_EOK;
    }

    if (!current_revision)
    {
        /*
         * 旧请求已收到终态，目标在等待期间发生了变化。
         * 释放旧 ID，下一轮由 app_motion_step() 按最新目标判断
         */
        goto finish;
    }

    if ((rt_tick_t)(now - g_app_cfg.verify_tick) >=
        rt_tick_from_millisecond(APP_CFG_MOTION_VERIFY_MS))
    {
        // 期限内未确认实况，按 UNCONFIRMED 收尾。
        goto finish;
    }

    // 用请求受理时冻结的启停值，核对这一条请求对应的实际状态。
    expected_state = g_app_cfg.request_enable ? MOTION_SERVICE_RUNNING
                                              : MOTION_SERVICE_STOPPED;
    rc = motion_service_get_snapshot(&snapshot);
    view->motion_state_valid = (rc == RT_EOK);

    if (view->motion_state_valid)
    {
        view->motion_state = snapshot.state;

        // 状态、会话和运行代际都匹配，才确认本请求的目标已应用。
        if (snapshot.state == expected_state &&
            snapshot.session_id == g_app_cfg.terminal.session_id &&
            snapshot.run_generation == g_app_cfg.terminal.run_generation)
        {
            outcome = APP_MOTION_APPLIED;
            outcome_rc = RT_EOK;
            goto finish;
        }
    }

    // 快照暂时不可用或尚未匹配，下一轮继续确认。
    return;

finish:
    view->motion_request_id = 0U;
    g_app_cfg.verify_pending = false;
    g_app_cfg.timeout_reported = false;

    if (!current_revision)
    {
        // 旧请求的成功、失败或结果缺失都不写到最新目标上。
        view->motion_apply_state = APP_MOTION_WAIT_SERVICE;
        view->motion_apply_rc = RT_EOK;
        return;
    }

    view->motion_apply_state = outcome;
    view->motion_apply_rc = outcome_rc;

    if (outcome != APP_MOTION_APPLIED)
    {
        // 保留失败或未确认结果，防止 app_motion_step() 立即重投同一修订。
        g_app_cfg.failed_revision = g_app_cfg.request_revision;
        g_app_cfg.failed_revision_valid = true;
    }
}

/*
 * 简介：消费设置编辑事件，并记录配置服务是否接纳。
 * 输入：event 为 app 正在消费的事件，处理器只在调用期间借用。
 * 返回值：无。结果写入 app 线程持有的工作快照。
 * 说明：先检查原始动作编号，再转为枚举。由下一轮 app_config_step()
 *       更新配置目标和业务状态后统一发布快照。
 */
static void app_handle_settings_edit(const app_event_t *event)
{
    app_config_snapshot_t *view = &g_app_cfg.view;
    rt_err_t rc = -RT_EINVAL;

    if (event == RT_NULL || event->type != APP_EVENT_SETTINGS_EDIT)
    {
        return;
    }

    // 每消费一条编辑事件，最终计入 accepted 或 rejected。
    ++view->edit_seen;

    // value 是原始 32 位载荷。通过来源和范围检查后才转换枚举。
    if (event->source == APP_EVENT_SOURCE_UI &&
        event->value > (rt_uint32_t)CONFIG_EDIT_NONE &&
        event->value < (rt_uint32_t)CONFIG_EDIT_COUNT)
    {
        /*
         * 服务在同一把锁下基于最新目标应用动作。
         * 当前快照已有 desired_generation，本轮无需单独保存返回代际。
         */
        rc = config_service_submit_edit((config_edit_action_t)event->value,RT_NULL);
    }

    view->last_edit_rc = rc;
    if (rc == RT_EOK)
    {
        ++view->edit_accepted;
    }
    else
    {
        ++view->edit_rejected;
    }

    // 工作快照随下一轮配置协调统一发布。
}

/*
 * 简介：执行一轮应用配置与计步状态协调。
 * 输入：now 为本轮 app 处理使用的 RT-Thread 单调 tick。
 * 返回值：无。完成本轮处理后发布一份应用层快照。
 * 说明：仅 app 线程调用。首次等待并领取启动交接，
 *       后续各轮继续处理配置和计步请求。临界区只用于复制交接数据。
 */
static void app_config_step(rt_tick_t now)
{
    if (!g_app_cfg.boot_adopted)
    {
        app_config_boot_t boot;

        // 与启动发布端使用相同的临界区，一次复制 ready 和对应的结果。
        rt_enter_critical();
        boot = g_app_cfg_boot;
        rt_exit_critical();

        // 启动流程尚未发布交接，留到下一轮轮询再检查。
        if (!boot.ready)
        {
            return;
        }

        // 将启动结果和计时起点转入 app 线程的私有上下文。
        g_app_cfg.view.cfg_start_rc = boot.cfg_start_rc;
        g_app_cfg.view.motion_init_rc = boot.motion_init_rc;
        g_app_cfg.cfg_start_tick = boot.cfg_start_tick;

        // 字段复制完成后再标记已领取，后续轮次跳过这段逻辑。
        g_app_cfg.boot_adopted = true;
    }

    // 1. 读配置快照，确定最新目标，并在计步开关变化时更新目标修订号。
    app_config_update_target(now);

    if (g_app_cfg.view.motion_request_id != 0U)
    {
        // 2. 按旧请求 ID 追踪终态。旧请求收尾时释放它占用的跟踪位置。
        app_motion_check_result(now);
    }
    else
    {
        // 3. 有请求在途就继续等待，空闲时按最新目标决定是否提交启停。
        app_motion_step(now);
    }

    // 4. 发布同一轮的配置目标、保存状态和计步应用进度。
    app_config_publish(now);
}

/*
 * 简介：将传感器服务报告的器件状态转换为亮度策略使用的 ALS 状态。
 * 输入：state 为 ALS 器件在本轮传感器快照中的运行状态。
 * 返回值：对应的亮度策略 ALS 状态。未初始化或未知状态返回 WAITING。
 * 说明：保留暂时失败与离线的区别。器件处于 READY 时，
 *       策略仍需检查样本有效性、年龄和照度估算结果。
 */
static brightness_als_state_t app_brightness_als_state(
    sensor_device_state_t state)
{
    switch (state)
    {
        case SENSOR_DEVICE_STATE_READY:
            return BRIGHTNESS_ALS_READY;

        case SENSOR_DEVICE_STATE_TEMP_FAILED:
            return BRIGHTNESS_ALS_TEMP_FAILED;

        case SENSOR_DEVICE_STATE_OFFLINE:
            return BRIGHTNESS_ALS_OFFLINE;

        case SENSOR_DEVICE_STATE_UNINITIALIZED:
        default:
            return BRIGHTNESS_ALS_WAITING;
    }
}

/*
 * 简介：将传感器服务的照度估算原因转换为亮度策略使用的估算分类。
 * 输入：reason 为 ALS 样本携带的照度估算原因。
 * 返回值：对应的亮度策略估算分类。器件数据无效、增益不匹配、
 *         计算失败或未知原因返回 INVALID。
 * 说明：单独保留零计数、红外占优和饱和。有效零计数可按 0 mlux
 *       参与暗档判断，红外占优和饱和分别进入对应的回退分支。
 */
static brightness_estimate_t app_brightness_als_estimate(
    sensor_als_estimate_reason_t reason)
{
    switch (reason)
    {
        case SENSOR_ALS_REASON_OK:
            return BRIGHTNESS_ESTIMATE_OK;

        case SENSOR_ALS_REASON_ZERO_COUNTS:
            return BRIGHTNESS_ESTIMATE_ZERO_COUNTS;

        case SENSOR_ALS_REASON_IR_DOMINANT:
            return BRIGHTNESS_ESTIMATE_IR_DOMINANT;

        case SENSOR_ALS_REASON_SATURATED:
            return BRIGHTNESS_ESTIMATE_SATURATED;

        case SENSOR_ALS_REASON_DEVICE_INVALID:
        case SENSOR_ALS_REASON_GAIN_MISMATCH:
        case SENSOR_ALS_REASON_MATH_ERROR:
        default:
            return BRIGHTNESS_ESTIMATE_INVALID;
    }
}

/*
 * 简介：将 RT-Thread 单调 tick 换算为亮度策略使用的毫秒时间戳。
 * 输入：ticks 为 app 扩展后的 64 位 tick 值，频率为 RT_TICK_PER_SECOND。
 * 返回值：换算后取低 32 位的整数毫秒值，舍去不足 1 ms 的部分。
 * 说明：当前时刻和采样时刻均用此函数换算。策略通过无符号差值
 *       计算样本年龄和发布间隔，可跨越一次毫秒时间戳回绕。
 */
static uint32_t app_brightness_ticks_to_ms(uint64_t ticks)
{
    return (uint32_t)((ticks * UINT64_C(1000)) / RT_TICK_PER_SECOND);
}

/*
 * 简介：初始化 app 线程独占的亮度策略状态和单调时基。
 * 输入：无。
 * 返回值：无。
 * 说明：由 app 线程在进入周期循环前调用一次。用当前 RT-Thread
 *       tick 初始化扩展时基，后续每轮累加经过的 tick。
 */
static void app_brightness_init(void)
{
    // 初始化滤波、覆盖和目标发布状态，首轮策略计算时再生成输出。
    brightness_policy_init(&g_app_brightness_policy);

    // 使用同一次 tick 读取建立原始计数基准和 64 位扩展时基。
    g_app_brightness_last_tick = rt_tick_get();
    g_app_brightness_clock_ticks = g_app_brightness_last_tick;
}

/*
 * 简介：执行一轮亮度策略计算，并发布结果快照。
 * 输入：无。使用 app 当前采用的配置目标和本轮读取的传感器快照。
 * 返回值：无。策略计算成功后发布一份亮度结果，供其他线程按值读取。
 * 说明：仅由 app 线程调用。读取快照、换算时间和计算策略均在
 *       发布临界区外完成。ALS 读取失败时仍推进策略的单调时间。
 */
static void app_brightness_step(void)
{
    brightness_policy_input_t input = {0};
    app_brightness_snapshot_t next = {0};
    sensor_snapshot_t sensor;
    const config_values_t *target = &g_app_cfg.view.target;

    // 保留快照接口的原始返回码，供策略输入分类和后续诊断。
    next.als_snapshot_rc = sensor_service_get_snapshot(&sensor);

    // 在快照读取返回后取本轮 tick，将读取等待计入实际经过时间。
    const rt_tick_t now = rt_tick_get();

    // 先按原始 tick 宽度计算差值，再累加到 64 位时基，支持 tick 回绕。
    g_app_brightness_clock_ticks +=
        (rt_tick_t)(now - g_app_brightness_last_tick);
    g_app_brightness_last_tick = now;
    input.now_ms = app_brightness_ticks_to_ms(g_app_brightness_clock_ticks);

    // 使用 app 已选定的运行目标，包含等待配置超时后采用的默认值。
    input.config_valid = g_app_cfg.goal_valid;
    input.auto_enabled = target->auto_brightness != 0U;
    input.locked_override = target->manual_override != 0U;
    input.manual_pct = target->brightness_pct;

    // 本轮无临时覆盖动作。持久手动覆盖由 locked_override 表达。
    input.override_action = BRIGHTNESS_OVERRIDE_NONE;

    // 默认按 ALS 不可用处理。快照锁忙或等待超时单独报告为 BUSY。
    input.als.read = BRIGHTNESS_ALS_UNAVAILABLE;
    if (next.als_snapshot_rc == -RT_ETIMEOUT ||
        next.als_snapshot_rc == -RT_EBUSY)
    {
        input.als.read = BRIGHTNESS_ALS_READ_BUSY;
    }
    else if (next.als_snapshot_rc == RT_EOK)
    {
        const sensor_device_status_t *status = &sensor.als_status;
        const sensor_als_sample_t *sample = &sensor.als;

        // 快照复制成功后，先传递器件当前状态和最近一次有效样本的可用性。
        input.als.read = BRIGHTNESS_ALS_READ_OK;
        input.als.state = app_brightness_als_state(status->state);
        input.als.status_valid = status->valid != RT_FALSE;
        input.als.stale = status->stale != RT_FALSE;

        if (input.als.status_valid)
        {
            const rt_tick_t sample_age_ticks =
                (rt_tick_t)(now - sample->sample_tick);

            // 从本轮扩展时基减去样本年龄，还原该帧原始采样时刻。
            // 重读同一帧时，当前时间会前进，采样时刻保持不变。
            input.als.sample_ms = app_brightness_ticks_to_ms(
                g_app_brightness_clock_ticks - sample_age_ticks);

            // 使用 ALS 自身的序号去重，并分别传递状态与样本的配置版本。
            input.als.seq = status->seq;
            input.als.status_config_version = status->config_version;
            input.als.sample_config_version = sample->config_version;

            // 分开传递原始样本有效性、照度估算有效性和饱和原因。
            input.als.sample_valid = sample->valid != RT_FALSE;
            input.als.lux_valid = sample->estimate.lux_valid != RT_FALSE;
            input.als.saturated = sample->estimate.saturated != RT_FALSE;
            input.als.estimate = app_brightness_als_estimate( sample->estimate.reason);
            input.als.lux_mlux = sample->estimate.lux_mlux;

            // 保留样本实际使用的参数，供策略检查是否匹配预期配置。
            input.als.gain = sample->gain;
            input.als.integration_ms = sample->integration_ms;
            input.als.repeat_ms = sample->repeat_ms;
        }
    }

    // 由策略统一处理预热、回退、滞回和限频。计算成功才发布本轮结果。
    if (!brightness_policy_step(&g_app_brightness_policy, &input, &next.output))
    {
        return;
    }
    next.published_tick = rt_tick_get();

    // 在同一临界区写入完整快照和可读标记，供读取方一致复制。
    rt_enter_critical();
    g_app_brightness_published = next;
    g_app_brightness_published_valid = true;
    rt_exit_critical();
}


#endif


#ifdef RT_USING_FINSH

#ifdef WATCH_APP_CONFIG_ENABLED

static int brightness_diag(void)
{
    app_brightness_snapshot_t snapshot;

    /* 由 getter 复制最近发布的完整快照，后续打印只使用局部副本。 */
    const rt_err_t rc = app_brightness_get_snapshot(&snapshot);
    if (rc != RT_EOK)
    {
        /* 首份快照尚未发布时，getter 返回 -RT_EBUSY。 */
        rt_kprintf("[BRIGHTNESS][SNAPSHOT] rc=%d\n", (int)rc);
        return (int)rc;
    }

    const brightness_policy_output_t *out = &snapshot.output;

    /* target 是经限频和斜率处理后的目标，requested 是本轮期望值。 */
    rt_kprintf("[BRIGHTNESS][TARGET] target_pct=%u requested_pct=%u target_seq=%u\n",
               (unsigned int)out->target_pct,
               (unsigned int)out->requested_pct,
               (unsigned int)out->target_seq);

    /* 来源和原因使用枚举数值，方便串口脚本解析。 */
    rt_kprintf("[BRIGHTNESS][STATE] source=%u reason=%u als_snapshot_rc=%d\n",
               (unsigned int)out->source,
               (unsigned int)out->reason,
               (int)snapshot.als_snapshot_rc);

    /* age_ms 是策略计算该快照时的样本年龄。未知时显示 --。 */
    if (out->age_known)
    {
        rt_kprintf("[BRIGHTNESS][ALS] age_known=1 age_ms=%u window=%u/3\n",
                   (unsigned int)out->age_ms,
                   (unsigned int)out->window_count);
    }
    else
    {
        rt_kprintf("[BRIGHTNESS][ALS] age_known=0 age_ms=-- window=%u/3\n",
                   (unsigned int)out->window_count);
    }

    return RT_EOK;
}

MSH_CMD_EXPORT(brightness_diag, show latest brightness policy snapshot);

#endif /* WATCH_APP_CONFIG_ENABLED */


MSH_CMD_EXPORT(app_stats,
                show application event queue statistics);
MSH_CMD_EXPORT(task11_resources,
                show task11 heap queue latency and thread baseline);
MSH_CMD_EXPORT(app_event_flood,
                inject events to verify queue full handling);
MSH_CMD_EXPORT(indicator_selftest,
                Perform RGB short-term self-test);

#endif