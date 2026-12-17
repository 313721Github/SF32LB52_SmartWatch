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
#include "ui_display.h"

#ifdef WATCH_EVENT_HEALTH_ENABLED
#include "health_event_source.h"

typedef struct
{
    app_event_t event;     // 原业务消息，保留按键 tick 和载荷语义。
    health_work_t health;  // 本队列独立的请求身份和时间预算。
} app_queue_msg_t;

static health_event_source_t g_app_event_health; // App 投递、消费和监测共用的跟踪表。
#else
typedef app_event_t app_queue_msg_t;
#endif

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
static rt_err_t app_handle_settings_edit(const app_event_t *event);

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


//自动亮度
#if defined(WATCH_APP_CONFIG_ENABLED) && \
    defined(BSP_LCD_HAS_CHECKED_PANEL_POWER) && !UI_DISPLAY_PANEL_TEST_ENABLED
#define APP_POWER_ENABLED 1
#else
#define APP_POWER_ENABLED 0
#endif

#if APP_POWER_ENABLED
#define APP_POWER_POLL_MS       20U
#define APP_POWER_SUBMIT_MS    200U
#define APP_POWER_RESULT_MS   1500U
#define APP_POWER_PHASE_TERMINAL_KEEP_MS 5000U
#define APP_POWER_PRODUCT_IDLE   1

typedef struct
{
    uint32_t press_seq;          /* 每个新按下一次，缓存重复帧不推进。 */
    rt_tick_t down_tick;         /* KEY1 用消抖事件 tick，触摸用原始读取 tick。 */
    rt_bool_t held;
    rt_bool_t swallow;           /* 当前手势是否隔离，持续到这段手势收尾。 */
} app_power_gesture_t;

typedef struct
{
    app_power_gesture_t key1;
    app_power_gesture_t touch;
    app_power_input_gate_t gate;
    rt_bool_t touch_seen;
    rt_bool_t touch_drain_pending;
    power_reason_t wake_pending;    /* 暂存首个唤醒，快速按下后松手也能被 app 取到。 */
    rt_tick_t wake_tick;
    power_reason_t last_wake;       /* 最近被 App 消费的物理唤醒，仅供诊断。 */
    rt_tick_t last_wake_tick;
    rt_bool_t wake_allowed;         /* 由 App 根据当前状态发布。 */
    rt_bool_t activity_pending;     /* 普通活动尚未被 App 取走。 */
    rt_tick_t activity_tick;        /* 最近一次普通活动的原始 tick。 */

} app_power_inputs_t;

static app_power_inputs_t g_power_inputs;
/* 只有 App 线程推进已取件的序号，生产者序号由输入回调维护。 */
static uint32_t g_power_sampled_key_seq;
static uint32_t g_power_sampled_touch_seq;
static power_policy_t g_power_policy;
static app_power_snapshot_t g_power_published;
static bool g_power_published_valid;
static bool g_power_ready;
static bool g_power_submit_blocked;  // 受理回执登记异常时，停止发新请求。
static bool g_power_last_manual_busy;
static rt_err_t g_power_last_submit_rc = -RT_EBUSY;

//公开函数声明
/* RT_EOK 表示 app 队列已接纳，UI 是否受理需查快照。 */
rt_err_t app_power_post_manual(power_command_t command);        //向 app 线程投递一条手动面板开关命令
rt_err_t app_power_get_snapshot(app_power_snapshot_t *out);     //复制 app 最近发布的一份完整电源快照
rt_bool_t app_power_touch_sample(rt_bool_t pressed, rt_bool_t more, rt_bool_t ui_blocked, rt_tick_t tick);
app_power_input_gate_t app_power_input_gate_get(void);

//私有函数声明
static void app_power_init(void);                                   //初始化 app 线程独占的电源策略
static void app_power_step(rt_tick_t now, power_command_t manual);  //读取本轮配置和 UI 观察，推进电源策略并发布完整快照
static power_ui_terminal_t app_power_map_terminal(ui_display_outcome_t outcome);  //将 UI 面板请求结果转换为纯策略使用的终态
static rt_err_t app_power_read_ui(power_policy_input_t *input);     //从 UI 读取当前电源状态，填充策略输入结构体
static rt_err_t app_power_submit(const power_policy_action_t *action);//向 UI 提交一条策略动作，并立即登记本次提交回执

static rt_bool_t app_power_release_pending_locked(void);
static void app_power_begin_gesture_locked(app_power_gesture_t *gesture,rt_tick_t tick,
                                          rt_bool_t swallow, power_reason_t wake_reason);
static rt_bool_t app_power_key1_sample(const button_event_t *event);
static rt_bool_t app_power_collect_input(power_policy_input_t *input);
static void app_power_expire_phase_terminal(power_phase_progress_t *phase, uint32_t now,
                                            uint32_t keep_ticks);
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
static rt_err_t app_handle_event(const app_event_t *event); //接收消息后的处理函数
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
     * 每条消息大小为sizeof(app_queue_msg_t)，最多存放APP_EVENT_QUEUE_DEPTH条消息。
     */
#ifdef WATCH_EVENT_HEALTH_ENABLED
    health_event_start(&g_app_event_health);
#endif
    g_event_queue=rt_mq_create("app_evt",sizeof(app_queue_msg_t),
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

#if APP_POWER_ENABLED
        if (!app_power_key1_sample(button_event))
        {
            return RT_EOK;  /* 手势已消费，按键驱动无需记为回调失败。 */
        }
#endif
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


/*
 * 简介：以非阻塞方式向 App 队列投递一条消息。
 * 输入：event 为调用者提供的非空业务事件，投递时按值复制。
 * 返回值：队列接纳返回 RT_EOK，参数非法或队列拒绝时返回对应错误。
 * 说明：健康凭据随消息复制。队列接纳只说明投递成功，本地处理结果由消费者结算。
 */
rt_err_t app_event_post(const app_event_t *event)
{
    rt_err_t result;
    app_queue_msg_t message;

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
#ifdef WATCH_EVENT_HEALTH_ENABLED
    uint32_t budget_ms = HEALTH_EVENT_BUDGET_MS;
    if (event->type == APP_EVENT_INDICATOR_SELF_TEST)
    {
        /* RGB 自检遍历各状态，每段有 100 ms 的既有等待。 */
        budget_ms += (INDICATOR_STATE_COUNT - INDICATOR_STATE_BOOTING) * 100U;
    }
    message.event = *event;
    message.health = health_event_reserve(&g_app_event_health,
                        (uint32_t)rt_tick_from_millisecond(budget_ms));
#else
    message = *event;
#endif

    /*
     * 重要：正常业务发送必须保持非阻塞。
     * 队列满时安全丢弃，不重试、不覆盖旧消息。
     */
    result =rt_mq_send(
        g_event_queue,
        &message,
        sizeof(message)
    );
#ifdef WATCH_EVENT_HEALTH_ENABLED
    /* 消费者可能已经取件，按原身份确认发送结果，避免重建已结束的待办。 */
    health_event_post_result(&g_app_event_health, &message.health, result);
#endif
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

/*
 * 简介：运行 App 轮询与队列消费循环。
 * 输入：parameter 未使用。
 * 返回值：无。
 * 说明：按原周期推进配置、亮度和电源。事件取件后保留原 ID，处理结束再写健康终态。
 */
static void app_thread_entry(void *parameter)
{
    app_queue_msg_t message;
    rt_err_t result;

#ifdef WATCH_APP_CONFIG_ENABLED
    const rt_tick_t poll_ticks = rt_tick_from_millisecond(APP_CFG_POLL_MS);

    // 让首次循环立即检查启动交接。无符号 tick 减法支持回绕。
    rt_tick_t last_poll_tick = (rt_tick_t)(rt_tick_get() - poll_ticks);

    // 由 app 线程在首次策略计算前建立初始状态和单调时基。
    app_brightness_init();
#endif

#if APP_POWER_ENABLED
    rt_tick_t power_poll_ticks = rt_tick_from_millisecond(APP_POWER_POLL_MS);
    if (power_poll_ticks == 0U)
    {
        power_poll_ticks = 1U;
    }

    app_power_init();
    rt_tick_t last_power_poll_tick = (rt_tick_t)(rt_tick_get() - power_poll_ticks);
#endif

    (void)parameter;

    rt_kprintf("[APP][THREAD] started\n");

    while (1)
    {
        rt_int32_t wait_ticks = RT_WAITING_FOREVER;

#ifdef WATCH_APP_CONFIG_ENABLED
        rt_tick_t now = rt_tick_get();

        if ((rt_tick_t)(now - last_poll_tick) >= poll_ticks)
        {
            last_poll_tick = now;
            app_config_step(now);
            app_brightness_step();
        }

#if APP_POWER_ENABLED
        now = rt_tick_get();
        if ((rt_tick_t)(now - last_power_poll_tick) >= power_poll_ticks)
        {
            last_power_poll_tick = now;
            app_power_step(now, POWER_COMMAND_NONE);
        }
#endif

        /* 两项工作都推进后，再计算本次队列等待。 */
        now = rt_tick_get();
        const rt_tick_t cfg_elapsed = (rt_tick_t)(now - last_poll_tick);
        wait_ticks = cfg_elapsed < poll_ticks
                   ? (rt_int32_t)(poll_ticks - cfg_elapsed) : 0;

#if APP_POWER_ENABLED
        const rt_tick_t power_elapsed = (rt_tick_t)(now - last_power_poll_tick);
        const rt_int32_t power_wait = power_elapsed < power_poll_ticks
            ? (rt_int32_t)(power_poll_ticks - power_elapsed) : 0;
        if (power_wait < wait_ticks)
        {
            wait_ticks = power_wait;
        }
#endif

#endif
        /* code */
        result = rt_mq_recv(g_event_queue, &message, sizeof(message), wait_ticks);

        if(result==RT_EOK)
        {
#ifdef WATCH_EVENT_HEALTH_ENABLED
            const app_event_t *event = &message.event;
            health_event_claim(&g_app_event_health, &message.health);
#else
            const app_event_t *event = &message;
#endif
            app_record_consumed();
            rt_kprintf("[APP][EVENT] seq=%u type=%d source=%d "
           "tick=%u value=%u\n",
           (unsigned int)g_consume_count,
           (int)event->type,
           (int)event->source,
           (unsigned int)event->tick,
           (unsigned int)event->value);
#ifdef WATCH_EVENT_HEALTH_ENABLED
            /* 出队只代表消费开始，处理返回码才用于本地终态。 */
            const rt_err_t rc = app_handle_event(event);
            health_event_finish(&g_app_event_health, &message.health,
                                rc == RT_EOK ? HEALTH_TERMINAL_SUCCESS : HEALTH_TERMINAL_FAILED,
                                (uint32_t)rt_tick_get());
#else
            (void)app_handle_event(event);
#endif
        }
        else if (result != -RT_ETIMEOUT)
        {
            rt_kprintf("[APP][QUEUE][ERROR] receive failed: %d\n",
                       result);

        }

    }


}

/*
 * 简介：向 app 线程投递一条手动面板开关命令。
 * 输入：command 为 POWER_COMMAND_OFF 或 POWER_COMMAND_ON。
 * 返回值：RT_EOK 表示入队成功，参数非法返回 -RT_EINVAL，
 *         未启用电源协调返回 -RT_ENOSYS，队列错误原样返回。
 * 说明：调用方通过电源快照确认 UI 受理和执行结果。
 */
rt_err_t app_power_post_manual(power_command_t command)
{
#if APP_POWER_ENABLED
    if (command != POWER_COMMAND_OFF && command != POWER_COMMAND_ON)
    {
        return -RT_EINVAL;
    }

    const app_event_t event =
    {
        .type = APP_EVENT_POWER_MANUAL,
        .source = APP_EVENT_SOURCE_SYSTEM,
        .tick = rt_tick_get(),
        .value = (rt_uint32_t)command,
    };

    return app_event_post(&event);
#else
    (void)command;
    return -RT_ENOSYS;
#endif
}

/*
 * 简介：复制 app 最近发布的一份完整电源快照。
 * 输入：out 为调用者提供的非空输出缓冲。
 * 返回值：成功返回 RT_EOK，尚未发布返回 -RT_EBUSY，
 *         参数非法返回 -RT_EINVAL，未启用电源协调返回 -RT_ENOSYS。
 * 说明：失败时保留 out 原值。临界区内只复制快照。
 */
rt_err_t app_power_get_snapshot(app_power_snapshot_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

#if APP_POWER_ENABLED
    rt_err_t rc = -RT_EBUSY;
    const rt_base_t level = rt_hw_interrupt_disable();

    if (g_power_published_valid)
    {
        *out = g_power_published;
        rc = RT_EOK;
    }

    rt_hw_interrupt_enable(level);
    return rc;
#else
    return -RT_ENOSYS;
#endif
}

/*
 * 记录 UI 线程读取的原始触摸样本，返回该样本是否可交给产品界面。
 * pressed、more 取自 SDK 原回调，ui_blocked 为 UI 已应用的显示输入门，tick 为取样时刻。
 * 仅在新的按下边沿登记手势。隔离后的释放需等缓存批次读完，最后一帧也由本层消费。
 * 共享状态在短临界区内更新，调用方在返回后处理 LVGL 输入。
 */
rt_bool_t app_power_touch_sample(rt_bool_t pressed, rt_bool_t more,
                                rt_bool_t ui_blocked, rt_tick_t tick)
{
#if APP_POWER_ENABLED
    const rt_base_t level = rt_hw_interrupt_disable();
    app_power_gesture_t *touch = &g_power_inputs.touch;
    const rt_bool_t blocked = g_power_inputs.gate.blocked || ui_blocked;

    g_power_inputs.touch_seen = RT_TRUE;

    if (pressed && !touch->held)
    {
        const rt_bool_t draining = g_power_inputs.touch_drain_pending;

        /* 残留批次中的重新按下仍隔离，且不登记新的唤醒。 */
        app_power_begin_gesture_locked(touch, tick, blocked || draining,
                                      draining ? POWER_REASON_NONE
                                               : POWER_REASON_TOUCH);
    }

    const rt_bool_t swallow = blocked || touch->swallow ||
                             g_power_inputs.touch_drain_pending;

    if (pressed)
    {
        if (swallow)
        {
            touch->swallow = RT_TRUE;
            g_power_inputs.touch_drain_pending = RT_TRUE;
        }
    }
    else
    {
        touch->held = RT_FALSE;
        touch->swallow = swallow && more;
        g_power_inputs.touch_drain_pending = swallow && more;
    }

    rt_hw_interrupt_enable(level);
    return !swallow;   /* 清掉隔离状态的最后一帧 RELEASE 也被消费。 */
#else
    (void)pressed;
    (void)more;
    (void)ui_blocked;
    (void)tick;
    return RT_TRUE;
#endif
}

/*
 * 按值复制 App 的产品输入门和恢复时间戳，供输入消费者查询。
 * 启用电源协调时在同一临界区复制全部字段，其他板型返回开放门。
 */
app_power_input_gate_t app_power_input_gate_get(void)
{
    app_power_input_gate_t gate = {0};

#if APP_POWER_ENABLED
    const rt_base_t level = rt_hw_interrupt_disable();
    gate = g_power_inputs.gate;
    rt_hw_interrupt_enable(level);
#endif

    return gate;
}


/*
 * 简介：执行一条已从 App 队列取出的本地业务事件。
 * 输入：event 为消费者当前持有的事件，只在调用期间借用。
 * 返回值：本地执行或转交成功返回 RT_EOK，验证失败或下游拒绝时返回对应错误。
 * 说明：以本线程职责范围结案。转给 UI 或配置服务后，由对应模块确认后续结果。
 */
static rt_err_t app_handle_event(const app_event_t *event)
{

    indicator_state_t new_state;
    rt_err_t set_state_result;
    rt_err_t rc = RT_EOK;
    if(event==RT_NULL)
    {
        return -RT_EINVAL;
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
                rc=app_request_ui_action(UI_ACTION_OPEN_MENU,UI_EVENT_SOURCE_KEY,0U,event->tick);
                if(rc!=RT_EOK)
                {
                    rt_kprintf("[APP][KEY1][WARN] ui action failed:%d\n",(int)rc);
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
                        rc = set_state_result;
                        rt_kprintf("[APP][KEY2][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,new_state);
                    }
                }
                else
                {
                    rc = -RT_ENOSYS;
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
                rc = -RT_EINVAL;
            }

            break;
        case APP_EVENT_KEY_LONG:
            if(event->source==APP_EVENT_SOURCE_KEY1)
            {
                rt_kprintf("[APP][KEY1] long press -> UI BACK\n");
                rc=app_request_ui_action(UI_ACTION_BACK,UI_EVENT_SOURCE_KEY,0U,event->tick);
                if(rc!=RT_EOK)
                {
                    rt_kprintf("[APP][KEY1][WARN] ui action failed:%d\n",rc);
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
                        rc = set_state_result;
                        rt_kprintf("[APP][KEY2][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,INDICATOR_STATE_OFF);

                    }
                }
                else
                {
                    rc = -RT_ENOSYS;
                }
                break;
            }
            rc = -RT_EINVAL;
            break;
        case APP_EVENT_DIAG_REQUEST:
            rt_kprintf("[APP][DIAG] posted=%u dropped=%u\n",
                    g_event_post_count,
                    g_event_drop_count);
            break;
        case APP_EVENT_INDICATOR_SELF_TEST:
            rc = app_indicator_selftest();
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
                    rc = set_state_result;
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
                 rc = set_state_result;
                    rt_kprintf("[APP][UI][WARN] indicator_set_state failed:%d goal:%d\n",set_state_result,INDICATOR_STATE_DEGRADED);

            }
           }
            break;
#ifdef WATCH_APP_CONFIG_ENABLED
        case APP_EVENT_SETTINGS_EDIT:
            rc = app_handle_settings_edit(event);
            break;
#endif

#if APP_POWER_ENABLED
        case APP_EVENT_POWER_MANUAL:
            if (event->source == APP_EVENT_SOURCE_SYSTEM &&
                (event->value == POWER_COMMAND_OFF ||
                 event->value == POWER_COMMAND_ON))
            {
                app_power_step(rt_tick_get(), (power_command_t)event->value);
            }
            else
            {
                rc = -RT_EINVAL;
                rt_kprintf("[APP][POWER] invalid manual event\n");
            }
            break;
#endif

        default:
            /* DOWN和UP现阶段可以只记录，不产生业务动作 */
            break;
    }
    return rc;
}

#ifdef WATCH_EVENT_HEALTH_ENABLED
/*
 * 简介：为健康监测复制 App 请求进展。
 * 输入：tracked 为可空的待对账身份，out 和 stats 为非空输出。
 * 返回值：返回公共事件来源的读取结果。
 * 说明：App 尚未初始化时发布 STARTING；就绪后读取待办及原 ID 终态。
 */
rt_err_t app_event_health_read(const health_key_t *tracked, health_observation_t *out,
                               health_event_stats_t *stats)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool ready = g_app_initialized == RT_TRUE;
    rt_hw_interrupt_enable(level);
    return health_event_read(&g_app_event_health,
                             ready ? HEALTH_VIEW_READY : HEALTH_VIEW_STARTING,
                             tracked, out, stats);
}
#endif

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
 * 返回值：配置服务接纳返回 RT_EOK，事件非法或提交失败返回对应错误。
 * 说明：先检查原始动作编号，再转为枚举。由下一轮 app_config_step()
 *       更新配置目标和业务状态后统一发布快照。
 */
static rt_err_t app_handle_settings_edit(const app_event_t *event)
{
    app_config_snapshot_t *view = &g_app_cfg.view;
    rt_err_t rc = -RT_EINVAL;

    if (event == RT_NULL || event->type != APP_EVENT_SETTINGS_EDIT)
    {
        return -RT_EINVAL;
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
    return rc;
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

#if APP_POWER_ENABLED

/*
 * 简介：初始化 app 线程独占的电源策略。
 * 输入：无，使用本文件定义的提交和结果等待预算。
 * 返回值：无，初始化结果写入 g_power_ready。
 * 说明：由 app 线程在首次轮询前调用一次，预算从毫秒换成系统 tick。
 */
static void app_power_init(void)
{
    const power_policy_limits_t limits =
    {
        .submit_budget_ticks = (uint32_t)rt_tick_from_millisecond(APP_POWER_SUBMIT_MS),
        .result_budget_ticks = (uint32_t)rt_tick_from_millisecond(APP_POWER_RESULT_MS),
    };

    g_power_ready = power_policy_init(&g_power_policy, &limits);
    if (!g_power_ready)
    {
        rt_kprintf("[APP][POWER] invalid policy limits\n");
    }
}

/*
 * 简介：将 UI 面板请求结果转换为纯策略使用的终态。
 * 输入：outcome 为 UI 快照中的请求结果。
 * 返回值：返回对应策略终态，等待中或无结果返回 POWER_UI_NONE。
 * 说明：UI 终态和资源归还分别处理。
 */
static power_ui_terminal_t app_power_map_terminal(ui_display_outcome_t outcome)
{
    switch (outcome)
    {
    case UI_DISPLAY_RESULT_APPLIED:   return POWER_UI_APPLIED;
    case UI_DISPLAY_RESULT_NO_CHANGE: return POWER_UI_NO_CHANGE;
    case UI_DISPLAY_RESULT_FAILED:    return POWER_UI_FAILED;
    case UI_DISPLAY_RESULT_TIMED_OUT: return POWER_UI_TIMED_OUT;
    default:                          return POWER_UI_NONE;
    }
}

/*
 * 简介：读取 UI 电源快照并构造策略所需的显示观察。
 * 输入：input 为本轮已清零并填写时间、配置和手动命令的策略输入。
 * 返回值：成功返回 RT_EOK，读取失败返回 UI 快照接口的错误。
 * 说明：仅将匹配原 UI ID 的终态和归还凭据关联到活动代际。
 */
static rt_err_t app_power_read_ui(power_policy_input_t *input)
{
    ui_runtime_power_view_t view;
    const rt_err_t rc = ui_runtime_get_power_view(&view);

    if (rc != RT_EOK)
    {
        return rc;  // 本轮 display.valid 保持 false，策略仍可推进计时。
    }

    power_display_observation_t *display = &input->display;
    const power_policy_record_t *active = &g_power_policy.request.record;

    display->valid = true;
    display->backend_ready = (view.backend_rc == RT_EOK);
    display->can_recover_on = view.can_recover_on;
    display->input_ready = view.input_ready;
    input->wake_release_pending = view.touch_release_pending;

    // 成功读取快照时，面板实况仍可能未知。启动策略会据此决定是否发 ON。
    if (view.panel_valid)
    {
        if (view.confirmed_power == UI_DISPLAY_POWER_ON)
        {
            display->panel = POWER_PANEL_ON;
        }
        else if (view.confirmed_power == UI_DISPLAY_POWER_OFF)
        {
            display->panel = POWER_PANEL_OFF;
        }
    }

    // 先匹配 UI 分配的原 ID，再用 app 保存的代际给这份观察建立关联。
    if (active->ui_id != 0U && view.result.request_id == active->ui_id)
    {
        display->ui_id = active->ui_id;
        display->generation = active->generation;
        display->terminal = app_power_map_terminal(view.result.outcome);
        display->error = view.result.error;

        // 终态可能先到，只有 UI 确认归还的是同一个槽才置位。
        display->released = (view.released_power_id == active->ui_id);
    }

    return RT_EOK;
}

/*
 * 简介：向 UI 提交一条策略动作，并立即登记本次提交回执。
 * 输入：action 为本轮策略输出的有效 OFF 或 ON 动作。
 * 返回值：成功返回 RT_EOK，忙或拒绝返回相应错误，回执异常返回 -RT_EIO。
 * 说明：ACCEPTED 必须携带非零 UI ID，BUSY 由策略在原期限内处理。
 */
static rt_err_t app_power_submit(const power_policy_action_t *action)
{
    const ui_display_power_t target = action->command == POWER_COMMAND_OFF ? UI_DISPLAY_POWER_OFF : UI_DISPLAY_POWER_ON;
    rt_uint32_t ui_id = 0U;
    rt_err_t rc = ui_display_request_power(target, &ui_id);
    power_submit_status_t status = POWER_SUBMIT_REJECTED;

    if (rc == RT_EOK && ui_id != 0U)
    {
        status = POWER_SUBMIT_ACCEPTED;
    }
    else if (rc == -RT_EBUSY)
    {
        status = POWER_SUBMIT_BUSY;
    }
    else if (rc == RT_EOK)
    {
        rc = -RT_EIO;  // UI 成功回执缺少 ID，不能作为已受理登记。
    }

    const uint32_t accepted_id = status == POWER_SUBMIT_ACCEPTED ? ui_id : 0U;
    if (!power_policy_note_submit(&g_power_policy, action, (uint32_t)rt_tick_get(), status, accepted_id, rc))
    {
        // 正常调用顺序下不会发生。保留现场并阻止新提交，避免重复操作面板。
        g_power_submit_blocked = true;
        rt_kprintf("[APP][POWER] receipt mismatch gen=%u id=%u rc=%d\n",
                   (unsigned int)action->generation,
                   (unsigned int)ui_id, (int)rc);
        return -RT_EIO;
    }

    return rc;
}

/*
 * 简介：关闭 App 输入门，隔离关门前尚未结束的手势。
 * 输入：wake_allowed 为关门后新按下能否登记唤醒。
 * 返回值：无。按键和触摸的隔离状态保持到真实释放。
 * 说明：调用者已进入输入状态临界区。已有手势只隔离剩余部分。
 */
static void app_power_close_input_locked(rt_bool_t wake_allowed)
{
    g_power_inputs.gate.blocked = RT_TRUE;
    g_power_inputs.wake_allowed = wake_allowed;

    if (g_power_inputs.key1.held)
    {
        g_power_inputs.key1.swallow = RT_TRUE;
    }

    if (g_power_inputs.touch.held)
    {
        g_power_inputs.touch.swallow = RT_TRUE;
        g_power_inputs.touch_drain_pending = RT_TRUE;
    }
}

/*
 * 简介：在提交 OFF 前立门，并复查本轮取件之后到达的输入。
 * 输入：action 为当前未被 UI 受理的 OFF 意图。
 * 返回值：允许提交返回 RT_TRUE，遇到新输入需暂缓时返回 RT_FALSE。
 * 说明：关门和复查在同一短临界区完成。暂缓保留输入事实和原代际。
 */
static rt_bool_t app_power_prepare_off(const power_policy_action_t *action)
{
    const rt_base_t level = rt_hw_interrupt_disable();

    app_power_close_input_locked(RT_TRUE);

    const rt_bool_t new_press =
        g_power_sampled_key_seq != g_power_inputs.key1.press_seq ||
        g_power_sampled_touch_seq != g_power_inputs.touch.press_seq;
    const rt_bool_t defer =
        g_power_inputs.wake_pending != POWER_REASON_NONE ||
        (action->reason == POWER_REASON_IDLE &&
         (new_press || g_power_inputs.activity_pending ||
          g_power_inputs.key1.held || g_power_inputs.touch.held));

    rt_hw_interrupt_enable(level);
    return !defer;
}

/*
 * 简介：按当前策略状态同步 App 的关门和唤醒资格。
 * 输入：无。由 App 线程读取自己拥有的策略及提交状态。
 * 返回值：无。ACTIVE 开门由策略推进函数在复查释放后处理。
 * 说明：ON 受理前即隔离输入；WAKING 中的新操作并入当前恢复。
 *       初始 STARTING 等待基线时沿用初始门状态。
 */
static void app_power_sync_closed_gate(void)
{
    const power_state_t state = g_power_policy.state;

    if (!g_power_submit_blocked &&
        (state == POWER_STATE_STARTING || state == POWER_STATE_ACTIVE))
    {
        return;
    }

    const rt_bool_t wake_allowed = !g_power_submit_blocked &&
        (state == POWER_STATE_CLOSING || state == POWER_STATE_SCREEN_OFF ||
         (state == POWER_STATE_DEGRADED &&
          g_power_policy.request.action.command == POWER_COMMAND_OFF &&
          g_power_policy.request.record.ui_id != 0U));

    const rt_base_t level = rt_hw_interrupt_disable();
    app_power_close_input_locked(wake_allowed);
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：推进纯策略，并在恢复交互前复查最新的真实释放。
 * 输入：input 为本轮已取的显示和输入事实，output 接收动作及忙状态。
 * 返回值：本轮策略推进成功返回 true，策略拒绝输入时返回 false。
 * 说明：仅由 App 线程调用。开门与写入恢复 tick 同时发生；
 *       若取件后出现仍被隔离的新手势，以原策略重算一次，保留原事务。
 */
static bool app_power_advance_policy(power_policy_input_t *input,
                                     power_policy_output_t *output)
{
    power_policy_t candidate = g_power_policy;
    if (!power_policy_step(&candidate, input, output))
    {
        return false;
    }

    if (candidate.state == POWER_STATE_ACTIVE &&
        g_power_policy.state != POWER_STATE_ACTIVE)
    {
        const rt_base_t level = rt_hw_interrupt_disable();
        const rt_bool_t release_pending = app_power_release_pending_locked();

        if (!release_pending)
        {
            g_power_inputs.wake_allowed = RT_FALSE;
            if (g_power_inputs.gate.blocked)
            {
                g_power_inputs.gate.reopen_tick = rt_tick_get();
                g_power_inputs.gate.reopen_tick_valid = RT_TRUE;
                g_power_inputs.gate.blocked = RT_FALSE;
            }
        }
        rt_hw_interrupt_enable(level);

        if (release_pending)
        {
            /* 保留当前 UI 终态和归还凭据，仍需等待新手势收尾。 */
            input->wake_release_pending = true;
            candidate = g_power_policy;
            if (!power_policy_step(&candidate, input, output))
            {
                return false;
            }
        }
    }

    g_power_policy = candidate;
    return true;
}

/*
 * 简介：读取本轮配置和 UI 观察，推进电源策略并发布完整快照。
 * 输入：now 为本轮单调 tick，manual 为 ON、OFF 或 POWER_COMMAND_NONE。
 * 返回值：无。当前事务、最近终态及错误通过电源快照发布。
 * 说明：仅由 app 线程调用。每轮最多尝试一次 UI 提交，并立即登记回执。
 *       UI 快照暂不可读时仍推进策略计时，已受理的原 ID 由策略保留。
 */
static void app_power_step(rt_tick_t now, power_command_t manual)
{
    if (!g_power_ready)
    {
        return;
    }

    /* 直接读取 app 已采用的 RAM 目标，保存进度由配置 worker 独立推进。 */
    const app_config_snapshot_t *cfg = &g_app_cfg.view;
    power_policy_input_t input =
    {
        .now = (uint32_t)now,
        .config_ready = g_app_cfg.goal_valid,
        .manual = manual,
    };

    const uint32_t seconds = input.config_ready
                           ? cfg->target.screen_off_timeout_s : 0U;
    const uint64_t timeout_ticks = (uint64_t)seconds * RT_TICK_PER_SECOND;

    /* UI 先提供原 ID、归还及显示层输入门，随后并入物理手势事实。 */
    const rt_err_t ui_rc = app_power_read_ui(&input);
    const rt_bool_t wake_paths_ready = app_power_collect_input(&input);

    /* 两条唤醒链具备取样条件后才应用空闲配置。宽类型换算用于半周期检查。 */
    if (APP_POWER_PRODUCT_IDLE && input.config_ready && wake_paths_ready &&
        seconds >= CONFIG_SCREEN_OFF_MIN_S &&
        seconds <= CONFIG_SCREEN_OFF_MAX_S &&
        timeout_ticks < UINT64_C(0x80000000))
    {
        input.idle_timeout_ticks = (uint32_t)timeout_ticks;
    }

    power_policy_output_t output = {0};
    /* 回执身份异常后保留诊断现场，阻止再次提交同一动作。 */
    if (!g_power_submit_blocked && app_power_advance_policy(&input, &output))
    {
        if (manual != POWER_COMMAND_NONE)
        {
            /* 周期轮询保留最近一次手动命令的冲突结果。 */
            g_power_last_manual_busy = output.manual_busy;
        }

        if (output.action.command == POWER_COMMAND_OFF)
        {
            if (app_power_prepare_off(&output.action))
            {
                g_power_last_submit_rc = app_power_submit(&output.action);
            }
            /* 暂缓不产生提交回执。下一轮先由策略处理保留的活动或唤醒。 */
        }
        else if (output.action.command == POWER_COMMAND_ON)
        {
            app_power_sync_closed_gate();
            g_power_last_submit_rc = app_power_submit(&output.action);
        }
    }

    /* 提交拒绝可能当轮进入 DEGRADED。按最终策略状态发布唤醒资格。 */
    app_power_sync_closed_gate();
    const rt_tick_t publish_tick = rt_tick_get();
    const uint32_t keep_ticks =
        (uint32_t)rt_tick_from_millisecond(APP_POWER_PHASE_TERMINAL_KEEP_MS);

    /*
     * 本轮 UI 回执可能晚于 app_power_step() 的入参 now，
     * 因此用回执登记完成后取得的 tick 计算保留年龄。
     */
    app_power_expire_phase_terminal(&g_power_policy.submit_progress,
                                    (uint32_t)publish_tick, keep_ticks);
    app_power_expire_phase_terminal(&g_power_policy.result_progress,
                                    (uint32_t)publish_tick, keep_ticks);

    /* 提交回执登记后再复制策略状态，首份在途快照即可带上新 UI ID。 */
    const app_power_snapshot_t next = {
        .state = g_power_submit_blocked ? POWER_STATE_DEGRADED
                                       : g_power_policy.state,
        .active = g_power_policy.request.record,
        .last = g_power_policy.last,
        .configured_timeout_s = seconds,
        .effective_idle_ticks = input.idle_timeout_ticks,
        .idle_enabled = (input.idle_timeout_ticks != 0U),
        .input_ready = input.display.input_ready,
        .release_pending = input.wake_release_pending,
        .manual_busy = g_power_last_manual_busy,
        .ui_snapshot_rc = ui_rc,
        .last_submit_rc = g_power_last_submit_rc,
        .published_tick = rt_tick_get(),
        .submit_progress = g_power_policy.submit_progress,
        .result_progress = g_power_policy.result_progress,
    };

    /* 输入读取、策略计算和提交都在临界区外。这里仅发布完整副本。 */
    const rt_base_t level = rt_hw_interrupt_disable();
    g_power_published = next;
    g_power_published_valid = true;
    rt_hw_interrupt_enable(level);
}

static void app_power_expire_phase_terminal(power_phase_progress_t *phase,
                                            uint32_t now,
                                            uint32_t keep_ticks)
{
    if (phase->last_outcome == POWER_PHASE_NONE)
    {
        return;
    }

    /* 用原结案时点算保留年龄，支持 uint32_t tick 回绕。 */
    const uint32_t age = (uint32_t)(now - phase->last_happened_tick);
    if (age >= keep_ticks)
    {
        /* 只撤下已结案记录。同一阶段可能已经有另一笔 pending。 */
        phase->last_outcome = POWER_PHASE_NONE;
        phase->last_work = (power_phase_work_t){0};
        phase->last_happened_tick = 0U;
    }
}

/*
 * 检查当前是否仍有被隔离的 KEY1、触摸按压或待读完的触摸缓存。
 * 调用者须持有输入状态临界区。此检查仅描述 App 采集的物理输入。
 */
static rt_bool_t app_power_release_pending_locked(void)
{
    return (g_power_inputs.key1.held && g_power_inputs.key1.swallow) ||
           (g_power_inputs.touch.held && g_power_inputs.touch.swallow) ||
           g_power_inputs.touch_drain_pending;
}

/*
 * 在一个新的按下边沿登记手势，并锁存本段手势的交付决定。
 * 普通手势更新待消费的活动时间；隔离手势在允许唤醒时仅登记首个唤醒源。
 * 调用者须持有输入状态临界区，并保证本次为新按下边沿。
 */
static void app_power_begin_gesture_locked(app_power_gesture_t *gesture,rt_tick_t tick,
                                          rt_bool_t swallow, power_reason_t wake_reason)
{
    ++gesture->press_seq;
    gesture->down_tick = tick;
    gesture->held = RT_TRUE;
    gesture->swallow = swallow;

    if (!swallow)
    {
        /* 消抖事件可能晚于触摸回调送达。按原始 tick 保留最新普通活动。 */
        if (!g_power_inputs.activity_pending ||
            (uint32_t)(tick - g_power_inputs.activity_tick) < UINT32_C(0x80000000))
        {
            g_power_inputs.activity_tick = gesture->down_tick;
        }
        g_power_inputs.activity_pending = RT_TRUE;
    }
    else if (wake_reason != POWER_REASON_NONE &&
             g_power_inputs.wake_allowed &&
             g_power_inputs.wake_pending == POWER_REASON_NONE)
    {
        /* 两路近同时按下，只保留先登记的一路。各自仍需释放。 */
        g_power_inputs.wake_pending = wake_reason;
        g_power_inputs.wake_tick = gesture->down_tick;
    }
}

/*
 * 处理消抖后的 KEY1 事件，返回外层回调是否应继续投递产品按键事件。
 * DOWN 锁存手势归属，SHORT/LONG 沿用该归属，UP 先判定交付再结束手势。
 * 外层在返回后投递队列；吞掉的事件已消费，按键回调返回 RT_EOK。
 */
static rt_bool_t app_power_key1_sample(const button_event_t *event)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    app_power_gesture_t *key = &g_power_inputs.key1;
    const rt_bool_t blocked = g_power_inputs.gate.blocked;
    rt_bool_t deliver = RT_FALSE;

    switch (event->type)
    {
        case BUTTON_EVENT_DOWN:
            if (!key->held)
            {
                app_power_begin_gesture_locked(key, event->tick, blocked,
                                               POWER_REASON_KEY);
                deliver = !key->swallow;
            }
            break;

        case BUTTON_EVENT_SHORT:
        case BUTTON_EVENT_LONG:
            deliver = key->held && !key->swallow && !blocked;
            break;

        case BUTTON_EVENT_UP:
            /* 先按原手势判定本次 UP，再清除物理按住和隔离状态。 */
            deliver = key->held && !key->swallow && !blocked;
            key->held = RT_FALSE;
            key->swallow = RT_FALSE;
            break;

        default:
            break;
    }

    rt_hw_interrupt_enable(level);
    return deliver;
}

/*
 * 简介：在一个短临界区取出本轮策略所需的物理输入事实。
 * 输入：input 已由 UI 快照填入显示观察和 UI 侧待释放状态。
 * 返回值：KEY1 已初始化且触摸包装已收到原始样本时返回 RT_TRUE。
 * 说明：活动和唤醒只消费一次；按住及触摸读尾由生产者维护。
 */
static rt_bool_t app_power_collect_input(power_policy_input_t *input)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const rt_tick_t now = rt_tick_get();
    const rt_bool_t new_press =
        g_power_sampled_key_seq != g_power_inputs.key1.press_seq ||
        g_power_sampled_touch_seq != g_power_inputs.touch.press_seq;

    g_power_sampled_key_seq = g_power_inputs.key1.press_seq;
    g_power_sampled_touch_seq = g_power_inputs.touch.press_seq;

    /* 与输入事实同时取 now，兼容 tick 回绕及刚到达的活动。 */
    input->now = (uint32_t)now;
    input->activity_edge = new_press && g_power_inputs.activity_pending;
    input->activity_tick = (uint32_t)g_power_inputs.activity_tick;
    input->input_held = g_power_inputs.key1.held || g_power_inputs.touch.held;
    input->wake_edge = g_power_inputs.wake_pending;
    input->wake_release_pending = input->wake_release_pending ||
                                  app_power_release_pending_locked();

    if (input->wake_edge != POWER_REASON_NONE)
    {
        g_power_inputs.last_wake = input->wake_edge;
        g_power_inputs.last_wake_tick = g_power_inputs.wake_tick;
    }

    g_power_inputs.activity_pending = RT_FALSE;
    g_power_inputs.wake_pending = POWER_REASON_NONE;

    /* 旧动作过滤沿用 UI 侧的半周期比较窗口。 */
    if (g_power_inputs.gate.reopen_tick_valid &&
        (rt_tick_t)(now - g_power_inputs.gate.reopen_tick) >= RT_TICK_MAX / 2U)
    {
        g_power_inputs.gate.reopen_tick_valid = RT_FALSE;
    }

    const rt_bool_t wake_paths_ready =
        g_button_available && g_power_inputs.touch_seen;
    rt_hw_interrupt_enable(level);

    return wake_paths_ready;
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

#if APP_POWER_ENABLED
static void power_diag_print_record(const char *tag,
                                    const power_policy_record_t *record)
{
    /* 首次协调判定与 UI 实际终态分别保留。 */
    rt_kprintf("[POWER][%s] gen=%u id=%u verdict=%u term=%u released=%u err=%d\n",
               tag,
               (unsigned int)record->generation,
               (unsigned int)record->ui_id,
               (unsigned int)record->verdict,
               (unsigned int)record->ui_terminal,
               (unsigned int)record->resources_released,
               (int)record->error);
}

/*
 * 简介：输出 App 输入门、两路手势和最近一次已消费的物理唤醒。
 * 输入：无。直接复制输入回调维护的共享字段。
 * 返回值：无。
 * 说明：临界区只复制数据，串口输出在锁外；唤醒源为 NONE 时 tick 无效。
 */
static void power_diag_print_input(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const app_power_inputs_t inputs = g_power_inputs;
    const rt_bool_t key_ready = g_button_available;
    rt_hw_interrupt_enable(level);

    rt_kprintf("[POWER][INPUT] gate=%u kseq=%u kh=%u ks=%u tseq=%u th=%u ts=%u drain=%u\n",
               (unsigned int)inputs.gate.blocked,
               (unsigned int)inputs.key1.press_seq,
               (unsigned int)inputs.key1.held,
               (unsigned int)inputs.key1.swallow,
               (unsigned int)inputs.touch.press_seq,
               (unsigned int)inputs.touch.held,
               (unsigned int)inputs.touch.swallow,
               (unsigned int)inputs.touch_drain_pending);
    rt_kprintf("[POWER][WAKE] key=%u touch=%u allow=%u src=%u tick=%u reopen_valid=%u reopen=%u\n",
               (unsigned int)key_ready,
               (unsigned int)inputs.touch_seen,
               (unsigned int)inputs.wake_allowed,
               (unsigned int)inputs.last_wake,
               (unsigned int)inputs.last_wake_tick,
               (unsigned int)inputs.gate.reopen_tick_valid,
               (unsigned int)inputs.gate.reopen_tick);
}

static int power_diag(int argc, char **argv)
{
    app_power_snapshot_t snapshot;

    if (argc != 2 || argv == RT_NULL || argv[1] == RT_NULL ||
        strcmp(argv[1], "status") != 0)
    {
        rt_kprintf("usage: power_diag status\n");
        return -RT_EINVAL;
    }

    const rt_err_t rc = app_power_get_snapshot(&snapshot);
    if (rc != RT_EOK)
    {
        rt_kprintf("[POWER][SNAPSHOT] rc=%d\n", (int)rc);
        return (int)rc;
    }

    rt_kprintf("[POWER][STATE] state=%u tick=%u input_ready=%u release_pending=%u\n",
               (unsigned int)snapshot.state,
               (unsigned int)snapshot.published_tick,
               (unsigned int)snapshot.input_ready,
               (unsigned int)snapshot.release_pending);
    rt_kprintf("[POWER][IDLE] configured_s=%u effective_ticks=%u enabled=%u\n",
               (unsigned int)snapshot.configured_timeout_s,
               (unsigned int)snapshot.effective_idle_ticks,
               (unsigned int)snapshot.idle_enabled);
    rt_kprintf("[POWER][RC] ui=%d submit=%d manual_busy=%u\n",
               (int)snapshot.ui_snapshot_rc,
               (int)snapshot.last_submit_rc,
               (unsigned int)snapshot.manual_busy);

    power_diag_print_record("ACTIVE", &snapshot.active);
    power_diag_print_record("LAST", &snapshot.last);
    power_diag_print_input();
    return RT_EOK;
}

MSH_CMD_EXPORT(power_diag, show application power coordinator status);
#endif /* APP_POWER_ENABLED */


MSH_CMD_EXPORT(app_stats,
                show application event queue statistics);
MSH_CMD_EXPORT(task11_resources,
                show task11 heap queue latency and thread baseline);
MSH_CMD_EXPORT(app_event_flood,
                inject events to verify queue full handling);
MSH_CMD_EXPORT(indicator_selftest,
                Perform RGB short-term self-test);

#endif