#include "ui_display.h"
#include "app_main.h"

#if UI_DISPLAY_PANEL_TEST_ENABLED
#include "rthw.h"
#endif

#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
#include "drv_epic.h"
#include "drv_lcd_fb.h"
#include "lv_lcd_panel.h"
#include "ui_touch_diag.h"
#endif

#define UI_PANEL_DRAIN_MS  300U
#define UI_PANEL_CMD_MS    250U  /* SDK 排队上限 200 ms，另留寄存器事务和取件余量。 */
#define UI_PANEL_FRAME_MS  500U

/* SDK 故障门控和缓冲归还复核通过后，再开启实际提交。 */
#define UI_DISPLAY_BRIGHTNESS_SUBMIT_ENABLED 1

#define UI_DISPLAY_BRIGHTNESS_WAIT_MS 1500U
#define UI_DISPLAY_BRIGHTNESS_RETRY_MS 200U
#define UI_DISPLAY_POLICY_POLL_MS 100U

/* UI 线程内部的息屏与恢复阶段。 */
typedef enum
{
    UI_PANEL_PHASE_IDLE = 0,
    UI_PANEL_PHASE_DRAIN,       /* 接管 LCD 并等待旧亮度请求和刷帧收尾。 */
    UI_PANEL_PHASE_WAIT_CMD,    /* 等待本次 SDK 命令和面板状态读回。 */
    UI_PANEL_PHASE_WAIT_FRAME,  /* ON：等待本次恢复的全屏刷新完成。 */
    UI_PANEL_PHASE_ARM_FRAME,   /* ON：已确认面板开启，准备登记恢复首帧。 */
    UI_PANEL_PHASE_RECONCILE    /* UI 已超时，继续回收同一 SDK 事务。 */
} ui_panel_phase_t;

typedef struct
{
    ui_panel_phase_t phase;
    rt_uint32_t fence_id;
    rt_bool_t was_visible;             /* 请求前 UI 是否处在可见、可操作的状态。 */
    rt_bool_t frame_started;           /* SDK begin 已成功，必须收尾。 */
    rt_bool_t frame_cb_returned;       /* 一次 LVGL 刷新已跑完，允许封口。 */
    rt_bool_t frame_sealed;            /* 首帧 EPIC 标记已成功入队。 */
    ui_display_power_t target_power;   /* 本次请求的目标面板状态。 */
    rt_uint32_t request_id;            /* UI 请求 ID，0 表示无请求。 */
    rt_uint32_t driver_id;             /* SDK 受理后记录的事务 ID。 */
#if UI_DISPLAY_PANEL_TEST_ENABLED
    lcd_panel_test_mode_t test_mode;    /* 随本笔 UI 请求推进到 SDK。 */
#endif
    rt_uint32_t frame_ticket;          /* 本次恢复全屏刷新的完成凭据。 */
    rt_tick_t phase_since;             /* 进入当前阶段的单调 tick。 */
    rt_bool_t render_blocked;          /* 是否暂停提交新的渲染工作。 */
    rt_bool_t input_blocked;           /* 是否暂停向业务页面分发输入。 */

    rt_bool_t drain_armed;      /* 已取得 LCD 所有权，本轮已要求关闭两道门。 */
    rt_bool_t output_uncertain; /* 写入可能已发生，当前缺少可信读回。 */
    rt_bool_t needs_frame;      /* 已受理 ON，恢复交互前必须验证本次首帧。 */
} ui_panel_transition_t;

typedef struct
{
    // UI 线程独占的工作区与轮询时基
    ui_display_snapshot_t work; // 正在更新的显示状态
    ui_panel_transition_t panel;// 正在进行的面板开关过渡阶段
    rt_tick_t last_poll_tick;   // 上次读取 app 策略快照的 tick
    rt_tick_t poll_ticks;        // 策略快照的轮询间隔，单位为 tick

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS
    rt_device_t lcd;                     /* LVGL 已打开的 LCD 设备引用。 */
    rt_uint32_t inflight_id;              /* SDK 请求身份，0 表示无在途请求。 */
    rt_uint32_t inflight_target_seq;      /* 提交这一笔时的策略序号。 */
    rt_tick_t submitted_tick;             /* SDK 受理时的 tick。 */

    rt_uint32_t last_attempt_seq;         /* 当前尝试记录所属的策略序号。 */
    rt_bool_t last_attempt_valid;        /* 策略序号 0 也可以有效。 */
    rt_bool_t retry_pending;             /* 暂时忙，等待一次退避重试。 */
    rt_bool_t retry_used;                /* 当前目标已用掉一次重试。 */
    rt_tick_t retry_tick;                 /* 开始退避的 tick。 */
#endif

#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
    struct
    {
        rt_uint32_t next_id;
        rt_uint32_t id;          /* 非零贯穿登记、执行与超时回收。 */
        ui_display_power_t power;

#if UI_DISPLAY_PANEL_TEST_ENABLED
        lcd_panel_test_mode_t test_mode; /* 与本槽的非零 ID 一起发布。 */
#endif
    } panel_request;

#if UI_DISPLAY_PANEL_TEST_ENABLED
    ui_panel_test_arm_t test_arm;
#endif

#endif

    // 跨线程发布区，快照和有效标记由同一临界区保护
    ui_display_snapshot_t published; // 最近一次完整发布的快照
    rt_bool_t published_valid;       // 是否已发布首份快照
} ui_display_context_t;

static ui_display_context_t g_ui_display;

//公开函数声明
void ui_display_init(rt_tick_t now);        //初始化显示诊断状态和亮度策略轮询时基

void ui_display_step(rt_tick_t now);        //每隔约 100 ms 读取 app 的亮度策略目标并更新显示快照

rt_bool_t ui_display_render_blocked(void);

void ui_display_panel_after_refresh(void);

rt_err_t ui_display_get_snapshot(ui_display_snapshot_t *out);   //复制最近一次完整发布的显示快照

rt_err_t ui_display_request_power(ui_display_power_t power,
                                rt_uint32_t *out_request_id);   //提交一个面板显示状态请求

void ui_display_set_gate_results(rt_err_t refresh_gate_rc,
                                 rt_err_t touch_gate_rc);   //发布同一份安装结果
//私有函数声明
static void ui_display_publish(void);       //将 UI 工作区复制到供其他线程读取的发布区
static rt_bool_t ui_display_step_power(rt_tick_t now);

#if UI_DISPLAY_PANEL_TEST_ENABLED
static void ui_panel_test_expire_locked(ui_display_context_t *ctx, rt_tick_t now);
#endif

#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
static rt_bool_t ui_panel_elapsed(rt_tick_t now, rt_tick_t since,
                                  rt_uint32_t budget_ms);   //判断当前阶段的等待预算是否已经用完
static rt_bool_t ui_panel_has_resources(const ui_panel_transition_t *panel);    //检查当前面板事务有无待归还的资源
static rt_bool_t ui_panel_bus_fault(const ui_display_snapshot_t *work);         //读取亮度事务与开关屏事务共用的总线故障依据
static void ui_panel_set_result(ui_display_context_t *ctx,
                                ui_display_outcome_t outcome, rt_err_t rc);     //写入当前 UI 请求的处理结果
static rt_bool_t ui_panel_finish(ui_display_context_t *ctx,
                                ui_display_state_t state);                      //结束已收尾的事务，并应用最终状态对应的门控
static ui_display_state_t ui_panel_fallback(const ui_display_context_t *ctx);   //按可信读回和首帧归属选择失败后的状态
static rt_bool_t ui_panel_stop(ui_display_context_t *ctx,
                              ui_display_outcome_t outcome, rt_err_t rc);       //记录本次失败或超时，并决定是否还需要回收资源
static rt_bool_t ui_panel_cleanup_error(ui_display_context_t *ctx, rt_err_t rc);//记录无法确认资源归还的接口错误
static void ui_panel_record_cmd(ui_display_context_t *ctx,const lcd_panel_result_t *done);//将已领取的 SDK 面板结果转换为 UI 诊断和确认状态
static rt_bool_t ui_panel_step_idle(ui_display_context_t *ctx, rt_tick_t now);      //从请求槽取得目标，并初始化 UI 线程本地事务
static rt_bool_t ui_panel_step_drain(ui_display_context_t *ctx, rt_tick_t now);     //接管 LCD、关门并排空在途渲染和亮度事务
static rt_bool_t ui_panel_step_wait_cmd(ui_display_context_t *ctx, rt_tick_t now);  //按原 ID 领取面板命令终态，并处理纯读、OFF 或 ON
static rt_bool_t ui_panel_step_arm_frame(ui_display_context_t *ctx, rt_tick_t now); //登记本次 ON 的恢复首帧，并放行一次全屏刷新
static rt_bool_t ui_panel_step_frame(ui_display_context_t *ctx, rt_bool_t recovering);  //封口或领取本次恢复首帧
static rt_bool_t ui_panel_step_reconcile(ui_display_context_t *ctx);                //回收失败或超时请求仍持有的 SDK 命令、首帧或排空标记
#endif

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS
static void ui_display_note_brightness_failure(rt_tick_t now, rt_bool_t retryable); //处理一次亮度失败，安排有限重试或记录首错
static rt_bool_t ui_display_collect_brightness(rt_tick_t now);      //按在途请求 ID 回收 SDK 亮度结果，更新已应用亮度和诊断状态
static rt_bool_t ui_display_submit_latest_brightness(rt_tick_t now);//合并亮度目标，并在条件允许时向 SDK 提交最新目标
#endif

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：初始化显示诊断状态和亮度策略轮询时基。
 * 输入：now 为当前系统 tick。
 * 返回值：无。
 * 说明：由 UI 线程在显示和页面初始化成功后调用一次。
 */
void ui_display_init(rt_tick_t now)
{
    g_ui_display.work = (ui_display_snapshot_t)
    {
        .state = UI_DISPLAY_STATE_UNKNOWN,
        .requested_power = UI_DISPLAY_POWER_UNKNOWN,
        .confirmed_power = UI_DISPLAY_POWER_UNKNOWN,
        .backend_rc = -RT_ENOSYS,
        .policy_rc = -RT_EBUSY,
        .refresh_gate_rc = -RT_EBUSY,
        .touch_gate_rc = -RT_EBUSY,
        .power_backend_rc = -RT_ENOSYS,
    };

    g_ui_display.panel = (ui_panel_transition_t)
    {
        .phase = UI_PANEL_PHASE_IDLE,
        .target_power = UI_DISPLAY_POWER_UNKNOWN,
        .phase_since = now
    };

    g_ui_display.poll_ticks = rt_tick_from_millisecond(UI_DISPLAY_POLICY_POLL_MS);
    if (g_ui_display.poll_ticks == 0)
    {
        g_ui_display.poll_ticks = 1;
    }

    /* 把起点回拨一个轮询周期，使第一次 step() 立即读取策略。 */
    g_ui_display.last_poll_tick = (rt_tick_t)(now - g_ui_display.poll_ticks);

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS
    g_ui_display.lcd = rt_device_find("lcd");
    g_ui_display.work.backend_rc =
        (g_ui_display.lcd != RT_NULL) ? RT_EOK : -RT_EIO;
#endif

    ui_display_publish();
}

void ui_display_set_gate_results(rt_err_t refresh_gate_rc,
                                 rt_err_t touch_gate_rc)
{
    /* UI 线程独占 work。两项安装结果随同一份快照对外发布。 */
    g_ui_display.work.refresh_gate_rc = refresh_gate_rc;
    g_ui_display.work.touch_gate_rc = touch_gate_rc;
#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
    if (refresh_gate_rc != RT_EOK)
        g_ui_display.work.power_backend_rc = refresh_gate_rc;
    else if (touch_gate_rc != RT_EOK)
        g_ui_display.work.power_backend_rc = touch_gate_rc;
    else
        g_ui_display.work.power_backend_rc = g_ui_display.lcd != RT_NULL ? RT_EOK : -RT_ENOSYS;
#endif
    ui_display_publish();
}
/*
 * 简介：每隔约 100 ms 读取 app 的亮度策略目标并更新显示快照。
 * 输入：now 为当前系统 tick。
 * 返回值：无。
 * 说明：仅由 UI 线程在初始化后调用。读取失败时保留上一次
 *       有效目标，并更新 policy_rc。
 */
void ui_display_step(rt_tick_t now)
{
    app_brightness_snapshot_t policy;
    rt_bool_t changed = RT_FALSE;
    rt_err_t rc;

#if UI_DISPLAY_PANEL_TEST_ENABLED
    /* 在锁内取当前 tick，避免本轮早取的 now 落在预置之前。 */
    rt_base_t level = rt_hw_interrupt_disable();
    ui_panel_test_expire_locked(&g_ui_display, rt_tick_get());
    rt_hw_interrupt_enable(level);
#endif

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS
    changed = ui_display_collect_brightness(now);
#endif

    /* 策略采样独立限频，读取失败时保留最后一份有效目标。 */
    if ((rt_tick_t)(now - g_ui_display.last_poll_tick) >= g_ui_display.poll_ticks)
    {
        g_ui_display.last_poll_tick = now;
        rc = app_brightness_get_snapshot(&policy);
        g_ui_display.work.policy_rc = rc;

        if (rc == RT_EOK)
        {
            g_ui_display.work.target_pct = policy.output.target_pct;
            g_ui_display.work.target_seq = policy.output.target_seq;
            g_ui_display.work.target_valid = RT_TRUE;
        }

        changed = RT_TRUE;
    }

    /* 面板事务独立于策略采样周期。状态变化在本轮统一发布。 */
    if (ui_display_step_power(now))
    {
        changed = RT_TRUE;
    }

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS
    /* 先读取本轮最新目标，再决定有没有下一笔需要提交。 */
    if (ui_display_submit_latest_brightness(now))
    {
        changed = RT_TRUE;
    }
#endif

    if (changed)
    {
        ui_display_publish();
    }
}

/*
 * 简介：读取当前面板事务的渲染门控标记
 * 输入：无
 * 返回值：当前面板事务是否暂停提交新的渲染工作
 * 说明：仅由 UI 线程调用，读取当前面板事务的渲染门控标记
 */
rt_bool_t ui_display_render_blocked(void)
{
    return g_ui_display.panel.render_blocked;
}

/*
 * 简介：在恢复用的 LVGL 刷新回调返回后停止放行后续渲染。
 * 输入：无。
 * 返回值：无。
 * 说明：仅由 UI 线程在原刷新回调返回后调用，后续由 SDK 凭据确认实际传输。
 */
void ui_display_panel_after_refresh(void)
{
#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
    ui_panel_transition_t *panel = &g_ui_display.panel;

    if (panel->phase == UI_PANEL_PHASE_WAIT_FRAME &&
        panel->frame_started && !panel->frame_cb_returned)
    {
        /* 当场挡住下一次回调，下一轮 UI 再同步无效区和 timer 门控。 */
        panel->frame_cb_returned = RT_TRUE;
        panel->render_blocked = RT_TRUE;
        ui_display_publish();
    }
#endif
}

rt_bool_t ui_display_input_blocked(void)
{
    return g_ui_display.panel.input_blocked;
}
/*
 * 简介：复制最近一次完整发布的显示快照。
 * 输入：out 为调用者提供的可写缓冲，必须非空。
 * 返回值：成功 RT_EOK，参数错误 -RT_EINVAL，尚未发布 -RT_EBUSY。
 * 说明：供线程上下文调用。失败时保留 out 原有内容。
 */
rt_err_t ui_display_get_snapshot(ui_display_snapshot_t *out)
{
    rt_err_t rc = -RT_EBUSY;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_enter_critical();
    if (g_ui_display.published_valid)
    {
        *out = g_ui_display.published;
        rc = RT_EOK;
    }
    rt_exit_critical();

    return rc;
}

/* 息屏验收诊断。预置和请求槽的变更均在关中断临界区内。 */
#if UI_DISPLAY_PANEL_TEST_ENABLED
#define UI_PANEL_TEST_LIVE_MS 2000U

static void ui_panel_test_expire_locked(ui_display_context_t *ctx, rt_tick_t now)
{
    ui_panel_test_arm_t *arm = &ctx->test_arm;

    if (arm->state == UI_PANEL_TEST_LIVE_ARMED &&
        (rt_tick_t)(now - arm->armed_tick) >= arm->window_ticks)
    {
        arm->state = UI_PANEL_TEST_LIVE_EXPIRED;
    }
}

static rt_err_t ui_panel_test_ready_locked(const ui_display_context_t *ctx)
{
    const ui_display_snapshot_t *pub = &ctx->published;

    if (!ctx->published_valid)
        return -RT_EBUSY;
    if (pub->power_backend_rc != RT_EOK)
        return pub->power_backend_rc;
    if (pub->brightness_bus_fault || pub->panel_bus_fault)
        return -RT_EIO;

    if (ctx->panel_request.id != 0U || pub->panel_phase != UI_PANEL_PHASE_IDLE ||
        pub->state != UI_DISPLAY_STATE_ON || pub->confirmed_power != UI_DISPLAY_POWER_ON ||
        !pub->panel_readback_valid || pub->render_blocked || pub->input_blocked)
        return -RT_EBUSY;

    return RT_EOK;
}

static rt_uint32_t ui_panel_queue_locked(ui_display_context_t *ctx,
                                        ui_display_power_t power,
                                        lcd_panel_test_mode_t mode)
{
    rt_uint32_t id = ++ctx->panel_request.next_id;
    if (id == 0U)
        id = ++ctx->panel_request.next_id;

    ctx->panel_request.power = power;
    ctx->panel_request.test_mode = mode;
    ctx->panel_request.id = id;  /* 目标和标记齐备后发布非零 ID。 */
    return id;
}

rt_err_t ui_display_test_arm_live(void)
{
    ui_display_context_t *ctx = &g_ui_display;
    rt_tick_t window = rt_tick_from_millisecond(UI_PANEL_TEST_LIVE_MS);
    if (window == 0U)
        window = 1U;

    rt_base_t level = rt_hw_interrupt_disable();
    const rt_tick_t now = rt_tick_get();
    ui_panel_test_expire_locked(ctx, now);
    rt_err_t rc = ui_panel_test_ready_locked(ctx);

    if (rc == RT_EOK && ctx->test_arm.state == UI_PANEL_TEST_LIVE_ARMED)
        rc = -RT_EBUSY;  /* 重复预置保持原到期时间。 */

    if (rc == RT_EOK)
    {
        ctx->test_arm = (ui_panel_test_arm_t) {
            .state = UI_PANEL_TEST_LIVE_ARMED,
            .armed_tick = now,
            .window_ticks = window,
        };
    }

    rt_hw_interrupt_enable(level);
    return rc;
}

/* 由 LCD worker 回调。只登记值请求，UI 线程负责关门和排空。 */
rt_uint32_t lcd_panel_test_offer_off_locked(void)
{
    ui_display_context_t *ctx = &g_ui_display;

    if (ctx->test_arm.state != UI_PANEL_TEST_LIVE_ARMED)
        return 0U;

    ui_panel_test_expire_locked(ctx, rt_tick_get());
    if (ctx->test_arm.state != UI_PANEL_TEST_LIVE_ARMED ||
        ui_panel_test_ready_locked(ctx) != RT_EOK)
        return 0U;

    rt_uint32_t id = ui_panel_queue_locked(ctx, UI_DISPLAY_POWER_OFF,
                                         LCD_PANEL_TEST_LIVE_OFF);
    ctx->test_arm.ui_id = id;
    ctx->test_arm.state = UI_PANEL_TEST_LIVE_CONSUMED;
    return id;
}

rt_err_t ui_display_test_request_fault_off(rt_uint32_t *out_request_id)
{
    ui_display_context_t *ctx = &g_ui_display;
    rt_uint32_t id = 0U;

    if (out_request_id == RT_NULL)
        return -RT_EINVAL;

    rt_base_t level = rt_hw_interrupt_disable();

    /* 在临界区内取当前 tick，先清理已到期的在途 OFF 预置。 */
    ui_panel_test_expire_locked(ctx, rt_tick_get());
    rt_err_t rc = ui_panel_test_ready_locked(ctx);

    /* 等待旧帧命中的预置和故障 OFF 互斥。 */
    if (rc == RT_EOK && ctx->test_arm.state == UI_PANEL_TEST_LIVE_ARMED)
        rc = -RT_EBUSY;

    if (rc == RT_EOK)
    {
        /* 在同一临界区登记 OFF 目标、故障标记和请求 ID。 */
        id = ui_panel_queue_locked(ctx, UI_DISPLAY_POWER_OFF,
                                   LCD_PANEL_TEST_FAIL_OFF);
    }

    rt_hw_interrupt_enable(level);

    /* 仅在受理成功时回填 ID，执行结果由 UI 线程异步发布。 */
    if (rc == RT_EOK)
        *out_request_id = id;

    return rc;
}

rt_err_t ui_display_test_get_arm(ui_panel_test_arm_t *out)
{
    if (out == RT_NULL)
        return -RT_EINVAL;

    /* 一次复制完整状态，保证 state、ui_id 和时间字段来自同一份记录。 */
    rt_base_t level = rt_hw_interrupt_disable();
    *out = g_ui_display.test_arm;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

#endif

/*
 * 简介：提交一个面板显示状态请求。
 * 输入：power 为 ON/OFF，out_request_id 为非空可写缓冲。
 * 返回值：RT_EOK 表示受理并回填 ID，失败返回具体错误码。
 * 说明：同目标在途请求复用原 ID。完成结果由 UI 线程异步发布到快照。
 */
rt_err_t ui_display_request_power(ui_display_power_t power, rt_uint32_t *out_request_id)
{
    if (out_request_id == RT_NULL ||
        (power != UI_DISPLAY_POWER_ON && power != UI_DISPLAY_POWER_OFF))
    {
        return -RT_EINVAL;
    }

#ifndef BSP_LCD_HAS_CHECKED_PANEL_POWER
    return -RT_ENOSYS;
#else
    ui_display_context_t *ctx = &g_ui_display;
    rt_uint32_t id = 0U;
    rt_err_t rc = -RT_EBUSY;

#if UI_DISPLAY_PANEL_TEST_ENABLED
    rt_base_t level = rt_hw_interrupt_disable();
    ui_panel_test_expire_locked(ctx, rt_tick_get());
    if (ctx->test_arm.state == UI_PANEL_TEST_LIVE_ARMED ||
        (ctx->panel_request.id != 0U &&
         ctx->panel_request.test_mode != LCD_PANEL_TEST_NONE))
    {
        /* 普通命令与两类诊断互斥，避免误复用诊断事务的 ID。 */
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }
#else
    rt_enter_critical();
#endif
    if (ctx->published_valid)
    {
        rc = ctx->published.power_backend_rc;
        if (rc == RT_EOK && ctx->panel_request.id != 0U)
        {
            if (ctx->panel_request.power == power)
                id = ctx->panel_request.id;
            else
                rc = -RT_EBUSY;
        }
        else if (rc == RT_EOK)
        {
#if UI_DISPLAY_PANEL_TEST_ENABLED
            id = ui_panel_queue_locked(ctx, power, LCD_PANEL_TEST_NONE);
#else
            id = ++ctx->panel_request.next_id;
            if (id == 0U)
                id = ++ctx->panel_request.next_id;

            ctx->panel_request.power = power;
            ctx->panel_request.id = id;
#endif
        }
    }
#if UI_DISPLAY_PANEL_TEST_ENABLED
    rt_hw_interrupt_enable(level);
#else
    rt_exit_critical();
#endif

    if (rc == RT_EOK)
        *out_request_id = id;
    return rc;

#endif
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：将 UI 工作区复制到供其他线程读取的发布区。
 * 输入：无。
 * 返回值：无。
 * 说明：仅由 UI 线程调用。快照和有效标记在同一临界区内更新。
 */
static void ui_display_publish(void)
{
    g_ui_display.work.panel_phase = (rt_uint8_t)g_ui_display.panel.phase;
    g_ui_display.work.panel_driver_id = g_ui_display.panel.driver_id;
    g_ui_display.work.panel_fence_id = g_ui_display.panel.fence_id;
    g_ui_display.work.render_blocked = g_ui_display.panel.render_blocked;
    g_ui_display.work.input_blocked = g_ui_display.panel.input_blocked;
#if UI_DISPLAY_PANEL_TEST_ENABLED
    rt_base_t level = rt_hw_interrupt_disable();
#else
    rt_enter_critical();
#endif

#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
    /* 资源清理完成，且终态确实属于正在归还的请求槽。 */
    if (g_ui_display.panel.phase == UI_PANEL_PHASE_IDLE &&
        g_ui_display.panel.request_id == 0U &&
        g_ui_display.panel_request.id != 0U &&
        g_ui_display.work.last_result.outcome != UI_DISPLAY_RESULT_PENDING &&
        g_ui_display.panel_request.id ==
            g_ui_display.work.last_result.request_id)
    {
        g_ui_display.work.released_power_id = g_ui_display.panel_request.id;
        g_ui_display.panel_request.id = 0U;
#if UI_DISPLAY_PANEL_TEST_ENABLED
        g_ui_display.panel_request.test_mode = LCD_PANEL_TEST_NONE;
#endif
    }
#endif

    /* 与上面的槽归还处于同一临界区，读者一次取得两项事实。 */
    g_ui_display.published = g_ui_display.work;
    g_ui_display.published_valid = RT_TRUE;

#if UI_DISPLAY_PANEL_TEST_ENABLED
    rt_hw_interrupt_enable(level);
#else
    rt_exit_critical();
#endif
}

#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER

/*
 * 简介：判断当前阶段的等待预算是否已经用完。
 * 输入：now 和 since 为单调 tick，budget_ms 为该阶段的毫秒预算。
 * 返回值：已到期限返回 RT_TRUE，否则返回 RT_FALSE。
 * 说明：使用无符号 tick 差值处理回绕，毫秒预算至少取一个 tick。
 */
static rt_bool_t ui_panel_elapsed(rt_tick_t now, rt_tick_t since,
                                  rt_uint32_t budget_ms)
{
    rt_tick_t budget = rt_tick_from_millisecond(budget_ms);

    if (budget == 0U)
    {
        budget = 1U;
    }
    return (rt_tick_t)(now - since) >= budget;
}

/*
 * 简介：检查当前面板事务有无待归还的资源。
 * 输入：panel 为 UI 当前持有的事务。
 * 返回值：仍持有 EPIC 标记、SDK 命令或首帧资源时返回 RT_TRUE。
 * 说明：首帧票据只有在 begin 成功后才形成待归还资源。
 */
static rt_bool_t ui_panel_has_resources(const ui_panel_transition_t *panel)
{
    return panel->fence_id != 0U || panel->driver_id != 0U || panel->frame_started;
}

/*
 * 简介：读取亮度事务与开关屏事务共用的总线故障依据。
 * 输入：work 为 UI 当前工作快照。
 * 返回值：任一路径报告总线故障时返回 RT_TRUE。
 * 说明：锁存故障时停止继续发送面板命令。
 */
static rt_bool_t ui_panel_bus_fault(const ui_display_snapshot_t *work)
{
    return work->brightness_bus_fault || work->panel_bus_fault;
}

/*
 * 简介：写入当前 UI 请求的处理结果。
 * 输入：ctx 为显示上下文，outcome 和 rc 为本次结果。
 * 返回值：无。
 * 说明：保留首个错误。超时回收路径只补诊断，保留已写入的原终态。
 */
static void ui_panel_set_result(ui_display_context_t *ctx, ui_display_outcome_t outcome, rt_err_t rc)
{
    ctx->work.last_result = (ui_display_result_t)
    {
        .request_id = ctx->panel.request_id,
        .outcome = outcome,
        .error = rc,
    };

    if (rc != RT_EOK && ctx->work.first_error == RT_EOK)
    {
        ctx->work.first_error = rc;
    }
}

/*
 * 简介：结束已收尾的事务，并应用最终状态对应的门控。
 * 输入：ctx 为显示上下文，state 为本次结束后的 UI 显示状态。
 * 返回值：RT_TRUE，通知调用方发布快照。
 * 说明：仅在活动资源已全部归还后调用。请求槽在终态发布时归还。
 */
static rt_bool_t ui_panel_finish(ui_display_context_t *ctx,
                                ui_display_state_t state)
{
    const rt_bool_t blocked = state != UI_DISPLAY_STATE_ON &&
                             state != UI_DISPLAY_STATE_UNKNOWN;

    ctx->work.state = state;
    ctx->panel.render_blocked = blocked;
    ctx->panel.input_blocked = blocked;
    ctx->panel.frame_ticket = 0U;
    ctx->panel.request_id = 0U;
#if UI_DISPLAY_PANEL_TEST_ENABLED
    ctx->panel.test_mode = LCD_PANEL_TEST_NONE;
#endif
    ctx->panel.phase = UI_PANEL_PHASE_IDLE;
    return RT_TRUE;
}

/*
 * 简介：按可信读回和首帧归属选择失败后的状态。
 * 输入：ctx 为显示上下文。
 * 返回值：可安全采用的 UI 显示状态。
 * 说明：证据不足时保持 FAULT，迟到的 ON 确认不能解锁输入。
 */
static ui_display_state_t ui_panel_fallback(const ui_display_context_t *ctx)
{
    const ui_panel_transition_t *panel = &ctx->panel;
    const ui_display_snapshot_t *work = &ctx->work;

    if (ui_panel_bus_fault(work) || panel->output_uncertain)
    {
        return UI_DISPLAY_STATE_FAULT;
    }

    /* 关门前被拒绝时，沿用请求前的显示状态。 */
    if (!panel->drain_armed)
    {
        return work->state;
    }

    if (work->confirmed_power == UI_DISPLAY_POWER_OFF)
    {
        return UI_DISPLAY_STATE_OFF;
    }

    /* 仅原来可交互且本次没有欠下首帧时，恢复原显示路径。 */
    if (panel->was_visible && !panel->needs_frame)
    {
        return work->confirmed_power == UI_DISPLAY_POWER_ON
               ? UI_DISPLAY_STATE_ON : UI_DISPLAY_STATE_UNKNOWN;
    }

    return UI_DISPLAY_STATE_FAULT;
}

/*
 * 简介：记录本次失败或超时，并决定是否还需要回收资源。
 * 输入：ctx 为显示上下文，outcome 和 rc 为失败结果。
 * 返回值：RT_TRUE，通知调用方发布快照。
 * 说明：有资源时保持两道门关闭，交给后续 UI 轮次按原 ID 回收。
 */
static rt_bool_t ui_panel_stop(ui_display_context_t *ctx, ui_display_outcome_t outcome, rt_err_t rc)
{
    if (ctx->work.last_result.outcome == UI_DISPLAY_RESULT_PENDING)
    {
        ui_panel_set_result(ctx, outcome, rc);
    }

    if (!ui_panel_has_resources(&ctx->panel))
    {
        return ui_panel_finish(ctx, ui_panel_fallback(ctx));
    }

    /* 对仍由本请求持有的资源，保留原 ID 和请求槽。 */
    ctx->panel.render_blocked = RT_TRUE;
    ctx->panel.input_blocked = RT_TRUE;
    ctx->panel.phase = UI_PANEL_PHASE_RECONCILE;
    ctx->work.state = UI_DISPLAY_STATE_FAULT;
    return RT_TRUE;
}

/*
 * 简介：记录无法确认资源归还的接口错误。
 * 输入：ctx 为显示上下文，rc 为取件或封口接口的实际错误。
 * 返回值：RT_TRUE，通知调用方发布故障快照。
 * 说明：保留事务身份与门控，停止对身份异常的资源重复取件。
 */
static rt_bool_t ui_panel_cleanup_error(ui_display_context_t *ctx, rt_err_t rc)
{
    ctx->work.panel_cleanup_rc = rc;
    return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
}

/*
 * 简介：将已领取的 SDK 面板结果转换为 UI 诊断和确认状态
 * 输入：ctx 为显示上下文，done 为同一 SDK 请求的终态
 * 返回值：无。
 * 说明：正常取件和超时后取件共用此逻辑，只有可信回读才确认 ON/OFF。
 */
static void ui_panel_record_cmd(ui_display_context_t *ctx, const lcd_panel_result_t *done)
{
    ui_display_snapshot_t *work = &ctx->work;
    ui_panel_transition_t *panel = &ctx->panel;
    const rt_bool_t valid = done->readback_valid && !done->bus_fault &&
                            (done->output == LCD_PANEL_OUTPUT_ON ||
                             done->output == LCD_PANEL_OUTPUT_OFF);

    work->panel_sdk_rc = done->rc;
    work->panel_raw_0a = done->raw_0a;
    work->panel_readback_valid = valid;
    work->panel_bus_fault = work->panel_bus_fault || done->bus_fault;

    /* 可能已写入但读回无法确认时，禁止沿用旧的面板状态。 */
    if (done->bus_fault || (done->write_may_have_run && !valid))
    {
        work->confirmed_power = UI_DISPLAY_POWER_UNKNOWN;
        panel->output_uncertain = RT_TRUE;
    }
    else if (valid)
    {
        work->confirmed_power = done->output == LCD_PANEL_OUTPUT_ON
                                ? UI_DISPLAY_POWER_ON : UI_DISPLAY_POWER_OFF;
        panel->output_uncertain = RT_FALSE;
    }
}

/*
 * 简介：从请求槽取得目标，并初始化 UI 线程本地事务。
 * 输入：ctx 为显示上下文，now 为本轮单调 tick。
 * 返回值：领取请求或发布结果时返回 RT_TRUE，空闲时返回 RT_FALSE。
 * 说明：只在临界区内复制值，槽的占用一直保留到终态发布。
 */
static rt_bool_t ui_panel_step_idle(ui_display_context_t *ctx, rt_tick_t now)
{
    ui_display_snapshot_t *work = &ctx->work;
    ui_panel_transition_t *panel = &ctx->panel;
    rt_uint32_t id;
    ui_display_power_t power;

#if UI_DISPLAY_PANEL_TEST_ENABLED
    rt_base_t level = rt_hw_interrupt_disable();
#else
    rt_enter_critical();
#endif
    id = ctx->panel_request.id;
    power = ctx->panel_request.power;
#if UI_DISPLAY_PANEL_TEST_ENABLED
    const lcd_panel_test_mode_t test_mode = ctx->panel_request.test_mode;
    rt_hw_interrupt_enable(level);
#else
    rt_exit_critical();
#endif

    if (id == 0U)
    {
        return RT_FALSE;
    }

    const rt_bool_t render_blocked = panel->render_blocked;
    const rt_bool_t input_blocked = panel->input_blocked;

    /* 先继承现有两道门，从 OFF 或 FAULT 接到新请求时保持隔离。 */
    *panel = (ui_panel_transition_t)
    {
        .phase = UI_PANEL_PHASE_DRAIN,
        .request_id = id,
        .target_power = power,
#if UI_DISPLAY_PANEL_TEST_ENABLED
        .test_mode = test_mode,
#endif
        .phase_since = now,
        .render_blocked = render_blocked,
        .input_blocked = input_blocked,
        .was_visible = !render_blocked && !input_blocked &&
                       (work->state == UI_DISPLAY_STATE_ON ||
                        work->state == UI_DISPLAY_STATE_UNKNOWN),
    };

    work->requested_power = power;
    work->panel_cleanup_rc = RT_EOK;
    ui_panel_set_result(ctx, UI_DISPLAY_RESULT_PENDING, RT_EOK);

    if (ui_panel_bus_fault(work))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EIO);
    }

    /* 稳态重复请求立即闭合。FAULT 即使读回 ON 也要重新走恢复首帧。 */
    if (work->confirmed_power == power &&
        ((power == UI_DISPLAY_POWER_ON && work->state == UI_DISPLAY_STATE_ON) ||
         (power == UI_DISPLAY_POWER_OFF && work->state == UI_DISPLAY_STATE_OFF)))
    {
        ui_panel_set_result(ctx, UI_DISPLAY_RESULT_NO_CHANGE, RT_EOK);
        return ui_panel_finish(ctx, work->state);
    }

    return RT_TRUE;
}

/*
 * 简介：接管 LCD、关门并排空在途渲染和亮度事务。
 * 输入：ctx 为显示上下文，now 为本轮单调 tick。
 * 返回值：阶段、标记或结果变化时返回 RT_TRUE，待就绪时返回 RT_FALSE。
 * 说明：启动首帧使驱动就绪后才关门。关门后至少隔一轮再提交 EPIC 标记。
 */
static rt_bool_t ui_panel_step_drain(ui_display_context_t *ctx, rt_tick_t now)
{
    ui_panel_transition_t *panel = &ctx->panel;
    ui_display_snapshot_t *work = &ctx->work;
    rt_err_t rc;

    if (ui_panel_bus_fault(work))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EIO);
    }
    if (ui_panel_elapsed(now, panel->phase_since, UI_PANEL_DRAIN_MS))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_TIMED_OUT, -RT_ETIMEOUT);
    }

    if (!panel->drain_armed)
    {
        ui_touch_diag_stats_t touch;
        rc = ui_touch_diag_get_stats(&touch);
        if (rc != RT_EOK || touch.enabled)
        {
            return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED,
                                 rc != RT_EOK ? rc : -RT_EBUSY);
        }

        /* 首次接管期间保留旧显示路径，使 LCD 有机会完成启动首帧。 */
        rc = lcd_panel_is_owner(ctx->lcd);
        if (rc == -RT_EBUSY)
        {
            rc = lcd_panel_claim(ctx->lcd);
        }
        if (rc == -RT_EBUSY)
        {
            return RT_FALSE;
        }
        if (rc != RT_EOK)
        {
            return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
        }

        panel->drain_armed = RT_TRUE;
        panel->render_blocked = RT_TRUE;
        panel->input_blocked = RT_TRUE;
        panel->phase_since = now;
        work->state = panel->target_power == UI_DISPLAY_POWER_OFF
                      ? UI_DISPLAY_STATE_DRAINING : UI_DISPLAY_STATE_WAKING;

        /* 本轮由 ui_runtime 应用两道门。下一轮才提交排空标记。 */
        return RT_TRUE;
    }

    if (panel->fence_id == 0U)
    {
        rc = drv_epic_display_fence_submit(&panel->fence_id);
        if (rc == -RT_EBUSY || rc == -RT_EFULL)
        {
            return RT_FALSE;
        }
        return rc == RT_EOK ? RT_TRUE
                            : ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
    }

    /* EPIC 标记只证明之前的渲染已交接，还要确认亮度槽和 FB。 */
    rc = drv_epic_display_fence_poll(panel->fence_id);
    if (rc == -RT_EBUSY)
    {
        return RT_FALSE;
    }
    if (rc != RT_EOK)
    {
        return ui_panel_cleanup_error(ctx, rc);
    }
    if (ctx->inflight_id != 0U)
    {
        return RT_FALSE;
    }

    rt_bool_t fb_idle;
    rt_uint32_t fb_errors;
    rc = drv_lcd_fb_panel_status(ctx->lcd, &fb_idle, &fb_errors);
    if (rc != RT_EOK)
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
    }
    if (!fb_idle)
    {
        return RT_FALSE;
    }

    /* 首次纯读也可能确认目标已满足，先归还仍由 UI 持有的标记。 */
    if (work->confirmed_power == panel->target_power &&
        (panel->target_power == UI_DISPLAY_POWER_OFF || panel->was_visible))
    {
        rc = drv_epic_display_fence_take(panel->fence_id);
        if (rc == -RT_EBUSY)
        {
            return RT_FALSE;
        }
        if (rc != RT_EOK)
        {
            return ui_panel_cleanup_error(ctx, rc);
        }

        panel->fence_id = 0U;
        ui_panel_set_result(ctx, UI_DISPLAY_RESULT_NO_CHANGE, RT_EOK);
        return ui_panel_finish(ctx, panel->target_power == UI_DISPLAY_POWER_OFF
                                   ? UI_DISPLAY_STATE_OFF : UI_DISPLAY_STATE_ON);
    }

    lcd_panel_op_t op = LCD_PANEL_READ_STATUS;
    if (work->confirmed_power != UI_DISPLAY_POWER_UNKNOWN)
    {
        op = panel->target_power == UI_DISPLAY_POWER_ON
             ? LCD_PANEL_DISPLAY_ON : LCD_PANEL_DISPLAY_OFF;
    }

#if UI_DISPLAY_PANEL_TEST_ENABLED
    if (panel->test_mode != LCD_PANEL_TEST_NONE)
    {
        if (op != LCD_PANEL_DISPLAY_OFF)
            return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EINVAL);

        /* 两道门、EPIC 标记、亮度事务和 FB 均已检查，沿用原请求槽。 */
        rc = lcd_panel_test_submit_off(ctx->lcd, panel->fence_id,
                                       panel->request_id, panel->test_mode,
                                       &panel->driver_id);
    }
    else
#endif
    {
        rc = lcd_panel_submit(ctx->lcd, op,
                             op == LCD_PANEL_READ_STATUS ? 0U : panel->fence_id,
                             &panel->driver_id);
    }
    if (rc == -RT_EBUSY)
    {
        return RT_FALSE;
    }
    if (rc != RT_EOK)
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
    }

    /* 开关命令受理时由 SDK 消费标记，纯读继续保留原标记。 */
    if (op != LCD_PANEL_READ_STATUS)
    {
        panel->fence_id = 0U;
    }
    panel->needs_frame = op == LCD_PANEL_DISPLAY_ON;
    panel->phase = UI_PANEL_PHASE_WAIT_CMD;
    panel->phase_since = now;
    return RT_TRUE;
}

/*
 * 简介：按原 ID 领取面板命令终态，并处理纯读、OFF 或 ON。
 * 输入：ctx 为显示上下文，now 为本轮单调 tick。
 * 返回值：收到结果或到期时返回 RT_TRUE，命令仍在执行时返回 RT_FALSE。
 * 说明：取件成功后才释放 UI 持有的 SDK ID，命令是否成功另看结果中的 rc。
 */
static rt_bool_t ui_panel_step_wait_cmd(ui_display_context_t *ctx, rt_tick_t now)
{
    ui_panel_transition_t *panel = &ctx->panel;
    ui_display_snapshot_t *work = &ctx->work;
    lcd_panel_result_t done;

    if (ui_panel_elapsed(now, panel->phase_since, UI_PANEL_CMD_MS))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_TIMED_OUT, -RT_ETIMEOUT);
    }

    rt_err_t rc = lcd_panel_take_result(ctx->lcd, panel->driver_id, &done);
    if (rc == -RT_EBUSY)
    {
        return RT_FALSE;
    }
    if (rc != RT_EOK)
    {
        return ui_panel_cleanup_error(ctx, rc);
    }

    panel->driver_id = 0U;
    ui_panel_record_cmd(ctx, &done);

    if (done.rc != RT_EOK || !work->panel_readback_valid)
    {
        rc = done.rc != RT_EOK ? done.rc : -RT_EIO;
        return ui_panel_stop(ctx, rc == -RT_ETIMEOUT
                                   ? UI_DISPLAY_RESULT_TIMED_OUT
                                   : UI_DISPLAY_RESULT_FAILED, rc);
    }

    switch (done.op)
    {
    case LCD_PANEL_READ_STATUS:
        /* 保留排空标记，用读回状态决定是否需要发送实际开关命令。 */
        panel->phase = UI_PANEL_PHASE_DRAIN;
        panel->phase_since = now;
        return RT_TRUE;

    case LCD_PANEL_DISPLAY_OFF:
        if (work->confirmed_power != UI_DISPLAY_POWER_OFF)
        {
            break;
        }
        ui_panel_set_result(ctx, UI_DISPLAY_RESULT_APPLIED, RT_EOK);
        return ui_panel_finish(ctx, UI_DISPLAY_STATE_OFF);

    case LCD_PANEL_DISPLAY_ON:
        if (work->confirmed_power != UI_DISPLAY_POWER_ON)
        {
            break;
        }

        /* 恢复票据使用已领取的 SDK ON 身份，输入继续保持关闭。 */
        panel->frame_ticket = done.request_id;
        work->panel_frame_ticket = done.request_id;
        work->panel_frame_submits = 0U;
        work->panel_frame_completed = 0U;
        work->panel_frame_lcd_errors = 0U;
        work->panel_frame_fb_errors = 0U;
        panel->phase = UI_PANEL_PHASE_ARM_FRAME;
        panel->phase_since = now;
        return RT_TRUE;

    default:
        break;
    }

    return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EIO);
}

/*
 * 简介：登记本次 ON 的恢复首帧，并放行一次全屏刷新。
 * 输入：ctx 为显示上下文，now 为本轮单调 tick。
 * 返回值：成功登记或报告失败时返回 RT_TRUE，SDK 忙时返回 RT_FALSE。
 * 说明：ARM_FRAME 和 WAIT_FRAME 共享同一份时间预算。
 */
static rt_bool_t ui_panel_step_arm_frame(ui_display_context_t *ctx,
                                         rt_tick_t now)
{
    ui_panel_transition_t *panel = &ctx->panel;

    if (ui_panel_elapsed(now, panel->phase_since, UI_PANEL_FRAME_MS))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_TIMED_OUT, -RT_ETIMEOUT);
    }

    rt_err_t rc = lv_lcd_panel_frame_begin(panel->frame_ticket);
    if (rc == -RT_EBUSY)
    {
        return RT_FALSE;
    }
    if (rc != RT_EOK)
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, rc);
    }

    panel->frame_started = RT_TRUE;
    panel->frame_cb_returned = RT_FALSE;
    panel->frame_sealed = RT_FALSE;
    panel->phase = UI_PANEL_PHASE_WAIT_FRAME;
    /* 只开渲染门。由 ui_runtime 登记全屏无效区，输入等首帧明确成功。 */
    panel->render_blocked = RT_FALSE;
    return RT_TRUE;
}

/*
 * 简介：封口或领取本次恢复首帧。
 * 输入：ctx 为显示上下文，recovering 表示是否已进入失败收尾。
 * 返回值：封口、取件或错误状态变化时返回 RT_TRUE，等待时返回 RT_FALSE。
 * 说明：正常路径只在 LVGL 刷新回调返回后进来，收尾时也可封口空首帧。
 */
static rt_bool_t ui_panel_step_frame(ui_display_context_t *ctx,
                                    rt_bool_t recovering)
{
    ui_panel_transition_t *panel = &ctx->panel;
    ui_display_snapshot_t *work = &ctx->work;
    rt_err_t rc;

    if (!panel->frame_sealed)
    {
        rc = lv_lcd_panel_frame_seal(panel->frame_ticket);
        if (rc == -RT_EBUSY || rc == -RT_EFULL)
        {
            /* 只重试同一个封口，保持渲染门关闭。 */
            return RT_FALSE;
        }
        if (rc != RT_EOK)
        {
            return ui_panel_cleanup_error(ctx, rc);
        }

        panel->frame_sealed = RT_TRUE;
        return RT_TRUE;
    }

    lv_lcd_panel_frame_result_t frame;
    rc = lv_lcd_panel_frame_take(panel->frame_ticket, &frame);
    if (rc == -RT_EBUSY)
    {
        return RT_FALSE;
    }
    if (rc != RT_EOK)
    {
        return ui_panel_cleanup_error(ctx, rc);
    }

    /* 取件成功表示 SDK 已归还资源，frame.rc 单独判定首帧是否成功。 */
    panel->frame_started = RT_FALSE;
    work->panel_frame_submits = frame.render_submits;
    work->panel_frame_completed = frame.lcd_completed;
    work->panel_frame_lcd_errors = frame.lcd_errors;
    work->panel_frame_fb_errors = frame.fb_errors;

    if (recovering)
    {
        return RT_TRUE; /* 保留原超时或失败结果，下一轮按真实状态回退。 */
    }

    if (frame.rc != RT_EOK)
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, frame.rc);
    }
    if (ui_panel_bus_fault(work))
    {
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EIO);
    }

    panel->needs_frame = RT_FALSE;
    /* 给未确认的最新亮度一次新尝试，原已校验且目标相同的请求仍会去重。 */
    ctx->last_attempt_valid = RT_FALSE;
    ctx->retry_pending = RT_FALSE;
    ctx->retry_used = RT_FALSE;
    ui_panel_set_result(ctx, UI_DISPLAY_RESULT_APPLIED, RT_EOK);
    return ui_panel_finish(ctx, UI_DISPLAY_STATE_ON);
}

/*
 * 简介：回收失败或超时请求仍持有的 SDK 命令、首帧或排空标记。
 * 输入：ctx 为显示上下文。
 * 返回值：归还资源或结束事务时返回 RT_TRUE，待就绪或待诊断时返回 RT_FALSE。
 * 说明：保留原终态，每轮推进一个回收步骤。身份异常时保留占用。
 */
static rt_bool_t ui_panel_step_reconcile(ui_display_context_t *ctx)
{
    ui_panel_transition_t *panel = &ctx->panel;
    rt_err_t rc;

    if (ctx->work.panel_cleanup_rc != RT_EOK)
    {
        return RT_FALSE;
    }

    if (panel->driver_id != 0U)
    {
        lcd_panel_result_t done;
        rc = lcd_panel_take_result(ctx->lcd, panel->driver_id, &done);
        if (rc == -RT_EBUSY)
        {
            return RT_FALSE;
        }
        if (rc != RT_EOK)
        {
            return ui_panel_cleanup_error(ctx, rc);
        }

        panel->driver_id = 0U;
        ui_panel_record_cmd(ctx, &done);
        /* 晚到的 ON 只更新确认状态，本次请求保持失败且不开输入门。 */
        return RT_TRUE;
    }

    if (panel->frame_started)
    {
        return ui_panel_step_frame(ctx, RT_TRUE);
    }

    if (panel->fence_id != 0U)
    {
        rc = drv_epic_display_fence_take(panel->fence_id);
        if (rc == -RT_EBUSY)
        {
            return RT_FALSE;
        }
        if (rc != RT_EOK)
        {
            return ui_panel_cleanup_error(ctx, rc);
        }

        panel->fence_id = 0U;
        return RT_TRUE;
    }

    return ui_panel_finish(ctx, ui_panel_fallback(ctx));
}

#endif /* BSP_LCD_HAS_CHECKED_PANEL_POWER */

/*
 * 简介：按当前阶段推进一次面板开关事务。
 * 输入：now 为本轮 UI 调度使用的单调 tick。
 * 返回值：公开显示快照有变化时返回 RT_TRUE，否则返回 RT_FALSE。
 * 说明：仅由 UI 线程调用。每轮处理一个阶段，所有驱动查询均为非阻塞。
 */
static rt_bool_t ui_display_step_power(rt_tick_t now)
{
#ifdef BSP_LCD_HAS_CHECKED_PANEL_POWER
    ui_display_context_t *ctx = &g_ui_display;
    ui_panel_transition_t *panel = &ctx->panel;

    switch (panel->phase)
    {
    case UI_PANEL_PHASE_IDLE:
        return ui_panel_step_idle(ctx, now);
    case UI_PANEL_PHASE_DRAIN:
        return ui_panel_step_drain(ctx, now);
    case UI_PANEL_PHASE_WAIT_CMD:
        return ui_panel_step_wait_cmd(ctx, now);
    case UI_PANEL_PHASE_ARM_FRAME:
        return ui_panel_step_arm_frame(ctx, now);
    case UI_PANEL_PHASE_WAIT_FRAME:
        if (ui_panel_elapsed(now, panel->phase_since, UI_PANEL_FRAME_MS))
        {
            return ui_panel_stop(ctx, UI_DISPLAY_RESULT_TIMED_OUT, -RT_ETIMEOUT);
        }

        /* 等当前 LVGL 回调返回并重新关门后，才封口首帧。 */
        return panel->frame_cb_returned ? ui_panel_step_frame(ctx, RT_FALSE)
                                        : RT_FALSE;
    case UI_PANEL_PHASE_RECONCILE:
        return ui_panel_step_reconcile(ctx);
    default:
        return ui_panel_stop(ctx, UI_DISPLAY_RESULT_FAILED, -RT_EINVAL);
    }
#else
    (void)now;
    return RT_FALSE;
#endif
}

#ifdef BSP_LCD_HAS_CHECKED_BRIGHTNESS

/*
 * 简介：处理一次亮度失败，安排有限重试或记录首错。
 * 输入：now 为当前系统 tick，retryable 表示本次失败是否允许重试。
 * 返回值：无。
 * 说明：仅由 UI 线程调用。调用前须填写 brightness_result.error。
 *       同一策略序号最多退避重试一次。
 */
static void ui_display_note_brightness_failure(rt_tick_t now, rt_bool_t retryable)
{
    ui_display_context_t *ctx = &g_ui_display;
    ui_display_snapshot_t *work = &ctx->work;

    /* 本次暂时忙且还有重试额度，记录退避起点，由后续 UI 循环重试。 */
    if (retryable && !ctx->retry_used)
    {
        ctx->retry_pending = RT_TRUE;
        ctx->retry_tick = now;
        return;
    }

    /* 不可重试或额度已用完时，保留首个错误供诊断。 */
    if (work->first_error == RT_EOK)
    {
        work->first_error = work->brightness_result.error;
    }
}

/*
 * 简介：按在途请求 ID 回收 SDK 亮度结果，更新已应用亮度和诊断状态。
 * 输入：now 为当前系统 tick，用于判断 UI 等待是否超时。
 * 返回值：快照有变化时返回 RT_TRUE，其余情况返回 RT_FALSE。
 * 说明：由 UI 线程在每轮 ui_display_step() 中调用。
 *       UI 等待超时后保留在途 ID，继续等待 SDK 终态并回收单槽。
 */
static rt_bool_t ui_display_collect_brightness(rt_tick_t now)
{
    ui_display_context_t *ctx = &g_ui_display;
    ui_display_snapshot_t *work = &ctx->work;
    lcd_brightness_result_t done;
    rt_err_t rc;

    if (ctx->inflight_id == 0U)
    {
        return RT_FALSE;
    }

    /* 只查询当前在途 ID。该接口立即返回，不阻塞 UI 循环。 */
    rc = lcd_brightness_take_result(ctx->lcd, ctx->inflight_id, &done);
    if (rc == -RT_EBUSY)
    {
        /* 首次超过 UI 等待期限时发布超时，后续仍按原 ID 回收。 */
        if (work->brightness_result.outcome == UI_DISPLAY_RESULT_PENDING &&
            (rt_tick_t)(now - ctx->submitted_tick) >=
                rt_tick_from_millisecond(UI_DISPLAY_BRIGHTNESS_WAIT_MS))
        {
            work->brightness_result.outcome = UI_DISPLAY_RESULT_TIMED_OUT;
            work->brightness_result.error = -RT_ETIMEOUT;
            return RT_TRUE;
        }

        return RT_FALSE;
    }

    if (rc != RT_EOK)
    {
        /* 取件接口拒绝当前请求，保留错误并停止此后端的新提交。 */
        ctx->inflight_id = 0U;
        work->backend_rc = rc;
        work->brightness_result.outcome = UI_DISPLAY_RESULT_FAILED;
        work->brightness_result.error = rc;
        ui_display_note_brightness_failure(now, RT_FALSE);
        return RT_TRUE;
    }

    /* RT_EOK 表示终态已取走，SDK 单槽已释放。
     * 面板事务的实际结果由 done.rc 和校验字段给出。
     */
    ctx->inflight_id = 0U;
    work->brightness_result.request_id = done.request_id;
    work->brightness_target_seq = ctx->inflight_target_seq;
    work->brightness_stage = (rt_uint8_t)done.stage;
    work->brightness_expected_raw = done.expected_raw;
    work->brightness_readback_raw = done.readback_raw;
    work->brightness_readback_valid = done.readback_valid;
    work->brightness_bus_fault = done.bus_fault;

    if (done.rc == LCD_BRIGHTNESS_WAIT_READY &&
        done.stage == LCD_BRIGHTNESS_STAGE_PRECHECK &&
        !done.write_may_have_run &&
        !done.bus_fault)
    {
        /* 取件后发现首帧仍未完成。此次预检查没有用掉一次亮度尝试。 */
        if (ctx->retry_used)
        {
            ctx->retry_used = RT_FALSE;
            ctx->retry_pending = RT_TRUE;
        }
        else
        {
            ctx->last_attempt_valid = RT_FALSE;
        }

        work->brightness_result.outcome = UI_DISPLAY_RESULT_WAIT_READY;
        work->brightness_result.error = done.rc;
        return RT_TRUE;
    }

    if (done.rc == RT_EOK &&
        done.stage == LCD_BRIGHTNESS_STAGE_DONE &&
        done.readback_valid &&
        done.readback_raw == done.expected_raw &&
        !done.bus_fault)
    {
        /* 用已完成请求的百分比和序号确认已应用值。
         * 在途期间策略可能已更新，最新目标仍保留在 target_* 中。
         */
        work->applied_pct = done.pct;
        work->applied_target_seq = ctx->inflight_target_seq;
        work->applied_valid = RT_TRUE;
        work->brightness_result.outcome = UI_DISPLAY_RESULT_APPLIED;
        work->brightness_result.error = RT_EOK;
        return RT_TRUE;
    }

    /* 写入可能已经改变面板亮度，或总线现场出现故障。
     * 清除已应用值的有效标记，保留本次读回数据供诊断。
     */
    if (done.write_may_have_run || done.bus_fault)
    {
        work->applied_valid = RT_FALSE;
    }

    if (done.bus_fault)
    {
        work->state = UI_DISPLAY_STATE_FAULT;
    }

    work->brightness_result.outcome = (done.rc == -RT_ETIMEOUT) ? UI_DISPLAY_RESULT_TIMED_OUT :
                                   UI_DISPLAY_RESULT_FAILED;
    work->brightness_result.error = (done.rc == RT_EOK) ? -RT_EIO : done.rc;

    /* 只有预检查阶段的暂时忙，且写命令未触发、总线无故障时，才允许重试。 */
    ui_display_note_brightness_failure(
        now,
        done.rc == -RT_EBUSY &&
        done.stage == LCD_BRIGHTNESS_STAGE_PRECHECK &&
        !done.write_may_have_run &&
        !done.bus_fault);

    return RT_TRUE;
}

/*
 * 简介：合并亮度目标，并在条件允许时向 SDK 提交最新目标。
 * 输入：now 为当前系统 tick，用于判断退避时间是否已到。
 * 返回值：提交成功或记录提交失败时返回 RT_TRUE，
 *         未发起提交且快照无变化时返回 RT_FALSE。
 * 说明：由 UI 线程在回收旧结果、读取策略之后调用。
 *       同时只允许一笔请求在途，SDK 受理后记录请求 ID 和策略序号。
 */
static rt_bool_t ui_display_submit_latest_brightness(rt_tick_t now)
{
    ui_display_context_t *ctx = &g_ui_display;
    ui_display_snapshot_t *work = &ctx->work;
    rt_uint32_t request_id = 0U;
    rt_err_t rc;

    /* 启动时允许 UNKNOWN，由 SDK 检查屏幕是否已就绪。
     * 面板请求活动期间暂停提交，已有亮度请求仍由 UI 继续领取。
     */
    if (!UI_DISPLAY_BRIGHTNESS_SUBMIT_ENABLED ||
        !work->target_valid ||
        work->backend_rc != RT_EOK ||
        ctx->inflight_id != 0U ||
        ctx->panel.request_id != 0U ||
        ctx->panel.render_blocked ||
        work->brightness_bus_fault ||
        (work->state != UI_DISPLAY_STATE_UNKNOWN &&
         work->state != UI_DISPLAY_STATE_ON))
    {
        return RT_FALSE;
    }

    /* 当前已校验亮度满足最新目标，跳过重复写入并保留原校验记录。 */
    if (work->applied_valid && work->applied_pct == work->target_pct)
    {
        return RT_FALSE;
    }

    const rt_bool_t same_attempt =
        ctx->last_attempt_valid && ctx->last_attempt_seq == work->target_seq;
    if (same_attempt &&
        (!ctx->retry_pending ||
         (rt_tick_t)(now - ctx->retry_tick) <
             rt_tick_from_millisecond(UI_DISPLAY_BRIGHTNESS_RETRY_MS)))
    {
        return RT_FALSE;
    }

    rc = lcd_brightness_submit(ctx->lcd, work->target_pct, &request_id);
    if (rc == LCD_BRIGHTNESS_WAIT_READY)
    {
        /* 首帧未完成，SDK 没有分配 ID。相同目标的等待状态只发布一次。 */
        if (work->brightness_result.outcome == UI_DISPLAY_RESULT_WAIT_READY &&
            work->brightness_target_seq == work->target_seq &&
            work->brightness_result.request_id == 0U)
        {
            return RT_FALSE;
        }

        work->brightness_target_seq = work->target_seq;
        work->brightness_stage = (rt_uint8_t)LCD_BRIGHTNESS_STAGE_PRECHECK;
        work->brightness_expected_raw = 0U;
        work->brightness_readback_raw = 0U;
        work->brightness_readback_valid = RT_FALSE;
        work->brightness_result = (ui_display_result_t)
        {
            .outcome = UI_DISPLAY_RESULT_WAIT_READY,
            .error = rc
        };
        return RT_TRUE;
    }

    /* 只有通过首帧等待检查，才登记真实尝试或消耗退避额度。 */
    ctx->last_attempt_valid = RT_TRUE;
    ctx->last_attempt_seq = work->target_seq;
    ctx->retry_pending = RT_FALSE;
    ctx->retry_used = same_attempt;

    /* 新一笔提交使用自己的诊断字段，清除上一笔的原始字节。 */
    work->brightness_target_seq = work->target_seq;
    work->brightness_stage = (rt_uint8_t)LCD_BRIGHTNESS_STAGE_PRECHECK;
    work->brightness_expected_raw = 0U;
    work->brightness_readback_raw = 0U;
    work->brightness_readback_valid = RT_FALSE;
    work->brightness_result = (ui_display_result_t)
    {
        .request_id = request_id,
        .outcome = (rc == RT_EOK) ? UI_DISPLAY_RESULT_PENDING :
                                    UI_DISPLAY_RESULT_FAILED,
        .error = rc
    };

    if (rc == RT_EOK)
    {
        /* SDK 已受理。保存提交时的序号，后续结果继续归属这一笔。 */
        ctx->inflight_id = request_id;
        ctx->inflight_target_seq = work->target_seq;
        ctx->submitted_tick = rt_tick_get();
    }
    else
    {
        /* 提交被拒绝时未占用 SDK 槽，只有槽忙才允许退避重试。 */
        ui_display_note_brightness_failure(now, rc == -RT_EBUSY);
    }

    return RT_TRUE;
}

#endif /* BSP_LCD_HAS_CHECKED_BRIGHTNESS */