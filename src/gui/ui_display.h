#ifndef WATCH_UI_DISPLAY_H
#define WATCH_UI_DISPLAY_H

/*
 * ui_display 模块
 *
 * 职责：由 UI 线程统一管理屏幕开关、亮度目标和显示请求结果。
 * app 提供亮度策略目标，UI 读取目标并维护显示状态。
 * 其他线程和 Shell 通过 ui_display_get_snapshot() 获取只读值副本。
 *
 * 状态约定：target_pct 是 app 发布的亮度目标，applied_pct 是经
 * 驱动确认的已应用值，仅在 applied_valid 为真时有效。
 * 屏幕开关请求通过 request_id 关联执行结果。
 *
 * 亮度请求由 UI 合并并按 SDK 请求 ID 回收。等待首帧时保留最新目标。
 * 合法的 ON/OFF 请求当前返回 -RT_ENOSYS。
 */

#include "rtthread.h"

/* 仅在 SF32LB52 LCHSPI ULP 板的 HCPU 应用固件中引入 LCD 驱动接口。
 * Bootloader、LCPU 和其他板型跳过此引用，避免引入目标板专用依赖。
 */
#if defined(SF32LB52X) && defined(SOC_BF0_HCPU) && !defined(CFG_BOOTLOADER) \
    && defined(BSP_USING_BOARD_SF32LB52_LCHSPI_ULP)
#include "drv_lcd.h"
#endif

/* 项目侧诊断随 SDK 开关联动。只有 SDK 支持受控面板开关，
 * 且显式启用诊断时，才编译 off_live、fault_off 和 test_status。
 * SDK 开关默认关闭，正常固件仍可使用原有的 status、off 和 on。
 */
#if defined(BSP_LCD_HAS_CHECKED_PANEL_POWER) && LCD_PANEL_TEST_ENABLED
#define UI_DISPLAY_PANEL_TEST_ENABLED 1
#else
#define UI_DISPLAY_PANEL_TEST_ENABLED 0
#endif


// UI 显示控制状态
typedef enum
{
    UI_DISPLAY_STATE_UNKNOWN = 0,   // 尚未确认面板显示状态
    UI_DISPLAY_STATE_ON,            // 面板已确认开启，UI 可正常刷新
    UI_DISPLAY_STATE_DRAINING,      // 正在等待已提交的渲染和传输完成，准备关闭显示
    UI_DISPLAY_STATE_OFF,           // 面板已确认停止显示输出
    UI_DISPLAY_STATE_WAKING,        // 正在开启面板并等待恢复后的首帧完成
    UI_DISPLAY_STATE_FAULT          // 显示控制发生故障，等待状态核对或恢复
} ui_display_state_t;

// 请求的面板显示状态
typedef enum
{
    UI_DISPLAY_POWER_UNKNOWN = 0,   // 尚无已受理的开关请求
    UI_DISPLAY_POWER_OFF,           // 请求关闭面板显示输出
    UI_DISPLAY_POWER_ON             // 请求开启面板显示输出
} ui_display_power_t;

// 单次显示请求的处理结果
typedef enum
{
    UI_DISPLAY_RESULT_NONE = 0,     // 尚无已受理请求
    UI_DISPLAY_RESULT_PENDING,      // 请求已受理，正在等待执行结果
    UI_DISPLAY_RESULT_APPLIED,      // 请求已执行，目标状态已确认
    UI_DISPLAY_RESULT_NO_CHANGE,    // 当前状态已满足请求，无需重复执行
    UI_DISPLAY_RESULT_FAILED,       // 请求执行或校验失败，原因记录在 error 中
    UI_DISPLAY_RESULT_TIMED_OUT,    // 等待超过期限，实际状态仍需核对
    UI_DISPLAY_RESULT_WAIT_READY    // 正等待 LCD 首帧，保留最新亮度目标
} ui_display_outcome_t;

// 单次显示请求的处理结果
typedef struct
{
    rt_uint32_t request_id;         // 用于关联请求与结果，0 表示尚无关联请求
    ui_display_outcome_t outcome;   // 请求的处理状态，例如等待、已生效、失败或超时
    rt_err_t error;                 // 当 outcome 为 FAILED 或 TIMED_OUT 时记录错误码
} ui_display_result_t;

// UI 发布的显示状态快照，供其他线程和 Shell 按值读取
typedef struct
{
    ui_display_state_t state;            // UI 当前维护的显示状态
    ui_display_power_t requested_power;  // 最近一次已受理的开关目标，UNKNOWN 表示尚无请求
    rt_err_t backend_rc;                 // 硬件执行入口的可用性，-RT_ENOSYS 表示尚未支持

    rt_bool_t target_valid;       // 是否已取得过一份可用的策略目标
    rt_uint8_t target_pct;        // 最近一次有效的策略亮度目标，范围 1～100%
    rt_uint32_t target_seq;       // 对应策略目标的发布序号
    rt_err_t policy_rc;           // 最近一次读取 app 策略快照的返回值

    rt_bool_t applied_valid;     // 已应用亮度是否经过驱动确认和校验
    rt_uint8_t applied_pct;      // 经确认的已应用亮度，仅在 applied_valid 为真时有效

    rt_uint32_t applied_target_seq;         /* 最后一次通过校验的策略序号。 */
    ui_display_result_t brightness_result;  /* 最近一次亮度提交或执行结果。 */
    rt_uint32_t brightness_target_seq;      /* 此亮度结果对应的策略序号。 */
    rt_uint8_t brightness_expected_raw;     /* 本次请求换算出的寄存器字节。 */
    rt_uint8_t brightness_readback_raw;     /* 面板实际返回的原始字节。 */
    rt_bool_t brightness_readback_valid;   /* 本次是否取得有效的读回字节。 */
    rt_bool_t brightness_bus_fault;        /* 驱动报告总线故障。 */
    rt_uint8_t brightness_stage;           /* SDK 事务阶段，用于诊断。 */

    ui_display_result_t last_result; // 最近一条显示请求的处理结果，可能仍在等待
    rt_uint32_t released_power_id;  /* 最近一次实际归还的面板请求槽 ID，0 表示尚无。 */
    rt_err_t first_error;            // 显示操作记录的首个错误，独立于策略读取错误

    rt_uint8_t panel_phase;              /* 当前息屏或恢复阶段。 */
    rt_uint32_t panel_driver_id;         /* SDK 事务 ID，0 表示当前未受理。 */
    rt_bool_t render_blocked;            /* UI 是否暂停提交新渲染。 */
    rt_bool_t input_blocked;             /* UI 是否拦截产品输入。 */
    ui_display_power_t confirmed_power;  /* 面板读回确认的状态。 */

    rt_err_t refresh_gate_rc;  /* LVGL 刷新门安装结果。 */
    rt_err_t touch_gate_rc;    /* 指针读取门安装结果。 */
    rt_err_t power_backend_rc; /* 面板开关后端能力。 */

    rt_uint32_t panel_fence_id;       /* 仍由 UI 持有的排空标记。 */
    rt_uint32_t panel_frame_ticket;   /* 恢复首帧 ID，保留最近一轮供诊断。 */
    rt_uint8_t panel_raw_0a;          /* 最近一次状态事务返回的原始字节。 */
    rt_bool_t panel_readback_valid;   /* 该字节能否用于判断面板状态。 */
    rt_bool_t panel_bus_fault;        /* 面板事务报告总线故障。 */
    rt_err_t panel_sdk_rc;            /* 最近一次已领取的 SDK 事务结果。 */
    rt_err_t panel_cleanup_rc;        /* 领取或封口接口的异常返回。 */
    rt_uint32_t panel_frame_submits;
    rt_uint32_t panel_frame_completed;
    rt_uint32_t panel_frame_lcd_errors;
    rt_uint32_t panel_frame_fb_errors;
} ui_display_snapshot_t;

/* 仅 UI 线程在显示和页面初始化成功后调用一次。 */
void ui_display_init(rt_tick_t now);

/* 仅 UI 线程调用。内部按约 100 ms 检查策略快照。 */
void ui_display_step(rt_tick_t now);

/* 仅由 UI 线程调用，读取当前面板事务的渲染门控标记。 */
rt_bool_t ui_display_render_blocked(void);

/* 仅 UI 线程在原 LVGL 刷新回调返回后调用。 */
void ui_display_panel_after_refresh(void);

rt_bool_t ui_display_input_blocked(void);
/* 线程上下文按值读取。失败时保留 out 原有内容。 */
rt_err_t ui_display_get_snapshot(ui_display_snapshot_t *out);

/* ON/OFF 请求入口。受理后回填 ID，完成结果由 UI 异步发布。 */
rt_err_t ui_display_request_power(ui_display_power_t power, rt_uint32_t *out_request_id);

#if UI_DISPLAY_PANEL_TEST_ENABLED

/* 旧帧在途 OFF 专项的一次性预置状态。 */
typedef enum
{
    UI_PANEL_TEST_LIVE_IDLE = 0,  /* 尚未预置。 */
    UI_PANEL_TEST_LIVE_ARMED,     /* 等待 SDK 在像素传输期间调用登记钩子。 */
    UI_PANEL_TEST_LIVE_CONSUMED,  /* 已登记一笔 UI OFF，是否命中由 SDK 双采样判定。 */
    UI_PANEL_TEST_LIVE_EXPIRED   /* 预置窗口已结束，期间未登记 OFF。 */
} ui_panel_test_live_state_t;

/* 预置状态与登记身份的值副本，供 Shell 查询。 */
typedef struct
{
    ui_panel_test_live_state_t state;  /* 当前预置阶段。 */
    rt_uint32_t ui_id;                 /* 已登记的 UI OFF 请求 ID，未登记时为 0。 */
    rt_tick_t armed_tick;               /* 本次预置成功时的系统 tick。 */
    rt_tick_t window_ticks;             /* 预置时长，单位为 tick，用无符号差值判断到期。 */
} ui_panel_test_arm_t;

/* 预置一次在途 OFF 登记机会。RT_EOK 表示预置成功。
 * 重复预置返回 -RT_EBUSY，并保留原窗口的到期时间。
 */
rt_err_t ui_display_test_arm_live(void);

/* 登记一笔带故障注入标记的 OFF 请求。
 * RT_EOK 时回填 UI 请求 ID，执行结果由 UI 线程异步发布。
 * 失败时保留 *out_request_id 原值。
 */
rt_err_t ui_display_test_request_fault_off(rt_uint32_t *out_request_id);

/* 按值复制当前预置状态。读取操作不改变预置或请求状态。 */
rt_err_t ui_display_test_get_arm(ui_panel_test_arm_t *out);

#endif

/* 仅 UI 线程在两道门安装结束后调用，发布同一份安装结果。 */
void ui_display_set_gate_results(rt_err_t refresh_gate_rc,rt_err_t touch_gate_rc);
#endif