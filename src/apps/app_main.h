#ifndef APP_MAIN_H
#define APP_MAIN_H
#include "rtthread.h"
#include "app_event.h"
#include "config_service.h"
#include "motion_types.h"
#include "brightness_policy.h"
#include "power_policy.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

// 应用层当前采用的配置目标来源，用于说明目标值从哪里取得、是否与已保存值一致。
typedef enum
{
    APP_CFG_SOURCE_WAIT = 0,     // 等待首份配置快照，尚未确定业务目标
    APP_CFG_SOURCE_DEFAULT,      // 配置服务已给出结论，当前采用安全默认值
    APP_CFG_SOURCE_TIMEOUT,      // 启动等待超时，先用安全默认值启动业务
    APP_CFG_SOURCE_SAVED,        // 当前目标与已验证的持久化记录一致
    APP_CFG_SOURCE_RAM_TARGET    // 当前目标已在 RAM 中受理，尚未与已保存值一致
} app_config_source_t;

// 计步启停目标的应用进度，用于跟踪从取得配置到确认实际运行状态的过程。
typedef enum
{
    APP_MOTION_WAIT_CONFIG = 0,  // 等待配置目标，尚未决定是否启用计步
    APP_MOTION_WAIT_SERVICE,     // 已取得目标，等待计步服务具备处理条件
    APP_MOTION_PENDING,          // 请求已入队、等待终态
    APP_MOTION_VERIFY,           // 已收到成功终态、等待实况确认
    APP_MOTION_APPLIED,          // 已确认计步服务的实际状态与目标一致
    APP_MOTION_FAILED,           // 启停请求被拒绝，或服务明确报告应用失败
    APP_MOTION_UNCONFIRMED       // 验证期限内未取得足够证据确认目标已生效
} app_motion_apply_state_t;

// 应用层发布的配置快照，供 UI、BLE worker 和诊断逻辑按值读取。
// 同一份快照包含当前采用的目标、配置保存进度和计步应用结果。
typedef struct
{
    app_config_source_t source;         // 当前目标的来源，例如默认值、已保存值或 RAM 目标
    config_service_phase_t cfg_phase;   // 配置服务阶段，例如 STARTING、READY、READ_ONLY 或 FAULT
    config_choice_reason_t load_reason; // 加载时选择 A/B、回退默认值或进入只读的原因

    config_values_t target;             // 应用当前采用的目标值，业务是否已生效另看应用状态
    config_values_t saved;              // 最近加载或读回确认的保存值，仅 saved_valid 为 true 时有效
    bool saved_valid;                   // 当前是否有一份已确认的保存记录
    bool dirty;                         // 配置服务的最新 RAM 目标是否仍有待保存变更
    bool committing;                    // 配置 worker 是否正在执行一次提交
    bool save_pending;              // 有一批尚未被配置 worker 取走的保存请求

    uint32_t desired_generation;        // 配置服务当前 RAM 目标的请求代际
    uint32_t result_generation;         // 最近一次提交结果对应的请求代际
    uint32_t active_sequence;           // 已保存副本的磁盘序号，仅 saved_valid 为 true 时有效，0 合法

    rt_err_t cfg_start_rc;               // 配置 worker 的启动接口返回值
    rt_err_t cfg_snapshot_rc;            // 应用最近一次读取配置服务快照的返回值
    int load_error;                     // 最近一次配置卷挂载或副本读取的底层错误
    config_commit_stage_t save_stage;   // 最近一次提交到达的终态阶段，NONE 表示尚无提交结果
    int save_error;                     // 最近一次提交的首个错误，与 result_generation 对应

    uint32_t edit_seen;      // app 已消费的设置编辑事件数
    uint32_t edit_accepted;  // 配置服务接纳或去重的编辑数
    uint32_t edit_rejected;  // 来源、动作非法或配置服务拒绝的编辑数
    rt_err_t last_edit_rc;   // 最近一次消费结果，有编辑事件后才有意义

    app_motion_apply_state_t motion_apply_state;// 计步目标从等待、提交到读回确认的应用状态
    rt_err_t motion_init_rc;                    // 运动服务初始化接口的返回值
    rt_err_t motion_apply_rc;                   // 最近一次计步启停应用操作的返回值
    bool motion_state_valid;                    // motion_state 是否有有效的状态读回
    motion_service_state_t motion_state;        // 实际读到的运动服务状态，仅 motion_state_valid 时有效
    uint32_t motion_request_id;                 // 当前等待终态或读回确认的启停请求，0 表示无请求
    rt_tick_t published_tick;                   // 应用发布这整份快照时的系统 tick

} app_config_snapshot_t;


/* app 最近一次发布的策略结果。published_tick 是发布时刻。 */
typedef struct
{
    brightness_policy_output_t output;
    rt_err_t als_snapshot_rc;  // 传感器快照复制的原始返回码
    rt_tick_t published_tick;
} app_brightness_snapshot_t;

typedef struct
{
    power_state_t state;
    power_policy_record_t active;   // 当前转换。ui_id 为 0 表示 UI 尚未受理。
    power_policy_record_t last;     // 最近一笔已收尾转换，保留首次判定。
    uint32_t configured_timeout_s;  // 设置服务提供的目标秒数。
    uint32_t effective_idle_ticks;  // 实际交给策略的期限，0 表示禁用。
    bool idle_enabled;
    bool input_ready;               // UI 的输入门和刷新门已实际开放。
    bool release_pending;           // 触摸包装仍在等待真实释放。
    bool manual_busy;               // 最近一条已消费的手动命令是否与转换冲突。
    rt_err_t ui_snapshot_rc;
    rt_err_t last_submit_rc;
    rt_tick_t published_tick;
    power_phase_progress_t submit_progress;
    power_phase_progress_t result_progress;
} app_power_snapshot_t;


typedef struct
{
    rt_bool_t blocked;            /* app 当前是否隔离物理输入。 */
    rt_bool_t reopen_tick_valid;  /* 转换结束时是否记录了恢复交互的时刻。 */
    rt_tick_t reopen_tick;
} app_power_input_gate_t;


rt_err_t app_main_init(void);
rt_err_t app_event_post(const app_event_t *event);
//复制最近发布的应用配置及计步应用状态。
rt_err_t app_config_get_snapshot(app_config_snapshot_t *out);
rt_err_t app_brightness_get_snapshot(app_brightness_snapshot_t *out);
// 由 UI 线程调用，返回本次设置动作的队列投递结果。
rt_err_t app_settings_post_edit(config_edit_action_t action);

/* RT_EOK 表示 app 队列已接纳，UI 是否受理需查快照。 */
rt_err_t app_power_post_manual(power_command_t command);
rt_err_t app_power_get_snapshot(app_power_snapshot_t *out);
rt_bool_t app_power_touch_sample(rt_bool_t pressed, rt_bool_t more, rt_bool_t ui_blocked, rt_tick_t tick);
app_power_input_gate_t app_power_input_gate_get(void);
#endif