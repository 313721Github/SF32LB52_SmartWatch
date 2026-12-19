#ifndef WATCH_HEALTH_MONITOR_H
#define WATCH_HEALTH_MONITOR_H

#include <rtthread.h>

#include "health_event_source.h"
#include "config_service_health.h"
#ifdef BSP_BLE_SIBLES
#include "ble_service_health.h"
#endif
#ifdef WATCH_HCPU_WDT_OWNER
#include "watchdog_hcpu.h"
#endif
/* 监测线程最近发布的一轮只读报告。等级和分项仅在 policy_rc 为 OK 时有效。 */
typedef struct
{
    uint32_t samples;           // 已采集的轮数，包含读取失败的轮次，达到上限后保持饱和。
    uint32_t observed_tick;     // 本轮完成快照读取后的单调 tick，也是策略判定的时点。
    uint32_t max_gap_ticks;     // 相邻两次观测时点的最大间隔，首轮为 0。
    uint32_t max_collect_ticks; // 读取并转换所有观测来源的最大耗时，单位为 tick。

    rt_err_t power_read_rc;        // 电源观测适配器的返回码，读取失败时策略仍会评估 MISSING。
    rt_err_t sensor_read_rc;       // Sensor 三器件快照的读取结果。
    rt_err_t app_read_rc;          // App 队列来源读取结果。
    rt_err_t ui_read_rc;           // UI 队列来源读取结果。
    rt_err_t motion_read_rc;       // Motion 统计的读取结果。
    health_policy_rc_t policy_rc; // 纯策略返回码，OK 表示该轮健康报告有效。
    health_level_t overall_level; // 本轮所有已启用监测项的最高健康等级。
    health_lane_t primary_lane;    // 主要异常项，整体正常时为 HEALTH_LANE_COUNT。
    health_lane_result_t submit;   // 显示提交阶段的判定，包含当前待办和可用的旧项证据。
    health_lane_result_t result;   // 显示结果阶段的判定，包含当前待办和可用的旧项证据。
    health_lane_result_t imu;      // IMU 采样或恢复判定。
    health_lane_result_t mag;      // 磁力计采样或恢复判定。
    health_lane_result_t als;      // ALS 采样或恢复判定。
    health_lane_result_t motion;   // 本代际计步消费判定。
    health_lane_result_t app;      // App 队列到本地处理终态。
    health_lane_result_t ui;       // UI 队列到页面处理终态。
    health_event_stats_t app_events; // 在同一轮复制的 App 事件终态、延迟和跟踪容量统计。
    health_event_stats_t ui_events; // 在同一轮复制的 UI 事件终态、延迟和跟踪容量统计。
#ifdef BSP_BLE_SIBLES
    rt_err_t ble_read_rc;                     // 本轮 BLE 健康快照读取返回码。
    health_lane_result_t ble_rx;              // ATT 写入受理到本片处理终态。
    health_lane_result_t ble_tx;              // RESULT 等待 SDK 接纳的判定。
    health_lane_result_t ble_status_tx;       // STATUS 等待 SDK 接纳的判定。
    watch_ble_health_link_t ble_link;          // 同一份观测的连接和订阅事实。
    watch_ble_health_tx_diag_t ble_result_diag; // RESULT 的发送和终态归档证据。
    watch_ble_health_tx_diag_t ble_status_diag; // STATUS 的发送和终态归档证据。
#endif
    rt_err_t cfg_read_rc;                // 配置快照抢锁或读取结果。
    health_lane_result_t cfg_pick;        // 保存等待取件的判定。
    health_lane_result_t cfg_commit;      // 已取件提交等待终态的判定。
    config_health_lane_diag_t cfg_pick_diag;
    config_health_lane_diag_t cfg_commit_diag;
    config_health_omit_diag_t cfg_omit;
    config_service_phase_t cfg_phase;
    config_backend_t cfg_backend;
    uint32_t cfg_desired_generation;     // 当前接受的目标代际。
    uint32_t cfg_result_generation;      // 真实文件提交结果所属代际。
    config_commit_result_t cfg_last_commit;
    int cfg_load_error;

#ifdef WATCH_HCPU_WDT_OWNER
    watchdog_hcpu_status_t watchdog; // 本轮看门狗执行与策略状态的值副本。
#endif
} health_monitor_status_t;

/*
 * 简介：初始化并启动显示、采样、计步和事件处理的健康监测线程。
 * 输入：无。
 * 返回值：成功或已启动为 RT_EOK，其余为初始化或线程启动错误。
 * 说明：由启动流程串行调用。策略和静态栈由监测模块持有。
 */
rt_err_t health_monitor_start(void);

/*
 * 简介：复制最近一轮健康监测报告。
 * 输入：out 为非空的可写输出。
 * 返回值：成功为 RT_EOK，尚未发布为 -RT_EBUSY，参数无效为 -RT_EINVAL。
 * 说明：返回失败时保留 out 原值。成功后由调用者检查 policy_rc。
 */
rt_err_t health_monitor_get_status(health_monitor_status_t *out);

#endif
