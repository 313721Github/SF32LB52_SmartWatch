#ifndef WATCH_CONFIG_SERVICE_HEALTH_H
#define WATCH_CONFIG_SERVICE_HEALTH_H

#include "config_service.h"
#include "health_policy.h"

/* 结束原因供串口对账，不改变配置服务的真实提交结果。 */
typedef enum
{
    CONFIG_HEALTH_END_NONE = 0,
    CONFIG_HEALTH_END_TAKEN,
    CONFIG_HEALTH_END_SAVED_MATCH,
    CONFIG_HEALTH_END_SERVICE_FAULT,
    CONFIG_HEALTH_END_COMMIT_DONE,
    CONFIG_HEALTH_END_COMMIT_FAILED
} config_health_end_t;

typedef struct
{
    health_terminal_t terminal;  // 原批次身份、期限和实际终态 tick。
    uint32_t target_generation;  // 真正被取件或结案时对应的目标代际。
    config_health_end_t cause;   // 业务动作产生的结束原因。
} config_health_terminal_t;

typedef struct
{
    config_health_terminal_t last; // 本轮选中的原 ID 终态。
    uint32_t target_generation;   // 本轮活动工作对应的目标代际。
    uint32_t history_overwrites;  // 终态环覆盖次数，饱和后保持上限。
} config_health_lane_diag_t;

typedef struct
{
    bool armed;               // 一次性布防当前仍在有效期内。
    uint32_t hits;             // 已省略的成功提交健康终态数。
    health_key_t key;          // 最近一次省略的原批次身份。
    uint32_t target_generation; // 同一作业实际提交的目标代际。
    uint32_t finished_tick;     // 真实、成功的提交终态时间。
} config_health_omit_diag_t;

typedef struct
{
    health_observation_t pick;          // 接纳到取件或撤销。
    health_observation_t commit;        // 取件到提交终态。
    config_health_lane_diag_t pick_diag;
    config_health_lane_diag_t commit_diag;
    config_health_omit_diag_t omit;
    config_service_phase_t phase;
    config_backend_t backend;
    uint32_t desired_generation;        // 当前 RAM 目标，可在提交期间继续更新。
    uint32_t result_generation;         // 最近一次真实提交结果所属目标代际。
    config_commit_result_t last_commit; // 真实文件层结果。
    int load_error;                      // 加载或挂载返回的原始错误。
} config_health_snapshot_t;

/*
 * 简介：一次性复制配置保存两个阶段的健康观测。
 * 输入：pick_open 和 commit_open 为可空的旧待办身份，out 为非空输出。
 * 返回值：成功为 RT_EOK，锁忙或参数非法时返回对应错误。
 * 说明：立即尝试加锁。优先复制旧 ID 的匹配终态。
 */
rt_err_t config_service_health_read(const health_key_t *pick_open,
                                    const health_key_t *commit_open,
                                    config_health_snapshot_t *out);

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_HEALTH_TEST_ENABLE
/*
 * 简介：在空闲 RAM 后端布防一次健康终态缺失。
 * 输入：无。
 * 返回值：成功为 RT_EOK，后端或状态不符时返回 -RT_EBUSY。
 * 说明：仅影响有效期内取件的一笔普通 RAM 保存。
 */
rt_err_t config_service_health_arm_omit_once(void);
#endif

#endif
