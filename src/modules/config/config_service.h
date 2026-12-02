#ifndef WATCH_CONFIG_SERVICE_H
#define WATCH_CONFIG_SERVICE_H

/*
 * 配置服务负责管理运行目标、已保存副本和异步保存结果。
 * 配置 worker 独占 LittleFS 操作，启动时读取并选择 A/B 副本，
 * 保存时将请求的值写入非活动副本，读回核验通过后再更新活动副本。
 * 其他模块通过服务接口提交配置值，并读取状态快照。
*/

#include <rtthread.h>
#include "config_test.h"
#include "config_store.h"

// 配置服务的运行阶段，用于说明当前配置是否可用、是否允许保存。
typedef enum
{
    CONFIG_SERVICE_STOPPED = 0,  // 服务尚未启动或已经停止
    CONFIG_SERVICE_STARTING,     // 正在准备后端、挂载卷并读取 A/B 副本
    CONFIG_SERVICE_READY,        // 已建立运行配置，允许按保存流程提交
    CONFIG_SERVICE_READ_ONLY,    // 有可用的运行配置，但当前禁止持久化保存
    CONFIG_SERVICE_FAULT,        // 存储初始化或加载路径故障，可降级使用 RAM 默认值
    CONFIG_SERVICE_NEEDS_INIT
} config_service_phase_t;

// 本次上电期间的提交合并统计。
typedef struct
{
    uint32_t submit_dedup;           // 复用已有代际的提交次数
    uint32_t pending_cancelled;      // 编辑回 saved 时取消的待办批次数
    uint32_t commit_taken;           // 普通保存由 worker 成功取件的次数
    rt_tick_t max_pending_age_ticks; // 已取件批次中，从首次待办起算的最大等待
} config_save_stats_t;

// 配置服务的状态快照，按值提供给业务模块和诊断接口。
typedef struct
{
    config_service_phase_t phase;       // 当前服务阶段
    config_slot_id_t active_slot;       // 当前采用的合法副本；无合法副本时为 NONE
    config_choice_reason_t load_reason; // 加载时选择 A/B、使用默认值或进入只读的原因
    config_slot_state_t slot_a_state;   // A 副本最近一次确认的状态
    config_slot_state_t slot_b_state;   // B 副本最近一次确认的状态

    config_values_t desired;            // RAM 中最新接受的配置目标值
    config_values_t saved;              // 从合法副本载入或在提交后读回确认的配置值
    bool saved_valid;                   // saved 是否对应一份已确认的合法副本
    bool dirty;                         // 当前目标仍有待保存的变更
    bool committing;                    // worker 正在执行一次提交，最终结果尚未发布
    bool save_pending;  // 有一批尚未被配置 worker 取走的保存请求

    uint32_t desired_generation;        // 当前 RAM 目标对应的请求代际
    uint32_t saved_generation;          // 最近一次保存并读回确认的请求代际
    uint32_t active_sequence;           // 活动副本的磁盘序号；active_slot 为 A/B 时有效，0 合法
    uint32_t result_generation;         // last_commit 对应的请求代际
    config_commit_result_t last_commit; // 最近一次提交的阶段、首错、关闭错误及存储触碰状态
    int load_error;                     // 加载阶段记录的错误码；0 表示没有记录加载错误

    config_backend_t backend;          // 本次上电选择的存储后端
    bool init_pending;                 // 已登记，等待 worker 处理
    bool init_attempted;               // worker 已开始处理本次初始化请求
    int init_rc;                       // 初始化操作结果，挂载和加载错误另见 load_error
    config_store_nor_diag_t nor_diag;  // NOR 文件层步骤及底层探测阶段

    uint16_t active_schema;            // 当前活动副本的格式版本，saved_valid 时有效
    bool migration_pending;             // 当前 V0 活动副本仍等待 V1 提交确认

    config_save_stats_t save_stats;
} config_service_status_t;


rt_err_t config_service_start_ram(void);        //选择 RAM 后端并启动配置 worker
rt_err_t config_service_start_nor(void);        //选择 NOR 后端并启动配置 worker
rt_err_t config_service_request_nor_init(uint32_t confirmed_start); //登记一次专用 NOR 的首次初始化请求
rt_err_t config_service_submit(const config_values_t *values,uint32_t *generation);//受理一个完整配置值，并安排合并保存
rt_err_t config_service_submit_edit(config_edit_action_t action, uint32_t *generation);
rt_err_t config_service_request_reload_ram(void);   //请求 worker 正常重挂载 RAM 卷并重选 A/B
rt_err_t config_service_get_status(config_service_status_t *out);//复制一次一致的状态快照
rt_err_t config_service_try_get_status(config_service_status_t *out);

//写入测试模块
#if WATCH_CONFIG_TEST_ENABLE

// 独立保存测试证据，正常加载或重挂载不会替换这份快照。
typedef struct
{
    config_test_case_t test;        // 本次用例
    uint32_t id;                    // Shell 请求编号
    bool done;                      // worker 已发布测试终态
    int rc;                         // 测试判定，0 表示所有断言通过

    uint32_t generation;            // 实际提交使用的配置请求代际
    uint32_t blocked_prog;          // 本次被拦截的编程次数
    uint32_t blocked_erase;         // 本次被拦截的擦除次数
    config_commit_result_t commit;  // 提交自身的阶段、首错和关闭错误

    bool readback_attempted;        // 已开始故障后的独立重挂载和读回
    int readback_rc;                // 重挂载或读取 B 的底层错误
    config_record_t readback_b;     // 重新读出的 B 文件及校验结果

    bool awaiting_commit;        // 试件已准备，等待绑定的作业取件
    bool nospc_injected;         // 指定作业已命中一次 ENOSPC
    bool fixture_b_verified;     // B 已按实际长度和原始字节核验

    bool loaded_valid;
    config_service_phase_t loaded_phase; // 安装试件后、提交前的服务阶段
    config_choice_reason_t loaded_reason;
    config_slot_id_t loaded_slot;
    config_slot_state_t loaded_a_state;
    config_slot_state_t loaded_b_state;
    bool loaded_saved_valid;
    uint16_t loaded_schema;      // loaded_saved_valid 为 true 时有效
    uint32_t loaded_sequence;
    /* 加入 config_test_status_t。 */
    uint32_t confirmed_start;             // 开发者确认的 NOR 地址，RAM 用例为 0
    config_slot_id_t before_slot;         // 用例受理时的活动槽
    uint32_t before_sequence;             // 用例受理时的活动槽序号
    config_values_t before_values;        // 用例受理时的已保存配置

    config_space_test_report_t space;     // 实际填充和清理结果
    bool space_ab_checked;                // 已完成用例后的 A/B 检查
    bool space_ab_ok;                     // 两个槽的可验证状态和值均与测试前一致

} config_test_status_t;

rt_err_t config_service_request_test(config_test_case_t test, uint32_t *id);
rt_err_t config_service_get_test_status(config_test_status_t *out);
rt_err_t config_service_start_nor_test(config_test_case_t startup_test);
rt_err_t config_service_request_storage_test(config_test_case_t test,
                                                uint32_t confirmed_start,
                                                uint32_t *id);
#endif

#endif