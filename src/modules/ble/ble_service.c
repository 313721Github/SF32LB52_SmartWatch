#include "ble_service.h"
#include "ble_service_internal.h"
#ifdef WATCH_BLE_HEALTH_ENABLED
#include "ble_service_health.h"
#endif
#include "ble_port.h"
#include "ble_protocol.h"
#include "ble_task7_trace.h"
#include "time_service.h"
#include "motion_service.h"
#include "ble_task6_test.h"
#include "ui_notification.h"

#include <rthw.h>
#include <string.h>
#include "app_main.h"

#define BLE_WAKE_CHANGED          (UINT32_C(1) << 0)
#define BLE_WORKER_POLL_MS        50U

#define BLE_COMMAND_FRAGMENT_IDLE_MS  10000U // 重组期间距最近一次追加新数据的空闲上限，单位ms；相同重传不延长。
#define BLE_COMMAND_FRAGMENT_TOTAL_MS 60000U // 从开始重组到完整收齐的总时间上限，单位ms，不因后续分片或重传重置。
#define BLE_COMMAND_BACKEND_WAIT_MS    3000U // 下游受理后等待终态的时间预算，单位ms；超时不代表副作用肯定未发生。

#define BLE_GATT_STATUS_REFRESH_MS       250U  // 状态缓存采样周期。
#define BLE_GATT_STATUS_STALE_MS        1000U  // 达到此年龄，读取时撤销有效位。
#define BLE_GATT_STATUS_NOTIFY_MS       1000U  // 两次状态通知成功提交的最短间隔。
#define BLE_GATT_TX_RETRY_MS              50U  // SDK提交重试的最短间隔。
#define BLE_GATT_RESULT_TX_WAIT_MS       3000U  // 结果通知等待发送的预算。

#ifdef WATCH_BLE_HEALTH_ENABLED
#define BLE_HEALTH_RX_BUDGET_MS          300U  // 从 ATT 写入受理到本片终态。
#define BLE_HEALTH_STATUS_BUDGET_MS     1500U  // 含 STATUS 的 1 秒限频及重试余量。
#define BLE_HEALTH_TERMINAL_KEEP_MS     5000U  // 未被追踪的近期终态展示窗口。
#define BLE_HEALTH_TX_HISTORY_CAPACITY    8U  // 每通道保留的发送终态数。
#endif

#define BLE_GATT_CONFIG_REFRESH_MS   250U  // 配置状态采样尝试间隔
#define BLE_GATT_CONFIG_STALE_MS    1000U  // app 快照达到此年龄时降级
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


/*
 * 一条逻辑命令的关联信息。
 * 客户端请求ID、SDK连接索引和项目连接代际各有独立含义。
 */
typedef struct
{
    uint32_t conn_epoch; // 接管命令时的连接代际，用于区分复用相同SDK连接索引的不同连接实例。
    uint8_t conn_idx;    // 命令所属的SDK连接索引，不能单独作为连接实例的唯一标识。
    uint8_t command;     // 线上原始命令字节，保留未知值以便关联并报告BAD_COMMAND。
    uint16_t request_id; // 手机整条逻辑命令的ID，各片共用；与本地分片写入记录ID及backend_id独立。
} ble_command_key_t;


/*
 * 唯一的命令重组上下文。
 * 持有payload存储，不保存指向SDK临时输入缓冲的指针。
 */
typedef struct
{
    bool active;                 // 是否正在重组一条命令；为false时不把其余字段解释为活动组装。
    ble_command_key_t key;       // 当前组装所属连接、命令及客户端请求ID，用于检查后续片归属。
    uint8_t version;             // 当前组装使用的协议版本，后续片必须与已接管版本一致。
    uint16_t total_length;       // 预期完整payload字节数，不包含各片的8B分片头。
    uint16_t received_length;    // 已连续接收并保存的payload字节数，也是下一份新数据应使用的偏移。
    uint16_t last_offset;        // 最近一次成功追加的数据片在payload中的起始偏移，用于识别最近一片重传。
    uint16_t last_length;        // 最近一次成功追加的数据字节数，结合偏移和已存内容判断是否完全相同重传。
    rt_tick_t started_tick;      // 本条组装开始的单调tick，用于判断整条重组超时，不随追加或重传更新。
    rt_tick_t last_append_tick;  // 最近一次成功追加新数据的单调tick，用于片间空闲判断，相同重传不更新。
    uint8_t payload[BLE_PROTOCOL_MAX_PAYLOAD_BYTES]; // worker拥有的有限重组缓冲，仅前received_length字节已接收有效。
} ble_command_assembly_t;

/*
 * 已被下游服务受理、尚待取得终态的逻辑命令。
 * 与分片组装状态分开，避免把“收齐”或“提交成功”误认为业务完成。
 */
typedef struct
{
    bool active;                // 是否存在等待下游终态的命令，不代表下游当前一定正在执行。
    ble_command_key_t key;      // 等待中命令的原始关联信息，防止迟到结果被用于其他请求或新连接。
    uint32_t backend_id;        // 时间或通知服务返回的本地请求ID，按command选择对应查询入口，不是手机请求ID。
    rt_tick_t submitted_tick;   // 下游受理时记录的单调tick，用于计算等待终态的经过时间。
} ble_command_pending_t;

/*
 * 当前业务连接的命令处理状态。
 * 管理去重、唯一重组、唯一在途业务及最近一条终态。
 */
typedef struct
{
    uint32_t session_epoch;             // 当前业务会话对应的连接代际；0表示没有可用业务连接，不是SDK连接索引。
    uint16_t highest_request_id;        // 本连接已接管的最高逻辑ID，用于拒绝重复或过期请求，不代表该ID已经执行成功。
    ble_command_assembly_t assembly;    // 唯一重组上下文，负责有限payload存储、分片关联及超时。
    ble_command_pending_t pending;      // 唯一下游等待上下文，保存已受理业务的本地ID及等待起点。
    bool latest_valid;                  // latest是否保存有效的本代际逻辑终态；为false时不能按其默认字段发布成功结果。
    ble_protocol_result_t latest;       // 最近一条本代际终态的本地值副本，供结果编码及重复请求查询使用，不是完整历史。
    uint32_t terminal_count;            // 本次启动累计记录的逻辑终态数量，包含成功、失败及旧连接终态。
    uint32_t terminal_stale_count;      // 因会话或实时连接不匹配、业务不可用而未更新latest的终态数量。
    uint32_t duplicate_fragment_count; // 最近一片完全相同重传，被忽略的次数。
    uint32_t old_request_id_count;     // 因逻辑ID已使用或过期而拒绝的分片次数。
    uint32_t conflict_fragment_count;  // 因在途占用、组装身份、顺序或内容冲突而拒绝的分片次数。
    uint32_t assembly_timeout_count;   // 组装因空闲或总时限到期而终止的次数。
    uint32_t backend_accepted_count;   // 下游成功受理且返回非0本地ID的命令次数。
} ble_command_context_t;

/*
 * 内部发送通道编号。
 * 不是GATT属性索引，也不是watch_ble_gatt_value_t。
 */
typedef enum
{
    BLE_GATT_TX_RESULT = 0,
    BLE_GATT_TX_STATUS,
    BLE_GATT_TX_COUNT
} ble_gatt_tx_channel_t;

/*
 * 单个通道的共享缓存和发送状态。
 * 所有访问使用同一套短临界区。
 */
typedef struct
{
    bool subscribed;       // 当前连接是否开启该通道通知。
    bool cache_ready;      // data和length是否构成可读取缓存。
    bool pending;          // 是否存在等待worker提交SDK的数据。

    uint32_t revision;     // 缓存或订阅状态变化时推进，避免清除新产生的pending。
    rt_tick_t pending_since; // 本轮待发送开始时间；主要用于RESULT发送预算。
#ifdef WATCH_BLE_HEALTH_ENABLED
    health_work_t health_tx;     // 发送等待的独立身份，STATUS 合并时保持不变。
    uint16_t health_protocol_id; // 关联的 RESULT 帧内请求 ID，STATUS 为 0。
#endif

    uint16_t length;       // RESULT为16，STATUS为20。
    uint8_t data[BLE_PROTOCOL_MAX_FRAME_BYTES]; // 项目拥有的编码值副本。
} ble_gatt_channel_state_t;

/*
 * 当前连接的GATT共享状态。
 * 连接改变时清理，不包含累计统计。
 */
typedef struct
{
    uint32_t conn_epoch; // 缓存及订阅所属的连接代际；0表示不可用于业务。
    uint8_t conn_idx;    // 对应SDK连接索引。

    bool result_has_terminal; // RESULT是否为真实命令终态，而不是NO_RESULT占位。
    bool status_sampled;      // worker是否已经完成过一次状态缓存采样。
    rt_tick_t status_sample_tick; // 最近一次状态采样并提交缓存的时刻。

    uint8_t config_status_frame[BLE_PROTOCOL_CONFIG_STATUS_BYTES];
    bool config_status_sampled;          // 当前连接已发布过一份 app 样本
    rt_tick_t config_status_source_tick;  // app 发布该样本时的 tick

    ble_gatt_channel_state_t channel[BLE_GATT_TX_COUNT];
} ble_gatt_shared_t;

/*
 * 累计诊断，不随断连或缓存清理而清零。
 * 修改及后续诊断复制均使用短临界区。
 */
typedef struct
{
    uint32_t subscription_changes;
    uint32_t cache_encode_failures;

    uint32_t tx_attempts[BLE_GATT_TX_COUNT]; // 实际调用SDK通知封装的次数。
    uint32_t tx_accepted[BLE_GATT_TX_COUNT]; // SDK返回完整帧长度的次数。
    uint32_t tx_no_credit[BLE_GATT_TX_COUNT];// SDK返回0，无TX额度。
    uint32_t tx_rejected[BLE_GATT_TX_COUNT]; // SDK或适配层拒绝。
    uint32_t tx_expired[BLE_GATT_TX_COUNT];  // 发送预算到期，本轮等待结束。

    int last_tx_return[BLE_GATT_TX_COUNT];  // 最近一次实际提交的返回值。
} ble_gatt_stats_t;

/*
 * worker独占的采样和限频状态。
 * 不由SDK回调修改。
 */
typedef struct
{
    uint32_t observed_epoch; // worker当前已经处理的连接代际。

    bool status_poll_started;
    rt_tick_t last_status_poll_tick;

    bool config_poll_started;       // 当前连接代际是否已尝试采样
    rt_tick_t last_config_poll_tick; // 最近一次采样尝试的 tick

    bool attempted[BLE_GATT_TX_COUNT];
    rt_tick_t last_attempt_tick[BLE_GATT_TX_COUNT];

    bool status_sent;
    rt_tick_t last_status_sent_tick; // 最近一次STATUS成功提交SDK的时刻。

    /*
     * 使用静态工作区，避免在3072字节worker栈上
     * 再放一份包含8个日桶的完整运动快照。
     */
    motion_snapshot_t motion;
    time_snapshot_t time;
} ble_gatt_worker_context_t;

/*
 * 一次发送的独立副本。
 * SDK调用期间不引用共享缓存。
 */
typedef struct
{
    uint32_t conn_epoch;
    uint8_t conn_idx;
    uint32_t revision;
#ifdef WATCH_BLE_HEALTH_ENABLED
    health_key_t health_key; // 调用 SDK 前复制，回执只可结算此身份。
#endif

    uint16_t length;
    uint8_t data[BLE_PROTOCOL_MAX_FRAME_BYTES];
} ble_gatt_tx_ticket_t;

#ifdef WATCH_BLE_HEALTH_ENABLED
typedef struct
{
    watch_ble_health_tx_terminal_t records[BLE_HEALTH_TX_HISTORY_CAPACITY]; // 环形归档。
    unsigned int next;  // 下一笔终态的写入位置。
    unsigned int count; // 仍可按身份查找的记录数。
    uint32_t overwrites; // 容量覆盖累计数，饱和后保持上限。
} ble_health_tx_history_t;
#endif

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

    ble_gatt_shared_t gatt;      // 当前连接的缓存、订阅和待发送状态。
    ble_gatt_stats_t gatt_stats; // 本次启动累计的GATT诊断。
#ifdef WATCH_BLE_HEALTH_ENABLED
    uint32_t health_tx_next_id; // 本次启动的 TX 编号进度，断连时不清零。
    ble_health_tx_history_t health_tx_history[BLE_GATT_TX_COUNT]; // 连同旧代际终态跨断连保留。
#endif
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

/* 仅由ble_worker访问。第三批另设受保护的GATT读取副本。 */
static ble_command_context_t g_ble_command; // worker独占的命令状态实例；静态初始化为0，不供SDK回调或Shell直接并发读取。
/*
 * BLE worker独占的GATT工作区。
 * 保存时间/运动快照，以及采样、重试和通知限频状态。
 * 静态初始化为0；SDK回调不访问该对象。
 */
static ble_gatt_worker_context_t g_ble_gatt_worker;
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

static bool ble_command_is_current(const ble_command_key_t *key);   //检查命令是否仍属于可执行业务的当前连接
static void ble_command_sync_session(void);                         //根据实时连接事实更新V1业务会话
static void ble_command_finish(const ble_command_key_t *key,ble_protocol_result_code_t code,
                               uint32_t calendar_generation);       //记录一条逻辑命令的终态
static rt_err_t ble_command_process_fragment(const watch_ble_write_result_t *record);   //消费一份已经由SDK回调复制进队列的命令分片
static void ble_command_dispatch(const ble_command_assembly_t *assembly);   //把完整V1命令提交给时间服务或通知服务
static void ble_command_poll_backend(rt_tick_t now);                        //查询已经受理的下游请求，推进一次逻辑终态
static void ble_command_step(rt_tick_t now);                                //推进连接清理、重组超时和下游结果观察

static rt_tick_t ble_gatt_ms_to_ticks(uint32_t milliseconds);               //将正数毫秒预算转换为至少1tick
static uint32_t ble_gatt_next_revision(uint32_t revision);                  //推进非0版本号
static int ble_gatt_channel_from_kind(watch_ble_gatt_value_t kind);         //将公开GATT类别映射到内部缓存通道

static bool ble_gatt_current_locked(uint8_t conn_idx);                      //判断共享GATT状态是否属于当前可用连接
#ifdef WATCH_BLE_HEALTH_ENABLED
static void ble_health_tx_begin_locked(ble_gatt_tx_channel_t id, rt_tick_t now);
static void ble_health_tx_end_locked(ble_gatt_tx_channel_t id, health_key_t expected,
                                     watch_ble_health_tx_end_t reason, rt_tick_t now);
static void ble_health_tx_close_locked(watch_ble_health_tx_end_t reason);
#endif
static void ble_gatt_reset_locked(uint32_t epoch, uint8_t conn_idx);        //建立新连接GATT初值，或关闭旧连接GATT状态
static void ble_gatt_make_status_stale(uint8_t *frame);                     //把状态帧降级为“时间和运动均不可用/陈旧”

static rt_err_t ble_gatt_build_status(uint8_t out[BLE_PROTOCOL_STATUS_BYTES]);//读取时间、运动副本并编码一份STATUS

static void ble_gatt_refresh_status(rt_tick_t now);
static void ble_gatt_notify_one(ble_gatt_tx_channel_t channel,rt_tick_t now);//有限尝试提交一个通道的通知
static void ble_gatt_step(rt_tick_t now);                                   //推进GATT采样和有限通知发送

// 仅由worker调用：把当前连接的配置状态编码成一份app快照
static void ble_gatt_make_config_status_unavailable(uint8_t *out);          //生成固定 20 B 的配置状态不可用帧
static void ble_gatt_refresh_config_status(rt_tick_t now);                  //从 app 采样配置状态，并发布到采样所属连接的只读缓存
static uint16_t ble_gatt_copy_config_status(uint8_t conn_idx,uint8_t *out,
                                            size_t capacity);               //向 SDK GET 调用方复制当前连接的配置状态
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
        * 新连接建立自己的GATT状态：
        * 清除旧订阅和待发送数据；
        * RESULT初始化为NO_RESULT；
        * STATUS初始化为暂不可用。
        */
#ifdef WATCH_BLE_HEALTH_ENABLED
        /* 清理前封存仍存在的旧等待。正常断连已归档时，此处没有待办。 */
        ble_health_tx_close_locked(WATCH_BLE_HEALTH_TX_LINK_LOST);
#endif
        ble_gatt_reset_locked(g_ble.facts.conn_epoch,g_ble.facts.conn_idx);
#ifdef RT_USING_FINSH
        (void)ble_task7_trace_emit((watch_ble_trace_event_t){
            .kind = WATCH_T7_FACT_UP, .conn_idx = event->conn_idx,
            .epoch = g_ble.facts.conn_epoch
        });
#endif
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
            * 当前连接已经断开：
            * 撤销订阅、读取缓存归属和待发送状态。
            * 不删除命令pending，由worker继续观察下游结果。
            */
#ifdef WATCH_BLE_HEALTH_ENABLED
            /* 发送取消使用 GATT 槽保存的原代际，RX 仍由 worker 确认终态。 */
            ble_health_tx_close_locked(WATCH_BLE_HEALTH_TX_LINK_LOST);
#endif
            ble_gatt_reset_locked(0U, WATCH_BLE_INVALID_CONN_IDX);
#ifdef RT_USING_FINSH
            (void)ble_task7_trace_emit((watch_ble_trace_event_t){
                .kind = WATCH_T7_FACT_DOWN, .conn_idx = event->conn_idx,
                .epoch = g_ble.facts.conn_epoch, .value = event->reason
            });
#endif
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
        /*
        * 新增：故障下关闭项目GATT状态。
        * 即使accept_writes原本已经为0，也执行清理。
        */
#ifdef WATCH_BLE_HEALTH_ENABLED
        ble_health_tx_close_locked(WATCH_BLE_HEALTH_TX_FAULT);
#endif
        ble_gatt_reset_locked(0U,WATCH_BLE_INVALID_CONN_IDX);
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
    * 只受理明确支持的写入目标。
    * input为空时，||短路求值保证不会继续访问其字段。
    *
    * COMMAND必须包含8字节片头和至少1字节数据。
    * PROBE继续接受1～20字节。
    *
    * input为空时，||短路求值保证不会继续解引用。
    */
    if (request_id == RT_NULL ||
        input == RT_NULL ||
        input->attribute_valid == 0U ||
        (input->target != WATCH_BLE_WRITE_TARGET_PROBE &&
        input->target != WATCH_BLE_WRITE_TARGET_COMMAND) ||
        input->offset != 0U ||
        input->length == 0U ||
        input->length > WATCH_BLE_PROBE_MAX_LEN ||
        (input->target == WATCH_BLE_WRITE_TARGET_COMMAND &&
        input->length <= BLE_PROTOCOL_FRAGMENT_HEADER_BYTES) ||
        input->data == RT_NULL)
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
    // 与载荷、连接代际一起提交，出队后仍能识别原写入目标。
    new_result.target = input->target;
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

/*
 * 简介：保存当前连接的通知订阅状态，并提醒worker。
 * 输入：kind只能是RESULT_CCCD或STATUS_CCCD；
 *       enabled为true表示开启通知，false表示关闭。
 * 返回值：成功RT_EOK；参数非法-RT_EINVAL；
 *         当前连接或服务不可用时返回-RT_EBUSY。
 * 调用位置：SDK SET回调中的ble_port_set_cccd()。
 * 说明：不等待worker，不调用SDK发送接口。
 *       重复写入相同配置不重置发送预算。
 */
rt_err_t ble_service_set_subscription(uint8_t conn_idx,watch_ble_gatt_value_t kind, bool enabled)
{
    ble_gatt_channel_state_t *channel;
    rt_base_t level;
    int index;
    bool changed = false;

    // 这里只接受订阅配置类别，不接受RESULT或STATUS值类别。
    if (kind != WATCH_BLE_GATT_RESULT_CCCD && kind != WATCH_BLE_GATT_STATUS_CCCD)
    {
        return -RT_EINVAL;
    }

    index = ble_gatt_channel_from_kind(kind);

    // 防御性检查，数组访问前保证下标有效。
    if (index < 0 || (uint32_t)index >= (uint32_t)BLE_GATT_TX_COUNT)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    /*
     * 使用实时连接事实和GATT归属检查。
     * 不能仅根据可能滞后的published.connected判断。
     */
    if (!ble_gatt_current_locked(conn_idx))
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    channel = &g_ble.gatt.channel[index];

    if (channel->subscribed != enabled)
    {
        channel->subscribed = enabled;

        /*
         * 订阅变化也推进版本。
         * 防止之前一次SDK发送返回后，误清新订阅产生的pending。
         */
        channel->revision =ble_gatt_next_revision(channel->revision);

        if (!enabled)
        {
            /*
             * 关闭通知：取消项目侧尚未提交的发送等待。
             * 保留读取缓存，手机仍可主动READ。
             */
#ifdef WATCH_BLE_HEALTH_ENABLED
            ble_health_tx_end_locked((ble_gatt_tx_channel_t)index, channel->health_tx.key,
                                     WATCH_BLE_HEALTH_TX_CCCD_OFF, rt_tick_get());
#endif
            channel->pending = false;
        }
        else if (index == BLE_GATT_TX_RESULT)
        {
            /*
             * 开启结果通知：
             * 只有缓存中存在真实命令终态才安排发送。
             * NO_RESULT占位仅供读取，不主动通知。
             */
            channel->pending = channel->cache_ready && g_ble.gatt.result_has_terminal;
        }
        else
        {
            /*
             * 开启状态通知：
             * 有合法缓存即可安排发送。
             * worker发送前还会执行刷新和新鲜度检查。
             */
            channel->pending = channel->cache_ready;
        }

        if (channel->pending)
        {
            // 在实际建立发送等待时记录新的单调tick。
            channel->pending_since = rt_tick_get();
#ifdef WATCH_BLE_HEALTH_ENABLED
            ble_health_tx_begin_locked((ble_gatt_tx_channel_t)index, channel->pending_since);
#endif
        }
        else
        {
            // 没有活动发送等待，不保留旧起点。
            channel->pending_since = 0U;
        }

        g_ble.gatt_stats.subscription_changes++;
        changed = true;
    }

    rt_hw_interrupt_enable(level);

    /*
     * 事实已经保存，再提醒worker处理。
     * 即使唤醒失败，也不能把已保存配置报告成“未受理”；
     * worker还有周期兜底检查。
     */
    if (changed)
    {
        ble_wake_worker(RT_TRUE);
    }

    return RT_EOK;
}

/*
 * 简介：复制当前连接可读取的GATT值，复制给 SDK GET 回调。
 * 输入：conn_idx为SDK连接索引，kind指定读取类别；
 *       out为调用者独立持有的输出缓冲，capacity为可写容量。
 * 返回值：成功返回2、16或20；参数、连接或缓存不可用时返回0。
 * 调用位置：SDK GET适配回调ble_port_get_cb()。
 * 说明：共享数据在同一次短临界区内复制。
 *       STATUS过期时只降级输出副本，不修改共享缓存。
 *       不等待worker，不访问SDK或下游服务。
 */
uint16_t ble_service_copy_gatt_value( uint8_t conn_idx,watch_ble_gatt_value_t kind, uint8_t *out, size_t capacity)
{
    ble_gatt_channel_state_t *channel;
    rt_base_t level;

    rt_tick_t sample_tick = 0U;
    rt_tick_t now;
    rt_tick_t stale_ticks;

    bool sampled = false;
    bool is_cccd;

    uint16_t required;
    int index;

    if (out == RT_NULL)
    {
        return 0U;
    }

    if (kind == WATCH_BLE_GATT_CONFIG_STATUS)
    {
        return ble_gatt_copy_config_status(conn_idx, out, capacity);
    }

    index = ble_gatt_channel_from_kind(kind);

    // 数组访问之前完成下标检查。
    if (index < 0 ||
        (uint32_t)index >= (uint32_t)BLE_GATT_TX_COUNT)
    {
        return 0U;
    }

    is_cccd = kind == WATCH_BLE_GATT_RESULT_CCCD ||
              kind == WATCH_BLE_GATT_STATUS_CCCD;

    required = is_cccd? 2U
                : ((index == BLE_GATT_TX_RESULT)
                    ? BLE_PROTOCOL_RESULT_BYTES
                    : BLE_PROTOCOL_STATUS_BYTES);

    if (capacity < required)
    {
        return 0U;
    }

    level = rt_hw_interrupt_disable();

    /*
     * 检查实时连接、服务准入和GATT连接代际。
     * 不读取可能滞后的published来判断连接是否可用。
     */
    if (!ble_gatt_current_locked(conn_idx))
    {
        rt_hw_interrupt_enable(level);
        return 0U;
    }

    channel = &g_ble.gatt.channel[index];

    if (is_cccd)
    {
        /*
         * CCCD配置按小端输出：
         * 00 00：关闭通知；
         * 01 00：开启通知。
         *
         * CCCD读取不依赖业务缓存是否已经采样。
         */
        out[0] = channel->subscribed ? 1U : 0U;
        out[1] = 0U;
    }
    else
    {
        /*
         * 只返回完整固定长度缓存。
         * NO_RESULT也是合法的16字节RESULT缓存。
         */
        if (!channel->cache_ready ||
            channel->length != required)
        {
            rt_hw_interrupt_enable(level);
            return 0U;
        }

        memcpy(out, channel->data, required);

        if (kind == WATCH_BLE_GATT_STATUS)
        {
            /*
             * 帧数据与采样信息必须来自同一个保护窗口，
             * 防止把旧帧与新采样时间拼在一起。
             */
            sampled = g_ble.gatt.status_sampled;
            sample_tick = g_ble.gatt.status_sample_tick;
        }
    }

    rt_hw_interrupt_enable(level);

    /*
     * 只对STATUS特征值检查缓存年龄。
     * 不能仅根据index判断，否则STATUS_CCCD也可能进入此路径。
     */
    if (kind == WATCH_BLE_GATT_STATUS)
    {
        now = rt_tick_get();

        stale_ticks = ble_gatt_ms_to_ticks( BLE_GATT_STATUS_STALE_MS);

        /*
         * 使用无符号经过时间判断。
         * sample_tick为0也可能是合法时刻，因此用sampled
         * 区分“尚未采样”，不把tick==0直接判为无效。
         */
        if (!sampled || (rt_tick_t)(now - sample_tick) >= stale_ticks)
        {
            /*
             * 输出仍是一份完整20字节协议帧：
             * 清除数值有效位，设置时间和运动陈旧标志，
             * 所有数值字段填0。
             *
             * 仅修改调用者副本，不修改共享缓存及pending。
             */
            ble_gatt_make_status_stale(out);
        }
    }

    return required;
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
         * 每轮都推进命令状态，不放入RX非空或未暂停条件中。
         */
        ble_command_step(rt_tick_get());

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
        // 先同步消费期间到达的连接、断连和故障事实。
        ble_apply_facts();
        /*
         * 观察下游结果，并检查命令组装超时。
         * 本轮刚提交的时间或通知请求可能已经完成；
         * 尚未完成则保留pending，后续循环继续观察。
         */
        ble_command_step(rt_tick_get());

        /*
         * 同步GATT连接代际，刷新STATUS缓存，
         * 并有限尝试发送RESULT和STATUS。
         *
         * RX为空或测试暂停消费时也执行。
         */
        ble_gatt_step(rt_tick_get());

        // 发布本轮BLE业务快照。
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
    watch_ble_stage_t process_stage; // 本次写入对应的业务处理阶段。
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
    process_stage =(record.target == WATCH_BLE_WRITE_TARGET_COMMAND)
                    ? WATCH_BLE_STAGE_COMMAND_PROCESS
                    : WATCH_BLE_STAGE_PROBE_PROCESS;
    memset(&record.error, 0, sizeof(record.error));

    if (record.length == 0U || record.length > sizeof(record.data))
    {
        // 防御性范围检查，避免后续读取超出本地数据副本。
        process_error = -RT_EINVAL;
    }
    else
    {
        switch (record.target)
        {
        case WATCH_BLE_WRITE_TARGET_PROBE:
            /*
            * 沿用任务05行为：
            * 合法有界载荷已被业务接收，不解析为产品命令。
            */
            process_error = RT_EOK;
            break;

        case WATCH_BLE_WRITE_TARGET_COMMAND:
            /*
            * 函数入口会再次检查会话和组装超时。
            * 返回值仅表示本片的处理结果。
            */
            process_error = ble_command_process_fragment(&record);
            break;

        default:
            // 不支持的目标只归档为本条记录失败。
            process_error = -RT_EINVAL;
            break;
        }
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
        record.error.stage = process_stage;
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
        record.error.stage = process_stage;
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
    // 故障下撤销项目GATT缓存归属、订阅和待发送状态。
#ifdef WATCH_BLE_HEALTH_ENABLED
    ble_health_tx_close_locked(WATCH_BLE_HEALTH_TX_FAULT);
#endif
    ble_gatt_reset_locked(0U, WATCH_BLE_INVALID_CONN_IDX);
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

/*
 * 简介：检查命令是否仍属于可执行业务的当前连接。
 * 输入：key为非空的命令归属值。
 * 返回值：连接有效且索引、代际匹配时返回true。
 * 说明：仅ble_work调用。在短临界区内读取实时事实，
 *       退出临界区后才可调用下游服务。
 */
static bool ble_command_is_current(const ble_command_key_t *key)
{
    bool current;
    rt_base_t level = rt_hw_interrupt_disable();

    current = (g_ble.accept_writes != 0U) &&
              (g_ble.facts.fault == 0U) &&
              (g_ble.facts.connected != 0U) &&
              (g_ble.facts.conn_idx == key->conn_idx) &&
              (g_ble.facts.conn_epoch == key->conn_epoch);

    rt_hw_interrupt_enable(level);
    return current;
}

/*
 * 简介：根据实时连接事实更新V1业务会话。
 * 输入：无。
 * 返回值：无。
 * 说明：仅ble_work调用。
 *       短临界区内读取连接事实，退出后维护worker独占状态。
 *       连接不可用时会话代际为0。
 *       会话变化时清理重组、去重及最近终态；
 *       保留pending及其原始归属，继续观察下游结果或等待超时。
 */
static void ble_command_sync_session(void)
{
    uint32_t active_epoch = 0U;
    rt_base_t level;

    /*
     * 只在同一个保护窗口内判断连接是否可用于业务。
     * 不使用可能尚未更新的published快照代替实时事实。
     */
    level = rt_hw_interrupt_disable();

    if (g_ble.accept_writes != 0U &&
        g_ble.facts.fault == 0U &&
        g_ble.facts.connected != 0U &&
        g_ble.facts.conn_idx != WATCH_BLE_INVALID_CONN_IDX &&
        g_ble.facts.conn_epoch != 0U)
    {
        active_epoch = g_ble.facts.conn_epoch;
    }

    rt_hw_interrupt_enable(level);

    /*
     * 同一会话继续运行时，不清理正在组装的数据，
     * 也不重置最高请求ID和最近终态。
     */
    if (g_ble_command.session_epoch == active_epoch)
    {
        return;
    }

    /*
     * 以下状态仅由ble_work访问，可以在临界区外清理。
     * 未完成组装不能跨连接继续使用。
     */
    memset(&g_ble_command.assembly,0,sizeof(g_ble_command.assembly));

    // 新会话使用独立的客户端请求ID序列。
    g_ble_command.highest_request_id = 0U;

    // 旧会话结果不能作为新会话的最近终态。
    g_ble_command.latest_valid = false;

    memset(&g_ble_command.latest, 0, sizeof(g_ble_command.latest));

    /*
     * 不清理pending：
     * 下游操作可能仍在执行，其key必须保持原conn_epoch、
     * conn_idx及request_id，以便识别迟到结果。
     */

    // 对应状态清理完成后，提交新的业务会话代际。
    g_ble_command.session_epoch = active_epoch;
}

/*
 * 简介：记录一条逻辑命令的终态。
 * 输入：key为非空命令归属，request_id和conn_epoch必须非0；
 *       code为实际终态，不允许NO_RESULT；
 *       calendar_generation仅在校时成功时使用。
 * 返回值：无。
 * 说明：仅ble_work调用，调用者保证每个逻辑终态只提交一次。
 *       最终归属核对与latest提交在同一短临界区完成。
 *       失配终态只记本地统计，不覆盖当前会话结果。
 *       不清理assembly/pending，不发送BLE，不等待下游。
 */
static void ble_command_finish(const ble_command_key_t *key, ble_protocol_result_code_t code, uint32_t calendar_generation)
{
    ble_protocol_result_t completed = {0};
    uint8_t encoded[BLE_PROTOCOL_RESULT_BYTES];
    ble_protocol_codec_result_t encode_result;
    rt_base_t level;
    bool current;

    /*
     * 无有效请求归属时，不能构造逻辑命令终态。
     * NO_RESULT用于“暂无结果”缓存，不属于命令完成。
     */
    if (key == NULL || key->request_id == 0U ||
        key->conn_epoch == 0U || key->conn_idx == WATCH_BLE_INVALID_CONN_IDX ||
        code == BLE_PROTOCOL_RESULT_NO_RESULT)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] invalid_finish_arg\n");
        return;
    }

    completed.request_id = key->request_id;
    completed.command = key->command;
    completed.code = code;
    completed.conn_epoch = key->conn_epoch;

    if (key->command == BLE_PROTOCOL_CMD_SET_UTC && code == BLE_PROTOCOL_RESULT_TIME_OK)
    {
        completed.calendar_generation = calendar_generation;
    }

    /*
     * 检查结果码及命令组合是否合法。
     * 使用局部缓冲，不更新GATT缓存，也不执行发送。
     */
    encode_result = ble_protocol_encode_result(&completed, encoded, sizeof(encoded));

    if (encode_result != BLE_PROTOCOL_CODEC_OK)
    {
        rt_kprintf( "[BLE][COMMAND][INTERNAL] invalid_result codec=%u\n",
                     (unsigned int)encode_result);
        return;
    }

    // 逻辑终态与是否仍可交给当前连接分别统计。
    g_ble_command.terminal_count++;

        /*
    * 在同一个保护窗口完成：
    * 1. 最终连接归属检查；
    * 2. 内部latest发布；
    * 3. GATT RESULT缓存及发送状态发布。
    */
    level = rt_hw_interrupt_disable();

    current =
        (g_ble_command.session_epoch == completed.conn_epoch) &&
        (g_ble.accept_writes != 0U) &&
        (g_ble.facts.fault == 0U) &&
        (g_ble.facts.connected != 0U) &&
        (g_ble.facts.conn_idx == key->conn_idx) &&
        (g_ble.facts.conn_epoch == completed.conn_epoch) &&
        ble_gatt_current_locked(key->conn_idx);

    if (current)
    {
        ble_gatt_channel_state_t *channel = &g_ble.gatt.channel[BLE_GATT_TX_RESULT];

        // 保留内部逻辑结果。
        g_ble_command.latest = completed;
        g_ble_command.latest_valid = true;

        /*
        * encoded已在临界区外完成编码。
        * 这里只复制固定16字节，不再编码或调用SDK。
        */
#ifdef WATCH_BLE_HEALTH_ENABLED
        /* 若旧 RESULT 仍在等待，先按原身份归档替换，再接新缓存。 */
        ble_health_tx_end_locked(BLE_GATT_TX_RESULT, channel->health_tx.key,
                                 WATCH_BLE_HEALTH_TX_SUPERSEDED, rt_tick_get());
#endif
        memcpy(channel->data,encoded,sizeof(encoded));

        channel->length = BLE_PROTOCOL_RESULT_BYTES;
        channel->cache_ready = true;

        /*
        * 推进版本，防止较早一次发送的返回值
        * 清除本次新结果产生的pending。
        */
        channel->revision =ble_gatt_next_revision(channel->revision);

        // 从NO_RESULT占位切换为真实逻辑命令终态。
        g_ble.gatt.result_has_terminal = true;

        /*
        * 未订阅也更新读取缓存。
        * 已订阅时，交给worker后续尝试发送。
        */
        channel->pending = channel->subscribed;

        channel->pending_since = channel->pending? rt_tick_get(): 0U;
#ifdef WATCH_BLE_HEALTH_ENABLED
        if (channel->pending)
        {
            ble_health_tx_begin_locked(BLE_GATT_TX_RESULT, channel->pending_since);
        }
#endif
    }

    rt_hw_interrupt_enable(level);

    if (!current)
    {
        /*
         * 旧连接或业务不可用状态下的终态仍然存在，
         * 但不能作为当前连接的结果发布。
         */
        g_ble_command.terminal_stale_count++;
    }

    /*
     * 不在这里清理assembly或pending。
     * 调用者完成本次终态处理后，回收自己对应的槽。
     */
}

/*
 * 简介：消费一份已经由SDK回调复制进队列的命令分片。
 * 输入：record为本次出队副本，仅在本次调用内借用。
 * 返回值：正常接纳本片或识别到最近一片的完全相同重传时返回RT_EOK；
 *         分片非法、过期或存在冲突时返回对应负错误码。
 * 说明：仅ble_work调用，不调用阻塞SDK接口，不持有BLE临界区。
 *       单片接纳成功不等于整条命令执行成功。
 */
static rt_err_t ble_command_process_fragment(const watch_ble_write_result_t *record)
{
    ble_protocol_fragment_t fragment;
    ble_protocol_codec_result_t decode_result;
    ble_protocol_result_code_t reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;

    ble_command_assembly_t *assembly = &g_ble_command.assembly;
    ble_command_key_t key = {0};
    rt_tick_t now;

    /*
     * 先保护本地记录的读取范围。
     * record->request_id是单片记录ID，不能拿来当V1逻辑命令ID。
     */
    if (record == NULL ||
        record->length == 0U ||
        record->length > sizeof(record->data) ||
        record->conn_epoch == 0U ||
        record->conn_idx == WATCH_BLE_INVALID_CONN_IDX)
    {
        return -RT_EINVAL;
    }

    /*
     * 先同步会话、清理到期组装，并观察已有下游请求。
     * 防止一份迟到分片把已经超时的组装继续接活。
     */
    ble_command_step(rt_tick_get());

    key.conn_epoch = record->conn_epoch;
    key.conn_idx = record->conn_idx;

    /*
     * 这里只借助key中的连接信息检查实时连接。
     * 旧连接遗留记录不得推进当前会话的最高请求ID，
     * 也不得清理新连接的组装或覆盖新连接的结果。
     */
    if (g_ble_command.session_epoch != key.conn_epoch || !ble_command_is_current(&key))
    {
        return -RT_EBUSY;
    }

    decode_result = ble_protocol_decode_fragment(record->data, record->length, &fragment);

    /*
     * 没有完整片头，或ID为保留值0时，无法形成可靠的命令归属。
     * 只让本次单片记录失败，不随意终止其它正在组装的命令。
     */
    if (!fragment.header_present || fragment.request_id == 0U)
    {
        return -RT_EINVAL;
    }

    key.command = fragment.command;
    key.request_id = fragment.request_id;

    /*
     * 下游槽尚未释放时，不接管另一条命令。
     * 包括断连后仍在观察的旧下游请求。
     *
     * 这里不调用finish(BUSY)，避免冲突输入覆盖原请求的结果。
     */
    if (g_ble_command.pending.active)
    {
        // 在途下游请求尚未结束，本片因占用冲突被拒绝。
        g_ble_command.conflict_fragment_count++;
        return -RT_EBUSY;
    }

    if (assembly->active)
    {
        /*
         * 另一条逻辑ID不能插入当前组装。
         * 较旧ID属于重复/过期输入；较新ID属于并发冲突。
         * 两者均不修改当前组装，也不推进最高请求ID。
         */
        if (fragment.request_id != assembly->key.request_id)
        {
            if (fragment.request_id <=g_ble_command.highest_request_id)
            {
                // 另一条已使用或过期的ID，不影响当前组装。
                g_ble_command.old_request_id_count++;
                return -RT_EINVAL;
            }
            // 较新ID插入当前组装，属于并发冲突，不属于旧ID。
            g_ble_command.conflict_fragment_count++;
            return -RT_EBUSY;
        }

        /*
         * 同一个逻辑ID必须保持全部组装身份字段一致。
         * 字段变化表示该次组装已经不可靠，应结束原命令。
         *
         * 此处只读取解码器保留的片头字段，
         * 尚未访问fragment.data。
         */
        if (key.conn_epoch != assembly->key.conn_epoch ||
            key.conn_idx != assembly->key.conn_idx ||
            fragment.version != assembly->version ||
            fragment.command != assembly->key.command ||
            fragment.total_length != assembly->total_length)
        {
            reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
            goto reject_assembly;
        }
    }
    else
    {
        /*
        * 先拒绝已经使用或过期的ID。
        * 不能让旧ID重新执行业务，也不覆盖最近终态。
        */
        if (fragment.request_id <=g_ble_command.highest_request_id)
        {
            g_ble_command.old_request_id_count++;
            return -RT_EINVAL;
        }

        /*
        * 再检查原RESULT是否仍占用发送槽。
        * 检查发生在接管新ID之前。
        */
        {
            rt_base_t level;
            bool result_busy;

            level = rt_hw_interrupt_disable();

            /*
            * 前面的连接检查之后仍可能发生断连、重连。
            * 在读取发送占用时，再确认记录所属代际。
            */
            if (!ble_gatt_current_locked(record->conn_idx) ||
                g_ble.gatt.conn_epoch != record->conn_epoch)
            {
                rt_hw_interrupt_enable(level);
                return -RT_EBUSY;
            }

            result_busy =g_ble.gatt.channel[BLE_GATT_TX_RESULT].pending;

            rt_hw_interrupt_enable(level);

            if (result_busy)
            {
                /*
                * 保留原RESULT。
                * 不调用finish、不推进最高ID、不建立新组装。
                */
                g_ble_command.conflict_fragment_count++;
                return -RT_EBUSY;
            }
        }

        /*
        * 所有接管门禁通过后，才正式使用这个新ID。
        */
        g_ble_command.highest_request_id = fragment.request_id;

        memset(assembly, 0, sizeof(*assembly));

        assembly->active = true;
        assembly->key = key;
        assembly->version = fragment.version;
        assembly->total_length = fragment.total_length;

        now = rt_tick_get();
        assembly->started_tick = now;
        assembly->last_append_tick = now;
    }

    /*
     * 只有解码成功后才能使用fragment.data和data_length。
     * 有可靠ID的协议错误，结束当前这条逻辑命令。
     */
    if (decode_result != BLE_PROTOCOL_CODEC_OK)
    {
        switch (decode_result)
        {
        case BLE_PROTOCOL_CODEC_BAD_VERSION:
            reject_code = BLE_PROTOCOL_RESULT_BAD_VERSION;
            break;

        case BLE_PROTOCOL_CODEC_BAD_COMMAND:
            reject_code = BLE_PROTOCOL_RESULT_BAD_COMMAND;
            break;

        case BLE_PROTOCOL_CODEC_BAD_FRAGMENT:
            reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
            break;

        case BLE_PROTOCOL_CODEC_BAD_LENGTH:
        default:
            reject_code = BLE_PROTOCOL_RESULT_BAD_LENGTH;
            break;
        }

        goto reject_assembly;
    }

    /*
     * 只允许“最近一次成功追加的分片”完全相同地重传。
     *
     * offset、长度和内容必须全部相同。
     * 不更新last_append_tick，防止反复重传无限延长组装寿命。
     */
    if (assembly->last_length != 0U && fragment.offset == assembly->last_offset &&
        fragment.data_length == (size_t)assembly->last_length)
    {
        if (memcmp(&assembly->payload[assembly->last_offset],
                    fragment.data,
                    fragment.data_length) == 0)
        {
            g_ble_command.duplicate_fragment_count++;
            return RT_EOK;
        }
        //位置、长度相同，内容却不同
        //说明同一位置出现了两份不同的数据。当前规则会结束本次组装，避免静默覆盖后得到错误命令
        reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
        goto reject_assembly;
    }

    /*
     * 必须从已收位置继续追加：
     * - 新组装received_length为0，因此首片必须offset=0；
     * - 跳片、重叠、非最近一片的重传均不接受。
     */
    if (fragment.offset != assembly->received_length)
    {
        reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
        goto reject_assembly;
    }

    /*
     * 解码器已经检查本片范围；这里再保护实际写入目标。
     * 先检查大小关系，再做减法，避免无符号下溢。
     */
    if (assembly->total_length > sizeof(assembly->payload) ||
        assembly->received_length > assembly->total_length)
    {
        reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
        goto reject_assembly;
    }

    if (fragment.data_length > (size_t)(assembly->total_length - assembly->received_length))
    {
        reject_code = BLE_PROTOCOL_RESULT_BAD_FRAGMENT;
        goto reject_assembly;
    }

    /*
     * 将临时分片视图复制到worker独占的组装缓冲。
     * 不保存record->data或fragment.data指针。
     */
    memcpy(&assembly->payload[assembly->received_length],
            fragment.data,
            fragment.data_length);

    assembly->last_offset = fragment.offset;
    assembly->last_length = (uint16_t)fragment.data_length;

    assembly->received_length = (uint16_t)((size_t)assembly->received_length +fragment.data_length);

    assembly->last_append_tick = rt_tick_get();

    /*
     * 尚未收齐时只保留组装，不能提前调用时间或通知服务。
     */
    if (assembly->received_length < assembly->total_length)
    {
        return RT_EOK;
    }

    /*
     * 完整命令只派发一次。
     * dispatch会再次检查连接，并同步拒绝或建立pending。
     *
     * 下游提交接口会复制所需数据，返回后即可释放组装缓冲。
     * 本片返回成功仅表示协议层已正常接管，业务终态另外查询。
     */
    ble_command_dispatch(assembly);

    memset(assembly, 0, sizeof(*assembly));
    return RT_EOK;

reject_assembly:
    /*
     * BAD_FRAGMENT统一在这里计一次。
     * 前面的对应goto分支不要再重复增加冲突计数。
     */
    if (reject_code == BLE_PROTOCOL_RESULT_BAD_FRAGMENT)
    {
        g_ble_command.conflict_fragment_count++;
    }
    /*
     * 先使用原组装key记录一次逻辑失败，再释放组装。
     * highest_request_id保留，防止同一ID重新执行。
     */
    ble_command_finish(&assembly->key, reject_code, 0U);

    memset(assembly, 0, sizeof(*assembly));
    return -RT_EINVAL;
}

/*
 * 简介：把完整V1命令提交给时间服务或通知服务。
 * 输入：assembly不可为空，应处于active且payload已完整收齐；
 *       输入及其中的文本只在本次调用期间借用。
 * 返回值：无。同步拒绝记录逻辑终态，受理成功建立pending。
 * 说明：仅ble_work调用，不持有BLE临界区，不等待下游执行。
 *       pending必须空闲，不能覆盖尚在观察的下游请求。
 *       本函数不清理assembly，由调用者在返回后回收。
 */
static void ble_command_dispatch(const ble_command_assembly_t *assembly)
{
    ble_command_key_t key;
    ble_protocol_command_t command;
    ble_protocol_codec_result_t decode_result;
    ble_protocol_result_code_t result_code;
    uint32_t backend_id = 0U;
    rt_err_t submit_result;

    if (assembly == NULL)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] dispatch_null\n");
        return;
    }

    // 保存原始归属，后续不能根据新连接重新构造key。
    key = assembly->key;

    if (key.request_id == 0U ||key.conn_epoch == 0U ||
        key.conn_idx == WATCH_BLE_INVALID_CONN_IDX)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] dispatch_bad_key\n");
        return;
    }

    /*
     * 正常的命令冲突应在process_fragment接管前拒绝。
     * 这里是防御检查：保留原pending及latest，不重复提交。
     */
    if (g_ble_command.pending.active)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] dispatch_pending_busy\n");
        return;
    }

    /*
     * 即使上游已检查，这里仍保证解码器接收的是完整、
     * 没有超过实际缓冲容量的payload。
     */
    if (!assembly->active || assembly->total_length == 0U ||
        assembly->total_length > sizeof(assembly->payload) ||
        assembly->received_length != assembly->total_length)
    {
        ble_command_finish(&key, BLE_PROTOCOL_RESULT_BAD_LENGTH, 0U);
        return;
    }

    decode_result = ble_protocol_decode_command(assembly->version, key.command, assembly->payload,
                                                assembly->received_length,&command);

    if (decode_result != BLE_PROTOCOL_CODEC_OK)
    {
        switch (decode_result)
        {
            case BLE_PROTOCOL_CODEC_BAD_VERSION:
                result_code = BLE_PROTOCOL_RESULT_BAD_VERSION;
                break;

            case BLE_PROTOCOL_CODEC_BAD_COMMAND:
                result_code = BLE_PROTOCOL_RESULT_BAD_COMMAND;
                break;

            case BLE_PROTOCOL_CODEC_BAD_LENGTH:
                result_code = BLE_PROTOCOL_RESULT_BAD_LENGTH;
                break;

            case BLE_PROTOCOL_CODEC_UTC_RANGE:
                result_code = BLE_PROTOCOL_RESULT_UTC_RANGE;
                break;

            default:
                /*
                * 正常输入检查已排除空指针等参数问题。
                * 意外返回表示内部处理异常，不伪装成文本非法。
                * SERVICE_FAILED在此表示本地处理确定失败，
                * 不表示已经尝试RTC写入或UI显示。
                */
                rt_kprintf( "[BLE][COMMAND][INTERNAL] decode_error=%u\n",
                            (unsigned int)decode_result);

                result_code = BLE_PROTOCOL_RESULT_SERVICE_FAILED;
                break;
        }

        ble_command_finish(&key, result_code, 0U);
        return;
    }

    /*
     * 读取旧assembly期间，SDK回调仍可能报告断连或重连。
     * 提交前重新检查实时归属，且要求命令会话已经同步。
     */
    if (g_ble_command.session_epoch != key.conn_epoch || !ble_command_is_current(&key))
    {
        /*
         * 不提交下游。
         * finish会识别归属失配，只记录本地终态统计，
         * 不覆盖新连接的latest。
         */
        ble_command_finish(&key, BLE_PROTOCOL_RESULT_BUSY,0U);
        return;
    }

    switch (command.command)
    {
        case BLE_PROTOCOL_CMD_SET_UTC:
            /*
            * 再按实际时间服务边界检查。
            * 当前与V1范围一致，防止以后两侧常量变化后误提交。
            */
            if (command.payload.utc_seconds < TIME_UTC_MIN_SECONDS ||
                command.payload.utc_seconds > TIME_UTC_MAX_SECONDS)
            {
                ble_command_finish(&key,BLE_PROTOCOL_RESULT_UTC_RANGE,0U);
                return;
            }

            submit_result = time_service_request_set_utc(command.payload.utc_seconds, TIME_SOURCE_BLE,
                &backend_id);
            break;

    case BLE_PROTOCOL_CMD_NOTICE:
            /*
            * 通知入口负责完整UTF-8和控制字符校验。
            * 接口返回前已经复制文本，不保留assembly中的指针。
            */
            submit_result = ui_notification_submit((const char *)command.payload.notice.title,
                                                    command.payload.notice.title_length,
                                                    (const char *)command.payload.notice.body,
                                                    command.payload.notice.body_length,
                                                    UI_EVENT_SOURCE_BLE,
                                                    &backend_id);
            break;

        default:
            // 防御处理：成功解码正常不会产生未知命令。
            ble_command_finish(&key,BLE_PROTOCOL_RESULT_BAD_COMMAND, 0U);
            return;
    }

    if (submit_result == RT_EOK && backend_id != 0U)
    {
        /*
         * 已受理后必须保留原key和本地ID。
         * 即使此时已经断连，也继续观察该下游操作，
         * 不能丢掉记录，更不能重新提交。
         */
        g_ble_command.pending.key = key;
        g_ble_command.pending.backend_id = backend_id;
        g_ble_command.pending.submitted_tick = rt_tick_get();

        // 所有字段准备完成后，再使槽有效。
        g_ble_command.pending.active = true;

        // 所有字段准备完成后，再使槽有效。
        g_ble_command.backend_accepted_count++;
        return;
    }

    /*
     * 两种情况违反下游ID契约：
     *   成功却没有有效ID；
     *   返回失败却给出了非0ID。
     * 无法可靠判断是否已经执行，不自动重试。
     */
    if (submit_result == RT_EOK || backend_id != 0U)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] submit=%d backend_id=%lu\n",
            (int)submit_result,
            (unsigned long)backend_id);

        ble_command_finish(&key, BLE_PROTOCOL_RESULT_OUTCOME_UNKNOWN, 0U);
        return;
    }

    /*
     * 当前通知入口中，长度和来源已经由本调用保证合法，
     * EINVAL对应剩余的文本校验拒绝。
     */
    if (command.command == BLE_PROTOCOL_CMD_NOTICE && submit_result == -RT_EINVAL)
    {
        result_code = BLE_PROTOCOL_RESULT_BAD_TEXT;
    }
    else
    {
        /*
         * 其余同步拒绝统一映射BUSY：
         * 包括槽忙、队列满或服务尚不可受理等情况。
         * 不将“未入队”报告成下游已经执行失败。
         */
        result_code = BLE_PROTOCOL_RESULT_BUSY;
    }

    ble_command_finish(&key, result_code, 0U);
}

/*
 * 简介：查询已经受理的下游请求，推进一次逻辑终态。
 * 输入：now为本轮参考单调tick。
 * 返回值：无。
 * 说明：仅ble_work调用，每轮最多查询当前pending对应的一条记录。
 *       已有明确终态时优先处理；仍未完成时重新采样tick判断超时。
 *       断连后继续观察原请求，不重投、不取消下游操作。
 *       先使用原key记录终态，再清理pending。
 */
static void ble_command_poll_backend(rt_tick_t now)
{
    ble_command_pending_t *pending = &g_ble_command.pending;
    time_request_result_t time_result;
    ui_notice_result_t notice_result;
    rt_err_t query_result;
    rt_tick_t wait_ticks;

    ble_protocol_result_code_t result_code = BLE_PROTOCOL_RESULT_OUTCOME_UNKNOWN;

    uint32_t calendar_generation = 0U;

    if (!pending->active)
    {
        return;
    }

    // 活动槽必须保存非0下游ID，否则无法可靠关联结果。
    if (pending->backend_id == 0U)
    {
        rt_kprintf("[BLE][COMMAND][INTERNAL] pending_backend_id_zero\n");
        goto completed;
    }

    switch (pending->key.command)
    {
        case BLE_PROTOCOL_CMD_SET_UTC:
            query_result = time_service_get_result(pending->backend_id,&time_result);

            if (query_result != RT_EOK)
            {
                /*
                * 查询不到或查询异常，不能据此断言RTC没有执行。
                * 保持默认OUTCOME_UNKNOWN。
                */
                rt_kprintf("[BLE][COMMAND][BACKEND] time_query id=%lu error=%d\n",
                            (unsigned long)pending->backend_id,
                            (int)query_result);
                goto completed;
            }

            /*
            * ID必须匹配，且必须是校时请求。
            * 不能把同一服务里的故障配置或trace结果当成校时结果。
            */
            if (time_result.request_id != pending->backend_id ||
                time_result.kind != TIME_REQUEST_SET_UTC)
            {
                rt_kprintf("[BLE][COMMAND][INTERNAL] time_result_mismatch\n");
                goto completed;
            }

            switch (time_result.state)
            {
            case TIME_RESULT_PENDING:
            case TIME_RESULT_RUNNING:
                // 仍未形成终态，稍后检查等待预算。
                break;

            case TIME_RESULT_OK:
                /*
                * 成功状态还应满足无错误且确实有读回值。
                * 不使用另一次当前时间快照代替本请求结果。
                */
                if (time_result.error == RT_EOK &&time_result.readback_available)
                {
                    result_code = BLE_PROTOCOL_RESULT_TIME_OK;
                    calendar_generation = time_result.calendar_generation;
                }
                else
                {
                    rt_kprintf("[BLE][COMMAND][INTERNAL] time_success_inconsistent\n");
                }
                goto completed;

            case TIME_RESULT_FAILED:
                // 下游明确报告执行失败，区别于结果丢失或等待超时。
                result_code = BLE_PROTOCOL_RESULT_SERVICE_FAILED;
                goto completed;

            default:
                rt_kprintf("[BLE][COMMAND][INTERNAL] time_state=%u\n",
                            (unsigned int)time_result.state);
                goto completed;
            }
            break;

        case BLE_PROTOCOL_CMD_NOTICE:
            query_result = ui_notification_get_result(pending->backend_id, &notice_result);

            if (query_result != RT_EOK)
            {
                // 记录可能不存在或已被淘汰，不能认定通知没有显示。
                rt_kprintf("[BLE][COMMAND][BACKEND] notice_query id=%lu error=%d\n",
                            (unsigned long)pending->backend_id,
                            (int)query_result);
                goto completed;
            }

            if (notice_result.request_id != pending->backend_id)
            {
                rt_kprintf( "[BLE][COMMAND][INTERNAL] notice_result_mismatch\n");
                goto completed;
            }

            switch (notice_result.outcome)
            {
            case UI_NOTICE_PENDING:
                // 等待UI处理，稍后检查等待预算。
                break;

            case UI_NOTICE_SHOWN:
            case UI_NOTICE_REPLACED:
            case UI_NOTICE_MERGED:
                if (notice_result.error != RT_EOK)
                {
                    // 成功outcome与错误码矛盾，不冒充正常成功。
                    rt_kprintf(
                        "[BLE][COMMAND][INTERNAL] notice_success_inconsistent\n");
                    goto completed;
                }

                if (notice_result.outcome == UI_NOTICE_SHOWN)
                {
                    result_code = BLE_PROTOCOL_RESULT_NOTICE_SHOWN;
                }
                else if (notice_result.outcome == UI_NOTICE_REPLACED)
                {
                    result_code = BLE_PROTOCOL_RESULT_NOTICE_REPLACED;
                }
                else
                {
                    result_code = BLE_PROTOCOL_RESULT_NOTICE_MERGED;
                }
                goto completed;

            case UI_NOTICE_REJECTED:
                /*
                * 请求已被提交入口受理，但UI执行阶段明确拒绝。
                * 这里映射SERVICE_FAILED，不是提交前的队列忙。
                */
                result_code = BLE_PROTOCOL_RESULT_SERVICE_FAILED;
                goto completed;

            default:
                rt_kprintf( "[BLE][COMMAND][INTERNAL] notice_outcome=%u\n",
                            (unsigned int)notice_result.outcome);
                goto completed;
            }
            break;

        default:
            // 正常dispatch不会为未知命令建立pending。
            rt_kprintf("[BLE][COMMAND][INTERNAL] pending_command=0x%02X\n",
                        (unsigned int)pending->key.command);
            goto completed;
    }

    /*
     * 只有确认下游仍在等待或执行时，才到达这里。
     * 防止低tick频率下换算为0，导致立即超时。
     */
    wait_ticks = rt_tick_from_millisecond((rt_int32_t)BLE_COMMAND_BACKEND_WAIT_MS);

    if (wait_ticks == 0U)
    {
        wait_ticks = 1U;
    }

    /*
     * 调用者传入的now可能早于本轮新建pending的时刻。
     * 在此重新采样，避免无符号减法把旧参考tick误判为巨大超时。
     */
    now = rt_tick_get();

    if ((rt_tick_t)(now - pending->submitted_tick) < wait_ticks)
    {
        // 尚未到期，完整保留pending，下轮继续查询。
        return;
    }

    rt_kprintf("[BLE][COMMAND][BACKEND] timeout id=%lu elapsed_ticks=%lu\n",
                (unsigned long)pending->backend_id,
                (unsigned long)(rt_tick_t)(now - pending->submitted_tick));

    // 超时仍无终态，保持默认OUTCOME_UNKNOWN。

completed:
    /*
     * 必须先使用原key记录结果，再清槽。
     * finish负责阻止旧连接结果覆盖新连接latest。
     */
    ble_command_finish(&pending->key,result_code,calendar_generation);
    memset(pending, 0, sizeof(*pending));
}

/*
 * 简介：推进连接清理、重组超时和下游结果观察。
 * 输入：now为本轮单调tick参考值，检查前重新采样。
 * 返回值：无。
 * 说明：仅BLE worker调用，不得持有BLE临界区。
 *       RX空闲或测试暂停消费时仍需周期执行。
 */
static void ble_command_step(rt_tick_t now)
{
    ble_command_assembly_t *assembly = &g_ble_command.assembly;
    rt_tick_t idle_timeout_ticks;
    rt_tick_t total_timeout_ticks;

    /*
     * 先处理断连或连接代际变化。
     * 清理旧组装，但保留已经提交给下游的pending，
     * 继续观察其实际执行结果。
     */
    ble_command_sync_session();

    // 将毫秒预算转换为当前RT-Thread配置下的tick数。
    idle_timeout_ticks = rt_tick_from_millisecond(BLE_COMMAND_FRAGMENT_IDLE_MS);

    total_timeout_ticks = rt_tick_from_millisecond(BLE_COMMAND_FRAGMENT_TOTAL_MS);

    // 防止换算结果为0，导致刚建立组装就立即超时。
    if (idle_timeout_ticks == 0U)
    {
        idle_timeout_ticks = 1U;
    }

    if (total_timeout_ticks == 0U)
    {
        total_timeout_ticks = 1U;
    }

    /*
     * 调用方传入的tick可能早于同轮刚建立的组装。
     * 检查前重新采样，避免“旧now减新起点”产生很大的无符号差值。
     */
    now = rt_tick_get();

    if (assembly->active)
    {
        /*
         * 任一条件满足即超时：
         * 1. 最近一次成功追加新数据后，空闲达到10秒；
         * 2. 从本次组装开始，累计达到60秒。
         *
         * 完全相同的重复片不更新last_append_tick。
         */
        if ((rt_tick_t)(now - assembly->last_append_tick) >= idle_timeout_ticks ||
            (rt_tick_t)(now - assembly->started_tick) >= total_timeout_ticks)
        {
            /*
             * 必须先记录终态，再清理组装。
             * 否则key中的连接代际、命令和请求ID也会被清零。
             */
            g_ble_command.assembly_timeout_count++;
            ble_command_finish(&assembly->key,BLE_PROTOCOL_RESULT_FRAGMENT_TIMEOUT,0U);

            memset(assembly, 0, sizeof(*assembly));

            /*
             * 不清highest_request_id。
             * 超时后的业务重试必须使用新的逻辑请求ID。
             */
        }
    }

    /*
     * 无论是否存在组装，都继续观察已提交的下游请求。
     * 断连不代表下游操作被取消。
     */
    ble_command_poll_backend(now);
}

/*
 * 简介：将正数毫秒预算转换为至少1tick。
 * 调用位置：GATT缓存年龄、采样及发送预算检查。
 */
static rt_tick_t ble_gatt_ms_to_ticks(uint32_t milliseconds)
{
    rt_tick_t ticks = rt_tick_from_millisecond(
        (rt_int32_t)milliseconds);

    return (ticks != 0U) ? ticks : 1U;
}

#ifdef WATCH_BLE_HEALTH_ENABLED
/*
 * 简介：比较两笔 BLE 工作的健康身份。
 * 输入：left 和 right 为按值传入的身份。
 * 返回值：代际和 ID 均相同时返回 true。
 * 说明：同一 SDK 连接索引可以复用，因此不参与项目健康身份判断。
 */
static bool ble_health_same_key(health_key_t left, health_key_t right)
{
    return left.generation == right.generation && left.id == right.id;
}

/*
 * 简介：为已经建立的 TX 等待分配健康凭据。
 * 输入：id 为通道，now 为原 pending_since。
 * 返回值：无。
 * 说明：调用者持有 BLE 临界区。缓存版本变化和 SDK 重试不调用此函数。
 */
static void ble_health_tx_begin_locked(ble_gatt_tx_channel_t id, rt_tick_t now)
{
    ble_gatt_channel_state_t *channel = &g_ble.gatt.channel[id];

    if (++g_ble.health_tx_next_id == 0U)
    {
        ++g_ble.health_tx_next_id; // 保留 0 作为无活动发送等待的标志。
    }

    channel->health_tx = (health_work_t){
        .key = { .generation = g_ble.gatt.conn_epoch, .id = g_ble.health_tx_next_id },
        .started_tick = (uint32_t)now,
        .budget_ticks = (uint32_t)ble_gatt_ms_to_ticks(id == BLE_GATT_TX_RESULT
                        ? BLE_GATT_RESULT_TX_WAIT_MS : BLE_HEALTH_STATUS_BUDGET_MS),
    };
    /* 与已缓存 RESULT 的帧内 ID 关联，重复订阅产生新的 TX ID。 */
    channel->health_protocol_id = id == BLE_GATT_TX_RESULT ?
        (uint16_t)((uint16_t)channel->data[2] | ((uint16_t)channel->data[3] << 8)) : 0U;
}

/*
 * 简介：将与原身份匹配的 TX 等待归档一次。
 * 输入：id 为通道，expected 为原待办身份，reason 为实际结束原因，
 *       now 为实际结束时刻。
 * 返回值：无。
 * 说明：调用者持有 BLE 临界区。先归档再清健康凭据，旧回执不会覆盖新待办。
 */
static void ble_health_tx_end_locked(ble_gatt_tx_channel_t id, health_key_t expected,
                                     watch_ble_health_tx_end_t reason, rt_tick_t now)
{
    ble_gatt_channel_state_t *channel = &g_ble.gatt.channel[id];
    if (expected.id == 0U || !ble_health_same_key(expected, channel->health_tx.key))
    {
        return;
    }

    health_terminal_kind_t kind = HEALTH_TERMINAL_CANCELLED;
    if (reason == WATCH_BLE_HEALTH_TX_SDK_ACCEPTED)
    {
        kind = HEALTH_TERMINAL_SUCCESS;
    }
    else if (reason == WATCH_BLE_HEALTH_TX_EXPIRED || reason == WATCH_BLE_HEALTH_TX_FAULT)
    {
        kind = HEALTH_TERMINAL_FAILED;
    }

    ble_health_tx_history_t *history = &g_ble.health_tx_history[id];
    history->records[history->next] = (watch_ble_health_tx_terminal_t){
        .terminal = { .kind = kind, .work = channel->health_tx, .happened_tick = (uint32_t)now },
        .reason = reason,
        .protocol_id = channel->health_protocol_id,
    };
    history->next = (history->next + 1U) % BLE_HEALTH_TX_HISTORY_CAPACITY;
    if (history->count < BLE_HEALTH_TX_HISTORY_CAPACITY)
    {
        ++history->count;
    }
    else if (history->overwrites != UINT32_MAX)
    {
        ++history->overwrites;
    }
    channel->health_tx = (health_work_t){0};
    channel->health_protocol_id = 0U;
}

/*
 * 简介：在清除 GATT 连接态之前归档仍在等待的两个 TX 通道。
 * 输入：reason 为连接关闭或服务故障原因。
 * 返回值：无。
 * 说明：调用者持有 BLE 临界区。连接清理可能重复，只有仍有原 ID 时才归档。
 */
static void ble_health_tx_close_locked(watch_ble_health_tx_end_t reason)
{
    const rt_tick_t now = rt_tick_get();
    for (unsigned int i = 0; i < BLE_GATT_TX_COUNT; ++i)
    {
        ble_health_tx_end_locked((ble_gatt_tx_channel_t)i,
                                 g_ble.gatt.channel[i].health_tx.key, reason, now);
    }
}

/*
 * 简介：用原 ATT 写入记录构造 RX 健康凭据。
 * 输入：record 为已受理写入，budget_ticks 为固定 RX 健康预算。
 * 返回值：原代际、请求 ID 和受理时刻构成的工作副本。
 * 说明：出队不会改变起点，COMMAND 只观察该片处理。
 */
static health_work_t ble_health_rx_work(const watch_ble_write_result_t *record,
                                        uint32_t budget_ticks)
{
    return (health_work_t){
        .key = { .generation = record->conn_epoch, .id = record->request_id },
        .started_tick = (uint32_t)record->received_tick,
        .budget_ticks = budget_ticks,
    };
}

/*
 * 简介：从原写入结果表选择 RX 待办和终态。
 * 输入：open 为可空的旧待办身份，now 为取样 tick，out 为已清零输出。
 * 返回值：无。
 * 说明：调用者持有 BLE 临界区。扫描固定槽位，只复制元数据，不复制载荷。
 */
static void ble_health_read_rx_locked(const health_key_t *open, uint32_t now,
                                      health_observation_t *out)
{
    const watch_ble_write_result_t *pending = RT_NULL;
    const watch_ble_write_result_t *terminal = RT_NULL;
    bool pending_matches = false;
    bool terminal_matches = false;
    const uint32_t budget = (uint32_t)ble_gatt_ms_to_ticks(BLE_HEALTH_RX_BUDGET_MS);
    const uint32_t keep = (uint32_t)ble_gatt_ms_to_ticks(BLE_HEALTH_TERMINAL_KEEP_MS);

    for (unsigned int i = 0; i < WATCH_BLE_RESULT_CAPACITY; ++i)
    {
        const watch_ble_write_result_t *record = &g_ble.results[i];
        if (record->request_id == 0U)
        {
            continue;
        }
        const health_key_t key = { record->conn_epoch, record->request_id };
        const bool matches = open != RT_NULL && ble_health_same_key(*open, key);
        if (record->state == WATCH_BLE_WRITE_PENDING)
        {
            const uint32_t age = now - (uint32_t)record->received_tick;
            if (matches || (!pending_matches && (pending == RT_NULL ||
                age > now - (uint32_t)pending->received_tick ||
                (record->received_tick == pending->received_tick &&
                 pending->request_id - record->request_id < 0x80000000U))))
            {
                pending = record;
                pending_matches = matches;
            }
        }
        else if (record->state == WATCH_BLE_WRITE_SUCCEEDED ||
                 record->state == WATCH_BLE_WRITE_FAILED ||
                 record->state == WATCH_BLE_WRITE_DISCARDED)
        {
            const uint32_t age = now - (uint32_t)record->completed_tick;
            if (matches || (!terminal_matches && age < keep && (terminal == RT_NULL ||
                age < now - (uint32_t)terminal->completed_tick ||
                (record->completed_tick == terminal->completed_tick &&
                 record->request_id - terminal->request_id < 0x80000000U))))
            {
                terminal = record;
                terminal_matches = matches;
            }
        }
    }

    if (pending != RT_NULL)
    {
        out->pending_valid = true;
        out->pending = ble_health_rx_work(pending, budget);
    }
    if (terminal != RT_NULL)
    {
        /* 断连后仍等 worker 的真实 DISCARDED 记录，再映射为取消。 */
        health_terminal_kind_t kind = HEALTH_TERMINAL_FAILED;
        if (terminal->state == WATCH_BLE_WRITE_SUCCEEDED)
        {
            kind = HEALTH_TERMINAL_SUCCESS;
        }
        else if (terminal->state == WATCH_BLE_WRITE_DISCARDED)
        {
            kind = HEALTH_TERMINAL_CANCELLED;
        }
        out->terminal = (health_terminal_t){
            .kind = kind, .work = ble_health_rx_work(terminal, budget),
            .happened_tick = (uint32_t)terminal->completed_tick,
        };
    }
}

/*
 * 简介：选择一个 TX 通道的活动等待和可用终态。
 * 输入：id 为通道，open 为可空的旧待办身份，now 为取样 tick，
 *       out 和 diag 为已清零输出。
 * 返回值：通道状态与健康凭据一致时返回 true。
 * 说明：调用者持有 BLE 临界区。旧 ID 优先，其他历史只在保留期内用于展示。
 */
static bool ble_health_read_tx_locked(ble_gatt_tx_channel_t id, const health_key_t *open,
                                      uint32_t now, health_observation_t *out,
                                      watch_ble_health_tx_diag_t *diag)
{
    const ble_gatt_channel_state_t *channel = &g_ble.gatt.channel[id];
    const ble_health_tx_history_t *history = &g_ble.health_tx_history[id];
    const uint32_t keep = (uint32_t)ble_gatt_ms_to_ticks(BLE_HEALTH_TERMINAL_KEEP_MS);

    if (channel->subscribed && channel->pending && channel->health_tx.key.id != 0U)
    {
        out->pending_valid = true;
        out->pending = channel->health_tx;
        diag->pending_protocol_id = channel->health_protocol_id;
    }
    diag->history_overwrites = history->overwrites;
    for (unsigned int i = 0; i < history->count; ++i)
    {
        const unsigned int index =
            (history->next + BLE_HEALTH_TX_HISTORY_CAPACITY - 1U - i) % BLE_HEALTH_TX_HISTORY_CAPACITY;
        const watch_ble_health_tx_terminal_t *entry = &history->records[index];
        if (open != RT_NULL && ble_health_same_key(*open, entry->terminal.work.key))
        {
            diag->last = *entry;
            break;
        }
        if (diag->last.terminal.kind == HEALTH_TERMINAL_NONE &&
            now - entry->terminal.happened_tick < keep)
        {
            diag->last = *entry;
        }
    }
    out->terminal = diag->last.terminal;
    /* 活动槽缺少凭据时标记证据缺口，不能误报空闲。 */
    return channel->pending == out->pending_valid &&
           (out->pending_valid
                ? out->pending.key.generation == g_ble.gatt.conn_epoch &&
                  out->pending.started_tick == (uint32_t)channel->pending_since
                : channel->health_tx.key.id == 0U);
}

/*
 * 简介：填充单项观测的状态、工作模式及归属代际。
 * 输入：view 为已选出证据的观测，open 为可空的旧待办身份，
 *       service_state 为无事务时的来源状态，link_epoch 为实时连接代际。
 * 返回值：无。
 * 说明：故障时仍允许旧待办及其匹配终态结算，证据耗尽后报告来源缺失。
 */
static void ble_health_set_view(health_observation_t *view, const health_key_t *open,
                                 health_view_state_t service_state, uint32_t link_epoch)
{
    const bool has_terminal = view->terminal.kind != HEALTH_TERMINAL_NONE;
    const bool matches = open != RT_NULL && has_terminal &&
                         ble_health_same_key(*open, view->terminal.work.key);

    view->generation = link_epoch;
    view->state = service_state;
    view->mode = HEALTH_MODE_IDLE;
    if (view->pending_valid)
    {
        view->state = HEALTH_VIEW_READY;
        view->mode = HEALTH_MODE_RUNNING;
        view->generation = view->pending.key.generation;
    }
    else if (matches)
    {
        view->state = HEALTH_VIEW_READY;
    }
}

/*
 * 简介：从一致的 BLE 快照提取 RX、RESULT TX 和 STATUS TX 的进展。
 * 输入：三个 open 为可空的旧待办身份，out 为非空可写副本。
 * 返回值：成功复制为 RT_EOK，输出为空为 -RT_EINVAL。
 * 说明：读取端不改变待办。故障用原项目错误码和分项观测状态表示。
 */
rt_err_t ble_service_health_read(const health_key_t *rx_open,
                                const health_key_t *result_open,
                                const health_key_t *status_open,
                                watch_ble_health_snapshot_t *out)
{
    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    memset(out, 0, sizeof(*out));
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t now = (uint32_t)rt_tick_get();
    health_view_state_t service_state = HEALTH_VIEW_STARTING;

    out->link.conn_epoch = g_ble.facts.conn_epoch;
    out->link.connected = g_ble.facts.connected != 0U;
    out->link.result_subscribed = g_ble.gatt.channel[BLE_GATT_TX_RESULT].subscribed;
    out->link.status_subscribed = g_ble.gatt.channel[BLE_GATT_TX_STATUS].subscribed;

    if (g_ble.facts.fault != 0U || g_ble.published.state == WATCH_BLE_STATE_FAULT)
    {
        service_state = HEALTH_VIEW_MISSING;
        const rt_err_t error = g_ble.facts.fault != 0U ?
            g_ble.facts.error.project_error : g_ble.published.last_error.project_error;
        out->link.error = error != RT_EOK ? error : -RT_ERROR;
    }
    else if (g_ble.resources_ready != 0U && g_ble.facts.ready != 0U &&
             g_ble.accept_writes != 0U)
    {
        /* 服务可用即可允许无事务空闲，连接和订阅均不是就绪前提。 */
        service_state = HEALTH_VIEW_READY;
    }

    ble_health_read_rx_locked(rx_open, now, &out->rx);
    const bool result_valid = ble_health_read_tx_locked(BLE_GATT_TX_RESULT, result_open, now,
                                                         &out->result_tx, &out->result_diag);
    const bool status_valid = ble_health_read_tx_locked(BLE_GATT_TX_STATUS, status_open, now,
                                                         &out->status_tx, &out->status_diag);
    rt_hw_interrupt_enable(level);

    ble_health_set_view(&out->rx, rx_open, service_state, out->link.conn_epoch);
    if (result_valid)
    {
        ble_health_set_view(&out->result_tx, result_open, service_state, out->link.conn_epoch);
    }
    else
    {
        out->result_tx = (health_observation_t){ .state = HEALTH_VIEW_MISSING };
    }
    if (status_valid)
    {
        ble_health_set_view(&out->status_tx, status_open, service_state, out->link.conn_epoch);
    }
    else
    {
        out->status_tx = (health_observation_t){ .state = HEALTH_VIEW_MISSING };
    }
    return RT_EOK;
}
#endif


/*
 * 简介：推进非0版本号。
 * 说明：不把它当事件累计计数。
 */
static uint32_t ble_gatt_next_revision(uint32_t revision)
{
    revision++;

    if (revision == 0U)
    {
        revision = 1U;
    }

    return revision;
}

/*
 * 简介：将公开GATT类别映射到内部缓存通道。
 * 返回值：有效通道下标；非法类别返回-1。
 */
static int ble_gatt_channel_from_kind(watch_ble_gatt_value_t kind)
{
    switch (kind)
    {
    case WATCH_BLE_GATT_RESULT:
    case WATCH_BLE_GATT_RESULT_CCCD:
        return BLE_GATT_TX_RESULT;

    case WATCH_BLE_GATT_STATUS:
    case WATCH_BLE_GATT_STATUS_CCCD:
        return BLE_GATT_TX_STATUS;

    default:
        return -1;
    }
}

/*
 * 简介：判断共享GATT状态是否属于当前可用连接。
 * 说明：调用者已经持有短临界区。
 */
static bool ble_gatt_current_locked(uint8_t conn_idx)
{
    return
        g_ble.resources_ready != 0U &&
        g_ble.accept_writes != 0U &&
        g_ble.facts.fault == 0U &&
        g_ble.facts.connected != 0U &&
        conn_idx != WATCH_BLE_INVALID_CONN_IDX &&
        g_ble.facts.conn_idx == conn_idx &&
        g_ble.facts.conn_epoch != 0U &&
        g_ble.gatt.conn_idx == conn_idx &&
        g_ble.gatt.conn_epoch == g_ble.facts.conn_epoch;
}

/*
 * 简介：把状态帧降级为“时间和运动均不可用/陈旧”。
 * 输入：frame至少可写20字节。
 * 说明：只处理调用者副本，不修改共享缓存。
 */
static void ble_gatt_make_status_stale(uint8_t *frame)
{
    frame[0] = BLE_PROTOCOL_VERSION;
    frame[1] = BLE_PROTOCOL_FRAME_STATUS;

    frame[2] = (uint8_t)(BLE_PROTOCOL_STATUS_TIME_STALE | BLE_PROTOCOL_STATUS_MOTION_STALE);

    frame[3] = 0U;

    // 撤销全部数值有效性，避免陈旧数字继续被解释为正常值。
    memset(&frame[4], 0, BLE_PROTOCOL_STATUS_BYTES - 4U);
}

/*
 * 简介：生成固定 20 B 的配置状态不可用帧。
 * 输入：out 为至少可写 20 B 的非空缓冲。
 * 返回值：无。
 * 说明：只填调用者提供的缓冲，可用于连接初值和 GET 降级。
 */
static void ble_gatt_make_config_status_unavailable(uint8_t *out)
{
    memset(out, 0, BLE_PROTOCOL_CONFIG_STATUS_BYTES);
    out[0] = BLE_PROTOCOL_VERSION;
    out[1] = BLE_PROTOCOL_FRAME_CONFIG_STATUS;
    out[2] = (uint8_t)BLE_CFG_UNAVAILABLE;
    out[3] = (uint8_t)(BLE_CFG_UNAVAILABLE >> 8U);
}

/*
 * 简介：从 app 采样配置状态，并发布到采样所属连接的只读缓存。
 * 输入：now 为本轮采样尝试时的单调 tick。
 * 返回值：无。
 * 说明：仅 BLE worker 调用。下游快照读取和编码在临界区外执行，
 *       连接校验和缓存发布使用短临界区。
 */
static void ble_gatt_refresh_config_status(rt_tick_t now)
{
    app_config_snapshot_t snapshot;
    ble_protocol_config_status_t value = {0};
    uint8_t frame[BLE_PROTOCOL_CONFIG_STATUS_BYTES];
    uint32_t epoch;
    uint8_t conn_idx;
    rt_base_t level;
    rt_err_t rc;

    // 捕获本次采样所属的连接。只处理本轮已识别的连接代际。
    level = rt_hw_interrupt_disable();
    conn_idx = g_ble.gatt.conn_idx;
    epoch = g_ble.gatt.conn_epoch;

    if (!ble_gatt_current_locked(conn_idx) ||
        epoch != g_ble_gatt_worker.observed_epoch)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    rt_hw_interrupt_enable(level);

    // 限频按上次尝试计算。首次采样由 started 标志识别。
    if (g_ble_gatt_worker.config_poll_started &&
        (rt_tick_t)(now - g_ble_gatt_worker.last_config_poll_tick) <
            ble_gatt_ms_to_ticks(BLE_GATT_CONFIG_REFRESH_MS))
    {
        return;
    }

    g_ble_gatt_worker.config_poll_started = true;
    g_ble_gatt_worker.last_config_poll_tick = now;

    /*
     * 尚未发布、板型未启用或暂时读失败时，保留原缓存及原来源时间。
     * 未启用配置的板型会始终读到连接初始化时的不可用帧。
     */
    rc = app_config_get_snapshot(&snapshot);
    if (rc != RT_EOK)
    {
        return;
    }

    // app 取得配置服务锁失败时，没有新的配置服务字段可发布。
    if (snapshot.cfg_snapshot_rc == -RT_EBUSY)
    {
        return;
    }

    /*
     * 阶段和错误独立于目标有效性。
     * WAIT 可以携带加载阶段。FAULT 也可以同时携带有效的默认目标。
     */
    value.cfg_phase = (uint8_t)snapshot.cfg_phase;
    value.load_reason = (uint8_t)snapshot.load_reason;
    value.save_stage = (uint8_t)snapshot.save_stage;
    value.motion_apply_state = (uint8_t)snapshot.motion_apply_state;

    // 配置错误码优先报告启动失败，其次是加载错误，再次是快照读取错误。
    if (snapshot.cfg_start_rc != RT_EOK)
    {
        value.config_error = (int32_t)snapshot.cfg_start_rc;
    }
    else if (snapshot.load_error != 0)
    {
        value.config_error = (int32_t)snapshot.load_error;
    }
    else
    {
        value.config_error = (int32_t)snapshot.cfg_snapshot_rc;
    }

    value.save_error = (int32_t)snapshot.save_error;
    value.motion_error = (snapshot.motion_init_rc != RT_EOK)
                       ? (int32_t)snapshot.motion_init_rc
                       : (int32_t)snapshot.motion_apply_rc;

    if (snapshot.source != APP_CFG_SOURCE_WAIT)
    {
        value.flags |= BLE_CFG_TARGET_VALID;
        value.target_brightness_pct = snapshot.target.brightness_pct;

        if (snapshot.source == APP_CFG_SOURCE_DEFAULT ||
            snapshot.source == APP_CFG_SOURCE_TIMEOUT)
        {
            value.flags |= BLE_CFG_DEFAULT_TARGET;
        }
        if (snapshot.target.motion_enabled != 0U)
        {
            value.flags |= BLE_CFG_MOTION_TARGET_ON;
        }
    }

    if (snapshot.saved_valid)
    {
        value.flags |= BLE_CFG_SAVED_VALID;
        value.saved_brightness_pct = snapshot.saved.brightness_pct;
        value.active_sequence = snapshot.active_sequence;
    }

    if (snapshot.dirty)
    {
        value.flags |= BLE_CFG_DIRTY;
    }
    if (snapshot.committing)
    {
        value.flags |= BLE_CFG_COMMITTING;
    }
    if (snapshot.save_pending)
    {
        value.flags |= BLE_CFG_SAVE_PENDING;
    }

    if (snapshot.motion_state_valid)
    {
        value.flags |= BLE_CFG_MOTION_VALID;
        if (snapshot.motion_state == MOTION_SERVICE_RUNNING)
        {
            value.flags |= BLE_CFG_MOTION_RUNNING;
        }
    }

    if (ble_protocol_encode_config_status(&value, frame, sizeof(frame)) !=
        BLE_PROTOCOL_CODEC_OK)
    {
        level = rt_hw_interrupt_disable();
        ++g_ble.gatt_stats.cache_encode_failures;
        rt_hw_interrupt_enable(level);
        return;
    }

    // 编码期间可能断开并复用同一索引，因此索引和原代际都要复核。
    level = rt_hw_interrupt_disable();
    if (ble_gatt_current_locked(conn_idx) && g_ble.gatt.conn_epoch == epoch)
    {
        memcpy(g_ble.gatt.config_status_frame, frame, sizeof(frame));
        g_ble.gatt.config_status_source_tick = snapshot.published_tick;
        g_ble.gatt.config_status_sampled = true;
    }
    rt_hw_interrupt_enable(level);
}

/*
 * 简介：向 SDK GET 调用方复制当前连接的配置状态。
 * 输入：conn_idx 为 SDK 连接索引，out 为输出区，capacity 为其容量。
 * 返回值：完整帧返回 20，参数或连接异常返回 0。
 * 说明：尚未采样或样本已过期时，将输出副本改成标准不可用帧。
 */
static uint16_t ble_gatt_copy_config_status(uint8_t conn_idx, uint8_t *out, size_t capacity)
{
    bool sampled;
    rt_tick_t source_tick;
    rt_base_t level;

    if (out == RT_NULL || capacity < BLE_PROTOCOL_CONFIG_STATUS_BYTES)
    {
        return 0U;
    }

    level = rt_hw_interrupt_disable();
    if (!ble_gatt_current_locked(conn_idx))
    {
        rt_hw_interrupt_enable(level);
        return 0U;
    }

    memcpy(out, g_ble.gatt.config_status_frame,
           BLE_PROTOCOL_CONFIG_STATUS_BYTES);
    sampled = g_ble.gatt.config_status_sampled;
    source_tick = g_ble.gatt.config_status_source_tick;
    rt_hw_interrupt_enable(level);

    // 用 sampled 区分是否采样。tick 为 0 仍可以是一次有效发布时间。
    if (!sampled ||
        (rt_tick_t)(rt_tick_get() - source_tick) >=
            ble_gatt_ms_to_ticks(BLE_GATT_CONFIG_STALE_MS))
    {
        ble_gatt_make_config_status_unavailable(out);
    }

    return BLE_PROTOCOL_CONFIG_STATUS_BYTES;
}
/*
 * 简介：建立新连接GATT初值，或关闭旧连接GATT状态。
 * 输入：有效连接传非0epoch和实际索引；
 *       关闭时传0和WATCH_BLE_INVALID_CONN_IDX。
 * 返回值：无。
 * 调用位置：连接建立、匹配断连和进入故障的原有短临界区。
 * 说明：调用者已持有短临界区；不调用SDK、编码器或下游服务。
 *       不清gatt_stats，不操作命令pending。
 */
static void ble_gatt_reset_locked(uint32_t epoch, uint8_t conn_idx)
{
    ble_gatt_channel_state_t *result;
    ble_gatt_channel_state_t *status;
    uint32_t byte_index;

    /*
     * 清理旧连接的缓存、订阅、发送等待和版本。
     * gatt_stats不在gatt内部，因此累计统计保持不变。
     */
    memset(&g_ble.gatt, 0, sizeof(g_ble.gatt));

    /*
     * 默认收敛到不可用状态。
     * 即使调用者传入不完整的连接参数，也不保留半有效组合。
     */
    g_ble.gatt.conn_idx = WATCH_BLE_INVALID_CONN_IDX;

    if (epoch == 0U || conn_idx == WATCH_BLE_INVALID_CONN_IDX)
    {
        return;
    }

    // 参数完整时，建立本次连接的归属。
    g_ble.gatt.conn_epoch = epoch;
    g_ble.gatt.conn_idx = conn_idx;

    // 连接建立后立即可读一份合法的不可用帧。
    ble_gatt_make_config_status_unavailable(g_ble.gatt.config_status_frame);

    result = &g_ble.gatt.channel[BLE_GATT_TX_RESULT];
    status = &g_ble.gatt.channel[BLE_GATT_TX_STATUS];

    /*
     * RESULT初值：合法的NO_RESULT帧。
     *
     * byte 0     ：协议版本。
     * byte 1     ：RESULT帧类型。
     * byte 2..3  ：请求ID=0。
     * byte 4     ：命令=0。
     * byte 5     ：NO_RESULT。
     * byte 6..7  ：保留字段=0。
     * byte 8..11 ：当前连接代际，小端。
     * byte 12..15：辅助字段=0。
     *
     * 前面的memset已经保证其余字段为0。
     */
    result->length = BLE_PROTOCOL_RESULT_BYTES;
    result->revision = 1U;

    result->data[0] = BLE_PROTOCOL_VERSION;
    result->data[1] = BLE_PROTOCOL_FRAME_RESULT;
    result->data[5] =(uint8_t)BLE_PROTOCOL_RESULT_NO_RESULT;

    for (byte_index = 0U; byte_index < 4U; byte_index++)
    {
        result->data[8U + byte_index] = (uint8_t)(epoch >> (8U * byte_index));
    }

    // 数据完整建立后，标记为可读取。
    result->cache_ready = true;

    /*
     * STATUS初值：合法的暂不可用状态帧。
     * 辅助函数写入版本、类型、陈旧标志，并清除数值字段。
     */
    status->length = BLE_PROTOCOL_STATUS_BYTES;
    status->revision = 1U;

    ble_gatt_make_status_stale(status->data);

    status->cache_ready = true;

    /*
     * 以下字段继续使用memset后的初值：
     *
     * 两个通道：
     *   subscribed=false，不继承旧连接订阅；
     *   pending=false，不立即产生通知；
     *   pending_since=0，没有活动发送等待。
     *
     * 共享状态：
     *   result_has_terminal=false，NO_RESULT不是业务终态；
     *   status_sampled=false，worker尚未采样业务状态；
     *   status_sample_tick=0，不冒充已有新鲜数据。
     */
}

/*
 * 简介：读取时间、运动副本并编码一份STATUS。
 * 输入：out至少可写BLE_PROTOCOL_STATUS_BYTES字节。
 * 返回值：编码成功RT_EOK；空指针-RT_EINVAL；编码失败-RT_ERROR。
 * 调用位置：仅BLE worker的250ms状态采样路径。
 * 说明：不持有BLE临界区，不访问RTC设备或LVGL对象。
 *       下游副本不可用时编码无效位，不直接让BLE进入FAULT。
 *       RT_EOK表示生成了合法协议帧，不代表所有业务字段有效。
 */
static rt_err_t ble_gatt_build_status(uint8_t out[BLE_PROTOCOL_STATUS_BYTES])
{
    ble_protocol_status_t value = {0};

    motion_snapshot_t *motion = &g_ble_gatt_worker.motion;
    time_snapshot_t *time = &g_ble_gatt_worker.time;

    rt_err_t motion_result;
    rt_err_t time_result;
    ble_protocol_codec_result_t encode_result;

    uint32_t algorithm_index = MOTION_ALGORITHM_COUNT;

    bool time_stale = true;
    bool motion_stale = true;
    bool time_valid = false;
    bool motion_valid = false;
    bool today_valid = false;

    rt_tick_t now;
    rt_tick_t published_age_ticks;
    rt_tick_t processed_age_ticks;

    /*
     * 这些当前质量状态下，不把启动计步作为正常有效状态上报。
     * 不使用latched_quality_flags：历史故障不能永久屏蔽恢复后的数据。
     */
    const uint32_t motion_block_flags = MOTION_QUALITY_WARMUP |
                                        MOTION_QUALITY_INPUT_STALE |
                                        MOTION_QUALITY_SOURCE_OFFLINE |
                                        MOTION_QUALITY_CONFIG_MISMATCH;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    /*
     * 先运动、后时间。
     * 获取运动副本可能有界等待发布锁，因此不能持有BLE临界区。
     *
     * 某次获取失败时，静态工作区可能仍保留旧内容；
     * 后续必须先检查返回值，再解释对应字段。
     */
    motion_result = motion_service_get_snapshot(motion);
    time_result = time_service_get_snapshot(time);
    now = rt_tick_get();

    /*
     * 一、判断时间可用性。
     *
     * 不可信与陈旧分别表达：
     * 新鲜但未校时、正在校时或校时失信的时间，
     * 不能设置UTC_VALID，但不因此自动设置TIME_STALE。
     */
    if (time_result == RT_EOK)
    {
        time_stale =
            !time->service_running ||
            !time->has_value ||
            !time->fresh;

        time_valid =
            !time_stale &&
            time->trusted &&
            (time->state == TIME_CLOCK_READY ||
             time->state == TIME_CLOCK_READ_ERROR) &&
            time->utc_seconds >= BLE_PROTOCOL_UTC_MIN &&
            time->utc_seconds <= BLE_PROTOCOL_UTC_MAX;
    }

    if (time_stale)
    {
        value.flags |= BLE_PROTOCOL_STATUS_TIME_STALE;
    }

    if (time_valid)
    {
        value.flags |= BLE_PROTOCOL_STATUS_UTC_VALID;
        value.utc_seconds = time->utc_seconds;
    }

    /*
     * 二、检查运动副本格式和算法编号。
     * 必须先通过这两项检查，才允许索引算法数组。
     */
    if (motion_result == RT_EOK &&
        motion->format_version == MOTION_FORMAT_VERSION)
    {
        algorithm_index = (uint32_t)motion->selected_algorithm;

        if (algorithm_index < MOTION_ALGORITHM_COUNT)
        {
            /*
             * 发布年龄：运动服务是否持续发布摘要。
             * 样本年龄：最近实际送入算法的样本是否仍然新鲜。
             *
             * 使用构造STATUS时的新tick补充检查，
             * 不把发布时间误当作算法输入样本时间。
             */
            published_age_ticks = (rt_tick_t)(now - (rt_tick_t)motion->published_tick);

            processed_age_ticks = (rt_tick_t)(now - (rt_tick_t)motion->last_processed_tick);

            motion_stale =!motion->has_processed ||
                            motion->processed_age_ms > MOTION_INPUT_STALE_MS ||
                            processed_age_ticks >
                                ble_gatt_ms_to_ticks(MOTION_INPUT_STALE_MS) ||
                            published_age_ticks >=
                                ble_gatt_ms_to_ticks(BLE_GATT_STATUS_STALE_MS) ||
                            (motion->quality_flags &
                                (MOTION_QUALITY_INPUT_STALE |
                                MOTION_QUALITY_SOURCE_OFFLINE)) != 0U;

            motion_valid =!motion_stale &&
                            motion->state == MOTION_SERVICE_RUNNING &&
                            (motion->quality_flags & motion_block_flags) == 0U;
        }
    }

    /*
     * 获取失败、格式不支持、算法编号非法时，
     * motion_stale保持true，不使用工作区内残留的旧计数。
     */
    if (motion_stale)
    {
        value.flags |= BLE_PROTOCOL_STATUS_MOTION_STALE;
    }

    if (motion_valid)
    {
        value.flags |= BLE_PROTOCOL_STATUS_BOOT_VALID;

        value.boot_steps = motion->totals[algorithm_index].boot_steps;
    }

    /*
     * 三、今日计数要求时间和运动同时有效。
     * 短路求值保证只有两侧副本可用时才继续解释日期字段。
     */
    today_valid =time_valid &&motion_valid &&
                motion->current_day_valid &&
                time->local_day_key != 0U &&
                motion->current_day_key != 0U &&
                time->local_day_key == motion->current_day_key &&
                time->calendar_generation == motion->calendar_generation;

    if (today_valid)
    {
        value.flags |= BLE_PROTOCOL_STATUS_TODAY_VALID;

        /*
         * 保留64位原值。
         * 编码器负责压到V1的32位今日字段，并设置饱和标志。
         */
        value.today_steps = motion->current_day_steps[algorithm_index];

        if (!motion->current_day_complete)
        {
            value.flags |= BLE_PROTOCOL_STATUS_TODAY_PARTIAL;
        }
    }

    /*
     * 四、统一编码。
     * 未被判为有效的数值保持初始0，由flags决定手机显示。
     */
    encode_result = ble_protocol_encode_status(&value,out,BLE_PROTOCOL_STATUS_BYTES);

    return (encode_result == BLE_PROTOCOL_CODEC_OK)
        ? RT_EOK
        : -RT_ERROR;
}

/*
 * 简介：按250ms预算刷新STATUS缓存。
 * 输入：now为调用方提供的单调tick参考值，检查时重新采样。
 * 返回值：无。
 * 调用位置：仅BLE worker中的ble_gatt_step()。
 * 说明：下游快照读取及编码在临界区外完成；
 *       缓存提交前重新核对连接代际。
 *       相同且新鲜的数据不制造新通知，但保留已有pending。
 */
static void ble_gatt_refresh_status(rt_tick_t now)
{
    uint8_t frame[BLE_PROTOCOL_STATUS_BYTES];

    uint32_t epoch;
    uint8_t conn_idx;

    ble_gatt_channel_state_t *channel;

    rt_base_t level;
    rt_err_t result;
    rt_tick_t refresh_ticks;
    rt_tick_t stale_ticks;
    bool changed;

    refresh_ticks = ble_gatt_ms_to_ticks( BLE_GATT_STATUS_REFRESH_MS);

    stale_ticks = ble_gatt_ms_to_ticks( BLE_GATT_STATUS_STALE_MS);

    /*
     * 第一阶段：取得采样所属的连接。
     * 连接索引、代际及可用性来自同一个保护窗口。
     */
    level = rt_hw_interrupt_disable();

    conn_idx = g_ble.facts.conn_idx;

    if (!ble_gatt_current_locked(conn_idx))
    {
        rt_hw_interrupt_enable(level);
        return;
    }

    epoch = g_ble.gatt.conn_epoch;

    rt_hw_interrupt_enable(level);

    /*
     * 第二阶段：检查采样预算。
     * worker限频状态由worker独占，不需要额外临界区。
     *
     * 重新取tick，避免调用方传入的旧now早于最近采样时刻。
     */
    now = rt_tick_get();

    if (g_ble_gatt_worker.status_poll_started &&
        (rt_tick_t)(now - g_ble_gatt_worker.last_status_poll_tick) <
         refresh_ticks)
    {
        return;
    }

    /*
     * 先记录本次尝试，再调用下游。
     * 即使编码失败，也不会在每轮50ms兜底中立即重复采样。
     */
    g_ble_gatt_worker.status_poll_started = true;
    g_ble_gatt_worker.last_status_poll_tick = now;

    /*
     * 第三阶段：临界区外读取业务副本并编码。
     * 此调用可能发生线程调度，期间连接和订阅可能变化。
     */
    result = ble_gatt_build_status(frame);

    if (result != RT_EOK)
    {
        level = rt_hw_interrupt_disable();

        g_ble.gatt_stats.cache_encode_failures++;

        rt_hw_interrupt_enable(level);

        /*
         * 不更新时间戳、不改缓存、不清pending。
         * 旧缓存继续按原时间自然过期。
         */
        return;
    }

    /*
     * 第四阶段：重新核对连接后提交缓存。
     */
    level = rt_hw_interrupt_disable();

    if (!ble_gatt_current_locked(conn_idx) ||
        g_ble.gatt.conn_epoch != epoch)
    {
        rt_hw_interrupt_enable(level);

        // 本次采样属于旧连接，不能写入新连接的缓存。
        return;
    }

    now = rt_tick_get();

    channel = &g_ble.gatt.channel[BLE_GATT_TX_STATUS];

    /*
     * 以下任一情况视为可观察状态变化：
     * 1. 首次业务采样；
     * 2. 缓存尚未建立或长度异常；
     * 3. 编码内容不同；
     * 4. 旧缓存已经陈旧，本次重新取得可发布状态。
     *
     * 按||短路顺序，先检查缓存条件，再比较内容。
     */
    changed =!g_ble.gatt.status_sampled ||!channel->cache_ready ||
                channel->length != BLE_PROTOCOL_STATUS_BYTES ||
                memcmp(channel->data,frame,BLE_PROTOCOL_STATUS_BYTES) != 0 ||
                    (rt_tick_t)(now - g_ble.gatt.status_sample_tick) >= stale_ticks;

    /*
     * 即使内容相同，也提交本次采样时间。
     * 表示worker确实重新取得了业务状态，
     * 而不是始终重复使用同一次旧采样。
     */
    memcpy(channel->data,frame,BLE_PROTOCOL_STATUS_BYTES);

    channel->length = BLE_PROTOCOL_STATUS_BYTES;
    channel->cache_ready = true;

    g_ble.gatt.status_sampled = true;
    g_ble.gatt.status_sample_tick = now;

    if (changed)
    {
        channel->revision =ble_gatt_next_revision(channel->revision);

        /*
         * 使用提交时的最新订阅状态，
         * 不能沿用采样前取得的订阅副本。
         */
        if (channel->subscribed)
        {
            /*
             * 第一次建立发送等待时记录起点。
             * 已有pending时只合并最新数据，不反复改起点。
             */
            if (!channel->pending)
            {
                channel->pending_since = now;
            }

#ifdef WATCH_BLE_HEALTH_ENABLED
            if (!channel->pending)
            {
                /* STATUS 合并只改缓存版本，不重开健康期限。 */
                ble_health_tx_begin_locked(BLE_GATT_TX_STATUS, channel->pending_since);
            }
#endif
            channel->pending = true;
        }
        else
        {
            // 未订阅时仍更新读取缓存，但不安排主动通知。
            channel->pending = false;
            channel->pending_since = 0U;
        }
    }

    /*
     * changed为false时不修改pending：
     * 之前可能因为TX额度不足，仍有相同数据等待发送。
     */

    rt_hw_interrupt_enable(level);
}

#ifdef RT_USING_FINSH
/*
 * 简介：复制任务06自动测试需要的服务计数和状态。
 * 输入：out为非空的Shell本地输出对象。
 * 返回值：无。
 * 说明：只读，不等待worker；RX和真实SDK发送计数在同一保护窗口复制。
 */
void ble_service_task6_sample(watch_ble_task6_sample_t *out)
{
    rt_base_t level = rt_hw_interrupt_disable();

    out->epoch = g_ble.facts.conn_epoch;
    out->conn_idx = g_ble.facts.conn_idx;
    out->connected = g_ble.facts.connected;
    out->ready = g_ble.facts.ready;
    out->advertising = g_ble.facts.advertising;
    out->result_subscribed = g_ble.gatt.channel[BLE_GATT_TX_RESULT].subscribed;
    out->status_subscribed = g_ble.gatt.channel[BLE_GATT_TX_STATUS].subscribed;
    out->result_pending = g_ble.gatt.channel[BLE_GATT_TX_RESULT].pending;
    out->status_pending = g_ble.gatt.channel[BLE_GATT_TX_STATUS].pending;
    out->assembly = g_ble_command.assembly.active;
    out->backend_pending = g_ble_command.pending.active;
    out->highest_id = g_ble_command.highest_request_id;
    out->calls = g_ble.stats.write_calls;
    out->accepted = g_ble.stats.write_accepted;
    out->invalid = g_ble.stats.write_rejected_invalid;
    out->rejected = g_ble.stats.write_rejected_state + g_ble.stats.write_rejected_full +
                    g_ble.stats.write_rejected_internal;
    out->queued = g_ble.stats.write_queued;
    out->processing = g_ble.stats.write_processing;
    out->succeeded = g_ble.stats.write_succeeded;
    out->failed = g_ble.stats.write_failed;
    out->discarded = g_ble.stats.write_discarded;
    out->duplicates = g_ble_command.duplicate_fragment_count;
    out->old_ids = g_ble_command.old_request_id_count;
    out->assembly_timeouts = g_ble_command.assembly_timeout_count;
    out->backend_accepted = g_ble_command.backend_accepted_count;
    out->terminals = g_ble_command.terminal_count;
    out->stale_terminals = g_ble_command.terminal_stale_count;
    out->result_attempts = g_ble.gatt_stats.tx_attempts[BLE_GATT_TX_RESULT];
    out->result_accepted = g_ble.gatt_stats.tx_accepted[BLE_GATT_TX_RESULT];
    out->result_no_credit = g_ble.gatt_stats.tx_no_credit[BLE_GATT_TX_RESULT];
    out->result_rejected = g_ble.gatt_stats.tx_rejected[BLE_GATT_TX_RESULT];
    out->result_expired = g_ble.gatt_stats.tx_expired[BLE_GATT_TX_RESULT];
    out->status_attempts = g_ble.gatt_stats.tx_attempts[BLE_GATT_TX_STATUS];
    out->status_accepted = g_ble.gatt_stats.tx_accepted[BLE_GATT_TX_STATUS];
    out->status_no_credit = g_ble.gatt_stats.tx_no_credit[BLE_GATT_TX_STATUS];
    out->status_rejected = g_ble.gatt_stats.tx_rejected[BLE_GATT_TX_STATUS];
    rt_hw_interrupt_enable(level);

    out->result_wait_ticks = ble_gatt_ms_to_ticks(BLE_GATT_RESULT_TX_WAIT_MS);
    out->status_interval_ticks = ble_gatt_ms_to_ticks(BLE_GATT_STATUS_NOTIFY_MS);
}
#endif

/*
 * 简介：有限尝试提交一个通道的通知。
 * 输入：channel_id为RESULT或STATUS通道；now为调用方tick参考值，检查时重新采样。
 * 返回值：无。
 * 调用位置：仅BLE worker中的ble_gatt_step()。
 * 说明：每次最多调用一次SDK，不等待TX额度，不忙循环。
 *       不持有项目临界区调用SDK。
 *       SDK接纳不等于手机应用已经收到。
 */
static void ble_gatt_notify_one(ble_gatt_tx_channel_t channel_id,rt_tick_t now)
{
    ble_gatt_tx_ticket_t ticket = {0};
    ble_gatt_channel_state_t *channel;

    watch_ble_gatt_value_t kind;
    rt_base_t level;

    rt_tick_t retry_ticks;
    rt_tick_t status_interval_ticks;
    rt_tick_t status_stale_ticks;
    rt_tick_t result_wait_ticks;
    rt_tick_t completed_tick;

    uint16_t expected_length;
    int result;

    bool status_stale = false;
    bool same_connection;
    bool same_version;
    bool record_status_sent = false;
#ifdef RT_USING_FINSH
    bool simulated_no_credit;
#endif

    if ((uint32_t)channel_id >= (uint32_t)BLE_GATT_TX_COUNT)
    {
        return;
    }

    kind = (channel_id == BLE_GATT_TX_RESULT) ? WATCH_BLE_GATT_RESULT : WATCH_BLE_GATT_STATUS;

    expected_length = (channel_id == BLE_GATT_TX_RESULT) ? BLE_PROTOCOL_RESULT_BYTES : BLE_PROTOCOL_STATUS_BYTES;

    retry_ticks = ble_gatt_ms_to_ticks(BLE_GATT_TX_RETRY_MS);

    status_interval_ticks = ble_gatt_ms_to_ticks(BLE_GATT_STATUS_NOTIFY_MS);

    status_stale_ticks = ble_gatt_ms_to_ticks(BLE_GATT_STATUS_STALE_MS);

    result_wait_ticks = ble_gatt_ms_to_ticks(BLE_GATT_RESULT_TX_WAIT_MS);

    /*
     * 第一阶段：检查共享状态，复制独立发送票据。
     */
    level = rt_hw_interrupt_disable();

    if (!ble_gatt_current_locked(g_ble.gatt.conn_idx) ||
        g_ble_gatt_worker.observed_epoch !=g_ble.gatt.conn_epoch)
    {
        rt_hw_interrupt_enable(level);
        return;
    }

    channel = &g_ble.gatt.channel[channel_id];

    if (!channel->subscribed || !channel->pending)
    {
        rt_hw_interrupt_enable(level);
        return;
    }

    now = rt_tick_get();

    /*
     * RESULT等待到期的处理不依赖是否还有TX额度。
     * 先解除过期发送占用，再考虑缓存及重试预算。
     */
    if (channel_id == BLE_GATT_TX_RESULT &&
        (rt_tick_t)(now - channel->pending_since) >=result_wait_ticks)
    {
#ifdef WATCH_BLE_HEALTH_ENABLED
        ble_health_tx_end_locked(channel_id, channel->health_tx.key,
                                 WATCH_BLE_HEALTH_TX_EXPIRED, now);
#endif
        channel->pending = false;
        channel->pending_since = 0U;

        g_ble.gatt_stats.tx_expired[channel_id]++;

        rt_hw_interrupt_enable(level);

        // 保留结果缓存和逻辑终态，不再调用command_finish。
        return;
    }

    if (!channel->cache_ready ||
        channel->length != expected_length ||
        channel->length > sizeof(ticket.data))
    {
        rt_hw_interrupt_enable(level);

        /*
         * 未调用发送接口，不虚构一次SDK拒绝。
         * RESULT仍受发送等待预算约束；
         * STATUS可由后续刷新重新建立合法缓存。
         */
        return;
    }

    ticket.conn_epoch = g_ble.gatt.conn_epoch;
    ticket.conn_idx = g_ble.gatt.conn_idx;
    ticket.revision = channel->revision;
#ifdef WATCH_BLE_HEALTH_ENABLED
    ticket.health_key = channel->health_tx.key;
#endif
    ticket.length = channel->length;

    memcpy(ticket.data,channel->data,ticket.length);

    rt_hw_interrupt_enable(level);

    /*
     * 第二阶段：检查worker独占的发送预算。
     * 这些字段不由回调修改，不需要临界区。
     */
    now = rt_tick_get();

    if (g_ble_gatt_worker.attempted[channel_id] &&
        (rt_tick_t)(now -g_ble_gatt_worker.last_attempt_tick[channel_id]) <
        retry_ticks)
    {
        return;
    }

    if (channel_id == BLE_GATT_TX_STATUS &&
        g_ble_gatt_worker.status_sent &&
        (rt_tick_t)(now - g_ble_gatt_worker.last_status_sent_tick) <
        status_interval_ticks)
    {
        return;
    }

    /*
     * 第三阶段：提交前再次复核票据。
     * 复制票据后，回调可能已经断连、关闭订阅或重新开启订阅。
     */
    level = rt_hw_interrupt_disable();

    channel = &g_ble.gatt.channel[channel_id];

    same_version =
        ble_gatt_current_locked(ticket.conn_idx) &&
        g_ble.gatt.conn_epoch == ticket.conn_epoch &&
        g_ble_gatt_worker.observed_epoch == ticket.conn_epoch &&
        channel->revision == ticket.revision &&
        channel->subscribed &&
        channel->pending &&
        channel->cache_ready &&
        channel->length == ticket.length;

    if (!same_version)
    {
        rt_hw_interrupt_enable(level);
        return;
    }

    now = rt_tick_get();

    /*
     * 准备期间也可能跨过RESULT截止时点，
     * 因此实际提交前再检查一次。
     */
    if (channel_id == BLE_GATT_TX_RESULT &&
        (rt_tick_t)(now - channel->pending_since) >=
        result_wait_ticks)
    {
#ifdef WATCH_BLE_HEALTH_ENABLED
        ble_health_tx_end_locked(channel_id, ticket.health_key,
                                 WATCH_BLE_HEALTH_TX_EXPIRED, now);
#endif
        channel->pending = false;
        channel->pending_since = 0U;

        g_ble.gatt_stats.tx_expired[channel_id]++;

        rt_hw_interrupt_enable(level);
        return;
    }

    if (channel_id == BLE_GATT_TX_STATUS)
    {
        status_stale =
            !g_ble.gatt.status_sampled ||
            (rt_tick_t)(now - g_ble.gatt.status_sample_tick) >=
            status_stale_ticks;
    }

    rt_hw_interrupt_enable(level);

    /*
     * 只降级本次发送副本。
     * 不修改共享缓存，不改变其revision。
     */
    if (status_stale)
    {
        ble_gatt_make_status_stale(ticket.data);
    }

    /*
     * 第四阶段：记录尝试时间并调用SDK。
     * 此时没有持有项目临界区。
     */
    now = rt_tick_get();

    g_ble_gatt_worker.attempted[channel_id] = true;
    g_ble_gatt_worker.last_attempt_tick[channel_id] = now;

#ifdef RT_USING_FINSH
    simulated_no_credit = channel_id == BLE_GATT_TX_RESULT &&
                          ble_task6_test_hold_credit(ticket.conn_epoch, now);
    if (simulated_no_credit)
    {
        result = 0;
    }
    else
#endif
    {
#ifdef RT_USING_FINSH
        /* RESULT的帧身份来自发送副本；STATUS也记录以排除响应歧义。 */
        watch_ble_trace_event_t tx =
        {
            .kind = WATCH_T7_TX_BEGIN,
            .conn_idx = ticket.conn_idx,
            .epoch = ticket.conn_epoch,
            .aux = channel_id == BLE_GATT_TX_RESULT ? 1U : 2U,
            .value = ticket.length
        };

        if (channel_id == BLE_GATT_TX_RESULT)
        {
            tx.request = (uint16_t)((uint16_t)ticket.data[2] |
                                   ((uint16_t)ticket.data[3] << 8));
        }

        uint32_t tx_sequence = ble_task7_trace_emit(tx);
#endif
        result = ble_port_notify(ticket.conn_idx,
                                kind,
                                ticket.data,
                                ticket.length);
#ifdef RT_USING_FINSH
        if (tx_sequence != 0U)
        {
            tx.kind = WATCH_T7_TX_RETURN;
            tx.ref = tx_sequence;
            tx.value = result;
            (void)ble_task7_trace_emit(tx);
        }
#endif
    }

    /*
     * 第五阶段：统一记录本次返回，再决定是否清除pending。
     */
    level = rt_hw_interrupt_disable();

    completed_tick = rt_tick_get();

#ifdef RT_USING_FINSH
    if (!simulated_no_credit)
#endif
    {
        g_ble.gatt_stats.tx_attempts[channel_id]++;
        g_ble.gatt_stats.last_tx_return[channel_id] = result;

        if (result == (int)ticket.length)
        {
            g_ble.gatt_stats.tx_accepted[channel_id]++;
        }
        else if (result == 0)
        {
            g_ble.gatt_stats.tx_no_credit[channel_id]++;
        }
        else
        {
            // 包括负值和不符合预期的其他正长度。
            g_ble.gatt_stats.tx_rejected[channel_id]++;
        }
    }

    channel = &g_ble.gatt.channel[channel_id];

    same_connection =
        ble_gatt_current_locked(ticket.conn_idx) &&
        g_ble.gatt.conn_epoch == ticket.conn_epoch &&
        g_ble_gatt_worker.observed_epoch == ticket.conn_epoch;

    same_version =
        same_connection &&
        channel->revision == ticket.revision &&
        channel->subscribed &&
        channel->pending &&
        channel->cache_ready &&
        channel->length == ticket.length;

    if (same_version)
    {
        if (result == (int)ticket.length)
        {
            // 只完成本次票据对应版本的发送等待。
#ifdef WATCH_BLE_HEALTH_ENABLED
            /* 只记 SDK 接纳。断连、退订或替换后的回执不能改写旧先结算结果。 */
            ble_health_tx_end_locked(channel_id, ticket.health_key,
                                     WATCH_BLE_HEALTH_TX_SDK_ACCEPTED, completed_tick);
#endif
            channel->pending = false;
            channel->pending_since = 0U;
        }
        else if (
            channel_id == BLE_GATT_TX_RESULT &&
            (rt_tick_t)(
                completed_tick - channel->pending_since) >=
                result_wait_ticks)
        {
            /*
             * SDK返回时已经达到发送等待预算。
             * 结束本轮等待，不改变业务结果。
             */
#ifdef WATCH_BLE_HEALTH_ENABLED
            ble_health_tx_end_locked(channel_id, ticket.health_key,
                                     WATCH_BLE_HEALTH_TX_EXPIRED, completed_tick);
#endif
            channel->pending = false;
            channel->pending_since = 0U;

            g_ble.gatt_stats.tx_expired[channel_id]++;
        }

        /*
         * 其余失败保持pending。
         * 下次调用仍须通过50ms重试预算。
         */
    }

    /*
     * STATUS只要在本连接成功提交过一次，就应该限频。
     * 即使期间revision改变，也不能当作“从未发送”。
     */
    record_status_sent =channel_id == BLE_GATT_TX_STATUS &&
                        result == (int)ticket.length &&
                        same_connection;

    rt_hw_interrupt_enable(level);

    if (record_status_sent)
    {
        g_ble_gatt_worker.status_sent = true;
        g_ble_gatt_worker.last_status_sent_tick =
            completed_tick;
#ifdef RT_USING_FINSH
        ble_task6_test_note_status(ticket.conn_epoch, completed_tick);
#endif
    }
}

/*
 * 简介：推进GATT采样和有限通知发送。
 * 输入：now为调用方tick参考值，调用子函数前重新采样。
 * 返回值：无。
 * 调用位置：BLE worker每轮，RX空闲和暂停消费时也执行。
 * 说明：只重置worker独占的采样、重试和限频状态；
 *       不清共享缓存、订阅、待发送状态或累计统计。
 */
static void ble_gatt_step(rt_tick_t now)
{
    uint32_t epoch = 0U;
    rt_base_t level;

    /*
     * 第一阶段：读取当前可用于GATT业务的连接代际。
     * 不可用时使用0，代表worker应退出旧连接的工作状态。
     */
    level = rt_hw_interrupt_disable();

    if (ble_gatt_current_locked(g_ble.gatt.conn_idx))
    {
        epoch = g_ble.gatt.conn_epoch;
    }

    rt_hw_interrupt_enable(level);

    /*
     * 第二阶段：连接代际变化时，重置worker自己的时间预算。
     * 此对象仅由worker访问，修改时不需要临界区。
     */
    if (g_ble_gatt_worker.observed_epoch != epoch)
    {
        /*
         * 新连接允许立即进行第一次状态采样，
         * 不沿用旧连接剩余的250ms等待。
         */
        g_ble_gatt_worker.status_poll_started = false;
        g_ble_gatt_worker.last_status_poll_tick = 0U;

        /*
         * 新连接不继承旧连接的发送重试时间。
         */
        memset(g_ble_gatt_worker.attempted,0,sizeof(g_ble_gatt_worker.attempted));

        memset(g_ble_gatt_worker.last_attempt_tick,0,sizeof(g_ble_gatt_worker.last_attempt_tick));

        /*
         * 新连接允许第一次STATUS通知及时提交，
         * 不沿用旧连接的1秒发送限频。
         */
        g_ble_gatt_worker.status_sent = false;
        g_ble_gatt_worker.last_status_sent_tick = 0U;

        g_ble_gatt_worker.config_poll_started = false;
        g_ble_gatt_worker.last_config_poll_tick = 0U;

        /*
         * 所有工作标志重置完成后，再提交已观察代际。
         * 不修改motion/time工作区；下一次获取成功后会覆盖，
         * 获取失败时build_status按返回值拒绝解释旧内容。
         */
        g_ble_gatt_worker.observed_epoch = epoch;
    }

    /*
     * 没有可用连接时，不采样、不发送。
     * 共享GATT状态由连接/故障回调负责清理。
     */
    if (epoch == 0U)
    {
        return;
    }

    /*
     * 第三阶段：按250ms预算刷新STATUS读取缓存。
     * 函数内部会再次检查连接，并在提交前复核代际。
     */
    now = rt_tick_get();
    ble_gatt_refresh_status(now);

    /*
     * 第四阶段：RESULT优先，每个通道本轮最多尝试一次。
     * 无TX额度时由后续worker循环重试，不在这里忙等待。
     *
     * 子函数内部继续检查连接代际、订阅、版本和时间预算。
     */
    ble_gatt_notify_one(BLE_GATT_TX_RESULT,rt_tick_get());

    ble_gatt_notify_one(BLE_GATT_TX_STATUS,rt_tick_get());

    // 配置状态只更新读取缓存。
    ble_gatt_refresh_config_status(rt_tick_get());
}
