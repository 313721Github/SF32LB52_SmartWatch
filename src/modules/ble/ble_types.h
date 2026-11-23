#ifndef SMARTWATCH_BLE_TYPES_H
#define SMARTWATCH_BLE_TYPES_H

#include <stdint.h>
#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 项目侧数据结构版本，不是手机协议版本或SDK版本。 */
#define WATCH_BLE_FORMAT_VERSION          1U

/*
 * 任务05只验证最小读写。
 * 20字节可在默认ATT MTU=23时完成普通特征写入。
 * 后续MTU变大，不自动放宽本任务的输入上限。
 */
#define WATCH_BLE_PROBE_MAX_LEN           20U

/* 普通测试写入使用独立有限队列；满时拒绝，不等待worker。 */
#define WATCH_BLE_RX_QUEUE_CAPACITY       8U

/*
 * 结果槽数量大于“8个排队请求+1个正在处理请求”。
 * 只允许淘汰已完成记录，不得覆盖仍为PENDING的记录。
 * 历史结果保留有限，不能把这里当成永久日志。
 */
#define WATCH_BLE_RESULT_CAPACITY         16U

#define WATCH_BLE_INVALID_CONN_IDX        UINT8_C(0xFF)

/*
 * 项目侧生命周期。
 * CONNECTED只表示已建立连接，不代表业务协议或订阅已准备好。
 */
// 项目侧BLE生命周期。
// CONNECTED只表示连接已建立，不代表业务协议、MTU协商或订阅已经准备好。
typedef enum
{
    WATCH_BLE_STATE_BOOT = 0,     // 初始状态，尚未启动项目侧BLE初始化流程。
    WATCH_BLE_STATE_STARTING,     // 正在启动BLE，准备资源并发起协议栈启用。
    WATCH_BLE_STATE_WAIT_READY,   // 已进入等待阶段，等待SDK异步报告协议栈就绪。
    WATCH_BLE_STATE_REGISTERING,  // 正在注册GATT服务，尚未确认注册完成。
    WATCH_BLE_STATE_ADV_STARTING, // 正在准备或启动广播，尚未确认广播生效。
    WATCH_BLE_STATE_ADVERTISING,  // 已确认处于广播状态，等待手机等中央设备连接。
    WATCH_BLE_STATE_CONNECTED,    // 已建立连接；业务就绪和订阅状态需另外判断。
    WATCH_BLE_STATE_FAULT         // 生命周期进入故障状态，具体原因由错误阶段和错误码说明。
} watch_ble_state_t;

/* 用于解释当前等待位置和最后错误发生位置。 */
// BLE流程阶段，用于标识当前执行或等待的位置，以及最后一次错误发生的位置。
// 它与生命周期状态配合使用，不单独表示某项操作已经成功。
typedef enum
{
    WATCH_BLE_STAGE_NONE = 0,           // 尚未进入具体阶段，或当前没有指定阶段。
    WATCH_BLE_STAGE_RESOURCE_INIT,      // 初始化项目侧资源，例如线程、队列和同步对象。
    WATCH_BLE_STAGE_STACK_ENABLE,       // 调用SDK接口，发起蓝牙协议栈启用。
    WATCH_BLE_STAGE_WAIT_READY,         // 等待SDK异步READY事件，确认协议栈就绪。
    WATCH_BLE_STAGE_SERVICE_REGISTER,   // 注册GATT服务及相关特征，处理注册结果。
    WATCH_BLE_STAGE_ADV_INIT,           // 初始化广播参数、广播数据及相关上下文。
    WATCH_BLE_STAGE_ADV_START,          // 发起广播启动，并处理启动结果。
    WATCH_BLE_STAGE_PROBE_PROCESS,      // 处理项目侧探测业务，定位该处理过程中发生的错误。
    WATCH_BLE_STAGE_COMMAND_PROCESS     // V1命令分片处理。
} watch_ble_stage_t;


// 项目错误与SDK状态分开保存。
// project_error使用RT-Thread错误码；SDK状态不得直接强转为RT-Thread错误码。
typedef struct
{
    watch_ble_stage_t stage; // 错误发生的处理阶段，用于定位失败位置。
    rt_err_t project_error;  // 项目层结果：RT_EOK表示成功，失败时保存对应RT-Thread错误码。

    uint8_t sdk_code_valid;  // SDK状态有效标志：0表示无有效状态，此时不解释sdk_code。
    uint32_t sdk_code;       // SDK原始状态码；仅在有效时，结合产生它的API及阶段解释。
} watch_ble_error_t;


// 一次已受理测试写入的执行状态。
// PENDING表示尚无终态：请求可能仍在队列中，也可能已经被worker取出处理。
// 受理成功不等于执行成功，最终结果由后续终态说明。
typedef enum
{
    WATCH_BLE_WRITE_PENDING = 0, // 已受理，等待处理或正在处理，尚未形成最终结果。
    WATCH_BLE_WRITE_SUCCEEDED,   // 已完成本项目定义的写入处理，并判定成功。
    WATCH_BLE_WRITE_FAILED,      // 写入处理失败，具体原因由关联错误信息说明。
    WATCH_BLE_WRITE_DISCARDED    // 请求已被明确丢弃，不再继续执行；丢弃原因应另行记录。
} watch_ble_write_state_t;

typedef enum
{
    WATCH_BLE_WRITE_TARGET_INVALID = 0, // 无效或不支持的写入目标，不能进入探测或命令处理路径。
    WATCH_BLE_WRITE_TARGET_PROBE,       // 任务05探测特征值，沿用最小测试写入处理，不解析为正式业务命令。
    WATCH_BLE_WRITE_TARGET_COMMAND      // 任务06命令特征值，载荷按V1分片协议解析并交给重组器。
} watch_ble_write_target_t;

// worker发布的业务快照。
// 除query_tick由查询时填写外，其余字段来自同一次一致性发布。
// 所有字段均为值副本，不包含SDK句柄、RT资源指针、手机数据指针或LVGL对象。
typedef struct
{
    uint32_t format_version; // 快照格式版本，供消费者识别字段契约。
    uint32_t publish_seq;    // 快照发布序号，用于判断是否产生了新的发布。

    watch_ble_state_t state; // 当前发布的BLE生命周期状态。
    watch_ble_stage_t stage; // 当前执行或等待的具体阶段，用于定位流程位置。

    uint8_t resource_ready;           // 项目资源和worker已建立，不代表协议栈已经就绪。
    uint8_t stack_ready;              // 已观察到SDK READY事件。
    uint8_t service_handle_available; // 注册接口已返回非空句柄，不单独等同于服务已完全可用。
    uint8_t advertising;              // 当前发布的广播标志，成功启动后置位，结束时应同步更新。
    uint8_t connected;                // 当前发布的连接标志，不代表订阅或业务协议已经准备好。

    // 仅connected为1时，解释conn_idx和mtu。
    // 每次新连接使用新的conn_epoch，避免复用连接索引时将旧请求用于新连接。
    uint8_t conn_idx;       // SDK连接索引；可能在后续连接中复用，不能单独作为连接唯一标识。
    uint16_t mtu;           // 当前连接记录的ATT MTU，包含ATT协议开销，不等于业务数据长度。
    uint32_t conn_epoch;    // 连接代际，配合conn_idx识别请求所属的连接。

    // 身份地址来自SDK/NVDS读取结果。
    // 它不等同于抓包确认的当前空口地址，启用隐私地址等机制时尤其需要区分。
    uint8_t identity_addr_valid; // 身份地址有效标志；为0时不解释identity_addr。
    uint8_t identity_addr[6];    // 身份地址原始6字节，显示时按SDK约定处理字节顺序。
    uint8_t own_addr_type;       // SDK配置使用的原始本机地址类型，按对应SDK定义解释。

    rt_tick_t state_enter_tick;   // 当前阶段起始的单调tick，用于计算等待或停留时长。
    rt_tick_t last_progress_tick; // 最近一次有效业务进展的单调tick，用于健康和停滞判断。
    uint32_t progress_seq;        // 有效业务进展序号，不应仅因worker循环或查询而递增。
    rt_tick_t query_tick;         // 查询时填写的单调tick，不属于worker原始发布时刻。

    watch_ble_error_t last_error; // 最近一次记录的错误信息，不应仅凭此字段判断当前生命周期状态。
} watch_ble_snapshot_t;


// 已受理写入的结果副本。
// request_id在本次启动内关联请求，0保留为无效值。
// data仅解释前length字节；二进制数据不要求以NUL结尾。
typedef struct
{
    uint32_t request_id; // 请求编号，用于关联受理记录和后续执行结果。
    uint32_t conn_epoch; // 接收请求时的连接代际，避免旧请求作用于新连接。
    uint8_t conn_idx;    // 接收请求时的SDK连接索引，应与conn_epoch配合使用。
    watch_ble_write_target_t target; // 本条写入对应的业务目标，出队后据此分发。

    watch_ble_write_state_t state; // 当前处理状态：待完成、成功、失败或丢弃。
    uint16_t length;               // data中的有效字节数，不得超过WATCH_BLE_PROBE_MAX_LEN。

    rt_tick_t received_tick;  // 接收请求时的单调tick，用于分析请求处理时序。
    rt_tick_t completed_tick; // 请求进入终态时的单调tick；PENDING时不解释。

    uint8_t data[WATCH_BLE_PROBE_MAX_LEN]; // 请求数据的独立副本，不依赖SDK原始缓冲的生命周期。
    watch_ble_error_t error;              // 本次请求关联的项目结果、错误阶段和SDK原始状态。
} watch_ble_write_result_t;

// 服务统计副本。
// 累计计数采用uint32_t，跨回绕计算差值时使用无符号减法。
// 当前值、峰值和累计计数应在同一个一致性窗口复制，避免统计闭合检查读到混合时刻。
typedef struct
{
    uint32_t init_attempts; // 初始化尝试次数，不等于初始化成功次数。
    uint32_t init_failures; // 初始化失败次数，具体失败位置由错误信息说明。
    uint32_t enable_calls;  // 调用协议栈启用接口的次数，不代表已收到READY。

    uint32_t ready_events;           // 收到SDK READY事件的次数。
    uint32_t duplicate_ready_events; // 被项目识别为重复READY的事件次数。

    uint32_t connected_events;    // 收到连接建立事件的次数，不等于当前连接数量。
    uint32_t disconnected_events; // 收到连接断开事件的次数。
    uint32_t mtu_events;          // 收到MTU相关事件的次数，不是当前MTU值。

    uint32_t adv_started_events; // 收到广播启动成功事件的次数。
    uint32_t adv_start_failures; // 广播启动失败次数。
    uint32_t adv_stopped_events; // 收到广播停止事件的次数。

    uint32_t get_calls; // 实际进入项目get读取回调的次数，不代表读取业务一定成功。

    // 只统计实际进入项目set回调的写入。
    // 被SDK提前拒绝、未进入项目回调的包，不计入write_calls。
    uint32_t write_calls;             // 项目set回调收到的写入总次数。
    uint32_t write_rejected_invalid;  // 因参数、长度或内容不合法而拒绝的次数。
    uint32_t write_rejected_state;    // 因当前服务或连接状态不允许而拒绝的次数。
    uint32_t write_rejected_full;     // 因接收队列或对应有限容量已满而拒绝的次数。
    uint32_t write_rejected_internal; // 因项目内部错误而拒绝的次数。
    uint32_t write_accepted;          // 已受理、进入后续处理流程的累计请求数。

    // 队列与处理状态：前两项是当前值，high_water是历史峰值。
    uint32_t write_queued;        // 当前已受理、仍在队列中等待worker处理的请求数。
    uint32_t write_processing;    // 当前已被worker取出、尚未形成终态的请求数。
    uint32_t rx_queue_high_water; // 接收队列占用的历史最高值，不是累计入队次数。

    // 已受理请求的累计终态；每个请求最终只能归入其中一项。
    uint32_t write_succeeded; // 已受理请求中，最终处理成功的累计数量。
    uint32_t write_failed;    // 已受理请求中，最终处理失败的累计数量。
    uint32_t write_discarded; // 已受理请求中，最终被明确丢弃的累计数量。

    // 控制事实先保存，再尝试唤醒worker。
    // 唤醒失败不代表READY、断连等控制事实已经丢失。
    uint32_t control_wake_failures; // 唤醒worker处理控制事实失败的累计次数。

    uint32_t last_accepted_id; // 最近一次受理的请求编号，0表示尚无有效编号。
    uint32_t last_completed_id; // 最近一次进入终态的请求编号，不只指成功请求。

    // 以下单位均为tick，不是微秒，也不是物理无线传输时延。
    rt_tick_t max_callback_ticks; // 回调处理耗时的历史最大值。
    rt_tick_t max_queue_wait_ticks; // 请求在队列中等待处理耗时的历史最大值。
    rt_tick_t max_process_ticks; // 请求从受理到进入终态耗时的历史最大值。
} watch_ble_stats_t;

#ifdef __cplusplus
}
#endif

#endif /* SMARTWATCH_BLE_TYPES_H */
