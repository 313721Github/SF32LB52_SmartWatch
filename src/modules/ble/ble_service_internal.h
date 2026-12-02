#ifndef SMARTWATCH_BLE_SERVICE_INTERNAL_H
#define SMARTWATCH_BLE_SERVICE_INTERNAL_H

#include "ble_types.h"
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 初始化降级专用测试开关，正常固件必须为0。
 * 为1时，每次启动均抑制项目接纳READY。
 * 不代表SDK或LCPU实际启动失败。
 */
#ifndef WATCH_BLE_INIT_TEST_DROP_READY
#define WATCH_BLE_INIT_TEST_DROP_READY 0
#endif

#if (WATCH_BLE_INIT_TEST_DROP_READY != 0) && \
    (WATCH_BLE_INIT_TEST_DROP_READY != 1)
#error "WATCH_BLE_INIT_TEST_DROP_READY must be 0 or 1"
#endif

/*
 * 项目内部GATT数据类别。
 * 不是属性表索引、UUID或实际ATT句柄。
 */
typedef enum
{
    WATCH_BLE_GATT_RESULT = 0,    // 最近一条逻辑命令结果，固定16字节。
    WATCH_BLE_GATT_STATUS,        // 时间与运动状态，固定20字节。
    WATCH_BLE_GATT_RESULT_CCCD,   // 结果通知订阅配置，固定2字节。
    WATCH_BLE_GATT_STATUS_CCCD,   // 状态通知订阅配置，固定2字节。
    WATCH_BLE_GATT_CONFIG_STATUS  // 配置状态，固定20字节。
} watch_ble_gatt_value_t;

// SDK事件经过适配后形成的项目内部控制事件。
// 这些枚举值是项目自定义标识，不是SDK事件编号或HCI事件编号。
typedef enum
{
    WATCH_BLE_CTRL_READY = 0,   // SDK报告协议栈就绪；不代表GATT服务、广播和订阅均已准备好。
    WATCH_BLE_CTRL_CONNECTED,   // SDK报告连接建立，携带相应连接信息。
    WATCH_BLE_CTRL_DISCONNECTED,// SDK报告连接断开，用于更新连接事实并处理旧连接请求。
    WATCH_BLE_CTRL_MTU,         // SDK报告ATT MTU相关变化，更新对应连接的MTU记录。
    WATCH_BLE_CTRL_CONN_PARAM,  // SDK报告连接参数，更新连接间隔、延迟和监督超时等信息。
    WATCH_BLE_CTRL_ADV_STARTED, // 广播启动结果事件，是否成功需结合对应SDK状态解释。
    WATCH_BLE_CTRL_ADV_STOPPED, // 广播停止事件，具体原因按对应SDK定义解释。
    WATCH_BLE_CTRL_FAULT        // 适配层报告的项目故障，详细信息由error字段提供。
} watch_ble_control_kind_t;

// SDK控制事件转换后的项目内部数据结构。
// 只保存必要值副本，不保存SDK事件缓冲指针。
// 各字段仅在对应kind下解释，并非每个事件都具有全部字段。
// 适配层应校验SDK事件长度，再逐项赋值，不能直接强转SDK事件指针。
typedef struct
{
    watch_ble_control_kind_t kind; // 项目内部事件类型，决定本次哪些字段有效。
    rt_tick_t tick;               // 适配层记录事件时的单调tick，不是日历时间或空口发生时刻。

    uint8_t conn_idx; // SDK连接索引，用于标识事件关联的连接；索引可能在后续连接中复用。
    uint16_t mtu;    // ATT MTU相关事件携带的值，包含ATT协议开销，不等于业务载荷长度。

    uint16_t interval;    // SDK原始连接间隔，单位1.25ms；换算毫秒时应保留小数精度。
    uint16_t latency;     // 连接延迟参数，表示允许Peripheral跳过的连接事件数量，不是毫秒。
    uint16_t supervision; // SDK原始连接监督超时，单位10ms，用于链路失联检测。

    uint8_t peer_addr_type; // SDK报告的对端地址类型，按SDK枚举定义解释。
    uint8_t peer_addr[6];   // 对端地址的6字节副本，显示时遵循SDK的字节顺序约定。
    uint8_t role;           // SDK报告的本机连接角色，按SDK定义解释，不自行假设数值含义。

    uint8_t status; // 对应事件的SDK原始状态；只按产生它的API和事件定义解释。
    uint8_t reason; // 断连或广播停止等事件的原始原因码，不同事件的原因码不能混用。

    watch_ble_error_t error; // WATCH_BLE_CTRL_FAULT使用，保存错误阶段、项目错误及有效SDK状态。
} watch_ble_control_event_t;

// 项目统计使用的SDK回调类别，不是SDK原始事件编号。
typedef enum
{
    WATCH_BLE_CALLBACK_EVENT = 0, // 通用BLE事件回调，例如READY、连接和断连事件。
    WATCH_BLE_CALLBACK_GET,       // GATT属性读取回调，用于向客户端提供属性值。
    WATCH_BLE_CALLBACK_SET,       // GATT属性写入回调，用于接收并校验客户端写入的数据。
    WATCH_BLE_CALLBACK_ADV,       // 广播相关回调，例如广播启动结果和停止事件。
    WATCH_BLE_CALLBACK_COUNT      // 有效回调类别的数量，用于数组容量或越界检查，不是实际回调类别。
} watch_ble_callback_kind_t;

// SDK set回调的临时输入视图。
// 适配层将SDK写入参数整理成此结构，再传给ble_service_receive_write()。
// data仍属于SDK，仅在本次receive_write调用期间借用；服务不得保存该指针。
// 接收成功时，服务应已将有效数据复制到项目拥有的存储中。
typedef struct
{
    uint8_t conn_idx;        // 本次写入关联的SDK连接索引，服务还需检查当前连接及代际。
    watch_ble_write_target_t target; // 适配层根据属性索引识别的写入目标，不根据载荷猜测。
    uint8_t attribute_valid; // 属性目标检查结果：非0表示目标属性符合项目接收要求，不代表数据内容合法。
    uint16_t offset;         // 本次写入在属性值中的字节偏移；若业务不支持偏移写入，应明确拒绝非0值。
    uint16_t length;         // 本次输入数据的字节数，须检查是否符合业务长度和有限容量要求。
    const uint8_t *data;     // 指向SDK写入缓冲的只读借用指针；const不代表其生命周期得到延长。
} watch_ble_write_input_t;


// 保存SDK控制事件形成的项目事实。
void ble_service_note_control(const watch_ble_control_event_t *event);
//非阻塞受理一次测试写入
rt_err_t ble_service_receive_write( const watch_ble_write_input_t *input, uint32_t *request_id);
//登记回调次数和最大软件耗时。
void ble_service_note_callback(watch_ble_callback_kind_t kind, rt_tick_t start_tick);

//复制当前连接可读取的GATT值。
uint16_t ble_service_copy_gatt_value(uint8_t conn_idx,watch_ble_gatt_value_t kind,uint8_t *out,size_t capacity);
//保存当前连接的通知订阅事实并提醒worker。
rt_err_t ble_service_set_subscription(uint8_t conn_idx,watch_ble_gatt_value_t kind,bool enabled);

//内部测试与诊断契约
#define WATCH_BLE_TEST_MAX_PAUSE_S       60U  // 暂停RX消费的最长允许时间，单位秒。
#define WATCH_BLE_TEST_MAX_SUPPRESS      32U  // 单次测试配置允许跳过唤醒的最大次数。
#define WATCH_BLE_TEST_SUPPRESS_TTL_S    60U  // 跳过唤醒配置的最长有效期，单位秒。

typedef enum
{
    WATCH_BLE_TEST_OFF = 0,       // 关闭故障注入，恢复正常处理；累计统计的清理策略由接口约定。
    WATCH_BLE_TEST_PAUSE_RX,      // 有限时间暂停worker消费写入队列，不等于停止SDK接收或断开连接。
    WATCH_BLE_TEST_SUPPRESS_WAKE, // 有限次数、有限时间跳过唤醒发送，用于验证worker兜底检查。
    WATCH_BLE_TEST_COUNT          // 测试类型数量及合法范围上界，不是可执行的测试类型。
} watch_ble_test_kind_t;

/*
 * 测试状态副本。
 * generation仅关联测试配置，不与手机写入request_id混用。
 */
typedef struct
{
    uint32_t generation; // 测试配置代际，用于区分不同轮次的注入配置，不表示手机请求编号。

    uint8_t pause_active;     // RX消费暂停是否有效；实际消费判断还需检查是否到期。
    rt_tick_t pause_deadline; // 暂停截止的单调tick，仅在pause_active非0时解释，不是剩余秒数。

    uint8_t suppress_active;     // 跳过唤醒配置是否有效，仍受截止时间和剩余次数限制。
    rt_tick_t suppress_deadline; // 跳过唤醒配置的截止单调tick，仅在suppress_active非0时解释。
    uint32_t suppress_remaining; // 本轮配置剩余可跳过的唤醒次数，不是累计跳过次数。

    // 软件主动跳过唤醒的次数，与真实RT发送失败分开统计。
    uint32_t suppressed_control; // 按控制事实路径归类的累计跳过次数，不表示控制事实被丢弃。
    uint32_t suppressed_rx;      // 按RX请求路径归类的累计跳过次数，不表示已受理请求被删除。
} watch_ble_test_status_t;

/*
 * 单次临界区取得内部计数及测试状态。
 * stats与pending_records来自同一个采样窗口。
 */
typedef struct
{
    watch_ble_stats_t stats; // 服务统计的一致性副本，包含累计计数、当前排队/处理数量及峰值。

    uint32_t fact_sequence;          // 控制事实更新序号，用于识别事实变化，不等于SDK事件总数。
    uint8_t resources_ready;        // 项目资源就绪标志，不代表SDK READY、广播或连接已经完成。
    uint8_t accept_writes;          // 服务级写入准入开关，受理时仍需检查连接、故障及容量。
    uint8_t registration_attempted; // 本次启动是否已尝试服务注册，不表示注册已经成功。

    uint16_t rx_head;  // 请求ID环形队列的下一读取位置，合法范围为0到容量减1。
    uint16_t rx_tail;  // 请求ID环形队列的下一写入位置，合法范围为0到容量减1。
    uint16_t rx_count; // 当前等待消费的请求数，不包含worker已经取出的处理中请求。

    uint32_t retained_records; // 结果槽中保留的有效记录数，包含PENDING及尚未淘汰的终态记录。
    uint32_t pending_records;  // 结果槽中PENDING记录数，包含排队和处理中的请求。
    uint32_t rx_wake_failures; // RX路径真实唤醒发送失败的累计次数，不包含测试主动跳过的次数。

    // 项目已接纳的READY锁存标志；测试抑制时可以收到READY但不置位。
    uint8_t fact_ready;       // 回调侧已经观察到SDK READY的锁存标志，不因普通断连清零。
    uint8_t fact_connected;   // 回调侧当前连接是否有效，不代表订阅或业务协议已经就绪。
    uint8_t fact_conn_idx;    // 当前连接的SDK索引，仅在fact_connected非0时解释。
    uint32_t fact_conn_epoch; // 连接代际，用于区分复用相同连接索引的不同连接；断连后可保留。

    uint16_t interval;    // 当前连接间隔的SDK原始值，单位1.25ms，仅在连接有效时解释。
    uint16_t latency;     // 当前连接允许Peripheral跳过的连接事件数量，不是毫秒。
    uint16_t supervision; // 当前连接监督超时的SDK原始值，单位10ms，仅在连接有效时解释。
    uint8_t disconnect_reason; // 最近保存的匹配连接断开原因，按SDK定义解释，不代表当前必然断连。

    watch_ble_test_status_t test; // 与本次内部计数同时取得的测试配置、剩余次数及累计跳过统计。

    /* 启动诊断副本，与运行中的pause/suppress测试分开。 */
    uint8_t init_drop_ready;       // 当前编译期开关，不是SDK状态。
    uint32_t init_ready_dropped;   // 实际被项目测试入口丢弃的READY数量。
    rt_tick_t init_ready_timeout_elapsed_ticks;
    // 进入READY超时分支时的实际等待耗时；未发生该超时时为0。
} watch_ble_service_debug_t;

//设置一次有限测试配置。
rt_err_t ble_service_test_set(watch_ble_test_kind_t kind, uint32_t value, uint32_t *generation);

//取得一致的内部诊断副本。
rt_err_t ble_service_get_debug(watch_ble_service_debug_t *debug);

#ifdef __cplusplus
}
#endif

#endif
