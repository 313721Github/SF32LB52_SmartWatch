#ifndef SMARTWATCH_BLE_PORT_H
#define SMARTWATCH_BLE_PORT_H

#include "ble_service_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

// 项目适配层的SDK调用位置标识，不是SDK原始API编号或错误码。
typedef enum
{
    WATCH_BLE_PORT_API_NONE = 0, // 尚未记录具体调用位置。
    WATCH_BLE_PORT_API_ENABLE,   // 发起协议栈启用的位置。
    WATCH_BLE_PORT_API_REGISTER, // 注册GATT测试服务的位置。
    WATCH_BLE_PORT_API_ADDRESS,  // 读取本机身份地址的位置。
    WATCH_BLE_PORT_API_NAME,     // 配置本机设备名称的位置。
    WATCH_BLE_PORT_API_ADV_INIT, // 初始化广播参数和相关资源的位置。
    WATCH_BLE_PORT_API_ADV_START // 请求启动广播的位置，不代表广播已经成功启动。
} watch_ble_port_api_t;


// 记录实际回调上下文。
// 应先判断是否处于ISR，不能把被中断线程的名称误称为回调执行线程。
// 该结构不是完整调用历史，具体采样和覆盖策略由记录函数决定。
typedef struct
{
    uint8_t seen;           // 是否已记录该类回调；为0时不解释其余上下文字段。
    uint8_t in_isr;         // 被记录的回调是否处于中断上下文。
    char thread_name[RT_NAME_MAX + 1]; // 线程名副本，额外预留NUL终止符；仅在线程上下文中解释。
} watch_ble_callback_context_t;

// SDK适配层诊断副本，用于定位参数异常、重复操作及实际调用上下文。
// 这些标志描述适配层观察到的事实，不替代服务生命周期和业务就绪判断。
typedef struct
{
    uint32_t malformed_events;          // SDK回调中被识别为参数、指针或长度异常的事件累计数。
    uint32_t duplicate_enable_attempts; // 被识别为重复启用协议栈的尝试次数。

    uint8_t enable_issued;              // 是否已发起SDK启用调用，不代表已收到READY。
    uint8_t registration_returned;      // 服务注册调用是否已经返回，不代表注册成功或手机已发现服务。
    uint8_t adv_initialized;            // 广播初始化是否已完成，不代表广播已经启动。

    watch_ble_port_api_t last_api; // 最近记录的SDK调用位置，不一定就是错误发生位置。
    watch_ble_callback_context_t callback[WATCH_BLE_CALLBACK_COUNT]; // 按回调类别索引的上下文记录，COUNT本身不能作有效下标。
} watch_ble_port_diag_t;

/* 以下均为项目新增封装，不是SDK已有函数。 */
rt_err_t ble_port_enable_once(watch_ble_error_t *error);
rt_err_t ble_port_register_probe(watch_ble_error_t *error);
rt_err_t ble_port_read_identity(uint8_t address[6],
                                watch_ble_error_t *error);
rt_err_t ble_port_start_advertising(watch_ble_error_t *error);

/* 普通线程查询；只复制内部诊断，不访问SDK或等待worker。 */
rt_err_t ble_port_get_diag(watch_ble_port_diag_t *diag);
//向SDK提交一份RESULT或STATUS通知
int ble_port_notify(uint8_t conn_idx,watch_ble_gatt_value_t kind,uint8_t *data,uint16_t length);
#ifdef __cplusplus
}
#endif

#endif
