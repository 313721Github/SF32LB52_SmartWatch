#ifndef WATCH_BLE_SERVICE_HEALTH_H
#define WATCH_BLE_SERVICE_HEALTH_H

#include <rtthread.h>
#include "health_policy.h"

/* 项目发送等待的结束原因。SDK 接纳仅表示通知已交给 SDK。 */
typedef enum
{
    WATCH_BLE_HEALTH_TX_NONE = 0,
    WATCH_BLE_HEALTH_TX_SDK_ACCEPTED,
    WATCH_BLE_HEALTH_TX_EXPIRED,
    WATCH_BLE_HEALTH_TX_LINK_LOST,
    WATCH_BLE_HEALTH_TX_CCCD_OFF,
    WATCH_BLE_HEALTH_TX_SUPERSEDED,
    WATCH_BLE_HEALTH_TX_FAULT
} watch_ble_health_tx_end_t;

typedef struct
{
    health_terminal_t terminal;        // 原发送身份、期限和实际终态 tick。
    watch_ble_health_tx_end_t reason;  // 发送等待的实际结束原因。
    uint16_t protocol_id;              // RESULT 帧的协议 ID，STATUS 为 0。
} watch_ble_health_tx_terminal_t;

typedef struct
{
    watch_ble_health_tx_terminal_t last; // 与本轮观测选中的终态对应。
    uint32_t history_overwrites;          // 终态环覆盖旧记录的累计次数。
    uint16_t pending_protocol_id;         // 当前待发 RESULT 的协议 ID。
} watch_ble_health_tx_diag_t;

typedef struct
{
    uint32_t conn_epoch;      // 实时连接代际，断连后仍保留最后一代。
    rt_err_t error;           // BLE 故障的原项目错误码，无故障时为 RT_EOK。
    bool connected;           // 实时连接事实。
    bool result_subscribed;   // 当前连接是否订阅 RESULT。
    bool status_subscribed;   // 当前连接是否订阅 STATUS。
} watch_ble_health_link_t;

typedef struct
{
    health_observation_t rx;                 // ATT 写入的受理与本片处理。
    health_observation_t result_tx;          // RESULT 的 SDK 提交进展。
    health_observation_t status_tx;          // STATUS 的 SDK 提交进展。
    watch_ble_health_link_t link;             // 与三项进展同时复制的连接事实。
    watch_ble_health_tx_diag_t result_diag;   // RESULT 发送身份及归档证据。
    watch_ble_health_tx_diag_t status_diag;   // STATUS 发送身份及归档证据。
} watch_ble_health_snapshot_t;

/*
 * 简介：从同一临界区复制三个 BLE 健康观测和连接事实。
 * 输入：三个 open 为可空的旧待办身份，out 为非空可写输出。
 * 返回值：复制成功返回 RT_EOK，参数非法返回 -RT_EINVAL。
 * 说明：不改变队列或统计。服务故障通过 link.error 和各项观测状态表达。
 */
rt_err_t ble_service_health_read(const health_key_t *rx_open,
                                const health_key_t *result_open,
                                const health_key_t *status_open,
                                watch_ble_health_snapshot_t *out);

#endif
