#ifndef SMARTWATCH_BLE_SERVICE_H
#define SMARTWATCH_BLE_SERVICE_H

#include <rtthread.h>
#include "ble_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 项目worker的初始预算。
 * 不包括SDK线程、协议栈、属性数据库和专用内存池。
 */
#define WATCH_BLE_THREAD_STACK_SIZE       3072U
#define WATCH_BLE_THREAD_PRIORITY         21U
#define WATCH_BLE_THREAD_TIMESLICE        10U

/*
 * 项目观察READY的初始超时预算，不是SDK服务注册的取消超时。
 * 不能用它强行删除正在等待SDK响应的线程。
 */
#define WATCH_BLE_READY_TIMEOUT_MS        10000U

//建立BLE服务资源并启动唯一worker。
rt_err_t ble_service_init(void);
//取得BLE业务状态的一致性值副本。
rt_err_t ble_service_get_snapshot(watch_ble_snapshot_t *snapshot);
//取得BLE累计统计和当前队列状态副本。
rt_err_t ble_service_get_stats(watch_ble_stats_t *stats);
//按本次启动内的请求ID查询测试写入结果。
rt_err_t ble_service_get_result(uint32_t request_id, watch_ble_write_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* SMARTWATCH_BLE_SERVICE_H */