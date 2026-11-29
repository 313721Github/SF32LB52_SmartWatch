#ifndef WATCH_BLE_TASK7_TRACE_H
#define WATCH_BLE_TASK7_TRACE_H

#include <rtthread.h>
#include <stdint.h>

#ifdef RT_USING_FINSH
typedef enum
{
    WATCH_T7_GAP_UP = 1,
    WATCH_T7_GAP_DOWN,
    WATCH_T7_SIBLES_UP,
    WATCH_T7_FACT_UP,
    WATCH_T7_FACT_DOWN,
    WATCH_T7_TX_BEGIN,
    WATCH_T7_TX_RETURN,
    WATCH_T7_TX_RESPONSE
} watch_ble_trace_kind_t;

/* SDK原始事件的代际未知，保留为0；业务记录使用项目代际。 */
typedef struct
{
    uint32_t epoch;
    uint32_t ref;
    int32_t value;
    uint16_t request;
    uint8_t kind;
    uint8_t conn_idx;
    uint8_t aux;
    uint8_t address_type;
    uint8_t address[6];
} watch_ble_trace_event_t;

uint32_t ble_task7_trace_emit(watch_ble_trace_event_t event);
#endif

#endif
