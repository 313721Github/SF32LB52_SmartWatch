#include "ble_task7_trace.h"

#ifdef RT_USING_FINSH
#include <finsh.h>
#include <rthw.h>
#include <string.h>

#define WATCH_T7_TRACE_CAPACITY 80U
#define WATCH_T7_TRACE_SCHEMA   1U

typedef struct
{
    rt_tick_t tick;
    uint32_t sequence;
    watch_ble_trace_event_t event;
} watch_ble_trace_record_t;

static watch_ble_trace_record_t g_records[WATCH_T7_TRACE_CAPACITY];
static uint32_t g_count;
static uint32_t g_dropped;
static uint32_t g_sequence;
static rt_bool_t g_armed;

/*
 * 在调用上下文保存一条记录。回调不打印、不等待、不分配内存。
 * 缓冲满时保留前段并统计丢失；SDK与业务继续执行。
 */
uint32_t ble_task7_trace_emit(watch_ble_trace_event_t event)
{
    rt_base_t level = rt_hw_interrupt_disable();
    uint32_t sequence = 0U;

    if (g_armed)
    {
        if (g_count < WATCH_T7_TRACE_CAPACITY)
        {
            if (++g_sequence == 0U)
            {
                ++g_sequence;
            }

            sequence = g_sequence;
            g_records[g_count].tick = rt_tick_get();
            g_records[g_count].sequence = sequence;
            g_records[g_count].event = event;
            ++g_count;
        }
        else if (g_dropped != UINT32_MAX)
        {
            ++g_dropped;
        }
    }

    rt_hw_interrupt_enable(level);
    return sequence;
}

/*
 * Shell先冻结再导出；打印在临界区外。arm只重置诊断缓冲，
 * 与连接代际、队列、业务计数及SDK发送流程相互独立。
 */
static int ble_task7(int argc, char **argv)
{
    uint32_t count;
    uint32_t dropped;
    uint32_t index;
    rt_base_t level;

    if (argc == 2 && strcmp(argv[1], "arm") == 0)
    {
        level = rt_hw_interrupt_disable();
        g_count = 0U;
        g_dropped = 0U;
        g_armed = RT_TRUE;
        rt_hw_interrupt_enable(level);
        rt_kprintf("[T7] armed schema=%u tick_hz=%u capacity=%u\n",
                   WATCH_T7_TRACE_SCHEMA, RT_TICK_PER_SECOND, WATCH_T7_TRACE_CAPACITY);
        return 0;
    }

    if (argc != 2 || strcmp(argv[1], "dump") != 0)
    {
        rt_kprintf("ble_task7 arm | dump\n");
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();
    g_armed = RT_FALSE;
    count = g_count;
    dropped = g_dropped;
    rt_hw_interrupt_enable(level);

    rt_kprintf("[T7] frozen schema=%u tick_hz=%u count=%u dropped=%u\n",
               WATCH_T7_TRACE_SCHEMA, RT_TICK_PER_SECOND,
               (unsigned)count, (unsigned)dropped);

    for (index = 0U; index < count; ++index)
    {
        const watch_ble_trace_record_t *row = &g_records[index];
        const watch_ble_trace_event_t *ev = &row->event;

        rt_kprintf("[T7R] %u %u %u %u %u %u %d %u %u %u %02x%02x%02x%02x%02x%02x\n",
                   (unsigned)row->sequence, (unsigned)row->tick,
                   (unsigned)ev->kind, (unsigned)ev->conn_idx,
                   (unsigned)ev->epoch, (unsigned)ev->ref, (int)ev->value,
                   (unsigned)ev->request, (unsigned)ev->aux, (unsigned)ev->address_type,
                   (unsigned)ev->address[0], (unsigned)ev->address[1],
                   (unsigned)ev->address[2], (unsigned)ev->address[3],
                   (unsigned)ev->address[4], (unsigned)ev->address[5]);
    }

    rt_kprintf("[T7] end count=%u\n", (unsigned)count);
    return 0;
}

MSH_CMD_EXPORT(ble_task7, Arm or dump bounded BLE event trace);
#endif
