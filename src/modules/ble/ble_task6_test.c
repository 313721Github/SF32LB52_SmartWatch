#include "ble_task6_test.h"

#ifdef RT_USING_FINSH
#include "ble_protocol.h"

#include <finsh.h>
#include <rthw.h>
#include <stdlib.h>
#include <string.h>

#define TASK6_HOLD_MAX_MS 8000U

/* Shell配置及worker观测共享，统一在短临界区内访问。 */
static struct
{
    uint32_t hold_epoch;
    rt_tick_t hold_start;
    rt_tick_t hold_duration;
    uint32_t held_attempts;
    uint32_t status_epoch;
    uint32_t status_intervals;
    rt_tick_t status_last_tick;
    rt_tick_t status_min_gap;
} g_task6_test;

/*
 * 简介：在限定代际和时长内模拟RESULT发送无额度。
 * 输入：将要发送的连接代际和单调tick。
 * 返回值：true时由调用者使用软件返回0，跳过SDK调用。
 * 说明：仅RESULT worker调用。自然到期，默认关闭，模拟计数独立。
 */
bool ble_task6_test_hold_credit(uint32_t epoch, rt_tick_t now)
{
    bool held;
    rt_base_t level = rt_hw_interrupt_disable();

    held = epoch != 0U && g_task6_test.hold_epoch == epoch &&
           (rt_tick_t)(now - g_task6_test.hold_start) < g_task6_test.hold_duration;
    if (held)
    {
        g_task6_test.held_attempts++;
    }

    rt_hw_interrupt_enable(level);
    return held;
}

/*
 * 简介：记录同代际STATUS被SDK接纳的单调时间间隔。
 * 输入：连接代际和本次SDK调用返回时的单调tick。
 * 返回值：无。
 * 说明：仅worker调用，按代际重置间隔。该数据不代表手机收包时间。
 */
void ble_task6_test_note_status(uint32_t epoch, rt_tick_t submitted_tick)
{
    rt_tick_t gap;
    rt_base_t level = rt_hw_interrupt_disable();

    if (g_task6_test.status_epoch != epoch)
    {
        g_task6_test.status_epoch = epoch;
        g_task6_test.status_intervals = 0U;
        g_task6_test.status_min_gap = 0U;
    }
    else
    {
        gap = submitted_tick - g_task6_test.status_last_tick;
        if (g_task6_test.status_intervals == 0U || gap < g_task6_test.status_min_gap)
        {
            g_task6_test.status_min_gap = gap;
        }

        g_task6_test.status_intervals++;
    }

    g_task6_test.status_last_tick = submitted_tick;
    rt_hw_interrupt_enable(level);
}

#define T6_U(value) ((unsigned long)(value))

/*
 * 简介：将GATT、逻辑命令和RX观测按短行输出供主机采集。
 * 输入：无。
 * 返回值：无。
 * 说明：Shell线程调用，打印在临界区外进行。
 */
static void task6_print_stats(void)
{
    watch_ble_task6_sample_t sample;
    unsigned long held, active, rate_epoch, gaps, min_gap;
    rt_base_t level;

    ble_service_task6_sample(&sample);
    level = rt_hw_interrupt_disable();
    held = T6_U(g_task6_test.held_attempts);
    active = g_task6_test.hold_epoch != 0U &&
             g_task6_test.hold_epoch == sample.epoch && sample.connected &&
             (rt_tick_t)(rt_tick_get() - g_task6_test.hold_start) < g_task6_test.hold_duration;
    rate_epoch = T6_U(g_task6_test.status_epoch);
    gaps = T6_U(g_task6_test.status_intervals);
    min_gap = T6_U(g_task6_test.status_min_gap);
    rt_hw_interrupt_enable(level);

    rt_kprintf("[T6] epoch=%lu idx=%u connected=%u ready=%u advertising=%u\n",
               T6_U(sample.epoch), (unsigned int)sample.conn_idx, (unsigned int)sample.connected,
               (unsigned int)sample.ready, (unsigned int)sample.advertising);
    rt_kprintf("[T6] result_sub=%u status_sub=%u result_pending=%u status_pending=%u\n",
               (unsigned int)sample.result_subscribed, (unsigned int)sample.status_subscribed,
               (unsigned int)sample.result_pending, (unsigned int)sample.status_pending);
    rt_kprintf("[T6] calls=%lu accepted=%lu invalid=%lu rejected=%lu queued=%lu processing=%lu\n",
               T6_U(sample.calls), T6_U(sample.accepted), T6_U(sample.invalid), T6_U(sample.rejected),
               T6_U(sample.queued), T6_U(sample.processing));
    rt_kprintf("[T6] succeeded=%lu failed=%lu discarded=%lu\n",
               T6_U(sample.succeeded), T6_U(sample.failed), T6_U(sample.discarded));
    rt_kprintf("[T6] assembly=%u backend_pending=%u highest_id=%u dup=%lu old=%lu\n",
               (unsigned int)sample.assembly, (unsigned int)sample.backend_pending,
               (unsigned int)sample.highest_id, T6_U(sample.duplicates), T6_U(sample.old_ids));
    rt_kprintf("[T6] assembly_timeout=%lu backend=%lu terminal=%lu stale_terminal=%lu\n",
               T6_U(sample.assembly_timeouts), T6_U(sample.backend_accepted),
               T6_U(sample.terminals), T6_U(sample.stale_terminals));
    rt_kprintf("[T6] result_attempt=%lu result_tx=%lu result_nocredit=%lu result_reject=%lu result_expire=%lu\n",
               T6_U(sample.result_attempts), T6_U(sample.result_accepted), T6_U(sample.result_no_credit),
               T6_U(sample.result_rejected), T6_U(sample.result_expired));
    rt_kprintf("[T6] status_attempt=%lu status_tx=%lu status_nocredit=%lu status_reject=%lu\n",
               T6_U(sample.status_attempts), T6_U(sample.status_accepted), T6_U(sample.status_no_credit),
               T6_U(sample.status_rejected));
    rt_kprintf("[T6] hold=%lu held=%lu rate_epoch=%lu gaps=%lu min_gap=%lu wait_ticks=%lu rate_ticks=%lu\n",
               active, held, rate_epoch, gaps, min_gap, T6_U(sample.result_wait_ticks),
               T6_U(sample.status_interval_ticks));
}

/*
 * 简介：直接核对V1编解码的固定向量和失败输出。
 * 输入：无。
 * 返回值：失败用例数，0表示通过。
 * 说明：只调用纯编解码函数，不提交校时或UI命令。
 */
static unsigned int task6_codec_selftest(void)
{
    static const uint8_t header_only[] = {1, 1, 10, 0, 4, 0, 0, 0};
    static const uint8_t first[] = {1, 1, 1, 0, 4, 0, 0, 0, 0x80};
    static const uint8_t utc_low[] = {0x80, 0x43, 0x6D, 0x38};
    static const uint8_t utc_high[] = {0xFF, 0x56, 0x86, 0xF4};
    static const uint8_t utc_bad[] = {0, 0x57, 0x86, 0xF4};
    static const uint8_t expected_result[16] = {1, 0x81, 1, 0, 1, 0, 0, 0, 3, 0, 0, 0, 2};
    static const uint8_t expected_status[20] = {
        1, 0x82, 0x17, 0, 0x80, 0x43, 0x6D, 0x38, 8, 7, 6, 5, 4, 3, 2, 1, 0xFF, 0xFF, 0xFF, 0xFF
    };
    static const uint8_t expected_stale[20] = {1, 0x82, 0x60, 0};
    ble_protocol_fragment_t fragment;
    ble_protocol_command_t command;
    const ble_protocol_result_t result = {1, 1, BLE_PROTOCOL_RESULT_TIME_OK, 3, 2};
    ble_protocol_status_t status = {
        7, BLE_PROTOCOL_UTC_MIN, UINT64_C(0x0102030405060708), UINT64_C(4294967296)
    };
    uint8_t output[20];
    unsigned int passed = 0U;
    unsigned int failures = 0U;
    size_t index;
    bool unchanged = true;

#define TASK6_CHECK(expr) do { if (expr) { passed++; } else { failures++; \
    rt_kprintf("[T6][FAIL] vector_line=%u\n", (unsigned int)__LINE__); } } while (0)

    TASK6_CHECK(ble_protocol_decode_fragment(header_only, sizeof(header_only), &fragment) ==
                BLE_PROTOCOL_CODEC_BAD_LENGTH && !fragment.header_present &&
                fragment.request_id == 0U && fragment.data == NULL);
    TASK6_CHECK(ble_protocol_decode_fragment(first, sizeof(first), &fragment) ==
                BLE_PROTOCOL_CODEC_OK && fragment.data_length == 1U && fragment.data[0] == 0x80U);
    TASK6_CHECK(ble_protocol_decode_command(1, 1, utc_low, sizeof(utc_low), &command) ==
                BLE_PROTOCOL_CODEC_OK && command.payload.utc_seconds == BLE_PROTOCOL_UTC_MIN);
    TASK6_CHECK(ble_protocol_decode_command(1, 1, utc_high, sizeof(utc_high), &command) ==
                BLE_PROTOCOL_CODEC_OK && command.payload.utc_seconds == BLE_PROTOCOL_UTC_MAX);
    TASK6_CHECK(ble_protocol_decode_command(1, 1, utc_bad, sizeof(utc_bad), &command) ==
                BLE_PROTOCOL_CODEC_UTC_RANGE);
    TASK6_CHECK(ble_protocol_encode_result(&result, output, sizeof(output)) == BLE_PROTOCOL_CODEC_OK &&
                memcmp(output, expected_result, sizeof(expected_result)) == 0);
    TASK6_CHECK(ble_protocol_encode_status(&status, output, sizeof(output)) == BLE_PROTOCOL_CODEC_OK &&
                memcmp(output, expected_status, sizeof(expected_status)) == 0);
    status.flags |= BLE_PROTOCOL_STATUS_TIME_STALE | BLE_PROTOCOL_STATUS_MOTION_STALE;
    TASK6_CHECK(ble_protocol_encode_status(&status, output, sizeof(output)) == BLE_PROTOCOL_CODEC_OK &&
                memcmp(output, expected_stale, sizeof(expected_stale)) == 0);

    memset(output, 0xA5, sizeof(output));
    TASK6_CHECK(ble_protocol_encode_result(&result, output, 15U) == BLE_PROTOCOL_CODEC_NO_SPACE);
    TASK6_CHECK(ble_protocol_encode_status(&status, output, 19U) == BLE_PROTOCOL_CODEC_NO_SPACE);
    for (index = 0U; index < sizeof(output); index++)
    {
        unchanged = unchanged && output[index] == 0xA5U;
    }
    TASK6_CHECK(unchanged);

#undef TASK6_CHECK
    rt_kprintf("[T6][SELF] pass=%u fail=%u\n", passed, failures);
    return failures;
}

/*
 * 简介：执行任务06诊断、向量校验及有时限的软件额度注入。
 * 输入：Shell参数 stats、selftest、hold <毫秒> 或 off。
 * 返回值：0表示成功，其他值表示参数、状态或向量错误。
 * 说明：hold只影响当前代际的RESULT，每次最多8秒。off随时可清理。
 */
static int ble_task6(int argc, char **argv)
{
    int rc = -RT_EINVAL;

    if (argc == 2 && strcmp(argv[1], "stats") == 0)
    {
        task6_print_stats();
        rc = RT_EOK;
    }
    else if (argc == 2 && strcmp(argv[1], "selftest") == 0)
    {
        rc = task6_codec_selftest() == 0U ? RT_EOK : -RT_ERROR;
    }
    else if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        g_task6_test.hold_epoch = 0U;
        rt_hw_interrupt_enable(level);
        rc = RT_EOK;
    }
    else if (argc == 3 && strcmp(argv[1], "hold") == 0)
    {
        char *end;
        unsigned long ms = strtoul(argv[2], &end, 10);
        watch_ble_task6_sample_t sample;
        rt_tick_t duration;

        if (*end == '\0' && end != argv[2] && ms > 0U && ms <= TASK6_HOLD_MAX_MS)
        {
            ble_service_task6_sample(&sample);
            duration = rt_tick_from_millisecond((rt_int32_t)ms);
            rc = -RT_EBUSY;
            if (sample.connected && sample.result_subscribed && !sample.result_pending && duration > 0U)
            {
                rt_base_t level = rt_hw_interrupt_disable();
                g_task6_test.hold_epoch = sample.epoch;
                g_task6_test.hold_start = rt_tick_get();
                g_task6_test.hold_duration = duration;
                rt_hw_interrupt_enable(level);
                rc = RT_EOK;
            }
        }
    }

    rt_kprintf("[T6][END] rc=%d\n", rc);
    return rc;
}

MSH_CMD_EXPORT(ble_task6, Task06 codec GATT statistics and bounded RESULT credit test);
#endif
