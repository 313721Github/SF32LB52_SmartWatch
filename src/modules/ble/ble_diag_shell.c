#include "ble_service.h"
#include "ble_service_internal.h"
#include "ble_port.h"

#include <stdint.h>
#include <string.h>

#ifdef RT_USING_FINSH
#include <finsh.h>

static rt_err_t ble_diag_parse_u32(const char *text,
                                   uint32_t maximum,
                                   uint32_t *value);
static void ble_diag_help(void);
static int ble_diag_status(void);
static int ble_diag_stats(void);
static int ble_diag_debug(void);
static int ble_diag_result(uint32_t request_id);
static void ble_diag_selftest_case(const char *name,
                                   rt_bool_t pass,
                                   rt_err_t error,
                                   uint32_t *failures);
static int ble_diag_selftest(void);
static int ble_diag_fault(watch_ble_test_kind_t kind,
                           uint32_t value);
static int ble_diag(int argc, char **argv);

/*
 * 简介：严格解析十进制无符号整数。
 * 输入：text非空且非空串；value不可为空；maximum为允许上限。
 * 返回值：成功RT_EOK；格式或范围非法-RT_EINVAL。
 * 说明：拒绝正负号、空白、十六进制及尾随字符；失败不修改输出。
 */
static rt_err_t ble_diag_parse_u32(const char *text,
                                   uint32_t maximum,
                                   uint32_t *value)
{
    const char *cursor;
    uint32_t current = 0U;
    uint32_t digit;

    if (text == RT_NULL || value == RT_NULL || text[0] == '\0')
    {
        return -RT_EINVAL;
    }

    for (cursor = text; *cursor != '\0'; cursor++)
    {
        if (*cursor < '0' || *cursor > '9')
        {
            return -RT_EINVAL;
        }

        digit = (uint32_t)(*cursor - '0');

        if (current > maximum / 10U ||
            (current == maximum / 10U && digit > maximum % 10U))
        {
            return -RT_EINVAL;
        }

        current = current * 10U + digit;
    }

    *value = current;
    return RT_EOK;
}

/*
 * 简介：打印支持的命令及有限注入边界。
 * 输入：无。
 * 返回值：无。
 * 说明：Shell上下文；测试自动到期，off不清真实故障和历史计数。
 */
static void ble_diag_help(void)
{
    /*
     * 每次只打印一行命令。
     * 多个字符串字面量和换行仍属于同一次格式化，
     * 因此需要拆成独立调用，避免超过128字节日志缓冲。
     */
    rt_kprintf("Usage:\n");
    rt_kprintf("  ble_diag help\n");
    rt_kprintf("  ble_diag status\n");
    rt_kprintf("  ble_diag stats\n");
    rt_kprintf("  ble_diag debug\n");
    rt_kprintf("  ble_diag selftest\n");
    rt_kprintf("  ble_diag result <request_id>\n");
    rt_kprintf("  ble_diag fault off\n");
    rt_kprintf("  ble_diag fault pause_rx <seconds>\n");
    rt_kprintf("  ble_diag fault suppress_wake <count>\n");

    rt_kprintf(
        "[BLE][HELP] request_id=1..%lu decimal only\n",
        (unsigned long)UINT32_MAX);

    rt_kprintf(
        "[BLE][HELP] pause_rx=1..%lu seconds; "
        "suppress_wake=1..%lu attempts, ttl=%lu seconds\n",
        (unsigned long)WATCH_BLE_TEST_MAX_PAUSE_S,
        (unsigned long)WATCH_BLE_TEST_MAX_SUPPRESS,
        (unsigned long)WATCH_BLE_TEST_SUPPRESS_TTL_S);

    /*
     * 分别输出自动到期、暂停消费和自检范围说明。
     * 保留全部原有语义，每次调用只输出一条完整说明。
     */
    rt_kprintf(
        "[BLE][HELP] tests expire automatically; "
        "off preserves real faults and historical counters\n");

    rt_kprintf(
        "[BLE][HELP] pause blocks new dequeue only; "
        "in-flight processing may finish\n");

    rt_kprintf(
        "[BLE][HELP] selftest checks software contracts only; "
        "it does not verify radio or GATT interoperability\n");
}

/*
 * 简介：显示业务快照及SDK适配上下文。
 * 输入：无。
 * 返回值：查询成功返回0，失败返回对应错误。
 * 说明：两个接口分别提供一致性副本，不宣称同一时刻采样。
 */
static int ble_diag_status(void)
{
    watch_ble_snapshot_t snapshot;
    watch_ble_port_diag_t port;
    rt_err_t result;
    rt_tick_t state_age;
    rt_tick_t progress_age;
    uint32_t index;
    char thread_name[RT_NAME_MAX + 1];

    result = ble_service_get_snapshot(&snapshot);
    if (result != RT_EOK)
    {
        rt_kprintf("[BLE][STATUS] snapshot_error=%d\n", (int)result);
        return (int)result;
    }

    state_age =
        (rt_tick_t)(snapshot.query_tick - snapshot.state_enter_tick);

    progress_age =
        (rt_tick_t)(snapshot.query_tick - snapshot.last_progress_tick);

    rt_kprintf(
        "[BLE][STATUS] format=%lu publish_seq=%lu state=%lu stage=%lu\n",
        (unsigned long)snapshot.format_version,
        (unsigned long)snapshot.publish_seq,
        (unsigned long)snapshot.state,
        (unsigned long)snapshot.stage);

    rt_kprintf(
        "[BLE][STATUS] resource_ready=%u stack_ready=%u "
        "service_handle_available=%u\n",
        (unsigned int)snapshot.resource_ready,
        (unsigned int)snapshot.stack_ready,
        (unsigned int)snapshot.service_handle_available);

    rt_kprintf(
        "[BLE][STATUS] advertising=%u connected=%u "
        "conn_idx=%u epoch=%lu mtu=%u conn_fields_valid=%u\n",
        (unsigned int)snapshot.advertising,
        (unsigned int)snapshot.connected,
        (unsigned int)snapshot.conn_idx,
        (unsigned long)snapshot.conn_epoch,
        (unsigned int)snapshot.mtu,
        (unsigned int)(snapshot.connected != 0U));

    rt_kprintf(
        "[BLE][STATUS] identity_valid=%u own_addr_type=%u "
        "source=SDK/NVDS air_address_verified=0\n",
        (unsigned int)snapshot.identity_addr_valid,
        (unsigned int)snapshot.own_addr_type);

    rt_kprintf(
        "[BLE][STATUS] identity_raw[0..5]=%02X:%02X:%02X:%02X:%02X:%02X\n",
        (unsigned int)snapshot.identity_addr[0],
        (unsigned int)snapshot.identity_addr[1],
        (unsigned int)snapshot.identity_addr[2],
        (unsigned int)snapshot.identity_addr[3],
        (unsigned int)snapshot.identity_addr[4],
        (unsigned int)snapshot.identity_addr[5]);

    rt_kprintf(
        "[BLE][STATUS] query_tick=%lu state_enter_tick=%lu "
        "state_age_ticks=%lu tick_hz=%lu\n",
        (unsigned long)snapshot.query_tick,
        (unsigned long)snapshot.state_enter_tick,
        (unsigned long)state_age,
        (unsigned long)RT_TICK_PER_SECOND);

    rt_kprintf(
        "[BLE][STATUS] progress_seq=%lu last_progress_tick=%lu "
        "progress_age_ticks=%lu progress_valid=%u\n",
        (unsigned long)snapshot.progress_seq,
        (unsigned long)snapshot.last_progress_tick,
        (unsigned long)progress_age,
        (unsigned int)(snapshot.progress_seq != 0U));

    rt_kprintf(
        "[BLE][STATUS] error_stage=%lu project_error=%d "
        "sdk_code_valid=%u sdk_code=%lu sdk_hex=0x%08lX\n",
        (unsigned long)snapshot.last_error.stage,
        (int)snapshot.last_error.project_error,
        (unsigned int)snapshot.last_error.sdk_code_valid,
        (unsigned long)snapshot.last_error.sdk_code,
        (unsigned long)snapshot.last_error.sdk_code);

    result = ble_port_get_diag(&port);
    if (result != RT_EOK)
    {
        rt_kprintf("[BLE][PORT] query_error=%d\n", (int)result);
        return (int)result;
    }

    rt_kprintf("[BLE][PORT] sample=independent_from_snapshot\n");

    rt_kprintf(
        "[BLE][PORT] last_api=%lu enable_issued=%u "
        "registration_returned=%u adv_initialized=%u\n",
        (unsigned long)port.last_api,
        (unsigned int)port.enable_issued,
        (unsigned int)port.registration_returned,
        (unsigned int)port.adv_initialized);

    rt_kprintf(
        "[BLE][PORT] malformed_events=%lu duplicate_enable_attempts=%lu\n",
        (unsigned long)port.malformed_events,
        (unsigned long)port.duplicate_enable_attempts);

    rt_kprintf("[BLE][CONTEXT] kind_map=0:EVENT,1:GET,2:SET,3:ADV\n");

    for (index = 0U; index < WATCH_BLE_CALLBACK_COUNT; index++)
    {
        /*
         * 即使诊断记录出现终止符异常，打印仍保持有界。
         * selftest会独立检查原记录的终止符。
         */
        memcpy(thread_name,
               port.callback[index].thread_name,
               RT_NAME_MAX);

        thread_name[RT_NAME_MAX] = '\0';

        rt_kprintf(
            "[BLE][CONTEXT] kind=%lu seen=%u in_isr=%u thread=%s\n",
            (unsigned long)index,
            (unsigned int)port.callback[index].seen,
            (unsigned int)port.callback[index].in_isr,
            port.callback[index].seen == 0U
                ? "<unseen>"
                : (port.callback[index].in_isr != 0U
                    ? "<isr>"
                    : (thread_name[0] != '\0'
                        ? thread_name : "<unknown>")));
    }

    return 0;
}

/*
 * 简介：显示统计并核对受理和终态两条闭合等式。
 * 输入：无。
 * 返回值：查询和闭合正常返回0，否则返回错误。
 * 说明：全部检查只使用同一次get_stats取得的局部副本。
 */
static int ble_diag_stats(void)
{
    watch_ble_stats_t stats;
    rt_err_t result;
    uint32_t admission_sum;
    uint32_t terminal_sum;
    rt_bool_t admission_ok;
    rt_bool_t terminal_ok;

    result = ble_service_get_stats(&stats);
    if (result != RT_EOK)
    {
        rt_kprintf("[BLE][STATS] query_error=%d\n", (int)result);
        return (int)result;
    }

    admission_sum = stats.write_accepted;
    admission_sum += stats.write_rejected_invalid;
    admission_sum += stats.write_rejected_state;
    admission_sum += stats.write_rejected_full;
    admission_sum += stats.write_rejected_internal;

    terminal_sum = stats.write_queued;
    terminal_sum += stats.write_processing;
    terminal_sum += stats.write_succeeded;
    terminal_sum += stats.write_failed;
    terminal_sum += stats.write_discarded;

    admission_ok =
        (stats.write_calls == admission_sum) ? RT_TRUE : RT_FALSE;

    terminal_ok =
        (stats.write_accepted == terminal_sum) ? RT_TRUE : RT_FALSE;

    rt_kprintf(
        "[BLE][STATS] init_attempts=%lu init_failures=%lu enable_calls=%lu\n",
        (unsigned long)stats.init_attempts,
        (unsigned long)stats.init_failures,
        (unsigned long)stats.enable_calls);

    rt_kprintf(
        "[BLE][STATS] ready_events=%lu duplicate_ready_events=%lu\n",
        (unsigned long)stats.ready_events,
        (unsigned long)stats.duplicate_ready_events);

    rt_kprintf(
        "[BLE][STATS] connected_events=%lu disconnected_events=%lu "
        "mtu_events=%lu\n",
        (unsigned long)stats.connected_events,
        (unsigned long)stats.disconnected_events,
        (unsigned long)stats.mtu_events);

    rt_kprintf(
        "[BLE][STATS] adv_started_events=%lu adv_start_failures=%lu "
        "adv_stopped_events=%lu\n",
        (unsigned long)stats.adv_started_events,
        (unsigned long)stats.adv_start_failures,
        (unsigned long)stats.adv_stopped_events);

    rt_kprintf(
        "[BLE][STATS] get_calls=%lu write_calls=%lu write_accepted=%lu\n",
        (unsigned long)stats.get_calls,
        (unsigned long)stats.write_calls,
        (unsigned long)stats.write_accepted);

    rt_kprintf(
        "[BLE][STATS] rejected_invalid=%lu rejected_state=%lu "
        "rejected_full=%lu rejected_internal=%lu\n",
        (unsigned long)stats.write_rejected_invalid,
        (unsigned long)stats.write_rejected_state,
        (unsigned long)stats.write_rejected_full,
        (unsigned long)stats.write_rejected_internal);

    rt_kprintf(
        "[BLE][STATS] queued=%lu processing=%lu rx_queue_high_water=%lu\n",
        (unsigned long)stats.write_queued,
        (unsigned long)stats.write_processing,
        (unsigned long)stats.rx_queue_high_water);

    rt_kprintf(
        "[BLE][STATS] succeeded=%lu failed=%lu discarded=%lu\n",
        (unsigned long)stats.write_succeeded,
        (unsigned long)stats.write_failed,
        (unsigned long)stats.write_discarded);

    rt_kprintf(
        "[BLE][STATS] control_wake_failures=%lu "
        "last_accepted_id=%lu last_completed_id=%lu\n",
        (unsigned long)stats.control_wake_failures,
        (unsigned long)stats.last_accepted_id,
        (unsigned long)stats.last_completed_id);

    rt_kprintf(
        "[BLE][STATS] max_callback_ticks=%lu max_queue_wait_ticks=%lu "
        "max_process_ticks=%lu\n",
        (unsigned long)stats.max_callback_ticks,
        (unsigned long)stats.max_queue_wait_ticks,
        (unsigned long)stats.max_process_ticks);

    rt_kprintf(
        "[BLE][CHECK] admission=%u terminal=%u "
        "admission_sum=%lu terminal_sum=%lu\n",
        (unsigned int)admission_ok,
        (unsigned int)terminal_ok,
        (unsigned long)admission_sum,
        (unsigned long)terminal_sum);

    if (admission_ok == RT_FALSE || terminal_ok == RT_FALSE)
    {
        return -RT_ERROR;
    }

    return 0;
}

/*
 * 简介：显示队列、控制事实、结果槽和测试状态。
 * 输入：无。
 * 返回值：查询及不变量检查通过返回0，否则返回错误。
 * 说明：仅使用一次get_debug副本；生产事实与软件注入分行输出。
 */
static int ble_diag_debug(void)
{
    watch_ble_service_debug_t debug;
    rt_err_t result;
    uint32_t pending_sum;
    rt_bool_t pending_ok;
    rt_bool_t queue_ok;
    rt_bool_t bounds_ok;

    result = ble_service_get_debug(&debug);
    if (result != RT_EOK)
    {
        rt_kprintf("[BLE][DEBUG] query_error=%d\n", (int)result);
        return (int)result;
    }

    pending_sum =
        debug.stats.write_queued + debug.stats.write_processing;

    pending_ok =
        (debug.pending_records == pending_sum) ? RT_TRUE : RT_FALSE;

    queue_ok =
        ((uint32_t)debug.rx_count == debug.stats.write_queued)
        ? RT_TRUE : RT_FALSE;

    bounds_ok =
        (debug.rx_head < WATCH_BLE_RX_QUEUE_CAPACITY &&
         debug.rx_tail < WATCH_BLE_RX_QUEUE_CAPACITY &&
         debug.rx_count <= WATCH_BLE_RX_QUEUE_CAPACITY &&
         debug.stats.write_queued <= WATCH_BLE_RX_QUEUE_CAPACITY &&
         debug.stats.write_processing <= 1U &&
         debug.retained_records <= WATCH_BLE_RESULT_CAPACITY &&
         debug.pending_records <= debug.retained_records)
        ? RT_TRUE : RT_FALSE;

    rt_kprintf(
        "[BLE][DEBUG] resource_ready=%u accept_writes=%u "
        "registration_attempted=%u fact_sequence=%lu\n",
        (unsigned int)debug.resources_ready,
        (unsigned int)debug.accept_writes,
        (unsigned int)debug.registration_attempted,
        (unsigned long)debug.fact_sequence);

    rt_kprintf(
        "[BLE][DEBUG] head=%u tail=%u count=%u queued=%lu processing=%lu\n",
        (unsigned int)debug.rx_head,
        (unsigned int)debug.rx_tail,
        (unsigned int)debug.rx_count,
        (unsigned long)debug.stats.write_queued,
        (unsigned long)debug.stats.write_processing);

    rt_kprintf(
        "[BLE][DEBUG] retained_records=%lu pending_records=%lu "
        "rx_wake_failures=%lu\n",
        (unsigned long)debug.retained_records,
        (unsigned long)debug.pending_records,
        (unsigned long)debug.rx_wake_failures);

    rt_kprintf(
        "[BLE][FACT] ready=%u connected=%u conn_idx=%u epoch=%lu\n",
        (unsigned int)debug.fact_ready,
        (unsigned int)debug.fact_connected,
        (unsigned int)debug.fact_conn_idx,
        (unsigned long)debug.fact_conn_epoch);

    /*
     * 将连接参数与断开原因拆成三次短输出，
     * 避免单次格式化超过128字节日志缓冲。
     *
     * 所有字段仍来自上面取得的同一份debug副本；
     * 拆分打印不会重新读取服务状态，也不改变字段有效性语义。
     */
    rt_kprintf(
        "[BLE][FACT] conn_params_valid=%u interval_raw=%u "
        "interval_unit_us=1250\n",
        (unsigned int)(debug.fact_connected != 0U),
        (unsigned int)debug.interval);

    rt_kprintf(
        "[BLE][FACT] latency=%u supervision_raw=%u "
        "supervision_unit_ms=10\n",
        (unsigned int)debug.latency,
        (unsigned int)debug.supervision);

    rt_kprintf(
        "[BLE][FACT] disconnect_reason=0x%02X\n",
        (unsigned int)debug.disconnect_reason);

    rt_kprintf(
        "[BLE][TEST] source=software generation=%lu "
        "pause_active=%u pause_deadline=%lu\n",
        (unsigned long)debug.test.generation,
        (unsigned int)debug.test.pause_active,
        (unsigned long)debug.test.pause_deadline);

    rt_kprintf(
        "[BLE][TEST] source=software suppress_active=%u "
        "suppress_deadline=%lu suppress_remaining=%lu\n",
        (unsigned int)debug.test.suppress_active,
        (unsigned long)debug.test.suppress_deadline,
        (unsigned long)debug.test.suppress_remaining);

    rt_kprintf(
        "[BLE][TEST] source=software suppressed_control=%lu "
        "suppressed_rx=%lu\n",
        (unsigned long)debug.test.suppressed_control,
        (unsigned long)debug.test.suppressed_rx);
    /*
    * 启动测试与运行中的pause/suppress分开输出。
    * 两次打印均使用上面已经取得的debug副本。
    */
    rt_kprintf(
        "[BLE][INIT_TEST] source=software drop_ready=%u dropped=%lu\n",
        (unsigned int)debug.init_drop_ready,
        (unsigned long)debug.init_ready_dropped);

    rt_kprintf(
        "[BLE][INIT_TEST] timeout_elapsed_ticks=%lu tick_hz=%lu\n",
        (unsigned long)debug.init_ready_timeout_elapsed_ticks,
        (unsigned long)RT_TICK_PER_SECOND);

    rt_kprintf(
        "[BLE][CHECK] pending=%u queue=%u bounds=%u pending_sum=%lu\n",
        (unsigned int)pending_ok,
        (unsigned int)queue_ok,
        (unsigned int)bounds_ok,
        (unsigned long)pending_sum);

    if (pending_ok == RT_FALSE ||
        queue_ok == RT_FALSE ||
        bounds_ok == RT_FALSE)
    {
        return -RT_ERROR;
    }

    return 0;
}

/*
 * 简介：按ID显示仍被保留的请求记录。
 * 输入：request_id必须非0。
 * 返回值：找到合法记录返回0；不存在或记录异常返回对应错误。
 * 说明：PENDING不等于完成；不存在不等于业务失败。
 *       二进制载荷按长度输出，禁止按字符串解释。
 */
static int ble_diag_result(uint32_t request_id)
{
    watch_ble_write_result_t result;
    rt_err_t status;
    uint32_t index;
    rt_bool_t terminal;

    if (request_id == 0U)
    {
        rt_kprintf("[BLE][RESULT] invalid_request_id=0\n");
        return -RT_EINVAL;
    }

    status = ble_service_get_result(request_id, &result);
    if (status != RT_EOK)
    {
        rt_kprintf(
            "[BLE][RESULT] request_id=%lu query_error=%d\n",
            (unsigned long)request_id,
            (int)status);

        return (int)status;
    }

    terminal =
        (result.state == WATCH_BLE_WRITE_SUCCEEDED ||
         result.state == WATCH_BLE_WRITE_FAILED ||
         result.state == WATCH_BLE_WRITE_DISCARDED)
        ? RT_TRUE : RT_FALSE;

    rt_kprintf(
        "[BLE][RESULT] request_id=%lu epoch=%lu conn_idx=%u "
        "state=%lu terminal=%u length=%u\n",
        (unsigned long)result.request_id,
        (unsigned long)result.conn_epoch,
        (unsigned int)result.conn_idx,
        (unsigned long)result.state,
        (unsigned int)terminal,
        (unsigned int)result.length);

    rt_kprintf(
        "[BLE][RESULT] received_tick=%lu completed_tick=%lu "
        "completed_valid=%u\n",
        (unsigned long)result.received_tick,
        (unsigned long)result.completed_tick,
        (unsigned int)terminal);

    if (terminal != RT_FALSE)
    {
        rt_kprintf(
            "[BLE][RESULT] accepted_to_terminal_ticks=%lu\n",
            (unsigned long)(rt_tick_t)
                (result.completed_tick - result.received_tick));
    }

    rt_kprintf(
        "[BLE][RESULT] error_stage=%lu project_error=%d "
        "sdk_code_valid=%u sdk_code=%lu sdk_hex=0x%08lX\n",
        (unsigned long)result.error.stage,
        (int)result.error.project_error,
        (unsigned int)result.error.sdk_code_valid,
        (unsigned long)result.error.sdk_code,
        (unsigned long)result.error.sdk_code);

    if (result.request_id != request_id ||
        result.length == 0U ||
        result.length > WATCH_BLE_PROBE_MAX_LEN ||
        result.length > sizeof(result.data))
    {
        rt_kprintf("[BLE][RESULT] record_invalid=1 data_not_printed=1\n");
        return -RT_ERROR;
    }

    if (result.state != WATCH_BLE_WRITE_PENDING && terminal == RT_FALSE)
    {
        rt_kprintf("[BLE][RESULT] state_invalid=1 data_not_printed=1\n");
        return -RT_ERROR;
    }

    rt_kprintf(
        "[BLE][RESULT] request_id=%lu data_hex=",
        (unsigned long)result.request_id);

    for (index = 0U; index < result.length; index++)
    {
        rt_kprintf("%02X", (unsigned int)result.data[index]);
    }

    rt_kprintf("\n");

    return 0;
}

/*
 * 简介：输出一个自检项并累计失败数。
 * 输入：name为内部常量字符串；failures不可为空。
 * 返回值：无。
 * 说明：仅由Shell自检调用，不操作生产状态。
 */
static void ble_diag_selftest_case(const char *name,
                                   rt_bool_t pass,
                                   rt_err_t error,
                                   uint32_t *failures)
{
    if (pass == RT_FALSE)
    {
        (*failures)++;
    }

    rt_kprintf(
        "[BLE][SELFTEST] case=%s pass=%u error=%d\n",
        name,
        (unsigned int)(pass != RT_FALSE),
        (int)error);
}

/*
 * 简介：执行只读契约及非法参数拒绝自检。
 * 输入：无。
 * 返回值：全部通过返回0；任一失败返回-RT_ERROR。
 * 说明：不启停SDK、不伪造回调、不向生产队列写入数据。
 *       测试配置仅调用必须被拒绝的参数组合。
 *       执行期间不得由其他调用者并发提交合法测试配置。
 */
static int ble_diag_selftest(void)
{
    static const struct
    {
        watch_ble_test_kind_t kind;
        uint32_t value;
    } invalid_tests[] =
    {
        {WATCH_BLE_TEST_OFF, 1U},
        {WATCH_BLE_TEST_PAUSE_RX, 0U},
        {WATCH_BLE_TEST_PAUSE_RX, WATCH_BLE_TEST_MAX_PAUSE_S + 1U},
        {WATCH_BLE_TEST_SUPPRESS_WAKE, 0U},
        {WATCH_BLE_TEST_SUPPRESS_WAKE, WATCH_BLE_TEST_MAX_SUPPRESS + 1U},
        {WATCH_BLE_TEST_COUNT, 0U},
        {(watch_ble_test_kind_t)-1, 0U}
    };

    watch_ble_snapshot_t snapshot;
    watch_ble_stats_t stats;
    watch_ble_service_debug_t debug;
    watch_ble_port_diag_t port;
    watch_ble_write_result_t write_result;

    rt_err_t result;
    rt_err_t stats_result;
    rt_err_t invalid_error;
    uint32_t failures = 0U;
    uint32_t admission_sum;
    uint32_t terminal_sum;
    uint32_t pending_sum;
    uint32_t generation_before = 0U;
    uint32_t output_generation;
    uint32_t index;
    rt_bool_t pass;
    rt_bool_t contexts_ok;

    result = ble_service_get_snapshot(RT_NULL);
    ble_diag_selftest_case(
        "01_snapshot_null",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_service_get_stats(RT_NULL);
    ble_diag_selftest_case(
        "02_stats_null",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_service_get_result(0U, &write_result);
    ble_diag_selftest_case(
        "03_result_zero_id",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_service_get_result(1U, RT_NULL);
    ble_diag_selftest_case(
        "04_result_null",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_port_get_diag(RT_NULL);
    ble_diag_selftest_case(
        "05_port_null",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_service_get_debug(RT_NULL);
    ble_diag_selftest_case(
        "06_debug_null",
        (result == -RT_EINVAL) ? RT_TRUE : RT_FALSE,
        result,
        &failures);

    result = ble_service_get_snapshot(&snapshot);
    pass = RT_FALSE;

    if (result == RT_EOK)
    {
        pass =
            (snapshot.format_version == WATCH_BLE_FORMAT_VERSION)
            ? RT_TRUE : RT_FALSE;
    }

    ble_diag_selftest_case(
        "07_snapshot_format",
        pass,
        (result != RT_EOK) ? result : (pass ? RT_EOK : -RT_ERROR),
        &failures);

    stats_result = ble_service_get_stats(&stats);
    pass = RT_FALSE;

    if (stats_result == RT_EOK)
    {
        admission_sum = stats.write_accepted;
        admission_sum += stats.write_rejected_invalid;
        admission_sum += stats.write_rejected_state;
        admission_sum += stats.write_rejected_full;
        admission_sum += stats.write_rejected_internal;

        terminal_sum = stats.write_queued;
        terminal_sum += stats.write_processing;
        terminal_sum += stats.write_succeeded;
        terminal_sum += stats.write_failed;
        terminal_sum += stats.write_discarded;

        pass =
            (stats.write_calls == admission_sum &&
             stats.write_accepted == terminal_sum)
            ? RT_TRUE : RT_FALSE;
    }

    ble_diag_selftest_case(
        "08_stats_closure",
        pass,
        (stats_result != RT_EOK)
            ? stats_result : (pass ? RT_EOK : -RT_ERROR),
        &failures);

    pass = RT_FALSE;

    if (stats_result == RT_EOK)
    {
        pass =
            (stats.write_queued <= WATCH_BLE_RX_QUEUE_CAPACITY &&
             stats.write_processing <= 1U)
            ? RT_TRUE : RT_FALSE;
    }

    ble_diag_selftest_case(
        "09_queue_limits",
        pass,
        (stats_result != RT_EOK)
            ? stats_result : (pass ? RT_EOK : -RT_ERROR),
        &failures);

    result = ble_service_get_debug(&debug);
    pass = RT_FALSE;

    if (result == RT_EOK)
    {
        pending_sum =
            debug.stats.write_queued + debug.stats.write_processing;

        pass =
            (debug.pending_records == pending_sum &&
             (uint32_t)debug.rx_count == debug.stats.write_queued &&
             debug.rx_head < WATCH_BLE_RX_QUEUE_CAPACITY &&
             debug.rx_tail < WATCH_BLE_RX_QUEUE_CAPACITY &&
             debug.rx_count <= WATCH_BLE_RX_QUEUE_CAPACITY &&
             debug.stats.write_processing <= 1U &&
             debug.retained_records <= WATCH_BLE_RESULT_CAPACITY &&
             debug.pending_records <= debug.retained_records)
            ? RT_TRUE : RT_FALSE;
    }

    ble_diag_selftest_case(
        "10_debug_closure",
        pass,
        (result != RT_EOK) ? result : (pass ? RT_EOK : -RT_ERROR),
        &failures);

    result = ble_port_get_diag(&port);
    contexts_ok = RT_FALSE;

    if (result == RT_EOK)
    {
        contexts_ok = RT_TRUE;

        for (index = 0U; index < WATCH_BLE_CALLBACK_COUNT; index++)
        {
            if (port.callback[index].seen != 0U &&
                port.callback[index].thread_name[RT_NAME_MAX] != '\0')
            {
                contexts_ok = RT_FALSE;
                break;
            }
        }
    }

    ble_diag_selftest_case(
        "11_context_termination",
        contexts_ok,
        (result != RT_EOK)
            ? result : (contexts_ok ? RT_EOK : -RT_ERROR),
        &failures);

    /*
     * 不比较两次采样的动态业务计数。
     * 这里只核对非法配置返回值、输出代际及配置代际不变。
     */
    invalid_error = ble_service_get_debug(&debug);
    pass = (invalid_error == RT_EOK) ? RT_TRUE : RT_FALSE;

    if (pass != RT_FALSE)
    {
        generation_before = debug.test.generation;

        for (index = 0U;
             index < sizeof(invalid_tests) / sizeof(invalid_tests[0]);
             index++)
        {
            output_generation = UINT32_MAX;

            result = ble_service_test_set(
                invalid_tests[index].kind,
                invalid_tests[index].value,
                &output_generation);

            if (result != -RT_EINVAL || output_generation != 0U)
            {
                pass = RT_FALSE;
                invalid_error = -RT_ERROR;

                rt_kprintf(
                    "[BLE][SELFTEST] invalid_index=%lu "
                    "returned=%d output_generation=%lu\n",
                    (unsigned long)index,
                    (int)result,
                    (unsigned long)output_generation);
            }
        }

        result = ble_service_test_set(
            WATCH_BLE_TEST_PAUSE_RX,
            1U,
            RT_NULL);

        if (result != -RT_EINVAL)
        {
            pass = RT_FALSE;
            invalid_error = -RT_ERROR;
        }

        result = ble_service_get_debug(&debug);

        if (result != RT_EOK)
        {
            pass = RT_FALSE;
            invalid_error = result;
        }
        else if (debug.test.generation != generation_before)
        {
            pass = RT_FALSE;
            invalid_error = -RT_ERROR;
        }
    }

    ble_diag_selftest_case(
        "12_invalid_test_config",
        pass,
        invalid_error,
        &failures);

    rt_kprintf(
        "[BLE][SELFTEST] total=12 failures=%lu pass=%u "
        "scope=software_contracts_only\n",
        (unsigned long)failures,
        (unsigned int)(failures == 0U));

    return (failures == 0U) ? 0 : -RT_ERROR;
}

/*
 * 简介：设置或取消有限软件注入。
 * 输入：kind/value已经过命令层范围检查。
 * 返回值：提交及后续诊断成功返回0，否则返回对应错误。
 * 说明：输出配置代际，不等待用户操作，不在Shell中睡眠。
 *       后续诊断失败不会撤销已经成功提交的配置。
 */
static int ble_diag_fault(watch_ble_test_kind_t kind,
                           uint32_t value)
{
    uint32_t generation = 0U;
    rt_err_t result;

    result = ble_service_test_set(kind, value, &generation);
    if (result != RT_EOK)
    {
        rt_kprintf(
            "[BLE][TEST] source=software accepted=0 "
            "kind=%lu value=%lu error=%d\n",
            (unsigned long)kind,
            (unsigned long)value,
            (int)result);

        return (int)result;
    }

    rt_kprintf(
        "[BLE][TEST] source=software accepted=1 generation=%lu "
        "kind=%lu value=%lu\n",
        (unsigned long)generation,
        (unsigned long)kind,
        (unsigned long)value);

    if (kind == WATCH_BLE_TEST_PAUSE_RX)
    {
        rt_kprintf(
            "[BLE][TEST] confirm_processing_zero_before_queue_fill=1\n");
    }

    return ble_diag_debug();
}

/*
 * 简介：解析BLE诊断命令。
 * 输入：argc/argv来自FinSH，所有有效参数指针必须非空。
 * 返回值：成功0；参数或执行失败返回对应错误。
 * 说明：严格核对参数数量；不将执行错误强制转换成成功。
 */
static int ble_diag(int argc, char **argv)
{
    uint32_t value;
    int index;

    if (argv == RT_NULL || argc < 2 || argc > 4)
    {
        goto invalid;
    }

    for (index = 0; index < argc; index++)
    {
        if (argv[index] == RT_NULL)
        {
            goto invalid;
        }
    }

    if (strcmp(argv[1], "help") == 0)
    {
        if (argc != 2)
        {
            goto invalid;
        }

        ble_diag_help();
        return 0;
    }

    if (strcmp(argv[1], "status") == 0)
    {
        if (argc != 2)
        {
            goto invalid;
        }

        return ble_diag_status();
    }

    if (strcmp(argv[1], "stats") == 0)
    {
        if (argc != 2)
        {
            goto invalid;
        }

        return ble_diag_stats();
    }

    if (strcmp(argv[1], "debug") == 0)
    {
        if (argc != 2)
        {
            goto invalid;
        }

        return ble_diag_debug();
    }

    if (strcmp(argv[1], "selftest") == 0)
    {
        if (argc != 2)
        {
            goto invalid;
        }

        return ble_diag_selftest();
    }

    if (strcmp(argv[1], "result") == 0)
    {
        if (argc != 3 ||
            ble_diag_parse_u32(argv[2], UINT32_MAX, &value) != RT_EOK ||
            value == 0U)
        {
            goto invalid;
        }

        return ble_diag_result(value);
    }

    if (strcmp(argv[1], "fault") == 0)
    {
        if (argc == 3 && strcmp(argv[2], "off") == 0)
        {
            return ble_diag_fault(WATCH_BLE_TEST_OFF, 0U);
        }

        if (argc != 4)
        {
            goto invalid;
        }

        if (strcmp(argv[2], "pause_rx") == 0)
        {
            if (ble_diag_parse_u32(
                    argv[3],
                    WATCH_BLE_TEST_MAX_PAUSE_S,
                    &value) != RT_EOK ||
                value == 0U)
            {
                goto invalid;
            }

            return ble_diag_fault(WATCH_BLE_TEST_PAUSE_RX, value);
        }

        if (strcmp(argv[2], "suppress_wake") == 0)
        {
            if (ble_diag_parse_u32(
                    argv[3],
                    WATCH_BLE_TEST_MAX_SUPPRESS,
                    &value) != RT_EOK ||
                value == 0U)
            {
                goto invalid;
            }

            return ble_diag_fault(WATCH_BLE_TEST_SUPPRESS_WAKE, value);
        }
    }

invalid:
    rt_kprintf("[BLE][CMD] error=%d\n", (int)-RT_EINVAL);
    ble_diag_help();
    return -RT_EINVAL;
}

MSH_CMD_EXPORT(ble_diag, BLE minimal diagnostics);

#endif /* RT_USING_FINSH */