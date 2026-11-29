#include "config_nor.h"

#ifdef RT_USING_FINSH

#include <finsh.h>
#include <string.h>
#include "config_codec.h"
#include "config_service.h"

static int cfg_diag(int argc, char **argv);     //执行配置区的设备探测或只读扫描
static int cfg_diag_usage(void);                //分行显示用法，让串口输出保持简短
static int cfg_diag_save(config_backend_t expected, uint8_t brightness_pct);  //按指定后端提交一个从默认配置生成的亮度试件
static int cfg_diag_status(config_backend_t expected);           //按命令所选后端打印一份配置状态快照
static bool cfg_diag_parse_address(const char *text, uint32_t *address);//解析一个完整的 32 位十六进制确认地址
static rt_err_t cfg_diag_check_nor_probe_access(void);  //检查 Shell 是否仍可直接执行 NOR probe 或 scan
#if WATCH_CONFIG_TEST_ENABLE
static int cfg_diag_request_ram_test(const char *name, config_test_case_t test);    //登记 Shell 选择的 RAM 故障用例
#endif
/*
 * 简介：执行配置区的设备探测或只读扫描。
 * 输入：FinSH 借用的 argc/argv，只接受一个固定子命令。
 * 返回值：成功返回 RT_EOK，参数或底层失败时返回相应错误。
 * 说明：Shell 线程执行。探测失败和部分扫描仍输出已有诊断字段。
 */
static int cfg_diag(int argc, char **argv)
{
    rt_err_t result;

    // nor_init 有独立参数规则。确认地址只用于校验初始化目标。
    if (argc >= 2 && strcmp(argv[1], "nor_init") == 0)
    {
        uint32_t address;

        if (argc != 3 || !cfg_diag_parse_address(argv[2], &address))
        {
            rt_kprintf("[CFG][NOR] init rc=%d\n", -RT_EINVAL);
            return -RT_EINVAL;
        }

        result = config_service_request_nor_init(address);
        rt_kprintf("[CFG][NOR] init rc=%d address=0x%08x\n",
                   (int)result, (unsigned int)address);
        return result;
    }

    if (argc != 2)
    {
       return cfg_diag_usage();
    }

#if WATCH_CONFIG_TEST_ENABLE
    if (strcmp(argv[1], "ram_crc") == 0)
    {
        return cfg_diag_request_ram_test(argv[1], CONFIG_TEST_RAM_CRC);
    }

    if (strcmp(argv[1], "ram_trunc") == 0)
    {
        return cfg_diag_request_ram_test(argv[1], CONFIG_TEST_RAM_TRUNC);
    }

    if (strcmp(argv[1], "ram_write_fail") == 0)
    {
        return cfg_diag_request_ram_test(argv[1], CONFIG_TEST_RAM_WRITE_FAIL);
    }

    if (strcmp(argv[1], "test_status") == 0)
    {
        config_test_status_t status;

        // 服务在锁内复制一致的快照。Shell 取得快照后分行打印。
        result = config_service_get_test_status(&status);
        if (result != RT_EOK)
        {
            rt_kprintf("[CFG][TEST] query_rc=%d\n", (int)result);
            return result;
        }

        // test=NONE 表示尚无已受理用例。done=0 时继续等待 worker 发布终态。
        rt_kprintf("[CFG][TEST] query_rc=%d test=%u id=%u done=%u\n",
                   (int)result,
                   (unsigned int)status.test,
                   (unsigned int)status.id,
                   (unsigned int)status.done);

        if (status.test == CONFIG_TEST_NONE || !status.done)
        {
            return RT_EOK;
        }

        // CRC 和截断的回退盘面由 ram_status 输出。
        // 两个用例在这里报告与请求 id 对应的最终判定。
        if (status.test == CONFIG_TEST_RAM_CRC ||
            status.test == CONFIG_TEST_RAM_TRUNC)
        {
            rt_kprintf("[CFG][TEST] test_rc=%d\n", status.rc);
            return RT_EOK;
        }

        // 测试判定和被注入的提交错误分别输出。
        // 用例通过时 test_rc=0，而 commit.error 应为负值。
        rt_kprintf("[CFG][TEST] test_rc=%d generation=%u\n",
                   status.rc, (unsigned int)status.generation);

        rt_kprintf("[CFG][TEST] blocked_prog=%u blocked_erase=%u\n",
                   (unsigned int)status.blocked_prog,
                   (unsigned int)status.blocked_erase);

        rt_kprintf("[CFG][TEST] commit stage=%u error=%d\n",
                   (unsigned int)status.commit.stage,
                   status.commit.error);

        rt_kprintf("[CFG][TEST] commit close_error=%d storage_touched=%u\n",
                   status.commit.close_error,
                   (unsigned int)status.commit.storage_touched);

        // attempted 说明是否进入故障后的重挂载。state 记录实际读回分类。
        rt_kprintf("[CFG][TEST] readback attempted=%u rc=%d b_state=%u\n",
                   (unsigned int)status.readback_attempted,
                   status.readback_rc,
                   (unsigned int)status.readback_b.state);

        // B 读回合法时，序号和亮度字段才有业务含义。
        if (status.readback_attempted &&
            status.readback_rc == 0 &&
            status.readback_b.state == CONFIG_SLOT_VALID)
        {
            rt_kprintf("[CFG][TEST] readback_b sequence=%u brightness=%u\n",
                       (unsigned int)status.readback_b.sequence,
                       (unsigned int)status.readback_b.values.brightness_pct);
        }

        // Shell 返回查询结果，测试是否通过以打印的 test_rc 为准。
        return RT_EOK;
    }

    if (strcmp(argv[1], "nor_register_fail") == 0)
    {
        result = config_service_start_nor_test(CONFIG_TEST_NOR_REGISTER_FAIL);
        rt_kprintf("[CFG][NOR] register_fail start_rc=%d\n", (int)result);
        return result;
    }

    if (strcmp(argv[1], "nor_mount_fail") == 0)
    {
        result = config_service_start_nor_test(CONFIG_TEST_NOR_MOUNT_FAIL);
        rt_kprintf("[CFG][NOR] mount_fail start_rc=%d\n", (int)result);
        return result;
    }
#endif

    if (strcmp(argv[1], "probe") == 0)
    {
        config_nor_geometry_t info = {0};

        // NOR worker 接管后，Shell 通过 nor_status 读取快照。
        result = cfg_diag_check_nor_probe_access();
        if (result != RT_EOK)
        {
            rt_kprintf("[CFG][PROBE] rc=%d\n", (int)result);
            return result;
        }

        result = config_nor_probe(&info);

        rt_kprintf("[CFG][PROBE] rc=%d stage=%u registered=%u writable=0\n",
                (int)result, (unsigned int)info.stage,
                (unsigned int)info.registered);

        rt_kprintf("[CFG][RANGE] start=0x%08x end_exclusive=0x%08x length=%u\n",
                (unsigned int)info.start, (unsigned int)info.end_exclusive,
                (unsigned int)info.length);

        rt_kprintf("[CFG][CHIP] base=0x%08x jedec=0x%08x\n",
                (unsigned int)info.flash_base, (unsigned int)info.jedec_raw);

        rt_kprintf("[CFG][CHIP] id_capacity=%u driver_capacity=%u\n",
                (unsigned int)info.jedec_capacity,
                (unsigned int)info.driver_capacity);

        rt_kprintf("[CFG][MTD] erase=%u page=%u blocks=%u\n",
                (unsigned int)info.erase_size, (unsigned int)info.page_size,
                (unsigned int)info.block_count);

        return result;
    }

    if (strcmp(argv[1], "scan") == 0)
    {
        config_nor_scan_t scan = {0};
        const char *all_ff = "unknown";

        result = cfg_diag_check_nor_probe_access();
        if (result != RT_EOK)
        {
            rt_kprintf("[CFG][SCAN] rc=%d\n", (int)result);
            return result;
        }

        result = config_nor_scan(&scan);
        if (result == RT_EOK)
        {
            all_ff = (scan.non_ff_bytes == 0u) ? "1" : "0";
        }

        rt_kprintf("[CFG][SCAN] rc=%d bytes_scanned=%u non_ff_bytes=%u\n",
                (int)result, (unsigned int)scan.bytes_scanned,
                (unsigned int)scan.non_ff_bytes);

        rt_kprintf("[CFG][SCAN] first_non_ff_offset=0x%08x all_ff=%s\n",
                (unsigned int)scan.first_non_ff_offset, all_ff);
        return result;
    }

    if (strcmp(argv[1], "ram_start") == 0)
    {
        // 只启动 worker。RAM 卷的加载结果由 ram_status 查看。
        result = config_service_start_ram();
        rt_kprintf("[CFG][RAM] start rc=%d\n", (int)result);
        return result;
    }

   if (strcmp(argv[1], "ram_save50") == 0)
   {
        // ram_save50
        return cfg_diag_save(CONFIG_BACKEND_RAM, 50u);
   }

   if (strcmp(argv[1], "ram_save60") == 0)
   {
        // ram_save60
        return cfg_diag_save(CONFIG_BACKEND_RAM, 60u);
   }

   if (strcmp(argv[1], "ram_status") == 0)
   {
        // ram_status
        return cfg_diag_status(CONFIG_BACKEND_RAM);
   }

   if (strcmp(argv[1], "ram_reload") == 0)
   {
        // 只登记重载。worker 会在允许的状态下重挂载同一份 RAM 镜像。
        result = config_service_request_reload_ram();
        rt_kprintf("[CFG][RAM] reload rc=%d\n", (int)result);
        return result;
   }

    if (strcmp(argv[1], "nor_start") == 0)
    {
        result = config_service_start_nor();
        rt_kprintf("[CFG][NOR] start rc=%d\n", (int)result);
        return result;
    }

    if (strcmp(argv[1], "nor_status") == 0)
    {
        return cfg_diag_status(CONFIG_BACKEND_NOR);
    }

    if (strcmp(argv[1], "nor_save50") == 0)
    {
        return cfg_diag_save(CONFIG_BACKEND_NOR, 50u);
    }

    if (strcmp(argv[1], "nor_save60") == 0)
    {
        return cfg_diag_save(CONFIG_BACKEND_NOR, 60u);
    }

    return cfg_diag_usage();
}

// 分行显示用法，让串口输出保持简短。
static int cfg_diag_usage(void)
{
    rt_kprintf("usage: cfg_diag probe | scan\n");
    rt_kprintf("       cfg_diag ram_start | ram_status | ram_reload\n");
    rt_kprintf("       cfg_diag ram_save50 | ram_save60\n");

#if WATCH_CONFIG_TEST_ENABLE
    // 仅诊断固件显示这两个测试入口。
    rt_kprintf("       cfg_diag ram_crc | ram_trunc\n");
    rt_kprintf("       cfg_diag ram_write_fail | test_status\n");
#endif

    return -RT_EINVAL;
}

/*
 * 简介：按指定后端提交一个从默认配置生成的亮度试件。
 * 输入：expected 为命令对应的后端；brightness_pct 为试件亮度百分比。
 * 返回值：保存请求的受理结果。受理时同时输出请求代际。
 * 说明：后端身份检查通过后，交给通用服务检查 READY 并安排提交。
 */
static int cfg_diag_save(config_backend_t expected, uint8_t brightness_pct)
{
    const char *tag = (expected == CONFIG_BACKEND_NOR) ? "NOR" : "RAM";
    config_values_t values = config_values_defaults();
    config_service_status_t status;
    uint32_t generation;
    rt_err_t rc = config_service_get_status(&status);

    if (rc == RT_EOK)
    {
        if (status.backend != expected)
        {
            rc = -RT_EBUSY;
        }
        else
        {
            values.brightness_pct = brightness_pct;
            rc = config_service_submit(&values, &generation);
        }
    }

    if (rc == RT_EOK)
    {
        rt_kprintf("[CFG][%s] save rc=%d brightness=%u generation=%u\n",
                   tag, (int)rc, (unsigned int)brightness_pct,
                   (unsigned int)generation);
    }
    else
    {
        rt_kprintf("[CFG][%s] save rc=%d brightness=%u\n",
                   tag, (int)rc, (unsigned int)brightness_pct);
    }

    return rc;
}

/*
 * 简介：分行输出一类 NOR 操作的 GTIMER 统计。
 * 输入：name 为指标名称；timing 指向本次状态快照中的统计项。
 * 返回值：无。
 */
static void cfg_diag_print_nor_timing(const char *name,
                                      const config_nor_timing_t *timing)
{
    rt_kprintf("[CFG][NOR] %s samples=%u last_counts=%u max_counts=%u\n",
               name,
               (unsigned int)timing->samples,
               (unsigned int)timing->last_counts,
               (unsigned int)timing->max_counts);
}

/*
 * 简介：按命令所选后端打印一份配置状态快照。
 * 输入：expected 为 RAM 或 NOR，决定检查的后端和日志前缀。
 * 返回值：打印成功返回 RT_EOK；快照读取失败或后端不符返回错误。
 * 说明：未启动时可查看 STOPPED。NOR 附带独立采样的物理写擦计数。
 */
static int cfg_diag_status(config_backend_t expected)
{
    const char *tag = (expected == CONFIG_BACKEND_NOR) ? "NOR" : "RAM";
    config_service_status_t status;
    rt_err_t rc = config_service_get_status(&status);

    if (rc == RT_EOK &&
        status.backend != CONFIG_BACKEND_NONE &&
        status.backend != expected)
    {
        rc = -RT_EBUSY;
    }
    if (rc != RT_EOK)
    {
        rt_kprintf("[CFG][%s] status rc=%d\n", tag, (int)rc);
        return rc;
    }

    // 以下字段都来自同一次 get_status() 取得的快照，在锁外分行打印。
    rt_kprintf("[CFG][%s] status rc=%d phase=%u load_reason=%u load_error=%d\n",
               tag, (int)rc, (unsigned int)status.phase,
               (unsigned int)status.load_reason, status.load_error);

    // sequence 仅在 active 指向 A 或 B 时代表有效的磁盘序号。
    rt_kprintf("[CFG][%s] slots a=%u b=%u active=%u sequence=%u\n",
               tag, (unsigned int)status.slot_a_state,
               (unsigned int)status.slot_b_state,
               (unsigned int)status.active_slot,
               (unsigned int)status.active_sequence);

    // saved_valid 用于判断 saved_pct 是否来自已经确认的副本。
    rt_kprintf("[CFG][%s] values desired_pct=%u saved_pct=%u saved_valid=%u\n",
               tag, (unsigned int)status.desired.brightness_pct,
               (unsigned int)status.saved.brightness_pct,
               (unsigned int)status.saved_valid);

    // result 用于将最近一次提交结果与 Shell 返回的请求代际对应起来。
    rt_kprintf("[CFG][%s] generations desired=%u saved=%u result=%u\n",
               tag, (unsigned int)status.desired_generation,
               (unsigned int)status.saved_generation,
               (unsigned int)status.result_generation);

    rt_kprintf("[CFG][%s] work dirty=%u committing=%u\n",
               tag, (unsigned int)status.dirty,
               (unsigned int)status.committing);

    // 分开打印首错和关闭错误，保留失败发生的阶段。
    rt_kprintf("[CFG][%s] commit stage=%u error=%d\n",
               tag, (unsigned int)status.last_commit.stage,
               status.last_commit.error);

    rt_kprintf("[CFG][%s] commit close_error=%d storage_touched=%u\n",
               tag, status.last_commit.close_error,
               (unsigned int)status.last_commit.storage_touched);

    if (expected == CONFIG_BACKEND_NOR)
    {
        config_nor_io_stats_t stats = config_nor_get_io_stats();

        rt_kprintf("[CFG][NOR] backend=%u step=%u probe_stage=%u\n",
                   (unsigned int)status.backend,
                   (unsigned int)status.nor_diag.step,
                   (unsigned int)status.nor_diag.probe_stage);
        rt_kprintf("[CFG][NOR] init pending=%u attempted=%u rc=%d\n",
                   (unsigned int)status.init_pending,
                   (unsigned int)status.init_attempted, status.init_rc);
        rt_kprintf("[CFG][NOR] io prog_calls=%u erase_calls=%u rejected=%u\n",
                   (unsigned int)stats.prog_calls,
                   (unsigned int)stats.erase_calls,
                   (unsigned int)stats.rejected);
        // requested 和 injected 一致，才能确认实际走到了指定注入点。
        rt_kprintf("[CFG][NOR] test requested=%u injected=%u probe_rc=%d\n",
                   (unsigned int)status.nor_diag.requested_case,
                   (unsigned int)status.nor_diag.injected_case,
                   status.nor_diag.probe_rc);

        rt_kprintf("[CFG][NOR] mount attempted=%u rc=%d\n",
                   (unsigned int)status.nor_diag.mount_attempted,
                   status.nor_diag.mount_rc);

        // 扫描错误时仍输出实际读取长度和已观察到的非 FF 字节数。
        rt_kprintf("[CFG][NOR] scan attempted=%u rc=%d\n",
                   (unsigned int)status.nor_diag.scan_attempted,
                   status.nor_diag.scan_rc);
        rt_kprintf("[CFG][NOR] scan bytes=%u non_ff=%u\n",
                   (unsigned int)status.nor_diag.bytes_scanned,
                   (unsigned int)status.nor_diag.non_ff_bytes);
        rt_kprintf("[CFG][NOR] clock valid=%u hz=%u\n",
                   (unsigned int)stats.clock_valid,
                   (unsigned int)stats.clock_hz);

        cfg_diag_print_nor_timing("prog", &stats.prog_time);
        cfg_diag_print_nor_timing("erase", &stats.erase_time);
        cfg_diag_print_nor_timing("file_sync", &stats.file_sync_time);
    }

    return RT_EOK;
}
/*
 * 简介：解析一个完整的 32 位十六进制确认地址。
 * 输入：text 为 Shell 参数；address 为调用者提供的输出地址。
 * 返回值：完整解析返回 true；字符或长度不符返回 false。
 * 说明：要求 0x 或 0X 前缀及八位十六进制数字，仅成功后更新输出。
 */
static bool cfg_diag_parse_address(const char *text, uint32_t *address)
{
    uint32_t value = 0u;

    if (text == NULL || address == NULL || strlen(text) != 10u ||
        text[0] != '0' || (text[1] != 'x' && text[1] != 'X'))
    {
        return false;
    }

    for (unsigned int i = 2u; i < 10u; ++i)
    {
        const char ch = text[i];
        uint32_t digit;

        if (ch >= '0' && ch <= '9')
        {
            digit = (uint32_t)(ch - '0');
        }
        else if (ch >= 'a' && ch <= 'f')
        {
            digit = (uint32_t)(ch - 'a') + 10u;
        }
        else if (ch >= 'A' && ch <= 'F')
        {
            digit = (uint32_t)(ch - 'A') + 10u;
        }
        else
        {
            return false;
        }

        value = (value << 4) | digit;
    }

    *address = value;
    return true;
}

/*
 * 简介：检查 Shell 是否仍可直接执行 NOR probe 或 scan。
 * 输入：无。
 * 返回值：可以执行时返回 RT_EOK；NOR 已由 worker 接管时返回 -RT_EBUSY。
 * 说明：启动命令与 probe、scan 同由 Shell 串行分发。
 */
static rt_err_t cfg_diag_check_nor_probe_access(void)
{
    config_service_status_t status;
    rt_err_t rc = config_service_get_status(&status);

    if (rc != RT_EOK)
    {
        return rc;
    }

    return (status.backend == CONFIG_BACKEND_NOR) ? -RT_EBUSY : RT_EOK;
}


#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：登记 Shell 选择的 RAM 故障用例。
 * 输入：name 为命令名；test 为对应的 RAM 测试类型。
 * 返回值：返回服务的请求受理结果。
 * 说明：受理成功时打印 id，供 test_status 关联同一次测试。
 */
static int cfg_diag_request_ram_test(const char *name, config_test_case_t test)
{
    uint32_t id = 0u;
    const rt_err_t rc = config_service_request_test(test, &id);

    if (rc == RT_EOK)
    {
        rt_kprintf("[CFG][TEST] %s request_rc=%d id=%u\n",
                   name, (int)rc, (unsigned int)id);
    }
    else
    {
        rt_kprintf("[CFG][TEST] %s request_rc=%d\n", name, (int)rc);
    }

    return rc;
}
#endif

MSH_CMD_EXPORT(cfg_diag, Read configuration NOR geometry and scan contents);

#endif
