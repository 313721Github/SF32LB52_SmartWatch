#include "config_store.h"

#include "config_codec.h"
#include "config_ram_bd.h"
#include "config_test.h"
static lfs_t g_lfs;             // LittleFS 卷实例，挂载后供文件打开、读写和卸载使用。

//ram
// 记录当前 RAM 镜像在本次上电期间是否已成功格式化。
static bool g_ram_formatted;    // 卸载后重新挂载同一份镜像时，依靠这个标志跳过再次格式化。

static bool g_mounted;          // 记录当前卷是否已成功挂载，文件操作前用它检查卷是否可用。

static uint8_t g_file_cache[CONFIG_NOR_LFS_CACHE_SIZE] __attribute__((aligned(8)));

// 传给 lfs_file_opencfg()，让打开的文件使用模块预分配的缓存。
static const struct lfs_file_config g_file_cfg =
{
    .buffer = g_file_cache  // 文件缓存由模块持有，打开期间保持有效
};

//nor_FLASH
static config_backend_t g_store_backend;            // 文件层本次上电选择的后端
static const struct lfs_config *g_store_nor_cfg;    // 借用的 NOR 卷静态配置
static uint32_t g_store_nor_length;                 // 通过几何核验的分区字节数
static bool g_nor_format_attempted;                 // 实际进入 lfs_format() 前锁存
static config_store_nor_diag_t g_store_nor_diag;    // 由 worker 更新和读取

// 同一时刻只打开一个配置文件。共享缓存按较大的 NOR 配置分配。


//公开函数声明
//ram
int config_store_mount_ram(void);   //首次准备并挂载唯一的 RAM 测试卷。
int config_store_remount_ram(void); //卸载并重新挂载同一 RAM 镜像
static int config_store_mount_nor_impl(config_test_case_t startup_test);        //准备并挂载已有的 NOR 配置卷，支持首次启动故障用例
config_record_t config_store_read_slot(config_slot_id_t slot, int *io_error);   //读取并分类指定的 A/B 文件
config_commit_result_t config_store_commit(config_slot_id_t target, const config_values_t *values,
                                             uint32_t sequence);                //按当前后端提交一份非活动 A/B 副本
static config_commit_result_t config_store_commit_impl(config_slot_id_t target, const config_values_t *values,
                                             uint32_t sequence);                //写入指定非活动副本，并重新打开核对
//nor_FLASH
int config_store_mount_nor(void);   //挂载已存在的 NOR 配置卷
int config_store_scan_blank_nor(bool *blank);   //扫描整个 NOR 配置分区，判断它是否处于全 0xFF 的擦除态
int config_store_init_blank_nor(void);          //在已确认全空的专用 NOR 区执行一次 LittleFS 格式化
config_store_nor_diag_t config_store_get_nor_diag(void);    //取得 NOR 文件层最近的诊断步骤
//测试模块
#if WATCH_CONFIG_TEST_ENABLE
int config_store_mount_nor_test(config_test_case_t startup_test);   //带一次启动故障用例进入 NOR 挂载流程
#endif
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/* ----------------------------- ram ----------------------------- */
/*
 * 简介：首次准备并挂载唯一的 RAM 测试卷。
 * 输入：无。
 * 返回值：成功返回 0，失败返回 LittleFS 原始错误。
 * 说明：仅由配置 worker 调用。RAM 镜像成功格式化后，后续挂载复用该镜像。
 */
int config_store_mount_ram(void)
{
    const struct lfs_config *cfg;
    int rc;
    // 文件层也核对后端身份，确保 g_lfs 对应本次上电选择的卷。
    if (g_store_backend == CONFIG_BACKEND_NOR)
    {
        return -RT_EBUSY;
    }
    g_store_backend = CONFIG_BACKEND_RAM;

    // 已挂载时直接复用当前卷。
    if (g_mounted)
    {
        return 0;
    }

    cfg = config_ram_bd_prepare();

    if (!g_ram_formatted)
    {
        // 使用 cfg 的块设备回调，在 RAM 镜像中创建一个空的 LittleFS 文件系统。
        // &g_lfs 是本模块持有的卷实例，cfg 提供设备几何、缓存和访问接口。
        // 返回 0 表示格式化成功，返回负值时应直接报告错误。
        rc = lfs_format(&g_lfs, cfg);
        if (rc != 0)
        {
            return rc;
        }

        // 格式化成功就立即记住，让下次挂载保留这份镜像。
        g_ram_formatted = true;
    }

    // 使用 cfg 读取镜像中已有的文件系统结构，并把卷挂载到 g_lfs。
    // 返回 0 后才能通过 g_lfs 打开配置文件，并将 g_mounted 设为 true。
    // 挂载失败时保留镜像，直接返回 LittleFS 的错误。
    rc = lfs_mount(&g_lfs, cfg);

    if (rc != 0)
    {
        return rc;
    }

    // 只有挂载成功后，读写入口才可以使用这个卷。
    g_mounted = true;
    return 0;
}

/*
 * 简介：卸载并重新挂载同一 RAM 镜像。
 * 输入：无。
 * 返回值：0 或第一个 LittleFS 错误。
 * 说明：仅 worker 调用，进入时所有文件必须已关闭。此路径不格式化。
 */
int config_store_remount_ram(void)
{
    const struct lfs_config *cfg;
    int rc;

    // RAM 重挂载只处理已经挂载的 RAM 卷。
    if (g_store_backend != CONFIG_BACKEND_RAM || !g_mounted)
    {
        return LFS_ERR_INVAL;
    }

    // 获取原来的静态块设备配置。首次准备已完成，RAM 镜像会保留。
    cfg = config_ram_bd_prepare();

    // 结束 g_lfs 当前的挂载。返回 0 表示成功，负值表示失败。
    rc = lfs_unmount(&g_lfs);
    if (rc < 0)
    {
        return rc;
    }

    // 卸载已成功。后续挂载即使失败，卷状态也保持为未挂载。
    g_mounted = false;

    // 从同一份 RAM 镜像读取文件系统元数据，重建 g_lfs 的运行状态。
    // 返回 0 表示挂载成功，负值表示挂载失败。
    rc = lfs_mount(&g_lfs, cfg);
    if (rc < 0)
    {
        return rc;
    }

    g_mounted = true;
    return 0;
}

/*
 * 简介：读取并分类指定的 A/B 文件。
 * 输入：slot 必须是 A 或 B；io_error 为可空的错误输出。
 * 返回值：有效、缺失、损坏、未知版本或读错误记录。
 * 说明：仅 worker 调用。成功打开的句柄在任一路径都关闭一次。
 */
config_record_t config_store_read_slot(config_slot_id_t slot, int *io_error)
{
    config_record_t record = { .state = CONFIG_SLOT_IO_ERROR };
    lfs_file_t file = {0};
    uint8_t bytes[CONFIG_V1_RECORD_SIZE];
    const char *path;
    lfs_soff_t file_size;
    lfs_size_t read_size = 0u;
    lfs_ssize_t bytes_read;
    int rc;
    int close_rc;

    if (io_error != NULL)
    {
        *io_error = 0;
    }

    if (!g_mounted || (slot != CONFIG_SLOT_ID_A && slot != CONFIG_SLOT_ID_B))
    {
        if (io_error != NULL)
        {
            *io_error = LFS_ERR_INVAL;
        }
        return record;
    }

    path = (slot == CONFIG_SLOT_ID_A) ? "/cfg.a" : "/cfg.b";

    // 以只读方式打开固定路径，并使用 g_file_cfg 提供的文件缓存。
    // 只有打开时收到 LFS_ERR_NOENT，才能确认这个副本不存在。
    rc = lfs_file_opencfg(&g_lfs, &file, path, LFS_O_RDONLY, &g_file_cfg);
    if (rc == LFS_ERR_NOENT)
    {
        record.state = CONFIG_SLOT_EMPTY;
        return record;
    }
    if (rc != 0)
    {
        if (io_error != NULL)
        {
            *io_error = rc;
        }
        return record;
    }

    // 获取文件的实际字节长度。负值是 LittleFS 错误码。
    file_size = lfs_file_size(&g_lfs, &file);
    if (file_size < 0)
    {
        rc = (int)file_size;
        goto close_file;
    }

    read_size = (file_size > (lfs_soff_t)sizeof bytes)
              ? (lfs_size_t)sizeof bytes
              : (lfs_size_t)file_size;

    if (read_size != 0u)
    {
        // 从打开后的起始位置读入缓冲。返回值是实际读取字节数或负错误码。
        bytes_read = lfs_file_read(&g_lfs, &file, bytes, read_size);
        if (bytes_read != (lfs_ssize_t)read_size)
        {
            rc = (bytes_read < 0) ? (int)bytes_read : LFS_ERR_IO;
            goto close_file;
        }
    }

close_file:
    // 释放文件句柄和它对共享缓存的使用。若前面已有错误，保留首个错误。
    close_rc = lfs_file_close(&g_lfs, &file);
    if (rc == 0 && close_rc != 0)
    {
        rc = close_rc;
    }
    if (rc != 0)
    {
        if (io_error != NULL)
        {
            *io_error = rc;
        }
        return record;
    }

    // 只把实际读入的字节交给解码器。空文件也会在这里被判为损坏。
    record = config_decode(bytes, (size_t)read_size);

    // 超长文件可以用前缀识别未知版本。
    // 即使开头 24 字节恰好是一条合法 V1，超出的字节也会让整份文件无效。
    if (file_size > (lfs_soff_t)sizeof bytes &&
        record.state != CONFIG_SLOT_UNSUPPORTED_SCHEMA)
    {
        record = (config_record_t){ .state = CONFIG_SLOT_CORRUPT };
    }

    return record;
}
/*
 * 简介：按当前后端提交一份非活动 A/B 副本。
 * 输入：target 为非活动槽；values 为完整配置值；sequence 为磁盘序号。
 * 返回值：提交阶段、首个错误、关闭错误及存储触碰状态。
 * 说明：NOR 提交的写窗口覆盖打开、写入、同步、关闭和读回。
 *       提交体返回后统一关闭窗口，随后由 worker 发布终态。
 */
config_commit_result_t config_store_commit(config_slot_id_t target, const config_values_t *values,uint32_t sequence)
{
    config_commit_result_t result;
    int rc;

    // RAM 走现有提交体。未挂载时也交给提交体报告原来的参数检查错误。
    if (g_store_backend != CONFIG_BACKEND_NOR || !g_mounted)
    {
        return config_store_commit_impl(target, values, sequence);
    }

    rc = config_nor_begin_write(CONFIG_NOR_WRITE_COMMIT);
    if (rc != RT_EOK)
    {
        return (config_commit_result_t)
        {
            .stage = CONFIG_COMMIT_GATE,
            .error = rc
        };
    }

    // 内部的任意早退都会回到这里，写窗口在 close 和读回之后才关闭。
    result = config_store_commit_impl(target, values, sequence);
    config_nor_end_write();
    return result;
}

/*
 * 简介：写入指定非活动副本，并重新打开核对。
 * 输入：target 是 worker 选定的非活动 A/B；values 借用且非空；
 *       sequence 为本次磁盘提交序号，允许回绕到 0。
 * 返回值：提交阶段、错误及是否开始修改存储。
 * 说明：仅 worker 调用。本函数不更新活动副本，也不发布保存成功。
 */
static config_commit_result_t config_store_commit_impl(config_slot_id_t target,const config_values_t *values,uint32_t sequence)
{
    config_commit_result_t result = { .stage = CONFIG_COMMIT_ENCODE };
    uint8_t encoded[CONFIG_V1_RECORD_SIZE];
    lfs_file_t file = {0};
    config_record_t actual;
    const char *path;
    lfs_ssize_t written;
    int rc;
    int verify_error = 0;

    uint32_t start = 0u;
    uint32_t end = 0u;
    bool timed;

    // 文件操作前先确认卷已挂载，且目标是 A/B 中的一个。
    if (!g_mounted ||(target != CONFIG_SLOT_ID_A && target != CONFIG_SLOT_ID_B))
    {
        result.error = LFS_ERR_INVAL;
        return result;
    }

    path = (target == CONFIG_SLOT_ID_A) ? "/cfg.a" : "/cfg.b";

    // 先在 RAM 中生成完整记录。空指针或非法字段由编码器拒绝。
    if (config_encode_v1(values, sequence, encoded, sizeof(encoded)) != CONFIG_CODEC_OK)
    {
        result.error = LFS_ERR_INVAL;
        return result;
    }

    result.stage = CONFIG_COMMIT_OPEN;
    result.storage_touched = true;

    // 在 g_lfs 对应的卷内打开目标文件，使用 g_file_cfg 提供的文件缓存。
    // WRONLY 以只写方式打开，CREAT 允许创建文件，TRUNC 将已有目标截断为零长度。
    // 打开成功返回 0，失败返回负错误。只有打开成功才需要 close。
    rc = lfs_file_opencfg(&g_lfs, &file, path,
                          LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC,
                          &g_file_cfg);
    if (rc < 0)
    {
        result.error = rc;
        return result;
    }

    result.stage = CONFIG_COMMIT_WRITE;

    // 把完整的 V1 记录交给已打开的 file。返回写入字节数或负错误。
    // 本协议要求恰好写入 24 B，非负但不足 24 B 也记为写失败。
    written = lfs_file_write(&g_lfs, &file, encoded, sizeof(encoded));
    if (written != (lfs_ssize_t)sizeof(encoded))
    {
        result.error = (written < 0) ? (int)written : LFS_ERR_IO;
    }
    else
    {
        result.stage = CONFIG_COMMIT_SYNC;
        // 只统计正式提交路径中的 NOR 文件同步。
        timed = (g_store_backend == CONFIG_BACKEND_NOR) &&
                config_nor_timer_sample(&start);

        // 同步这个文件的待提交更新。返回 0 表示成功，负值表示同步失败。
        rc = lfs_file_sync(&g_lfs, &file);

        if (timed && config_nor_timer_sample(&end))
        {
            config_nor_record_file_sync(start, end);
        }

        if (rc < 0)
        {
            result.error = rc;
        }
    }

    // 打开成功后始终关闭一次，包括写入或同步失败的路径。
    // 单独记录关闭错误，并保留先前发生的写入或同步错误及其阶段。
    result.close_error = lfs_file_close(&g_lfs, &file);
    if (result.error != 0)
    {
        return result;
    }

    if (result.close_error != 0)
    {
        result.stage = CONFIG_COMMIT_CLOSE;
        result.error = result.close_error;
        return result;
    }

    result.stage = CONFIG_COMMIT_VERIFY;

    // 写句柄已关闭，可以复用文件缓存，重新以只读方式打开目标。
    // read_slot 会检查文件长度、格式、CRC 和字段范围。
    actual = config_store_read_slot(target, &verify_error);
    if (verify_error != 0)
    {
        result.error = verify_error;
        return result;
    }

    // 确认读到的合法记录确实对应本次提交，再由 worker 更新活动副本。
    if (actual.state != CONFIG_SLOT_VALID ||
        actual.sequence != sequence ||
        !config_values_equal(&actual.values, values))
    {
        result.error = LFS_ERR_CORRUPT;
        return result;
    }

    result.stage = CONFIG_COMMIT_DONE;
    return result;
}

/* ----------------------------- nor_FLASH ----------------------------- */
/*
 * 简介：挂载已有 NOR 配置卷。
 * 输入：无。
 * 返回值：返回正常挂载路径的结果。
 */
int config_store_mount_nor(void)
{
    return config_store_mount_nor_impl(CONFIG_TEST_NONE);
}

#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：带一次启动故障用例进入 NOR 挂载流程。
 * 输入：startup_test 为 NOR 注册失败或挂载失败用例。
 * 返回值：参数错误返回 -RT_EINVAL，其余返回本次加载结果。
 */
int config_store_mount_nor_test(config_test_case_t startup_test)
{
    if (startup_test != CONFIG_TEST_NOR_REGISTER_FAIL &&
        startup_test != CONFIG_TEST_NOR_MOUNT_FAIL)
    {
        return -RT_EINVAL;
    }

    return config_store_mount_nor_impl(startup_test);
}
#endif

/*
 * 简介：准备并挂载已有的 NOR 配置卷，支持首次启动故障用例。
 * 输入：startup_test 为本次首次加载的用例，NONE 表示正常挂载。
 * 返回值：成功返回 0，失败保留探测、配置或挂载错误。
 * 说明：仅 cfgwork 调用。写窗口保持关闭，诊断记录随加载快照发布。
 */
static int config_store_mount_nor_impl(config_test_case_t startup_test)
{
    config_nor_geometry_t geometry = {0};
    int rc;

    if (startup_test != CONFIG_TEST_NONE || !g_mounted)
    {
        // 为本次尝试建立独立记录，防止沿用上一次的命中或扫描数据。
        g_store_nor_diag = (config_store_nor_diag_t)
        {
            .requested_case = startup_test
        };
    }

    if (g_store_backend == CONFIG_BACKEND_RAM ||
        (startup_test != CONFIG_TEST_NONE &&(g_mounted || g_store_nor_cfg != NULL)))
    {
        return -RT_EBUSY;
    }

    g_store_backend = CONFIG_BACKEND_NOR;

    if (g_mounted)
    {
        return 0;
    }

    if (g_store_nor_cfg == NULL)
    {
        g_store_nor_diag.step = CONFIG_STORE_NOR_PROBE;

#if WATCH_CONFIG_TEST_ENABLE
        if (startup_test == CONFIG_TEST_NOR_REGISTER_FAIL)
        {
            rc = config_nor_probe_test_register_fail(&geometry);

            // 只有首次注册调用点真正被替换，才登记为注入命中。
            if (geometry.register_fail_injected)
            {
                g_store_nor_diag.injected_case = CONFIG_TEST_NOR_REGISTER_FAIL;
            }
        }
        else
#endif
        {
            rc = config_nor_probe(&geometry);
        }

        g_store_nor_diag.probe_stage = geometry.stage;
        g_store_nor_diag.probe_rc = rc;

        if (rc != RT_EOK)
        {
            return rc;
        }

        g_store_nor_diag.step = CONFIG_STORE_NOR_PREPARE;
        rc = config_nor_lfs_prepare(&g_store_nor_cfg);
        if (rc != RT_EOK)
        {
            return rc;
        }

        g_store_nor_length = geometry.length;
    }

    g_store_nor_diag.step = CONFIG_STORE_NOR_MOUNT;
    g_store_nor_diag.mount_attempted = true;

#if WATCH_CONFIG_TEST_ENABLE
    if (startup_test == CONFIG_TEST_NOR_MOUNT_FAIL)
    {
        // probe 和 prepare 已完成。替换挂载结果，交给上层执行真实扫描。
        g_store_nor_diag.injected_case = CONFIG_TEST_NOR_MOUNT_FAIL;
        rc = LFS_ERR_CORRUPT;
    }
    else
#endif
    {
        rc = lfs_mount(&g_lfs, g_store_nor_cfg);
    }

    g_store_nor_diag.mount_rc = rc;

    if (rc == 0)
    {
        g_mounted = true;
    }

    return rc;
}

/*
 * 简介：扫描整个 NOR 配置分区，判断它是否处于全 0xFF 的擦除态。
 * 输入：blank 为调用者提供的布尔输出。
 * 返回值：扫描完整返回 0，扫描错误或长度不完整返回负错误。
 * 说明：只有完整读取了已核验的分区长度，才发布空白结论。
 */
int config_store_scan_blank_nor(bool *blank)
{
    config_nor_scan_t scan = {0};
    int rc;

    if (blank == NULL)
    {
        return -RT_EINVAL;
    }
    *blank = false;

    if (g_store_backend != CONFIG_BACKEND_NOR || g_store_nor_cfg == NULL)
    {
        return -RT_EINVAL;
    }

    g_store_nor_diag.step = CONFIG_STORE_NOR_SCAN;
    g_store_nor_diag.scan_attempted = true;

    rc = config_nor_scan(&scan);

    g_store_nor_diag.bytes_scanned = scan.bytes_scanned;
    g_store_nor_diag.non_ff_bytes = scan.non_ff_bytes;

    // 扫描函数报告成功后，再核对它覆盖了整段已核验的分区。
    if (rc == RT_EOK && scan.bytes_scanned != g_store_nor_length)
    {
        rc = -RT_EIO;
    }
    g_store_nor_diag.scan_rc = rc;

    if (rc != RT_EOK)
    {
        return rc;
    }

    *blank = (scan.non_ff_bytes == 0u);
    return 0;
}

/*
 * 简介：在已确认全空的专用 NOR 区执行一次 LittleFS 格式化。
 * 输入：无。调用前服务已受理显式初始化请求。
 * 返回值：成功返回 0，拒绝或失败返回对应错误。
 * 说明：格式化前重新全扫。写窗口只覆盖 lfs_format()，
 *       返回后由服务决定是否以关闭的写窗口重新挂载。
 */
int config_store_init_blank_nor(void)
{
    bool blank;
    int rc;

    if (g_store_backend != CONFIG_BACKEND_NOR || g_store_nor_cfg == NULL)
    {
        return -RT_EINVAL;
    }
    if (g_mounted || g_nor_format_attempted)
    {
        return -RT_EBUSY;
    }

    // 使用本次操作之前的扫描结果判断介质内容。
    rc = config_store_scan_blank_nor(&blank);
    if (rc != 0)
    {
        return rc;
    }
    if (!blank)
    {
        return -RT_EBUSY;
    }

    g_store_nor_diag.step = CONFIG_STORE_NOR_INIT_GATE;
    rc = config_nor_begin_write(CONFIG_NOR_WRITE_INIT);
    if (rc != RT_EOK)
    {
        return rc;
    }

    // 锁存实际格式化尝试。即使 lfs_format() 返回错误，本次上电也保留该事实。
    g_store_nor_diag.step = CONFIG_STORE_NOR_FORMAT;
    g_nor_format_attempted = true;
    rc = lfs_format(&g_lfs, g_store_nor_cfg);

    // lfs_format() 的成功和失败共用这一条关闭路径。
    config_nor_end_write();
    return rc;
}

/*
 * 简介：取得 NOR 文件层最近的诊断步骤。
 * 输入：无。由拥有文件层的 worker 调用。
 * 返回值：诊断数据的值副本。
 * 说明：worker 将其放进服务快照后，Shell 可以读取。
 */
config_store_nor_diag_t config_store_get_nor_diag(void)
{
    return g_store_nor_diag;
}

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：在已挂载的 RAM 卷中制作 CRC 错误或截断的 B 副本。
 * 输入：test 只接受 CONFIG_TEST_RAM_CRC 或 CONFIG_TEST_RAM_TRUNC。
 * 返回值：试件写入、同步和关闭均成功时返回 0；
 *         后端、用例或试件前置条件不符时返回 LFS_ERR_INVAL；
 *         文件操作失败时保留第一个错误，短写返回 LFS_ERR_IO。
 * 说明：仅 cfgwork 在没有其他文件句柄打开时调用。
 *       首先确认 A/1/50% 和 B/2/60% 均有效，通过后才允许截断固定路径 /cfg.b。
 *       写入错误发生后，B 的内容可能已经变化，应保留错误现场。
 */
int config_store_test_damage_ram_b(config_test_case_t test)
{
    config_record_t slot_a;
    config_record_t slot_b;
    uint8_t encoded[CONFIG_V1_RECORD_SIZE];
    lfs_size_t write_size = (lfs_size_t)sizeof(encoded);
    lfs_file_t file = {0};
    lfs_ssize_t written;
    int rc;
    int close_rc;

    // 在打开任何文件之前验证测试类型和后端，故障注入只作用于 RAM 卷。
    if ((test != CONFIG_TEST_RAM_CRC && test != CONFIG_TEST_RAM_TRUNC) ||
        g_store_backend != CONFIG_BACKEND_RAM || !g_mounted)
    {
        return LFS_ERR_INVAL;
    }

    // 从真实文件读回 A，要求它可以充当回退副本。
    slot_a = config_store_read_slot(CONFIG_SLOT_ID_A, &rc);
    if (rc != 0)
    {
        return rc;
    }
    if (slot_a.state != CONFIG_SLOT_VALID ||
        slot_a.sequence != UINT32_C(1) ||
        slot_a.values.brightness_pct != UINT8_C(50))
    {
        return LFS_ERR_INVAL;
    }

    // 从真实文件读回 B，确保本轮破坏的是预期的较新副本。
    slot_b = config_store_read_slot(CONFIG_SLOT_ID_B, &rc);
    if (rc != 0)
    {
        return rc;
    }
    if (slot_b.state != CONFIG_SLOT_VALID ||
        slot_b.sequence != UINT32_C(2) ||
        slot_b.values.brightness_pct != UINT8_C(60))
    {
        return LFS_ERR_INVAL;
    }

    // 按 B 的配置值和序号重新编码一条完整、合法的 V1 记录。
    if (config_encode_v1(&slot_b.values, slot_b.sequence,
                         encoded, sizeof(encoded)) != CONFIG_CODEC_OK)
    {
        return LFS_ERR_INVAL;
    }

    if (test == CONFIG_TEST_RAM_CRC)
    {
        // V1 的 CRC 字段从字节 12 开始。翻转一位，保留完整的 24 B 长度。
        encoded[12] ^= UINT8_C(1);
    }
    else
    {
        // 保留原有字节，只写前 23 B，让解码器在长度检查时拒绝该记录。
        --write_size;
    }

    // 以写入方式打开固定的 B 路径，并截断旧内容。
    // 两次 read_slot() 已关闭各自的文件句柄，这里可复用 g_file_cfg 的文件缓存。
    rc = lfs_file_opencfg(&g_lfs, &file, "/cfg.b",
                          LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC,
                          &g_file_cfg);
    if (rc != 0)
    {
        return rc;
    }

    // file_write 返回实际写入字节数或负错误。试件必须恰好写满本轮指定长度。
    written = lfs_file_write(&g_lfs, &file, encoded, write_size);
    if (written != (lfs_ssize_t)write_size)
    {
        rc = (written < 0) ? (int)written : LFS_ERR_IO;
    }
    else
    {
        // 提交 LittleFS 中待写的文件数据和元数据，保留同步结果。
        rc = lfs_file_sync(&g_lfs, &file);
    }

    // 成功打开的句柄统一关闭一次。写入或同步出错时，优先返回该错误。
    close_rc = lfs_file_close(&g_lfs, &file);
    return (rc != 0) ? rc : close_rc;
}
#endif