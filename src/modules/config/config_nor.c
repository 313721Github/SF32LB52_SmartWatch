#include "config_nor.h"

#include <drivers/mtd_nor.h>
#include <limits.h>
#include <string.h>
#include "bf0_hal_aon.h"
#include "bf0_hal_lrc_cal.h"

#include "drv_flash.h"
#include "flash_table.h"
#include "ptab.h"
#include "lfs.h"
#include "config_test.h"

// 编译期检查任务 08 所需的功能开关和分区宏。缺少任意一项就停止编译。
#if !defined(RT_USING_LITTLE_FS) || !defined(RT_USING_MTD_NOR) || \
    !defined(BSP_USING_NOR_FLASH2) || !defined(WATCH_CFG_REGION_START_ADDR) || \
    !defined(WATCH_CFG_REGION_SIZE) || !defined(WATCH_CFG_REGION_OFFSET)
#error "Task08 needs LittleFS, NOR MTD and the project configuration partition"
#endif

#define CONFIG_NOR_SCAN_CHUNK 256u  // 只读扫描时，每轮最多读取 256 字节
#define CONFIG_NOR_EXPECTED_CAPACITY UINT32_C(0x01000000)  // 当前板型标称 16 MiB NOR

// NOR 版 LittleFS 的 I/O 粒度和块设备参数。
#define CONFIG_NOR_LFS_READ_SIZE       32u      // 最小读取粒度，读偏移和长度须按 32 B 对齐
#define CONFIG_NOR_LFS_PAGE_SIZE      256u      // NOR 编程页大小，当前按 256 B 整页编程
#define CONFIG_NOR_LFS_ERASE_SIZE    4096u      // 预期的扇区擦除大小，每个 LittleFS 块对应一个扇区
#define CONFIG_NOR_LFS_BLOCK_COUNT    16u       // 配置区预期块数，64 KiB ÷ 4 KiB = 16
#define CONFIG_NOR_LFS_LOOKAHEAD_SIZE  8u       // 空闲块查找位图的缓冲大小，单位字节
#define CONFIG_NOR_LFS_BLOCK_CYCLES  100        // 控制元数据块迁移的周期，用于磨损均衡

static struct lfs_config g_nor_lfs_cfg;            // NOR 卷的静态配置，保存块设备几何、I/O 回调和缓存指针，挂载期间持续有效。
static rt_thread_t g_nor_owner;                    // 持有 NOR 卷的 cfgwork 线程句柄，用于校验回调调用者和写窗口归属。
static config_nor_write_scope_t g_nor_write_scope; // 当前写权限范围。静态零初始化对应 NONE，编程和擦除默认关闭。
static config_nor_geometry_t g_config_geometry;    // 保存配置区边界、实测 NOR 几何和设备注册状态，供边界检查和诊断使用。


// LittleFS 的读缓存，当前为 256 B，缓冲起始地址按 8 B 对齐。
static uint8_t g_nor_read_cache[CONFIG_NOR_LFS_CACHE_SIZE] __attribute__((aligned(8)));
// LittleFS 的编程缓存，暂存待写数据。当前为 256 B，起始地址按 8 B 对齐。
static uint8_t g_nor_prog_cache[CONFIG_NOR_LFS_CACHE_SIZE] __attribute__((aligned(8)));
// LittleFS 分配块时使用的查找位图缓冲，每一位对应一个候选块。起始地址按 8 B 对齐。
static uint8_t g_nor_lookahead[CONFIG_NOR_LFS_LOOKAHEAD_SIZE] __attribute__((aligned(8)));
// 仅 worker 使用。用于暂存单页编程源数据，以及编程和擦除后的读回核验。
static uint8_t g_nor_verify_page[CONFIG_NOR_LFS_PAGE_SIZE]__attribute__((aligned(8)));

// 本次上电期间，SDK 是否已成功注册过这个静态 MTD 对象。
static bool g_config_mtd_registered_once;

static config_nor_io_stats_t g_nor_io_stats;
//公开函数声明
rt_err_t config_nor_lfs_prepare(const struct lfs_config **out); //核验 NOR 配置区，为配置 worker 准备并返回 LittleFS 卷配置
rt_err_t config_nor_begin_write(config_nor_write_scope_t scope);//为配置 worker 开启一次受限的 NOR 写窗口
void config_nor_end_write(void);                        //结束当前 NOR 写窗口，恢复默认禁止编程和擦除的状态
rt_err_t config_nor_probe(config_nor_geometry_t *out);  //正常探测并注册 cfg_nor
rt_err_t config_nor_scan(config_nor_scan_t *out);       //只读扫描整个配置候选区，汇总非 0xFF 字节
config_nor_io_stats_t config_nor_get_io_stats(void);    //复制一份一致的物理写擦计数

bool config_nor_timer_sample(uint32_t *count);
void config_nor_record_file_sync(uint32_t start, uint32_t end);

#if WATCH_CONFIG_TEST_ENABLE
rt_err_t config_nor_probe_test_register_fail(config_nor_geometry_t *out);   //在首次注册调用点注入一次 NOR MTD 注册错误
#endif
//私有函数声明
static rt_err_t config_nor_probe_impl(config_nor_geometry_t *out,
                                            bool simulate_register_fail);   //核验并注册 cfg_nor，可在首次注册调用点注入一次错误
static rt_err_t config_nor_check_geometry(config_nor_geometry_t *info);     //检查配置分区、NOR 身份和运行几何
static bool config_nor_range_ok(rt_off_t offset, uint32_t length);          //判断分区相对字节范围能否安全交给底层驱动

static rt_uint32_t config_mtd_read_id(struct rt_mtd_nor_device *device);    //返回注册时缓存的 NOR ID
static rt_size_t config_mtd_read(struct rt_mtd_nor_device *device,rt_off_t offset,
                                    rt_uint8_t *buffer,rt_uint32_t length); //从配置区读取受限字节范围
static rt_size_t config_mtd_deny_write(struct rt_mtd_nor_device *device,rt_off_t offset,
                                       const rt_uint8_t *buffer,rt_uint32_t length);    //拒绝公开 MTD 的任意写入
static rt_err_t config_mtd_deny_erase(struct rt_mtd_nor_device *device,
                                      rt_off_t offset, rt_uint32_t length); //拒绝通过公开 MTD 设备发起的擦除

static bool config_nor_lfs_is_owner(const struct lfs_config *c);        //判断当前线程是否持有本模块的 NOR LittleFS 卷
static bool config_nor_lfs_span_ok(const struct lfs_config *c,lfs_block_t block,lfs_off_t off,
                                  lfs_size_t size,uint32_t alignment,uint32_t *address);  //检查 LittleFS 的块内访问范围，并将其换算成 NOR 绝对地址
static int config_nor_lfs_lock_check(const struct lfs_config *c);       //为 NOR 卷的 LittleFS 加锁和解锁回调检查调用归属
static int config_nor_lfs_sync(const struct lfs_config *c);             //完成 NOR 块设备的同步回调
static int config_nor_lfs_read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off,
                               void *buffer, lfs_size_t size);          //从 NOR 配置分区读取 LittleFS 请求的数据
static int config_nor_lfs_prog(const struct lfs_config *c,lfs_block_t block,lfs_off_t off,
                               const void *buffer,lfs_size_t size);    //在 NOR 配置分区内逐页编程，并在每页写入后读回核验
static int config_nor_lfs_erase(const struct lfs_config *c, lfs_block_t block);
static void config_nor_count(uint32_t *counter);    //增加一个 NOR 回调计数

static void config_nor_update_timing(config_nor_timing_t *timing,uint32_t start,uint32_t end);  //将一次有效测量加入指定统计项
//MTD 设备对象和操作表
// cfg_nor 的 MTD 设备对象。注册时把它交给 RT-Thread 设备框架。
static struct rt_mtd_nor_device g_config_mtd;
// cfg_nor 的驱动操作表，指定框架收到各类请求时调用的函数。
static const struct rt_mtd_nor_driver_ops g_config_mtd_ops =
{
    .read_id = config_mtd_read_id,        // 查询配置区所在 NOR 的芯片 ID
    .read = config_mtd_read,              // 检查配置区内的读取范围，再调用底层驱动
    .write = config_mtd_deny_write,       // 当前只读阶段，拒绝写入请求
    .erase_block = config_mtd_deny_erase, // 当前只读阶段，拒绝擦除请求
    .control = RT_NULL                   // 可选的设备控制回调，当前留空
};

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：正常探测并注册 cfg_nor。
 * 输入：out 为几何和探测阶段输出。
 * 返回值：返回探测、注册及回查结果。
 */
rt_err_t config_nor_probe(config_nor_geometry_t *out)
{
    return config_nor_probe_impl(out, false);
}

#if WATCH_CONFIG_TEST_ENABLE
/*
 * 简介：在首次注册调用点注入一次 NOR MTD 注册错误。
 * 输入：out 为几何和注入命中标记输出。
 * 返回值：命中时返回 -RT_EIO，提前失败时保留对应错误。
 */
rt_err_t config_nor_probe_test_register_fail(config_nor_geometry_t *out)
{
    return config_nor_probe_impl(out, true);
}
#endif

/*
 * 简介：只读扫描整个配置候选区，汇总非 0xFF 字节。
 * 输入：out 为调用者提供的非空缓冲，probe 必须已成功。
 * 返回值：完整扫描返回 RT_EOK。遇短读返回 -RT_EIO，并保留此前的扫描结果。
 * 说明：按固定小块读 MTD，扫描范围由注册几何决定。
 */
rt_err_t config_nor_scan(config_nor_scan_t *out)
{
    uint8_t block[CONFIG_NOR_SCAN_CHUNK];
    uint32_t offset = 0u;
    uint32_t chunk;
    rt_device_t found;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    *out = (config_nor_scan_t){ .first_non_ff_offset = UINT32_MAX };

    // 先确认 probe 已成功，再核对设备名仍指向本模块的 MTD 对象。
    if (!g_config_geometry.registered ||
        g_config_geometry.stage != CONFIG_NOR_STAGE_READY)
    {
        return -RT_EIO;
    }

    found = rt_device_find(CONFIG_NOR_DEVICE_NAME);
    if (found != &g_config_mtd.parent ||
        found->type != RT_Device_Class_MTD)
    {
        return -RT_EIO;
    }

    while (offset < g_config_geometry.length)
    {
        // 每次最多读一个缓冲区，最后一轮只读分区内剩余的字节。
        chunk = g_config_geometry.length - offset;
        if (chunk > CONFIG_NOR_SCAN_CHUNK)
        {
            chunk = CONFIG_NOR_SCAN_CHUNK;
        }

        // 只有这一段完整读出，才用它更新统计。
        if (rt_mtd_nor_read(&g_config_mtd, (rt_off_t)offset, block, chunk) != chunk)
        {
            return -RT_EIO;
        }

        for (uint32_t i = 0u; i < chunk; ++i)
        {
            if (block[i] != UINT8_C(0xFF))
            {
                if (out->first_non_ff_offset == UINT32_MAX)
                {
                    // offset 是本段在分区内的起点，i 是字节在本段内的位置。
                    out->first_non_ff_offset = offset + i;
                }
                ++out->non_ff_bytes;
            }
        }

        offset += chunk;
        out->bytes_scanned = offset;
    }

    return RT_EOK;
}


/*
 * 简介：核验 NOR 配置区，为配置 worker 准备并返回 LittleFS 卷配置。
 * 输入：out 为调用者提供的配置指针输出地址。调用前应已完成 cfg_nor 探测和注册。
 * 返回值：成功返回 RT_EOK，并通过 *out 返回静态配置的地址。
 *         参数、线程上下文或几何不符时返回 -RT_EINVAL；
 *         卷已被其他线程绑定时返回 -RT_EBUSY；
 *         MTD 设备身份或配置区就绪检查失败时返回 -RT_EIO。
 * 说明：由 cfgwork 串行调用。首次成功时初始化配置并绑定当前线程，
 *       后续由同一线程复用。out 有效时，失败路径保证 *out 为空。
 */
rt_err_t config_nor_lfs_prepare(const struct lfs_config **out)
{
    rt_thread_t self = rt_thread_self(); // 当前线程句柄，用于绑定卷的拥有者
    rt_device_t device;                 // 按设备名找到的 RT-Thread 通用设备对象

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 先清空调用者的输出，只有所有检查通过后才发布配置指针。
    *out = RT_NULL;

    if (self == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 已有拥有者时，只允许同一个 worker 再次取得配置。
    if (g_nor_owner != RT_NULL && g_nor_owner != self)
    {
        return -RT_EBUSY;
    }

    // 按名字查找设备，并核对它确实是本模块注册的 MTD 对象。
    // config_nor_range_ok(0, 1u) 只检查分区就绪状态和范围，不发起读取。
    device = rt_device_find(CONFIG_NOR_DEVICE_NAME);
    if (device != &g_config_mtd.parent ||
        device->type != RT_Device_Class_MTD ||
        !config_nor_range_ok(0, 1u))
    {
        return -RT_EIO;
    }

    // 核对实测几何是否符合当前后端约定：256 B 页、4096 B 扇区、16 个块。
    if (g_config_geometry.page_size != CONFIG_NOR_LFS_PAGE_SIZE ||
        g_config_geometry.erase_size != CONFIG_NOR_LFS_ERASE_SIZE ||
        g_config_geometry.block_count != CONFIG_NOR_LFS_BLOCK_COUNT)
    {
        return -RT_EINVAL;
    }

    // 首次绑定时初始化静态配置。后续调用复用同一对象，
    // 让已挂载的卷可以一直持有这份配置。
    if (g_nor_owner == RT_NULL)
    {
        g_nor_lfs_cfg = (struct lfs_config)
        {
            // LittleFS 通过这些回调访问 NOR 配置分区。
            .read = config_nor_lfs_read,
            .prog = config_nor_lfs_prog,
            .erase = config_nor_lfs_erase,
            .sync = config_nor_lfs_sync,
#ifdef LFS_THREADSAFE
            // 卷由 worker 独占，两个回调共用同一个归属检查。
            .lock = config_nor_lfs_lock_check,
            .unlock = config_nor_lfs_lock_check,
#endif
            .read_size = CONFIG_NOR_LFS_READ_SIZE,         // 最小读取粒度
            .prog_size = g_config_geometry.page_size,     // 最小编程粒度，等于一页
            .block_size = g_config_geometry.erase_size,   // 逻辑块大小，等于一个擦除扇区
            .block_count = g_config_geometry.block_count, // 配置卷的块数
            .block_cycles = CONFIG_NOR_LFS_BLOCK_CYCLES,   // 元数据块迁移参数
            .cache_size = sizeof(g_nor_prog_cache),       // 读、编程及单文件的缓存大小
            .lookahead_size = sizeof(g_nor_lookahead),    // 空闲块查找位图大小
            .read_buffer = g_nor_read_cache,              // 卷的静态读缓存
            .prog_buffer = g_nor_prog_cache,              // 卷的静态编程缓存
            .lookahead_buffer = g_nor_lookahead           // 空闲块查找位图缓冲
        };

        // 配置完整建立后，再把当前线程登记为卷的拥有者。
        g_nor_owner = self;
    }

    // 借出模块持有的静态配置，供调用者传给 lfs_mount()。
    *out = &g_nor_lfs_cfg;
    return RT_EOK;
}

/*
 * 简介：为配置 worker 开启一次受限的 NOR 写窗口。
 * 输入：scope 为本次操作类型，取 CONFIG_NOR_WRITE_INIT（显式格式化）
 *       或 CONFIG_NOR_WRITE_COMMIT（一次 A/B 提交）。
 * 返回值：成功开启返回 RT_EOK；scope 非法返回 -RT_EINVAL；
 *         调用者未持有 NOR 卷或已有写窗口时返回 -RT_EBUSY。
 * 说明：写窗口只允许卷拥有者开启，且不能嵌套。
 *       本函数只设置权限状态，实际编程和擦除由 LittleFS 回调执行。
 */
rt_err_t config_nor_begin_write(config_nor_write_scope_t scope)
{
    bool allowed = scope == CONFIG_NOR_WRITE_INIT ||
                scope == CONFIG_NOR_WRITE_COMMIT;

    #if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_TEST_NOR_SPACE
    allowed = allowed || scope == CONFIG_NOR_WRITE_TEST_SPACE;
    #endif

    if (!allowed)
    {
        return -RT_EINVAL;
    }

    // 要求当前线程持有该卷，并且上一次写窗口已经关闭。
    if (!config_nor_lfs_is_owner(&g_nor_lfs_cfg) ||
        g_nor_write_scope != CONFIG_NOR_WRITE_NONE)
    {
        return -RT_EBUSY;
    }

    // 记录本次操作类型，后续编程和擦除回调据此检查写权限。
    g_nor_write_scope = scope;
    return RT_EOK;
}

/*
 * 简介：结束当前 NOR 写窗口，恢复默认禁止编程和擦除的状态。
 * 输入：无。由成功开启窗口的配置 worker 调用。
 * 返回值：无。
 * 说明：写操作无论成功还是失败，拥有者都要关闭窗口。
 *       重复关闭时状态仍为 NONE，其他线程调用时状态保持原值。
 */
void config_nor_end_write(void)
{
    // 只有卷拥有者可以清除本次写权限。
    if (config_nor_lfs_is_owner(&g_nor_lfs_cfg))
    {
        g_nor_write_scope = CONFIG_NOR_WRITE_NONE;
    }
}

/*
 * 简介：复制一份一致的物理写擦计数。
 * 输入：无。
 * 返回值：计数的值副本。
 * 说明：Shell 在函数返回后打印。
 */
config_nor_io_stats_t config_nor_get_io_stats(void)
{
    config_nor_io_stats_t stats;

    rt_enter_critical();
    stats = g_nor_io_stats;
    rt_exit_critical();

    stats.clock_valid = false;
    stats.clock_hz = 0u;

    if (HAL_GTIMER_IS_ENABLED())
    {
        const float hz = HAL_LPTIM_GetFreq();

        if (hz >= 1.0f && hz < (float)UINT32_MAX)
        {
            stats.clock_hz = (uint32_t)(hz + 0.5f);
            stats.clock_valid = true;
        }
    }

    return stats;
}

/*
 * 简介：读取板级已启动的 GTIMER。
 * 输入：count 为调用者提供的可写计数输出。
 * 返回值：读取成功返回 true，输出为空或计时器未启用返回 false。
 * 说明：失败时保持输出原值。
 */
bool config_nor_timer_sample(uint32_t *count)
{
    if (count == RT_NULL || !HAL_GTIMER_IS_ENABLED())
    {
        return false;
    }

    *count = HAL_GTIMER_READ();
    return true;
}

/*
 * 简介：记录一次 NOR 文件同步耗时。
 * 输入：start 和 end 均为有效采样。
 * 返回值：无。
 * 说明：调用方在 lfs_file_sync() 返回后记录，成功和失败均可计时。
 */
void config_nor_record_file_sync(uint32_t start, uint32_t end)
{
    config_nor_update_timing(&g_nor_io_stats.file_sync_time, start, end);
}
/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：核验并注册 cfg_nor，可在首次注册调用点注入一次错误。
 * 输入：out 为几何输出；simulate_register_fail 表示本次模拟注册失败。
 * 返回值：注册与回查成功返回 RT_EOK，失败时输出已取得的几何和阶段。
 * 说明：注入发生在几何核验之后，命中时沿用真实的注册失败返回路径。
 */
static rt_err_t config_nor_probe_impl(config_nor_geometry_t *out,bool simulate_register_fail)
{
    config_nor_geometry_t candidate =
    {
        .stage = CONFIG_NOR_STAGE_LAYOUT,
        .start = WATCH_CFG_REGION_START_ADDR,
        .length = WATCH_CFG_REGION_SIZE
    };
    rt_device_t found;
    rt_err_t result;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    found = rt_device_find(CONFIG_NOR_DEVICE_NAME);

#if WATCH_CONFIG_TEST_ENABLE
    // 已注册或名称已占用时，当前调用无法覆盖首次注册。
    if (simulate_register_fail && (g_config_mtd_registered_once || found != RT_NULL))
    {
        candidate.stage = CONFIG_NOR_STAGE_REGISTER;
        *out = candidate;
        return -RT_EBUSY;
    }
#else
    (void)simulate_register_fail;
#endif

    if (g_config_mtd_registered_once || found != RT_NULL)
    {
        // 重复探测时，只有设备身份、类型和缓存状态都对得上，才复用结果。
        if (found == &g_config_mtd.parent &&
            found->type == RT_Device_Class_MTD &&
            g_config_geometry.stage == CONFIG_NOR_STAGE_READY &&
            g_config_geometry.registered)
        {
            *out = g_config_geometry;
            return RT_EOK;
        }

        // 已注册过的对象保留原几何，用注册失败阶段关闭后续读取。
        if (g_config_mtd_registered_once)
        {
            candidate = g_config_geometry;
        }
        candidate.stage = CONFIG_NOR_STAGE_REGISTER;
        candidate.registered = false;
        g_config_geometry = candidate;
        *out = candidate;

        if (found != RT_NULL && found != &g_config_mtd.parent)
        {
            return -RT_EBUSY;  // 设备名已被其他对象占用
        }
        return -RT_EIO;        // 本模块的注册状态或设备身份异常
    }

    result = config_nor_check_geometry(&candidate);
    if (result != RT_EOK)
    {
        *out = candidate;
        return result;
    }

    // MTD 块编号从配置区内的 0 开始。物理基址由读取回调单独加上。
    candidate.stage = CONFIG_NOR_STAGE_REGISTER;
    g_config_mtd.block_start = 0u;
    g_config_mtd.block_end = candidate.block_count;
    g_config_mtd.block_size = candidate.erase_size;
    g_config_mtd.sector_size = candidate.erase_size;
    g_config_mtd.ops = &g_config_mtd_ops;

    // 先缓存已核验的几何。状态仍为 REGISTER，读取检查尚未放行。
    g_config_geometry = candidate;
#if WATCH_CONFIG_TEST_ENABLE
    if (simulate_register_fail)
    {
        // 几何已核验，阶段已为 REGISTER。模拟本次 SDK 调用返回错误。
        candidate.register_fail_injected = true;
        result = -RT_EIO;
    }
    else
#endif
    {
        result = rt_mtd_nor_register_device(CONFIG_NOR_DEVICE_NAME,&g_config_mtd);
    }
    if (result != RT_EOK)
    {
        *out = candidate;
        return result;
    }
    g_config_mtd_registered_once = true;

    // SDK 返回成功后，回查设备名是否确实指向本模块的 MTD 对象。
    found = rt_device_find(CONFIG_NOR_DEVICE_NAME);
    if (found != &g_config_mtd.parent ||
        found->type != RT_Device_Class_MTD)
    {
        *out = candidate;
        return -RT_EIO;
    }

    // 注册与回查均通过后，才发布 READY，允许后续只读扫描。
    candidate.stage = CONFIG_NOR_STAGE_READY;
    candidate.registered = true;
    g_config_geometry = candidate;
    *out = candidate;

    return RT_EOK;
}
/*
 * 简介：检查配置分区、NOR 身份和运行几何。
 * 输入：info 为借用的诊断输出，非空。调用前已填候选起点和长度。
 * 返回值：全部通过时返回 RT_EOK，失败时保留阶段和已取得的观测值。
 * 说明：由 Shell 线程调用。核验期间只查询设备信息。
 */
static rt_err_t config_nor_check_geometry(config_nor_geometry_t *info)
{
    const FLASH_HandleTypeDef *first_handle;
    const FLASH_HandleTypeDef *last_handle;
    int raw_id;
    int reported_capacity;
    int capacity_by_id;
    int erase_alignment;
    uint32_t jedec_id;
    uint8_t manufacturer;
    uint8_t memory_type;
    uint8_t density;
    uint64_t candidate_end;
    uint64_t flash_end;

    info->stage = CONFIG_NOR_STAGE_LAYOUT;

    // 先用 64 位计算右端地址，确认可表示后再存入 32 位字段。
    candidate_end = (uint64_t)info->start + info->length;
    if (info->length == 0u || candidate_end > UINT32_MAX)
    {
        return -RT_EINVAL;
    }
    info->end_exclusive = (uint32_t)candidate_end;

    // 核对配置区正好位于资源区与 DFU KVDB 之间，且偏移以 Flash2 为基准。
    if ((uint64_t)FS_REGION_START_ADDR + FS_REGION_SIZE != info->start ||
        candidate_end != KVDB_DFU_REGION_START_ADDR ||
        (uint64_t)FLASH2_BASE_ADDR + WATCH_CFG_REGION_OFFSET != info->start)
    {
        return -RT_EINVAL;
    }

    info->stage = CONFIG_NOR_STAGE_HANDLE;

    // 右端地址不属于配置区，因此查询最后一个实际字节 end_exclusive - 1。
    first_handle = rt_flash_get_handle_by_addr(info->start);
    if (first_handle == RT_NULL)
    {
        return -RT_EIO;
    }

    info->flash_base = first_handle->base;
    last_handle = rt_flash_get_handle_by_addr(info->end_exclusive - 1u);
    if (last_handle != first_handle ||
        first_handle->isNand != SPI_MODE_NOR ||
        info->flash_base != FLASH2_BASE_ADDR)
    {
        return -RT_EINVAL;
    }

    info->stage = CONFIG_NOR_STAGE_ID;

    // 保留 SDK 的原始读数。拆分 JEDEC ID 时只取有效的低 24 位。
    raw_id = rt_flash_read_id(info->start);
    info->jedec_raw = (uint32_t)raw_id;
    jedec_id = info->jedec_raw & UINT32_C(0x00FFFFFF);
    if (raw_id <= 0 || jedec_id == 0u || jedec_id == UINT32_C(0x00FFFFFF))
    {
        return -RT_EIO;
    }

    manufacturer = (uint8_t)jedec_id;
    memory_type = (uint8_t)(jedec_id >> 8);
    density = (uint8_t)(jedec_id >> 16);

    // SDK 的查表参数顺序是制造商、密度、类型。
    capacity_by_id = spi_flash_get_size_by_id(manufacturer, density, memory_type);
    if (capacity_by_id <= 0)
    {
        return -RT_EIO;
    }
    info->jedec_capacity = (uint32_t)capacity_by_id;

    info->stage = CONFIG_NOR_STAGE_GEOMETRY;

    reported_capacity = rt_flash_get_total_size(info->start);
    erase_alignment = rt_flash_get_erase_alignment(info->start);

    // 只把有效的正数转换为无符号值。即使某项失败，也保留另一项的读数。
    if (reported_capacity > 0)
    {
        info->driver_capacity = (uint32_t)reported_capacity;
    }
    if (erase_alignment > 0)
    {
        info->erase_size = (uint32_t)erase_alignment;
    }
    if (first_handle->dualFlash <= 1u)
    {
        // 记录 SDK 对单片或双片模式采用的编程页大小。
        info->page_size = (uint32_t)QSPI_NOR_PAGE_SIZE << first_handle->dualFlash;
    }

    if (reported_capacity <= 0 || erase_alignment <= 0)
    {
        return -RT_EIO;
    }

    // 当前方案只接受单片 16 MiB NOR，擦除粒度必须符合固定 SDK 的单片规则。
    if (first_handle->dualFlash != 0u ||
        info->driver_capacity != info->jedec_capacity ||
        info->jedec_capacity != CONFIG_NOR_EXPECTED_CAPACITY ||
        info->erase_size != (uint32_t)QSPI_NOR_SECT_SIZE)
    {
        return -RT_EINVAL;
    }

    // 容量一致后，用其计算物理末端，再检查区间和擦除块对齐。
    flash_end = (uint64_t)info->flash_base + info->driver_capacity;
    if (info->start < info->flash_base ||
        candidate_end > flash_end ||
        (info->start - info->flash_base) % info->erase_size != 0u ||
        info->length % info->erase_size != 0u)
    {
        return -RT_EINVAL;
    }

    info->block_count = info->length / info->erase_size;
    return RT_EOK;
}

/*
 * 简介：判断分区相对字节范围能否安全交给底层驱动。
 * 输入：offset 为有符号字节偏移，length 为请求字节数。
 * 返回值：设备已就绪且整个非空区间位于配置区时返回 true。
 * 说明：先拒绝负偏移，再检查长度是否适合 rt_flash_read() 的 int。
 */
static bool config_nor_range_ok(rt_off_t offset, uint32_t length)
{
    uint32_t relative;

    // 设备须已核验并注册。读取长度必须能安全传给底层的 int 参数。
    if (g_config_geometry.stage != CONFIG_NOR_STAGE_READY ||
        !g_config_geometry.registered ||
        offset < 0 ||length == 0u ||
        length > (uint32_t)INT_MAX)
    {
        return false;
    }

    // 先确认起点在分区内，再转换为 uint32_t，避免偏移被截断。
    if ((uint64_t)offset >= g_config_geometry.length)
    {
        return false;
    }
    relative = (uint32_t)offset;

    // 用剩余空间判断整段是否放得下，避免 offset + length 加法溢出。
    return length <= g_config_geometry.length - relative;
}

/*
 * 简介：返回注册时缓存的 NOR ID。
 * 输入：device 应为本模块持有的 MTD 对象。
 * 返回值：属于本设备时返回缓存 ID，其他情况返回 0。
 * 说明：读取已发布数据。
 */
static rt_uint32_t config_mtd_read_id(struct rt_mtd_nor_device *device)
{
    return device == &g_config_mtd && g_config_geometry.registered
           ? g_config_geometry.jedec_raw : 0;
}

/*
 * 简介：从配置区读取受限字节范围。
 * 输入：device 应为本模块的 MTD；buffer 借用且非空，容量至少为 length；
 *       offset 是相对于配置区起点的字节偏移。
 * 返回值：完整读取返回字节数，拒绝或读取不足返回 0。
 * 说明：先查对象和边界，再调用固定 SDK 的 NOR 读取。
 */
static rt_size_t config_mtd_read(struct rt_mtd_nor_device *device,rt_off_t offset,
                                rt_uint8_t *buffer,rt_uint32_t length)
{
    uint32_t address;
    int bytes_read;

    // 只接受本模块的 MTD 对象，并确认整个读取区间都在配置区内。
    if (device != &g_config_mtd || buffer == RT_NULL ||
        !config_nor_range_ok(offset, length))
    {
        return 0;
    }

    // 范围检查通过后，才能把分区内偏移加到 Flash 起始地址上。
    address = g_config_geometry.start + (uint32_t)offset;
    bytes_read = rt_flash_read(address, buffer, (int)length);

    // 底层必须返回完整的请求长度，扫描方才能统计这一段。
    if (bytes_read != (int)length)
    {
        return 0;
    }

    return (rt_size_t)bytes_read;
}

/*
 * 简介：拒绝公开 MTD 的任意写入。
 * 输入：SDK 写回调参数，本函数不读取数据。
 * 返回值：写入字节数为 0。
 * 说明：该设备仅供诊断。
 */
static rt_size_t config_mtd_deny_write(struct rt_mtd_nor_device *device,rt_off_t offset,
                                       const rt_uint8_t *buffer,rt_uint32_t length)
{
    // 保留 SDK 要求的回调签名，明确标记这些参数有意不用。
    (void)device;
    (void)offset;
    (void)buffer;
    (void)length;

    // 写回调返回的是字节数。返回 0 表示没有写入任何字节。
    return 0;
}

/*
 * 简介：拒绝通过公开 MTD 设备发起的擦除。
 * 输入：SDK 擦除回调参数，本函数不访问目标范围。
 * 返回值：-RT_ENOSYS，表示当前设备不支持擦除操作。
 * 说明：通用 MTD 写路径可能先请求擦除，因此这个入口也需要单独拒绝。
 */
static rt_err_t config_mtd_deny_erase(struct rt_mtd_nor_device *device,
                                     rt_off_t offset,
                                     rt_uint32_t length)
{
    // 保留 SDK 要求的回调签名，明确标记这些参数有意不用。
    (void)device;
    (void)offset;
    (void)length;

    // 直接返回错误，避免只读诊断设备调用底层 NOR 擦除。
    return -RT_ENOSYS;
}

/*
 * 简介：判断当前线程是否持有本模块的 NOR LittleFS 卷。
 * 输入：c 为 LittleFS 传入的配置指针，允许为空。
 * 返回值：配置对象匹配、已绑定拥有者且当前线程是拥有者时返回 true，
 *         其他情况返回 false。
 * 说明：只比较对象地址和线程句柄，供块设备回调检查调用归属。
 */
static bool config_nor_lfs_is_owner(const struct lfs_config *c)
{
    // 配置对象和线程身份必须同时匹配。
    return c == &g_nor_lfs_cfg &&
           g_nor_owner != RT_NULL &&
           rt_thread_self() == g_nor_owner;
}

/*
 * 简介：检查 LittleFS 的块内访问范围，并将其换算成 NOR 绝对地址。
 * 输入：c 为本模块的静态配置；block 为从 0 开始的块号；
 *       off 为块内字节偏移；size 为请求字节数；
 *       alignment 为本次操作的 I/O 对齐粒度；address 为可写的地址输出。
 * 返回值：所有检查通过时返回 true，并写入绝对起始地址；
 *         检查失败时返回 false，保持输出原值。
 * 说明：先检查调用归属、块内范围和对齐，再检查分区相对范围。
 *       仅计算地址。编程和擦除的写窗口由各自的回调检查。
 */
static bool config_nor_lfs_span_ok(const struct lfs_config *c,lfs_block_t block,lfs_off_t off,
                                  lfs_size_t size,uint32_t alignment, uint32_t *address)
{
    uint64_t relative;

    // 先验证配置和对齐粒度，再访问配置字段或进行取模。
    // 先确认 off 位于块内，再用剩余空间判断 size 是否跨块。
    if (address == RT_NULL || !config_nor_lfs_is_owner(c) ||
        alignment == 0u || block >= c->block_count ||
        off >= c->block_size || size == 0u ||
        size > c->block_size - off ||
        off % alignment != 0u || size % alignment != 0u)
    {
        return false;
    }

    // 用宽类型计算配置区相对偏移。转换前先检查可表示范围，
    // 再复用现有函数验证几何状态和整个请求的分区边界。
    relative = (uint64_t)block * c->block_size + off;
    if (relative > (uint64_t)INT_MAX || !config_nor_range_ok((rt_off_t)relative, (uint32_t)size))
    {
        return false;
    }

    // 所有检查通过后，才加上分区基址并写入输出。
    *address = g_config_geometry.start + (uint32_t)relative;
    return true;
}

#ifdef LFS_THREADSAFE
/*
 * 简介：为 NOR 卷的 LittleFS 加锁和解锁回调检查调用归属。
 * 输入：c 为 LittleFS 传入的卷配置指针。
 * 返回值：当前线程持有该卷时返回 0，否则返回 LFS_ERR_INVAL。
 * 说明：cfgwork 独占并串行操作该卷。两个回调共用此函数，
 *       函数只检查线程身份，不获取或释放 RT-Thread 互斥锁。
 */
static int config_nor_lfs_lock_check(const struct lfs_config *c)
{
    return config_nor_lfs_is_owner(c) ? 0 : LFS_ERR_INVAL;
}
#endif

/*
 * 简介：完成 NOR 块设备的同步回调。
 * 输入：c 为 LittleFS 传入的卷配置指针。
 * 返回值：调用归属正确时返回 0，否则返回 LFS_ERR_INVAL。
 * 说明：编程和擦除均在各自的回调返回前完成并核验，
 *       此后端没有需要在 sync 中继续刷新的待处理队列。
 */
static int config_nor_lfs_sync(const struct lfs_config *c)
{
    return config_nor_lfs_is_owner(c) ? 0 : LFS_ERR_INVAL;
}


/*
 * 简介：从 NOR 配置分区读取 LittleFS 请求的数据。
 * 输入：c 为卷配置；block 为块号；off 为块内字节偏移；
 *       buffer 为至少可写入 size 字节的缓冲区；size 为读取长度。
 * 返回值：完整读取返回 0；缓冲为空、归属或范围检查失败返回 LFS_ERR_INVAL；
 *         底层读取长度不符时返回 LFS_ERR_IO。
 * 说明：先检查调用归属、块内边界和读取对齐，再通过已有 MTD 路径读取。
 */
static int config_nor_lfs_read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size)
{
    uint32_t address;
    rt_off_t relative;

    // 验证整个请求。偏移和长度都须满足 LittleFS 的 32 B 读粒度。
    if (buffer == RT_NULL || !config_nor_lfs_span_ok(c, block, off, size, CONFIG_NOR_LFS_READ_SIZE, &address))
    {
        return LFS_ERR_INVAL;
    }

    // 校验函数返回绝对地址，MTD 接口接收分区内的相对字节偏移。
    relative = (rt_off_t)(address - g_config_geometry.start);

    // MTD 返回读取字节数。只有读满 size，才向 LittleFS 返回成功码 0。
    return rt_mtd_nor_read(&g_config_mtd, relative, buffer, size) == size ? 0 : LFS_ERR_IO;
}

/*
 * 简介：在 NOR 配置分区内逐页编程，并在每页写入后读回核验。
 * 输入：c 为卷配置；block 为块号；off 为块内字节偏移；
 *       buffer 为至少包含 size 字节的只读源缓冲，借用至回调返回；
 *       size 为编程长度，off 和 size 均须按 256 B 页大小对齐。
 * 返回值：全部页写入并核验通过时返回 0；
 *         参数、归属或范围检查失败时返回 LFS_ERR_INVAL；
 *         写窗口关闭、写入长度不符、读回长度不符或内容不一致时返回 LFS_ERR_IO。
 * 说明：先检查整个请求和写窗口，再开始编程。此回调只执行编程，
 *       擦除由 LittleFS 通过独立回调安排。中途失败时，之前的页可能已写入。
 */
static int config_nor_lfs_prog(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size)
{
    const uint8_t *source = buffer;                     // 按字节定位各页的源数据
    const uint32_t page_size = CONFIG_NOR_LFS_PAGE_SIZE; // 每次交给驱动一页
    uint32_t address;                                   // 经范围检查后的首地址

    uint32_t start = 0u;
    uint32_t end = 0u;
    bool timed;

    // 首次写入前验证整段请求，确保各页均位于配置分区内。
    if (buffer == RT_NULL || !config_nor_lfs_span_ok(c, block, off, size, page_size, &address))
    {
        config_nor_count(&g_nor_io_stats.rejected);
        return LFS_ERR_INVAL;
    }

    // 写窗口关闭时立即返回，驱动尚未收到任何编程请求。
    if (g_nor_write_scope == CONFIG_NOR_WRITE_NONE)
    {
        config_nor_count(&g_nor_io_stats.rejected);
        return LFS_ERR_IO;
    }

    for (uint32_t done = 0u; done < size; done += page_size)
    {
        const uint32_t page_address = address + done;
        int written;

        // 将本页源数据复制到对齐的 RAM 缓冲，再调用 SDK 编程。
        memcpy(g_nor_verify_page, source + done, page_size);
        config_nor_count(&g_nor_io_stats.prog_calls);

        timed = config_nor_timer_sample(&start);
        written = rt_flash_write(page_address, g_nor_verify_page, (int)page_size);

        if (timed && config_nor_timer_sample(&end))
        {
            config_nor_update_timing(&g_nor_io_stats.prog_time, start, end);
        }

        if (written != (int)page_size)
        {
            return LFS_ERR_IO;
        }

        // 驱动返回整页长度后，再确认 NOR 中的实际字节与原始输入一致。
        // 读回长度不足时，短路跳过 memcmp，直接报告 I/O 错误。
        if (rt_flash_read(page_address, g_nor_verify_page, (int)page_size)
            != (int)page_size ||
            memcmp(g_nor_verify_page, source + done, page_size) != 0)
        {
            return LFS_ERR_IO;
        }
    }

    return 0;
}

/*
 * 简介：擦除 NOR 配置分区内的一个 LittleFS 块，并读回核验整块内容。
 * 输入：c 为本模块的 NOR 卷配置；block 为从 0 开始的卷内块号。
 * 返回值：整块擦除并核验通过时返回 0；
 *         调用归属、块号或范围检查失败时返回 LFS_ERR_INVAL；
 *         写窗口关闭、驱动擦除失败、读回长度不足或存在非 0xFF 字节时返回 LFS_ERR_IO。
 * 说明：一个 LittleFS 块对应一个 4096 B 的 NOR 扇区。
 *       通过范围和写窗口检查后才调用驱动。擦除下发后的错误表示结果未确认，
 *       目标扇区可能已经发生变化。
 */
static int config_nor_lfs_erase(const struct lfs_config *c, lfs_block_t block)
{
    const uint32_t erase_size = CONFIG_NOR_LFS_ERASE_SIZE; // 每次擦除一个扇区
    const uint32_t chunk_size = CONFIG_NOR_LFS_PAGE_SIZE;  // 每次读回核验 256 B
    uint32_t address;                                    // 核验通过后的扇区起始地址

    uint32_t start = 0u;
    uint32_t end = 0u;
    bool timed;
    int erase_rc;

    // 从块内偏移 0 检查整个扇区，确认它完全位于配置分区内。
    if (!config_nor_lfs_span_ok(c, block, 0u, erase_size, erase_size, &address))
    {
        config_nor_count(&g_nor_io_stats.rejected);
        return LFS_ERR_INVAL;
    }

    // 写窗口关闭时立即拒绝，擦除请求尚未下发给驱动。
    if (g_nor_write_scope == CONFIG_NOR_WRITE_NONE)
    {
        config_nor_count(&g_nor_io_stats.rejected);
        return LFS_ERR_IO;
    }

    config_nor_count(&g_nor_io_stats.erase_calls);

    // 每个实际扇区擦除调用都独立采样。
    timed = config_nor_timer_sample(&start);
    erase_rc = rt_flash_erase(address, (int)erase_size);
    if (timed && config_nor_timer_sample(&end))
    {
        config_nor_update_timing(&g_nor_io_stats.erase_time, start, end);
    }

    if (erase_rc != RT_EOK)
    {
        return LFS_ERR_IO;
    }

    // 复用页缓冲分段读回。4096 B 扇区分为 16 段，每段 256 B。
    for (uint32_t done = 0u; done < erase_size; done += chunk_size)
    {
        // 确认本段完整读出，再检查缓冲中的字节。
        if (rt_flash_read(address + done, g_nor_verify_page, (int)chunk_size)!= (int)chunk_size)
        {
            return LFS_ERR_IO;
        }

        // NOR 擦除态为全 0xFF。遇到第一个非 0xFF 字节就报告错误。
        for (uint32_t i = 0u; i < chunk_size; ++i)
        {
            if (g_nor_verify_page[i] != UINT8_C(0xFF))
            {
                return LFS_ERR_IO;
            }
        }
    }

    // 整个扇区的每个字节都通过读回检查，才向 LittleFS 返回成功。
    return 0;
}

/*
 * 简介：增加一个 NOR 回调计数。
 * 输入：counter 指向模块内部的一个统计字段。
 * 返回值：无。
 * 说明：只在单核 HCPU 线程上下文使用。短临界区只更新计数，
 *       驱动调用及读回核验在退出临界区后执行。
 */
static void config_nor_count(uint32_t *counter)
{
    rt_enter_critical();
    ++(*counter);
    rt_exit_critical();
}
/*
 * 简介：将一次有效测量加入指定统计项。
 * 输入：timing 为内部统计项；start 和 end 为调用前后的计数。
 * 返回值：无。
 * 说明：无符号减法可处理一次 32 位计数回绕。临界区只更新统计。
 */
static void config_nor_update_timing(config_nor_timing_t *timing,
                                     uint32_t start,
                                     uint32_t end)
{
    const uint32_t elapsed = (uint32_t)(end - start);

    rt_enter_critical();
    ++timing->samples;
    timing->last_counts = elapsed;
    if (elapsed > timing->max_counts)
    {
        timing->max_counts = elapsed;
    }
    rt_exit_critical();
}
