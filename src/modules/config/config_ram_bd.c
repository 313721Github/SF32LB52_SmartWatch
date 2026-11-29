#include "config_ram_bd.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <rtthread.h>

#define CFG_RAM_BLOCK_SIZE   512u  // unsigned 常量：每个模拟擦除块的大小（字节）
#define CFG_RAM_BLOCK_COUNT  16u   // unsigned 常量：模拟设备包含的块数
#define CFG_RAM_IO_SIZE      16u   // unsigned 常量：LittleFS 读、编程的最小粒度（字节）
#define CFG_RAM_CACHE_SIZE   64u   // unsigned 常量：读缓存和编程缓存各占多少字节

static uint8_t g_image[CFG_RAM_BLOCK_SIZE * CFG_RAM_BLOCK_COUNT];  // 字节数组：模拟存储镜像，共 8 KiB
static uint32_t g_read_cache[CFG_RAM_CACHE_SIZE / sizeof(uint32_t)];  // 32 位对齐的 LittleFS 读缓存，共 64 字节
static uint32_t g_prog_cache[CFG_RAM_CACHE_SIZE / sizeof(uint32_t)];  // 32 位对齐的 LittleFS 编程缓存，共 64 字节
static uint32_t g_lookahead[2];  // 32 位对齐的块分配位图缓存，共 8 字节
static bool g_image_prepared;   // 镜像是否已完成初始准备，例如首次填充为 0xFF

//公开函数声明
const struct lfs_config *config_ram_bd_prepare(void);
//私有函数声明
static bool ram_span_ok(lfs_block_t block, lfs_off_t off, lfs_size_t size); //判断块内访问是否完整落在 RAM 镜像内
static int ram_read(const struct lfs_config *c, lfs_block_t block,
                    lfs_off_t off, void *buffer, lfs_size_t size);          //将已校验的 RAM 镜像范围复制到 LittleFS 缓冲
static int ram_prog(const struct lfs_config *c, lfs_block_t block,
                    lfs_off_t off, const void *buffer, lfs_size_t size);    //模拟 NOR 编程，只允许位从 1 变为 0
static int ram_erase(const struct lfs_config *c, lfs_block_t block);        //将一个 RAM 块恢复为全 FF
static int ram_sync(const struct lfs_config *c);
#ifdef LFS_THREADSAFE
static int ram_lfs_noop_lock(const struct lfs_config *cfg)
{
    // RAM 卷只由 cfgwork 线程串行访问。
    // 提供 SDK 所需的回调，保证 LittleFS 能进入实际文件操作。
    (void)cfg;
    return 0;
}
#endif

static const struct lfs_config g_ram_cfg =
{
    .read = ram_read,
    .prog = ram_prog,
    .erase = ram_erase,
    .sync = ram_sync,
#ifdef LFS_THREADSAFE
    .lock = ram_lfs_noop_lock,
    .unlock = ram_lfs_noop_lock,
#endif
    .read_size = CFG_RAM_IO_SIZE,
    .prog_size = CFG_RAM_IO_SIZE,
    .block_size = CFG_RAM_BLOCK_SIZE,
    .block_count = CFG_RAM_BLOCK_COUNT,
    .block_cycles = 100,
    .cache_size = CFG_RAM_CACHE_SIZE,
    .lookahead_size = sizeof(g_lookahead),
    .read_buffer = g_read_cache,
    .prog_buffer = g_prog_cache,
    .lookahead_buffer = g_lookahead
};

/* ------------------------------------------------------------ 写入测试模块 ------------------------------------------------------------ */
#if WATCH_CONFIG_TEST_ENABLE

static rt_thread_t g_ram_test_owner;   // 准备 RAM 卷的 cfgwork 线程
static bool g_ram_write_fail_active;   // 当前提交的写擦拒绝窗口是否开启
static uint32_t g_ram_blocked_prog;    // 本次窗口内被拦截的编程次数
static uint32_t g_ram_blocked_erase;   // 本次窗口内被拦截的擦除次数

/*
 * 简介：为一次 RAM 配置提交开启写擦拒绝窗口。
 * 输入：无。
 * 返回值：成功返回 0；调用者错误返回 LFS_ERR_INVAL；
 *         已有窗口时返回 -RT_EBUSY。
 * 说明：仅持有 RAM 卷的 cfgwork 调用。开启时清零本次计数。
 */
int config_ram_bd_test_begin_write_fail(void)
{
    if (g_ram_test_owner == RT_NULL || rt_thread_self() != g_ram_test_owner)
    {
        return LFS_ERR_INVAL;
    }

    if (g_ram_write_fail_active)
    {
        return -RT_EBUSY;
    }

    g_ram_blocked_prog = 0u;
    g_ram_blocked_erase = 0u;
    g_ram_write_fail_active = true;
    return 0;
}

/*
 * 简介：关闭写擦拒绝窗口，并复制本次拦截计数。
 * 输入：prog 和 erase 指向调用者的计数输出。
 * 返回值：无。
 * 说明：由开启窗口的 cfgwork 调用。先关闭窗口，再复制计数。
 *       即使某个输出为空，拥有者调用时仍会关闭窗口。
 */
void config_ram_bd_test_end_write_fail(uint32_t *prog, uint32_t *erase)
{
    if (g_ram_test_owner == RT_NULL || rt_thread_self() != g_ram_test_owner)
    {
        return;
    }

    g_ram_write_fail_active = false;

    if (prog != RT_NULL)
    {
        *prog = g_ram_blocked_prog;
    }
    if (erase != RT_NULL)
    {
        *erase = g_ram_blocked_erase;
    }
}

#endif
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：准备本次上电期间的 RAM 测试镜像。
 * 输入：无。
 * 返回值：静态块设备配置，由本模块持有。
 * 说明：首次准备时填充 0xFF，同一次上电期间重新挂载时保留镜像。
 */
const struct lfs_config *config_ram_bd_prepare(void)
{
    if (!g_image_prepared)
    {
        // 首次准备时模拟一块刚擦除的 NOR，所有字节均为 0xFF。
        memset(g_image, 0xFF, sizeof g_image);
        g_image_prepared = true;
    }

#if WATCH_CONFIG_TEST_ENABLE
    // 首次准备时绑定拥有者，后续重挂载沿用同一个 worker。
    if (g_ram_test_owner == RT_NULL)
    {
        g_ram_test_owner = rt_thread_self();
    }
#endif

    // 重复调用返回同一份配置，保留已有的文件系统和文件内容。
    return &g_ram_cfg;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：判断块内访问是否完整落在 RAM 镜像内。
 * 输入：block、off、size 为 LittleFS 的块号、块内偏移和字节数。
 * 返回值：范围及 16 字节 I/O 对齐满足要求时返回 true。
 * 说明：先检查 block 和 off，再用剩余空间判断 size，最后由调用者换算下标。
 */
static bool ram_span_ok(lfs_block_t block, lfs_off_t off, lfs_size_t size)
{
    // 先确认块号与块内起点有效，并拒绝空请求。
    if (block >= CFG_RAM_BLOCK_COUNT ||off >= CFG_RAM_BLOCK_SIZE ||
        size == 0u)
    {
        return false;
    }

    // 用块内剩余空间检查是否跨块，避免计算 off + size 时溢出。
    if (size > CFG_RAM_BLOCK_SIZE - off)
    {
        return false;
    }

    // 读取和编程的起点、长度都必须是 16 字节的整数倍。
    return (off % CFG_RAM_IO_SIZE == 0u) && (size % CFG_RAM_IO_SIZE == 0u);
}

/*
 * 简介：将已校验的 RAM 镜像范围复制到 LittleFS 缓冲。
 * 输入：c 为 LittleFS 配置；buffer 可写且至少有 size 字节。
 * 返回值：成功返回 0，参数或边界错误返回 LFS_ERR_INVAL。
 * 说明：只在配置 worker 中使用。
 */
static int ram_read(const struct lfs_config *c, lfs_block_t block,
                    lfs_off_t off, void *buffer, lfs_size_t size)
{
    size_t start;

    // 本后端使用固定几何，回调不需要从 c 读取参数。
    (void)c;

    // 先检查缓冲区、块内范围和 I/O 对齐，再换算数组下标。
    if (buffer == NULL || !ram_span_ok(block, off, size))
    {
        return LFS_ERR_INVAL;
    }

    // 块号确定块的起点，off 再定位到块内第一个待读取的字节。
    start = (size_t)block * CFG_RAM_BLOCK_SIZE + (size_t)off;
    memcpy(buffer, g_image + start, (size_t)size);

    return 0;
}

/*
 * 简介：模拟 NOR 编程，只允许位从 1 变为 0。
 * 输入：c 为 LittleFS 配置；buffer 指向至少 size 字节的只读数据。
 * 返回值：成功返回 0，参数或范围非法返回 LFS_ERR_INVAL，
 *         试图将某一位从 0 改为 1 时返回 LFS_ERR_CORRUPT。
 * 说明：先校验整段数据，全部通过后再更新 RAM 镜像。
 */
static int ram_prog(const struct lfs_config *c, lfs_block_t block,
                    lfs_off_t off, const void *buffer, lfs_size_t size)
{
    const uint8_t *src = buffer;
    uint8_t *dest;

    // 模拟设备使用固定几何，回调无需从 c 读取参数。
    (void)c;

    if (src == NULL || !ram_span_ok(block, off, size))
    {
        return LFS_ERR_INVAL;
    }

#if WATCH_CONFIG_TEST_ENABLE
    // 模拟底层编程失败。本次请求在修改 RAM 镜像之前被拦截。
    if (g_ram_write_fail_active)
    {
        ++g_ram_blocked_prog;
        return LFS_ERR_IO;
    }
#endif

    dest = g_image + (size_t)block * CFG_RAM_BLOCK_SIZE + (size_t)off;

    // 先检查所有字节。如果新值想把旧值中的某个 0 改为 1，按位与后就会丢掉这个 1。
    for (size_t i = 0u; i < (size_t)size; ++i)
    {
        if ((dest[i] & src[i]) != src[i])
        {
            return LFS_ERR_CORRUPT;
        }
    }

    // 整段都合法才复制。任意一个字节校验失败时，镜像保持原样。
    memmove(dest, src, (size_t)size);
    return 0;
}
/*
 * 简介：将一个 RAM 块恢复为全 0xFF。
 * 输入：c 为 LittleFS 配置；block 为块号。
 * 返回值：成功返回 0，非法块号返回 LFS_ERR_INVAL。
 * 说明：每次只擦除一个模拟块。
 */
static int ram_erase(const struct lfs_config *c, lfs_block_t block)
{
    size_t start;

    // 本后端使用固定的块大小和块数，无需从 c 读取参数。
    (void)c;

    if (block >= CFG_RAM_BLOCK_COUNT)
    {
        return LFS_ERR_INVAL;
    }

    // 先确认块号有效，再计算它在 g_image 中的起始字节偏移。
    start = (size_t)block * CFG_RAM_BLOCK_SIZE;

#if WATCH_CONFIG_TEST_ENABLE
    // 模拟底层擦除失败，保留该块原有的字节。
    if (g_ram_write_fail_active)
    {
        ++g_ram_blocked_erase;
        return LFS_ERR_IO;
    }
#endif

    // NOR 擦除后的字节值为 0xFF，模拟时一次填充整个块。
    memset(g_image + start, 0xFF, CFG_RAM_BLOCK_SIZE);
    return 0;
}

/*
 * 简介：完成 RAM 块设备的同步。
 * 输入：c 为 LittleFS 配置。
 * 返回值：0，表示底层同步成功。
 * 说明：编程和擦除在各自回调返回前已更新 RAM 镜像。
 */
static int ram_sync(const struct lfs_config *c)
{
    (void)c;

    // ram_prog() 和 ram_erase() 已直接更新 g_image，
    // 没有待写数据需要提交，因此立即返回成功。
    return 0;
}
