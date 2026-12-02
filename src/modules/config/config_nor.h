#ifndef WATCH_CONFIG_NOR_H
#define WATCH_CONFIG_NOR_H

/*
 * config_nor 是手表配置区的 NOR Flash 适配层。
 * 模块从 ptab.h 获取配置区地址和长度，核对实际 NOR 设备、JEDEC ID、
 * 容量和擦写对齐，并将核验通过的配置区注册为 cfg_nor MTD 设备。
 * 上层使用配置区内的相对偏移。适配层检查整个操作范围后，再换算为 Flash 绝对地址。
 * 模块提供只读扫描，用于在首次格式化前检查候选区是否含有非 0xFF 数据。
 * 注册完成后，写入和擦除仍由单独的放行条件控制。LittleFS 挂载和 A/B 文件选择由上层负责。
 */

#include <rtthread.h>
#include <stdbool.h>
#include <stdint.h>
#include "config_test.h"

struct lfs_config;

#define CONFIG_NOR_LFS_CACHE_SIZE 256u  // NOR 卷的读、编程及单文件缓存大小
#define CONFIG_NOR_DEVICE_NAME "cfg_nor"     // 配置区在 RT-Thread 中的 MTD 设备名


// 配置区核验与设备注册的阶段，用于定位失败发生的位置。
typedef enum
{
    CONFIG_NOR_STAGE_NONE = 0,    // 尚未开始核验
    CONFIG_NOR_STAGE_LAYOUT,      // 检查配置区地址、长度及受保护区域边界
    CONFIG_NOR_STAGE_HANDLE,      // 获取底层 Flash 句柄，确认目标为 NOR
    CONFIG_NOR_STAGE_ID,          // 读取 JEDEC ID，并查询芯片容量
    CONFIG_NOR_STAGE_GEOMETRY,    // 核对容量、擦除粒度、编程页大小及对齐
    CONFIG_NOR_STAGE_REGISTER,    // 注册 MTD 设备并检查注册结果
    CONFIG_NOR_STAGE_READY        // 配置区核验与设备注册均已完成
} config_nor_stage_t;


// 配置区布局和运行时 NOR 几何信息，用于初始化核验、边界检查和诊断。
typedef struct
{
    config_nor_stage_t stage;     // 当前核验阶段，失败时用于定位出错步骤
    uint32_t start;               // 配置区起始绝对地址
    uint32_t end_exclusive;       // 配置区结束绝对地址，右端不含
    uint32_t length;              // 配置区总长度，单位字节
    uint32_t flash_base;          // 配置区所在 NOR 设备的映射基址
    uint32_t jedec_raw;           // SDK 返回的 JEDEC ID 原值
    uint32_t jedec_capacity;      // SDK JEDEC 表给出的芯片容量，单位字节
    uint32_t driver_capacity;     // rt_flash_get_total_size() 返回的容量，单位字节
    uint32_t erase_size;          // NOR 最小擦除粒度，单位字节
    uint32_t page_size;           // NOR 编程页大小，单位字节
    uint32_t block_count;         // 配置区包含的擦除块数，按 length / erase_size 计算
    bool registered;             // cfg_nor 是否已成功注册
    bool register_fail_injected;                       // 已执行注册失败注入，区别于真实探测失败
} config_nor_geometry_t;

// 配置区只读扫描的结果，用于记录实际检查的范围及已有数据的位置。
typedef struct
{
    uint32_t bytes_scanned;       // 已成功读取并检查的字节数
    uint32_t non_ff_bytes;        // 已扫描范围内值不等于 0xFF 的字节数
    uint32_t first_non_ff_offset; // 首个非 0xFF 字节相对于配置区起点的偏移                                // 未发现非 0xFF 字节时为 UINT32_MAX
} config_nor_scan_t;

typedef enum
{
    CONFIG_NOR_WRITE_NONE = 0, // 默认关闭底层写入和擦除
    CONFIG_NOR_WRITE_INIT,     // 一次经显式授权的 LittleFS 格式化
    CONFIG_NOR_WRITE_COMMIT,    // 一次 A/B 提交，覆盖关闭和读回核验

#if WATCH_CONFIG_TEST_ENABLE && WATCH_CONFIG_TEST_NOR_SPACE
    CONFIG_NOR_WRITE_TEST_SPACE, // 只覆盖一次诊断填充及清理
#endif
} config_nor_write_scope_t;

// 单类操作的 GTIMER 耗时统计，单位为硬件计数。
typedef struct
{
    uint32_t samples;      // 前后采样均有效的调用次数，包含返回失败的调用
    uint32_t last_counts;  // 最近一次调用的耗时
    uint32_t max_counts;   // 本次上电观测到的最大耗时
} config_nor_timing_t;

typedef struct
{
    uint32_t prog_calls;   // 实际下发的页编程次数
    uint32_t erase_calls;  // 实际下发的扇区擦除次数
    uint32_t rejected;     // 在调用驱动前被拒绝的写擦请求数

    bool clock_valid;     // 读取快照时，GTIMER 已启用且频率有效
    uint32_t clock_hz;    // SDK 报告的低速时钟频率，取整为 Hz

    config_nor_timing_t prog_time;       // 单次 rt_flash_write() 耗时
    config_nor_timing_t erase_time;      // 单次 rt_flash_erase() 耗时
    config_nor_timing_t file_sync_time; // 单次 NOR lfs_file_sync() 耗时
} config_nor_io_stats_t;

config_nor_io_stats_t config_nor_get_io_stats(void);
rt_err_t config_nor_lfs_prepare(const struct lfs_config **out);
rt_err_t config_nor_begin_write(config_nor_write_scope_t scope);
void config_nor_end_write(void);
rt_err_t config_nor_probe(config_nor_geometry_t *out);
rt_err_t config_nor_scan(config_nor_scan_t *out);

config_nor_io_stats_t config_nor_get_io_stats(void);
bool config_nor_timer_sample(uint32_t *count);
void config_nor_record_file_sync(uint32_t start, uint32_t end);
#if WATCH_CONFIG_TEST_ENABLE
rt_err_t config_nor_probe_test_register_fail(config_nor_geometry_t *out);   //在首次注册调用点注入一次 NOR MTD 注册错误
#endif
#endif
