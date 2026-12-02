#ifndef WATCH_CONFIG_STORE_H
#define WATCH_CONFIG_STORE_H

/*
 * config_store 负责 LittleFS 上的 A/B 配置文件读写。
 * 加载时读取两份副本，将解析结果交给配置选择逻辑。
 * 保存时写入非活动副本，检查写入、同步、关闭及读回结果，再报告提交是否成功。
*/

#include "config_types.h"
#include "config_nor.h"
#include "config_test.h"

// 单次配置提交所处的阶段，用于定位成功或失败发生在哪一步。
typedef enum
{
    CONFIG_COMMIT_NONE = 0,  // 尚未开始提交
    CONFIG_COMMIT_ENCODE,    // 将配置值编码为 V1 记录
    CONFIG_COMMIT_OPEN,      // 打开目标副本，可能创建文件或截断旧内容
    CONFIG_COMMIT_WRITE,     // 写入完整记录，并检查实际写入的字节数
    CONFIG_COMMIT_SYNC,      // 同步文件改动，检查 LittleFS 的返回值
    CONFIG_COMMIT_CLOSE,     // 关闭写入句柄，检查关闭结果
    CONFIG_COMMIT_VERIFY,    // 重新打开目标副本，读回并校验内容
    CONFIG_COMMIT_DONE,      // 写入、同步、关闭和读回全部通过
    CONFIG_COMMIT_GATE       // NOR 提交的写窗口开启失败
} config_commit_stage_t;

// 一次配置提交的诊断结果，记录首个错误、关闭错误和存储影响。
typedef struct
{
    config_commit_stage_t stage;  // 成功时为 DONE，失败时记录首个失败阶段
    int error;                    // 0 表示成功，否则为提交过程中遇到的首个负错误
    int close_error;              // 单独保存关闭错误，默认为 0
    bool storage_touched;         // 已尝试可能改变目标文件的操作，包括创建或截断
} config_commit_result_t;

// 一个配置 worker 本次上电选择的存储后端。
typedef enum
{
    CONFIG_BACKEND_NONE = 0, // 尚未选择
    CONFIG_BACKEND_RAM,      // RAM 测试卷
    CONFIG_BACKEND_NOR       // WATCH_CFG_REGION 专用配置卷
} config_backend_t;

// NOR 文件层最近执行的步骤，配合原始错误码定位失败位置。
typedef enum
{
    CONFIG_STORE_NOR_NONE = 0,
    CONFIG_STORE_NOR_PROBE,       // 核验几何、注册并回查 MTD
    CONFIG_STORE_NOR_PREPARE,     // 准备 LittleFS 配置并绑定 worker
    CONFIG_STORE_NOR_MOUNT,       // 普通挂载
    CONFIG_STORE_NOR_SCAN,        // 全区只读空白检查
    CONFIG_STORE_NOR_INIT_GATE,   // 开启 INIT 写窗口
    CONFIG_STORE_NOR_FORMAT,      // 执行一次显式格式化
    CONFIG_STORE_NOR_SLOTS        // 已挂载，正在读取或检查 A/B
} config_store_nor_step_t;

typedef struct
{
    config_store_nor_step_t step;  // 最近执行的文件层步骤
    config_nor_stage_t probe_stage; // config_nor_probe() 返回的底层探测阶段

    config_test_case_t requested_case; // 此次挂载收到的启动用例
    config_test_case_t injected_case;  // 实际到达并执行的注入点
    int probe_rc;                      // NOR 探测或注册结果

    bool mount_attempted;              // 已到达挂载调用点，包含注入路径
    int mount_rc;                      // 实际或注入的挂载返回值

    bool scan_attempted;               // 已调用全区只读扫描
    int scan_rc;                       // 全区扫描及长度核验结果
    uint32_t bytes_scanned;            // 实际读出的字节数，短读时保留已扫长度
    uint32_t non_ff_bytes;             // 已扫描范围内非 0xFF 字节数
} config_store_nor_diag_t;

int config_store_check_space_clean(void);
//ram
int config_store_mount_ram(void);   //首次准备并挂载唯一的 RAM 测试卷。
int config_store_remount_ram(void); //卸载并重新挂载同一 RAM 镜像
config_record_t config_store_read_slot(config_slot_id_t slot, int *io_error);   //读取并分类指定的 A/B 文件
config_commit_result_t config_store_commit(config_slot_id_t target, const config_values_t *values,
                                             uint32_t sequence);                //按当前后端提交一份非活动 A/B 副本
//nor_FLASH
int config_store_mount_nor(void);
int config_store_scan_blank_nor(bool *blank);
int config_store_init_blank_nor(void);
config_store_nor_diag_t config_store_get_nor_diag(void);

//测试模块
#if WATCH_CONFIG_TEST_ENABLE
typedef struct
{
    config_commit_stage_t first_stage; // 第一个文件操作错误发生的位置
    int first_error;                   // 保留实际 OPEN/WRITE/SYNC/CLOSE 错误
    int close_rc;                      // 实际关闭结果
    int remove_rc;                     // 实际删除结果
    int stat_after_rc;                 // LFS_ERR_NOENT 表示填充文件已不存在
    int32_t blocks_before;             // 填充前 lfs_fs_size() 原值
    int32_t blocks_after;              // 清理后 lfs_fs_size() 原值
    uint32_t bytes_written;            // 文件接口实际接收的字节数
    bool budget_hit;                   // 达到了本轮字节数或时间预算
    bool cleanup_required;             // 已尝试创建，必须核对是否残留
    bool cleanup_verified;             // 已查证固定路径不存在
    uint32_t prog_calls;                  // 本轮实际下发的 NOR 页编程次数
    uint32_t erase_calls;                 // 本轮实际下发的 NOR 扇区擦除次数
} config_space_test_report_t;

int config_store_mount_nor_test(config_test_case_t startup_test);
// 由配置 worker 调用，在 RAM 卷内构造 CRC 错误或截断的 B 副本。
int config_store_test_damage_ram_b(config_test_case_t test);

// 在已挂载的 RAM 卷安装固定试件，写入前核对 A/B 基线。
int config_store_test_install_ram_fixture(config_test_case_t test);

// 以只读方式核对 B 文件的实际长度和全部原始字节。
int config_store_test_verify_ram_fixture(config_test_case_t test);

//在已挂载的 RAM 卷执行空间不足演练
int config_store_test_ram_space(config_space_test_report_t *report);
int config_store_test_check_nor(uint32_t confirmed_start);

#if WATCH_CONFIG_TEST_NOR_SPACE
int config_store_test_nor_space(uint32_t confirmed_start,
                                config_space_test_report_t *report);
#endif
#endif
#endif
