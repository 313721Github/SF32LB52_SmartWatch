#ifndef WATCH_CONFIG_TEST_H
#define WATCH_CONFIG_TEST_H

#ifndef WATCH_CONFIG_TEST_ENABLE
#define WATCH_CONFIG_TEST_ENABLE 0
#endif

#ifndef WATCH_CONFIG_TEST_RAM_BOOT
#define WATCH_CONFIG_TEST_RAM_BOOT 0
#endif

#ifndef WATCH_CONFIG_HEALTH_TEST_ENABLE
#define WATCH_CONFIG_HEALTH_TEST_ENABLE 0 // 诊断版可一次性省略 RAM 保存的健康终态。
#endif

#ifndef WATCH_CONFIG_TEST_NOR_SPACE
#define WATCH_CONFIG_TEST_NOR_SPACE 0
#endif

#define CONFIG_TEST_NOR_START    0x12D90000u // 诊断允许操作的配置区起点
#define CONFIG_TEST_NOR_LENGTH  0x00010000u // 诊断允许操作的配置区大小
// 配置存储的故障测试用例，用于指定本次诊断注入的场景。
typedef enum
{
    CONFIG_TEST_NONE = 0,           // 未选择故障用例，执行正常流程
    CONFIG_TEST_RAM_CRC,            // 构造 CRC 校验失败的 RAM 副本，验证回退到旧的合法副本
    CONFIG_TEST_RAM_TRUNC,          // 构造被截断的 RAM 副本，验证拒绝不完整记录
    CONFIG_TEST_RAM_WRITE_FAIL,     // 注入 RAM 写入失败，验证提交错误上报和旧副本保留
    CONFIG_TEST_NOR_REGISTER_FAIL,  // 模拟 NOR MTD 注册失败，验证探测错误上报
    CONFIG_TEST_NOR_MOUNT_FAIL,      // 模拟 NOR 卷挂载失败，验证服务降级和错误上报
    CONFIG_TEST_RAM_RANGE,         // CRC 正确但字段越界，验证回退
    CONFIG_TEST_RAM_LEGACY,        // V0 加载并迁移到 V1
    CONFIG_TEST_RAM_FUTURE_PAIR,   // 已知 A 与未知 B 共存，验证只读加载
    CONFIG_TEST_RAM_FUTURE_ONLY,   // 仅有未知 B，验证默认值与只读保护
    CONFIG_TEST_RAM_NOSPC,         // 普通提交在 open 前注入 ENOSPC
    CONFIG_TEST_RAM_LEGACY_NOSPC,   // 迁移提交在 open 前注入 ENOSPC
    CONFIG_TEST_NOR_CUT_BEFORE_OPEN,  // NOR 提交取件后、打开目标文件前软件复位
    CONFIG_TEST_RAM_SPACE,            // 填充 RAM 卷，观察 LittleFS 实际返回空间不足
    CONFIG_TEST_NOR_SPACE             // 填充专用 NOR 配置卷，观察实际空间不足
} config_test_case_t;

#endif
