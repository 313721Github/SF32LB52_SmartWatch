#ifndef WATCH_CONFIG_TEST_H
#define WATCH_CONFIG_TEST_H

#ifndef WATCH_CONFIG_TEST_ENABLE
#define WATCH_CONFIG_TEST_ENABLE 0
#endif
// 配置存储的故障测试用例，用于指定本次诊断注入的场景。
typedef enum
{
    CONFIG_TEST_NONE = 0,           // 未选择故障用例，执行正常流程
    CONFIG_TEST_RAM_CRC,            // 构造 CRC 校验失败的 RAM 副本，验证回退到旧的合法副本
    CONFIG_TEST_RAM_TRUNC,          // 构造被截断的 RAM 副本，验证拒绝不完整记录
    CONFIG_TEST_RAM_WRITE_FAIL,     // 注入 RAM 写入失败，验证提交错误上报和旧副本保留
    CONFIG_TEST_NOR_REGISTER_FAIL,  // 模拟 NOR MTD 注册失败，验证探测错误上报
    CONFIG_TEST_NOR_MOUNT_FAIL      // 模拟 NOR 卷挂载失败，验证服务降级和错误上报
} config_test_case_t;

#endif
