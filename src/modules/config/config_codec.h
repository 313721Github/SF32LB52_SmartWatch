#ifndef WATCH_CONFIG_CODEC_H
#define WATCH_CONFIG_CODEC_H

#include <stddef.h>

#include "config_types.h"

// 配置文件格式版本和长度，所有长度均以字节为单位。
#define CONFIG_SCHEMA_V1            UINT16_C(1)  // uint16_t 版本字段，1 表示 V1 格式
#define CONFIG_HEADER_SIZE          16u          // 固定头部长度，包含标识、版本、负载长度、序号和 CRC
#define CONFIG_V1_PAYLOAD_SIZE      8u          // V1 配置数据长度，不含头部
#define CONFIG_V1_RECORD_SIZE       (CONFIG_HEADER_SIZE + CONFIG_V1_PAYLOAD_SIZE)  // V1 完整记录长度，共 24 字节
#define CONFIG_SCHEMA_V0            UINT16_C(0)  // 旧格式兼容试件的版本号
#define CONFIG_V0_PAYLOAD_SIZE      4u          // 亮度、计步和两个保留字节
#define CONFIG_V0_RECORD_SIZE       (CONFIG_HEADER_SIZE + CONFIG_V0_PAYLOAD_SIZE)
// 配置编解码接口的返回结果。
typedef enum
{
    CONFIG_CODEC_OK = 0,           // 操作成功
    CONFIG_CODEC_INVALID_ARGUMENT, // 调用参数无效，例如必需的指针为空
    CONFIG_CODEC_INVALID_VALUE,    // 配置字段超出允许范围
    CONFIG_CODEC_NO_SPACE          // 输出缓冲区容量不足，无法容纳完整记录
} config_codec_result_t;

config_values_t config_values_defaults(void);               //生成安全的 RAM 默认配置
bool config_values_valid(const config_values_t *values);    //检查配置字段能否按 V1 保存
bool config_values_equal(const config_values_t *left,
                        const config_values_t *right);      //比较两份配置的业务字段
uint32_t config_crc32(const uint8_t *data, size_t length);  //计算一段连续数据的 CRC-32/ISO-HDLC
config_codec_result_t config_encode_v1(const config_values_t *values,uint32_t sequence,
                                uint8_t *output,size_t capacity);   //将合法配置编码为一条固定 24 字节的 V1 记录
config_record_t config_decode(const uint8_t *data, size_t length);  //把已有文件的字节解析成一份逻辑记录

#endif
