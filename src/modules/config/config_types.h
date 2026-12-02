#ifndef WATCH_CONFIG_TYPES_H
#define WATCH_CONFIG_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#define CONFIG_DEFAULT_BRIGHTNESS_PCT   UINT8_C(50)    // uint8_t 字段：默认亮度百分比
#define CONFIG_BRIGHTNESS_MIN_PCT       UINT8_C(1)     // uint8_t 字段：亮度百分比下限
#define CONFIG_BRIGHTNESS_MAX_PCT       UINT8_C(100)   // uint8_t 字段：亮度百分比上限
#define CONFIG_SCREEN_OFF_MIN_S        UINT32_C(5)    // uint32_t 字段：启用自动息屏时的最短超时（秒）
#define CONFIG_SCREEN_OFF_MAX_S        UINT32_C(300)  // uint32_t 字段：启用自动息屏时的最长超时（秒）

// 手表配置值，供业务模块在 RAM 中使用。
typedef struct
{
    uint8_t brightness_pct;          // 手动亮度，范围 1～100
    uint8_t auto_brightness;         // 0 关闭，1 开启自动亮度
    uint8_t manual_override;         // 0 关闭，1 开启手动覆盖
    uint8_t motion_enabled;          // 0 停用，1 启用计步
    uint32_t screen_off_timeout_s;   // 0 表示禁用，或 5～300 秒
} config_values_t;
// 配置编辑动作类型，表示对当前配置执行的一次相对修改。
typedef enum
{
    CONFIG_EDIT_NONE = 0,          // 无编辑动作，保留为默认值
    CONFIG_EDIT_BRIGHTNESS_DOWN,   // 将手动亮度降低一档
    CONFIG_EDIT_BRIGHTNESS_UP,     // 将手动亮度提高一档
    CONFIG_EDIT_TOGGLE_AUTO,       // 切换自动亮度的开启与关闭
    CONFIG_EDIT_TOGGLE_OVERRIDE,   // 切换手动亮度覆盖的开启与关闭
    CONFIG_EDIT_CYCLE_SCREEN_OFF,  // 切到下一档息屏超时，末档之后回到首档
    CONFIG_EDIT_TOGGLE_MOTION,     // 切换计步的启用与停用
    CONFIG_EDIT_COUNT             // 枚举上界，用于参数校验
} config_edit_action_t;

// 单个 A/B 配置副本的读取和校验状态。
typedef enum
{
    CONFIG_SLOT_CORRUPT = 0,            // 有记录但格式、CRC 或字段非法
    CONFIG_SLOT_EMPTY,                  // 存储层明确确认文件不存在
    CONFIG_SLOT_VALID,                  // 当前版本完整且合法
    CONFIG_SLOT_UNSUPPORTED_SCHEMA,     // 识别到本项目格式，版本不支持
    CONFIG_SLOT_IO_ERROR                // 存储层无法可靠读取
} config_slot_state_t;

// 单个配置副本在 RAM 中的读取结果，包含状态及校验通过后的数据。
typedef struct
{
    config_slot_state_t state;       // 当前副本的读取和校验状态
    uint16_t schema;                 // 记录格式版本，仅 state 为 VALID 时有效
    uint32_t sequence;               // 提交序号，仅 VALID 时有效，0 是合法回绕值
    config_values_t values;          // 解码后的配置值，仅 VALID 时有效
} config_record_t;

// A/B 副本标识，用于表示当前选中的副本或下一次的写入目标。
typedef enum
{
    CONFIG_SLOT_ID_NONE = 0,         // 无对应副本，例如当前使用 RAM 默认值
    CONFIG_SLOT_ID_A,                // A 副本，对应 /cfg.a
    CONFIG_SLOT_ID_B                 // B 副本，对应 /cfg.b
} config_slot_id_t;

// A/B 副本选择结果的原因，用于区分正常选取、默认值回退和只读运行。
typedef enum
{
    CONFIG_CHOICE_INVALID_INPUT = 0,  // 选择函数收到无效输入
    CONFIG_CHOICE_DEFAULT_EMPTY,      // 两个文件均不存在，使用默认值
    CONFIG_CHOICE_DEFAULT_CORRUPT,    // 无合法副本且存在损坏记录，使用默认值
    CONFIG_CHOICE_ONE_VALID,          // 仅有一份合法副本，选中该副本
    CONFIG_CHOICE_NEWER,              // 两份副本都合法，按提交序号选中较新的一份
    CONFIG_CHOICE_IDENTICAL,          // 两份副本的序号和配置值均相同
    CONFIG_CHOICE_AMBIGUOUS,          // 同序号但配置不同，或序号恰好差半圈，禁止保存
    CONFIG_CHOICE_READ_ONLY           // 存在未知版本或读取错误，保留原文件并禁止保存
} config_choice_reason_t;

// A/B 副本选择结果，包含运行配置、数据来源及保存许可。
typedef struct
{
    config_slot_id_t slot;            // 配置值的来源，A、B 或 NONE（使用 RAM 默认值）
    config_choice_reason_t reason;    // 选取副本、回退默认值或进入只读状态的原因
    bool allow_save;                  // 副本判定允许保存，实际写入仍由存储层检查
    uint16_t schema;                  // 所选副本的格式版本，仅 slot 为 A 或 B 时有效
    uint32_t sequence;                // 所选副本的提交序号，仅当 slot 为 A 或 B 时有效
    config_values_t values;           // 供业务读取的值副本，来自合法副本或 RAM 默认值
} config_selection_t;

#endif
