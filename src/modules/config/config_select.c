#include <stddef.h>

#include "config_codec.h"
#include "config_select.h"

#define CONFIG_SEQUENCE_HALF_RANGE UINT32_C(0x80000000)         //// 32 位序号环的一半


//公开函数声明
config_selection_t config_select(const config_record_t *slot_a,
                                 const config_record_t *slot_b); //根据 A/B 解析结果选择运行值和逻辑保存许可

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：根据 A/B 解析结果选择运行值和逻辑保存许可。
 * 输入：slot_a、slot_b 为调用者拥有的只读记录。
 *       任一指针为空时使用默认值并禁止保存。
 * 返回值：运行配置、选中副本、选择原因及保存许可的值副本。
 * 说明：纯计算。只选择 VALID 记录。序号按 uint32_t 环比较。
 *       未知版本或读错误保护优先，保留可用值并禁止保存。
 */
config_selection_t config_select(const config_record_t *slot_a, const config_record_t *slot_b)
{
    config_selection_t result =
    {
        .slot = CONFIG_SLOT_ID_NONE,
        .reason = CONFIG_CHOICE_INVALID_INPUT,
        .allow_save = false,
        .sequence = 0,
        .values = config_values_defaults()
    };

    const config_record_t *selected = NULL;
    bool a_valid;
    bool b_valid;
    bool protect_writes;
    uint32_t difference;

    if (slot_a == NULL || slot_b == NULL)
    {
        return result;
    }

    a_valid = (slot_a->state == CONFIG_SLOT_VALID);
    b_valid = (slot_b->state == CONFIG_SLOT_VALID);

    // 未知版本或读失败的副本可能仍有可恢复数据，因此禁止覆盖。
    protect_writes = slot_a->state == CONFIG_SLOT_UNSUPPORTED_SCHEMA ||
                     slot_a->state == CONFIG_SLOT_IO_ERROR ||
                     slot_b->state == CONFIG_SLOT_UNSUPPORTED_SCHEMA ||
                     slot_b->state == CONFIG_SLOT_IO_ERROR;

    if (a_valid && b_valid)
    {
        // 将差值保留为 32 位无符号数，支持 UINT32_MAX 回绕到 0。
        difference = (uint32_t)(slot_a->sequence - slot_b->sequence);

        // 同序号却有不同内容，或恰好相差半圈，都无法判断谁更新。
        if (difference == CONFIG_SEQUENCE_HALF_RANGE ||
            (difference == 0u && !config_values_equal(&slot_a->values, &slot_b->values)))
        {
            result.reason = CONFIG_CHOICE_AMBIGUOUS;
            return result;
        }

        if (difference == 0u)
        {
            // 序号和映射值相同时优先选 V1。同版本仍固定选 A。
            result.slot = (slot_a->schema == CONFIG_SCHEMA_V0 &&
                           slot_b->schema == CONFIG_SCHEMA_V1)
                        ? CONFIG_SLOT_ID_B
                        : CONFIG_SLOT_ID_A;
            result.reason = CONFIG_CHOICE_IDENTICAL;
        }
        else
        {
            // 非零差值小于半圈，表示 A 在 B 之后；大于半圈则选 B。
            result.slot = (difference < CONFIG_SEQUENCE_HALF_RANGE)
                          ? CONFIG_SLOT_ID_A
                          : CONFIG_SLOT_ID_B;
            result.reason = CONFIG_CHOICE_NEWER;
        }
    }
    else if (a_valid || b_valid)
    {
        result.slot = a_valid ? CONFIG_SLOT_ID_A : CONFIG_SLOT_ID_B;
        result.reason = CONFIG_CHOICE_ONE_VALID;
    }
    else if (slot_a->state == CONFIG_SLOT_EMPTY && slot_b->state == CONFIG_SLOT_EMPTY)
    {
        result.reason = CONFIG_CHOICE_DEFAULT_EMPTY;
    }
    else
    {
        result.reason = CONFIG_CHOICE_DEFAULT_CORRUPT;
    }

    // 只复制已选中的合法记录。没有选中副本时保留 RAM 默认值。
    if (result.slot != CONFIG_SLOT_ID_NONE)
    {
        selected = (result.slot == CONFIG_SLOT_ID_A) ? slot_a : slot_b;
        result.sequence = selected->sequence;
        result.values = selected->values;
        result.schema = selected->schema;
    }

    // 运行值已经选好，再独立决定保存许可。
    result.allow_save = !protect_writes;
    if (protect_writes)
    {
        result.reason = CONFIG_CHOICE_READ_ONLY;
    }

    return result;
}
