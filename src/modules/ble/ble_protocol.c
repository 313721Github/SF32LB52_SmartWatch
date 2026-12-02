#include "ble_protocol.h"
#include <string.h>


//公开函数声明
ble_protocol_codec_result_t ble_protocol_decode_fragment(const uint8_t *frame, size_t frame_length,
                                                        ble_protocol_fragment_t *out);                  //简介：解码并检查一份独立的V1命令分片。
ble_protocol_codec_result_t ble_protocol_decode_command( uint8_t version, uint8_t command,
                                                        const uint8_t *payload, size_t payload_length,
                                                        ble_protocol_command_t *out);
ble_protocol_codec_result_t ble_protocol_encode_result(const ble_protocol_result_t *value,
                                                        uint8_t *out, size_t out_capacity);
ble_protocol_codec_result_t ble_protocol_encode_status(const ble_protocol_status_t *value, uint8_t *out,
                                                        size_t out_capacity);
ble_protocol_codec_result_t ble_protocol_encode_config_status( const ble_protocol_config_status_t *value,
                                                         uint8_t *out, size_t capacity);                //将配置状态编码为固定 20 B 的 V1 只读帧
//私有函数声明
static uint32_t ble_protocol_read_le(const uint8_t *bytes, size_t length);          //逐字节读取小端无符号整数
static void ble_protocol_write_le(uint8_t *bytes, size_t length, uint64_t value);   //逐字节写入小端无符号整数
static uint16_t ble_protocol_config_error_wire(int32_t error);                      //将错误码夹紧到协议的有符号 16 位范围

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：解码并检查一份独立的V1命令分片。
 * 输入：frame指向至少frame_length个可读字节；
 *       out不可为空，且不得与输入帧重叠。
 * 返回值：OK表示本片形状合法，可交给重组器；
 *         失败返回对应参数、长度、ID、版本、命令或分片错误。
 * 说明：out有效时先清空。片头完整时保留原始字段用于诊断；
 *       只有OK时才设置data和data_length，数据指针借用frame。
 *       不分配内存，不保存重组状态，不执行校时或UI操作。
 */
ble_protocol_codec_result_t ble_protocol_decode_fragment( const uint8_t *frame, size_t frame_length,
                                                            ble_protocol_fragment_t *out)
{
    size_t fragment_length;

    if (out == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    // 即使后续失败，也不保留上一次调用的数据指针。
    *out = (ble_protocol_fragment_t){0};

    if (frame == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    /*
    * 不足8字节时，无法读取完整片头，也无法可靠关联请求ID。
    *
    * 等于8字节、超过20字节的输入，先保留完整片头，
    * 再由后续已有的长度检查返回BAD_LENGTH。
    */
    /* V1分片包含8字节片头及1～12字节数据。 */
    if (frame_length <= BLE_PROTOCOL_FRAGMENT_HEADER_BYTES ||
        frame_length > BLE_PROTOCOL_MAX_FRAME_BYTES)
    {
        return BLE_PROTOCOL_CODEC_BAD_LENGTH;
    }
    /*
     * 已确认前8字节可读，先保存片头原始字段。
     * header_present不代表字段已经通过合法性校验。
     */
    out->version = frame[0];
    out->command = frame[1];
    out->request_id = (uint16_t)ble_protocol_read_le(&frame[2], 2U);
    out->total_length = (uint16_t)ble_protocol_read_le(&frame[4], 2U);
    out->offset = (uint16_t)ble_protocol_read_le(&frame[6], 2U);

    out->header_present = true;

    // V1单次属性值不能超过20字节。
    if (frame_length > BLE_PROTOCOL_MAX_FRAME_BYTES)
    {
        return BLE_PROTOCOL_CODEC_BAD_LENGTH;
    }

    // 前面已保证frame_length>=片头长度，减法不会下溢。
    fragment_length = frame_length - BLE_PROTOCOL_FRAGMENT_HEADER_BYTES;

    // 当前V1每片必须携带1..12字节数据。
    if (fragment_length == 0U || fragment_length > BLE_PROTOCOL_MAX_FRAGMENT_DATA_BYTES)
    {
        return BLE_PROTOCOL_CODEC_BAD_LENGTH;
    }

    // 请求ID为0时，不能关联有效逻辑命令。
    if (out->request_id == 0U)
    {
        return BLE_PROTOCOL_CODEC_BAD_REQUEST_ID;
    }

    if (out->version != BLE_PROTOCOL_VERSION)
    {
        return BLE_PROTOCOL_CODEC_BAD_VERSION;
    }

    if (out->command != BLE_PROTOCOL_CMD_SET_UTC &&
        out->command != BLE_PROTOCOL_CMD_NOTICE)
    {
        return BLE_PROTOCOL_CODEC_BAD_COMMAND;
    }

    // 先限制通用payload容量，再检查具体命令的长度。
    if (out->total_length == 0U || out->total_length > BLE_PROTOCOL_MAX_PAYLOAD_BYTES)
    {
        return BLE_PROTOCOL_CODEC_BAD_LENGTH;
    }

    if (out->command == BLE_PROTOCOL_CMD_SET_UTC)
    {
        if (out->total_length != BLE_PROTOCOL_TIME_PAYLOAD_BYTES)
        {
            return BLE_PROTOCOL_CODEC_BAD_LENGTH;
        }
    }
    else
    {
        // 此处命令已经确认只能是NOTICE。
        if (out->total_length < BLE_PROTOCOL_NOTICE_HEADER_BYTES ||
            out->total_length > BLE_PROTOCOL_NOTICE_MAX_BYTES)
        {
            return BLE_PROTOCOL_CODEC_BAD_LENGTH;
        }
    }

    /*
     * 先检查偏移，再用减法检查剩余容量。
     * 不直接使用offset + fragment_length判断，避免加法溢出。
     */
    if (out->offset > out->total_length)
    {
        return BLE_PROTOCOL_CODEC_BAD_FRAGMENT;
    }

    if (fragment_length > (size_t)out->total_length - (size_t)out->offset)
    {
        return BLE_PROTOCOL_CODEC_BAD_FRAGMENT;
    }

    /*
     * 所有检查通过后，才开放输入帧中的数据视图。
     * 不复制载荷，也不延长frame的生命周期。
     */
    out->data = &frame[BLE_PROTOCOL_FRAGMENT_HEADER_BYTES];
    out->data_length = fragment_length;

    return BLE_PROTOCOL_CODEC_OK;
}

/*
 * 简介：把重组完成的payload解码为校时参数或通知文本视图。
 * 输入：version和command为片头原始值；
 *       payload指向至少payload_length个可读字节；
 *       out不可为空，且不得与输入payload重叠。
 * 返回值：OK表示结构检查通过，校时UTC也在允许范围内；
 *         指针非法返回INVALID_ARG；
 *         版本或命令不支持返回对应错误；
 *         长度不合法返回BAD_LENGTH；
 *         UTC越界返回UTC_RANGE。
 * 说明：仅成功时更新out，不分配内存，不执行业务。
 *       通知视图借用payload；完整UTF-8及控制字符校验
 *       由后续通知提交入口执行，OK不代表通知已经显示。
 */
ble_protocol_codec_result_t ble_protocol_decode_command( uint8_t version, uint8_t command,
                const uint8_t *payload, size_t payload_length, ble_protocol_command_t *out)
{
    ble_protocol_command_t decoded = {0};
    size_t title_length;
    size_t body_length;
    size_t expected_length;

    if (payload == NULL || out == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    if (version != BLE_PROTOCOL_VERSION)
    {
        return BLE_PROTOCOL_CODEC_BAD_VERSION;
    }

    decoded.command = command;

    switch (command)
    {
        case BLE_PROTOCOL_CMD_SET_UTC:
            // 校时payload只能包含一个4字节UTC秒数。
            if (payload_length != BLE_PROTOCOL_TIME_PAYLOAD_BYTES)
            {
                return BLE_PROTOCOL_CODEC_BAD_LENGTH;
            }

            decoded.payload.utc_seconds = ble_protocol_read_le(payload, BLE_PROTOCOL_TIME_PAYLOAD_BYTES);

            // UTC范围为闭区间，两端边界均允许。
            if (decoded.payload.utc_seconds < BLE_PROTOCOL_UTC_MIN ||
                decoded.payload.utc_seconds > BLE_PROTOCOL_UTC_MAX)
            {
                return BLE_PROTOCOL_CODEC_UTC_RANGE;
            }
            break;

        case BLE_PROTOCOL_CMD_NOTICE:
            /*
            * 至少需要两个长度字段。
            * 必须先检查实际长度，才能读取payload[0]和payload[1]。
            */
            if (payload_length < BLE_PROTOCOL_NOTICE_HEADER_BYTES ||
                payload_length > BLE_PROTOCOL_NOTICE_MAX_BYTES)
            {
                return BLE_PROTOCOL_CODEC_BAD_LENGTH;
            }

            title_length = (size_t)payload[0];
            body_length = (size_t)payload[1];

            // 分别限制标题和正文，不允许靠另一字段较短抵消超限。
            if (title_length > BLE_PROTOCOL_TITLE_MAX_BYTES ||
                body_length > BLE_PROTOCOL_BODY_MAX_BYTES)
            {
                return BLE_PROTOCOL_CODEC_BAD_LENGTH;
            }

            /*
            * 两个长度已经限制到48和160，求和最多210，不会溢出。
            * 必须精确相等：既拒绝截断，也拒绝尾随多余字节。
            */
            expected_length = BLE_PROTOCOL_NOTICE_HEADER_BYTES + title_length + body_length;

            if (payload_length != expected_length)
            {
                return BLE_PROTOCOL_CODEC_BAD_LENGTH;
            }

            decoded.payload.notice.title_length = title_length;
            decoded.payload.notice.body_length = body_length;

            /*
            * 结构层允许空字段，以NULL和长度0表示。
            * 非空字段仅划出视图，不复制、不调用strlen、不补NUL。
            */
            decoded.payload.notice.title = (title_length != 0U)
                                            ? &payload[BLE_PROTOCOL_NOTICE_HEADER_BYTES]
                                            : NULL;

            decoded.payload.notice.body = (body_length != 0U)
                                            ? &payload[BLE_PROTOCOL_NOTICE_HEADER_BYTES + title_length]
                                            : NULL;

            break;

        default:
            return BLE_PROTOCOL_CODEC_BAD_COMMAND;
    }

    // 前面任何失败都未修改out，仅在全部检查成功后提交。
    *out = decoded;

    return BLE_PROTOCOL_CODEC_OK;
}

/*
 * 简介：编码固定16字节的命令结果。
 * 输入：value为结果输入，out指向至少out_capacity个可写字节；
 *       value与out不可为空，且互不重叠。
 * 返回值：成功返回OK，写入固定16字节；
 *         缓冲不足返回NO_SPACE；
 *         指针、结果码或字段组合非法返回INVALID_ARG。
 * 说明：仅成功时修改out。
 *       未知命令的拒绝结果允许回显原命令字节。
 *       不查询业务服务，不发送BLE数据，不修改输入。
 */
ble_protocol_codec_result_t ble_protocol_encode_result( const ble_protocol_result_t *value, uint8_t *out, size_t out_capacity)
{
    uint8_t frame[BLE_PROTOCOL_RESULT_BYTES] =
    {
        BLE_PROTOCOL_VERSION,
        BLE_PROTOCOL_FRAME_RESULT
    };

    uint32_t aux = 0U;

    if (value == NULL || out == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    if (out_capacity < sizeof(frame))
    {
        return BLE_PROTOCOL_CODEC_NO_SPACE;
    }

    /*
     * 结果码采用白名单检查，避免未知枚举值被强转为uint8_t
     * 后截断成另一个有效结果码。
     *
     * 成功结果还必须与对应命令匹配。
     */
    switch (value->code)
    {
        case BLE_PROTOCOL_RESULT_NO_RESULT:
            // 暂无终态使用ID=0、command=0，不关联实际命令。
            if (value->request_id != 0U || value->command != 0U)
            {
                return BLE_PROTOCOL_CODEC_INVALID_ARG;
            }
            break;

        case BLE_PROTOCOL_RESULT_TIME_OK:
            if (value->command != BLE_PROTOCOL_CMD_SET_UTC)
            {
                return BLE_PROTOCOL_CODEC_INVALID_ARG;
            }
            break;

        case BLE_PROTOCOL_RESULT_NOTICE_SHOWN:
        case BLE_PROTOCOL_RESULT_NOTICE_REPLACED:
        case BLE_PROTOCOL_RESULT_NOTICE_MERGED:
            if (value->command != BLE_PROTOCOL_CMD_NOTICE)
            {
                return BLE_PROTOCOL_CODEC_INVALID_ARG;
            }
            break;

        case BLE_PROTOCOL_RESULT_BAD_VERSION:
        case BLE_PROTOCOL_RESULT_BAD_COMMAND:
        case BLE_PROTOCOL_RESULT_BAD_LENGTH:
        case BLE_PROTOCOL_RESULT_BAD_FRAGMENT:
        case BLE_PROTOCOL_RESULT_FRAGMENT_TIMEOUT:
        case BLE_PROTOCOL_RESULT_UTC_RANGE:
        case BLE_PROTOCOL_RESULT_BAD_TEXT:
        case BLE_PROTOCOL_RESULT_BUSY:
        case BLE_PROTOCOL_RESULT_SERVICE_FAILED:
        case BLE_PROTOCOL_RESULT_OUTCOME_UNKNOWN:
            /*
            * 拒绝结果允许保留原命令值。
            * 特别是BAD_COMMAND，不能要求其命令必须已知。
            * 具体错误映射仍由worker负责。
            */
            break;

        default:
            return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    // 除NO_RESULT外，所有终态都必须关联非0请求ID。
    if (value->code != BLE_PROTOCOL_RESULT_NO_RESULT &&
        value->request_id == 0U)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    // byte 2..3：客户端请求ID，小端。
    ble_protocol_write_le(&frame[2], 2U, value->request_id);

    // byte 4：原命令；byte 5：业务结果码。
    frame[4] = value->command;
    frame[5] = (uint8_t)value->code;

    // byte 6..7：保留字段，数组初始化时已经清零。

    // byte 8..11：请求所属连接代际，小端。
    ble_protocol_write_le(&frame[8], 4U, value->conn_epoch);

    /*
     * byte 12..15：辅助字段。
     * 仅SET_UTC且TIME_OK时携带日历代际，其他情况发送0。
     */
    if (value->command == BLE_PROTOCOL_CMD_SET_UTC &&
        value->code == BLE_PROTOCOL_RESULT_TIME_OK)
    {
        aux = value->calendar_generation;
    }

    ble_protocol_write_le(&frame[12], 4U, aux);

    // 所有检查和局部编码完成后，才一次性提交输出。
    memcpy(out, frame, sizeof(frame));

    return BLE_PROTOCOL_CODEC_OK;
}

/*
 * 简介：编码固定20字节的时间与运动状态。
 * 输入：value为业务层已归类的状态副本；
 *       out指向至少out_capacity个可写字节；
 *       value与out不可为空，且互不重叠。
 * 返回值：成功返回OK，写入固定20字节；
 *         缓冲不足返回NO_SPACE；
 *         空指针返回INVALID_ARG。
 * 说明：仅成功时修改out，不修改输入。
 *       清除保留位，归一化有效位依赖，无效数值写0。
 *       今日步数按32位饱和规则编码，启动步数保留64位。
 *       不查询业务服务，不计算快照年龄，不发送BLE数据。
 */
ble_protocol_codec_result_t ble_protocol_encode_status( const ble_protocol_status_t *value,uint8_t *out,
                                                        size_t out_capacity)
{
    uint8_t frame[BLE_PROTOCOL_STATUS_BYTES] =
    {
        BLE_PROTOCOL_VERSION,
        BLE_PROTOCOL_FRAME_STATUS
    };

    uint16_t flags;
    uint32_t utc_wire = 0U;
    uint64_t boot_wire = 0U;
    uint32_t today_wire = 0U;

    if (value == NULL || out == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    if (out_capacity < sizeof(frame))
    {
        return BLE_PROTOCOL_CODEC_NO_SPACE;
    }

    // 只保留V1已定义状态位，bit7..15全部发送0。
    flags = (uint16_t) (value->flags & BLE_PROTOCOL_STATUS_KNOWN_MASK);

    /*
     * 第一步：陈旧标志优先于有效标志。
     * 防止调用方同时传入“有效”和“陈旧”时发出矛盾状态。
     */
    if ((flags & BLE_PROTOCOL_STATUS_TIME_STALE) != 0U)
    {
        flags &= (uint16_t)~BLE_PROTOCOL_STATUS_UTC_VALID;
    }

    if ((flags & BLE_PROTOCOL_STATUS_MOTION_STALE) != 0U)
    {
        flags &= (uint16_t)~BLE_PROTOCOL_STATUS_BOOT_VALID;
    }

    /*
     * 第二步：今日步数依赖时间与运动均有效。
     * 日期及日历代际是否一致，由业务层在设置TODAY_VALID前检查。
     */
    if ((flags & BLE_PROTOCOL_STATUS_UTC_VALID) == 0U ||
        (flags & BLE_PROTOCOL_STATUS_BOOT_VALID) == 0U)
    {
        flags &= (uint16_t)~BLE_PROTOCOL_STATUS_TODAY_VALID;
    }

    // 今日步数无效时，其部分记录和饱和标志也没有有效含义。
    if ((flags & BLE_PROTOCOL_STATUS_TODAY_VALID) == 0U)
    {
        flags &= (uint16_t)~(
            BLE_PROTOCOL_STATUS_TODAY_PARTIAL |
            BLE_PROTOCOL_STATUS_TODAY_SATURATED);
    }

    /*
     * 第三步：根据归一化后的有效位选择线上数值。
     * 未进入有效分支的字段保持初值0。
     */
    if ((flags & BLE_PROTOCOL_STATUS_UTC_VALID) != 0U)
    {
        utc_wire = value->utc_seconds;
    }

    if ((flags & BLE_PROTOCOL_STATUS_BOOT_VALID) != 0U)
    {
        boot_wire = value->boot_steps;
    }

    if ((flags & BLE_PROTOCOL_STATUS_TODAY_VALID) != 0U)
    {
        /*
         * 必须在64位原值上比较，不能先强转uint32_t。
         * SATURATED根据本次实际数值重新计算，不沿用旧标志。
         */
        if (value->today_steps > (uint64_t)UINT32_MAX)
        {
            today_wire = UINT32_MAX;
            flags |= BLE_PROTOCOL_STATUS_TODAY_SATURATED;
        }
        else
        {
            today_wire = (uint32_t)value->today_steps;
            flags &= (uint16_t)~BLE_PROTOCOL_STATUS_TODAY_SATURATED;
        }
    }

    /*
     * 第四步：按V1固定布局逐字段写入小端字节。
     *
     * byte  0..1 ：版本、帧类型
     * byte  2..3 ：flags
     * byte  4..7 ：UTC秒
     * byte  8..15：启动累计步数
     * byte 16..19：今日步数
     */
    ble_protocol_write_le(&frame[2], 2U, flags);
    ble_protocol_write_le(&frame[4], 4U, utc_wire);
    ble_protocol_write_le(&frame[8], 8U, boot_wire);
    ble_protocol_write_le(&frame[16], 4U, today_wire);

    // 编码完成后统一提交，只写前20字节。
    memcpy(out, frame, sizeof(frame));

    return BLE_PROTOCOL_CODEC_OK;
}

/*
 * 简介：将配置状态编码为固定 20 B 的 V1 只读帧。
 * 输入：value 为只读状态副本，out 为调用者提供的可写缓冲，
 *       capacity 为缓冲容量。
 * 返回值：成功 BLE_PROTOCOL_CODEC_OK，参数或容量错误返回对应枚举。
 * 说明：清除保留位和无效字段。成功时写入 out 的前 20 B。
 */
ble_protocol_codec_result_t ble_protocol_encode_config_status( const ble_protocol_config_status_t *value, uint8_t *out, size_t capacity)
{
    uint8_t frame[BLE_PROTOCOL_CONFIG_STATUS_BYTES] =
    {
        BLE_PROTOCOL_VERSION, BLE_PROTOCOL_FRAME_CONFIG_STATUS
    };
    uint16_t flags;

    if (value == NULL || out == NULL)
    {
        return BLE_PROTOCOL_CODEC_INVALID_ARG;
    }

    if (capacity < sizeof(frame))
    {
        return BLE_PROTOCOL_CODEC_NO_SPACE;
    }

    // 只发送 V1 已定义的标志位。
    flags = (uint16_t)(value->flags & BLE_CFG_KNOWN_MASK);

    if ((flags & BLE_CFG_UNAVAILABLE) != 0U)
    {
        // 不可用帧只保留版本、类型和 UNAVAILABLE。其余字节保持初值 0。
        flags = BLE_CFG_UNAVAILABLE;
    }
    else
    {
        // 目标无效时，清掉依赖它的标志，目标亮度保持 0。
        if ((flags & BLE_CFG_TARGET_VALID) != 0U)
        {
            frame[14] = value->target_brightness_pct;
        }
        else
        {
            flags &= (uint16_t)~(BLE_CFG_DEFAULT_TARGET |
                                 BLE_CFG_MOTION_TARGET_ON);
        }

        // 已保存值有效时，才写已保存亮度和磁盘序号。序号 0 仍合法。
        if ((flags & BLE_CFG_SAVED_VALID) != 0U)
        {
            frame[15] = value->saved_brightness_pct;
            ble_protocol_write_le(&frame[16], 4U, value->active_sequence);
        }

        // 运动实况无效时，清掉 RUNNING 标志。
        if ((flags & BLE_CFG_MOTION_VALID) == 0U)
        {
            flags &= (uint16_t)~BLE_CFG_MOTION_RUNNING;
        }

        // byte 4～7：各阶段和原因，每项 1 B。
        frame[4] = value->cfg_phase;
        frame[5] = value->load_reason;
        frame[6] = value->save_stage;
        frame[7] = value->motion_apply_state;

        // byte 8～13：三个错误码，每项为有符号 16 位小端。
        ble_protocol_write_le(&frame[8], 2U,
                              ble_protocol_config_error_wire(value->config_error));
        ble_protocol_write_le(&frame[10], 2U,
                              ble_protocol_config_error_wire(value->save_error));
        ble_protocol_write_le(&frame[12], 2U,
                              ble_protocol_config_error_wire(value->motion_error));
    }

    // byte 2～3：归一化后的 flags，小端。
    ble_protocol_write_le(&frame[2], 2U, flags);

    memcpy(out, frame, sizeof(frame));
    return BLE_PROTOCOL_CODEC_OK;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：逐字节读取小端无符号整数。
 * 输入：bytes指向至少length个可读字节，length取2或4，指针不可为空。
 * 返回值：解码后的整数。
 * 说明：内部辅助函数。调用者先校验边界，允许输入地址未对齐。
 */
static uint32_t ble_protocol_read_le(const uint8_t *bytes, size_t length)
{
    uint32_t value = 0U;
    size_t index;

    for (index = 0U; index < length; ++index)
    {
        value |= (uint32_t)bytes[index] << (8U * index);
    }

    return value;
}

/*
 * 简介：逐字节写入小端无符号整数。
 * 输入：bytes指向至少length个可写字节，length取2、4或8，value为待写值。
 * 返回值：无。
 * 说明：内部辅助函数，只写低length个字节。调用者先保证容量和数值范围。
 */
static void ble_protocol_write_le(uint8_t *bytes, size_t length, uint64_t value)
{
    size_t index;

    for (index = 0U; index < length; ++index)
    {
        bytes[index] = (uint8_t)(value & UINT64_C(0xFF));
        value >>= 8U;
    }
}

/*
 * 简介：将错误码夹紧到协议的有符号 16 位范围。
 * 输入：error 为业务层提供的原始错误码。
 * 返回值：用于写入小端字节帧的 16 位编码值。
 * 说明：先在 int32_t 范围内夹紧，再转换为 uint16_t。
 *       例如 -5 转为 0xFFFB，写入小端后为 FB FF。
 */
static uint16_t ble_protocol_config_error_wire(int32_t error)
{
    if (error < INT16_MIN)
    {
        error = INT16_MIN;
    }
    else if (error > INT16_MAX)
    {
        error = INT16_MAX;
    }

    return (uint16_t)error;
}
