#include "config_codec.h"
#include <string.h>
// 配置记录各字段的字节偏移，从记录起始处（字节 0）计算。
enum
{
    CONFIG_OFF_MAGIC = 0,           // 文件标识 WCFG，占 4 字节
    CONFIG_OFF_SCHEMA = 4,          // 格式版本，占 2 字节，小端
    CONFIG_OFF_PAYLOAD_LEN = 6,     // 负载长度字段，占 2 字节，小端
    CONFIG_OFF_SEQUENCE = 8,        // 提交序号，占 4 字节，小端
    CONFIG_OFF_CRC = 12,            // CRC-32 校验值，占 4 字节，小端
    CONFIG_OFF_BRIGHTNESS = 16,     // 手动亮度百分比，占 1 字节
    CONFIG_OFF_AUTO = 17,           // 自动亮度开关，占 1 字节
    CONFIG_OFF_OVERRIDE = 18,       // 手动覆盖开关，占 1 字节
    CONFIG_OFF_MOTION = 19,         // 计步开关，占 1 字节
    CONFIG_OFF_SCREEN_OFF = 20,     // 自动息屏超时（秒），占 4 字节，小端
    CONFIG_SCHEMA_PREFIX_SIZE = 6  // 读取标识和版本所需的最小长度，4 + 2 字节
};

static const uint8_t g_config_magic[] = {0x57, 0x43, 0x46, 0x47};

//公开函数声明
config_values_t config_values_defaults(void);               //生成安全的 RAM 默认配置
bool config_values_valid(const config_values_t *values);    //检查配置字段能否按 V1 保存
bool config_values_equal(const config_values_t *left,
                        const config_values_t *right);      //比较两份配置的业务字段
uint32_t config_crc32(const uint8_t *data, size_t length);  //计算一段连续数据的 CRC-32/ISO-HDLC
config_codec_result_t config_encode_v1(const config_values_t *values,uint32_t sequence,
                                uint8_t *output,size_t capacity);   //将合法配置编码为一条固定 24 字节的 V1 记录
config_record_t config_decode(const uint8_t *data, size_t length);  //把已有文件的字节解析成一份逻辑记录

//私有函数声明
static uint16_t config_load_le16(const uint8_t *bytes);         //读取两个字节组成的小端整数
static uint32_t config_load_le32(const uint8_t *bytes);         //读取四个字节组成的小端整数
static void config_store_le16(uint8_t *bytes, uint16_t value);  //将16位整数编码为两个小端字节
static void config_store_le32(uint8_t *bytes, uint32_t value);  //输出四个小端字节
static uint32_t config_crc32_update(uint32_t state,const uint8_t *data,size_t length);//用一个字节段推进尚未最终异或的 CRC 状态

static uint32_t config_record_crc(const uint8_t *record, size_t payload_len);           //计算配置记录的 CRC，跳过偏移 12～15 的 CRC 字段
static config_record_t config_decode_v0(const uint8_t *data, size_t length);            //解码已核对 WCFG 标识和版本号的 V0 记录
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：生成安全的 RAM 默认配置。
 * 输入：无。
 * 返回值：完整的配置值副本。
 * 说明：无 I/O。息屏超时 0 表示禁用。
 */
config_values_t config_values_defaults(void)
{
    const config_values_t values =
    {
        .brightness_pct = CONFIG_DEFAULT_BRIGHTNESS_PCT,
        .auto_brightness = 0,
        .manual_override = 0,
        .motion_enabled = 1,
        .screen_off_timeout_s = 0
    };

    return values;
}

/*
 * 简介：检查配置字段能否按 V1 保存。
 * 输入：values 为调用者拥有的配置，允许为空。
 * 返回值：全部字段合法时返回 true，空指针或字段非法时返回 false。
 * 说明：纯计算。保留三个开关的原始字节进行判断。
 */
bool config_values_valid(const config_values_t *values)
{
    if (values == NULL)
    {
        return false;
    }

    if (values->brightness_pct < CONFIG_BRIGHTNESS_MIN_PCT ||
        values->brightness_pct > CONFIG_BRIGHTNESS_MAX_PCT)
    {
        return false;
    }

    // 开关按原始字节校验，只接受 0 和 1。
    if (values->auto_brightness > UINT8_C(1) ||
        values->manual_override > UINT8_C(1) ||
        values->motion_enabled > UINT8_C(1))
    {
        return false;
    }

    // 0 表示禁用自动息屏，启用时才检查超时范围。
    uint32_t timeout_s = values->screen_off_timeout_s;
    return timeout_s == UINT32_C(0) ||
           (timeout_s >= CONFIG_SCREEN_OFF_MIN_S && timeout_s <= CONFIG_SCREEN_OFF_MAX_S);
}

/*
 * 简介：比较两份配置的业务字段。
 * 输入：left、right 为借用的配置指针，允许为空。
 * 返回值：两份配置存在且所有字段相同才返回 true。
 * 说明：逐字段比较，避免结构体 padding 影响相等判断。
 */
bool config_values_equal(const config_values_t *left,
                         const config_values_t *right)
{
    if (left == NULL || right == NULL)
    {
        return false;
    }

    // 逐字段比较业务值，避免 memcmp 把结构体填充字节也纳入比较。
    return left->brightness_pct == right->brightness_pct &&
           left->auto_brightness == right->auto_brightness &&
           left->manual_override == right->manual_override &&
           left->motion_enabled == right->motion_enabled &&
           left->screen_off_timeout_s == right->screen_off_timeout_s;
}

/*
 * 简介：计算一段连续数据的 CRC-32/ISO-HDLC。
 * 输入：data 指向 length 个可读字节，length 为 0 时可为空。
 * 返回值：标准 CRC，空消息返回 0。
 * 说明：纯计算，仅在中间状态更新结束后做一次最终异或。
 */
uint32_t config_crc32(const uint8_t *data, size_t length)
{
    const uint32_t state = config_crc32_update(UINT32_MAX, data, length);

    return state ^ UINT32_MAX;
}

/*
 * 简介：将合法配置编码为一条固定 24 字节的 V1 记录。
 * 输入：values 借用且不能为空；output 为独立的可写缓冲；
 *       capacity 是缓冲容量；sequence 允许取 0。
 * 返回值：成功、空指针、空间不足或字段非法。
 * 说明：先完成所有输入检查，再写输出。失败时保留输出原内容。
 */
config_codec_result_t config_encode_v1(const config_values_t *values,uint32_t sequence,uint8_t *output,size_t capacity)
{
    uint32_t crc;

    if (values == NULL || output == NULL)
    {
        return CONFIG_CODEC_INVALID_ARGUMENT;
    }
    if (capacity < CONFIG_V1_RECORD_SIZE)
    {
        return CONFIG_CODEC_NO_SPACE;
    }
    if (!config_values_valid(values))
    {
        return CONFIG_CODEC_INVALID_VALUE;
    }

    // 将固定标识 WCFG 复制到记录头部。
    memcpy(output + CONFIG_OFF_MAGIC, g_config_magic, sizeof g_config_magic);
    config_store_le16(output + CONFIG_OFF_SCHEMA, CONFIG_SCHEMA_V1);
    config_store_le16(output + CONFIG_OFF_PAYLOAD_LEN, CONFIG_V1_PAYLOAD_SIZE);
    config_store_le32(output + CONFIG_OFF_SEQUENCE, sequence);

    // 按固定偏移写入配置字段。单字节字段直接赋值，息屏超时按小端编码。
    output[CONFIG_OFF_BRIGHTNESS] = values->brightness_pct;
    output[CONFIG_OFF_AUTO] = values->auto_brightness;
    output[CONFIG_OFF_OVERRIDE] = values->manual_override;
    output[CONFIG_OFF_MOTION] = values->motion_enabled;
    config_store_le32(output + CONFIG_OFF_SCREEN_OFF, values->screen_off_timeout_s);

    // 头部和负载填完后再计算 CRC。计算函数会跳过偏移 12–15，
    // 因此可以直接把算好的 CRC 填入，省去预先清零的步骤。
    crc = config_record_crc(output, CONFIG_V1_PAYLOAD_SIZE);
    config_store_le32(output + CONFIG_OFF_CRC, crc);

    return CONFIG_CODEC_OK;
}



/*
 * 简介：把已有文件的字节解析成一份逻辑记录。
 * 输入：data 指向 length 个实际可读字节。空指针分类为损坏。
 * 返回值：合法、损坏或版本不支持的记录，按值返回。
 * 说明：先看 magic 和版本前缀，再按 V1 的长度、CRC 和字段解码。
 *       出错时 sequence 和 values 都不供调用者使用。
 */
config_record_t config_decode(const uint8_t *data, size_t length)
{
    config_record_t record = { .state = CONFIG_SLOT_CORRUPT };
    config_values_t decoded = {0};
    uint16_t schema;
    uint16_t payload_len;
    uint32_t stored_crc;

    // 读取 WCFG 和版本号之前，先确认前 6 字节完整。
    if (data == NULL || length < CONFIG_SCHEMA_PREFIX_SIZE)
    {
        return record;
    }

    // 逐字节比对文件标识，memcmp 返回 0 表示完全一致。
    if (memcmp(data + CONFIG_OFF_MAGIC, g_config_magic,
            sizeof g_config_magic) != 0)
    {
        return record;
    }

    // 先判断版本。识别到未知版本时，把结果交给上层按只读策略处理。
    schema = config_load_le16(data + CONFIG_OFF_SCHEMA);

    if (schema == CONFIG_SCHEMA_V0)
    {
        return config_decode_v0(data, length);
    }

    if (schema != CONFIG_SCHEMA_V1)
    {
        record.state = CONFIG_SLOT_UNSUPPORTED_SCHEMA;
        return record;
    }

    // 确认完整的 V1 记录已读入，再读取长度字段和后续固定偏移。
    if (length != CONFIG_V1_RECORD_SIZE)
    {
        return record;
    }

    payload_len = config_load_le16(data + CONFIG_OFF_PAYLOAD_LEN);
    if (payload_len != CONFIG_V1_PAYLOAD_SIZE)
    {
        return record;
    }

    // 取出文件里保存的 CRC，与根据当前字节重算的 CRC 比较。
    stored_crc = config_load_le32(data + CONFIG_OFF_CRC);
    if (stored_crc != config_record_crc(data, CONFIG_V1_PAYLOAD_SIZE))
    {
        return record;
    }

    // 先解到局部变量。开关保留原始字节，让范围检查能拒绝 2 等非法值。
    decoded.brightness_pct = data[CONFIG_OFF_BRIGHTNESS];
    decoded.auto_brightness = data[CONFIG_OFF_AUTO];
    decoded.manual_override = data[CONFIG_OFF_OVERRIDE];
    decoded.motion_enabled = data[CONFIG_OFF_MOTION];
    decoded.screen_off_timeout_s = config_load_le32(data + CONFIG_OFF_SCREEN_OFF);

    if (!config_values_valid(&decoded))
    {
        return record;
    }

    // CRC 和字段范围均通过后，再把序号和值作为合法记录一起返回。
    record.sequence = config_load_le32(data + CONFIG_OFF_SEQUENCE);
    record.values = decoded;
    record.state = CONFIG_SLOT_VALID;
    record.schema = CONFIG_SCHEMA_V1;

    return record;
}
/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：读取两个字节组成的小端整数。
 * 输入：bytes 指向至少 2 个可读字节，不能为空，调用者拥有缓冲。
 * 返回值：解出的 16 位无符号值。
 * 说明：纯计算。调用者先检查缓冲长度，地址可未对齐。
 */
static uint16_t config_load_le16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

/*
 * 简介：读取四个字节组成的小端整数。
 * 输入：bytes 指向至少 4 个可读字节，不能为空，调用者拥有缓冲。
 * 返回值：解出的 32 位无符号值。
 * 说明：先提升到 uint32_t 再移位，避免高字节移入有符号整数。
 */
static uint32_t config_load_le32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] |
           ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) |
           ((uint32_t)bytes[3] << 24);
}

/*
 * 简介：将 16 位整数编码为两个小端字节。
 * 输入：bytes 指向至少 2 个可写字节，不能为空；value 为待编码值。
 * 返回值：无。
 * 说明：只写调用者提供的两个字节。
 */
static void config_store_le16(uint8_t *bytes, uint16_t value)
{
    // 转为 uint8_t 会保留低 8 位。小端格式先写低位字节。
    bytes[0] = (uint8_t)value;

    // 右移 8 位，把原来的高位字节移到低 8 位，再存入第二个字节。
    bytes[1] = (uint8_t)(value >> 8);
}

/*
 * 简介：输出四个小端字节。
 * 输入：bytes 指向至少 4 个可写字节，不能为空；value 为待编码值。
 * 返回值：无。
 * 说明：只写调用者提供的四个字节。
 */
static void config_store_le32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
    bytes[2] = (uint8_t)(value >> 16);
    bytes[3] = (uint8_t)(value >> 24);
}


/*
 * 简介：用一个字节段推进尚未最终异或的 CRC 状态。
 * 输入：state 为当前状态；data 为 length 个可读字节。
 *       length 为 0 时 data 可为空。缓冲由调用者拥有。
 * 返回值：更新后的中间状态。
 * 说明：每个字节异或到低八位，再按最低位处理八次右移。
 */
static uint32_t config_crc32_update(uint32_t state, const uint8_t *data, size_t length)
{
    const uint32_t polynomial = UINT32_C(0xEDB88320);

    for (size_t i = 0; i < length; ++i)
    {
        // 把当前字节混入 CRC 状态的低 8 位。
        state ^= (uint32_t)data[i];

        for (unsigned int bit = 0; bit < 8u; ++bit)
        {
            // 右移会丢掉最低位。先检查这一位，为 1 时在移位后异或反射多项式。
            if ((state & UINT32_C(1)) != 0u)
            {
                state = (state >> 1) ^ polynomial;
            }
            else
            {
                state >>= 1;
            }
        }
    }

    return state;
}

/*
 * 简介：计算配置记录的 CRC，跳过偏移 12～15 的 CRC 字段。
 * 输入：record 为已初始化的记录，payload_len 为当前格式固定的负载长度。
 * 返回值：头部 [0, 12) 和完整负载合并后的 CRC。
 * 说明：头部和负载共用中间状态，最后只做一次最终异或。
 */
static uint32_t config_record_crc(const uint8_t *record, size_t payload_len)
{
    uint32_t state = config_crc32_update(UINT32_MAX, record, CONFIG_OFF_CRC);

    state = config_crc32_update(state, record + CONFIG_HEADER_SIZE, payload_len);
    return state ^ UINT32_MAX;
}

/*
 * 简介：解码已核对 WCFG 标识和版本号的 V0 记录。
 * 输入：data 为可读记录缓冲，length 为实际长度。
 * 返回值：合法记录返回 VALID，其余返回 CORRUPT。
 * 说明：先校验长度、CRC 和保留字节，再覆盖默认配置中的亮度与计步值。
 */
static config_record_t config_decode_v0(const uint8_t *data, size_t length)
{
    config_record_t record = { .state = CONFIG_SLOT_CORRUPT };
    config_values_t values;

    // 先确认完整记录可读，再访问头部和固定的负载偏移。
    if (length != CONFIG_V0_RECORD_SIZE ||
        config_load_le16(data + CONFIG_OFF_PAYLOAD_LEN) != CONFIG_V0_PAYLOAD_SIZE ||
        config_load_le32(data + CONFIG_OFF_CRC) !=
            config_record_crc(data, CONFIG_V0_PAYLOAD_SIZE))
    {
        return record;
    }

    if (data[CONFIG_HEADER_SIZE + 2u] != 0u ||
        data[CONFIG_HEADER_SIZE + 3u] != 0u)
    {
        return record;
    }

    values = config_values_defaults();
    values.brightness_pct = data[CONFIG_HEADER_SIZE];
    values.motion_enabled = data[CONFIG_HEADER_SIZE + 1u];

    if (!config_values_valid(&values))
    {
        return record;
    }

    record.state = CONFIG_SLOT_VALID;
    record.schema = CONFIG_SCHEMA_V0;
    record.sequence = config_load_le32(data + CONFIG_OFF_SEQUENCE);
    record.values = values;
    return record;
}