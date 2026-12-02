#ifndef SMARTWATCH_BLE_PROTOCOL_H
#define SMARTWATCH_BLE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BLE_PROTOCOL_VERSION                 1U  // 当前应用层线协议版本，不是蓝牙核心规范版本。
#define BLE_PROTOCOL_MAX_FRAME_BYTES        20U  // V1单次命令特征写入的最大字节数，包含8字节分片头。
#define BLE_PROTOCOL_FRAGMENT_HEADER_BYTES   8U  // 分片头长度：版本1B、命令1B、请求ID2B、总长度2B、偏移2B。

#define BLE_PROTOCOL_MAX_FRAGMENT_DATA_BYTES \
    (BLE_PROTOCOL_MAX_FRAME_BYTES - BLE_PROTOCOL_FRAGMENT_HEADER_BYTES) // 每片最多携带12B payload，不含分片头。

#define BLE_PROTOCOL_MAX_PAYLOAD_BYTES     256U  // 通用逻辑payload容量上限；具体命令仍需执行更严格的长度检查。
#define BLE_PROTOCOL_TIME_PAYLOAD_BYTES      4U  // 校时payload固定4B，使用小端uint32_t表示Unix UTC秒。
#define BLE_PROTOCOL_NOTICE_HEADER_BYTES     2U  // 通知payload头：标题UTF-8字节数1B、正文UTF-8字节数1B。
#define BLE_PROTOCOL_TITLE_MAX_BYTES        48U  // 标题最多48个UTF-8字节，不是48个字符，不包含字符串终止符。
#define BLE_PROTOCOL_BODY_MAX_BYTES        160U  // 正文最多160个UTF-8字节，不是160个字符，不包含字符串终止符。

#define BLE_PROTOCOL_NOTICE_MAX_BYTES \
    (BLE_PROTOCOL_NOTICE_HEADER_BYTES + BLE_PROTOCOL_TITLE_MAX_BYTES + \
     BLE_PROTOCOL_BODY_MAX_BYTES)                // 通知payload最大210B，含长度头，不含分片头或字符串终止符。

#define BLE_PROTOCOL_RESULT_BYTES           16U  // V1命令结果特征值固定16B，按协议逐字段编码，不使用结构体sizeof代替。
#define BLE_PROTOCOL_STATUS_BYTES           20U  // V1状态特征值固定20B，包含版本、帧类型、标志、UTC及两类步数。
#define BLE_PROTOCOL_CONFIG_STATUS_BYTES    20U  // V1配置状态特征值固定20B，包含版本、帧类型、标志、后端、代际及保存统计。

/* V1线协议的UTC边界，接入时间服务时核对两侧常量保持一致。 */
#define BLE_PROTOCOL_UTC_MIN UINT32_C(946684800)  // UTC下限，含2000-01-01 00:00:00，单位为Unix秒。
#define BLE_PROTOCOL_UTC_MAX UINT32_C(4102444799) // UTC上限，含2099-12-31 23:59:59；不包含显示时区偏移。

typedef enum
{
    BLE_PROTOCOL_CMD_SET_UTC = 0x01, // 校时命令：payload为4字节小端Unix UTC秒，须经过范围及时间服务校验。
    BLE_PROTOCOL_CMD_NOTICE  = 0x02  // 手机通知命令：payload包含标题/正文长度及UTF-8文本，完整重组后校验并投递UI。
} ble_protocol_command_kind_t;

typedef enum
{
    BLE_PROTOCOL_FRAME_RESULT = 0x81, // 手表向手机提供的命令结果帧，包含请求ID、原命令、结果码和连接代际。
    BLE_PROTOCOL_FRAME_STATUS = 0x82,  // 手表向手机提供的状态帧，包含有效标志、UTC、启动累计步数和今日步数。
    BLE_PROTOCOL_FRAME_CONFIG_STATUS = 0x83 // 手表向手机提供的配置状态帧，包含有效标志、当前后端、代际和保存统计。
} ble_protocol_frame_kind_t;

/* 手机可见的业务结果码。由worker按错误层级决定映射。 */
typedef enum
{
    BLE_PROTOCOL_RESULT_TIME_OK          = 0x00, // 校时已执行，RTC写入及读回确认成功，不仅表示请求已入队。
    BLE_PROTOCOL_RESULT_NOTICE_SHOWN     = 0x01, // UI已确认显示本条通知，不仅表示消息已投递。
    BLE_PROTOCOL_RESULT_NOTICE_REPLACED  = 0x02, // UI已确认本条通知替换了原即时通知。
    BLE_PROTOCOL_RESULT_NOTICE_MERGED    = 0x03, // UI已按既定合并规则处理本条通知。
    BLE_PROTOCOL_RESULT_NO_RESULT        = 0x10, // 当前连接暂无可提供的业务终态；对应结果帧请求ID为0，不表示命令执行失败。

    BLE_PROTOCOL_RESULT_BAD_VERSION      = 0x20, // 不支持输入帧的协议版本。
    BLE_PROTOCOL_RESULT_BAD_COMMAND      = 0x21, // 不支持输入帧的命令类型。
    BLE_PROTOCOL_RESULT_BAD_LENGTH       = 0x22, // 帧或payload长度不符合协议及对应命令约定。
    BLE_PROTOCOL_RESULT_BAD_FRAGMENT     = 0x23, // 分片偏移、关联字段或重复内容违反重组规则，当前组装不能继续。
    BLE_PROTOCOL_RESULT_FRAGMENT_TIMEOUT = 0x24, // 未完整接收消息便达到片间空闲或整条重组时限。
    BLE_PROTOCOL_RESULT_UTC_RANGE        = 0x25, // 校时UTC秒超出V1及时间服务共同允许的范围。
    BLE_PROTOCOL_RESULT_BAD_TEXT         = 0x26, // 通知文本含非法UTF-8、嵌入NUL或入口禁止的控制字符。

    BLE_PROTOCOL_RESULT_BUSY             = 0x28, // 下游忙或拒绝受理，未获得该业务请求的执行受理确认。
    BLE_PROTOCOL_RESULT_SERVICE_FAILED   = 0x29, // 下游服务已明确报告执行失败，区别于仅等待超时。
    BLE_PROTOCOL_RESULT_OUTCOME_UNKNOWN  = 0x2A  // 等待超时或结果记录缺失，无法确定副作用是否发生，不能当成确定未执行。
} ble_protocol_result_code_t;

/*
 * 本地编解码返回值。
 * 不直接作为ATT状态或手机可见业务结果码发送，由调用层按语义映射。
 */
typedef enum
{
    BLE_PROTOCOL_CODEC_OK = 0,          // 本次编解码成功，不代表命令已受理或业务已执行完成。
    BLE_PROTOCOL_CODEC_INVALID_ARG,     // 本地调用参数非法，例如必需输入或输出指针为空。
    BLE_PROTOCOL_CODEC_BAD_LENGTH,      // 输入字节数或声明长度不符合当前编解码格式。
    BLE_PROTOCOL_CODEC_BAD_VERSION,     // 输入协议版本不受支持。
    BLE_PROTOCOL_CODEC_BAD_COMMAND,     // 输入命令类型不受支持。
    BLE_PROTOCOL_CODEC_BAD_REQUEST_ID,  // 客户端请求ID不符合当前解析入口约定，例如命令请求使用保留值0。
    BLE_PROTOCOL_CODEC_BAD_FRAGMENT,    // 本片长度、偏移或范围关系不合法；完整重组时序仍由重组上下文判断。
    BLE_PROTOCOL_CODEC_UTC_RANGE,       // 解码得到的UTC秒超出允许范围。
    BLE_PROTOCOL_CODEC_NO_SPACE,        // 调用者提供的输出缓冲容量不足，不是BLE接收队列已满。
} ble_protocol_codec_result_t;

#define BLE_PROTOCOL_STATUS_UTC_VALID       UINT16_C(0x0001) // bit0：UTC有效，时间快照有值、可信、新鲜，并满足现有显示有效条件。
#define BLE_PROTOCOL_STATUS_BOOT_VALID      UINT16_C(0x0002) // bit1：启动累计步数有效，运动状态、算法索引及样本新鲜度满足约定。
#define BLE_PROTOCOL_STATUS_TODAY_VALID     UINT16_C(0x0004) // bit2：今日步数有效，运动与时间有效，且日期和日历代际一致。
#define BLE_PROTOCOL_STATUS_TODAY_PARTIAL   UINT16_C(0x0008) // bit3：今日计数仅覆盖部分时段，不应解释为完整全天记录。
#define BLE_PROTOCOL_STATUS_TODAY_SATURATED UINT16_C(0x0010) // bit4：今日步数超出uint32_t范围，线上数值饱和为UINT32_MAX，不回绕。
#define BLE_PROTOCOL_STATUS_TIME_STALE      UINT16_C(0x0020) // bit5：时间快照不可用或陈旧，客户端不能将对应UTC数值视为有效时间。
#define BLE_PROTOCOL_STATUS_MOTION_STALE    UINT16_C(0x0040) // bit6：运动快照不可用或陈旧，客户端不能将对应步数视为有效计数。
#define BLE_PROTOCOL_STATUS_KNOWN_MASK      UINT16_C(0x007F) // V1已定义的bit0..6掩码；bit7..15为保留位，发送时必须为0。

// BLE 只读配置状态帧的 16 位标志。
#define BLE_CFG_TARGET_VALID      UINT16_C(0x0001)  // bit 0：app 已确定配置目标，目标字段有效
#define BLE_CFG_SAVED_VALID       UINT16_C(0x0002)  // bit 1：已有确认的持久化配置，保存值和序号有效
#define BLE_CFG_DEFAULT_TARGET    UINT16_C(0x0004)  // bit 2：当前采用默认目标，包含启动等待超时后的默认值
#define BLE_CFG_DIRTY             UINT16_C(0x0008)  // bit 3：当前 RAM 目标还有未确认保存的变更
#define BLE_CFG_COMMITTING        UINT16_C(0x0010)  // bit 4：配置 worker 正在执行一笔提交
#define BLE_CFG_SAVE_PENDING      UINT16_C(0x0020)  // bit 5：还有一批待保存请求，worker 尚未取走
#define BLE_CFG_UNAVAILABLE       UINT16_C(0x0040)  // bit 6：应用配置快照当前不可用
#define BLE_CFG_MOTION_TARGET_ON  UINT16_C(0x0080)  // bit 7：配置目标要求开启计步，仅目标有效时解读
#define BLE_CFG_MOTION_VALID      UINT16_C(0x0100)  // bit 8：已取得有效的运动服务实况
#define BLE_CFG_MOTION_RUNNING    UINT16_C(0x0200)  // bit 9：运动实况为 RUNNING，仅实况有效时解读
#define BLE_CFG_KNOWN_MASK        UINT16_C(0x03FF)  // bit 0～9 为已定义标志，发送时保留位 10～15 清零

/*
 * 分片解码结果。
 * 只有解码返回OK时，才能访问data及data_length。
 * data借用输入帧，不因保存此结构而延长输入缓冲的生命周期。
 */
typedef struct
{
    bool header_present;   // 固定8B片头已完整读取，可用于关联协议错误；不代表版本、请求ID或长度合法。
    uint8_t version;       // 输入帧中的协议版本原值，用于检查当前是否支持。
    uint8_t command;       // 输入帧中的命令原值，保留未知值以便关联并报告不支持的命令。
    uint16_t request_id;   // 客户端逻辑命令ID，同一命令各片共用；0为保留值，不能标识有效命令。
    uint16_t total_length; // 完整逻辑payload的总字节数，不含各片的8B片头。
    uint16_t offset;       // 本片数据在完整payload中的起始字节偏移，不是ATT写入偏移。
    const uint8_t *data;   // 指向输入帧片头之后的数据，只读借用，不能在输入缓冲失效后继续使用。
    size_t data_length;    // 本片有效数据的字节数，不含片头；V1成功解码时为1..12B。
} ble_protocol_fragment_t;

/*
 * 完整通知payload解码后的只读视图。
 * title/body均借用原payload，不拥有内存，也不保证以NUL结尾。
 * 异步投递前必须复制到接收方拥有的有界存储。
 */
typedef struct
{
    const uint8_t *title; // 标题UTF-8字节区起点，仅在原完整payload仍有效时使用。
    size_t title_length; // 标题有效字节数，不是字符数，不包含长度字段或NUL终止符。
    const uint8_t *body;  // 正文UTF-8字节区起点，生命周期与原完整payload一致。
    size_t body_length;  // 正文有效字节数，不是字符数，不包含长度字段或NUL终止符。
} ble_protocol_notice_view_t;

/*
 * 完整payload解码后的本地命令表示。
 * 只有解码成功后，才按command解释联合体对应成员。
 * 不是线协议布局，不能将此结构体直接作为字节帧发送。
 */
typedef struct
{
    uint8_t command; // 成功解码后的命令类型，决定payload中哪个成员有效。

    union
    {
        uint32_t utc_seconds;              // SET_UTC使用：Unix UTC秒的数值副本，不包含UTC+8显示偏移。
        ble_protocol_notice_view_t notice; // NOTICE使用：标题和正文的借用视图，仍依赖原完整payload的生命周期。
    } payload; // 联合体共用存储，同一时刻只解释当前command对应的成员。
} ble_protocol_command_t;

/* 编码输入值。线上布局见编码函数。 */
typedef struct
{
    uint16_t request_id;
    uint8_t command;
    ble_protocol_result_code_t code;
    uint32_t conn_epoch;
    uint32_t calendar_generation; // 仅校时成功时写入线上辅助字段
} ble_protocol_result_t;

typedef struct
{
    uint16_t flags;       // 由业务快照计算，编码器负责组合归一化
    uint32_t utc_seconds;
    uint64_t boot_steps;
    uint64_t today_steps; // 保留原值，编码时再压到V1的32位字段
} ble_protocol_status_t;

// BLE 配置状态编码使用的 RAM 结构，编码时按协议逐字段写入字节帧。
typedef struct
{
    uint16_t flags;                 // 配置状态标志，使用 BLE_CFG_* 位定义
    uint8_t cfg_phase;              // 配置服务阶段，例如加载中、就绪、只读或故障
    uint8_t load_reason;            // 配置加载结果，例如选中有效副本、采用默认值或进入只读
    uint8_t save_stage;             // 最近一次保存结果对应的提交阶段，例如写入、同步或读回
    uint8_t motion_apply_state;     // 当前计步目标的应用进度，例如等待、已应用或失败
    int32_t config_error;           // 配置启动或加载错误码，0 表示无对应错误
    int32_t save_error;             // 最近一次保存的错误码，0 表示无对应错误
    int32_t motion_error;           // 计步目标协调或应用错误码，0 表示无对应错误
    uint8_t target_brightness_pct;  // 当前手动亮度目标，单位为百分比，TARGET_VALID 置位时有效
    uint8_t saved_brightness_pct;   // 最近确认已保存的手动亮度，单位为百分比，SAVED_VALID 置位时有效
    uint32_t active_sequence;       // 已确认活动副本的磁盘序号，SAVED_VALID 置位时有效，0 可为合法回绕值
} ble_protocol_config_status_t;

ble_protocol_codec_result_t ble_protocol_decode_fragment(const uint8_t *frame, size_t frame_length,
                                                        ble_protocol_fragment_t *out);
ble_protocol_codec_result_t ble_protocol_decode_command( uint8_t version, uint8_t command,
                                                        const uint8_t *payload, size_t payload_length,
                                                        ble_protocol_command_t *out);
ble_protocol_codec_result_t ble_protocol_encode_result(const ble_protocol_result_t *value,
                                                        uint8_t *out, size_t out_capacity);
ble_protocol_codec_result_t ble_protocol_encode_status(const ble_protocol_status_t *value, uint8_t *out,
                                                        size_t out_capacity);
ble_protocol_codec_result_t ble_protocol_encode_config_status(const ble_protocol_config_status_t *value,
                                                        uint8_t *out, size_t capacity);

#endif
