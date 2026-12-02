#include "ble_port.h"

#include <rthw.h>
#include <string.h>

#include "ble_protocol.h"
#include "ble_task7_trace.h"
#include "bf0_ble_gap.h"
#include "bf0_sibles.h"
#include "bf0_ble_gatt.h"
#include "bf0_sibles_advertising.h"
// SDK的SERIAL_UUID_16_*宏依赖此序列化宏。
// 将16位UUID转换为低字节在前的两个字节，供静态属性表初始化。
#ifndef SERIAL_UUID_16
#define SERIAL_UUID_16(value) \
    { \
        (uint8_t)((uint16_t)(value) & 0x00FFU), \
        (uint8_t)(((uint16_t)(value) >> 8) & 0x00FFU) \
    }
#endif

#define WATCH_BLE_LOCAL_NAME       "SW52-T05"

/*
 * 项目私有测试UUID，不使用厂商示例服务UUID。
 *
 * 手机显示：
 * 服务：7e570001-7a25-4e33-9c52-001122334455
 * 特征：7e570002-7a25-4e33-9c52-001122334455
 *
 * 以下数组按SDK使用的字节顺序保存，手机发现时还需核对。
 */

// 项目自定义服务的128位UUID，共16字节。
// 按当前SDK要求的字节顺序保存，不能直接按数组顺序拼接手机显示的UUID字符串。
#define WATCH_BLE_SERVICE_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x01, 0x00, 0x57, 0x7E}

// 项目测试特征的128位UUID，用于标识该特征的业务类型。
// 与服务UUID区分；属性读取、写入最终通过对应的ATT句柄定位。
#define WATCH_BLE_PROBE_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x02, 0x00, 0x57, 0x7E}

// COMMAND：接收V1命令分片。
#define WATCH_BLE_COMMAND_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x03, 0x00, 0x57, 0x7E}

// RESULT：读取或订阅最近一条逻辑命令终态。
#define WATCH_BLE_RESULT_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x04, 0x00, 0x57, 0x7E}

// STATUS：读取或订阅时间与运动状态。
#define WATCH_BLE_STATUS_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x05, 0x00, 0x57, 0x7E}
// CONFIG_STATUS：读取或订阅配置状态。
#define WATCH_BLE_CONFIG_STATUS_UUID_BYTES \
    {0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0x52, 0x9C, \
     0x33, 0x4E, 0x25, 0x7A, 0x06, 0x00, 0x57, 0x7E}

// 项目属性表中的条目索引，必须与属性表的排列顺序一致。
// 这些值不是UUID，也不能直接当作注册后的实际ATT句柄使用。
enum
{
    WATCH_BLE_ATT_SERVICE = 0,        // 0：服务声明。
    WATCH_BLE_ATT_CHARACTERISTIC,     // 1：原探测特征声明。
    WATCH_BLE_ATT_VALUE,              // 2：原探测特征值。

    WATCH_BLE_ATT_COMMAND_CHAR,       // 3：命令特征声明。
    WATCH_BLE_ATT_COMMAND_VALUE,      // 4：命令特征值。

    WATCH_BLE_ATT_RESULT_CHAR,        // 5：结果特征声明。
    WATCH_BLE_ATT_RESULT_VALUE,       // 6：结果特征值。
    WATCH_BLE_ATT_RESULT_CCCD,        // 7：结果通知订阅配置。

    WATCH_BLE_ATT_STATUS_CHAR,        // 8：状态特征声明。
    WATCH_BLE_ATT_STATUS_VALUE,       // 9：状态特征值。
    WATCH_BLE_ATT_STATUS_CCCD,        // 10：状态通知订阅配置。

    WATCH_BLE_ATT_CONFIG_STATUS_CHAR,   // 11
    WATCH_BLE_ATT_CONFIG_STATUS_VALUE,  // 12
    WATCH_BLE_ATT_COUNT                 // 13
};

//定义一个静态结构体数组
static BLE_GATT_SERVICE_DEFINE_128(g_probe_att_db)
{
    BLE_GATT_SERVICE_DECLARE(
        WATCH_BLE_ATT_SERVICE,
        SERIAL_UUID_16_PRI_SERVICE,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_DECLARE(
        WATCH_BLE_ATT_CHARACTERISTIC,
        SERIAL_UUID_16_CHARACTERISTIC,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_VALUE_DECLARE(
        WATCH_BLE_ATT_VALUE,
        WATCH_BLE_PROBE_UUID_BYTES,
        BLE_GATT_PERM_READ_ENABLE |
        BLE_GATT_PERM_WRITE_REQ_ENABLE,
        BLE_GATT_VALUE_PERM_UUID_128 |
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        WATCH_BLE_PROBE_MAX_LEN),

    // COMMAND：只接收普通Write Request。
    BLE_GATT_CHAR_DECLARE(
        WATCH_BLE_ATT_COMMAND_CHAR,
        SERIAL_UUID_16_CHARACTERISTIC,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_VALUE_DECLARE(
        WATCH_BLE_ATT_COMMAND_VALUE,
        WATCH_BLE_COMMAND_UUID_BYTES,
        BLE_GATT_PERM_WRITE_REQ_ENABLE,
        BLE_GATT_VALUE_PERM_UUID_128 |
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        BLE_PROTOCOL_MAX_FRAME_BYTES),

    // RESULT：支持读取和通知。
    BLE_GATT_CHAR_DECLARE(
        WATCH_BLE_ATT_RESULT_CHAR,
        SERIAL_UUID_16_CHARACTERISTIC,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_VALUE_DECLARE(
        WATCH_BLE_ATT_RESULT_VALUE,
        WATCH_BLE_RESULT_UUID_BYTES,
        BLE_GATT_PERM_READ_ENABLE |
        BLE_GATT_PERM_NOTIFY_ENABLE,
        BLE_GATT_VALUE_PERM_UUID_128 |
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        BLE_PROTOCOL_RESULT_BYTES),

    BLE_GATT_DESCRIPTOR_DECLARE(
        WATCH_BLE_ATT_RESULT_CCCD,
        SERIAL_UUID_16_CLIENT_CHAR_CFG,
        BLE_GATT_PERM_READ_ENABLE |
        BLE_GATT_PERM_WRITE_REQ_ENABLE,
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        2),

    // STATUS：支持读取和通知，使用独立CCCD。
    BLE_GATT_CHAR_DECLARE(
        WATCH_BLE_ATT_STATUS_CHAR,
        SERIAL_UUID_16_CHARACTERISTIC,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_VALUE_DECLARE(
        WATCH_BLE_ATT_STATUS_VALUE,
        WATCH_BLE_STATUS_UUID_BYTES,
        BLE_GATT_PERM_READ_ENABLE |
        BLE_GATT_PERM_NOTIFY_ENABLE,
        BLE_GATT_VALUE_PERM_UUID_128 |
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        BLE_PROTOCOL_STATUS_BYTES),

    BLE_GATT_DESCRIPTOR_DECLARE(
        WATCH_BLE_ATT_STATUS_CCCD,
        SERIAL_UUID_16_CLIENT_CHAR_CFG,
        BLE_GATT_PERM_READ_ENABLE |
        BLE_GATT_PERM_WRITE_REQ_ENABLE,
        BLE_GATT_VALUE_PERM_RI_ENABLE,
        2),

    // CONFIG_STATUS：支持读取和通知，使用独立CCCD
    BLE_GATT_CHAR_DECLARE(
        WATCH_BLE_ATT_CONFIG_STATUS_CHAR,
        SERIAL_UUID_16_CHARACTERISTIC,
        BLE_GATT_PERM_READ_ENABLE),

    BLE_GATT_CHAR_VALUE_DECLARE(
        WATCH_BLE_ATT_CONFIG_STATUS_VALUE,
        WATCH_BLE_CONFIG_STATUS_UUID_BYTES,
        BLE_GATT_PERM_READ_ENABLE,
        BLE_GATT_VALUE_PERM_UUID_128 | BLE_GATT_VALUE_PERM_RI_ENABLE,
        BLE_PROTOCOL_CONFIG_STATUS_BYTES),
};

/*
 * 此宏同时生成广播上下文及SDK事件注册。
 * 不要再手工把所有SDK事件转发给同一广播上下文。
 */
SIBLES_ADVERTISING_CONTEXT_DECLAR(g_watch_advertising);

static uint8_t g_service_uuid[ATT_UUID_128_LEN] =WATCH_BLE_SERVICE_UUID_BYTES;
/*
 * 仅由当前SDK串行GET处理路径使用,worker不得读写此数组。
 * SDK在GET返回后，将其内容复制进自己的消息。
 */
static uint8_t g_gatt_read_scratch[BLE_PROTOCOL_MAX_FRAME_BYTES];
/*
 * 固定读取值：格式版本1、任务5、最大写入长度20、保留0。
 * 初始化后不修改；不是写入回显。
 */
static uint8_t g_probe_read_value[4] = {1U, 5U, 20U, 0U};

static sibles_hdl g_service_handle;
static watch_ble_port_diag_t g_port_diag;

// 记录本次启动是否已经认领广播准备流程。
// 即使准备失败，也不盲目重新初始化可能已部分使用的SDK上下文。
static uint8_t g_advertising_attempted;

//公开函数声明
rt_err_t ble_port_enable_once(watch_ble_error_t *error);        //向SDK发起一次BLE启用
rt_err_t ble_port_register_probe(watch_ble_error_t *error);     //READY后注册最小测试服务
rt_err_t ble_port_read_identity(uint8_t address[6],watch_ble_error_t *error);//读取并检查SDK/NVDS身份地址候选
rt_err_t ble_port_start_advertising(watch_ble_error_t *error);

/* 普通线程查询；只复制内部诊断，不访问SDK或等待worker。 */
rt_err_t ble_port_get_diag(watch_ble_port_diag_t *diag);
//向SDK提交一份RESULT或STATUS通知
int ble_port_notify(uint8_t conn_idx,watch_ble_gatt_value_t kind,uint8_t *data,uint16_t length);

// 项目覆盖SDK提供的弱钩子。
// 此设置影响本固件中使用这套helper的广播上下文。
uint8_t sibles_advertising_disc_mode_get(void);
/*
 * 简介：指定当前固件广播helper使用的发现模式。
 * 输入：无。
 * 返回值：GAPM_ADV_MODE_GEN_DISC，表示一般可发现模式。
 * 说明：覆盖SDK弱钩子，影响本固件使用该helper的广播上下文；
 *       不访问硬件、不分配资源、不执行等待。
 */
uint8_t sibles_advertising_disc_mode_get(void)
{
    return GAPM_ADV_MODE_GEN_DISC;
}
//私有函数声明
static int ble_port_event_cb(uint16_t event_id, uint8_t *data,
                             uint16_t len, uint32_t context);               //将项目关心的SDK事件转换为内部控制事件
static uint8_t ble_port_adv_cb(uint8_t event, void *context,void *data);    //接收SDK广播helper的启动和停止结果
static uint8_t *ble_port_get_cb(uint8_t conn_idx, uint8_t idx,uint16_t *len);//同步提供固定测试特征值
static uint8_t ble_port_set_cb(uint8_t conn_idx,sibles_set_cbk_t *para);    //适配并受理一次手机测试写入
static void ble_port_capture_context(watch_ble_callback_kind_t kind);       //记录SDK回调实际上下文
static uint8_t ble_port_set_cccd(uint8_t conn_idx,watch_ble_gatt_value_t kind,
                                const sibles_set_cbk_t *para);              //解析结果或状态的CCCD写入
/* 项目自己的事件回调，与SDK广播helper各自按职责注册。 */
BLE_EVENT_REGISTER(ble_port_event_cb, NULL);
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：向SDK发起一次BLE启用。
 * 输入：error不可为空，由调用者提供存储空间。
 * 返回值：
 *   RT_EOK      已调用SDK启用接口并返回，不代表已经READY；
 *   -RT_EINVAL  输出指针为空；
 *   -RT_EBUSY   本次启动已经认领过启用操作。
 * 调用位置：唯一BLE worker的启动流程。
 * 说明：先锁存防重入标志，再在临界区外调用SDK；
 *       不在超时后自行清标志重试。
 */
rt_err_t ble_port_enable_once(watch_ble_error_t *error)
{
    rt_base_t level;

    if (error == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 初始化本次调用结果。
    memset(error, 0, sizeof(*error));
    error->stage = WATCH_BLE_STAGE_STACK_ENABLE;
    error->project_error = RT_EOK;

    // sdk_code_valid保持0：该SDK接口没有返回状态码。
    level = rt_hw_interrupt_disable();

    if (g_port_diag.enable_issued != 0U)
    {
        g_port_diag.duplicate_enable_attempts++;

        rt_hw_interrupt_enable(level);

        error->project_error = -RT_EBUSY;
        return -RT_EBUSY;
    }

    /*
     * 预先认领本次启动的启用机会。
     * 防止调用SDK期间发生重入，导致重复启用。
     */
    g_port_diag.enable_issued = 1U;
    g_port_diag.last_api = WATCH_BLE_PORT_API_ENABLE;

    rt_hw_interrupt_enable(level);

    // SDK可能建立资源、触发后续异步流程，不能持有项目临界区。
    sifli_ble_enable();

    // 仅表示此处已经调用并返回，READY由事件路径确认。
    return RT_EOK;
}

/*
 * 简介：READY后注册最小测试服务，并绑定读写回调。
 * 输入：error不可为空。
 * 返回值：
 *   RT_EOK      取得非空句柄并完成回调绑定；
 *   -RT_EINVAL  输出指针为空；
 *   -RT_EBUSY   已有句柄，或此前注册调用已经返回；
 *   -RT_ERROR   SDK注册接口返回空句柄。
 * 调用位置：唯一worker，在READY之后、广播之前。
 * 说明：SDK注册可能等待，调用期间不得持有项目临界区。
 *       本函数不自动重试，不等待额外的项目注册响应事件。
 */
rt_err_t ble_port_register_probe(watch_ble_error_t *error)
{
    rt_base_t level;
    sibles_hdl handle;

    if (error == RT_NULL)
    {
        return -RT_EINVAL;
    }

    memset(error, 0, sizeof(*error));
    error->stage = WATCH_BLE_STAGE_SERVICE_REGISTER;
    error->project_error = RT_EOK;

    level = rt_hw_interrupt_disable();

    /*
     * 当前由唯一worker调用。
     * 防止已完成的一次注册调用被重复执行。
     * 外层还需要在进入本函数前设置registration_attempted。
     */
    if (g_service_handle != RT_NULL || g_port_diag.registration_returned != 0U)
    {
        rt_hw_interrupt_enable(level);

        error->project_error = -RT_EBUSY;
        return -RT_EBUSY;
    }

    g_port_diag.last_api = WATCH_BLE_PORT_API_REGISTER;

    rt_hw_interrupt_enable(level);

    /*
     * 此宏会声明局部变量svc，并填写全部注册参数。
     * 不要再提前声明一个同名svc。
     *
     * 属性表和服务UUID均来自文件内静态对象。
     * 本次不添加MULTI_LINK权限。
     */
    BLE_GATT_SERVICE_INIT_128(svc,
                            g_probe_att_db,
                            WATCH_BLE_ATT_COUNT,
                            BLE_GATT_SERVICE_PERM_NOAUTH |
                            BLE_GATT_SERVICE_PERM_UUID_128,
                            g_service_uuid);

    // 可能同步等待SDK内部注册响应，必须在临界区外调用。
    handle = sibles_register_svc_128(&svc);

    // 只表示SDK注册调用已经返回，空句柄也属于“已经返回”。
    level = rt_hw_interrupt_disable();

    g_port_diag.registration_returned = 1U;

    rt_hw_interrupt_enable(level);

    if (handle == RT_NULL)
    {
        /*
         * SDK没有通过该返回值提供具体原始失败码。
         * 不能猜测为内存不足、服务数量不足等原因。
         */
        error->project_error = -RT_ERROR;
        return -RT_ERROR;
    }

    // SDK接口返回void，不虚构“回调注册成功码”。
    sibles_register_cbk(handle, ble_port_get_cb,ble_port_set_cb);

    // 回调绑定后，保存项目使用的服务句柄。
    level = rt_hw_interrupt_disable();

    g_service_handle = handle;

    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/*
 * 简介：读取并检查SDK/NVDS身份地址候选。
 * 输入：address必须指向至少6字节输出空间；
 *       error不可为空。
 * 返回值：
 *   RT_EOK      SDK读取成功，且通过当前候选检查；
 *   -RT_EINVAL  参数非法，或地址属于不可接受的候选；
 *   -RT_ERROR   SDK读取失败。
 * 调用位置：worker的服务启动流程。
 * 说明：失败时不修改address；
 *       不生成地址，不主动写入NVDS，不宣称已验证唯一性或空口地址。
 */
rt_err_t ble_port_read_identity(uint8_t address[6], watch_ble_error_t *error)
{
    // 当前固定SDK中已经确认存在的默认占位值。
    // 全部按SDK原始字节顺序保存和比较。
    static const uint8_t default_addresses[][6] =
    {
        {0x08, 0x05, 0x02, 0x03, 0x05, 0xAB},
        {0x12, 0x34, 0x56, 0x78, 0xAB, 0xCD},
        {0x01, 0x23, 0x45, 0x67, 0x89, 0xAB}
    };

    bd_addr_t candidate = {0};
    rt_base_t level;
    rt_size_t index;
    uint8_t sdk_status;
    rt_bool_t all_zero = RT_TRUE;
    rt_bool_t all_ff = RT_TRUE;
    const char *reject_reason = RT_NULL;

    if (error == RT_NULL)
    {
        return -RT_EINVAL;
    }

    memset(error, 0, sizeof(*error));

    /*
     * 当前阶段枚举没有身份地址读取的专用阶段。
     * 不将其伪装成注册错误，具体调用位置由last_api标识。
     */
    error->stage = WATCH_BLE_STAGE_NONE;
    error->project_error = RT_EOK;

    if (address == RT_NULL)
    {
        error->project_error = -RT_EINVAL;
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    g_port_diag.last_api = WATCH_BLE_PORT_API_ADDRESS;

    rt_hw_interrupt_enable(level);

    // SDK内部读取NVDS，不得持有项目临界区。
    sdk_status = ble_get_public_address(&candidate);

    // 这里确实取得了SDK返回码，可以标记有效，包括成功码0。
    error->sdk_code_valid = 1U;
    error->sdk_code = sdk_status;

    if (sdk_status != HL_ERR_NO_ERROR)
    {
        error->project_error = -RT_ERROR;
        return -RT_ERROR;
    }

    // 检查明显无效的全0和全FF地址。
    for (index = 0U; index < sizeof(candidate.addr); index++)
    {
        if (candidate.addr[index] != 0x00U)
        {
            all_zero = RT_FALSE;
        }

        if (candidate.addr[index] != 0xFFU)
        {
            all_ff = RT_FALSE;
        }
    }

    if (all_zero != RT_FALSE)
    {
        reject_reason = "all_zero";
    }
    else if (all_ff != RT_FALSE)
    {
        reject_reason = "all_ff";
    }
    else
    {
        for (index = 0U;
             index < sizeof(default_addresses) / sizeof(default_addresses[0]);
             index++)
        {
            if (memcmp(candidate.addr, default_addresses[index], sizeof(candidate.addr)) == 0)
            {
                reject_reason = "sdk_default";
                break;
            }
        }
    }

    if (reject_reason != RT_NULL)
    {
        error->project_error = -RT_EINVAL;

        /*
         * 普通worker上下文中的一次有界诊断输出。
         * 明确标为原始字节顺序，不称为空口地址。
         */
        rt_kprintf( "[BLE][IDENTITY] reject=%s "
                    "raw[0..5]=%02X:%02X:%02X:%02X:%02X:%02X "
                    "source=SDK/NVDS\n",
                    reject_reason,
                    (unsigned int)candidate.addr[0],
                    (unsigned int)candidate.addr[1],
                    (unsigned int)candidate.addr[2],
                    (unsigned int)candidate.addr[3],
                    (unsigned int)candidate.addr[4],
                    (unsigned int)candidate.addr[5] );

        return -RT_EINVAL;
    }

    // 只有全部检查通过，才修改调用者的输出。
    memcpy(address, candidate.addr, sizeof(candidate.addr));

    return RT_EOK;
}

/*
 * 简介：准备最小广播内容，并提交首次启动请求。
 * 输入：error不可为空。
 * 返回值：
 *   RT_EOK      SDK helper已接受启动流程，不代表已经出屏或空口广播；
 *   -RT_EINVAL  参数或固定名称长度不符合要求；
 *   -RT_EBUSY   服务句柄尚不可用，或已经尝试过本流程；
 *   -RT_ENOMEM  项目临时内存分配失败；
 *   -RT_ERROR   SDK返回失败，或初始化后的数据检查失败。
 * 调用位置：worker在READY、服务注册和身份核对之后。
 * 说明：不在临界区调用SDK；
 *       临时输入由本函数释放，helper内部数据由SDK继续持有。
 */
rt_err_t ble_port_start_advertising(watch_ble_error_t *error)
{
    sibles_advertising_para_t para = {0};
    sibles_adv_type_name_t *name = RT_NULL;
    sibles_adv_type_srv_uuid_t *uuid = RT_NULL;
    ble_gap_dev_name_t *dev_name = RT_NULL;

    const rt_size_t name_len = sizeof(WATCH_BLE_LOCAL_NAME) - 1U;
    const rt_size_t name_bytes = sizeof(sibles_adv_type_name_t) + name_len + 1U;
    const rt_size_t uuid_bytes = sizeof(sibles_adv_type_srv_uuid_t) + sizeof(sibles_adv_uuid_t);
    const rt_size_t dev_name_bytes = sizeof(ble_gap_dev_name_t) + name_len + 1U;

    rt_base_t level;
    rt_err_t result = -RT_ERROR;
    uint8_t sdk_status;

    if (error == RT_NULL)
    {
        return -RT_EINVAL;
    }

    memset(error, 0, sizeof(*error));
    error->stage = WATCH_BLE_STAGE_ADV_INIT;
    error->project_error = RT_EOK;

    /*
     * 当前使用Legacy广播。
     * Scan Response最多31字节，完整名称AD还需要2字节头部。
     * name_len按字节计算，不包含字符串终止符。
     */
    if (name_len == 0U || name_len > 29U)
    {
        error->project_error = -RT_EINVAL;
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();

    if (g_service_handle == RT_NULL || g_advertising_attempted != 0U)
    {
        rt_hw_interrupt_enable(level);

        error->project_error = -RT_EBUSY;
        return -RT_EBUSY;
    }

    // 在任何可能触发SDK处理的操作之前，先认领本次准备流程。
    g_advertising_attempted = 1U;

    rt_hw_interrupt_enable(level);

    /*
     * 三个对象均是本函数拥有的临时输入。
     * 多预留的终止符只方便内存检查，不计入广播名称长度。
     */
    name = rt_malloc(name_bytes);
    uuid = rt_malloc(uuid_bytes);
    dev_name = rt_malloc(dev_name_bytes);

    if (name == RT_NULL || uuid == RT_NULL || dev_name == RT_NULL)
    {
        error->project_error = -RT_ENOMEM;
        result = -RT_ENOMEM;
        goto out;
    }

    memset(name, 0, name_bytes);
    memset(uuid, 0, uuid_bytes);
    memset(dev_name, 0, dev_name_bytes);

    // GAP设备名称输入。
    dev_name->len = (uint16_t)name_len;
    memcpy(dev_name->name, WATCH_BLE_LOCAL_NAME, name_len);

    // Scan Response中的完整名称。
    name->name_len = (uint8_t)name_len;
    memcpy(name->name, WATCH_BLE_LOCAL_NAME, name_len);

    // 主广播中的一个128位服务UUID。
    uuid->count = 1U;
    uuid->uuid_list[0].uuid_len = ATT_UUID_128_LEN;
    memcpy(uuid->uuid_list[0].uuid.uuid_128, g_service_uuid, ATT_UUID_128_LEN);

    level = rt_hw_interrupt_disable();

    g_port_diag.last_api = WATCH_BLE_PORT_API_NAME;

    rt_hw_interrupt_enable(level);

    // SDK在调用过程中复制名称内容，不长期保存dev_name指针。
    sdk_status = ble_gap_set_dev_name(dev_name);

    error->sdk_code_valid = 1U;
    error->sdk_code = sdk_status;

    if (sdk_status != HL_ERR_NO_ERROR)
    {
        error->project_error = -RT_ERROR;
        goto out;
    }

    // 使用SDK配置所决定的Public或Private Static地址。
    para.own_addr_type = GAPM_STATIC_ADDR;

    para.config.adv_mode = SIBLES_ADV_CONNECT_MODE;
    para.config.mode_config.conn_config.duration = 0U;
    para.config.mode_config.conn_config.interval = 400U;

    // 0x7F是SDK/协议使用的选择标记，不是127dBm。
    para.config.max_tx_pwr = 0x7F;
    para.config.is_auto_restart = 1U;
    para.config.white_list_enable = 0U;
    para.config.is_rsp_data_duplicate = 0U;

    para.adv_data.completed_uuid = uuid;
    para.rsp_data.completed_name = name;
    para.evt_handler = ble_port_adv_cb;

    level = rt_hw_interrupt_disable();

    g_port_diag.last_api = WATCH_BLE_PORT_API_ADV_INIT;

    rt_hw_interrupt_enable(level);

    // g_watch_advertising已经是指针，不能再写&g_watch_advertising。
    sdk_status = sibles_advertising_init(g_watch_advertising, &para);

    error->sdk_code_valid = 1U;
    error->sdk_code = sdk_status;

    if (sdk_status != SIBLES_ADV_NO_ERR)
    {
        error->project_error = -RT_ERROR;
        goto out;
    }

    /*
     * 当前SDK初始化路径没有完整透传所有组合函数的失败结果。
     * 对本固定方案检查必要数据是否存在、长度是否符合预期。
     *
     * 服务UUID AD：1字节长度 + 1字节类型 + 16字节UUID。
     * 完整名称AD：1字节长度 + 1字节类型 + 名称字节。
     */
    if (g_watch_advertising->adv_data == RT_NULL ||
        g_watch_advertising->scan_rsp_data == RT_NULL ||
        g_watch_advertising->adv_data->length != (ATT_UUID_128_LEN + 2U) ||
        g_watch_advertising->scan_rsp_data->length != (name_len + 2U))
    {
        error->project_error = -RT_ERROR;

        rt_kprintf( "[BLE][ADV] init returned OK, "
                    "but composed data is missing or unexpected\n");

        goto out;
    }

    level = rt_hw_interrupt_disable();

    g_port_diag.adv_initialized = 1U;
    g_port_diag.last_api = WATCH_BLE_PORT_API_ADV_START;

    rt_hw_interrupt_enable(level);

    error->stage = WATCH_BLE_STAGE_ADV_START;

    sdk_status = sibles_advertising_start(g_watch_advertising);

    error->sdk_code_valid = 1U;
    error->sdk_code = sdk_status;

    if (sdk_status != SIBLES_ADV_NO_ERR)
    {
        error->project_error = -RT_ERROR;
        goto out;
    }

    // 只表示helper启动调用被接受，实际结果由广播回调确认。
    error->project_error = RT_EOK;
    result = RT_EOK;

out:
    /*
     * 只释放本函数拥有的临时输入。
     * 不释放g_watch_advertising及其内部adv_data等对象。
     */
    if (dev_name != RT_NULL)
    {
        rt_free(dev_name);
    }

    if (uuid != RT_NULL)
    {
        rt_free(uuid);
    }

    if (name != RT_NULL)
    {
        rt_free(name);
    }

    return result;
}

/*
 * 简介：复制适配层诊断。
 * 输入：diag不可为空，由调用者提供存储空间。
 * 返回值：成功RT_EOK；空指针-RT_EINVAL。
 * 说明：普通线程查询，短临界区整体复制，不等待SDK。
 */
rt_err_t ble_port_get_diag(watch_ble_port_diag_t *diag)
{
    rt_base_t level;

    if (diag == RT_NULL)
    {
        return -RT_EINVAL;
    }

    // 防止复制期间，回调同时修改诊断字段。
    level = rt_hw_interrupt_disable();

    *diag = g_port_diag;

    // 恢复进入临界区之前的中断状态。
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/*
 * 简介：将RESULT或STATUS帧提交给SDK通知接口。
 * 输入：kind只能是RESULT或STATUS，长度必须符合目标固定值。
 * 返回值：正长度表示SDK接纳，0表示无TX额度，负值表示拒绝。
 * 说明：仅worker调用，不得持有项目临界区。
 *       本函数不判断手机是否已经收到数据。
 */
int ble_port_notify(uint8_t conn_idx,watch_ble_gatt_value_t kind,uint8_t *data,uint16_t length)
{
    sibles_value_t value = {0};
    uint8_t attribute_idx;
    uint16_t expected_length;

    if (data == RT_NULL ||
        conn_idx == WATCH_BLE_INVALID_CONN_IDX)
    {
        return -RT_EINVAL;
    }

    switch (kind)
    {
        case WATCH_BLE_GATT_RESULT:
            attribute_idx = WATCH_BLE_ATT_RESULT_VALUE;
            expected_length = BLE_PROTOCOL_RESULT_BYTES;
            break;

        case WATCH_BLE_GATT_STATUS:
            attribute_idx = WATCH_BLE_ATT_STATUS_VALUE;
            expected_length = BLE_PROTOCOL_STATUS_BYTES;
            break;

        default:
            // CCCD不能作为通知载荷目标。
            return -RT_EINVAL;
    }

    if (length != expected_length)
    {
        return -RT_EINVAL;
    }

    if (g_service_handle == RT_NULL)
    {
        return -RT_EBUSY;
    }

    /*
     * idx是服务内属性表索引；
     * hdl是SDK返回的服务句柄。
     * SDK内部负责组合出实际ATT属性句柄。
     */
    value.hdl = g_service_handle;
    value.idx = attribute_idx;
    value.len = length;
    value.value = data;

    /*
     * 当前SDK在调用链中复制载荷到自己的消息。
     * 返回后，调用者可以复用本次发送缓冲。
     */
    return sibles_write_value(conn_idx, &value);
}
/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：将项目关心的SDK事件转换为内部控制事件。
 * 输入：data仅在本次回调期间有效；
 *       len为SDK提供的载荷长度；context本任务不使用。
 * 返回值：按当前SDK示例约定返回0。
 * 调用位置：由SDK事件分发机制调用。
 * 说明：只校验、复制和投递，不注册服务，不等待worker。
 */
static int ble_port_event_cb(uint16_t event_id, uint8_t *data, uint16_t len, uint32_t context)
{
    rt_tick_t start = rt_tick_get();
    watch_ble_control_event_t event = {0};
    rt_bool_t submit = RT_FALSE;
    rt_bool_t malformed = RT_FALSE;
    rt_base_t level;

    (void)context;

    // 记录本次回调实际执行上下文。
    ble_port_capture_context(WATCH_BLE_CALLBACK_EVENT);

    // 记录适配层收到事件的单调时间，不是空口发生时间。
    event.tick = start;

    switch (event_id)
    {
    case BLE_POWER_ON_IND:
        /*
         * 当前SDK发布形式为NULL、0。
         * 此事件不依赖载荷内容，不能要求data非空。
         */
        event.kind = WATCH_BLE_CTRL_READY;
        submit = RT_TRUE;
        break;

    case BLE_GAP_CONNECTED_IND:
    {
        ble_gap_connect_ind_t ind;

        if (data == RT_NULL || len < sizeof(ind))
        {
            malformed = RT_TRUE;
            break;
        }

        // 复制到对齐的局部结构，再读取字段。
        memcpy(&ind, data, sizeof(ind));

        event.kind = WATCH_BLE_CTRL_CONNECTED;
        event.conn_idx = ind.conn_idx;
        event.interval = ind.con_interval;
        event.latency = ind.con_latency;
        event.supervision = ind.sup_to;
        event.peer_addr_type = ind.peer_addr_type;

        memcpy(event.peer_addr, ind.peer_addr.addr, sizeof(event.peer_addr));

        event.role = ind.role;
#ifdef RT_USING_FINSH
        watch_ble_trace_event_t gap_up =
        {
            .kind = WATCH_T7_GAP_UP,
            .conn_idx = ind.conn_idx,
            .value = ind.con_interval,
            .aux = ind.role,
            .address_type = ind.peer_addr_type
        };
        memcpy(gap_up.address, ind.peer_addr.addr, sizeof(gap_up.address));
        (void)ble_task7_trace_emit(gap_up);
#endif
        submit = RT_TRUE;
        break;
    }

    case BLE_GAP_DISCONNECTED_IND:
    {
        ble_gap_disconnected_ind_t ind;

        if (data == RT_NULL || len < sizeof(ind))
        {
            malformed = RT_TRUE;
            break;
        }

        memcpy(&ind, data, sizeof(ind));

        event.kind = WATCH_BLE_CTRL_DISCONNECTED;
        event.conn_idx = ind.conn_idx;
        event.reason = ind.reason;
#ifdef RT_USING_FINSH
        (void)ble_task7_trace_emit((watch_ble_trace_event_t){
            .kind = WATCH_T7_GAP_DOWN, .conn_idx = ind.conn_idx, .value = ind.reason
        });
#endif
        submit = RT_TRUE;
        break;
    }

#ifdef RT_USING_FINSH
    case SIBLES_REMOTE_CONNECTED_IND:
    {
        sibles_remote_connected_ind_t ind;
        if (data != RT_NULL && len >= sizeof(ind))
        {
            memcpy(&ind, data, sizeof(ind));
            (void)ble_task7_trace_emit((watch_ble_trace_event_t){
                .kind = WATCH_T7_SIBLES_UP, .conn_idx = ind.conn_idx
            });
        }
        break;
    }
    case SIBLES_WRITE_VALUE_RSP:
    {
        sibles_write_value_rsp_t rsp;
        if (data != RT_NULL && len >= sizeof(rsp))
        {
            memcpy(&rsp, data, sizeof(rsp));
            /* 公开事件只有索引和结果，诊断保留未知的请求身份和代际。 */
            (void)ble_task7_trace_emit((watch_ble_trace_event_t){
                .kind = WATCH_T7_TX_RESPONSE, .conn_idx = rsp.conn_idx, .value = rsp.result
            });
        }
        break;
    }
#endif

    case SIBLES_MTU_EXCHANGE_IND:
    {
        sibles_mtu_exchange_ind_t ind;

        if (data == RT_NULL || len < sizeof(ind))
        {
            malformed = RT_TRUE;
            break;
        }

        memcpy(&ind, data, sizeof(ind));

        event.kind = WATCH_BLE_CTRL_MTU;
        event.conn_idx = ind.conn_idx;
        event.mtu = ind.mtu;
        submit = RT_TRUE;
        break;
    }

    case BLE_GAP_UPDATE_CONN_PARAM_IND:
    {
        ble_gap_update_conn_param_ind_t ind;

        if (data == RT_NULL || len < sizeof(ind))
        {
            malformed = RT_TRUE;
            break;
        }

        memcpy(&ind, data, sizeof(ind));

        event.kind = WATCH_BLE_CTRL_CONN_PARAM;
        event.conn_idx = ind.conn_idx;

        // 保留SDK原始单位，不在适配回调中换算。
        event.interval = ind.con_interval;
        event.latency = ind.con_latency;
        event.supervision = ind.sup_to;

        submit = RT_TRUE;
        break;
    }

    default:
        // SDK还会发布其他事件；本模块不关心的事件正常忽略。
        break;
    }

    if (malformed != RT_FALSE)
    {
        // 仅统计已识别、但载荷无效的事件。
        level = rt_hw_interrupt_disable();

        g_port_diag.malformed_events++;

        rt_hw_interrupt_enable(level);

        /*
         * 转为项目FAULT。
         * 当前阶段枚举没有专门的控制事件校验阶段，因此使用NONE。
         * 这是项目检查失败，不是SDK返回了某个错误状态。
         */
        event.kind = WATCH_BLE_CTRL_FAULT;
        event.error.stage = WATCH_BLE_STAGE_NONE;
        event.error.project_error = -RT_EINVAL;
        event.error.sdk_code_valid = 0U;
        event.error.sdk_code = 0U;

        submit = RT_TRUE;
    }

    if (submit != RT_FALSE)
    {
        /*
         * 此时没有持有port临界区。
         * 服务内部复制并保存事实，再唤醒worker。
         */
        ble_service_note_control(&event);
    }

    // 成功、无关事件和非法载荷路径，都统一经过耗时统计。
    ble_service_note_callback(WATCH_BLE_CALLBACK_EVENT, start);

    return 0;
}

/*
 * 简介：转换广播helper报告的启动和停止结果。
 * 输入：event为helper事件类型；
 *       context为helper上下文，本任务不使用；
 *       data仅在回调期间有效，结构由event决定。
 * 返回值：按当前SDK示例约定返回0。
 * 调用位置：由SDK广播helper调用。
 * 说明：不重复启动广播，不保存输入指针；
 *       本接口没有len参数，不能验证载荷实际长度。
 */
static uint8_t ble_port_adv_cb(uint8_t event, void *context, void *data)
{
    rt_tick_t start = rt_tick_get();
    watch_ble_control_event_t control = {0};
    watch_ble_stage_t malformed_stage = WATCH_BLE_STAGE_NONE;
    rt_bool_t submit = RT_FALSE;
    rt_bool_t malformed = RT_FALSE;
    rt_base_t level;

    (void)context;

    // 记录广播结果回调实际运行的上下文。
    ble_port_capture_context(WATCH_BLE_CALLBACK_ADV);

    control.tick = start;

    switch (event)
    {
        case SIBLES_ADV_EVT_ADV_STARTED:
        {
            // SDK类型名称确实为startted，保持与头文件一致。
            sibles_adv_evt_startted_t ind;

            if (data == RT_NULL)
            {
                malformed = RT_TRUE;
                malformed_stage = WATCH_BLE_STAGE_ADV_START;
                break;
            }

            /*
            * 没有len参数，只能依赖SDK helper的事件结构契约。
            * memcpy解决局部对齐和数据复制，不代表已检查输入长度。
            */
            memcpy(&ind, data, sizeof(ind));

            control.kind = WATCH_BLE_CTRL_ADV_STARTED;
            control.status = ind.status;

            // 成功和失败都要提交，由服务解释原始SDK状态。
            submit = RT_TRUE;
            break;
        }

        case SIBLES_ADV_EVT_ADV_STOPPED:
        {
            sibles_adv_evt_stopped_t ind;

            if (data == RT_NULL)
            {
                malformed = RT_TRUE;

                // 当前枚举没有广播停止处理的专用阶段。
                malformed_stage = WATCH_BLE_STAGE_NONE;
                break;
            }

            memcpy(&ind, data, sizeof(ind));

            control.kind = WATCH_BLE_CTRL_ADV_STOPPED;
            control.reason = ind.reason;

            submit = RT_TRUE;
            break;
        }

        default:
            /*
            * 当前最小广播方案不处理其他helper事件。
            * 后续若启用定向广播、白名单等功能，需要补充对应处理。
            */
            break;
    }

    if (malformed != RT_FALSE)
    {
        // 统计已识别事件的空载荷异常。
        level = rt_hw_interrupt_disable();

        g_port_diag.malformed_events++;

        rt_hw_interrupt_enable(level);

        /*
         * 这是项目适配层发现的参数异常，
         * 不是SDK报告了一个广播失败状态。
         */
        control.kind = WATCH_BLE_CTRL_FAULT;
        control.error.stage = malformed_stage;
        control.error.project_error = -RT_EINVAL;
        control.error.sdk_code_valid = 0U;
        control.error.sdk_code = 0U;

        submit = RT_TRUE;
    }

    if (submit != RT_FALSE)
    {
        // 不持有port临界区，由服务复制并保存控制事实。
        ble_service_note_control(&control);
    }

    // 所有路径统一记录一次广播回调耗时。
    ble_service_note_callback(WATCH_BLE_CALLBACK_ADV, start);

    return 0U;
}

/*
 * 简介：解析结果或状态的CCCD写入。
 * 输入：kind必须对应某个CCCD，para只在本调用期间借用。
 * 返回值：SDK ATT状态。
 * 说明：不等待worker，不直接发送通知，不进入命令RX队列。
 */
static uint8_t ble_port_set_cccd(uint8_t conn_idx, watch_ble_gatt_value_t kind, const sibles_set_cbk_t *para)
{
    uint16_t config;
    rt_err_t result;

    if (para == RT_NULL)
    {
        return SIBLES_ATT_ERR_INVALID_PDU;
    }

    if (kind != WATCH_BLE_GATT_RESULT_CCCD && kind != WATCH_BLE_GATT_STATUS_CCCD)
    {
        return SIBLES_ATT_ERR_UNLIKELY_ERR;
    }

    // 先检查偏移，再检查长度和指针，之后才能读取value。
    if (para->offset != 0U)
    {
        return SIBLES_ATT_ERR_INVALID_OFFSET;
    }

    if (para->len != 2U)
    {
        return SIBLES_ATT_ERR_INVALID_ATTRIBUTE_VAL_LEN;
    }

    if (para->value == RT_NULL)
    {
        return SIBLES_ATT_ERR_INVALID_PDU;
    }

    // 按小端读取，不把SDK缓冲直接强转为uint16_t指针。
    config = (uint16_t)((uint16_t)para->value[0] | ((uint16_t)para->value[1] << 8));

    /*
     * 只支持：
     * 0x0000：关闭通知；
     * 0x0001：开启通知。
     *
     * 本项目未提供Indicate，拒绝0x0002及其他组合。
     */
    if (config != 0x0000U && config != 0x0001U)
    {
        return SIBLES_ATT_ERR_REQUEST_NOT_SUPPORTED;
    }

    result = ble_service_set_subscription(conn_idx, kind, config == 0x0001U);

    switch (result)
    {
        case RT_EOK:
            return SIBLES_ATT_ERR_NO_ERROR;

        case -RT_EINVAL:
            // 合法配置却被内部接口判为参数错误，不能直接返回RT数值。
            return SIBLES_ATT_ERR_UNLIKELY_ERR;

        case -RT_EFULL:
            return SIBLES_ATT_ERR_INSUFF_RESOURCE;

        case -RT_EBUSY:
        default:
            return SIBLES_ATT_ERR_UNLIKELY_ERR;
    }
}

/*
 * 简介：同步提供固定测试特征值。
 * 输入：conn_idx为SDK连接索引，本任务不使用；
 *       idx为服务内属性索引；
 *       len为输出长度指针。
 * 返回值：目标属性且len有效时返回静态数组；
 *         否则返回RT_NULL。
 * 调用位置：服务绑定后，由SDK读取处理路径调用。
 * 说明：不等待worker，不分配内存，不返回局部数组地址。
 */
static uint8_t *ble_port_get_cb(uint8_t conn_idx, uint8_t idx, uint16_t *len)
{
    rt_tick_t start = rt_tick_get();
    uint8_t *value = RT_NULL;

    watch_ble_gatt_value_t kind;
    uint16_t expected_length;
    uint16_t copied_length;

    ble_port_capture_context(WATCH_BLE_CALLBACK_GET);

    if (len == RT_NULL)
    {
        goto done;
    }

    *len = 0U;

    switch (idx)
    {
        case WATCH_BLE_ATT_VALUE:
            // 原任务05固定探测值保持不变。
            value = g_probe_read_value;
            *len = (uint16_t)sizeof(g_probe_read_value);
            goto done;

        case WATCH_BLE_ATT_RESULT_VALUE:
            kind = WATCH_BLE_GATT_RESULT;
            expected_length = BLE_PROTOCOL_RESULT_BYTES;
            break;

        case WATCH_BLE_ATT_STATUS_VALUE:
            kind = WATCH_BLE_GATT_STATUS;
            expected_length = BLE_PROTOCOL_STATUS_BYTES;
            break;

        case WATCH_BLE_ATT_RESULT_CCCD:
            kind = WATCH_BLE_GATT_RESULT_CCCD;
            expected_length = 2U;
            break;

        case WATCH_BLE_ATT_STATUS_CCCD:
            kind = WATCH_BLE_GATT_STATUS_CCCD;
            expected_length = 2U;
            break;

        case WATCH_BLE_ATT_CONFIG_STATUS_VALUE:
            kind = WATCH_BLE_GATT_CONFIG_STATUS;
            expected_length = BLE_PROTOCOL_CONFIG_STATUS_BYTES;
            break;
        default:
            // COMMAND值不可读，其他声明属性由SDK正常属性流程处理。
            goto done;
    }

    copied_length = ble_service_copy_gatt_value(conn_idx,kind,g_gatt_read_scratch,
                                                sizeof(g_gatt_read_scratch));

    /*
     * 不接受错误长度，避免返回半帧或旧暂存区内容。
     * 正常服务接口应严格返回目标固定长度。
     */
    if (copied_length == expected_length)
    {
        value = g_gatt_read_scratch;
        *len = copied_length;
    }

done:
    ble_service_note_callback(WATCH_BLE_CALLBACK_GET,start);

    return value;
}

/*
 * 简介：分流CCCD配置、探测写入和V1命令分片。
 * 输入：para及value只在SDK回调期间借用。
 * 返回值：SDK ATT状态。
 * 说明：普通写入成功只表示复制入队，不表示逻辑命令完成。
 *       CCCD走订阅接口，不增加命令RX的write_calls。
 */
static uint8_t ble_port_set_cb(uint8_t conn_idx,sibles_set_cbk_t *para)
{
    rt_tick_t start = rt_tick_get();
    watch_ble_write_input_t input = {0};
    uint32_t request_id = 0U;
    rt_err_t result;

    uint16_t max_length = WATCH_BLE_PROBE_MAX_LEN;
    uint8_t invalid_status = SIBLES_ATT_ERR_INVALID_PDU;
    uint8_t att_status = SIBLES_ATT_ERR_UNLIKELY_ERR;

    ble_port_capture_context(WATCH_BLE_CALLBACK_SET);
 /*
     * CCCD先分流，不进入命令队列。
     * 统一到done登记一次SET耗时。
     */
    if (para != RT_NULL)
    {
        if (para->idx == WATCH_BLE_ATT_RESULT_CCCD)
        {
            att_status = ble_port_set_cccd(conn_idx,
                        WATCH_BLE_GATT_RESULT_CCCD,
                        para);

            goto done;
        }

        if (para->idx == WATCH_BLE_ATT_STATUS_CCCD)
        {
            att_status = ble_port_set_cccd(conn_idx,
                        WATCH_BLE_GATT_STATUS_CCCD,
                        para);

            goto done;
        }
    }

    if (para == RT_NULL)
    {
        // 无法识别目标，沿用原统一非法输入计数路径。
        /*
         * 仍然进入统一受理接口：
         * 增加一次write_calls，并归入invalid拒绝。
         */
        result = ble_service_receive_write(RT_NULL, &request_id);
    }
    else
    {
        // 只整理临时视图，不在这里长期保存SDK指针。
        input.conn_idx = conn_idx;

        switch (para->idx)
        {
            case WATCH_BLE_ATT_VALUE:
                input.target = WATCH_BLE_WRITE_TARGET_PROBE;
                max_length = WATCH_BLE_PROBE_MAX_LEN;
                break;

            case WATCH_BLE_ATT_COMMAND_VALUE:
                input.target = WATCH_BLE_WRITE_TARGET_COMMAND;
                max_length = BLE_PROTOCOL_MAX_FRAME_BYTES;
                break;

            default:
                input.target = WATCH_BLE_WRITE_TARGET_INVALID;
                break;
        }

        input.attribute_valid =(input.target != WATCH_BLE_WRITE_TARGET_INVALID) ? 1U : 0U;

        input.offset = para->offset;
        input.length = para->len;
        input.data = para->value;

        /*
         * 保存具体非法原因，但不提前返回。
         * 实际受理与拒绝计数仍统一由service完成。
         */
        if (para->idx >= WATCH_BLE_ATT_COUNT)
        {
            invalid_status = SIBLES_ATT_ERR_INVALID_HANDLE;
        }
        else if (input.attribute_valid == 0U)
        {
            invalid_status = SIBLES_ATT_ERR_WRITE_NOT_PERMITTED;
        }
        else if (input.offset != 0U)
        {
            invalid_status = SIBLES_ATT_ERR_INVALID_OFFSET;
        }
        else if (input.length == 0U ||
            input.length > max_length ||
            (input.target == WATCH_BLE_WRITE_TARGET_COMMAND &&
            input.length <= BLE_PROTOCOL_FRAGMENT_HEADER_BYTES))
        {
            invalid_status = SIBLES_ATT_ERR_INVALID_ATTRIBUTE_VAL_LEN;
        }
        else if (input.data == RT_NULL)
        {
            invalid_status = SIBLES_ATT_ERR_INVALID_PDU;
        }

        /*
         * service会再次校验，并在成功时完成数据复制和入队。
         * 返回后，input.data不再由项目保留。
         */
        result = ble_service_receive_write(&input,&request_id);
    }

    // 按含义转换错误，不按数值强转。
    switch (result)
    {
    case RT_EOK:
        att_status = SIBLES_ATT_ERR_NO_ERROR;
        break;

    case -RT_EINVAL:
        att_status = invalid_status;
        break;

    case -RT_EFULL:
        att_status = SIBLES_ATT_ERR_INSUFF_RESOURCE;
        break;

    case -RT_EBUSY:
        att_status = SIBLES_ATT_ERR_UNLIKELY_ERR;
        break;

    default:
        // 其他项目内部错误，不能伪装成SDK原始状态。
        att_status = SIBLES_ATT_ERR_UNLIKELY_ERR;
        break;
    }

done:
    // CCCD与普通写入均统计一次SET软件耗时。
    ble_service_note_callback(WATCH_BLE_CALLBACK_SET, start);

    return att_status;
}

/*
 * 简介：记录SDK回调实际上下文。
 * 输入：kind必须是有效回调类别。
 * 返回值：无；非法kind直接忽略。
 * 说明：每类保存最近一次上下文，不保存完整历史。
 *       ISR中不读取被打断线程的名称。
 */
static void ble_port_capture_context(watch_ble_callback_kind_t kind)
{
    watch_ble_callback_context_t sample = {0};
    rt_thread_t thread;
    rt_base_t level;
    rt_size_t i;

    // 转为无符号后比较，也能拒绝被错误传入的负枚举值。
    if ((rt_uint32_t)kind >= (rt_uint32_t)WATCH_BLE_CALLBACK_COUNT)
    {
        return;
    }

    sample.seen = 1U;

    if (rt_interrupt_get_nest() != 0U)
    {
        // 当前处于ISR。
        // 不调用rt_thread_self()来推断回调线程。
        sample.in_isr = 1U;

        // sample已清零，thread_name保持空字符串。
    }
    else
    {
        sample.in_isr = 0U;
        thread = rt_thread_self();

        if (thread != RT_NULL)
        {
            // SDK中的线程名数组长度为RT_NAME_MAX。
            // 最多读取这些字节，不假定源数组一定有NUL终止符。
            for (i = 0; i < RT_NAME_MAX; i++)
            {
                if (thread->name[i] == '\0')
                {
                    break;
                }

                sample.thread_name[i] = thread->name[i];
            }
        }

        // 目标数组额外预留了一个字节，确保始终以NUL结尾。
        sample.thread_name[RT_NAME_MAX] = '\0';
    }

    // 采集完成后，再用短临界区一次提交整条记录。
    level = rt_hw_interrupt_disable();

    g_port_diag.callback[kind] = sample;

    rt_hw_interrupt_enable(level);
}
