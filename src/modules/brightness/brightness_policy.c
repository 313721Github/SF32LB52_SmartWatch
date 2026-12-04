#include "brightness_policy.h"

#include <stddef.h>

// 各档位和回退目标，单位为亮度百分比。
#define BRIGHTNESS_FALLBACK_PCT       50U      // 自动模式等待或失效时使用的安全亮度
#define BRIGHTNESS_DARK_PCT           20U      // 自动暗档目标
#define BRIGHTNESS_MIDDLE_PCT         50U      // 自动中档目标
#define BRIGHTNESS_BRIGHT_PCT         80U      // 自动亮档目标

// 档位滞回阈值，比较对象为滤波后的照度，单位为 mlux。
#define BRIGHTNESS_DARK_ENTER_MLUX    25000U   // 照度 <= 此值时进入暗档
#define BRIGHTNESS_DARK_EXIT_MLUX     40000U   // 暗档照度 >= 此值时允许升档
#define BRIGHTNESS_BRIGHT_ENTER_MLUX  500000U  // 照度 >= 此值时进入亮档
#define BRIGHTNESS_BRIGHT_EXIT_MLUX   350000U  // 亮档照度 <= 此值时允许降档

// 样本有效期、预热和亮度发布参数。
#define BRIGHTNESS_STALE_MS           1000U    // 样本年龄 >= 此值时判定为过期
#define BRIGHTNESS_WARMUP_MAX_GAP_MS  450U     // 预热期间相邻有效新样本允许的最大采样间隔
#define BRIGHTNESS_PUBLISH_PERIOD_MS  300U     // 两次亮度目标数值变化之间的最短间隔
#define BRIGHTNESS_AUTO_STEP_PCT      10U      // 自动跟踪时，每次更新最多变化的百分点
#define BRIGHTNESS_OVERRIDE_MS        30000U   // 临时手动覆盖的持续时间，单位 ms
#define BRIGHTNESS_ALS_CONFIG_VERSION 1U       // 自动策略接受的 ALS 采样配置版本

// 本轮观察到的 ALS 样本序号与上次已记录序号的关系。
typedef enum
{
    BRIGHTNESS_SEQ_NONE = 0,    // 本轮没有可观察的样本序号
    BRIGHTNESS_SEQ_DUPLICATE,  // 重复读到上次记录的序号
    BRIGHTNESS_SEQ_NEXT,       // 首次观察到序号，或与上一个序号连续
    BRIGHTNESS_SEQ_GAP,        // 收到更新的序号，中间有未观察到的序号
    BRIGHTNESS_SEQ_OLD         // 序号按回绕规则判为旧值，保留原记录
} brightness_seq_result_t;

//公开函数
void brightness_policy_init(brightness_policy_t *policy);           //将亮度策略初始化到上电状态

bool brightness_policy_step(brightness_policy_t *policy,const brightness_policy_input_t *input,
                            brightness_policy_output_t *output);    //按本轮配置、手动请求和 ALS 输入推进策略
//私有函数
static uint32_t elapsed_ms(uint32_t now_ms, uint32_t start_ms);         //计算同一单调时基上的经过时间
static brightness_reason_t classify_als(const brightness_policy_t *policy,
     const brightness_policy_input_t *input, brightness_policy_output_t *output);   //检查 ALS 是否可用于本轮自动策略
static brightness_seq_result_t observe_seq( brightness_policy_t *policy,
                                            const brightness_als_input_t *als);     //观察 ALS 样本序号，判断样本相对上次观察的位置
static void update_auto_window( brightness_policy_t *policy, const brightness_als_input_t *als,
                                         brightness_seq_result_t seq_result);       //接纳一份有效新样本，并在窗口就绪后更新自动档位
static void publish_target(brightness_policy_t *policy, uint32_t now_ms,
                                brightness_policy_output_t *output);    //应用全局目标限频和自动跟踪斜率

/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */

/*
 * 简介：将亮度策略初始化到上电状态。
 * 输入：policy 为调用者独占的上下文，NULL 时直接返回。
 * 返回值：无。
 * 说明：首轮 step 发布初始目标。运行时覆盖、样本身份和滤波历史均为空。
 */
void brightness_policy_init(brightness_policy_t *policy)
{

    if (policy == NULL)
    {
        return;
    }

    *policy = (brightness_policy_t){0};
    policy->band = BRIGHTNESS_BAND_MIDDLE;
    policy->target_pct = BRIGHTNESS_FALLBACK_PCT;
}


/*
 * 简介：按本轮配置、手动请求和 ALS 输入推进策略。
 * 输入：policy 已初始化，input 为本轮值副本，output 用于返回本轮结果。
 * 返回值：处理成功返回 true，任一参数为空返回 false。
 * 说明：由单一上下文串行调用。测试时由回放驱动提供单调时间。
 */
bool brightness_policy_step(brightness_policy_t *policy, const brightness_policy_input_t *input,
                            brightness_policy_output_t *output)
{
    bool manual_pct_valid;
    bool auto_selected;
    bool new_sample;
    brightness_reason_t als_reason;
    brightness_seq_result_t seq_result;

    // 参数无效时立即返回，避免修改策略上下文或输出。
    if (policy == NULL || input == NULL || output == NULL)
    {
        return false;
    }

    // 每轮重新构造输出。年龄、滤波有效性、覆盖剩余时间等字段默认清零。
    // 配置尚未就绪、自动预热或 ALS 故障时，可沿用 50% 的安全请求值。
    *output = (brightness_policy_output_t){
        .source = BRIGHTNESS_SOURCE_FALLBACK,
        .reason = BRIGHTNESS_REASON_WAIT_CONFIG,
        .requested_pct = BRIGHTNESS_FALLBACK_PCT
    };

    // 手动亮度字段是整份亮度配置的一部分，自动模式下也检查其范围。
    // 此处的 auto_selected 表示配置允许自动接管，稍后还要检查定时覆盖。
    manual_pct_valid = input->manual_pct >= 1U && input->manual_pct <= 100U;
    auto_selected = input->config_valid && manual_pct_valid &&
                    input->auto_enabled && !input->locked_override;

    if (!auto_selected)
    {
        // 自动关闭、配置无效或持久手动覆盖时，结束旧的定时覆盖。
        // 之后重新允许自动接管时，先前的定时覆盖不会恢复。
        policy->timed_override_active = false;
    }
    else
    {
        // 先检查旧覆盖。经过时间恰好达到 30 秒时，本轮就视为到期。
        if (policy->timed_override_active &&
            elapsed_ms(input->now_ms, policy->override_start_ms) >=BRIGHTNESS_OVERRIDE_MS)
        {
            policy->timed_override_active = false;
        }

        // 再处理本轮动作。合法 START_TIMED 从当前时刻开始计时，
        // 对已有覆盖也会更新亮度并重新计时。非法亮度的启动请求被忽略。
        if (input->override_action == BRIGHTNESS_OVERRIDE_CANCEL_TIMED)
        {
            policy->timed_override_active = false;
        }
        else if (input->override_action == BRIGHTNESS_OVERRIDE_START_TIMED &&
                 input->override_pct >= 1U && input->override_pct <= 100U)
        {
            policy->timed_override_active = true;
            policy->timed_override_pct = input->override_pct;
            policy->override_start_ms = input->now_ms;
        }

        if (policy->timed_override_active)
        {
            const uint32_t override_age_ms = elapsed_ms(input->now_ms, policy->override_start_ms);

            // 到这里，覆盖已确认未到期或刚启动，可以安全地计算剩余时间。
            // 覆盖生效期间由手动目标接管，自动窗口本轮不再接纳样本。
            output->override_remaining_ms = BRIGHTNESS_OVERRIDE_MS - override_age_ms;
            auto_selected = false;
        }
    }

    if (auto_selected != policy->auto_active)
    {
        // 自动模式进入和退出都清空滤波窗口。再次接管时，从中档重新预热。
        // 只清空窗口计数，旧数组内容随新样本覆盖。保留 last_seq，
        // 防止覆盖结束时，仍留在服务快照里的同一帧被当作预热首帧。
        policy->window_count = 0U;
        policy->band = BRIGHTNESS_BAND_MIDDLE;
    }
    policy->auto_active = auto_selected;

    // 先检查服务状态和样本年龄，再观察样本序号。
    // 服务离线时可能仍携带上次成功样本，序号没变也要报告离线。
    // 手动期间继续观察样本身份，但这些样本不会进入自动滤波窗口。
    als_reason = classify_als(policy, input, output);
    seq_result = observe_seq(policy, &input->als);
    new_sample = seq_result == BRIGHTNESS_SEQ_NEXT || seq_result == BRIGHTNESS_SEQ_GAP;

    if (seq_result == BRIGHTNESS_SEQ_OLD &&
        als_reason == BRIGHTNESS_REASON_NONE &&
        input->als.state == BRIGHTNESS_ALS_READY &&
        input->als.status_config_version == BRIGHTNESS_ALS_CONFIG_VERSION)
    {
        // 服务和当前配置仍正常时，忽略这份倒退的样本。
        // 用最近已接纳的有效样本重新计算年龄，决定能否暂时保持目标。
        // 当前服务已离线或暂时失败时，保留 classify_als() 给出的故障原因。
        als_reason = BRIGHTNESS_REASON_ALS_OLD_SEQ;
        output->age_known = policy->has_usable_sample;
        output->age_ms = 0U;

        if (policy->has_usable_sample)
        {
            output->age_ms =
                elapsed_ms(input->now_ms, policy->usable_sample_ms);

            if (output->age_ms >= BRIGHTNESS_STALE_MS)
            {
                als_reason = BRIGHTNESS_REASON_ALS_STALE;
            }
        }
    }

    if (als_reason == BRIGHTNESS_REASON_NONE)
    {
        if (new_sample)
        {
            // 记录实际采样时刻。相同快照被多次读取时，年龄仍继续增长。
            // 若用 now_ms 刷新这里，重复快照就可能一直被判为新鲜。
            policy->has_usable_sample = true;
            policy->usable_sample_ms = input->als.sample_ms;
        }
    }
    else if (als_reason != BRIGHTNESS_REASON_ALS_BUSY &&
             als_reason != BRIGHTNESS_REASON_ALS_OLD_SEQ)
    {
        // 短暂读忙或收到旧帧时，可以保留尚未过期的缓存。
        // 一旦确认样本无效、过期或服务故障，后续 BUSY 就不能再用这份缓存。
        policy->has_usable_sample = false;
    }

    // 以下分支只选择本轮请求值和诊断原因，目标发布时间在函数末尾统一判断。
    if (!input->config_valid)
    {
        // 配置还未准备好，沿用 50% 的安全请求值。
        output->reason = BRIGHTNESS_REASON_WAIT_CONFIG;
    }
    else if (!manual_pct_valid)
    {
        // 配置已到达，但亮度字段越界。保留安全值并报告配置错误。
        output->reason = BRIGHTNESS_REASON_BAD_CONFIG;
    }
    else if (!input->auto_enabled)
    {
        // 自动关闭时直接采用配置中的手动亮度。
        output->source = BRIGHTNESS_SOURCE_MANUAL;
        output->reason = BRIGHTNESS_REASON_NONE;
        output->requested_pct = input->manual_pct;
    }
    else if (input->locked_override)
    {
        // 自动开关开启，但持久手动覆盖优先。此分支由配置开关控制。
        output->source = BRIGHTNESS_SOURCE_LOCKED_OVERRIDE;
        output->reason = BRIGHTNESS_REASON_NONE;
        output->requested_pct = input->manual_pct;
    }
    else if (policy->timed_override_active)
    {
        // 使用本次运行时请求给出的亮度，取消或到期后重新进入自动预热。
        output->source = BRIGHTNESS_SOURCE_TIMED_OVERRIDE;
        output->reason = BRIGHTNESS_REASON_NONE;
        output->requested_pct = policy->timed_override_pct;
    }
    else if (als_reason == BRIGHTNESS_REASON_NONE)
    {
        if (new_sample)
        {
            // 有效新样本才进窗口。预热期间跳号是否从本帧重新计数，
            // 由 update_auto_window() 结合序号和采样间隔判断。
            update_auto_window(policy, &input->als, seq_result);
        }

        if (policy->window_count < 3U)
        {
            // 中值窗口尚未就绪，继续请求安全亮度。
            output->reason = BRIGHTNESS_REASON_AUTO_WARMUP;
        }
        else
        {
            // 窗口就绪后使用当前档位。重复快照不会改变窗口，
            // 已发布目标仍可按限频和斜率继续向档位目标靠近。
            output->source = BRIGHTNESS_SOURCE_AUTO;
            output->reason = BRIGHTNESS_REASON_NONE;

            switch (policy->band)
            {
                case BRIGHTNESS_BAND_DARK:
                    output->requested_pct = BRIGHTNESS_DARK_PCT;
                    break;

                case BRIGHTNESS_BAND_BRIGHT:
                    output->requested_pct = BRIGHTNESS_BRIGHT_PCT;
                    break;

                case BRIGHTNESS_BAND_MIDDLE:
                default:
                    output->requested_pct = BRIGHTNESS_MIDDLE_PCT;
                    break;
            }
        }
    }
    else if (als_reason == BRIGHTNESS_REASON_ALS_BUSY ||
             als_reason == BRIGHTNESS_REASON_ALS_OLD_SEQ)
    {
        output->reason = als_reason;

        if (policy->window_count == 3U && policy->has_usable_sample)
        {
            // 窗口已就绪，且上次有效样本还新鲜，保持已发布亮度。
            // 把请求值设成当前发布值，可暂停本轮斜率推进。
            output->source = BRIGHTNESS_SOURCE_AUTO;
            output->requested_pct = policy->target_pct;
        }
        // 预热未完成时沿用 50% 请求值。下一份新样本入窗时
        // 仍会检查序号和采样间隔，决定此前的样本能否继续使用。
    }
    else
    {
        // 明确的 ALS 故障使当前滤波窗口失效。
        // 本轮请求回到 50%，之后从中档重新累计连续有效样本。
        policy->window_count = 0U;
        policy->band = BRIGHTNESS_BAND_MIDDLE;
        output->reason = als_reason;
    }

    // 诊断字段反映本轮窗口状态。未满三帧时中值无效，
    // 对外给出 filtered_valid=false 和 filtered_mlux=0。
    output->band = policy->band;
    output->window_count = policy->window_count;
    output->filtered_valid = policy->window_count == 3U;
    output->filtered_mlux = output->filtered_valid ? policy->filtered_mlux : 0U;

    // 请求值和原因本轮即更新。发布函数按全局间隔与自动斜率
    // 决定 target_pct 是否变化，并在实际发布时更新序号和变更标志。
    publish_target(policy, input->now_ms, output);
    return true;
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */

/*
 * 简介：计算同一单调时基上的经过时间。
 * 输入：now_ms 为当前时刻，start_ms 为过去的起点。
 * 返回值：以毫秒计的无符号差值。
 * 说明：支持一次 uint32_t 回绕，调用方使用短时间窗口。
 */
static uint32_t elapsed_ms(uint32_t now_ms, uint32_t start_ms)
{
    return now_ms - start_ms;
}


/*
 * 简介：检查 ALS 是否可用于本轮自动策略。
 * 输入：policy 为只读上下文，input 为本轮输入，output 用于写年龄字段。
 * 返回值：NONE 表示本轮 ALS 数据可用，其他值表示等待、保持或回退原因。
 * 说明：分类在序号去重前完成。没有可用于计算年龄的样本时，
 *       age_known 为 false，age_ms 为 0。
 */
static brightness_reason_t classify_als(const brightness_policy_t *policy, const brightness_policy_input_t *input,
                                        brightness_policy_output_t *output)
{
    const brightness_als_input_t *als = &input->als;

    output->age_known = false;
    output->age_ms = 0U;

    // 先处理快照读取失败的情况，BUSY 时仍可沿用上次可用样本的采样时间。
    if (als->read == BRIGHTNESS_ALS_READ_BUSY)
    {
        // 本轮未拿到快照，沿用上一次可用样本的采样时间。
        if (!policy->has_usable_sample)
        {
            return BRIGHTNESS_REASON_ALS_WAITING;
        }

        output->age_known = true;
        output->age_ms = elapsed_ms(input->now_ms, policy->usable_sample_ms);

        if (output->age_ms >= BRIGHTNESS_STALE_MS)
        {
            return BRIGHTNESS_REASON_ALS_STALE;
        }

        return BRIGHTNESS_REASON_ALS_BUSY;
    }

    // READ_OK 才有可观察的样本身份，其他状态不应进入自动分支。
    if (als->read != BRIGHTNESS_ALS_READ_OK)
    {
        return BRIGHTNESS_REASON_ALS_UNAVAILABLE;
    }

    // 即使服务当前已故障，仍可报告快照中 last-good 样本的年龄。
    if (als->status_valid)
    {
        output->age_known = true;
        output->age_ms = elapsed_ms(input->now_ms, als->sample_ms);
    }

    // 先按服务状态判故障，BUSY 已在上方处理。
    if (als->state == BRIGHTNESS_ALS_TEMP_FAILED)
    {
        return BRIGHTNESS_REASON_ALS_TEMP_FAILED;
    }

    // 连续失败后进入离线状态，必须等待重新探测。
    if (als->state == BRIGHTNESS_ALS_OFFLINE)
    {
        return BRIGHTNESS_REASON_ALS_OFFLINE;
    }

    // 只有 READY 且 status_valid 才有可用样本，其他状态均拒绝。
    if (als->state != BRIGHTNESS_ALS_READY || !als->status_valid)
    {
        return BRIGHTNESS_REASON_ALS_WAITING;
    }

    if (!als->sample_valid)
    {
        return BRIGHTNESS_REASON_ALS_RAW_INVALID;
    }

    // 服务标记过期，或策略按当前时间计算已过期，任一成立即拒绝。
    if (als->stale || output->age_ms >= BRIGHTNESS_STALE_MS)
    {
        return BRIGHTNESS_REASON_ALS_STALE;
    }

    if (als->status_config_version != BRIGHTNESS_ALS_CONFIG_VERSION ||
        als->sample_config_version != BRIGHTNESS_ALS_CONFIG_VERSION ||
        als->gain != 1U ||
        als->integration_ms != 100U ||
        als->repeat_ms != 200U)
    {
        return BRIGHTNESS_REASON_ALS_CONFIG_MISMATCH;
    }

    // 优先保留饱和、红外占优的具体原因，即使此时 lux_valid 为 false。
    if (als->saturated || als->estimate == BRIGHTNESS_ESTIMATE_SATURATED)
    {
        return BRIGHTNESS_REASON_ALS_SATURATED;
    }

    if (als->estimate == BRIGHTNESS_ESTIMATE_IR_DOMINANT)
    {
        return BRIGHTNESS_REASON_ALS_IR_DOMINANT;
    }

    if (!als->lux_valid)
    {
        return BRIGHTNESS_REASON_ALS_LUX_INVALID;
    }

    if (als->estimate == BRIGHTNESS_ESTIMATE_OK ||
        (als->estimate == BRIGHTNESS_ESTIMATE_ZERO_COUNTS &&
         als->lux_mlux == 0U))
    {
        return BRIGHTNESS_REASON_NONE;
    }

    return BRIGHTNESS_REASON_ALS_LUX_INVALID;
}


/*
 * 简介：观察 ALS 样本序号，判断样本相对上次观察的位置。
 * 输入：policy 为可写上下文，als 为当前快照投影。
 * 返回值：无样本、重复、连续新样本、跳号新样本或旧样本。
 * 说明：任何模式均可观察样本身份。是否进入滤波窗口由调用方决定。
 */
static brightness_seq_result_t observe_seq( brightness_policy_t *policy, const brightness_als_input_t *als)
{
    uint32_t delta;

    // 只有成功复制且带有样本的快照，才有可观察的序号。
    if (als->read != BRIGHTNESS_ALS_READ_OK || !als->status_valid)
    {
        return BRIGHTNESS_SEQ_NONE;
    }

    // 首次观察时建立基准。序号 0 也是合法值。
    if (!policy->seq_known)
    {
        policy->seq_known = true;
        policy->last_seq = als->seq;
        return BRIGHTNESS_SEQ_NEXT;
    }

    // 按 32 位无符号回绕计算距离，UINT32_MAX 到 0 的距离为 1。
    delta = (uint32_t)(als->seq - policy->last_seq);

    if (delta == 0U)
    {
        return BRIGHTNESS_SEQ_DUPLICATE;
    }

    // 半圈及以上按旧序号处理，保留原基准。
    if (delta >= 0x80000000U)
    {
        return BRIGHTNESS_SEQ_OLD;
    }

    policy->last_seq = als->seq;

    if (delta == 1U)
    {
        return BRIGHTNESS_SEQ_NEXT;
    }

    return BRIGHTNESS_SEQ_GAP;
}

/*
 * 简介：接纳一份有效新样本，并在窗口就绪后更新自动档位。
 * 输入：policy 为可写上下文，als 为已通过分类的新样本，
 *       seq_result 为 NEXT 或 GAP。
 * 返回值：无。
 * 说明：预热要求三份连续有效样本。预热完成后，窗口保留最近三份
 *       实际接纳的有效样本。window_count 达到 3 后中值才有效。
 */
static void update_auto_window(brightness_policy_t *policy,const brightness_als_input_t *als,brightness_seq_result_t seq_result)
{
    uint32_t first;
    uint32_t middle;
    uint32_t last;
    uint32_t filtered_mlux;

    if (policy->window_count > 0U && policy->window_count < 3U)
    {
        const uint32_t gap_ms =elapsed_ms(als->sample_ms, policy->window_sample_ms);

        // 预热期间连续性中断，从当前有效样本重新累计。
        if (seq_result == BRIGHTNESS_SEQ_GAP ||
            gap_ms == 0U ||
            gap_ms > BRIGHTNESS_WARMUP_MAX_GAP_MS)
        {
            policy->window_count = 0U;
        }
    }

    if (policy->window_count < 3U)
    {
        policy->window[policy->window_count] = als->lux_mlux;
        ++policy->window_count;
    }
    else
    {
        // 窗口按采样时间从旧到新排列，每轮只追加实际收到的一份。
        policy->window[0] = policy->window[1];
        policy->window[1] = policy->window[2];
        policy->window[2] = als->lux_mlux;
    }

    policy->window_sample_ms = als->sample_ms;

    if (policy->window_count < 3U)
    {
        return;
    }

    // 在局部变量中求中值，保留窗口的时间顺序，也避免无符号求和溢出。
    first = policy->window[0];
    middle = policy->window[1];
    last = policy->window[2];

    if (first > middle)
    {
        const uint32_t swap = first;

        first = middle;
        middle = swap;
    }

    if (middle > last)
    {
        middle = last;
    }

    filtered_mlux = (first > middle) ? first : middle;
    policy->filtered_mlux = filtered_mlux;

    switch (policy->band)
    {
        case BRIGHTNESS_BAND_DARK:
            // 先检查能否直接进入亮档，再检查中档。
            if (filtered_mlux >= BRIGHTNESS_BRIGHT_ENTER_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_BRIGHT;
            }
            else if (filtered_mlux >= BRIGHTNESS_DARK_EXIT_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_MIDDLE;
            }
            break;

        case BRIGHTNESS_BAND_MIDDLE:
            if (filtered_mlux >= BRIGHTNESS_BRIGHT_ENTER_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_BRIGHT;
            }
            else if (filtered_mlux <= BRIGHTNESS_DARK_ENTER_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_DARK;
            }
            break;

        case BRIGHTNESS_BAND_BRIGHT:
            // 先检查能否直接进入暗档，再检查中档。
            if (filtered_mlux <= BRIGHTNESS_DARK_ENTER_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_DARK;
            }
            else if (filtered_mlux <= BRIGHTNESS_BRIGHT_EXIT_MLUX)
            {
                policy->band = BRIGHTNESS_BAND_MIDDLE;
            }
            break;

        default:
            break;
    }
}

/*
 * 简介：应用全局目标限频和自动跟踪斜率。
 * 输入：policy 为可写上下文，now_ms 为当前时间，output 含本轮请求和来源。
 * 返回值：无。写入最终 target_pct、target_seq 和 target_changed。
 * 说明：首次发布可立即发生。之后每次数字变化至少间隔 300 ms。
 *      把本轮想要的 requested_pct 转换为本轮实际发布的 target_pct
 */
static void publish_target(brightness_policy_t *policy, uint32_t now_ms, brightness_policy_output_t *output)
{
    uint8_t next_pct = output->requested_pct;
    const bool can_publish =!policy->target_published ||
                 elapsed_ms(now_ms, policy->last_publish_ms) >= BRIGHTNESS_PUBLISH_PERIOD_MS;

    // 每轮先清除变更标志，实际发布后再置为 true。
    output->target_changed = false;

    if (can_publish)
    {
        // 已有发布值时，自动跟踪每次最多变化 10 个百分点。
        if (policy->target_published && output->source == BRIGHTNESS_SOURCE_AUTO)
        {
            const int current_pct = (int)policy->target_pct;
            const int delta = (int)next_pct - current_pct;
            const int max_step = (int)BRIGHTNESS_AUTO_STEP_PCT;

            if (delta > max_step)
            {
                next_pct = (uint8_t)(current_pct + max_step);
            }
            else if (delta < -max_step)
            {
                next_pct = (uint8_t)(current_pct - max_step);
            }
        }

        // 首次发布即使等于初始化时预填的 50%，也要记录一次。
        if (!policy->target_published || next_pct != policy->target_pct)
        {
            policy->target_published = true;
            policy->target_pct = next_pct;
            ++policy->target_seq;
            policy->last_publish_ms = now_ms;
            output->target_changed = true;
        }
    }

    // 限频期间继续输出上次发布值，保留本轮的来源和原因。
    output->target_pct = policy->target_pct;
    output->target_seq = policy->target_seq;
}
