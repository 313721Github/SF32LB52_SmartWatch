#include "power_policy.h"

#include <stddef.h>

#define POWER_TICK_HALF_RANGE UINT32_C(0x80000000)

//公开函数声明
bool power_policy_init(power_policy_t *policy, const power_policy_limits_t *limits);    //初始化纯策略状态

bool power_policy_step(power_policy_t *policy, const power_policy_input_t *input,
                       power_policy_output_t *output);                          //根据一轮单调时间、输入事实和显示观测推进策略

bool power_policy_note_submit(power_policy_t *policy,const power_policy_action_t *action,
                              uint32_t now,power_submit_status_t status, uint32_t ui_id,
                              int32_t error);                                   //将本轮实际提交结果登记到对应意图

//私有函数声明
static bool tick_at_or_after(uint32_t now, uint32_t reference);                 //在半周期范围内判断 now 是否等于或晚于 reference
static bool budget_expired(uint32_t now, uint32_t since, uint32_t budget);      //判断一个已建立的计时窗口是否到期
static bool observation_matches(const power_policy_request_t *request,
                                const power_display_observation_t *display);
static void begin_request(power_policy_t *policy, power_command_t command,      //核对观测是否属于当前已受理事务
                          power_reason_t reason, uint32_t now);                 //建立一个新的 OFF 或 ON 意图
static void record_verdict(power_policy_request_t *request,
                           power_verdict_t verdict, int32_t error);             //记录本笔事务的首次判定
static void finish_request(power_policy_t *policy,uint32_t now);                             //保存最近一笔结果并释放纯策略的活动位置
static void enter_active(power_policy_t *policy, uint32_t now);                 //进入可交互状态，建立新的空闲计时起点
static void step_unaccepted(power_policy_t *policy,const power_policy_input_t *input,
                            power_policy_output_t *output);                     //推进已生成但尚未受理的转换意图
static void step_accepted(power_policy_t *policy,
                          const power_policy_input_t *input,
                          power_policy_output_t *output);                       //推进一笔已受理的面板事务及迟到回收
static void step_idle(power_policy_t *policy, const power_policy_input_t *input,
                      power_policy_output_t *output);                           //在没有活动事务时建立本轮决策
static void power_phase_begin(power_phase_progress_t *phase,
                              power_phase_work_t work);                         //登记一项新的电源阶段义务
static bool power_phase_close(power_phase_progress_t *phase, uint32_t generation,
                              uint32_t ui_id, power_phase_outcome_t outcome,
                              uint32_t now);                                    //用指定身份的证据结算当前阶段
/* ------------------------------------------------------------ 公开函数 ------------------------------------------------------------ */
/*
 * 简介：初始化纯策略状态。
 * 输入：非空输出上下文和非空预算配置。
 * 返回值：两项预算均为 1 至半周期前一 tick 时返回 true。
 * 说明：只清理调用者持有的值对象，初始状态为 STARTING。
 */
bool power_policy_init(power_policy_t *policy,const power_policy_limits_t *limits)
{
    // 两段事务预算均须大于 0 且小于半周期，供后续 tick 回绕比较使用。
    if (policy == NULL || limits == NULL ||
        limits->submit_budget_ticks == 0U ||
        limits->result_budget_ticks == 0U ||
        limits->submit_budget_ticks >= POWER_TICK_HALF_RANGE ||
        limits->result_budget_ticks >= POWER_TICK_HALF_RANGE)
    {
        return false;
    }

    // 保存预算副本，其余未显式指定的成员自动零初始化。
    // request.action.command 为 POWER_COMMAND_NONE，表示当前无活动事务。
    *policy = (power_policy_t)
    {
        // 等待可信的显示观测，由后续 step 判断何时可以进入 ACTIVE。
        .state = POWER_STATE_STARTING,
        .limits = *limits,
    };

    return true;
}

/*
 * 简介：根据一轮单调时间、输入事实和显示观测推进策略。
 * 输入：非空的策略、只读输入和输出，三个对象分别持有。
 * 返回值：参数有效并完成一轮推进时返回 true。
 * 说明：先消费当轮活动与唤醒事实，再决定超时和提交。每轮最多输出一个动作。
 */
// 根据本轮输入和显示观测推进一次策略，最多输出一个待提交动作。
// policy、input 和 output 由调用方分别持有。
bool power_policy_step(power_policy_t *policy, const power_policy_input_t *input, power_policy_output_t *output)
{
    if (policy == NULL || input == NULL || output == NULL)
    {
        return false;
    }

    // 配置就绪时才校验息屏时长。配置暂不可用时，仍要推进在途事务。
    if (input->config_ready && input->idle_timeout_ticks >= POWER_TICK_HALF_RANGE)
    {
        return false;
    }

    // NONE 表示本轮无提交动作，manual_busy 也从 false 开始。
    *output = (power_policy_output_t) {0};

    if (policy->request.action.command == POWER_COMMAND_NONE)
    {
        // 无在途事务。先处理有效活动，再判断是否需要发起 OFF 或 ON。
        step_idle(policy, input, output);
    }
    else if (policy->request.record.ui_id == 0U)
    {
        // 尚未受理。先处理撤销或反向请求，再决定是否超时或重提。
        step_unaccepted(policy, input, output);
    }
    else
    {
        // UI 已受理。即使策略已判超时，仍按原 ID 跟踪终态和回收。
        step_accepted(policy, input, output);
    }

    // 分支已使用上一轮有效值完成比较，现在才更新配置历史。
    if (input->config_ready)
    {
        policy->previous_idle_timeout = input->idle_timeout_ticks;
    }

    policy->previous_input_held = input->input_held;

    return true;
}

/*
 * 简介：将本轮实际提交结果登记到对应意图。
 * 输入：策略、原 action 副本、当前 tick、提交分类、UI ID 和错误码。
 * 返回值：反馈属于当前未受理意图且字段合法时返回 true。
 * 说明：调用者在尝试提交后立即反馈。只有 ACCEPTED 可以携带非零 UI ID。
 */
// 提交 UI 后立即调用。action 使用本轮输出的动作副本。
// 返回 true 表示反馈合法且已处理。
bool power_policy_note_submit(power_policy_t *policy, const power_policy_action_t *action,
                              uint32_t now, power_submit_status_t status,
                              uint32_t ui_id, int32_t error)
{
    if (policy == NULL || action == NULL ||
        (action->command != POWER_COMMAND_OFF &&
         action->command != POWER_COMMAND_ON) ||
        action->generation == 0U)
    {
        return false;
    }

    power_policy_request_t *request = &policy->request;

    // 反馈必须对应当前未受理、尚未判定的同一笔请求。
    // CANCELLED 等待手势释放期间会保留 request，也要拒绝其迟到反馈。
    if (request->record.ui_id != 0U ||
        request->record.verdict != POWER_VERDICT_NONE ||
        request->action.command != action->command ||
        request->action.generation != action->generation)
    {
        return false;
    }

    // 只有 ACCEPTED 必须携带非零 UI ID，其他反馈的 ID 必须为 0。
    if ((status == POWER_SUBMIT_ACCEPTED) != (ui_id != 0U))
    {
        return false;
    }

    switch (status)
    {
        case POWER_SUBMIT_ACCEPTED:
            // 保存 UI 分配的 ID，结果预算从受理时点开始。
            // 下一轮用原 ID 和代际跟踪 UI 终态与资源归还。
            request->record.ui_id = ui_id;
            request->accepted_tick = now;
        // 提交阶段始终以 UI ID 0 结算，受理后的结果阶段使用真实 UI ID。
            (void)power_phase_close(&policy->submit_progress,
                                    request->action.generation, 0U,
                                    POWER_PHASE_SUCCEEDED, now);

            power_phase_begin(&policy->result_progress, (power_phase_work_t){
                .generation = request->action.generation,
                .ui_id = request->record.ui_id,
                .started_tick = request->accepted_tick,
                .budget_ticks = policy->limits.result_budget_ticks,
            });
            return true;

        case POWER_SUBMIT_BUSY:
            // 原请求继续有效。保留代际和 intent_tick，提交期限不会后移。
            return true;

        case POWER_SUBMIT_REJECTED:
            // 拒绝是本笔意图的首次判定，保留 UI 返回的实际错误码。
            // UI 未受理，所以可以直接归档并清空活动请求。
            record_verdict(request, POWER_VERDICT_SUBMIT_REJECTED, error);
        (void)power_phase_close(&policy->submit_progress,
                                    request->action.generation, 0U,
                                    POWER_PHASE_FAILED, now);
            finish_request(policy, now);
            policy->state = POWER_STATE_DEGRADED;
            return true;

        default:
            // 未知提交分类，保留原请求和状态。
            return false;
    }
}

/* ------------------------------------------------------------ 私有函数 ------------------------------------------------------------ */
/*
 * 简介：在半周期范围内判断 now 是否等于或晚于 reference。
 * 输入：两个来自同一单调时基的 tick。
 * 返回值：等于或有效前进时返回 true。
 * 说明：支持 uint32_t 回绕。用于过滤未来或过旧的活动时间。
 */
static bool tick_at_or_after(uint32_t now, uint32_t reference)
{
    // 无符号差值按 2^32 回绕，跨过 UINT32_MAX 时仍可得到正确的前进距离。
    const uint32_t delta = (uint32_t)(now - reference);

    // 0 表示同一 tick，小于半周期表示向前。正好半周期时无法判定先后。
    return delta < POWER_TICK_HALF_RANGE;
}

/*
 * 简介：判断一个已建立的计时窗口是否到期。
 * 输入：当前 tick、已知起点和有效预算。
 * 返回值：达到预算即返回 true。
 * 说明：调用者持续推进活动窗口，预算小于半周期。
 */
static bool budget_expired(uint32_t now, uint32_t since, uint32_t budget)
{
    // 用经过的 tick 比较预算，跨回绕时仍适用。
    const uint32_t elapsed = (uint32_t)(now - since);

    // 恰好达到预算就到期。自动息屏配置为 0 的停用语义由调用方处理。
    return elapsed >= budget;
}

/*
 * 简介：核对观测是否属于当前已受理事务。
 * 输入：当前活动请求和完整显示观测，均非空。
 * 返回值：代际和非零 UI ID 均匹配时返回 true。
 * 说明：旧终态、旧资源归还和旧开门确认共用此校验。
 */
static bool observation_matches(const power_policy_request_t *request, const power_display_observation_t *display)
{
    // valid 表示本轮取得了有效观测。请求的 ui_id 非零表示 UI 已受理。
    // 代际与 UI ID 必须同时匹配，才能用这份观测推进当前事务。
    return display->valid &&
           request->record.ui_id != 0U &&
           display->generation == request->action.generation &&
           display->ui_id == request->record.ui_id;
}

/*
 * 简介：建立一个新的 OFF 或 ON 意图。
 * 输入：调用者独占的策略、方向、原因和当前 tick。
 * 返回值：无。
 * 说明：仅在旧事务已收尾或无事务时调用。此处尚未发起真实提交。
 */
static void begin_request(power_policy_t *policy, power_command_t command, power_reason_t reason, uint32_t now)
{
    // 为新事务分配代际。计数回绕到 0 时跳过，0 留给启动基线。
    uint32_t generation = ++policy->generation_cursor;
    if (generation == 0U)
    {
        generation = ++policy->generation_cursor;
    }

    // 动作和诊断记录使用同一代际，便于关联提交回执和后续 UI 观测。
    // 未指定成员自动清零，UI 请求 ID 和受理时间在受理后填写。
    policy->request = (power_policy_request_t)
    {
        .action =
        {
            .command = command,
            .reason = reason,
            .generation = generation,
        },
        // 提交预算从产生意图时开始。BUSY 后重提沿用这个时点。
        .intent_tick = now,
        .record = { .generation = generation },
    };

    power_phase_begin(&policy->submit_progress, (power_phase_work_t)
    {
        .generation = generation,
        .ui_id = 0U,
        .started_tick = policy->request.intent_tick,
        .budget_ticks = policy->limits.submit_budget_ticks,
    });

    // 进入转换状态，实际面板状态由后续 UI 观测确认。
    policy->state = command == POWER_COMMAND_OFF ? POWER_STATE_CLOSING : POWER_STATE_WAKING;
}

/*
 * 简介：记录本笔事务的首次判定。
 * 输入：活动事务、判定类型和错误码。
 * 返回值：无。
 * 说明：实际迟到终态另写 ui_terminal。首次超时及错误保留。
 */
static void record_verdict(power_policy_request_t *request, power_verdict_t verdict, int32_t error)
{
    // verdict 仍为 NONE 时，本笔事务尚未形成判定。
    // 首次判定与错误码一起保存，防止迟到结果覆盖原始诊断。
    if (request->record.verdict == POWER_VERDICT_NONE)
    {
        request->record.verdict = verdict;
        request->record.error = error;
    }
}

/*
 * 简介：登记一项新的电源阶段义务。
 * 输入：phase 为非空的策略私有阶段，work 为按值传入的原身份和原期限。
 * 返回值：无。已有在途义务时保留原记录。
 * 说明：仅由电源策略推进路径调用。新待办与最近终态可以同时存在。
 */
static void power_phase_begin(power_phase_progress_t *phase, power_phase_work_t work)
{
    if (phase->pending_valid)
    {
        // 已有在途工作，继续沿用它的原身份、起点和预算。
        return;
    }

    // 保留 last_*，监测线程可以在同一份快照中看到上一笔终态和新待办。
    phase->pending = work;
    phase->pending_valid = true;
}

/*
 * 简介：用指定身份的证据结算当前阶段。
 * 输入：phase 非空，generation 和 ui_id 为原身份，outcome 为有效结案类型，
 *       now 为 App 确认该事实时的单调 tick。
 * 返回值：身份匹配且完成结案返回 true，其余返回 false。
 * 说明：锁外修改策略副本。保存原义务，重复结案保留首次时间。
 */
static bool power_phase_close(power_phase_progress_t *phase, uint32_t generation, uint32_t ui_id,
                              power_phase_outcome_t outcome, uint32_t now)
{
    if (!phase->pending_valid ||
        phase->pending.generation != generation ||
        phase->pending.ui_id != ui_id)
    {
        // 只有代际和 UI ID 都匹配的结案证据才能结束当前待办。
        return false;
    }

    if (outcome != POWER_PHASE_SUCCEEDED &&
        outcome != POWER_PHASE_CANCELLED &&
        outcome != POWER_PHASE_FAILED)
    {
        // NONE 表示没有终态，只有这三种已定义的结果可以结案。
        return false;
    }

    // 保存登记时的原始工作，再记录本次结案结果和时间。
    phase->last_work = phase->pending;
    phase->last_outcome = outcome;
    phase->last_happened_tick = now;
    phase->pending_valid = false;
    return true;
}

/*
 * 简介：保存最近一笔结果并释放纯策略的活动位置。
 * 输入：调用者独占的策略上下文。
 * 返回值：无。
 * 说明：未受理的意图可直接收尾。已受理事务必须先确认同一 ID 已归还。
 */
static void finish_request(power_policy_t *policy, uint32_t now)
{
    const power_policy_record_t *record = &policy->request.record;
    power_phase_progress_t *phase = &policy->result_progress;

    if (record->ui_id != 0U &&
        phase->pending_valid &&
        phase->pending.generation == record->generation &&
        phase->pending.ui_id == record->ui_id)
    {
        switch (record->verdict)
        {
            case POWER_VERDICT_UI_FAILED:
            case POWER_VERDICT_UI_TIMEOUT:
            case POWER_VERDICT_COORD_TIMEOUT:
            case POWER_VERDICT_CONFIRM_MISMATCH:
                // 原事务已走到允许归档的出口，补记已确认的失败。
                (void)power_phase_close(phase, record->generation, record->ui_id,
                                        POWER_PHASE_FAILED, now);
                break;

            default:
                // 此出口缺少可用的结案证据。移除原待办，保留 last_* 原样。
                phase->pending_valid = false;
                break;
        }
    }

    policy->last = *record;
    policy->request = (power_policy_request_t){0};
}

/*
 * 简介：进入可交互状态，建立新的空闲计时起点。
 * 输入：调用者独占的策略和本轮确认 tick。
 * 返回值：无。
 * 说明：屏幕和输入已满足 ACTIVE 条件。下一次倒计时从此刻开始。
 */
static void enter_active(power_policy_t *policy, uint32_t now)
{
    policy->state = POWER_STATE_ACTIVE;

    // 从协调器确认可交互的时点重新计时，给用户一个完整的空闲窗口。
    policy->last_activity_tick = now;

    // 本次唤醒意图已处理，清除它，避免后续轮询重复触发 ON。
    policy->pending_wake = POWER_REASON_NONE;
}


static void update_idle_activity(power_policy_t *policy,
                                 const power_policy_input_t *input)
{
    const bool timeout_changed =
        input->config_ready &&
        input->idle_timeout_ticks != policy->previous_idle_timeout;

    // 按住、拖动、刚松手或配置变化时，从本轮重新开始空闲计时。
    if (input->input_held || policy->previous_input_held || timeout_changed)
    {
        policy->last_activity_tick = input->now;
    }
    else if (input->activity_edge &&
             tick_at_or_after(input->now, input->activity_tick) &&
             tick_at_or_after(input->activity_tick, policy->last_activity_tick))
    {
        policy->last_activity_tick = input->activity_tick;
    }
}

static bool idle_off_due(const power_policy_t *policy,
                         const power_policy_input_t *input)
{
    return input->config_ready &&
           input->idle_timeout_ticks != 0U &&
           !input->input_held &&
           budget_expired(input->now, policy->last_activity_tick,
                          input->idle_timeout_ticks);
}

/*
 * 简介：在没有活动事务时建立本轮决策。
 * 输入：当前策略、本轮输入和本轮输出，均非空。
 * 返回值：无。
 * 说明：处理 STARTING、ACTIVE、SCREEN_OFF 和无在途的 DEGRADED。
 *      判断是否需要发起新事务。调用前须确认当前没有活动请求，
 *      output 已由 power_policy_step() 初始化。
 */
static void step_idle(power_policy_t *policy, const power_policy_input_t *input, power_policy_output_t *output)
{
    const power_display_observation_t *display = &input->display;
    const uint32_t now = input->now;
    power_command_t command = POWER_COMMAND_NONE;
    power_reason_t reason = POWER_REASON_NONE;

    if (policy->state == POWER_STATE_STARTING)
    {
        // 等待可用配置和可信的显示基线。有效的观测也可以报告 UNKNOWN。
        if (!input->config_ready || !display->valid || !display->backend_ready)
        {
            output->manual_busy = input->manual != POWER_COMMAND_NONE;
            return;
        }
        // 启动基线可以用代际 0。这里还没有已受理事务，
        // 直接检查显示观测，事务身份校验留给 step_accepted()。
        if (display->valid && display->backend_ready &&
            display->panel == POWER_PANEL_ON && display->input_ready &&
            !input->wake_release_pending)
        {
            enter_active(policy, now);
        }
        else if (display->valid && display->backend_ready &&
                 display->panel == POWER_PANEL_OFF)
        {
            policy->state = POWER_STATE_SCREEN_OFF;
        }
        else if (display->panel == POWER_PANEL_UNKNOWN && display->can_recover_on)
        {
            // 显式 ON 使用正常的提交、结果与回收流程。
            output->manual_busy = input->manual == POWER_COMMAND_OFF;
            begin_request(policy, POWER_COMMAND_ON, POWER_REASON_STARTUP, now);
            output->action = policy->request.action;
            return;
        }
        else
        {
            // 等待可信的面板状态。调用者可以稍后重提手动请求。
            output->manual_busy = input->manual != POWER_COMMAND_NONE;
            return;
        }
    }

    switch (policy->state)
    {
        case POWER_STATE_ACTIVE:

            update_idle_activity(policy, input);
            if (input->manual == POWER_COMMAND_OFF)
            {
                command = POWER_COMMAND_OFF;
                reason = POWER_REASON_MANUAL;
            }
            else if (input->manual == POWER_COMMAND_NONE &&
                     idle_off_due(policy, input))
            {
                command = POWER_COMMAND_OFF;
                reason = POWER_REASON_IDLE;
            }
            break;

        case POWER_STATE_SCREEN_OFF:
            // 优先处理关闭期间已经保留的唤醒，再看本轮的新手势。
            // 多个来源在这一轮只产生一笔 ON 请求。
            reason = policy->pending_wake;
            if (reason == POWER_REASON_NONE)
            {
                reason = input->wake_edge;
            }
            if (reason == POWER_REASON_NONE && input->manual == POWER_COMMAND_ON)
            {
                reason = POWER_REASON_MANUAL;
            }
            if (reason != POWER_REASON_NONE)
            {
                command = POWER_COMMAND_ON;
            }
            break;

        case POWER_STATE_DEGRADED:
            // 降级状态只在调用者显式请求 ON、且后端允许恢复时尝试一次。
            if (input->manual == POWER_COMMAND_ON &&
                display->valid && display->backend_ready && display->can_recover_on)
            {
                command = POWER_COMMAND_ON;
                reason = POWER_REASON_MANUAL;
            }
            else
            {
                output->manual_busy = input->manual != POWER_COMMAND_NONE;
            }
            break;

        default:
            // CLOSING 和 WAKING 的事务由上层分派给对应的处理函数。
            return;
    }

    if (command != POWER_COMMAND_NONE)
    {
        // 只在建立新事务时分配代际及记录 intent_tick。
        // UI 返回 BUSY 后由 step_unaccepted() 沿用原动作重提。
        begin_request(policy, command, reason, now);
        output->action = policy->request.action;
    }
}





/*
 * 简介：推进已生成但尚未受理的转换意图。
 * 输入：当前策略、本轮输入和本轮输出，均非空。
 * 返回值：无。通过 output->action 提出一次提交尝试。
 * 说明：本函数拥有纯策略状态的修改权，不调用硬件。
 */
// 推进已生成、尚未被 UI 受理的 OFF / ON 意图。
// 调用前须确认 request 有效，且 request.record.ui_id == 0U。
// 主要有两项：在尚未被受理时接收到了撤销请求，进行撤销，等待一段时间后超时
// output 由 power_policy_step() 初始化。
static void step_unaccepted(power_policy_t *policy, const power_policy_input_t *input, power_policy_output_t *output)
{
    power_policy_request_t *request = &policy->request;
    const power_display_observation_t *display = &input->display;
    const bool closing = request->action.command == POWER_COMMAND_OFF;
    const bool wake_requested = input->wake_edge != POWER_REASON_NONE ||
                                input->manual == POWER_COMMAND_ON;
    const bool submit_expired = budget_expired(input->now, request->intent_tick,
                                                policy->limits.submit_budget_ticks);

    // 恢复期间收到反向 OFF，向调用者报告忙，继续推进原 ON。
    if (!closing && input->manual == POWER_COMMAND_OFF)
    {
        output->manual_busy = true;
    }

    // OFF 尚未被受理，可以在策略侧撤销。
    // 即使唤醒与提交到期出现在同一轮，也先记录撤销。
    if (closing && wake_requested)
    {
        record_verdict(request, POWER_VERDICT_CANCELLED, 0);
        (void)power_phase_close(&policy->submit_progress,
                                request->action.generation, 0U,
                                POWER_PHASE_CANCELLED, input->now);
    }

    if (closing && request->action.reason == POWER_REASON_IDLE &&
                   request->record.verdict == POWER_VERDICT_NONE)
    {
        // BUSY 后重提自动 OFF 前，先接纳本轮活动并重新检查最新配置。
        update_idle_activity(policy, input);
        if (!idle_off_due(policy, input))
        {
            record_verdict(request, POWER_VERDICT_CANCELLED, 0);
            (void)power_phase_close(&policy->submit_progress,
                                request->action.generation, 0U,
                                POWER_PHASE_CANCELLED, input->now);
            if (input->manual == POWER_COMMAND_OFF)
            {
                // 旧自动请求归档，显式手动 OFF 作为一笔新事务提交。
                finish_request(policy, input->now);
                begin_request(policy, POWER_COMMAND_OFF,
                            POWER_REASON_MANUAL, input->now);
                output->action = policy->request.action;
                return;
            }
        }
    }

    //撤销分支
    if (request->record.verdict == POWER_VERDICT_CANCELLED)
    {
        // 已撤销的 OFF 不再输出。先等本次唤醒手势完整释放。
        if (input->wake_release_pending)
        {
            return;
        }

        // 手势释放后，用新观测确认面板仍亮、输入仍可用。
        if (display->valid && display->panel == POWER_PANEL_ON &&
            display->input_ready)
        {
            finish_request(policy, input->now);
            enter_active(policy, input->now);
        }
        else if (submit_expired)
        {
            // 到原期限仍无法确认可交互，保留 CANCELLED，转入降级。
            finish_request(policy, input->now);
            policy->state = POWER_STATE_DEGRADED;
        }
        return;
    }

    if (submit_expired)
    {
        // UI 从未受理，错误来源是策略的提交期限，error 留 0。
        record_verdict(request, POWER_VERDICT_SUBMIT_TIMEOUT, 0);
        (void)power_phase_close(&policy->submit_progress,
                                request->action.generation, 0U,
                                POWER_PHASE_FAILED, input->now);
        finish_request(policy, input->now);

        if (display->valid && display->panel == POWER_PANEL_ON &&
            display->input_ready && !input->wake_release_pending)
        {
            enter_active(policy, input->now);
        }
        else
        {
            policy->state = POWER_STATE_DEGRADED;
        }
        return;
    }

    // UI 返回 BUSY 后，重提同一笔动作。代际和 intent_tick 沿用原值。
    output->action = request->action;
}

/*
 * 简介：推进一笔已受理的面板事务及迟到回收。
 * 输入：当前策略、本轮输入和本轮输出，均非空。
 * 返回值：无。
 * 说明：只有匹配的观察可推进终态。保留原 UI ID 直至资源归还。
 */
// 推进一笔已被 UI 受理的事务。调用前须确认原 ui_id 非零。
// output 由 power_policy_step() 初始化，本函数可报告反向手动请求忙。
static void step_accepted(power_policy_t *policy, const power_policy_input_t *input, power_policy_output_t *output)
{
    power_policy_request_t *request = &policy->request;
    power_policy_record_t *record = &request->record;
    const power_display_observation_t *display = &input->display;
    const bool closing = request->action.command == POWER_COMMAND_OFF;
    const bool expired =budget_expired(input->now, request->accepted_tick,
                       policy->limits.result_budget_ticks);
    const bool was_degraded = policy->state == POWER_STATE_DEGRADED;
    const bool deadline_missed =expired && (closing || !request->on_ready_before_deadline);
    const bool matched = observation_matches(request, display);
    const bool panel_on = matched && display->panel == POWER_PANEL_ON;
    const bool panel_off = matched && display->panel == POWER_PANEL_OFF;
    const bool on_ready = panel_on && display->input_ready;
    const bool interactive = on_ready && !input->wake_release_pending;

    if (closing)
    {
        // OFF 已受理。保留第一个唤醒意图，等原 OFF 完成并回收。
        if (policy->pending_wake == POWER_REASON_NONE)
        {
            if (input->wake_edge != POWER_REASON_NONE)
            {
                policy->pending_wake = input->wake_edge;
            }
            else if (input->manual == POWER_COMMAND_ON)
            {
                policy->pending_wake = POWER_REASON_MANUAL;
            }
        }
    }
    else if (input->manual == POWER_COMMAND_OFF)
    {
        // ON 恢复期间拒绝反向手动 OFF，继续追踪原 ON。
        output->manual_busy = true;
    }

    //分别记录协调器判定、UI 终态和资源归还
    if (deadline_missed)
    {
        // 到期当轮发布降级，保留活动请求及其原代际和 UI ID。
        record_verdict(request, POWER_VERDICT_COORD_TIMEOUT, 0);
        policy->state = POWER_STATE_DEGRADED;
    }

    if (matched)
    {
        // 终态和资源归还可能分两轮到达，分别登记。
        if (record->ui_terminal == POWER_UI_NONE &&
            display->terminal != POWER_UI_NONE)
        {
            record->ui_terminal = display->terminal;

            if (display->terminal == POWER_UI_FAILED)
            {
                record_verdict(request, POWER_VERDICT_UI_FAILED, display->error);
            }
            else if (display->terminal == POWER_UI_TIMED_OUT)
            {
                record_verdict(request, POWER_VERDICT_UI_TIMEOUT, display->error);
            }
        }

        if (display->released)
        {
            record->resources_released = true;
        }
    }

    const bool ui_success = record->ui_terminal == POWER_UI_APPLIED ||
                            record->ui_terminal == POWER_UI_NO_CHANGE;

    // UI 报成功，但同一事务的已确认面板状态与请求方向相反。
    // UNKNOWN 留给后续观测或到期处理。
    if (ui_success && ((closing && panel_on) || (!closing && panel_off)))
    {
        record_verdict(request, POWER_VERDICT_CONFIRM_MISMATCH, 0);
    }
    const bool target_confirmed = matched &&
                                  ui_success &&
                                  record->resources_released &&
                                  (closing ? panel_off : on_ready);

    if (target_confirmed)
    {
        // 迟到的成功凭据可以完成回收，阶段结论仍沿用首次失败。
        const power_phase_outcome_t outcome =
            (record->verdict == POWER_VERDICT_NONE ||
             record->verdict == POWER_VERDICT_OK)
            ? POWER_PHASE_SUCCEEDED
            : POWER_PHASE_FAILED;

        (void)power_phase_close(&policy->result_progress,
                                request->action.generation,
                                record->ui_id, outcome, input->now);
    }

    const bool ui_failed = record->ui_terminal == POWER_UI_FAILED ||
                        record->ui_terminal == POWER_UI_TIMED_OUT;
    if (ui_failed && record->resources_released)
    {
        /*
         * 失败终态与资源归还都已按原事务身份确认。
         * 结果阶段在两项凭据齐备的本轮结算，手势隔离由下方流程继续处理。
         */
        (void)power_phase_close(&policy->result_progress,
                                request->action.generation,
                                record->ui_id,
                                POWER_PHASE_FAILED,
                                input->now);
    }

    if (closing && ui_failed && !panel_on && !panel_off)
    {
        // 已收到原 OFF 的失败终态，当前没有可信面板状态。
        // 先发布降级，再继续等待原资源归还。
        policy->state = POWER_STATE_DEGRADED;
    }

    if (policy->state == POWER_STATE_DEGRADED)
    {
        // 首次到期的这一轮只登记事实，保留原 ID，让降级可被观察到。
        if (deadline_missed && !was_degraded)
        {
            return;
        }

        // 终态和归还可以分轮到达。收尾时还须取得同一请求的面板观测。
        if (!matched || !record->resources_released ||
            record->ui_terminal == POWER_UI_NONE)
        {
            return;
        }

        // 面板和输入已就绪，但首个唤醒手势仍在消费。
        if (on_ready && input->wake_release_pending)
        {
            return;
        }

        // 归档首次判定和实际 UI 终态，随后按可信观测恢复。
        finish_request(policy, input->now);

        if (interactive)
        {
            enter_active(policy, input->now);
        }
        else if (panel_off)
        {
            policy->state = POWER_STATE_SCREEN_OFF;
            if (!closing)
            {
                // 本次 ON 已结束，下一次唤醒由新的输入触发。
                policy->pending_wake = POWER_REASON_NONE;
            }
        }
        else
        {
            // 当前证据不足以恢复交互，保留 DEGRADED。
            policy->pending_wake = POWER_REASON_NONE;
        }
        return;
    }

    if (!closing)
    {

        if (record->verdict != POWER_VERDICT_NONE)
        {
            // 期限内已确认失败，仍须等待原 UI 资源归还。
            if (record->resources_released)
            {
                finish_request(policy, input->now);
                policy->pending_wake = POWER_REASON_NONE;
                policy->state = panel_off ? POWER_STATE_SCREEN_OFF
                                          : POWER_STATE_DEGRADED;
            }
            return;
        }

        if (!expired && ui_success && record->resources_released && on_ready)
        {
            // 显示端已按时就绪。此后允许用户按住手势跨过结果期限。
            request->on_ready_before_deadline = true;
        }

        if (!request->on_ready_before_deadline ||
            input->wake_release_pending || !matched)
        {
            return;
        }

        // 松手后再次确认同一笔 ON 的输入状态。
        if (interactive)
        {
            record_verdict(request, POWER_VERDICT_OK, 0);
            finish_request(policy, input->now);
            enter_active(policy, input->now);
        }
        else
        {
            record_verdict(request, POWER_VERDICT_CONFIRM_MISMATCH, 0);
            finish_request(policy, input->now);
            policy->pending_wake = POWER_REASON_NONE;
            policy->state = POWER_STATE_DEGRADED;
        }
        return;
    }

    // 原资源仍在途时保留 ID。预算内也继续等实际 UI 终态。
    if (!record->resources_released ||
        (!expired && record->ui_terminal == POWER_UI_NONE))
    {
        return;
    }

    if (ui_success && (closing ? panel_off : interactive))
    {
        record_verdict(request, POWER_VERDICT_OK, 0);
    }

    if (panel_off)
    {
        // OFF 后保留待唤醒意图，由下一轮 step_idle() 发起一次 ON。
        // 若本笔已经是 ON，清掉本次唤醒意图，等待下一次新手势或手动 ON。
        if (!closing)
        {
            policy->pending_wake = POWER_REASON_NONE;
        }

        finish_request(policy, input->now);
        policy->state = POWER_STATE_SCREEN_OFF;
        return;
    }

    if (interactive)
    {
        // 包含正常 ON，以及 OFF 失败后确认安全回退到可交互亮屏。
        finish_request(policy, input->now);
        enter_active(policy, input->now);
        return;
    }

    // 到期且资源已回收时，按当前证据降级。
    // 若面板已亮但手势还按着，继续等真实释放，防止首笔手势穿透。
    if (expired && !(panel_on && input->wake_release_pending))
    {
        finish_request(policy, input->now);
        policy->state = POWER_STATE_DEGRADED;
    }
}
