#ifndef WATCH_POWER_POLICY_H
#define WATCH_POWER_POLICY_H

#include <stdbool.h>
#include <stdint.h>

// 电源协调者的逻辑状态，用于决定下一步提交、等待或回收。
typedef enum
{
    POWER_STATE_STARTING = 0,  // 等待配置和显示后端就绪，建立初始状态。
    POWER_STATE_ACTIVE,        // 屏幕亮起且输入可交互，可以开始空闲计时。
    POWER_STATE_CLOSING,       // 关屏意图已建立，等待受理或等待 OFF 确认与收尾。
    POWER_STATE_SCREEN_OFF,    // 面板已确认关闭，等待唤醒。
    POWER_STATE_WAKING,        // 等待 ON、恢复首帧、输入门同步及唤醒手势释放。
    POWER_STATE_DEGRADED       // 转换失败、超时或状态待核对，按原请求身份推进回收。
} power_state_t;

// 协调者交给适配层的面板控制动作。
typedef enum
{
    POWER_COMMAND_NONE = 0,   // 本轮无需提交面板请求。
    POWER_COMMAND_OFF,        // 请求关闭面板输出。
    POWER_COMMAND_ON          // 请求开启面板输出并恢复显示。
} power_command_t;

// 本轮电源转换的触发原因，用于诊断及竞争处理。
typedef enum
{
    POWER_REASON_NONE = 0,    // 当前没有转换原因。
    POWER_REASON_STARTUP,     // 启动时需要确认或恢复亮屏。
    POWER_REASON_IDLE,        // 用户空闲时间达到自动息屏阈值。
    POWER_REASON_MANUAL,      // 收到显式 OFF 或 ON 请求。
    POWER_REASON_KEY,         // KEY1 稳定按下触发唤醒。
    POWER_REASON_TOUCH        // 检测到新的触摸按下，触发唤醒。
} power_reason_t;

// 由 UI 观测确认的实际面板输出状态。
typedef enum
{
    POWER_PANEL_UNKNOWN = 0,  // 当前缺少可信的面板确认。
    POWER_PANEL_OFF,           // 已确认面板输出关闭。
    POWER_PANEL_ON             // 已确认面板输出开启，首帧与输入仍需分别确认。
} power_panel_t;

// UI 对同一请求报告的执行终态，资源归还情况由 released 单独表示。
typedef enum
{
    POWER_UI_NONE = 0,        // 暂无有效终态，包含请求仍在执行的情况。
    POWER_UI_APPLIED,        // UI 已执行并确认目标状态。
    POWER_UI_NO_CHANGE,      // UI 确认当前状态已满足请求。
    POWER_UI_FAILED,         // UI 执行或确认失败，具体错误见 error。
    POWER_UI_TIMED_OUT       // UI 等待超时，仍可能需要按原 ID 回收。
} power_ui_terminal_t;

// 调用提交接口时的即时反馈，用于判断是否取得 UI 请求 ID。
typedef enum
{
    POWER_SUBMIT_ACCEPTED = 0,  // 已受理并取得非零 UI ID，后续按该 ID 等终态。
    POWER_SUBMIT_BUSY,          // 暂时无法受理，预算内保留原意图和代际重提。
    POWER_SUBMIT_REJECTED       // 本次提交失败，按错误码收尾该未受理意图。
} power_submit_status_t;

// 协调者对本笔转换记录的首次判定，实际迟到终态另记在 ui_terminal。
typedef enum
{
    POWER_VERDICT_NONE = 0,         // 尚未形成首次判定。
    POWER_VERDICT_OK,               // 已确认目标状态、资源归还及该方向所需的门控。
    POWER_VERDICT_CANCELLED,        // UI 受理前撤销了转换意图。
    POWER_VERDICT_SUBMIT_REJECTED,  // 提交接口拒绝受理。
    POWER_VERDICT_SUBMIT_TIMEOUT,   // 到达提交预算时仍未取得 UI ID。
    POWER_VERDICT_UI_FAILED,        // 匹配原请求的 UI 终态为 FAILED。
    POWER_VERDICT_UI_TIMEOUT,       // 匹配原请求的 UI 终态为 TIMED_OUT。
    POWER_VERDICT_COORD_TIMEOUT,    // 协调等待到期，保留原 UI ID 继续核对与回收。
    POWER_VERDICT_CONFIRM_MISMATCH  // UI 报告成功，但可信面板读回与请求目标矛盾。
} power_verdict_t;

// 协调策略的两个等待预算，单位均为单调 tick。
typedef struct
{
    uint32_t submit_budget_ticks;  // 从首次产生意图到 UI 受理，重复提交不重置起点。
    uint32_t result_budget_ticks;  // 从 UI 受理到终态、资源归还及所需门控确认。
} power_policy_limits_t;

// 适配层提供的显示观测，用于核对面板实况和对应请求的进度。
typedef struct
{
    bool valid;                   // 本轮是否取得完整且可用的显示观测。
    bool backend_ready;           // 显示后端是否已具备接收请求的能力。
    bool can_recover_on;          // 适配层是否确认可尝试显式 ON 恢复。
    power_panel_t panel;          // 经验证的实际面板输出状态。
    bool released;                // 对应请求持有的 UI/SDK 资源是否已经归还。
    bool input_ready;             // UI 是否已实际同步并开放输入门。
    uint32_t generation;          // 适配层关联的转换代际，0 可用于启动基线。
    uint32_t ui_id;               // 本份观测对应的 UI 请求 ID，0 表示无关联请求。
    power_ui_terminal_t terminal; // 对应请求的 UI 执行终态，NONE 表示尚未观察到。
    int32_t error;                // 适配层传入的实际错误码。
} power_display_observation_t;

// 纯策略单次推进的输入，包含当前时间、活动、唤醒和显示观测。
typedef struct
{
    uint32_t now;                 // 本轮单调 tick，与各事件时间使用同一时基。
    bool config_ready;            // 是否已取得可用于协调的配置。
    uint32_t idle_timeout_ticks;  // 自动息屏间隔，0 表示关闭自动息屏。

    bool activity_edge;           // 本轮是否收到一次新的有效用户活动。
    uint32_t activity_tick;       // 活动发生的原始 tick，仅 activity_edge 为 true 时有效。
    bool input_held;              // 当前是否仍有有效的按住或拖动，期间推迟自动关屏。

    power_reason_t wake_edge;     // 本轮的新唤醒边沿，取 NONE、KEY 或 TOUCH。
    bool wake_release_pending;    // 用于唤醒的手势仍待真实释放或残留样本处理。
    power_command_t manual;       // 本轮手动请求，取 NONE、OFF 或 ON。

    power_display_observation_t display; // 本轮显示观测，终态及回收需与活动请求身份匹配。
} power_policy_input_t;

// 策略交给适配层的面板操作意图，适配层随后反馈提交结果。
typedef struct
{
    power_command_t command;      // 需要提交的面板动作，NONE 表示无动作。
    power_reason_t reason;        // 产生本笔操作意图的原因。
    uint32_t generation;          // 本笔意图的非零代际，受理前重提沿用原代际。
} power_policy_action_t;

// 纯策略单次推进的输出，包含待提交动作和手动请求冲突信息。
typedef struct
{
    power_policy_action_t action; // 本轮待提交的动作，action.command 为 NONE 时无需提交。
    bool manual_busy;             // 本轮手动请求因当前转换不兼容而被拒绝。
} power_policy_output_t;

// 单笔转换的结果记录，分别保存协调判定和 UI 实际终态。
typedef struct
{
    uint32_t generation;           // 本笔转换所属的策略代际。
    uint32_t ui_id;                // UI 受理后分配的请求 ID，0 表示尚未受理。
    power_verdict_t verdict;       // 本笔首次判定，迟到结果不覆盖它。
    int32_t error;                 // 首次判定对应的错误码。
    power_ui_terminal_t ui_terminal; // 实际观察到的 UI 终态，可晚于首次判定。
    bool resources_released;       // 是否已确认原 UI 请求的资源全部归还。
} power_policy_record_t;

typedef enum
{
    POWER_PHASE_NONE = 0,  // 尚无已记录的阶段结案结果。
    POWER_PHASE_SUCCEEDED, // 阶段按业务约定完成。
    POWER_PHASE_CANCELLED, // 阶段被取消，已结束追踪。
    POWER_PHASE_FAILED     // 阶段以失败结案。
} power_phase_outcome_t;

typedef struct
{
    uint32_t generation;   // 该工作所属的电源转换代际，用于区分不同轮转换。
    uint32_t ui_id;        // 提交阶段固定为 0，结果阶段使用原 UI 请求 ID。
    uint32_t started_tick; // App 记录该阶段开始时的单调 tick。
    uint32_t budget_ticks; // 该阶段允许的最长耗时，单位为 tick。
} power_phase_work_t;

typedef struct
{
    bool pending_valid;         // 为 true 时，pending 保存当前仍在追踪的工作。
    power_phase_work_t pending; // 当前待办的身份、原始起点和预算。

    power_phase_outcome_t last_outcome; // 最近一次结案的结果。为 NONE 时，下面两项无效。
    power_phase_work_t last_work;       // 最近一次已结案工作的原始身份、起点和预算。
    uint32_t last_happened_tick;        // App 确认该阶段结案时的实际 tick。
} power_phase_progress_t;

// 当前活动事务的上下文，保留提交前后的独立计时起点。
typedef struct
{
    power_policy_action_t action;   // 本笔转换的原始方向、原因和代际。
    uint32_t intent_tick;           // 首次产生意图的 tick，用于判断提交超时。
    uint32_t accepted_tick;         // UI 受理的 tick，仅 record.ui_id 非零时有效。
    bool on_ready_before_deadline;  // ON 的终态、回收、面板与输入门均已在期限前确认。
    power_policy_record_t record;   // 本笔事务当前的身份、结果和回收记录。
} power_policy_request_t;

// 由调用者独占的纯策略上下文，保存跨轮次推进所需的状态。
typedef struct
{
    power_state_t state;          // 当前电源协调状态。
    power_policy_limits_t limits; // 初始化时保存的提交与结果等待预算。

    uint32_t generation_cursor;     // 已分配代际的游标，分配新代际时跳过 0。
    uint32_t last_activity_tick;    // 当前空闲计时的起点。
    uint32_t previous_idle_timeout; // 上一轮的自动息屏间隔，用于识别配置变化。
    power_reason_t pending_wake;    // 关屏转换期间保留的首条唤醒意图，NONE 表示无。

    bool previous_input_held; // 上一轮仍在按住或拖动，用于识别释放后的第一轮。

    power_policy_request_t request; // 当前事务，request.action.command 为 NONE 时无活动事务。
    power_policy_record_t last;     // 最近一笔已收尾事务的记录，供诊断读取。

    power_phase_progress_t submit_progress; // 意图产生到 UI 受理的阶段记录。
    power_phase_progress_t result_progress; // UI 受理到目标确认或失败收尾的阶段记录。
} power_policy_t;

bool power_policy_init(power_policy_t *policy, const power_policy_limits_t *limits);

bool power_policy_step(power_policy_t *policy, const power_policy_input_t *input,
                       power_policy_output_t *output);

bool power_policy_note_submit(power_policy_t *policy,const power_policy_action_t *action,
                              uint32_t now,power_submit_status_t status, uint32_t ui_id,
                              int32_t error);

#endif
