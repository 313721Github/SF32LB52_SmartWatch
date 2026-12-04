#include "brightness_policy.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))

// 单步回放预期。target_pct 是发布值，requested_pct 是限频前的请求值。
typedef struct
{
    uint8_t target_pct;
    uint8_t requested_pct;
    brightness_source_t source;
    brightness_reason_t reason;
    uint8_t window_count;
    bool changed;
} replay_expected_t;

// 单个用例独占的策略状态，以及最近一次通过检查的输出和发布时间。
typedef struct
{
    const char *name;
    brightness_policy_t policy;
    brightness_policy_output_t previous;
    uint32_t last_change_ms;
    unsigned int step_no;
    bool have_previous;
} replay_case_t;

static replay_case_t start_case(const char *name)
{
    replay_case_t replay = {.name = name};

    brightness_policy_init(&replay.policy);
    return replay;
}

// 构造当前采样配置下的一份有效输入。故障用例只修改要验证的字段。
static brightness_policy_input_t make_auto_input(
    uint32_t now_ms, uint32_t sample_ms, uint32_t seq, uint32_t lux_mlux)
{
    const brightness_policy_input_t input = {
        .now_ms = now_ms,
        .config_valid = true,
        .auto_enabled = true,
        .manual_pct = 50U,
        .als = {
            .read = BRIGHTNESS_ALS_READ_OK,
            .state = BRIGHTNESS_ALS_READY,
            .estimate = lux_mlux == 0U ? BRIGHTNESS_ESTIMATE_ZERO_COUNTS
                                      : BRIGHTNESS_ESTIMATE_OK,
            .status_valid = true,
            .sample_valid = true,
            .lux_valid = true,
            .seq = seq,
            .sample_ms = sample_ms,
            .status_config_version = 1U,
            .sample_config_version = 1U,
            .lux_mlux = lux_mlux,
            .gain = 1U,
            .integration_ms = 100U,
            .repeat_ms = 200U
        }
    };

    return input;
}

// 用于检查各用例中事先冻结的年龄、中值、序号和覆盖剩余时间。
static bool expect_value(const replay_case_t *replay, const char *field,
                         uint32_t actual, uint32_t expected)
{
    if (actual == expected)
    {
        return true;
    }

    fprintf(stderr, "FAIL %s step=%u %s actual=%" PRIu32 " expected=%" PRIu32 "\n",
            replay->name, replay->step_no, field, actual, expected);
    return false;
}

// 所有场景共用的断言。300 ms 和 10 个百分点取自验收规则。
static const char *check_invariants(const replay_case_t *replay,
                                    const brightness_policy_output_t *actual,
                                    uint32_t now_ms)
{
    if (actual->target_pct < 1U || actual->target_pct > 100U ||
        actual->requested_pct < 1U || actual->requested_pct > 100U)
    {
        return "brightness_out_of_range";
    }

    if (actual->window_count > 3U ||
        actual->filtered_valid != (actual->window_count == 3U))
    {
        return "invalid_window_state";
    }

    if (!replay->have_previous)
    {
        // 即使首次发布值等于初始化预填的 50%，也要发布一次。
        if (!actual->target_changed || actual->target_seq != 1U)
        {
            return "invalid_first_publish";
        }
        return NULL;
    }

    const bool value_changed = actual->target_pct != replay->previous.target_pct;
    const uint32_t next_seq =
        (uint32_t)(replay->previous.target_seq + (value_changed ? 1U : 0U));

    if (actual->target_changed != value_changed || actual->target_seq != next_seq)
    {
        return "invalid_target_change_or_sequence";
    }

    if (value_changed)
    {
        const uint32_t interval_ms = (uint32_t)(now_ms - replay->last_change_ms);
        const int delta_pct = (int)actual->target_pct -
                              (int)replay->previous.target_pct;

        if (interval_ms < 300U)
        {
            return "publish_interval_below_300ms";
        }
        if (actual->source == BRIGHTNESS_SOURCE_AUTO &&
            (delta_pct > 10 || delta_pct < -10))
        {
            return "auto_step_exceeds_10_points";
        }
    }

    return NULL;
}

// 执行一步并打印实际轨迹。所有检查通过后才更新回放器的比较基准。
static bool run_step(replay_case_t *replay, brightness_policy_input_t input,
                     replay_expected_t expected)
{
    brightness_policy_output_t actual;
    const char *failure;

    ++replay->step_no;
    if (!brightness_policy_step(&replay->policy, &input, &actual))
    {
        fprintf(stderr, "FAIL %s step=%u policy_step\n",
                replay->name, replay->step_no);
        return false;
    }

    printf("%s step=%u t=%" PRIu32 " sample_ms=%" PRIu32 " seq=%" PRIu32
           " req=%u out=%u src=%u reason=%u win=%u band=%u"
           " age_known=%u age=%" PRIu32 " filtered_valid=%u filtered=%" PRIu32
           " changed=%u target_seq=%" PRIu32 " override_left=%" PRIu32 "\n",
           replay->name, replay->step_no, input.now_ms, input.als.sample_ms,
           input.als.seq, (unsigned int)actual.requested_pct,
           (unsigned int)actual.target_pct, (unsigned int)actual.source,
           (unsigned int)actual.reason, (unsigned int)actual.window_count,
           (unsigned int)actual.band, (unsigned int)actual.age_known,
           actual.age_ms, (unsigned int)actual.filtered_valid,
           actual.filtered_mlux, (unsigned int)actual.target_changed,
           actual.target_seq, actual.override_remaining_ms);

    failure = check_invariants(replay, &actual, input.now_ms);
    if (failure != NULL ||
        actual.target_pct != expected.target_pct ||
        actual.requested_pct != expected.requested_pct ||
        actual.source != expected.source ||
        actual.reason != expected.reason ||
        actual.window_count != expected.window_count ||
        actual.target_changed != expected.changed)
    {
        fprintf(stderr,
                "FAIL %s step=%u %s expected req=%u out=%u src=%u reason=%u"
                " win=%u changed=%u\n",
                replay->name, replay->step_no,
                failure != NULL ? failure : "step_output_mismatch",
                (unsigned int)expected.requested_pct,
                (unsigned int)expected.target_pct, (unsigned int)expected.source,
                (unsigned int)expected.reason, (unsigned int)expected.window_count,
                (unsigned int)expected.changed);

        if (replay->have_previous)
        {
            fprintf(stderr, "  previous out=%u target_seq=%" PRIu32
                            " last_change_ms=%" PRIu32 "\n",
                    (unsigned int)replay->previous.target_pct,
                    replay->previous.target_seq, replay->last_change_ms);
        }
        return false;
    }

    if (actual.target_changed)
    {
        replay->last_change_ms = input.now_ms;
    }
    replay->previous = actual;
    replay->have_previous = true;
    return true;
}

// 多个故障用例共用的初始场景。三份有效零计数样本将策略带入暗档。
static bool warm_dark(replay_case_t *replay)
{
    static const replay_expected_t expected[] = {
        {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 1U, true},
        {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 2U, false},
        {40U, 20U, BRIGHTNESS_SOURCE_AUTO, BRIGHTNESS_REASON_NONE, 3U, true}
    };

    for (uint32_t i = 0U; i < ARRAY_COUNT(expected); ++i)
    {
        const uint32_t t = i * 200U;
        if (!run_step(replay, make_auto_input(t, t, 10U + i, 0U), expected[i]))
        {
            return false;
        }
    }
    return expect_value(replay, "filtered_mlux", replay->previous.filtered_mlux, 0U);
}

// 100 ms 策略步进，200 ms 新样本。逐步核对冻结的发布轨迹。
static bool test_dark_bright_dark(void)
{
    static const struct
    {
        uint32_t at_ms;
        uint8_t target_pct;
    } publications[] = {
        {0U, 50U}, {400U, 40U}, {700U, 30U}, {1000U, 20U},
        {1400U, 30U}, {1700U, 40U}, {2000U, 50U}, {2300U, 60U},
        {2600U, 70U}, {2900U, 80U}, {3600U, 70U}, {3900U, 60U},
        {4200U, 50U}, {4500U, 40U}, {4800U, 30U}, {5100U, 20U}
    };
    replay_case_t replay = start_case("dark_bright_dark");
    size_t next_publication = 0U;
    uint8_t target_pct = 50U;

    for (uint32_t t = 0U; t <= 5100U; t += 100U)
    {
        const uint32_t sample_ms = (t / 200U) * 200U;
        const uint32_t lux_mlux =
            sample_ms >= 1200U && sample_ms < 3400U ? 700000U : 0U;
        const bool warming = t < 400U;
        const bool changed = next_publication < ARRAY_COUNT(publications) &&
                             t == publications[next_publication].at_ms;

        if (changed)
        {
            target_pct = publications[next_publication].target_pct;
            ++next_publication;
        }

        const replay_expected_t expected = {
            .target_pct = target_pct,
            .requested_pct = warming ? 50U : (t >= 1400U && t < 3600U ? 80U : 20U),
            .source = warming ? BRIGHTNESS_SOURCE_FALLBACK : BRIGHTNESS_SOURCE_AUTO,
            .reason = warming ? BRIGHTNESS_REASON_AUTO_WARMUP : BRIGHTNESS_REASON_NONE,
            .window_count = warming ? (uint8_t)(1U + sample_ms / 200U) : 3U,
            .changed = changed
        };

        if (!run_step(&replay, make_auto_input(t, sample_ms, sample_ms / 200U,
                                             lux_mlux), expected))
        {
            return false;
        }
    }
    return true;
}

// 单次尖峰和四个滞回边界。逐帧核对过滤值、档位目标和发布值。
static bool test_median_and_hysteresis(void)
{
    static const struct
    {
        uint32_t lux_mlux;
        uint32_t filtered_mlux;
        uint8_t requested_pct;
        uint8_t target_pct;
        bool changed;
    } frames[] = {
        {180000U,      0U, 50U, 50U, true},
        {750000U,      0U, 50U, 50U, false},
        {182000U, 182000U, 50U, 50U, false},
        { 25000U, 182000U, 50U, 50U, false},
        { 25000U,  25000U, 20U, 40U, true},
        { 39999U,  25000U, 20U, 30U, true},
        { 39999U,  39999U, 20U, 20U, true},
        { 40000U,  39999U, 20U, 20U, false},
        { 40000U,  40000U, 50U, 30U, true},
        {499999U,  40000U, 50U, 40U, true},
        {499999U, 499999U, 50U, 50U, true},
        {500000U, 499999U, 50U, 50U, false},
        {500000U, 500000U, 80U, 60U, true},
        {350001U, 500000U, 80U, 70U, true},
        {350001U, 350001U, 80U, 80U, true},
        {350000U, 350001U, 80U, 80U, false},
        {350000U, 350000U, 50U, 70U, true}
    };
    replay_case_t replay = start_case("median_and_hysteresis");

    for (uint32_t i = 0U; i < ARRAY_COUNT(frames); ++i)
    {
        const uint32_t t = i * 400U;
        const bool warming = i < 2U;
        const replay_expected_t expected = {
            frames[i].target_pct, frames[i].requested_pct,
            warming ? BRIGHTNESS_SOURCE_FALLBACK : BRIGHTNESS_SOURCE_AUTO,
            warming ? BRIGHTNESS_REASON_AUTO_WARMUP : BRIGHTNESS_REASON_NONE,
            warming ? (uint8_t)(i + 1U) : 3U, frames[i].changed
        };

        if (!run_step(&replay, make_auto_input(t, t, i, frames[i].lux_mlux),
                      expected) ||
            !expect_value(&replay, "filtered_mlux", replay.previous.filtered_mlux,
                          frames[i].filtered_mlux))
        {
            return false;
        }
    }
    return true;
}

static bool test_old_sample(bool saturated)
{
    replay_case_t replay = start_case(saturated ? "old_saturated" : "old_valid");
    brightness_policy_input_t input = make_auto_input(700U, 200U, 11U, 0U);
    replay_expected_t expected = {
        40U, 40U, BRIGHTNESS_SOURCE_AUTO, BRIGHTNESS_REASON_ALS_OLD_SEQ, 3U, false
    };

    if (!warm_dark(&replay))
    {
        return false;
    }

    if (saturated)
    {
        input.als.saturated = true;
        input.als.lux_valid = false;
        input.als.estimate = BRIGHTNESS_ESTIMATE_SATURATED;
        expected = (replay_expected_t){
            50U, 50U, BRIGHTNESS_SOURCE_FALLBACK,
            BRIGHTNESS_REASON_ALS_SATURATED, 0U, true
        };
    }

    return run_step(&replay, input, expected) &&
           expect_value(&replay, "target_seq", replay.previous.target_seq,
                        saturated ? 3U : 2U) &&
           expect_value(&replay, "age_known", replay.previous.age_known, 1U) &&
           expect_value(&replay, "age_ms", replay.previous.age_ms,
                        saturated ? 500U : 300U) &&
           expect_value(&replay, "has_usable_sample", replay.policy.has_usable_sample,
                        saturated ? 0U : 1U) &&
           (saturated || expect_value(&replay, "usable_sample_ms",
                                      replay.policy.usable_sample_ms, 400U)) &&
           expect_value(&replay, "last_seq", replay.policy.last_seq, 12U);
}

static bool test_old_sample_pair(void)
{
    return test_old_sample(false) && test_old_sample(true);
}

// 预热中跳号、450 ms、451 ms 和同一采样时刻分别覆盖。
static bool test_warmup_continuity(void)
{
    static const struct
    {
        uint32_t sample_ms;
        uint32_t seq;
        uint8_t window_count;
    } frames[] = {
        {0U,    10U, 1U}, {200U,  12U, 1U}, {650U,  13U, 2U},
        {1101U, 14U, 1U}, {1101U, 15U, 1U}, {1301U, 16U, 2U},
        {1501U, 17U, 3U}
    };
    replay_case_t replay = start_case("warmup_continuity");

    for (size_t i = 0U; i < ARRAY_COUNT(frames); ++i)
    {
        const uint32_t t = frames[i].sample_ms;
        const bool ready = frames[i].window_count == 3U;
        const replay_expected_t expected = {
            ready ? 40U : 50U, ready ? 20U : 50U,
            ready ? BRIGHTNESS_SOURCE_AUTO : BRIGHTNESS_SOURCE_FALLBACK,
            ready ? BRIGHTNESS_REASON_NONE : BRIGHTNESS_REASON_AUTO_WARMUP,
            frames[i].window_count, i == 0U || ready
        };

        if (!run_step(&replay, make_auto_input(t, t, frames[i].seq, 0U), expected))
        {
            return false;
        }
    }
    return true;
}

// 每种故障独立从暗档开始。各输入沿用同一个快照序号，验证故障优先级。
static bool test_als_faults(void)
{
    static const struct
    {
        const char *name;
        brightness_reason_t reason;
    } cases[] = {
        {"als_unavailable", BRIGHTNESS_REASON_ALS_UNAVAILABLE},
        {"als_waiting", BRIGHTNESS_REASON_ALS_WAITING},
        {"als_temp_failed", BRIGHTNESS_REASON_ALS_TEMP_FAILED},
        {"als_raw_invalid", BRIGHTNESS_REASON_ALS_RAW_INVALID},
        {"als_lux_invalid", BRIGHTNESS_REASON_ALS_LUX_INVALID},
        {"als_saturated", BRIGHTNESS_REASON_ALS_SATURATED},
        {"als_ir_dominant", BRIGHTNESS_REASON_ALS_IR_DOMINANT},
        {"als_config_mismatch", BRIGHTNESS_REASON_ALS_CONFIG_MISMATCH},
        {"als_service_stale", BRIGHTNESS_REASON_ALS_STALE}
    };

    for (size_t i = 0U; i < ARRAY_COUNT(cases); ++i)
    {
        replay_case_t replay = start_case(cases[i].name);
        brightness_policy_input_t input = make_auto_input(700U, 400U, 12U, 0U);
        const replay_expected_t expected = {
            50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, cases[i].reason, 0U, true
        };

        switch (cases[i].reason)
        {
            case BRIGHTNESS_REASON_ALS_UNAVAILABLE:
                input.als.read = BRIGHTNESS_ALS_UNAVAILABLE;
                break;
            case BRIGHTNESS_REASON_ALS_WAITING:
                input.als.state = BRIGHTNESS_ALS_WAITING;
                input.als.status_valid = false;
                break;
            case BRIGHTNESS_REASON_ALS_TEMP_FAILED:
                input.als.state = BRIGHTNESS_ALS_TEMP_FAILED;
                break;
            case BRIGHTNESS_REASON_ALS_RAW_INVALID:
                input.als.sample_valid = false;
                break;
            case BRIGHTNESS_REASON_ALS_LUX_INVALID:
                input.als.lux_valid = false;
                break;
            case BRIGHTNESS_REASON_ALS_SATURATED:
                input.als.saturated = true;
                input.als.lux_valid = false;
                input.als.estimate = BRIGHTNESS_ESTIMATE_SATURATED;
                break;
            case BRIGHTNESS_REASON_ALS_IR_DOMINANT:
                input.als.lux_valid = false;
                input.als.estimate = BRIGHTNESS_ESTIMATE_IR_DOMINANT;
                break;
            case BRIGHTNESS_REASON_ALS_CONFIG_MISMATCH:
                input.als.sample_config_version = 2U;
                break;
            case BRIGHTNESS_REASON_ALS_STALE:
                input.als.stale = true;
                break;
            default:
                fprintf(stderr, "FAIL %s missing_fault_fixture\n", cases[i].name);
                return false;
        }

        if (!warm_dark(&replay) || !run_step(&replay, input, expected) ||
            !expect_value(&replay, "has_usable_sample", replay.policy.has_usable_sample, 0U))
        {
            return false;
        }
    }
    return true;
}

static bool test_busy_stale_boundary(void)
{
    replay_case_t replay = start_case("busy_stale_boundary");
    brightness_policy_input_t input = make_auto_input(1399U, 400U, 12U, 0U);
    input.als.read = BRIGHTNESS_ALS_READ_BUSY;

    if (!warm_dark(&replay) ||
        !run_step(&replay, input, (replay_expected_t){
            40U, 40U, BRIGHTNESS_SOURCE_AUTO, BRIGHTNESS_REASON_ALS_BUSY, 3U, false
        }) ||
        !expect_value(&replay, "age_known", replay.previous.age_known, 1U) ||
        !expect_value(&replay, "age_ms", replay.previous.age_ms, 999U))
    {
        return false;
    }

    input.now_ms = 1400U;
    return run_step(&replay, input, (replay_expected_t){
               50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_ALS_STALE, 0U, true
           }) &&
           expect_value(&replay, "age_known", replay.previous.age_known, 1U) &&
           expect_value(&replay, "age_ms", replay.previous.age_ms, 1000U) &&
           expect_value(&replay, "has_usable_sample", replay.policy.has_usable_sample, 0U);
}

static bool test_offline_recovery(void)
{
    replay_case_t replay = start_case("offline_recovery");
    brightness_policy_input_t input = make_auto_input(500U, 400U, 12U, 0U);
    input.als.state = BRIGHTNESS_ALS_OFFLINE;

    // 500 ms 已报告离线，但距离 400 ms 的发布只有 100 ms。
    if (!warm_dark(&replay) ||
        !run_step(&replay, input, (replay_expected_t){
            40U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_ALS_OFFLINE, 0U, false
        }))
    {
        return false;
    }

    input.now_ms = 700U;
    if (!run_step(&replay, input, (replay_expected_t){
            50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_ALS_OFFLINE, 0U, true
        }) ||
        !run_step(&replay, make_auto_input(800U, 400U, 12U, 0U), (replay_expected_t){
            50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 0U, false
        }))
    {
        return false;
    }

    // READY 后的旧快照未入窗，新序号 13、14、15 重新组成预热窗口。
    for (uint32_t i = 0U; i < 3U; ++i)
    {
        const uint32_t t = 900U + i * 200U;
        const bool ready = i == 2U;
        const replay_expected_t expected = {
            ready ? 40U : 50U, ready ? 20U : 50U,
            ready ? BRIGHTNESS_SOURCE_AUTO : BRIGHTNESS_SOURCE_FALLBACK,
            ready ? BRIGHTNESS_REASON_NONE : BRIGHTNESS_REASON_AUTO_WARMUP,
            (uint8_t)(i + 1U), ready
        };
        if (!run_step(&replay, make_auto_input(t, t, 13U + i, 0U), expected))
        {
            return false;
        }
    }
    return true;
}

static bool test_timed_override(void)
{
    static const struct
    {
        uint32_t now_ms;
        uint32_t sample_ms;
        uint32_t seq;
        brightness_override_action_t action;
        uint8_t override_pct;
        uint32_t remaining_ms;
        replay_expected_t expected;
    } frames[] = {
        {0U, 0U, 10U, BRIGHTNESS_OVERRIDE_NONE, 0U, 0U,
         {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 1U, true}},
        {300U, 300U, 11U, BRIGHTNESS_OVERRIDE_START_TIMED, 73U, 30000U,
         {73U, 73U, BRIGHTNESS_SOURCE_TIMED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, true}},
        {30299U, 30299U, 12U, BRIGHTNESS_OVERRIDE_NONE, 0U, 1U,
         {73U, 73U, BRIGHTNESS_SOURCE_TIMED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, false}},
        {30300U, 30299U, 12U, BRIGHTNESS_OVERRIDE_NONE, 0U, 0U,
         {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 0U, true}},
        {30600U, 30600U, 13U, BRIGHTNESS_OVERRIDE_START_TIMED, 65U, 30000U,
         {65U, 65U, BRIGHTNESS_SOURCE_TIMED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, true}},
        {30900U, 30900U, 14U, BRIGHTNESS_OVERRIDE_START_TIMED, 65U, 30000U,
         {65U, 65U, BRIGHTNESS_SOURCE_TIMED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, false}},
        {31200U, 30900U, 14U, BRIGHTNESS_OVERRIDE_CANCEL_TIMED, 0U, 0U,
         {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 0U, true}}
    };
    replay_case_t replay = start_case("timed_override");

    for (size_t i = 0U; i < ARRAY_COUNT(frames); ++i)
    {
        brightness_policy_input_t input = make_auto_input(
            frames[i].now_ms, frames[i].sample_ms, frames[i].seq, 0U);
        input.override_action = frames[i].action;
        input.override_pct = frames[i].override_pct;

        if (!run_step(&replay, input, frames[i].expected) ||
            !expect_value(&replay, "override_remaining_ms",
                          replay.previous.override_remaining_ms, frames[i].remaining_ms))
        {
            return false;
        }
    }
    return true;
}

static bool test_config_and_restart(void)
{
    static const struct
    {
        uint32_t now_ms;
        bool config_valid;
        bool auto_enabled;
        bool locked;
        uint8_t manual_pct;
        brightness_override_action_t action;
        replay_expected_t expected;
    } frames[] = {
        {0U, false, true, false, 63U, BRIGHTNESS_OVERRIDE_NONE,
         {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_WAIT_CONFIG, 0U, true}},
        {100U, true, true, false, 0U, BRIGHTNESS_OVERRIDE_NONE,
         {50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_BAD_CONFIG, 0U, false}},
        {299U, true, false, true, 63U, BRIGHTNESS_OVERRIDE_NONE,
         {50U, 63U, BRIGHTNESS_SOURCE_MANUAL, BRIGHTNESS_REASON_NONE, 0U, false}},
        {300U, true, false, true, 63U, BRIGHTNESS_OVERRIDE_NONE,
         {63U, 63U, BRIGHTNESS_SOURCE_MANUAL, BRIGHTNESS_REASON_NONE, 0U, true}},
        {600U, true, true, true, 63U, BRIGHTNESS_OVERRIDE_START_TIMED,
         {63U, 63U, BRIGHTNESS_SOURCE_LOCKED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, false}},
        {900U, true, true, false, 63U, BRIGHTNESS_OVERRIDE_START_TIMED,
         {72U, 72U, BRIGHTNESS_SOURCE_TIMED_OVERRIDE, BRIGHTNESS_REASON_NONE, 0U, true}}
    };
    replay_case_t replay = start_case("config_priority");
    brightness_policy_input_t input;

    for (size_t i = 0U; i < ARRAY_COUNT(frames); ++i)
    {
        input = make_auto_input(frames[i].now_ms, frames[i].now_ms, (uint32_t)i, 0U);
        input.config_valid = frames[i].config_valid;
        input.auto_enabled = frames[i].auto_enabled;
        input.locked_override = frames[i].locked;
        input.manual_pct = frames[i].manual_pct;
        input.override_action = frames[i].action;
        input.override_pct = 72U;
        if (!run_step(&replay, input, frames[i].expected))
        {
            return false;
        }
    }

    if (!expect_value(&replay, "override_remaining_ms",
                      replay.previous.override_remaining_ms, 30000U))
    {
        return false;
    }

    // 模拟新进程启动：保留配置值，清除运行时动作，建立全新的策略上下文。
    replay = start_case("restart_from_config");
    input.now_ms = 0U;
    input.als.sample_ms = 0U;
    input.als.seq = 0U;
    input.override_action = BRIGHTNESS_OVERRIDE_NONE;
    input.override_pct = 0U;

    return run_step(&replay, input, (replay_expected_t){
               50U, 50U, BRIGHTNESS_SOURCE_FALLBACK, BRIGHTNESS_REASON_AUTO_WARMUP, 1U, true
           }) &&
           expect_value(&replay, "override_remaining_ms",
                        replay.previous.override_remaining_ms, 0U) &&
           expect_value(&replay, "target_seq", replay.previous.target_seq, 1U);
}

static bool test_counter_wrap(void)
{
    const uint32_t start_ms = UINT32_MAX - 299U;
    replay_case_t replay = start_case("time_and_seq_wrap");

    if (!run_step(&replay, make_auto_input(start_ms, start_ms, UINT32_MAX - 1U, 0U),
                  (replay_expected_t){
                      50U, 50U, BRIGHTNESS_SOURCE_FALLBACK,
                      BRIGHTNESS_REASON_AUTO_WARMUP, 1U, true
                  }) ||
        !run_step(&replay, make_auto_input(start_ms + 200U, start_ms + 200U, UINT32_MAX, 0U),
                  (replay_expected_t){
                      50U, 50U, BRIGHTNESS_SOURCE_FALLBACK,
                      BRIGHTNESS_REASON_AUTO_WARMUP, 2U, false
                  }) ||
        !run_step(&replay, make_auto_input(start_ms + 400U, start_ms + 400U, 0U, 0U),
                  (replay_expected_t){
                      40U, 20U, BRIGHTNESS_SOURCE_AUTO, BRIGHTNESS_REASON_NONE, 3U, true
                  }))
    {
        return false;
    }

    return expect_value(&replay, "last_seq", replay.policy.last_seq, 0U) &&
           expect_value(&replay, "target_seq", replay.previous.target_seq, 2U);
}

int main(void)
{
    static const struct
    {
        const char *name;
        bool (*run)(void);
    } cases[] = {
        {"dark_bright_dark", test_dark_bright_dark},
        {"median_and_hysteresis", test_median_and_hysteresis},
        {"old_sample_pair", test_old_sample_pair},
        {"warmup_continuity", test_warmup_continuity},
        {"als_faults", test_als_faults},
        {"busy_stale_boundary", test_busy_stale_boundary},
        {"offline_recovery", test_offline_recovery},
        {"timed_override", test_timed_override},
        {"config_and_restart", test_config_and_restart},
        {"counter_wrap", test_counter_wrap}
    };

    for (size_t i = 0U; i < ARRAY_COUNT(cases); ++i)
    {
        if (!cases[i].run())
        {
            fprintf(stderr, "FAIL group=%s passed=%zu total=%zu\n",
                    cases[i].name, i, ARRAY_COUNT(cases));
            return EXIT_FAILURE;
        }
        printf("PASS %s\n", cases[i].name);
    }

    printf("PASS brightness replay (%zu/%zu groups)\n",
           ARRAY_COUNT(cases), ARRAY_COUNT(cases));
    return EXIT_SUCCESS;
}
