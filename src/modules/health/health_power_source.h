#ifndef WATCH_HEALTH_POWER_SOURCE_H
#define WATCH_HEALTH_POWER_SOURCE_H

#include <rtthread.h>

#include "health_policy.h"

/*
 * 简介：从同一份 App 电源快照生成显示提交、显示结果两条健康观测。
 * 输入：submit、result 为两个不同的非空可写输出。
 * 返回值：成功返回 RT_EOK，参数非法返回 -RT_EINVAL，
 *         读取失败时返回 App 快照接口的原错误码。
 * 说明：供健康监测线程调用。参数有效但快照读取失败时，两项均为 MISSING。
 */
rt_err_t health_power_read(health_observation_t *submit, health_observation_t *result, bool *startup_ready);

#endif