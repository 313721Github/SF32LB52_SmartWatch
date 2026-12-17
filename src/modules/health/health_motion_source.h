#ifndef WATCH_HEALTH_MOTION_SOURCE_H
#define WATCH_HEALTH_MOTION_SOURCE_H

#include <rtthread.h>

#include "health_policy.h"

/* 由健康监测线程独占，从零初始化，跨轮保留本代际的恢复观测。 */
typedef struct
{
    uint32_t generation;
    bool upstream_blocked;
    health_progress_t recovery_wait;
} health_motion_source_state_t;

/*
 * 简介：将计步统计转换为连续消费观测。
 * 输入：source 为监测线程独占状态，imu 为本轮 IMU 观测，out 为输出，均不可为空。
 *       imu_available 为 true 时，imu 包含新鲜样本的原时点和序号。
 * 返回值：取样成功返回 RT_EOK，getter 失败返回原错误，代际不同返回 -RT_EBUSY。
 * 说明：观测缺失时保留恢复窗口。只有确认上游受阻且队列为空才登记新的受阻阶段。
 */
rt_err_t health_motion_read(health_motion_source_state_t *source,
                            const health_observation_t *imu, bool imu_available,
                            health_observation_t *out);

#endif
