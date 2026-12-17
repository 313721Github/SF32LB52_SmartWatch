#include "health_sensor_source.h"

#include "sensor_service.h"

/* 观察候选预算。按正常周期和就绪等待留余量，实机验收时复核。 */
#define HEALTH_IMU_PROGRESS_MS     200U
#define HEALTH_MAG_PROGRESS_MS     300U
#define HEALTH_ALS_PROGRESS_MS     550U
#define HEALTH_SENSOR_RECOVERY_MS 1000U

/*
 * 简介：将一颗器件的最近完整样本或恢复计划映射为连续进展。
 * 输入：device 为 Sensor 副本，sample_budget_ms 为正常间隔预算，out 为输出。
 * 返回值：无。
 * 说明：恢复优先使用最初安排的重试时点，实际起跑时间仅用于来源诊断。
 */
static void health_sensor_map(const sensor_health_device_t *device,
                              uint32_t sample_budget_ms,
                              health_observation_t *out)
{
    *out = (health_observation_t){
        .state = HEALTH_VIEW_READY,
        .mode = HEALTH_MODE_RUNNING,
        .kind = HEALTH_OBSERVATION_PROGRESS,
    };

    if (device->recovery_valid)
    {
        out->mode = HEALTH_MODE_BACKOFF;
        out->progress = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_RECOVERY_DUE,
            .sequence = device->recovery_id,
            .anchor_tick = device->retry_due_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(HEALTH_SENSOR_RECOVERY_MS),
        };
    }
    else if (device->state == SENSOR_DEVICE_STATE_UNINITIALIZED)
    {
        out->state = HEALTH_VIEW_STARTING;
    }
    else if (device->state == SENSOR_DEVICE_STATE_READY && device->sample_valid)
    {
        out->progress = (health_progress_t){
            .valid = true,
            .kind = HEALTH_PROGRESS_SAMPLE,
            .sequence = device->sample_seq,
            .anchor_tick = device->last_success_tick,
            .budget_ticks = (uint32_t)rt_tick_from_millisecond(sample_budget_ms),
        };
    }
}

rt_err_t health_sensor_read(health_observation_t *imu,
                            health_observation_t *mag,
                            health_observation_t *als,
                            bool *imu_available)
{
    sensor_health_view_t snapshot;
    const rt_err_t rc = sensor_service_get_health_view(&snapshot);

    if (rc != RT_EOK)
    {
        *imu = (health_observation_t){.state = HEALTH_VIEW_MISSING,
                                     .kind = HEALTH_OBSERVATION_PROGRESS};
        *mag = *imu;
        *als = *imu;
        *imu_available = false;
        return rc;
    }

    health_sensor_map(&snapshot.imu, HEALTH_IMU_PROGRESS_MS, imu);
    health_sensor_map(&snapshot.mmc, HEALTH_MAG_PROGRESS_MS, mag);
    health_sensor_map(&snapshot.als, HEALTH_ALS_PROGRESS_MS, als);

    const uint32_t now = (uint32_t)rt_tick_get();
    const uint32_t imu_age = now - snapshot.imu.last_success_tick;
    const uint32_t imu_budget =
        (uint32_t)rt_tick_from_millisecond(HEALTH_IMU_PROGRESS_MS);

    *imu_available = snapshot.imu.state == SENSOR_DEVICE_STATE_READY &&
                    snapshot.imu.sample_valid &&
                    !snapshot.imu.recovery_valid &&
                    imu_age < imu_budget;
    return RT_EOK;
}
