#ifndef WATCH_HEALTH_SENSOR_SOURCE_H
#define WATCH_HEALTH_SENSOR_SOURCE_H

#include <rtthread.h>

#include "health_policy.h"

/*
 * 简介：读取同一份 Sensor 副本，填写 IMU、MAG、ALS 三项观测。
 * 输入：三个观测输出及 imu_available 均非空，由监测线程独占。
 * 返回值：成功为 RT_EOK，失败返回 getter 的错误并填 MISSING。
 * 说明：imu_available 仅在读取成功时表示 IMU 可向 Motion 提供样本。
 */
rt_err_t health_sensor_read(health_observation_t *imu,
                            health_observation_t *mag,
                            health_observation_t *als,
                            bool *imu_available);

#endif
