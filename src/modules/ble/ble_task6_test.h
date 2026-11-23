#ifndef SMARTWATCH_BLE_TASK6_TEST_H
#define SMARTWATCH_BLE_TASK6_TEST_H

#include <rtthread.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef RT_USING_FINSH

typedef struct
{
    uint32_t epoch;
    uint8_t conn_idx;
    uint8_t connected;
    uint8_t ready;
    uint8_t advertising;
    uint8_t result_subscribed;
    uint8_t status_subscribed;
    uint8_t result_pending;
    uint8_t status_pending;
    uint8_t assembly;
    uint8_t backend_pending;
    uint16_t highest_id;
    uint32_t calls;
    uint32_t accepted;
    uint32_t invalid;
    uint32_t rejected;
    uint32_t queued;
    uint32_t processing;
    uint32_t succeeded;
    uint32_t failed;
    uint32_t discarded;
    uint32_t duplicates;
    uint32_t old_ids;
    uint32_t assembly_timeouts;
    uint32_t backend_accepted;
    uint32_t terminals;
    uint32_t stale_terminals;
    uint32_t result_attempts;
    uint32_t result_accepted;
    uint32_t result_no_credit;
    uint32_t result_rejected;
    uint32_t result_expired;
    uint32_t status_attempts;
    uint32_t status_accepted;
    uint32_t status_no_credit;
    uint32_t status_rejected;
    rt_tick_t result_wait_ticks;
    rt_tick_t status_interval_ticks;
} watch_ble_task6_sample_t;

void ble_service_task6_sample(watch_ble_task6_sample_t *out);
bool ble_task6_test_hold_credit(uint32_t epoch, rt_tick_t now);
void ble_task6_test_note_status(uint32_t epoch, rt_tick_t submitted_tick);

#endif
#endif
