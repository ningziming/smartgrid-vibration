#include <assert.h>
#include <stdio.h>
#include "app_timer.h"
#include "sensor_schedule.h"

static app_timer_id_t timers[3];
static unsigned timer_count, interrupts;
static uint32_t now;

uint32_t app_timer_create(app_timer_id_t const *id, app_timer_mode_t mode, void (*fn)(void *))
{
    assert(timer_count < 3);
    timers[timer_count++] = *id;
    (*id)->mode = mode;
    (*id)->handler = fn;
    return 0;
}
uint32_t app_timer_start(app_timer_id_t id, uint32_t ticks, void *ctx)
{
    assert(!id->next && !ctx);
    id->interval = ticks;
    id->next = now + ticks;
    return 0;
}
uint32_t app_timer_stop(app_timer_id_t id)
{
    assert(id->next);
    id->next = 0;
    return 0;
}

static void advance_ms(unsigned ms)
{
    unsigned i;
    for (; ms; ms--) {
        now += APP_TIMER_TICKS(1);
        for (i = 0; i < timer_count; i++) {
            app_timer_id_t id = timers[i];
            if (id->next != now) continue;
            id->next = id->mode == APP_TIMER_MODE_REPEATED ? now + id->interval : 0;
            interrupts++;
            id->handler(NULL);
        }
    }
}

int main(void)
{
    sensor_schedule_init();
    sensor_schedule_enter(SENSOR_STARTUP);
    advance_ms(999);
    assert(!interrupts && !sensor_schedule_pending());
    advance_ms(1);
    assert(sensor_schedule_take_report() && !sensor_schedule_take());
    advance_ms(1000);
    assert(interrupts == 3 && sensor_schedule_take_report() && sensor_schedule_take() == 1);
    puts("PASS cold_start_wakes_for_health_and_probe_only");
    sensor_schedule_enter(SENSOR_RETRY);
    advance_ms(999);
    assert(!sensor_schedule_pending());
    advance_ms(1);
    assert(interrupts == 5 && sensor_schedule_take_report() && sensor_schedule_take() == 1);
    puts("PASS fault_retry_and_independent_heartbeat");
    sensor_schedule_enter(SENSOR_SETTLING);
    advance_ms(99);
    assert(!sensor_schedule_pending());
    advance_ms(1);
    assert(sensor_schedule_take() == 1 && interrupts == 6);
    sensor_schedule_enter(SENSOR_RUNNING);
    advance_ms(9);
    assert(!sensor_schedule_pending());
    advance_ms(1);
    assert(sensor_schedule_take() == 1);
    advance_ms(20);
    assert(sensor_schedule_take() == 2 && !sensor_schedule_pending());
    puts("PASS settling_and_nominal_sampling_track_missed_requests");
    advance_ms(10);
    sensor_schedule_enter(SENSOR_RETRY);
    assert(!sensor_schedule_pending());
    advance_ms(999);
    assert(sensor_schedule_take_report() && !sensor_schedule_take());
    advance_ms(1);
    assert(sensor_schedule_take() == 1 && interrupts == 12);
    puts("PASS read_failure_discards_pending_samples_and_stops_fast_timer");
    return 0;
}
