#ifndef SENSOR_SCHEDULE_H
#define SENSOR_SCHEDULE_H

#include <stdbool.h>
#include <stdint.h>

/* Values are also transmitted in the health frame. */
typedef enum {
    SENSOR_STARTUP = 0, SENSOR_RUNNING = 1, SENSOR_RETRY = 2, SENSOR_SETTLING = 3
} sensor_state_t;

extern volatile uint8_t g_sensor_state;
void sensor_schedule_init(void);
void sensor_schedule_enter(sensor_state_t state);
bool sensor_schedule_pending(void);
bool sensor_schedule_take_report(void);
uint32_t sensor_schedule_take(void);

#endif
