#ifndef MOCK_APP_TIMER_H
#define MOCK_APP_TIMER_H
#include <stdint.h>
#include <stddef.h>
typedef enum { APP_TIMER_MODE_SINGLE_SHOT, APP_TIMER_MODE_REPEATED } app_timer_mode_t;
typedef struct {
    app_timer_mode_t mode;
    void (*handler)(void *);
    uint32_t interval;
    uint32_t next;
} mock_app_timer_t;
typedef mock_app_timer_t *app_timer_id_t;
#define APP_TIMER_DEF(name) static mock_app_timer_t name##_object; static app_timer_id_t const name = &name##_object
#define APP_TIMER_TICKS(ms) ((ms)*1000u)
uint32_t app_timer_create(app_timer_id_t const *, app_timer_mode_t, void (*)(void *));
uint32_t app_timer_start(app_timer_id_t, uint32_t, void *);
uint32_t app_timer_stop(app_timer_id_t);
#endif
