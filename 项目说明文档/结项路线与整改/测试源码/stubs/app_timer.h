#include <stdint.h>
#define APP_TIMER_TICKS(ms) ((ms)*1000u)
uint32_t app_timer_cnt_get(void);
uint32_t app_timer_cnt_diff_compute(uint32_t now,uint32_t start);
