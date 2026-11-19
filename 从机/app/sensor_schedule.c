#include "sensor_schedule.h"
#include "app_error.h"
#include "app_timer.h"
#include "app_util_platform.h"
#include "dynamic.h"

APP_TIMER_DEF(m_report_timer);
APP_TIMER_DEF(m_sample_timer);
APP_TIMER_DEF(m_transition_timer);
volatile uint8_t g_sensor_state = SENSOR_STARTUP;
static volatile uint32_t m_requests;
static volatile bool m_report_due;

static void report_due(void *context)
{
    (void)context;
    m_report_due = true;
}

static void sample_due(void *context)
{
    (void)context;
    if (g_sensor_state == SENSOR_RUNNING && m_requests < UINT32_MAX) m_requests++;
}

static void transition_due(void *context)
{
    (void)context;
    m_requests = 1u;
}

void sensor_schedule_init(void)
{
    APP_ERROR_CHECK(app_timer_create(&m_report_timer, APP_TIMER_MODE_REPEATED, report_due));
    APP_ERROR_CHECK(app_timer_create(&m_sample_timer, APP_TIMER_MODE_REPEATED, sample_due));
    APP_ERROR_CHECK(app_timer_create(&m_transition_timer, APP_TIMER_MODE_SINGLE_SHOT, transition_due));
}

/* Main owns transitions. A non-running state is entered after its predecessor's
 * one-shot has fired, or directly after stopping the sampling timer on I/O error. */
void sensor_schedule_enter(sensor_state_t state)
{
    if (g_sensor_state == SENSOR_RUNNING) APP_ERROR_CHECK(app_timer_stop(m_sample_timer));
    CRITICAL_REGION_ENTER();
    g_sensor_state = (uint8_t)state;
    m_requests = 0;
    CRITICAL_REGION_EXIT();

    switch (state)
    {
        case SENSOR_RUNNING:
            APP_ERROR_CHECK(app_timer_start(m_sample_timer, APP_TIMER_TICKS(DYNAMIC_SAMPLE_INTERVAL_MS), NULL));
            break;
        case SENSOR_STARTUP:
            APP_ERROR_CHECK(app_timer_start(m_report_timer, APP_TIMER_TICKS(1000), NULL));
            APP_ERROR_CHECK(app_timer_start(m_transition_timer, APP_TIMER_TICKS(2000), NULL));
            break;
        case SENSOR_RETRY:
            APP_ERROR_CHECK(app_timer_start(m_transition_timer, APP_TIMER_TICKS(1000), NULL));
            break;
        case SENSOR_SETTLING:
            APP_ERROR_CHECK(app_timer_start(m_transition_timer, APP_TIMER_TICKS(100), NULL));
            break;
    }
}

bool sensor_schedule_pending(void)
{
    return m_requests != 0 || m_report_due;
}

uint32_t sensor_schedule_take(void)
{
    uint32_t count;
    if (!m_requests) return 0;
    CRITICAL_REGION_ENTER();
    count = m_requests;
    m_requests = 0;
    CRITICAL_REGION_EXIT();
    return count;
}

bool sensor_schedule_take_report(void)
{
    if (!m_report_due) return false;
    /* Main is the only consumer. Coalesce overdue ticks into one current report. */
    m_report_due = false;
    return true;
}
