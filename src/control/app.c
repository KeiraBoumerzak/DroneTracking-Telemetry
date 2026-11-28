/* app.c - the FSM (TEST -> NORMAL -> SIMU, changed by button B1) and the
 * shared telemetry packet. Every thread writes / reads the packet only
 * through the functions below, protected by fsm_mutex. */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "button_handler.h"
#include <zephyr/sys/printk.h>
#include "app.h"
#include "rgb.h"

#define FSM_STACK_SIZE 1024
#define FSM_PRIORITY   7
#define TEST_TIMER 2000
#define NORMAL_TIMER_GPS 1000

static state_t current_state = STATE_TEST;

/* at start-up nothing is measured yet, so all error flags are on.
 * Each sensor clears its own flag with its first good value.
 * 0x0040 and 0x0080 stay on: our position comes only from the IMU (no GPS
 * correction) and yaw has no absolute reference (no magnetometer). */
static TelemetryPacket data = {
    .state = TRACKER_STATE_IDLE,
    .flags = FLAG_IMU_ERR | FLAG_GPS_NOFIX | FLAG_LDR_ERR | FLAG_SI_ERR |
             FLAG_CAL_PEND | FLAG_INERTIAL | FLAG_YAW_BAD,
};

/* NORMAL: the LED shows the tracker state (NM6) */
static void led_for_state(tracker_state_t s)
{
    switch (s) {
    case TRACKER_STATE_FLYING:  rgb_set(1, 1, 0); break;   /* yellow */
    case TRACKER_STATE_PROBLEM: rgb_set(1, 0, 0); break;   /* red    */
    default:                    rgb_set(0, 1, 0); break;   /* green  */
    }
}

K_MUTEX_DEFINE(fsm_mutex);

extern struct k_timer gps_timer;
                
int fsm_init(void)
{
    current_state = STATE_TEST;


    //printk("[MODE] System TEST\n");

    return 0;
}

static bool fsm_state_compare(state_t next_state)
{
    if(current_state == next_state)
    {
        return true;
    } else
    {
        return false;
    }
}

static void fsm_start_test(void)
{
    k_timer_start(&gps_timer, K_MSEC(TEST_TIMER), K_MSEC(TEST_TIMER));
    rgb_set(0, 0, 1);    /* TEST: blue */
}

static void fsm_start_normal(void)
{
    k_timer_start(&gps_timer, K_MSEC(NORMAL_TIMER_GPS), K_MSEC(NORMAL_TIMER_GPS));
    tracker_state_t s;
    k_mutex_lock(&fsm_mutex, K_FOREVER);
    s = data.state;
    k_mutex_unlock(&fsm_mutex);
    led_for_state(s);    /* NORMAL: green IDLE, yellow FLYING, red PROBLEM */
}

static void fsm_start_simu(void)
{
    k_timer_start(&gps_timer, K_MSEC(NORMAL_TIMER_GPS), K_MSEC(NORMAL_TIMER_GPS));
    rgb_set(1, 0, 1);    /* SIMU: magenta*/
}

/* the two threads whose period depends on the mode (defined with K_THREAD_DEFINE
 * in sensors.c and data_tx.c; K_THREAD_DEFINE creates a global "const k_tid_t") */
extern const k_tid_t imu_id;
extern const k_tid_t data_tx_tid;

static void fsm_change_state()
{
    state_t before = current_state;   /* to know if the mode really changed */
    state_t next_state = current_state;

    switch (current_state)
    {
        case STATE_TEST:
            //printk("[FSM] TEST --> NORMAL\n");
            next_state = STATE_NORMAL;
            if(!fsm_state_compare(next_state))
            {
                current_state = next_state;
                fsm_start_normal();
            }
            break;

        case STATE_NORMAL:
            //printk("[FSM] NORMAL --> SIMU\n");
            next_state = STATE_SIMU;
            if(!fsm_state_compare(next_state))
            {
                current_state = next_state;
                fsm_start_simu();
            }
        break;
            
        case STATE_SIMU:
            //printk("[FSM] SIMU --> TEST\n");
            next_state = STATE_TEST;
            if(!fsm_state_compare(next_state))
            {
                current_state = next_state;
                fsm_start_test();
            }
            break;
    }

    /* Mode change must take effect at once (self-review: "mode change not immediate").
     * Before: the IMU and data_tx noticed the new mode only at their next wake-up,
     * e.g. up to 5 s later when leaving NORMAL (data_tx was sleeping 5 s), so the first
     * SIMU frame could come 5 s after the button press.
     * k_wakeup() ends a thread's k_sleep() early. If the thread is not sleeping
     * (busy, or waiting on the mutex), it has no effect - so it is always safe.
     * The threads then re-read the mode and re-start their timing from "now". */
    if (current_state != before) {
        k_wakeup(imu_id);
        k_wakeup(data_tx_tid);
    }
}

void fsm_thread(void *p1, void *p2, void *p3) {
    
    
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (1)
    {
    k_sem_take(&button_sem,K_FOREVER);

    fsm_change_state();
    }
}

K_THREAD_DEFINE(fsm_tid,
                FSM_STACK_SIZE,
                fsm_thread,
                NULL, NULL, NULL,
                FSM_PRIORITY,
                0,
                0);

void fsm_update_gps_data(uint8_t fix, uint8_t sats, double lat, double lon, float alt) {
    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0)
    {
        data.fix = fix;
        data.sats = sats;
        if (fix > 0)        /* 1 = GPS, 2 = DGPS: both are a valid fix */
        {
            data.lat = lat;
            data.lon = lon;
            data.alt = alt;
            data.flags &= ~FLAG_GPS_NOFIX;
        } else
        {
            data.flags |= FLAG_GPS_NOFIX;   /* no fix: keep the last good position */
        }
        k_mutex_unlock(&fsm_mutex);
    }
}

/* GPS UTC time (SR1): ok = false when the GPS has no time yet or is silent */
void fsm_update_gps_time(bool ok, uint8_t h, uint8_t m, uint8_t s)
{
    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        data.utc_ok = ok;
        if (ok) {
            data.utc_h = h;
            data.utc_m = m;
            data.utc_s = s;
        }
        k_mutex_unlock(&fsm_mutex);
    }
}

void fsm_update_environment_data(float light, float temp, float hum) {
    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        data.light = light;
        data.temp = temp;
        data.hum = hum;
        k_mutex_unlock(&fsm_mutex);
    }
}

void fsm_update_imu_data(float ax, float ay, float az, float gx, float gy, float gz) {
    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        data.ax = ax;
        data.ay = ay;
        data.az = az;
        
        data.gx = gx;
        data.gy = gy;
        data.gz = gz;
        k_mutex_unlock(&fsm_mutex);
    }
}

/* angles, position and speed from motion.c (imu_thread) */
void fsm_update_motion_data(float x, float y, float z, float vx, float vy, float vz,
                            float roll, float pitch, float yaw)
{
    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        data.x = x;   data.y = y;   data.z = z;
        data.vx = vx; data.vy = vy; data.vz = vz;
        data.roll = roll; data.pitch = pitch; data.yaw = yaw;
        k_mutex_unlock(&fsm_mutex);
    }
}

/* tracker state from motion.c; in NORMAL the LED follows it (NM6).
 * In TEST (blue) and SIMU (magenta, SM7) the LED shows the mode instead. */
void fsm_set_tracker_state(tracker_state_t s)
{
    bool changed = false;

    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        changed = (data.state != s);
        data.state = s;
        k_mutex_unlock(&fsm_mutex);
    }
    if (changed && current_state == STATE_NORMAL) {
        led_for_state(s);
    }
}

uint16_t fsm_get_flags(void)
{
    uint16_t f = 0;

    if (k_mutex_lock(&fsm_mutex, K_FOREVER) == 0) {
        f = data.flags;
        k_mutex_unlock(&fsm_mutex);
    }
    return f;
}

/* ---------- immediate alerts (professor's feedback) ----------
 * Before: a removed wire was only reported inside the next periodic report (up to 5 s later
 * in NORMAL), so the alert could be missed. Now the moment a sensor flag turns ON we print
 * one ALERT line, and when it turns OFF again one OK line - only in TEST and NORMAL
 * (human-readable modes). In SIMU nothing extra is ever printed (SM6 / GR5): the problem is
 * reported only through the FLAGS field of the frame. */
#define ALERT_FLAGS (FLAG_IMU_ERR | FLAG_SI_ERR | FLAG_LDR_ERR | FLAG_IMPACT)
static uint16_t alerted = 0;   /* flags for which an ALERT was printed (so OK is printed only after an ALERT,
                                * and nothing is printed at boot, when the flags start ON) */

static const char *alert_text(uint16_t flag)
{
    switch (flag) {
    case FLAG_IMU_ERR: return "MPU6050 disconnected / not responding (check SDA D14, SCL D15, VCC, GND)";
    case FLAG_SI_ERR:  return "Si7021 disconnected / not responding (check SDA D14, SCL D15, VCC, GND)";
    case FLAG_LDR_ERR: return "LDR wire open or shorted (check A0)";
    case FLAG_IMPACT:  return "impact / free fall / big tilt detected";
    default:           return "unknown";
    }
}

/* set or clear one error flag (protected by the mutex, like the other functions) */
void fsm_set_flag(uint16_t flag, bool error)
{
    uint16_t before = 0;

    if (k_mutex_lock(&fsm_mutex, K_FOREVER) != 0) {
        return;
    }
    before = data.flags & flag;      /* was this flag already on? */
    if (error) {
        data.flags |= flag;          /* turn the flag on  */
    } else {
        data.flags &= ~flag;         /* turn the flag off */
    }
    k_mutex_unlock(&fsm_mutex);      /* unlock FIRST: printing is slow (~7 ms) and must not hold the lock */

    /* print only on a CHANGE, only for sensor/impact flags, only in TEST or NORMAL */
    if (!(flag & ALERT_FLAGS)) {
        return;
    }
    if (current_state != STATE_TEST && current_state != STATE_NORMAL) {
        return;                      /* SIMU: only frames (SM6) */
    }
    if (error && !before) {                          /* OFF -> ON: problem just appeared */
        printk("\n!!! ALERT [%u ms]: %s\n", k_uptime_get_32(), alert_text(flag));
        alerted |= flag;
    } else if (!error && before && (alerted & flag)) { /* ON -> OFF after an alert: problem solved */
        printk("\n*** OK [%u ms]: %s - back to normal\n", k_uptime_get_32(), alert_text(flag));
        alerted &= ~flag;
    }
}

bool fsm_get_telemetry(TelemetryPacket *out)
{
    if (out == NULL) {
        return false;
    }

    if (k_mutex_lock(&fsm_mutex, K_FOREVER) != 0) {
        return false;
    }

    *out = data;

    k_mutex_unlock(&fsm_mutex);
    return true;
}

state_t fsm_get_state(void)
{
    return current_state;
}
