/* stats.c - statistics over the last 30 s (spec NM4): mean / min / max of
 * light, temperature, humidity, |acceleration| and |angular velocity|.
 * The sensor threads add samples; every 30 s a timer wakes the stats thread,
 * which computes the results; data_tx prints them in NORMAL mode. */
#include <zephyr/kernel.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "stats.h"

#define STATS_WINDOW_S 30
#define STATS_STACK_SIZE 1024
#define STATS_THREAD_PRIORITY   9

K_MUTEX_DEFINE(stats_mutex);        /* protects the results      */
K_MUTEX_DEFINE(stats_imu_mutex);    /* protects the IMU sums     */
K_MUTEX_DEFINE(stats_env_mutex);    /* protects the env sums     */

K_SEM_DEFINE(stat_sem, 0, 1);

static Stats stats = {0};
static bool stats_new = false;      /* true when new results are waiting for data_tx */
static StatAccumulator lightAccumulator = {0};
static StatAccumulator tempAccumulator = {0};
static StatAccumulator humAccumulator = {0};
static StatAccumulator accelAccumulator = {0};
static StatAccumulator angVelAccumulator = {0};

/* timer callback (interrupt context): only wakes the stats thread */
static void stat_timer_cb(struct k_timer *timer)
{
    k_sem_give(&stat_sem);
}
K_TIMER_DEFINE(stat_timer, stat_timer_cb, NULL);

float calculate_acceleration(float ax, float ay, float az)
{
    return sqrtf(ax * ax + ay * ay + az * az);
}

float calculate_angular_velocity(float gx, float gy, float gz)
{
    return sqrtf(gx * gx + gy * gy + gz * gz);
}

float calculate_mean(StatAccumulator in)
{
    if (in.count == 0) {
        return 0.0f;                 /* no samples in this window: avoid dividing by 0 */
    }
    return (float)(in.sum / in.count);
}

/* add one value: update min, max, sum and count */
static void accumulate(StatAccumulator *a, float value)
{
    if (a->count == 0) {
        a->min = value;              /* first value of the window */
        a->max = value;
    } else {
        if (value > a->max) {
            a->max = value;
        }
        if (value < a->min) {
            a->min = value;
        }
    }
    a->sum += (double)value;
    a->count += 1;
}

void math_add_imu_sample(float ax, float ay, float az, float gx, float gy, float gz)
{
    if (k_mutex_lock(&stats_imu_mutex, K_FOREVER) == 0)
    {
        accumulate(&accelAccumulator, calculate_acceleration(ax, ay, az));
        accumulate(&angVelAccumulator, calculate_angular_velocity(gx, gy, gz));
        k_mutex_unlock(&stats_imu_mutex);
    }
}

void math_add_env_sample(float light, float temp, float hum)
{
    if (k_mutex_lock(&stats_env_mutex, K_FOREVER) == 0)
    {
        accumulate(&lightAccumulator, light);
        accumulate(&tempAccumulator, temp);
        accumulate(&humAccumulator, hum);
        k_mutex_unlock(&stats_env_mutex);
    }
}

bool math_get_stats(Stats *out)
{
    bool ready = false;

    if (out == NULL) {
        return false;
    }
    if (k_mutex_lock(&stats_mutex, K_FOREVER) != 0) {
        return false;
    }
    if (stats_new) {
        *out = stats;                /* copy the results (not the pointer) */
        stats_new = false;           /* give each result only once */
        ready = true;
    }
    k_mutex_unlock(&stats_mutex);
    return ready;
}

static void stats_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    StatAccumulator aux_light, aux_temp, aux_hum, aux_accel, aux_angVel;

    while (1)
    {
        k_sem_take(&stat_sem, K_FOREVER);    /* sleep until the 30 s timer */

        /* take the sums of the last 30 s and start a new window */
        k_mutex_lock(&stats_imu_mutex, K_FOREVER);
        aux_accel = accelAccumulator;
        aux_angVel = angVelAccumulator;
        accelAccumulator = (StatAccumulator){0};
        angVelAccumulator = (StatAccumulator){0};
        k_mutex_unlock(&stats_imu_mutex);

        k_mutex_lock(&stats_env_mutex, K_FOREVER);
        aux_light = lightAccumulator;
        aux_hum = humAccumulator;
        aux_temp = tempAccumulator;
        lightAccumulator = (StatAccumulator){0};
        humAccumulator = (StatAccumulator){0};
        tempAccumulator = (StatAccumulator){0};
        k_mutex_unlock(&stats_env_mutex);

        Stats result = {0};

        result.accel.max = aux_accel.max;
        result.accel.min = aux_accel.min;
        result.accel.mean = calculate_mean(aux_accel);
        result.angVel.max = aux_angVel.max;
        result.angVel.min = aux_angVel.min;
        result.angVel.mean = calculate_mean(aux_angVel);
        result.light.max = aux_light.max;
        result.light.min = aux_light.min;
        result.light.mean = calculate_mean(aux_light);
        result.hum.max = aux_hum.max;
        result.hum.min = aux_hum.min;
        result.hum.mean = calculate_mean(aux_hum);
        result.temp.max = aux_temp.max;
        result.temp.min = aux_temp.min;
        result.temp.mean = calculate_mean(aux_temp);

        k_mutex_lock(&stats_mutex, K_FOREVER);
        stats = result;
        stats_new = true;            /* data_tx prints it in NORMAL */
        k_mutex_unlock(&stats_mutex);
    }
}

K_THREAD_DEFINE(stats_tid,
                STATS_STACK_SIZE,
                stats_thread_entry,
                NULL, NULL, NULL,
                STATS_THREAD_PRIORITY,
                0,
                0);

int stat_init(void)
{
    k_timer_start(&stat_timer, K_SECONDS(STATS_WINDOW_S), K_SECONDS(STATS_WINDOW_S));
    return 0;
}
