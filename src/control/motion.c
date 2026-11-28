/* motion.c - attitude (SR4), local position / speed (spec 2.4.9) and
 * tracker state IDLE / FLYING / PROBLEM (NM5). Called by imu_thread every
 * IMU sample (20 ms in NORMAL / SIMU). Only that thread uses these variables. */
#include <math.h>
#include "motion.h"

#define G          9.81f                    /* gravity, m/s2 */
#define DEG2RAD    (3.14159265f / 180.0f)
#define RAD2DEG    (180.0f / 3.14159265f)

/* ---------------- tracker state thresholds (NM5: our choice + why) ---------------- */
#define IMPACT_G         3.0f    /* |a| > 3 g: a hit or crash. Moving it by hand stays under 2 g */
#define FREEFALL_G       0.3f    /* |a| < 0.3 g: falling (at rest |a| = 1 g) ...           */
#define FREEFALL_MS      200     /* ... for 200 ms (10 samples), so one bad sample is not a fall */
#define TILT_DEG         70.0f   /* more than 70 deg from flat: on its side or upside down ... */
#define TILT_MS          1000    /* ... for 1 s, so a quick turn is not a problem */
#define MOVE_ACC         1.5f    /* | |a| - g | > 1.5 m/s2: it is being moved ...          */
#define MOVE_GYRO        20.0f   /* ... or |w| > 20 deg/s: it is turning (noise is < 2 deg/s) */
#define MOVE_JERK        2.0f    /* ... or the acceleration changed > 2 m/s2 since the last sample:
                                  * a sideways push barely changes |a|, but it changes the vector */
#define CALM_MS          2000    /* 2 s with no movement: back to IDLE (no flicker)          */
#define PROBLEM_HOLD_MS  10000   /* after an impact / fall / tilt: PROBLEM for 10 s          */
#define SENSOR_FAIL_MS   3000    /* a sensor error for 3 s = persistent -> PROBLEM           */
#define ACC_DEADBAND     0.3f    /* m/s2: smaller world acceleration = noise, use 0          */

static motion_t m;                     /* the estimate: everything starts at 0 (SR4) */

/* keep an angle in -180 .. +180 deg */
static float wrap180(float a)
{
    while (a > 180.0f)  { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

/* small values are noise: integrating them would make the position drift */
static float deadband(float v)
{
    return (fabsf(v) < ACC_DEADBAND) ? 0.0f : v;
}

void motion_update(const float acc[3], const float gyro[3], float dt, bool still)
{
    /* 1. angles (SR4): angle = angle + angular speed x time (Euler).
     *    roll turns around X, pitch around Y, yaw around Z */
    m.roll  = wrap180(m.roll  + gyro[0] * dt);
    m.pitch = wrap180(m.pitch + gyro[1] * dt);
    m.yaw   = wrap180(m.yaw   + gyro[2] * dt);

    /* 2. turn the acceleration from the sensor axes to the world axes,
     *    using the angles (rotation Z-Y-X: yaw, then pitch, then roll) */
    float sr = sinf(m.roll * DEG2RAD),  cr = cosf(m.roll * DEG2RAD);
    float sp = sinf(m.pitch * DEG2RAD), cp = cosf(m.pitch * DEG2RAD);
    float sy = sinf(m.yaw * DEG2RAD),   cy = cosf(m.yaw * DEG2RAD);

    float wx = cy * cp * acc[0] + (cy * sp * sr - sy * cr) * acc[1] + (cy * sp * cr + sy * sr) * acc[2];
    float wy = sy * cp * acc[0] + (sy * sp * sr + cy * cr) * acc[1] + (sy * sp * cr - cy * sr) * acc[2];
    float wz = -sp * acc[0]     + cp * sr * acc[1]                  + cp * cr * acc[2];

    /* 3. remove gravity: at rest the world Z axis measures +9.81 */
    wz = wz - G;

    /* 4. speed = speed + acceleration x time; when IDLE the drone is not
     *    moving, so we force the speed to 0 (stops most of the drift) */
    if (still) {
        m.vx = 0.0f;
        m.vy = 0.0f;
        m.vz = 0.0f;
    } else {
        m.vx += deadband(wx) * dt;
        m.vy += deadband(wy) * dt;
        m.vz += deadband(wz) * dt;
    }

    /* 5. position = position + speed x time (Z up = height above the start point) */
    m.x += m.vx * dt;
    m.y += m.vy * dt;
    m.z += m.vz * dt;
}

void motion_get(motion_t *out)
{
    *out = m;
}

/* ---------------- tracker state (NM5) ---------------- */
static int64_t last_move_ms     = 0;    /* last time we saw movement */
static int64_t freefall_from_ms = -1;   /* -1 = not falling */
static int64_t tilt_from_ms     = -1;   /* -1 = not tilted */
static int64_t problem_until_ms = 0;    /* PROBLEM is held until this time */
static int64_t fail_from_ms     = -1;   /* -1 = all sensors OK */
static float   prev_acc[3]      = {0.0f, 0.0f, G};   /* previous sample, for the jerk test */

tracker_state_t tracker_update(const float acc[3], const float gyro[3], bool imu_ok,
                               uint16_t flags, int64_t now_ms, bool *impact)
{
    bool event = false;

    if (imu_ok) {
        float a = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);    /* |a| m/s2 */
        float w = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]); /* |w| deg/s */

        /* impact: a very big acceleration, even for one sample */
        if (a > IMPACT_G * G) {
            event = true;
        }

        /* free fall: almost no acceleration for 200 ms */
        if (a < FREEFALL_G * G) {
            if (freefall_from_ms < 0) {
                freefall_from_ms = now_ms;
            }
            if (now_ms - freefall_from_ms >= FREEFALL_MS) {
                event = true;
            }
        } else {
            freefall_from_ms = -1;
        }

        /* tilt from the accelerometer (gravity direction, does not drift):
         * angle between the sensor Z axis and vertical */
        if (a > 1.0f) {
            float c = acc[2] / a;
            if (c > 1.0f)  { c = 1.0f; }
            if (c < -1.0f) { c = -1.0f; }
            float tilt = acosf(c) * RAD2DEG;
            if (tilt > TILT_DEG) {
                if (tilt_from_ms < 0) {
                    tilt_from_ms = now_ms;
                }
                if (now_ms - tilt_from_ms >= TILT_MS) {
                    event = true;
                }
            } else {
                tilt_from_ms = -1;
            }
        }

        /* moving? (for IDLE / FLYING) */
        float dx = acc[0] - prev_acc[0], dy = acc[1] - prev_acc[1], dz = acc[2] - prev_acc[2];
        float jerk = sqrtf(dx * dx + dy * dy + dz * dz);
        if (fabsf(a - G) > MOVE_ACC || w > MOVE_GYRO || jerk > MOVE_JERK) {
            last_move_ms = now_ms;
        }
        prev_acc[0] = acc[0];
        prev_acc[1] = acc[1];
        prev_acc[2] = acc[2];
    }

    if (event) {
        problem_until_ms = now_ms + PROBLEM_HOLD_MS;   /* hold PROBLEM for 10 s */
    }
    *impact = (now_ms < problem_until_ms);

    /* persistent sensor error: IMU, LDR or Si7021 flag on for 3 s.
     * GPS (0x0002) is NOT checked: no fix alone is never a PROBLEM (NM5) */
    if (flags & (FLAG_IMU_ERR | FLAG_LDR_ERR | FLAG_SI_ERR)) {
        if (fail_from_ms < 0) {
            fail_from_ms = now_ms;
        }
    } else {
        fail_from_ms = -1;
    }
    bool sensor_problem = (fail_from_ms >= 0) && (now_ms - fail_from_ms >= SENSOR_FAIL_MS);

    /* PROBLEM first (it has precedence), then FLYING, else IDLE */
    if (*impact || sensor_problem) {
        return TRACKER_STATE_PROBLEM;
    }
    if (now_ms - last_move_ms < CALM_MS) {
        return TRACKER_STATE_FLYING;
    }
    return TRACKER_STATE_IDLE;
}
