#ifndef MOTION_H
#define MOTION_H

/* motion.h - attitude, position / speed and tracker state (Kira).
 * Called ONLY from imu_thread, so its variables need no mutex:
 * one thread writes them, and the results go to app.c through
 * fsm_update_motion_data() / fsm_set_tracker_state(), which have the mutex. */

#include <stdbool.h>
#include <stdint.h>
#include "app.h"

typedef struct {
    float x, y, z;             /* position, m (from the start-up point)   */
    float vx, vy, vz;          /* speed, m/s                              */
    float roll, pitch, yaw;    /* angles, deg (0 at start-up)             */
} motion_t;

/* angles + position + speed: one Euler step of dt seconds.
 * still = true when the tracker is IDLE: the speed is set to 0 (stops the drift) */
void motion_update(const float acc[3], const float gyro[3], float dt, bool still);

/* copy of the latest estimate */
void motion_get(motion_t *out);

/* IDLE / FLYING / PROBLEM from the IMU values and the error flags.
 * *impact = true while an impact / free fall / big tilt is being reported */
tracker_state_t tracker_update(const float acc[3], const float gyro[3], bool imu_ok,
                               uint16_t flags, int64_t now_ms, bool *impact);

#endif
