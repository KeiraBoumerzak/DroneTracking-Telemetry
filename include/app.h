#ifndef APP_H
#define APP_H

#include <zephyr/kernel.h>
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    TRACKER_STATE_IDLE,
    TRACKER_STATE_FLYING,
    TRACKER_STATE_PROBLEM
} tracker_state_t;

typedef enum {
    STATE_TEST,
    STATE_NORMAL,
    STATE_SIMU
} state_t;

/* error flags (spec Table 5) */
#define FLAG_IMU_ERR    0x0001   /* MPU6050 not working   */
#define FLAG_GPS_NOFIX  0x0002   /* GPS has no fix        */
#define FLAG_LDR_ERR    0x0004   /* LDR value invalid     */
#define FLAG_SI_ERR     0x0008   /* Si7021 not answering  */
#define FLAG_IMPACT     0x0010   /* impact / free fall / big tilt detected     */
#define FLAG_CAL_PEND   0x0020   /* IMU calibration pending or not valid       */
#define FLAG_INERTIAL   0x0040   /* position + speed from IMU only, no GPS fix */
#define FLAG_YAW_BAD    0x0080   /* yaw not reliable (no magnetometer)         */

typedef struct {
    uint32_t seq;
    uint32_t timestamp_ms;
    uint8_t fix;                  /* GPS */
	uint8_t sats;
	double lat, lon;
	float alt;
    float x, y, z;             /* position, m        */
	float vx, vy, vz;          /* speed, m/s         */
    float roll, pitch, yaw;    /* angles, deg        */
	float ax, ay, az;          /* acceleration, m/s2 */
	float gx, gy, gz;          /* rotation, deg/s    */
	float temp, hum, light;    /* C, %, %            */
    tracker_state_t state;
    uint16_t flags;
    bool utc_ok;                  /* GPS UTC time valid? */
    uint8_t utc_h, utc_m, utc_s;  /* GPS UTC time (SR1)  */
}TelemetryPacket;

void fsm_update_gps_data(uint8_t fix, uint8_t sats, double lat, double lon, float alt);
void fsm_update_gps_time(bool ok, uint8_t h, uint8_t m, uint8_t s);
void fsm_update_environment_data(float light, float temp, float hum);
void fsm_update_imu_data(float ax, float ay, float az, float gx, float gy, float gz);
void fsm_update_motion_data(float x, float y, float z, float vx, float vy, float vz,
                            float roll, float pitch, float yaw);
void fsm_set_tracker_state(tracker_state_t s);   /* also sets the LED in NORMAL */
void fsm_set_flag(uint16_t flag, bool error);   /* error = true: flag on, false: flag off */
uint16_t fsm_get_flags(void);
bool fsm_get_telemetry(TelemetryPacket *out);
state_t fsm_get_state(void);

#endif
