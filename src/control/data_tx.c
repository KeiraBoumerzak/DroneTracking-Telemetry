/* data_tx.c - sends / prints the telemetry depending on the mode (Adrian):
 * TEST every 2 s, NORMAL every 5 s (+ statistics every 30 s),
 * SIMU every 100 ms (frames for the simulator, nothing else: GR5).
 * This is the only thread that prints, so the outputs never mix. */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <math.h>               /* isnan() for clamp */
#include <stdio.h>              /* snprintf for the SIMU frame */
#include "app.h"
#include "stats.h"

#define TX_STACK_SIZE 3072      /* printk / snprintf with floats + 240-byte frame buffer */
#define TX_PRIORITY   8

#define TEST_PERIOD_MS   2000
#define NORMAL_PERIOD_MS 5000
#define SIMU_PERIOD_MS    100

/* tracker state as the 8 characters of the frame */
static const char *state_text(tracker_state_t s)
{
    switch (s) {
    case TRACKER_STATE_FLYING:  return "FLYING__";
    case TRACKER_STATE_PROBLEM: return "PROBLEM_";
    default:                    return "IDLE____";
    }
}

/* readable warnings for every error flag (TEST and NORMAL only: TM6 allows
 * diagnostic text there; in SIMU only frames are printed, GR5).
 * So when a wire is removed, the user sees WHAT is wrong, not only a number. */
static void print_warnings(const TelemetryPacket *p)
{
    if (p->flags & FLAG_IMU_ERR) {
        printk(" WARNING: MPU6050 not responding - check its wires (SDA D14, SCL D15, VCC, GND)\n");
    }
    if (p->flags & FLAG_SI_ERR) {
        printk(" WARNING: Si7021 not responding - check its wires (SDA D14, SCL D15, VCC, GND)\n");
    }
    if (p->flags & FLAG_LDR_ERR) {
        printk(" WARNING: LDR value invalid - check the wire on A0\n");
    }
    if (p->flags & FLAG_GPS_NOFIX) {
        if (p->sats == 0 && !p->utc_ok) {
            printk(" WARNING: GPS silent - check its wire (GPS TX -> D0) or wait for satellites\n");
        } else {
            printk(" INFO   : GPS has no fix yet (%u satellites) - last position kept\n", p->sats);
        }
    }
    if (p->flags & FLAG_IMPACT) {
        printk(" WARNING: impact / free fall / big tilt detected\n");
    }
    if (p->flags & FLAG_CAL_PEND) {
        printk(" WARNING: IMU calibration pending - keep the board still and flat\n");
    }
    if (p->state == TRACKER_STATE_PROBLEM) {
        printk(" WARNING: tracker state PROBLEM\n");
    }
}

/* print all values of the packet (used by TEST and NORMAL) */
static void print_packet(const TelemetryPacket *p)
{
    printk(" GPS  : fix %u | sats %u | lat %.6f | lon %.6f | alt %.1f m\n",
           p->fix, p->sats, p->lat, p->lon, (double)p->alt);
    if (p->utc_ok) {
        printk(" TIME : %02u:%02u:%02u UTC\n", p->utc_h, p->utc_m, p->utc_s);
    } else {
        printk(" TIME : --:--:-- (no GPS time yet)\n");
    }
    printk(" acc  [m/s2]  X: %+6.2f | Y: %+6.2f | Z: %+6.2f\n",
           (double)p->ax, (double)p->ay, (double)p->az);
    printk(" gyro [deg/s] X: %+6.1f | Y: %+6.1f | Z: %+6.1f\n",
           (double)p->gx, (double)p->gy, (double)p->gz);
    printk(" temp : %+5.1f C | hum: %5.1f %% | light: %5.1f %%\n",
           (double)p->temp, (double)p->hum, (double)p->light);
    printk(" ATT  : roll %+7.2f | pitch %+7.2f | yaw %+7.2f deg\n",
           (double)p->roll, (double)p->pitch, (double)p->yaw);
    printk(" POS  : x %+8.2f | y %+8.2f | z %+8.2f m\n",
           (double)p->x, (double)p->y, (double)p->z);
    printk(" VEL  : vx %+7.2f | vy %+7.2f | vz %+7.2f m/s\n",
           (double)p->vx, (double)p->vy, (double)p->vz);
    printk(" STATE: %s | flags: 0x%04X\n", state_text(p->state), p->flags);
    print_warnings(p);
}

/* print the 30 s statistics (NORMAL, spec NM4) */
static void print_stats(const Stats *s)
{
    printk("\n------- STATISTICS (last 30 s) -------\n");
    printk("            mean      min      max\n");
    printk(" acc   %8.2f %8.2f %8.2f  m/s2\n",
           (double)s->accel.mean, (double)s->accel.min, (double)s->accel.max);
    printk(" gyro  %8.1f %8.1f %8.1f  deg/s\n",
           (double)s->angVel.mean, (double)s->angVel.min, (double)s->angVel.max);
    printk(" temp  %8.1f %8.1f %8.1f  C\n",
           (double)s->temp.mean, (double)s->temp.min, (double)s->temp.max);
    printk(" hum   %8.1f %8.1f %8.1f  %%\n",
           (double)s->hum.mean, (double)s->hum.min, (double)s->hum.max);
    printk(" light %8.1f %8.1f %8.1f  %%\n",
           (double)s->light.mean, (double)s->light.min, (double)s->light.max);
}

/* tracker state as plain text for TEST (the SIMU frame uses the 8-char "FLYING__" form) */
static const char *status_text(tracker_state_t s)
{
    switch (s) {
    case TRACKER_STATE_FLYING:  return "FLYING";
    case TRACKER_STATE_PROBLEM: return "PROBLEM";
    default:                    return "IDLE";
    }
}

/* TEST MODE output, every 2 s (TM2, TM3), in the layout of the spec example (Section 2.3.1).
 * TM5 asks for: converted MPU6050 values, GPS status + position, light, temperature,
 * humidity and the detected status -> one line each, always the same order.
 * Format codes:  %+  = always print the sign (+ or -)
 *                0N  = total width N, filled with zeros on the left
 *                .2f = 2 decimals
 *   e.g. %+07.2f with -0.12  -> "-000.12"  (7 characters: sign, 3 digits, point, 2 decimals)
 *        %+010.6f with 40.389462 -> "+40.389462"
 *        %02u with 8 -> "08" */
static void send_test_data(const TelemetryPacket *p)
{
    printk("\nMODE: TEST\n");

    /* GPS: fix 0/1/2, satellites, position in decimal degrees (S/W negative), altitude, UTC time.
     * Without a GPS time yet (indoors, just started) we print --:--:-- instead of a fake 00:00:00 */
    if (p->utc_ok) {
        printk("GPS: fix=%u sats=%02u lat=%+010.6f lon=%+011.6f alt=%+08.1f m time=%02u:%02u:%02u\n",
               p->fix, p->sats, p->lat, p->lon, (double)p->alt,
               p->utc_h, p->utc_m, p->utc_s);
    } else {
        printk("GPS: fix=%u sats=%02u lat=%+010.6f lon=%+011.6f alt=%+08.1f m time=--:--:--\n",
               p->fix, p->sats, p->lat, p->lon, (double)p->alt);
    }

    /* MPU6050 already converted in sensors.c: counts / 8192 x 9.81 -> m/s2, counts / 65.5 -> deg/s.
     * Flat and still: ax ~ 0, ay ~ 0, az ~ +9.81 (gravity), gyro ~ 0 after calibration */
    printk("IMU: ax=%+07.2f m/s2 ay=%+07.2f m/s2 az=%+07.2f m/s2\n",
           (double)p->ax, (double)p->ay, (double)p->az);
    printk("IMU: gx=%+07.1f deg/s gy=%+07.1f deg/s gz=%+07.1f deg/s\n",
           (double)p->gx, (double)p->gy, (double)p->gz);

    /* attitude = gyro integrated (angle += w x dt). Note: the integration runs only at 20 ms
     * (NORMAL / SIMU); in TEST the IMU is read every 2 s, so these are the last computed angles */
    printk("ATT: roll=%+07.2f deg pitch=%+07.2f deg yaw=%+07.2f deg\n",
           (double)p->roll, (double)p->pitch, (double)p->yaw);

    /* light 0..100 % from the two-point calibration (3900 raw -> 0 %, 120 raw -> 100 %) */
    printk("LIGHT: %05.1f %%\n", (double)p->light);

    /* Si7021: datasheet formulas -> deg C and % RH */
    printk("ENV: temp=%+06.1f C hum=%05.1f %%\n", (double)p->temp, (double)p->hum);

    /* detected tracker status: IDLE / FLYING / PROBLEM (PROBLEM has precedence, motion.c) */
    printk("STATUS: %s\n", status_text(p->state));

    /* TM6: human-readable diagnostics are allowed in TEST -> flags + what is wrong (TM1) */
    printk("FLAGS: 0x%04X\n", p->flags);
    print_warnings(p);
}

static void send_normal_data(const TelemetryPacket *packet)
{
    Stats s;

    printk("\n=========== NORMAL ===========\n");
    print_packet(packet);

    /* new 30 s results ready? (true only once per window) */
    if (math_get_stats(&s)) {
        print_stats(&s);
    }
}

/* ===================== SIMU frame (spec 2.4, Table 3) ===================== */
/* $SIMU1,SEQ,TMS,GF,SAT,LAT,LON,ALT,X,Y,Z,VX,VY,VZ,ROLL,PITCH,YAW,
 *  AX,AY,AZ,GX,GY,GZ,LIGHT,TEMP,HUM,STATE,FLAGS*CS\r\n   = 221 characters */

/* keep a value inside the range that fits its fixed width */
/* keep a value inside its field width (spec Table 3), so the frame length never changes.
 * NaN ("not a number", e.g. 0/0) is neither < lo nor > hi, so without this check printf
 * would write " -nan" -> forbidden by 2.4.2 and the frame length changes. NaN -> 0 (or lo).
 * inf is handled by the normal checks (+inf > hi -> hi). */
static double clamp(double v, double lo, double hi)
{
    if (isnan(v)) return (lo <= 0.0 && hi >= 0.0) ? 0.0 : lo;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint16_t simu_seq = 0;   /* frame number 00000..65535, goes back to 0 by itself */

static void send_simu_data(const TelemetryPacket *p)
{
    char frame[240];
    unsigned int gf  = (p->fix > 0) ? 1 : 0;                    /* GF: 0 = no fix, 1 = valid fix (spec) */
    unsigned int sat = gf ? (p->sats > 99 ? 99 : p->sats) : 0;  /* no fix -> 00 (spec 2.4.9) */

    /* everything between '$' and '*' (this part is used for the checksum) */
    int len = snprintf(frame + 1, sizeof(frame) - 1,
        "SIMU1,%05u,%010u,%01u,%02u,%+010.6f,%+011.6f,%+08.1f,"
        "%+08.2f,%+08.2f,%+08.2f,%+07.2f,%+07.2f,%+07.2f,"
        "%+07.2f,%+07.2f,%+07.2f,%+07.2f,%+07.2f,%+07.2f,"
        "%+07.1f,%+07.1f,%+07.1f,%05.1f,%+06.1f,%05.1f,%s,%04X",
        (unsigned int)simu_seq,                          /* SEQ   */
        (unsigned int)k_uptime_get_32(),                 /* TMS: ms since boot */
        gf, sat,                                         /* GF, SAT */
        clamp(p->lat, -90.0, 90.0),
        clamp(p->lon, -180.0, 180.0),
        clamp(p->alt, -99999.9, 99999.9),
        clamp(p->x, -9999.99, 9999.99),                  /* X, Y, Z m (from motion.c) */
        clamp(p->y, -9999.99, 9999.99),
        clamp(p->z, -9999.99, 9999.99),
        clamp(p->vx, -999.99, 999.99),                   /* VX, VY, VZ m/s */
        clamp(p->vy, -999.99, 999.99),
        clamp(p->vz, -999.99, 999.99),
        clamp(p->roll, -999.99, 999.99),                 /* ROLL, PITCH, YAW deg */
        clamp(p->pitch, -999.99, 999.99),
        clamp(p->yaw, -999.99, 999.99),
        clamp(p->ax, -999.99, 999.99),                   /* AX, AY, AZ m/s2 */
        clamp(p->ay, -999.99, 999.99),
        clamp(p->az, -999.99, 999.99),
        clamp(p->gx, -9999.9, 9999.9),                   /* GX, GY, GZ deg/s */
        clamp(p->gy, -9999.9, 9999.9),
        clamp(p->gz, -9999.9, 9999.9),
        clamp(p->light, 0.0, 100.0),                     /* LIGHT % */
        clamp(p->temp, -99.9, 999.9),                    /* TEMP C  */
        clamp(p->hum, 0.0, 100.0),                       /* HUM %   */
        state_text(p->state),                            /* STATE   */
        (unsigned int)(p->flags & 0x00FF));              /* FLAGS (bits 8-15 reserved = 0) */

    /* 2.4.2: total frame = 221 characters = '$' (1) + this part (215) + "*CS" (3) + "\r\n" (2).
     * With the clamps every field has its exact width, so the part MUST be 215 characters.
     * Anything else = a bug -> never send a broken frame (the next one comes 100 ms later). */
    if (len != 215) {
        return;
    }

    /* checksum: XOR of every character between '$' and '*' (spec 2.4.7) */
    uint8_t cs = 0;
    for (int i = 1; i <= len; i++) {
        cs = cs ^ (uint8_t)frame[i];
    }
    frame[0] = '$';
    snprintf(frame + 1 + len, sizeof(frame) - 1 - len, "*%02X\r\n", cs);

    printk("%s", frame);
    simu_seq++;
}

static void data_tx_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    TelemetryPacket packet;
    uint32_t period_ms = TEST_PERIOD_MS;    /* start value, so it is never empty */
    int64_t wake_time = k_uptime_get();     /* time now, in ms */

    while (1)
    {
        state_t state = fsm_get_state();

        switch (state) {
        case STATE_TEST:
            period_ms = TEST_PERIOD_MS;
            break;
        case STATE_NORMAL:
            period_ms = NORMAL_PERIOD_MS;
            break;
        case STATE_SIMU:
            period_ms = SIMU_PERIOD_MS;
            break;
        default:
            break;
        }

        if (fsm_get_telemetry(&packet))     /* copy of the shared packet (mutex inside) */
        {
            switch (state)
            {
                case STATE_TEST:
                    send_test_data(&packet);
                    break;
                case STATE_NORMAL:
                    send_normal_data(&packet);
                    break;
                case STATE_SIMU:
                    send_simu_data(&packet);
                    break;
                default:
                    break;
            }
        }

        /* sleep until an exact time (like the sensor threads), so SIMU is
         * exactly 10 frames per second and does not drift (GR6: CPU free) */
        wake_time = wake_time + period_ms;
        if (wake_time < k_uptime_get()) {
            wake_time = k_uptime_get();     /* after a mode change: don't try to catch up */
        }
        k_sleep(K_TIMEOUT_ABS_MS(wake_time));

        /* woken EARLY by the FSM (k_wakeup after a mode change)? Then wake_time is
         * still in the future and the next "wake_time + period" would add the new
         * period on top of the OLD deadline (e.g. up to 5 s + 100 ms when NORMAL ->
         * SIMU). Re-start the schedule from now: the new mode prints immediately
         * and then keeps its exact rhythm (100 ms / 2 s / 5 s) from here. */
        if (k_uptime_get() < wake_time) {
            wake_time = k_uptime_get();
        }
    }
}

K_THREAD_DEFINE(data_tx_tid,
                TX_STACK_SIZE,
                data_tx_thread,
                NULL, NULL, NULL,
                TX_PRIORITY,
                0,
                0);
