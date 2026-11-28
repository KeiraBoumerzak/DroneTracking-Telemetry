/* data_tx.c - sends / prints the telemetry depending on the mode (Adrian):
 * TEST every 2 s, NORMAL every 5 s, SIMU every 100 ms (frames for the simulator). */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <math.h>
#include "app.h"

#define TX_STACK_SIZE 2048      /* printk with floats needs more stack than 1024 */
#define TX_PRIORITY   8

#define TEST_PERIOD_MS   2000
#define NORMAL_PERIOD_MS 5000
#define SIMU_PERIOD_MS    100

#define SIMU_FRAME_SIZE   222 /* 221 protocol characters plus the C terminator */

/* Bounded sequence counter for the five-character protocol field. */
static uint16_t simu_sequence = 0;

static bool append_field(char *frame, size_t capacity, size_t *used,
                         const char *format, double value, size_t expected_width)
{
    int written;

    if (*used >= capacity) {
        return false;
    }

    written = snprintk(frame + *used, capacity - *used, format, value);
    if (written < 0 || (size_t)written != expected_width ||
        (size_t)written >= capacity - *used) {
        return false; /* A value that does not fit must not shift later columns. */
    }

    *used += (size_t)written;
    return true;
}

static size_t build_simu_frame(const TelemetryPacket *p, char *frame, size_t capacity)
{
    size_t used = 0;
    uint8_t checksum = 0;
    uint32_t timestamp;
    unsigned int aux_sats;
    int written;

    if (p == NULL || frame == NULL || capacity < SIMU_FRAME_SIZE) {
        return 0;
    }

    timestamp = k_uptime_get_32();

    if(p->fix)
        aux_sats = (unsigned int)p->sats;
    else
        aux_sats = 0;

    written = snprintk(frame, capacity, "$SIMU1,%05u,%010u,%u,%02u,",
                       (unsigned int)simu_sequence++, (unsigned int)timestamp, p->fix, aux_sats);
                       
    if (written < 0) {
        return 0;
    }
    used = (size_t)written;

    /* expected_width includes the comma appended by each format string. */
    if (!append_field(frame, capacity, &used, "%+010.6f,", p->lat, 11) ||
        !append_field(frame, capacity, &used, "%+011.6f,", p->lon, 12) ||
        !append_field(frame, capacity, &used, "%+08.1f,", p->alt, 9) ||
        !append_field(frame, capacity, &used, "%+08.2f,", p->x, 9) ||
        !append_field(frame, capacity, &used, "%+08.2f,", p->y, 9) ||
        !append_field(frame, capacity, &used, "%+08.2f,", p->z, 9) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->vx, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->vy, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->vz, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->roll, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->pitch, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->yaw, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->ax, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->ay, 8) ||
        !append_field(frame, capacity, &used, "%+07.2f,", p->az, 8) ||
        !append_field(frame, capacity, &used, "%+07.1f,", p->gx, 8) ||
        !append_field(frame, capacity, &used, "%+07.1f,", p->gy, 8) ||
        !append_field(frame, capacity, &used, "%+07.1f,", p->gz, 8) ||
        !append_field(frame, capacity, &used, "%05.1f,", p->light, 6) ||
        !append_field(frame, capacity, &used, "%+06.1f,", p->temp, 7) ||
        !append_field(frame, capacity, &used, "%05.1f,", p->hum, 6)) {
        return 0;
    }

    switch (p->state) {
    case TRACKER_STATE_IDLE:
        written = snprintk(frame + used, capacity - used, "IDLE____,");
        break;
    case TRACKER_STATE_FLYING:
        written = snprintk(frame + used, capacity - used, "FLYING__,");
        break;
    case TRACKER_STATE_PROBLEM:
        written = snprintk(frame + used, capacity - used, "PROBLEM_,");
        break;
    default:
        return 0;
    }
    if (written != 9) { /* eight state chars and comma */
        return 0;
    }
    used += (size_t)written;

    written = snprintk(frame + used, capacity - used, "%04X",
                       (unsigned int)(p->flags & 0x00FFU));
    if (written != 4) {
        return 0;
    }
    used += (size_t)written;

    /* XOR covers all bytes after '$' and before '*'. */
    for (size_t i = 1; i < used; i++) {
        checksum ^= (uint8_t)frame[i];
    }
    written = snprintk(frame + used, capacity - used, "*%02X\r\n",
                       (unsigned int)checksum);
    if (written != 5) {
        return 0;
    }

    used += (size_t)written;

    if (used != SIMU_FRAME_SIZE - 1U) {
        return 0;
    }
    
    return used;
}

/* print all values of the packet (used by TEST and NORMAL) */
static void print_packet(const TelemetryPacket *p)
{
    printk(" GPS  : fix %u | sats %u | lat %.6f | lon %.6f | alt %.1f m\n",
           p->fix, p->sats, p->lat, p->lon, (double)p->alt);
    printk(" acc  [m/s2]  X: %+6.2f | Y: %+6.2f | Z: %+6.2f\n",
           (double)p->ax, (double)p->ay, (double)p->az);
    printk(" gyro [deg/s] X: %+6.1f | Y: %+6.1f | Z: %+6.1f\n",
           (double)p->gx, (double)p->gy, (double)p->gz);
    printk(" temp : %+5.1f C | hum: %5.1f %% | light: %5.1f %%\n",
           (double)p->temp, (double)p->hum, (double)p->light);
    printk(" flags: 0x%04X\n", p->flags);
}

static void send_test_data(const TelemetryPacket *packet)
{
    printk("\n=========== TEST ===========\n");
    print_packet(packet);
}

static void send_normal_data(const TelemetryPacket *packet)
{
    printk("\n=========== NORMAL ===========\n");
    print_packet(packet);
}

static void send_simu_data(const TelemetryPacket *packet)
{
    char frame[SIMU_FRAME_SIZE];
    size_t length = build_simu_frame(packet, frame, sizeof(frame));

    if (length != 0U) {
        printk("%.*s", (int)length, frame);
    }
}

static void data_tx_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    TelemetryPacket packet;
    uint32_t period_ms = TEST_PERIOD_MS;    /* start value, so it is never empty */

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

        k_msleep(period_ms);    /* sleep: the CPU is free for the other threads (GR6) */
    }
}

K_THREAD_DEFINE(data_tx_tid,
                TX_STACK_SIZE,
                data_tx_thread,
                NULL, NULL, NULL,
                TX_PRIORITY,
                0,
                0);
