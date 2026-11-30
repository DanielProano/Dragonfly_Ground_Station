#include "protocol.h"
#include <stddef.h>

#include "commands.h"
#include "crc.h"
#include "protocol_codec.h"
#include "transport.h"

#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define WAIT_MAX_ATTEMPTS 5
#define BOOTLOADER_CHUNK_MAX_RETRIES 3
#define WIRE_BUF_MAX (5 + PAYLOAD_MAX_SIZE + 2)
#define MOTOR_RESEND_INTERVAL_US 100000
#define RC_RAW_MIN 172
#define RC_RAW_MID 992
#define RC_RAW_MAX 1811
#define RC_CH_THROTTLE 2
#define CONSOLE_REPLY_TIMEOUT_MS 1000

static TRANSPORT g_transport;
static uint8_t g_next_sequence = 0;
static volatile sig_atomic_t g_watch_stop = 0;
static pthread_mutex_t g_send_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_reply_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_reply_ready = PTHREAD_COND_INITIALIZER;
static bool g_reply_valid = false;
static uint8_t g_reply_message_id;
static uint8_t g_reply_sequence;
static uint8_t g_reply_error;
static volatile bool g_link_lost = false;

static void handle_sigint(int signum) {
    (void)signum;
    g_watch_stop = 1;
}

static CMD_RESULT send_frame(
    uint8_t message_id,
    uint8_t sequence,
    uint8_t payload_len,
    const void *payload,
    int *err_details
) {
    if (payload_len > PAYLOAD_MAX_SIZE) {
        if (err_details) *err_details = TRANSPORT_ERR_INVALID_ARGS;
        return CMD_ERR_TRANSPORT;
    }

    if (payload_len > 0 && payload == NULL) {
        if (err_details) *err_details = TRANSPORT_ERR_INVALID_ARGS;
        return CMD_ERR_TRANSPORT;
    }

    frame frame = {
        .start_byte  = PROTOCOL_START_BYTE,
        .version     = PROTOCOL_VERSION,
        .message_id  = message_id,
        .sequence    = sequence,
        .payload_len = payload_len,
    };

    if (payload_len > 0 && payload != NULL) {
        memcpy(frame.payload, payload, payload_len);
    }

    uint8_t buf[WIRE_BUF_MAX];
    int encoded_len = protocol_frame_encode(buf, sizeof(buf), &frame);
    if (encoded_len < 0) {
        if (err_details) *err_details = TRANSPORT_ERR_INVALID_ARGS;
        return CMD_ERR_TRANSPORT;
    }

    int rc = transport_send(&g_transport, buf, (size_t)encoded_len);
    if (rc != TRANSPORT_OK) {
        if (err_details) *err_details = rc;
        return CMD_ERR_TRANSPORT;
    }

    return CMD_OK;
}

static CMD_RESULT recv_frame(
    uint8_t *out_message_id,
    uint8_t *out_sequence,
    uint8_t *out_payload,
    uint8_t *out_payload_len,
    int *err_details
) {
    uint8_t buf[WIRE_BUF_MAX];

    int rc = transport_recv_exact(&g_transport, buf, 5);
    if (rc != TRANSPORT_OK) {
        if (err_details) *err_details = rc;
        return (rc == TRANSPORT_ERR_TIMEOUT) ? CMD_ERR_NO_RESPONSE : CMD_ERR_TRANSPORT;
    }

    uint8_t payload_len = buf[4];
    if (payload_len > PAYLOAD_MAX_SIZE) {
        if (err_details) *err_details = TRANSPORT_ERR_SOCKET;
        return CMD_ERR_TRANSPORT;
    }

    size_t remaining = (size_t)payload_len + sizeof(uint16_t);
    rc = transport_recv_exact(&g_transport, buf + 5, remaining);
    if (rc != TRANSPORT_OK) {
        if (err_details) *err_details = rc;
        return (rc == TRANSPORT_ERR_TIMEOUT) ? CMD_ERR_NO_RESPONSE : CMD_ERR_TRANSPORT;
    }

    frame frame;
    if (protocol_frame_decode(&frame, buf, 5 + remaining) < 0) {
        if (err_details) *err_details = ERROR_CRC_FAIL;
        return CMD_ERR_TRANSPORT;
    }

    if (frame.version != PROTOCOL_VERSION) {
        if (err_details) *err_details = TRANSPORT_ERR_SOCKET;
        return CMD_ERR_TRANSPORT;
    }

    *out_message_id = frame.message_id;
    *out_sequence = frame.sequence;
    *out_payload_len = frame.payload_len;
    if (frame.payload_len > 0) {
        memcpy(out_payload, frame.payload, frame.payload_len);
    }

    return CMD_OK;
}

static CMD_RESULT wait_for_ack(uint8_t sequence, int *err_details) {
    for (int attempt = 0; attempt < WAIT_MAX_ATTEMPTS; attempt++) {
        uint8_t msg_id, seq, payload_len;
        uint8_t payload[PAYLOAD_MAX_SIZE];

        CMD_RESULT rc = recv_frame(&msg_id, &seq, payload, &payload_len, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc == CMD_ERR_NO_RESPONSE) continue;

        if (msg_id == MSG_ACK) {
            ack_payload ack;
            memcpy(&ack, payload, sizeof(ack));
            if (ack.ack_seq == sequence) {
                return CMD_OK;
            }
            continue; /* stale ACK for a different sequence */
        }

        if (msg_id == MSG_NACK) {
            nack_payload nack;
            memcpy(&nack, payload, sizeof(nack));
            if (nack.nacked_seq == sequence) {
                if (err_details) *err_details = nack.error;
                return CMD_ERR_NACKED;
            }
            continue;
        }
    }

    if (err_details) *err_details = TRANSPORT_ERR_TIMEOUT;
    return CMD_ERR_NO_RESPONSE;
}

/* expected_sequence < 0 means "don't care which sequence it's tagged with" */
static CMD_RESULT wait_for_message(
    uint8_t expected_message_id,
    int expected_sequence,
    void *out_payload,
    size_t out_payload_size,
    int *err_details
) {
    for (int attempt = 0; attempt < WAIT_MAX_ATTEMPTS; attempt++) {
        uint8_t msg_id, seq, payload_len;
        uint8_t payload[PAYLOAD_MAX_SIZE];

        CMD_RESULT rc = recv_frame(&msg_id, &seq, payload, &payload_len, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc == CMD_ERR_NO_RESPONSE) continue;

        if (msg_id == expected_message_id &&
            (expected_sequence < 0 || seq == (uint8_t)expected_sequence)) {
            if (payload_len != out_payload_size) {
                if (err_details) *err_details = ERROR_PAYLOAD_OVERSIZE;
                return CMD_ERR_TRANSPORT;
            }
            memcpy(out_payload, payload, out_payload_size);
            return CMD_OK;
        }

        if (msg_id == MSG_NACK) {
            nack_payload nack;
            memcpy(&nack, payload, sizeof(nack));
            if (err_details) *err_details = nack.error;
            return CMD_ERR_NACKED;
        }

        /* something else unrelated - ignore, keep waiting */
    }

    if (err_details) *err_details = TRANSPORT_ERR_TIMEOUT;
    return CMD_ERR_NO_RESPONSE;
}

static CMD_RESULT send_and_wait_ack(
    uint8_t message_id,
    const void *payload,
    uint8_t payload_len,
    int *err_details
) {
    uint8_t sequence = g_next_sequence++;

    CMD_RESULT rc = send_frame(message_id, sequence, payload_len, payload, err_details);
    if (rc != CMD_OK) {
        return rc;
    }

    return wait_for_ack(sequence, err_details);
}

static CMD_RESULT send_and_wait_message(
    uint8_t message_id,
    const void *payload,
    uint8_t payload_len,
    uint8_t expected_response_id,
    void *out_payload,
    size_t out_payload_size,
    int *err_details
) {
    uint8_t sequence = g_next_sequence++;

    CMD_RESULT rc = send_frame(message_id, sequence, payload_len, payload, err_details);
    if (rc != CMD_OK) {
        return rc;
    }

    return wait_for_message(expected_response_id, sequence, out_payload, out_payload_size, err_details);
}

CMD_RESULT cmd_init(const char *host, uint16_t port, int *err_details) {
    protocol_frame_init();

    int rc = transport_connect(&g_transport, host, port);
    if (rc != TRANSPORT_OK) {
        if (err_details) *err_details = rc;
        return CMD_ERR_TRANSPORT;
    }

    g_next_sequence = 0;
    g_watch_stop = 0;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_sigint;
    sigaction(SIGINT, &sa, NULL);

    return CMD_OK;
}

CMD_RESULT cmd_wait_heartbeat(heartbeat_payload *hb, int *err_details) {
    return wait_for_message(MSG_HEARTBEAT, -1, hb, sizeof(heartbeat_payload), err_details);
}

CMD_RESULT cmd_set_flight_state(flight_state state, int *err_details) {
    flight_state_payload payload;
    payload.state = (uint8_t)state;
    return send_and_wait_ack(MSG_FLIGHT_STATE, &payload, sizeof(payload), err_details);
}

CMD_RESULT cmd_set_flight_mode(flight_mode mode, int *err_details) {
    flight_mode_payload payload;
    payload.mode = (uint8_t)mode;
    return send_and_wait_ack(MSG_FLIGHT_MODE, &payload, sizeof(payload), err_details);
}


CMD_RESULT cmd_arm(int *err_details) {
    return cmd_set_flight_state(FLIGHT_ARMED, err_details);
}

CMD_RESULT cmd_disarm(int *err_details) {
    return cmd_set_flight_state(FLIGHT_DISARMED, err_details);
}

static CMD_RESULT send_locked(
    uint8_t message_id,
    uint8_t payload_len,
    const void *payload,
    uint8_t *out_sequence,
    int *err_details
) {
    pthread_mutex_lock(&g_send_lock);

    uint8_t sequence = g_next_sequence++;
    CMD_RESULT rc = send_frame(message_id, sequence, payload_len, payload, err_details);

    pthread_mutex_unlock(&g_send_lock);

    if (out_sequence) *out_sequence = sequence;
    return rc;
}

CMD_RESULT cmd_send_disarm(int *err_details) {
    flight_state_payload payload;
    payload.state = (uint8_t)FLIGHT_DISARMED;
    return send_locked(MSG_FLIGHT_STATE, sizeof(payload), &payload, NULL, err_details);
}

static void *console_reader(void *arg) {
    (void)arg;

    for (;;) {
        uint8_t msg_id, seq, payload_len;
        uint8_t payload[PAYLOAD_MAX_SIZE];
        int err = 0;

        CMD_RESULT rc = recv_frame(&msg_id, &seq, payload, &payload_len, &err);
        if (rc == CMD_ERR_NO_RESPONSE) {
            continue;
        }

        if (rc == CMD_ERR_TRANSPORT) {
            if (err == TRANSPORT_ERR_CLOSED || err == TRANSPORT_ERR_SOCKET) {
                g_link_lost = true;
                return NULL;
            }
            continue;
        }

        if (msg_id != MSG_ACK && msg_id != MSG_NACK) {
            continue;
        }

        pthread_mutex_lock(&g_reply_lock);
        g_reply_valid = true;
        g_reply_message_id = msg_id;
        if (msg_id == MSG_ACK) {
            ack_payload ack;
            memcpy(&ack, payload, sizeof(ack));
            g_reply_sequence = ack.ack_seq;
            g_reply_error = 0;
        } else {
            nack_payload nack;
            memcpy(&nack, payload, sizeof(nack));
            g_reply_sequence = nack.nacked_seq;
            g_reply_error = nack.error;
        }
        pthread_cond_broadcast(&g_reply_ready);
        pthread_mutex_unlock(&g_reply_lock);
    }
}

CMD_RESULT cmd_console_start(int *err_details) {
    pthread_t reader;

    if (pthread_create(&reader, NULL, console_reader, NULL) != 0) {
        if (err_details) *err_details = TRANSPORT_ERR_SOCKET;
        return CMD_ERR_TRANSPORT;
    }

    pthread_detach(reader);
    return CMD_OK;
}

int cmd_console_link_lost(void) {
    return g_link_lost;
}

CMD_RESULT cmd_console_set_flight_state(flight_state state, int *err_details) {
    flight_state_payload payload;
    payload.state = (uint8_t)state;
    uint8_t sequence;

    pthread_mutex_lock(&g_reply_lock);
    g_reply_valid = false;
    pthread_mutex_unlock(&g_reply_lock);

    CMD_RESULT rc = send_locked(MSG_FLIGHT_STATE, sizeof(payload), &payload, &sequence, err_details);
    if (rc != CMD_OK) {
        return rc;
    }

    struct timespec deadline;
    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += CONSOLE_REPLY_TIMEOUT_MS / 1000;
    deadline.tv_nsec += (long)(CONSOLE_REPLY_TIMEOUT_MS % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
        deadline.tv_sec += 1;
        deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&g_reply_lock);
    while (!(g_reply_valid && g_reply_sequence == sequence)) {
        if (pthread_cond_timedwait(&g_reply_ready, &g_reply_lock, &deadline) == ETIMEDOUT) {
            pthread_mutex_unlock(&g_reply_lock);
            if (err_details) *err_details = TRANSPORT_ERR_TIMEOUT;
            return CMD_ERR_NO_RESPONSE;
        }
    }

    uint8_t reply_id = g_reply_message_id;
    uint8_t reply_error = g_reply_error;
    pthread_mutex_unlock(&g_reply_lock);

    if (reply_id == MSG_NACK) {
        if (err_details) *err_details = reply_error;
        return CMD_ERR_NACKED;
    }

    return CMD_OK;
}

static CMD_RESULT send_bootloader_cmd(bootloader_cmd cmd, uint32_t addr, uint16_t len, int *err_details) {
    bootloader_cmd_payload payload;
    memset(&payload, 0, sizeof(payload));
    payload.addr = addr;
    payload.len = len;
    payload.cmd = (uint8_t)cmd;
    
    return send_and_wait_ack(MSG_BOOTLOADER_CMD, &payload, sizeof(payload), err_details);
}

CMD_RESULT cmd_bootloader_stats(bootloader_stats_payload *payload, int *err_details) {
    (void)payload;
    if (err_details) *err_details = ERROR_UNKNOWN_MSG;
    return CMD_ERR_TRANSPORT;
}

CMD_RESULT cmd_bootloader_erase_app(int *err_details) {
    return send_bootloader_cmd(BOOTLOADER_ERASE_APP, 0, 0, err_details);
}

CMD_RESULT cmd_bootloader_verify(int *err_details) {
    return send_bootloader_cmd(BOOTLOADER_VERIFY, 0, 0, err_details);
}

CMD_RESULT cmd_bootloader_update(uint8_t *data, uint16_t data_size, int *err_details) {
    if (data == NULL || data_size == 0) {
        if (err_details) *err_details = TRANSPORT_ERR_INVALID_ARGS;
        return CMD_ERR_TRANSPORT;
    }
    if (data_size > 0xFFFF) {
        if (err_details) *err_details = TRANSPORT_ERR_INVALID_ARGS;
        return CMD_ERR_TRANSPORT;
    }

    /* Tell the FC an update is starting and how big it'll be. */
    CMD_RESULT rc = send_bootloader_cmd(BOOTLOADER_UPDATE, 0, data_size, err_details);
    if (rc != CMD_OK) {
        return rc;
    }

    size_t offset = 0;
    while (offset < data_size) {
        size_t chunk_len = data_size - offset;
        if (chunk_len > sizeof(((bootloader_data_payload *)0)->data)) {
            chunk_len = sizeof(((bootloader_data_payload *)0)->data);
        }

        bootloader_data_payload payload;
        memset(&payload, 0, sizeof(payload));
        payload.addr = (uint32_t)offset;
        memcpy(payload.data, data + offset, chunk_len);

        CMD_RESULT chunk_rc = CMD_ERR_NO_RESPONSE;
        int retry;
        for (retry = 0; retry < BOOTLOADER_CHUNK_MAX_RETRIES; retry++) {
            chunk_rc = send_and_wait_ack(MSG_BOOTLOADER_DATA, &payload, sizeof(payload), err_details);
            if (chunk_rc == CMD_OK) {
                break;
            }
            if (chunk_rc == CMD_ERR_TRANSPORT) {
                /* link is down - retrying won't help, bail out now */
                return chunk_rc;
            }
            /* CMD_ERR_NO_RESPONSE or CMD_ERR_NACKED - worth one more try */
        }

        if (chunk_rc != CMD_OK) {
            return chunk_rc; /* gave up on this chunk after retries */
        }

        offset += chunk_len;
    }

    return CMD_OK;
}

CMD_RESULT cmd_wait_imu_telem(imu *imu, int *err_details) {
    telem_imu_payload payload;
    CMD_RESULT rc = wait_for_message(MSG_TELEM_IMU, -1, &payload, sizeof(payload), err_details);
    if (rc == CMD_OK) *imu = payload.imu;
    return rc;
}

CMD_RESULT cmd_wait_barometer_telem(barometer *barometer, int *err_details) {
    telem_barometer_payload payload;
    CMD_RESULT rc = wait_for_message(MSG_TELEM_BAROMETER, -1, &payload, sizeof(payload), err_details);
    if (rc == CMD_OK) *barometer = payload.barometer;
    return rc;
}

CMD_RESULT cmd_wait_power_telem(power *power, int *err_details) {
    telem_power_payload payload;
    CMD_RESULT rc = wait_for_message(MSG_TELEM_POWER, -1, &payload, sizeof(payload), err_details);
    if (rc == CMD_OK) *power = payload.power;
    return rc;
}

CMD_RESULT cmd_esp32_status(esp32_status_payload *status, int *err_details) {
    return send_and_wait_message(MSG_ESP32_STATUS, NULL, 0, MSG_ESP32_STATUS,
                                  status, sizeof(*status), err_details);
}

CMD_RESULT cmd_esp32_oled_print(char *msg, size_t msg_len, int *err_details) {
    oled_payload payload;
    memset(&payload, 0, sizeof(payload));
    payload.cmd = OLED_PRINT;

    size_t copy_len = msg_len;
    if (copy_len > sizeof(payload.text) - 1) {
        copy_len = sizeof(payload.text) - 1;
    }
    memcpy(payload.text, msg, copy_len);

    return send_and_wait_ack(MSG_OLED, &payload, sizeof(payload), err_details);
}

CMD_RESULT cmd_esp32_oled_clear(int *err_details) {
    oled_payload payload;
    memset(&payload, 0, sizeof(payload));
    payload.cmd = OLED_CLEAR;

    return send_and_wait_ack(MSG_OLED, &payload, sizeof(payload), err_details);
}

CMD_RESULT cmd_motor_throttle(const uint8_t percent[4], int *err_details) {
    motor_throttle_payload payload;
    memcpy(payload.percent, percent, sizeof(payload.percent));

    return send_and_wait_ack(MSG_MOTOR_THROTTLE, &payload, sizeof(payload), err_details);
}

CMD_RESULT cmd_run_motors(const uint8_t percent[4], int *err_details) {
    static const uint8_t stopped[4] = {0, 0, 0, 0};
    CMD_RESULT rc = CMD_OK;

    g_watch_stop = 0;
    while (!g_watch_stop) {
        rc = cmd_motor_throttle(percent, err_details);
        if (rc != CMD_OK) {
            break;
        }
        usleep(MOTOR_RESEND_INTERVAL_US);
    }

    int stop_err = 0;
    cmd_motor_throttle(stopped, &stop_err);

    return rc;
}

int cmd_interrupted(void) {
    return g_watch_stop;
}

CMD_RESULT cmd_send_rc_throttle(uint8_t percent, int *err_details) {
    rc_channels_payload payload;

    if (percent > 100) {
        percent = 100;
    }

    for (size_t i = 0; i < sizeof(payload.channels) / sizeof(payload.channels[0]); i++) {
        payload.channels[i] = RC_RAW_MID;
    }

    payload.channels[RC_CH_THROTTLE] = (int16_t)(RC_RAW_MIN + ((RC_RAW_MAX - RC_RAW_MIN) * percent) / 100);

    return send_locked(MSG_RC_CHANNELS, sizeof(payload), &payload, NULL, err_details);
}

CMD_RESULT cmd_watch_imu(imu *imu, int *err_details) {
    g_watch_stop = 0;
    while (!g_watch_stop) {
        CMD_RESULT rc = cmd_wait_imu_telem(imu, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc == CMD_OK) {
            printf("[IMU] t=%u accel=(%.3f, %.3f, %.3f) gyro=(%.3f, %.3f, %.3f)\n",
                   imu->timestamp,
                   imu->acceleration.x, imu->acceleration.y, imu->acceleration.z,
                   imu->gyro.x, imu->gyro.y, imu->gyro.z);
        }
        /* CMD_ERR_NO_RESPONSE / CMD_ERR_NACKED: just loop again */
    }
    return CMD_OK;
}

CMD_RESULT cmd_watch_barometer(barometer *barometer, int *err_details) {
    g_watch_stop = 0;
    while (!g_watch_stop) {
        CMD_RESULT rc = cmd_wait_barometer_telem(barometer, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc == CMD_OK) {
            printf("[BARO] pressure=%.2f Pa temp=%.2f C alt=%.2f m\n",
                   barometer->pressure_pascal, barometer->temperature_celsius, barometer->altitude_meters);
        }
    }
    return CMD_OK;
}

CMD_RESULT cmd_watch_power(power *power, int *err_details) {
    g_watch_stop = 0;
    while (!g_watch_stop) {
        CMD_RESULT rc = cmd_wait_power_telem(power, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc == CMD_OK) {
            printf("[POWER] %.2fV %.2fA %.1fmAh %u%%\n",
                   power->voltage_volts, power->current_amps, power->consumed_milliamp_hours, power->percent);
        }
    }
    return CMD_OK;
}

CMD_RESULT cmd_watch_overall(int *err_details) {
    g_watch_stop = 0;

    while (!g_watch_stop) {
        uint8_t msg_id, seq, payload_len;
        uint8_t payload[PAYLOAD_MAX_SIZE];

        CMD_RESULT rc = recv_frame(&msg_id, &seq, payload, &payload_len, err_details);
        if (rc == CMD_ERR_TRANSPORT) return rc;
        if (rc != CMD_OK) continue; /* no data this attempt, keep watching */

        switch (msg_id) {
            case MSG_HEARTBEAT: {
                heartbeat_payload hb;
                memcpy(&hb, payload, sizeof(hb));
                printf("[HEARTBEAT] state=%u mode=%u flags=0x%04x\n",
                       hb.state, hb.mode, hb.error_flags);
                break;
            }
            case MSG_TELEM_IMU: {
                telem_imu_payload t;
                memcpy(&t, payload, sizeof(t));
                printf("[IMU] accel=(%.2f, %.2f, %.2f)\n",
                       t.imu.acceleration.x, t.imu.acceleration.y, t.imu.acceleration.z);
                break;
            }
            case MSG_TELEM_BAROMETER: {
                telem_barometer_payload t;
                memcpy(&t, payload, sizeof(t));
                printf("[BARO] alt=%.2f m\n", t.barometer.altitude_meters);
                break;
            }
            case MSG_TELEM_POWER: {
                telem_power_payload t;
                memcpy(&t, payload, sizeof(t));
                printf("[POWER] %u%%\n", t.power.percent);
                break;
            }
            default:
                break;
        }
    }

    return CMD_OK;
}