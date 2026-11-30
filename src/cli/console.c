#include "console.h"
#include "commands.h"
#include "protocol.h"

#include <ctype.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define STREAM_INTERVAL_US 50000
#define IDLE_DISARM_MS 9500
#define FLY_POLL_MS 50
#define FLY_SMALL_STEP 1
#define FLY_LARGE_STEP 5
#define LINE_MAX_CHARS 128

static pthread_mutex_t g_state_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_armed = false;
static int g_throttle = 0;
static struct timespec g_idle_since;

static long elapsed_ms(const struct timespec *since) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (now.tv_sec - since->tv_sec) * 1000L + (now.tv_nsec - since->tv_nsec) / 1000000L;
}

static void prompt(void) {
    printf("> ");
    fflush(stdout);
}

static bool console_is_armed(void) {
    pthread_mutex_lock(&g_state_lock);
    bool armed = g_armed;
    pthread_mutex_unlock(&g_state_lock);
    return armed;
}

static void console_set_armed(bool armed) {
    pthread_mutex_lock(&g_state_lock);
    g_armed = armed;
    g_throttle = 0;
    clock_gettime(CLOCK_MONOTONIC, &g_idle_since);
    pthread_mutex_unlock(&g_state_lock);
}

static int console_set_throttle(int percent) {
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    pthread_mutex_lock(&g_state_lock);
    g_throttle = percent;
    if (percent > 0) {
        clock_gettime(CLOCK_MONOTONIC, &g_idle_since);
    }
    pthread_mutex_unlock(&g_state_lock);

    return percent;
}

static int console_get_throttle(void) {
    pthread_mutex_lock(&g_state_lock);
    int throttle = g_throttle;
    pthread_mutex_unlock(&g_state_lock);
    return throttle;
}

static void console_kill(void) {
    int err = 0;

    console_set_armed(false);
    cmd_send_rc_throttle(0, &err);
    cmd_send_disarm(&err);
}

static void *stream_thread(void *arg) {
    (void)arg;

    for (;;) {
        pthread_mutex_lock(&g_state_lock);
        bool armed = g_armed;
        int throttle = g_throttle;
        bool idle_expired = armed && throttle == 0 && elapsed_ms(&g_idle_since) >= IDLE_DISARM_MS;
        pthread_mutex_unlock(&g_state_lock);

        if (idle_expired) {
            console_kill();
            printf("\nDisarmed: 10 s at zero throttle\n");
            prompt();
        } else if (armed) {
            int err = 0;
            if (cmd_send_rc_throttle((uint8_t)throttle, &err) != CMD_OK) {
                console_set_armed(false);
                printf("\nLink error, stopped sending (drone disarms on link loss)\n");
                prompt();
            }
        }

        usleep(STREAM_INTERVAL_US);
    }

    return NULL;
}

static void *signal_thread(void *arg) {
    sigset_t *set = arg;

    for (;;) {
        int signum;
        if (sigwait(set, &signum) != 0) {
            continue;
        }

        console_kill();
        printf("\nCtrl+C: throttle 0, disarm sent\n");
        prompt();
    }

    return NULL;
}

static void print_help(void) {
    printf(
        "  arm              Arm the drone (motors idle, auto-disarm after 10 s at 0%%)\n"
        "  throttle <0-100> Set throttle while armed\n"
        "  fly              Live keyboard control while armed:\n"
        "                     w/s +/-1%%, e/d +/-5%%, x back to prompt (stays armed),\n"
        "                     space or q to cut and disarm\n"
        "  disarm           Throttle 0 and disarm\n"
        "  status           Show armed state and throttle\n"
        "  help             Show this list\n"
        "  exit             Disarm and quit (also Ctrl+D)\n"
        "  Ctrl+C           Throttle 0 and disarm immediately, any time\n");
}

static void report_nack(const char *what, CMD_RESULT rc, int err) {
    if (rc == CMD_ERR_NACKED && err == ERROR_INVALID_STATE) {
        printf("%s refused by drone (check: 10 s since boot, level, IMU OK, throttle 0)\n", what);
    } else if (rc == CMD_ERR_NACKED) {
        printf("%s refused by drone (error %d)\n", what, err);
    } else if (rc == CMD_ERR_NO_RESPONSE) {
        printf("%s: no reply from drone\n", what);
    } else {
        printf("%s: link error\n", what);
    }
}

static void do_arm(void) {
    if (console_is_armed()) {
        printf("Already armed\n");
        return;
    }

    int err = 0;
    CMD_RESULT rc = cmd_console_set_flight_state(FLIGHT_ARMED, &err);
    if (rc != CMD_OK) {
        report_nack("Arm", rc, err);
        return;
    }

    console_set_armed(true);
    printf("Armed, throttle 0%%\n");
}

static void do_disarm(void) {
    int err = 0;

    console_set_armed(false);
    cmd_send_rc_throttle(0, &err);

    CMD_RESULT rc = cmd_console_set_flight_state(FLIGHT_DISARMED, &err);
    if (rc == CMD_OK) {
        printf("Disarmed\n");
    } else {
        printf("Disarm not acknowledged, drone disarms on link loss within 0.5 s\n");
    }
}

static void do_throttle(const char *arg) {
    if (!console_is_armed()) {
        printf("Not armed\n");
        return;
    }

    char *end = NULL;
    long value = strtol(arg, &end, 10);
    if (arg[0] == '\0' || *end != '\0' || value < 0 || value > 100) {
        printf("Usage: throttle <0-100>\n");
        return;
    }

    printf("Throttle %d%%\n", console_set_throttle((int)value));
}

static void do_fly(void) {
    if (!console_is_armed()) {
        printf("Not armed\n");
        return;
    }

    struct termios saved;
    struct termios raw;
    tcgetattr(STDIN_FILENO, &saved);
    raw = saved;
    raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);

    printf("w/s +/-1%%, e/d +/-5%%, x back to prompt, space or q to cut and disarm\n");

    bool cut = false;

    while (console_is_armed()) {
        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
        int throttle = console_get_throttle();

        printf("\rthrottle %3d%%   ", throttle);
        fflush(stdout);

        if (poll(&pfd, 1, FLY_POLL_MS) <= 0) {
            continue;
        }

        unsigned char key;
        if (read(STDIN_FILENO, &key, 1) != 1) {
            continue;
        }

        if (key == 'x') {
            break;
        }

        if (key == ' ' || key == 'q') {
            cut = true;
            break;
        }

        switch (key) {
            case 'w': console_set_throttle(throttle + FLY_SMALL_STEP); break;
            case 's': console_set_throttle(throttle - FLY_SMALL_STEP); break;
            case 'e': console_set_throttle(throttle + FLY_LARGE_STEP); break;
            case 'd': console_set_throttle(throttle - FLY_LARGE_STEP); break;
            default: break;
        }
    }

    tcsetattr(STDIN_FILENO, TCSANOW, &saved);
    printf("\n");

    if (cut) {
        do_disarm();
    } else if (console_is_armed()) {
        printf("Still armed, throttle %d%%\n", console_get_throttle());
    }
}

static void do_status(void) {
    if (console_is_armed()) {
        printf("Armed, throttle %d%%\n", console_get_throttle());
    } else {
        printf("Disarmed\n");
    }
}

static char *trim(char *text) {
    while (isspace((unsigned char)*text)) text++;

    char *end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) end--;
    *end = '\0';

    return text;
}

int console_run(void) {
    static sigset_t sigint_set;
    sigemptyset(&sigint_set);
    sigaddset(&sigint_set, SIGINT);
    pthread_sigmask(SIG_BLOCK, &sigint_set, NULL);

    int err = 0;
    if (cmd_console_start(&err) != CMD_OK) {
        fprintf(stderr, "Could not start receiver\n");
        return 1;
    }

    pthread_t streamer;
    pthread_t signals;
    pthread_create(&streamer, NULL, stream_thread, NULL);
    pthread_create(&signals, NULL, signal_thread, &sigint_set);
    pthread_detach(streamer);
    pthread_detach(signals);

    printf("Connected. Type 'help' for commands.\n");

    char line[LINE_MAX_CHARS];

    for (;;) {
        if (cmd_console_link_lost()) {
            printf("Connection lost\n");
            return 1;
        }

        prompt();

        if (fgets(line, sizeof(line), stdin) == NULL) {
            printf("\n");
            break;
        }

        char *command = trim(line);
        char *arg = command;
        while (*arg != '\0' && !isspace((unsigned char)*arg)) arg++;
        if (*arg != '\0') {
            *arg++ = '\0';
            arg = trim(arg);
        }

        if (command[0] == '\0') {
            continue;
        } else if (strcmp(command, "arm") == 0) {
            do_arm();
        } else if (strcmp(command, "disarm") == 0) {
            do_disarm();
        } else if (strcmp(command, "throttle") == 0) {
            do_throttle(arg);
        } else if (strcmp(command, "fly") == 0) {
            do_fly();
        } else if (strcmp(command, "status") == 0) {
            do_status();
        } else if (strcmp(command, "help") == 0) {
            print_help();
        } else if (strcmp(command, "exit") == 0 || strcmp(command, "quit") == 0) {
            break;
        } else {
            printf("Unknown command '%s', type 'help'\n", command);
        }
    }

    if (console_is_armed()) {
        do_disarm();
    }

    return 0;
}
