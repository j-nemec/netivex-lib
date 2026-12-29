#include <stdio.h>
#include <string.h>

#include "netivex.h"

int main(int argc, char *argv[])
{
    if (argc != 3 || strcmp(argv[2], "--confirm") != 0) {
        fprintf(stderr, "Usage: %s <start|stop|clear> --confirm\n", argv[0]);
        return 1;
    }

    int (*command)(nv_dobot_t *) = NULL;

    if (strcmp(argv[1], "start") == 0) {
        command = nv_dobot_queue_start;
    } else if (strcmp(argv[1], "stop") == 0) {
        command = nv_dobot_queue_stop;
    } else if (strcmp(argv[1], "clear") == 0) {
        command = nv_dobot_queue_clear;
    } else {
        fprintf(stderr, "Unknown command.\n");
        return 1;
    }

    nv_dobot_t *robot = NULL;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("nv_dobot_open");
        return 1;
    }

    if (command(robot) < 0) {
        perror(argv[1]);
        nv_dobot_close(&robot);
        return 1;
    }

    printf("[OK] Queue %s acknowledged.\n", argv[1]);

    if (nv_dobot_close(&robot) < 0) {
        perror("nv_dobot_close");
        return 1;
    }

    return 0;
}
