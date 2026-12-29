#include <stdio.h>
#include <string.h>
#include "netivex.h"

int main(int argc, char *argv[])
{
    if (argc != 2 || strcmp(argv[1], "--confirm-clear") != 0) {
        fprintf(stderr, "Usage: %s --confirm-clear\n", argv[0]);

        return 1;
    }

    nv_dobot_t *robot = NULL;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("nv_dobot_open");
        return 1;
    }

    if (nv_dobot_clear_alarms(robot) < 0) {
        perror("nv_dobot_clear_alarms");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("[OK] ClearAlarms command acknowledged.\n");

    if (nv_dobot_close(&robot) < 0) {
        perror("nv_dobot_close");
        return 1;
    }

    return 0;
}

