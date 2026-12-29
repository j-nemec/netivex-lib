#include <stdio.h>
#include "netivex.h"

int main(void)
{
    nv_dobot_t *robot = NULL;
    nv_alarms_t alarms;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("nv_dobot_open");
        return 1;
    }

    if (nv_dobot_get_alarms(robot, &alarms) < 0) {
        perror("nv_dobot_get_alarms");
        nv_dobot_close(&robot);
        return 1;
    }

    unsigned int count = 0;

    printf("=== NETIVEX - ROBOT ALARMS ===\n\n");

    for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {
        if (nv_alarms_is_active(&alarms, i) == 1) {
            printf("Active alarm: %u (0x%02X)\n", i, i);
            count++;
        }
    }

    if (count == 0) {
        printf("No active alarms.\n");
    } else {
        printf("Active alarms: %u\n", count);
    }

    if (nv_dobot_close(&robot) < 0) {
        perror("nv_dobot_close");
        return 1;
    }

    return 0;
}
