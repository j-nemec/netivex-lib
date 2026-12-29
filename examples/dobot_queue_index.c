#include <stdio.h>
#include <inttypes.h>

#include "netivex.h"

int main(void)
{
    nv_dobot_t *robot = NULL;

    uint64_t index;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("nv_dobot_open");
        return 1;
    }

    if (nv_dobot_queue_get_index(robot, &index) < 0) {
        perror("nv_dobot_queue_get_index");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("=== NETIVEX - QUEUE INDEX ===\n\n");
    printf("Current index: %" PRIu64 "\n", index);

    if (nv_dobot_close(&robot) < 0) {
        perror("nv_dobot_close");
        return 1;
    }

    return 0;
}
