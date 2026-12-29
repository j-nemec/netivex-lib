#include "netivex.h"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <errno.h>
#include <stdio.h>

static void test_no_alarms(void)
{
    nv_alarms_t alarms = {0};

    for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {
        assert(nv_alarms_is_active(&alarms, i) == 0);
    }

    puts("[OK] No active alarms");
}

static void test_alarm_bits(void)
{
    for (unsigned int id = 0; id < NV_ALARM_COUNT; id++) {

        nv_alarms_t alarms = {0};

        alarms.bits[id / 8] = (uint8_t)(1u << (id % 8));

        for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {
            assert(nv_alarms_is_active(&alarms, i) ==
                   (i == id));
        }
    }

    puts("[OK] All 128 alarm bits");
}

static void test_invalid_arguments(void) {
    nv_alarms_t alarms = {0};

    assert(nv_alarms_is_active(NULL, 0) == -1);
    assert(errno == EINVAL);

    assert(nv_alarms_is_active(&alarms, 128) == -1);
    assert(errno == EINVAL);

    puts("[OK] Invalid arguments");
}

int main(void) {
    test_no_alarms();
    test_alarm_bits();
    test_invalid_arguments();

    puts("\nNetivex: All alarm tests passed.");

    return 0;
}
