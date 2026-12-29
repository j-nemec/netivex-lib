#ifndef NETIVEX_H
#define NETIVEX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct nv_dobot nv_dobot_t;

typedef struct
{
    float x;
    float y;
    float z;
    float r;

    float j1;
    float j2;
    float j3;
    float j4;

} nv_pose_t;

#define NV_ALARM_BYTES 16u
#define NV_ALARM_COUNT (NV_ALARM_BYTES * 8u)

typedef struct {
    uint8_t bits[NV_ALARM_BYTES];
} nv_alarms_t;

int nv_dobot_open(nv_dobot_t **robot, const char *device);
int nv_dobot_close(nv_dobot_t **robot);
int nv_dobot_get_pose(nv_dobot_t *robot, nv_pose_t *pose);
int nv_dobot_get_alarms(nv_dobot_t *robot, nv_alarms_t *alarms);
int nv_alarms_is_active(const nv_alarms_t *alarms, unsigned int alarm_id);
int nv_dobot_clear_alarms(nv_dobot_t *robot);
int nv_dobot_queue_get_index(nv_dobot_t *robot, uint64_t *index);
int nv_dobot_queue_start(nv_dobot_t *robot);
int nv_dobot_queue_stop(nv_dobot_t *robot);
int nv_dobot_queue_clear(nv_dobot_t *robot);
int nv_dobot_home_enqueue(nv_dobot_t *robot, uint64_t *index);
int nv_dobot_queue_wait(nv_dobot_t *robot, uint64_t target_index, int timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
