#ifndef NETIVEX_H
#define NETIVEX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct nv_dobot nv_dobot_t;

// Změřená poloha robota včetně joint angles
typedef struct {
    float x;
    float y;
    float z;
    float r;

    float j1;
    float j2;
    float j3;
    float j4;

} nv_pose_t;

// Požadovaná poloha X, Y, Z a R
typedef struct {
    float x;
    float y;
    float z;
    float r;

} nv_ptp_target_t;

typedef struct {
    float dx;
    float dy;
    float dz;
    float dr;
} nv_ptp_delta_t;

typedef struct {
    float xyz_velocity;
    float r_velocity;
    float xyz_acceleration;
    float r_acceleration;
} nv_ptp_coordinate_params_t;

typedef struct {
    float velocity_percent;
    float acceleration_percent;

} nv_ptp_common_params_t;

typedef struct {
    float velocity[4];
    float acceleration[4];
} nv_ptp_joint_params_t;

typedef struct {
    float jump_height_mm;
    float z_limit_mm;
} nv_ptp_jump_params_t;

#define NV_ALARM_BYTES 16u
#define NV_ALARM_COUNT (NV_ALARM_BYTES * 8u)

typedef struct {
    uint8_t bits[NV_ALARM_BYTES];
} nv_alarms_t;

typedef struct {
    uint8_t enabled;
    uint8_t sucking;
} nv_suction_state_t;

/*
 * IMPORTANT:
 *
 * Dobot Communication Protocol V1.1.5
 * swaps DO and PWM enumeration values.
 *
 * The DO value follows API Description V1.2.3
 * and was verified using USB packet captures
 * and physical voltage measurements:
 *
 * EIO13: 5.0 V
 * EIO14: 3.3 V
 *
 * Wireshark saved me, and my head still hurts.
 *
 * Dedicated to all future explorers of the
 * endless universe of serial communication,
 * ever-changing firmware, and the mysterious
 * implementations of Dobot.
 *
 * Trust the measurements, not just the documentation.
 *
 * Josef Nemec, December 30, 2026
 */
typedef enum {
    NV_IO_MODE_DUMMY = 0,
    NV_IO_MODE_DO = 1,
    NV_IO_MODE_PWM = 2,
    NV_IO_MODE_DI = 3,
    NV_IO_MODE_ADC = 4
} nv_io_mode_t;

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
int nv_dobot_ptp_get_common_params(nv_dobot_t *robot, nv_ptp_common_params_t *params);
int nv_dobot_ptp_set_common_params(nv_dobot_t *robot, const nv_ptp_common_params_t *params);
int nv_dobot_movj_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index);
int nv_dobot_movl_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index);
int nv_dobot_ptp_get_jump_params(nv_dobot_t *robot, nv_ptp_jump_params_t *params);
int nv_dobot_ptp_set_jump_params(nv_dobot_t *robot, const nv_ptp_jump_params_t *params);
int nv_dobot_jump_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index);
int nv_dobot_movl_relative_enqueue(nv_dobot_t *robot, const nv_ptp_delta_t *delta, uint64_t *index);
int nv_dobot_ptp_get_joint_params(nv_dobot_t *robot, nv_ptp_joint_params_t *params);
int nv_dobot_ptp_set_joint_params(nv_dobot_t *robot, const nv_ptp_joint_params_t *params);
int nv_dobot_ptp_get_coordinate_params(nv_dobot_t *robot, nv_ptp_coordinate_params_t *params);
int nv_dobot_ptp_set_coordinate_params(nv_dobot_t *robot, const nv_ptp_coordinate_params_t *params);
int nv_dobot_suction_get(nv_dobot_t *robot, nv_suction_state_t *state);
int nv_dobot_suction_set(nv_dobot_t *robot, const nv_suction_state_t *state);
int nv_dobot_io_set_mode(nv_dobot_t *robot, unsigned int address, nv_io_mode_t mode);
int nv_dobot_digital_output_set(nv_dobot_t *robot, unsigned int address, unsigned int level);
int nv_dobot_io_get_adc(nv_dobot_t *robot, unsigned int address, uint16_t *value);
int nv_dobot_queue_force_stop(nv_dobot_t *robot);
int nv_dobot_motion_prepare(nv_dobot_t *robot, int timeout_ms);

/*
 * Dobot high-level motion API
 *
 * Motion preparation explicitly stops queue execution
 * and clears pending commands.
 *
 * Requires exclusive ownership of the robot connection.
 * Concurrent calls are not supported.
 *
 * Motion functions are blocking and share a single
 * operation deadline.
 *
 * Return value:
 *   0  - success
 *  -1  - failure (errno is set)
 *
 * A failed motion sequence invalidates motion readiness.
 *
 * A best-effort stop after failure may exceed the
 * specified operation timeout.
 *
 * Successful completion confirms the expected queue
 * index, not independent physical position accuracy.
 *
 * Queue control is not a safety-rated emergency stop.
 */

int nv_dobot_home(nv_dobot_t *robot, int timeout_ms);
int nv_dobot_movj(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms);
int nv_dobot_movl(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms);
int nv_dobot_jump(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms);
int nv_dobot_movl_relative(nv_dobot_t *robot, const nv_ptp_delta_t *delta, int timeout_ms);

/*
 * Dobot high-level I/O API
 */

int nv_dobot_pin_mode(nv_dobot_t *robot, unsigned int pin, nv_io_mode_t mode);
int nv_dobot_digital_write(nv_dobot_t *robot, unsigned int pin, unsigned int value);
int nv_dobot_analog_read(nv_dobot_t *robot, unsigned int pin, uint16_t *value);

/*
 * Dobot high-level suction API
 */

int nv_dobot_suction_on(nv_dobot_t *robot);
int nv_dobot_suction_off(nv_dobot_t *robot);
int nv_dobot_suction_disable(nv_dobot_t *robot);

#ifdef __cplusplus
}
#endif

#endif
