/**
 * @file stabilizer.h
 * @brief VOLKAN-II Class 2-Axis (Azimuth/Elevation) Inertial Gun & Turret
 *        Stabilization Controller (1000 Hz Cascade Position/Rate + Gyro Feedforward
 *        + Rear Engine Deck Clearance Limiter + Coincidence Gate).
 */

#ifndef ALTAY_STABILIZER_H
#define ALTAY_STABILIZER_H

#include "altay/altay_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Physical limits for ALTAY 120mm L/55 Turret */
#define ALTAY_AZ_MAX_SLEW_RPS       (45.0f * ALTAY_DEG_TO_RAD_F)
#define ALTAY_EL_MAX_SLEW_RPS       (25.0f * ALTAY_DEG_TO_RAD_F)
#define ALTAY_EL_MIN_RAD            (-8.0f * ALTAY_DEG_TO_RAD_F)
#define ALTAY_EL_REAR_DECK_MIN_RAD  (3.0f  * ALTAY_DEG_TO_RAD_F)
#define ALTAY_EL_MAX_RAD            (20.0f * ALTAY_DEG_TO_RAD_F)
#define ALTAY_AZ_MAX_TORQUE_NM      48000.0f
#define ALTAY_EL_MAX_TORQUE_NM      14000.0f
#define ALTAY_COINCIDENCE_GATE_MRAD 0.35f

typedef struct {
    /* Inertial desired aim angles & target angular rate feedforward */
    float cmd_inertial_az_rad;
    float cmd_inertial_el_rad;
    float cmd_az_rate_ff_rps;
    float cmd_el_rate_ff_rps;

    /* Hull attitude and body angular rates (from RT3 IMU/INS) */
    float hull_yaw_rad;
    float hull_pitch_rad;
    float hull_roll_rad;
    float hull_yaw_rate_rps;
    float hull_pitch_rate_rps;
    float hull_roll_rate_rps;

    /* Turret/Gun encoders (hull-relative) & turret-mounted gyros (inertial) */
    float turret_rel_az_rad;
    float gun_rel_el_rad;
    float turret_inertial_az_rate_rps;
    float gun_inertial_el_rate_rps;

    bool stab_enabled;
    bool recoil_active;
} altay_stab_input_t;

typedef struct {
    float az_torque_nm;
    float el_torque_nm;
    float err_az_mrad;
    float err_el_mrad;
    float err_total_mrad;
    float rms_err_mrad;
    bool coincidence_gate_ok;
    bool deck_clearance_clamped;
} altay_stab_output_t;

typedef struct {
    /* Outer position loop gains */
    float kp_pos_az;
    float kp_pos_el;

    /* Inner inertial velocity loop PI gains */
    float kp_vel_az;
    float ki_vel_az;
    float kp_vel_el;
    float ki_vel_el;

    /* Gyro feedforward gain (0..1) */
    float kf_hull_gyro;

    /* Integrator states & previous gyro rates for acceleration feedforward */
    float int_vel_az;
    float int_vel_el;
    float prev_hull_yaw_rate;
    float prev_hull_el_rate;

    /* Running RMS error estimator */
    float rms_sq_ema;
    uint32_t sample_count;
} altay_stabilizer_t;

altay_status_t altay_stab_init(altay_stabilizer_t *stab);
void altay_stab_reset(altay_stabilizer_t *stab);

/**
 * @brief Compute dynamic minimum safe gun elevation (prevents rear engine deck collision).
 */
float altay_stab_min_elevation_rad(float turret_rel_az_rad);

/**
 * @brief Step 2-axis stabilization loop (called at 1000 Hz, dt_s = 0.001f).
 */
altay_status_t altay_stab_step(
    altay_stabilizer_t *stab,
    const altay_stab_input_t *in,
    float dt_s,
    altay_stab_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_STABILIZER_H */
