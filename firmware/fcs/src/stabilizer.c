#include "altay/stabilizer.h"

#include <math.h>
#include <string.h>

altay_status_t altay_stab_init(altay_stabilizer_t *stab) {
    if (stab == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(stab, 0, sizeof(*stab));

    /* Cascade tuning for ALTAY 120mm turret (J_az=4200, J_el=650 kg*m^2):
     * Inner velocity loop bandwidth ~45 rad/s, outer position loop ~12 rad/s
     * (>3.5x separation ensures critically damped response and >65 deg phase margin). */
    stab->kp_pos_az = 12.0f;
    stab->kp_pos_el = 14.0f;

    stab->kp_vel_az = 185000.0f;
    stab->ki_vel_az = 420000.0f;

    stab->kp_vel_el = 32000.0f;
    stab->ki_vel_el = 90000.0f;

    stab->kf_hull_gyro = 0.95f;
    return ALTAY_OK;
}

void altay_stab_reset(altay_stabilizer_t *stab) {
    if (stab == NULL) {
        return;
    }
    stab->int_vel_az = 0.0f;
    stab->int_vel_el = 0.0f;
    stab->prev_hull_yaw_rate = 0.0f;
    stab->prev_hull_el_rate = 0.0f;
    stab->rms_sq_ema = 0.0f;
    stab->sample_count = 0u;
}

float altay_stab_min_elevation_rad(float turret_rel_az_rad) {
    const float az = altay_wrap_pi_f(turret_rel_az_rad);
    const float abs_az = altay_abs_f(az);
    /* Rear engine deck spans +/- 35 degrees around 180 degrees (pi rad) */
    const float rear_start = 145.0f * ALTAY_DEG_TO_RAD_F;
    if (abs_az >= rear_start) {
        return ALTAY_EL_REAR_DECK_MIN_RAD;
    }
    return ALTAY_EL_MIN_RAD;
}

altay_status_t altay_stab_step(
    altay_stabilizer_t *stab,
    const altay_stab_input_t *in,
    float dt_s,
    altay_stab_output_t *out) {
    if ((stab == NULL) || (in == NULL) || (out == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((dt_s <= 0.0f) || (dt_s > 0.05f)) {
        return ALTAY_ERR_INVALID_ARG;
    }

    (void)memset(out, 0, sizeof(*out));

    /* Security/Safety Guard: reject NaN/Inf sensor poisoning before touching integrators */
    if ((!altay_isfinite_f(in->cmd_inertial_az_rad)) ||
        (!altay_isfinite_f(in->cmd_inertial_el_rad)) ||
        (!altay_isfinite_f(in->cmd_az_rate_ff_rps)) ||
        (!altay_isfinite_f(in->cmd_el_rate_ff_rps)) ||
        (!altay_isfinite_f(in->hull_yaw_rad)) ||
        (!altay_isfinite_f(in->hull_pitch_rad)) ||
        (!altay_isfinite_f(in->hull_roll_rad)) ||
        (!altay_isfinite_f(in->hull_yaw_rate_rps)) ||
        (!altay_isfinite_f(in->hull_pitch_rate_rps)) ||
        (!altay_isfinite_f(in->hull_roll_rate_rps)) ||
        (!altay_isfinite_f(in->turret_rel_az_rad)) ||
        (!altay_isfinite_f(in->gun_rel_el_rad)) ||
        (!altay_isfinite_f(in->turret_inertial_az_rate_rps)) ||
        (!altay_isfinite_f(in->gun_inertial_el_rate_rps))) {
        return ALTAY_ERR_INVALID_ARG;
    }

    if (!in->stab_enabled) {
        stab->int_vel_az *= 0.95f;
        stab->int_vel_el *= 0.95f;
        return ALTAY_OK;
    }

    /* Project hull pitch/roll onto current turret azimuth plane */
    const float cos_az = cosf(in->turret_rel_az_rad);
    const float sin_az = sinf(in->turret_rel_az_rad);
    const float hull_el_contrib = (in->hull_pitch_rad * cos_az) - (in->hull_roll_rad * sin_az);
    const float hull_el_rate_contrib = (in->hull_pitch_rate_rps * cos_az) - (in->hull_roll_rate_rps * sin_az);

    /* Current inertial gun line-of-sight */
    const float cur_inertial_az = altay_wrap_pi_f(in->hull_yaw_rad + in->turret_rel_az_rad);
    const float cur_inertial_el = hull_el_contrib + in->gun_rel_el_rad;

    /* Enforce dynamic rear deck clearance and mechanical elevation stops */
    const float min_rel_el = altay_stab_min_elevation_rad(in->turret_rel_az_rad);
    const float desired_rel_el = in->cmd_inertial_el_rad - hull_el_contrib;
    float safe_inertial_el = in->cmd_inertial_el_rad;
    if (desired_rel_el < min_rel_el) {
        safe_inertial_el = hull_el_contrib + min_rel_el;
        out->deck_clearance_clamped = true;
    } else if (desired_rel_el > ALTAY_EL_MAX_RAD) {
        safe_inertial_el = hull_el_contrib + ALTAY_EL_MAX_RAD;
        out->deck_clearance_clamped = true;
    }

    /* Inertial pointing errors */
    const float err_az = altay_wrap_pi_f(in->cmd_inertial_az_rad - cur_inertial_az);
    const float err_el = safe_inertial_el - cur_inertial_el;

    /* Outer position loop + Kalman target-rate feedforward -> commanded inertial angular rates */
    const float cmd_rate_az = altay_clamp_f((stab->kp_pos_az * err_az) + in->cmd_az_rate_ff_rps, -ALTAY_AZ_MAX_SLEW_RPS, ALTAY_AZ_MAX_SLEW_RPS);
    const float cmd_rate_el = altay_clamp_f((stab->kp_pos_el * err_el) + in->cmd_el_rate_ff_rps, -ALTAY_EL_MAX_SLEW_RPS, ALTAY_EL_MAX_SLEW_RPS);

    /* Inner inertial velocity loop */
    const float vel_err_az = cmd_rate_az - in->turret_inertial_az_rate_rps;
    const float vel_err_el = cmd_rate_el - in->gun_inertial_el_rate_rps;

    /* Gyro acceleration + viscous coupling feedforward opposes base motion immediately */
    float hull_yaw_acc = 0.0f;
    float hull_el_acc = 0.0f;
    if (stab->sample_count > 0u) {
        hull_yaw_acc = altay_clamp_f((in->hull_yaw_rate_rps - stab->prev_hull_yaw_rate) / dt_s, -15.0f, 15.0f);
        hull_el_acc = altay_clamp_f((hull_el_rate_contrib - stab->prev_hull_el_rate) / dt_s, -15.0f, 15.0f);
    }
    stab->prev_hull_yaw_rate = in->hull_yaw_rate_rps;
    stab->prev_hull_el_rate = hull_el_rate_contrib;

    const float ff_az = -stab->kf_hull_gyro * ((4200.0f * hull_yaw_acc) + (280.0f * in->hull_yaw_rate_rps));
    const float ff_el = -stab->kf_hull_gyro * ((650.0f * hull_el_acc) + (75.0f * hull_el_rate_contrib));

    /* Integrate with conditional clamping (anti-windup) */
    const float raw_az = (stab->kp_vel_az * vel_err_az) + stab->int_vel_az + ff_az;
    const float sat_az = altay_clamp_f(raw_az, -ALTAY_AZ_MAX_TORQUE_NM, ALTAY_AZ_MAX_TORQUE_NM);
    if ((altay_abs_f(raw_az) < ALTAY_AZ_MAX_TORQUE_NM) || ((raw_az * vel_err_az) < 0.0f)) {
        stab->int_vel_az = altay_clamp_f(
            stab->int_vel_az + (stab->ki_vel_az * vel_err_az * dt_s),
            -ALTAY_AZ_MAX_TORQUE_NM * 0.7f,
            ALTAY_AZ_MAX_TORQUE_NM * 0.7f);
    }

    const float raw_el = (stab->kp_vel_el * vel_err_el) + stab->int_vel_el + ff_el;
    const float sat_el = altay_clamp_f(raw_el, -ALTAY_EL_MAX_TORQUE_NM, ALTAY_EL_MAX_TORQUE_NM);
    if ((altay_abs_f(raw_el) < ALTAY_EL_MAX_TORQUE_NM) || ((raw_el * vel_err_el) < 0.0f)) {
        stab->int_vel_el = altay_clamp_f(
            stab->int_vel_el + (stab->ki_vel_el * vel_err_el * dt_s),
            -ALTAY_EL_MAX_TORQUE_NM * 0.7f,
            ALTAY_EL_MAX_TORQUE_NM * 0.7f);
    }

    /* During active 120mm recoil pulse, damp torque transients smoothly */
    const float recoil_scale = in->recoil_active ? 0.65f : 1.0f;
    out->az_torque_nm = sat_az * recoil_scale;
    out->el_torque_nm = sat_el * recoil_scale;

    out->err_az_mrad = err_az * ALTAY_RAD_TO_MRAD_F;
    out->err_el_mrad = err_el * ALTAY_RAD_TO_MRAD_F;
    out->err_total_mrad = sqrtf((out->err_az_mrad * out->err_az_mrad) + (out->err_el_mrad * out->err_el_mrad));

    /* Exponential moving RMS for steady-state tracking verification */
    const float err_sq = out->err_total_mrad * out->err_total_mrad;
    if (stab->sample_count == 0u) {
        stab->rms_sq_ema = err_sq;
    } else {
        stab->rms_sq_ema = (0.985f * stab->rms_sq_ema) + (0.015f * err_sq);
    }
    stab->sample_count++;

    out->rms_err_mrad = sqrtf(stab->rms_sq_ema);
    out->coincidence_gate_ok = (out->err_total_mrad <= ALTAY_COINCIDENCE_GATE_MRAD) && (!out->deck_clearance_clamped);
    return ALTAY_OK;
}
