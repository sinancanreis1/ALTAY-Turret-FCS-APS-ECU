#include "altay/kalman_tracker.h"

#include <math.h>
#include <string.h>

static void kf1d_predict(altay_kf1d_t *s, float dt, float q_accel) {
    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt2 * dt2;

    s->pos += s->vel * dt;

    const float p00_new = s->p00 + (2.0f * dt * s->p01) + (dt2 * s->p11) + (0.25f * dt4 * q_accel);
    const float p01_new = s->p01 + (dt * s->p11) + (0.5f * dt3 * q_accel);
    const float p11_new = s->p11 + (dt2 * q_accel);

    s->p00 = p00_new;
    s->p01 = p01_new;
    s->p11 = p11_new;
}

static void kf1d_update(altay_kf1d_t *s, float z, float r_var) {
    const float innov = z - s->pos;
    const float s_cov = s->p00 + r_var;
    if (s_cov <= 1e-6f) {
        return;
    }
    const float k0 = s->p00 / s_cov;
    const float k1 = s->p01 / s_cov;

    s->pos += k0 * innov;
    s->vel += k1 * innov;

    const float p00_new = (1.0f - k0) * s->p00;
    const float p01_new = (1.0f - k0) * s->p01;
    const float p11_new = s->p11 - (k1 * s->p01);

    s->p00 = (p00_new > 1e-5f) ? p00_new : 1e-5f;
    s->p01 = p01_new;
    s->p11 = (p11_new > 1e-5f) ? p11_new : 1e-5f;
}

altay_status_t altay_kf_init(altay_kalman_tracker_t *kf) {
    if (kf == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(kf, 0, sizeof(*kf));
    kf->process_accel_var = 6.25f;   /* 2.5 m/s^2 armored target maneuverability */
    kf->meas_pos_var = 4.0f;         /* 2.0 m 1-sigma LRF/optics fusion noise */
    kf->gate_sigma_sq = 25.0f;       /* 5-sigma chi-squared Mahalanobis gate */
    return ALTAY_OK;
}

void altay_kf_reset(altay_kalman_tracker_t *kf) {
    if (kf == NULL) {
        return;
    }
    const float q = kf->process_accel_var;
    const float r = kf->meas_pos_var;
    const float g = kf->gate_sigma_sq;
    (void)memset(kf, 0, sizeof(*kf));
    kf->process_accel_var = q;
    kf->meas_pos_var = r;
    kf->gate_sigma_sq = g;
}

altay_status_t altay_kf_predict(altay_kalman_tracker_t *kf, float dt_s) {
    if (kf == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((dt_s <= 0.0f) || (dt_s > 0.5f)) {
        return ALTAY_ERR_INVALID_ARG;
    }
    if (!kf->initialized) {
        return ALTAY_OK;
    }

    for (uint8_t i = 0u; i < 3u; ++i) {
        kf1d_predict(&kf->axis[i], dt_s, kf->process_accel_var);
    }
    kf->coast_ticks++;
    return ALTAY_OK;
}

altay_status_t altay_kf_update_spherical(
    altay_kalman_tracker_t *kf,
    float range_m,
    float inertial_az_rad,
    float inertial_el_rad,
    bool *out_accepted) {
    if (kf == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((!altay_isfinite_f(range_m)) || (!altay_isfinite_f(inertial_az_rad)) ||
        (!altay_isfinite_f(inertial_el_rad)) ||
        (range_m < 50.0f) || (range_m > 6000.0f)) {
        if (out_accepted != NULL) {
            *out_accepted = false;
        }
        return ALTAY_ERR_INVALID_ARG;
    }

    const float cos_el = cosf(inertial_el_rad);
    const float z[3] = {
        range_m * cos_el * cosf(inertial_az_rad),
        range_m * cos_el * sinf(inertial_az_rad),
        range_m * sinf(inertial_el_rad)
    };

    if (!kf->initialized) {
        for (uint8_t i = 0u; i < 3u; ++i) {
            kf->axis[i].pos = z[i];
            kf->axis[i].vel = 0.0f;
            kf->axis[i].p00 = kf->meas_pos_var;
            kf->axis[i].p01 = 0.0f;
            kf->axis[i].p11 = 400.0f; /* 20 m/s initial velocity uncertainty */
        }
        kf->initialized = true;
        kf->update_count = 1u;
        kf->coast_ticks = 0u;
        if (out_accepted != NULL) {
            *out_accepted = true;
        }
        return ALTAY_OK;
    }

    /* 3D Mahalanobis squared distance gate (rejects LRF clutter/foliage spikes) */
    float maha_sq = 0.0f;
    for (uint8_t i = 0u; i < 3u; ++i) {
        const float innov = z[i] - kf->axis[i].pos;
        const float s_cov = kf->axis[i].p00 + kf->meas_pos_var;
        maha_sq += (innov * innov) / ((s_cov > 1e-4f) ? s_cov : 1e-4f);
    }

    if ((kf->update_count >= 5u) && (maha_sq > (3.0f * kf->gate_sigma_sq))) {
        kf->rejected_outliers++;
        if (out_accepted != NULL) {
            *out_accepted = false;
        }
        return ALTAY_OK;
    }

    for (uint8_t i = 0u; i < 3u; ++i) {
        kf1d_update(&kf->axis[i], z[i], kf->meas_pos_var);
    }
    kf->update_count++;
    kf->coast_ticks = 0u;
    if (out_accepted != NULL) {
        *out_accepted = true;
    }
    return ALTAY_OK;
}

altay_status_t altay_kf_get_estimate(
    const altay_kalman_tracker_t *kf,
    altay_track_estimate_t *out) {
    if ((kf == NULL) || (out == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(out, 0, sizeof(*out));
    if (!kf->initialized) {
        return ALTAY_OK;
    }

    out->pos_m.x = kf->axis[0].pos;
    out->pos_m.y = kf->axis[1].pos;
    out->pos_m.z = kf->axis[2].pos;
    out->vel_mps.x = kf->axis[0].vel;
    out->vel_mps.y = kf->axis[1].vel;
    out->vel_mps.z = kf->axis[2].vel;

    const float horiz = sqrtf((out->pos_m.x * out->pos_m.x) + (out->pos_m.y * out->pos_m.y));
    const float rng = sqrtf((horiz * horiz) + (out->pos_m.z * out->pos_m.z));
    out->range_m = rng;
    out->az_rad = atan2f(out->pos_m.y, out->pos_m.x);
    out->el_rad = atan2f(out->pos_m.z, (horiz > 1e-3f) ? horiz : 1e-3f);

    if (rng > 1.0f) {
        /* Unit LOS vector u_r and lateral right vector u_cross */
        const float ux = out->pos_m.x / rng;
        const float uy = out->pos_m.y / rng;
        const float uz = out->pos_m.z / rng;
        out->radial_vel_mps = (out->vel_mps.x * ux) + (out->vel_mps.y * uy) + (out->vel_mps.z * uz);

        const float cx = -sinf(out->az_rad);
        const float cy = cosf(out->az_rad);
        out->cross_vel_mps = (out->vel_mps.x * cx) + (out->vel_mps.y * cy);
    }

    /* Valid if coasting has not exceeded 2.0 seconds (400 ticks at 200 Hz) */
    out->coasting = (kf->coast_ticks > 20u);
    out->track_valid = (kf->coast_ticks < 400u) && (rng >= 50.0f);
    return ALTAY_OK;
}
