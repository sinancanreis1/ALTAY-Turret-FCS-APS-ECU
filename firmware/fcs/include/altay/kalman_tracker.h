/**
 * @file kalman_tracker.h
 * @brief Zero-heap 3D Decoupled Constant-Velocity Kalman Target Tracker
 *        with Mahalanobis innovation outlier gating and LOS occlusion coasting.
 */

#ifndef ALTAY_KALMAN_TRACKER_H
#define ALTAY_KALMAN_TRACKER_H

#include "altay/altay_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* 1D position + velocity state & 2x2 covariance per axis */
    float pos;
    float vel;
    float p00;
    float p01;
    float p11;
} altay_kf1d_t;

typedef struct {
    altay_kf1d_t axis[3];       /**< X (North), Y (East), Z (Up) in local inertial frame */
    float process_accel_var;    /**< Process acceleration noise variance (m/s^2)^2 */
    float meas_pos_var;         /**< Measurement noise variance (m^2) */
    float gate_sigma_sq;        /**< Squared innovation gate (e.g., 16.0 = 4-sigma) */
    bool initialized;
    uint32_t update_count;
    uint32_t coast_ticks;
    uint32_t rejected_outliers;
} altay_kalman_tracker_t;

typedef struct {
    altay_vec3_t pos_m;
    altay_vec3_t vel_mps;
    float range_m;
    float az_rad;
    float el_rad;
    float cross_vel_mps;        /**< Lateral target velocity perpendicular to LOS */
    float radial_vel_mps;       /**< Radial target velocity along LOS (+opening) */
    bool track_valid;
    bool coasting;
} altay_track_estimate_t;

altay_status_t altay_kf_init(altay_kalman_tracker_t *kf);
void altay_kf_reset(altay_kalman_tracker_t *kf);

/**
 * @brief Predict target state forward by dt_s (supports coasting during smoke/occlusion).
 */
altay_status_t altay_kf_predict(altay_kalman_tracker_t *kf, float dt_s);

/**
 * @brief Update tracker with new spherical LRF/optics measurement (range, inertial az, inertial el).
 *        Outlier measurements exceeding Mahalanobis gate are rejected safely.
 */
altay_status_t altay_kf_update_spherical(
    altay_kalman_tracker_t *kf,
    float range_m,
    float inertial_az_rad,
    float inertial_el_rad,
    bool *out_accepted);

/**
 * @brief Extract current smoothed target estimate and LOS velocity projections.
 */
altay_status_t altay_kf_get_estimate(
    const altay_kalman_tracker_t *kf,
    altay_track_estimate_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_KALMAN_TRACKER_H */
