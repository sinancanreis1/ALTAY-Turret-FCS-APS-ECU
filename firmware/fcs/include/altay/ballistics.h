/**
 * @file ballistics.h
 * @brief VOLKAN-II Class 120mm L/55 External Ballistics Computer using
 *        4th-Order Runge-Kutta (RK4) trajectory integration with meteorological,
 *        barrel wear, propellant temp, trunnion cant, and moving-target lead.
 */

#ifndef ALTAY_BALLISTICS_H
#define ALTAY_BALLISTICS_H

#include "altay/altay_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ALTAY_AMMO_APFSDS_T = 0u, /**< 120mm MKE APFSDS-T (1720 m/s kinetic penetrator) */
    ALTAY_AMMO_HEAT_MP  = 1u, /**< 120mm HEAT-MP-T (1140 m/s shaped charge) */
    ALTAY_AMMO_HE_FRAG  = 2u  /**< 120mm HE-FRAG (950 m/s programmable) */
} altay_ammo_type_t;

typedef struct {
    altay_ammo_type_t ammo_type;
    float target_range_m;       /**< LRF slant range [100..5000 m] */
    float target_el_rad;        /**< Target elevation angle above horizon */
    float target_cross_vel_mps; /**< Relative lateral velocity (m/s, +right) */
    float target_radial_vel_mps;/**< Relative closing/opening velocity (+opening) */
    float crosswind_mps;        /**< Crosswind perpendicular to LOS (+right) */
    float headwind_mps;         /**< Headwind along LOS (+against projectile) */
    float air_temp_c;           /**< Ambient air temperature (C) */
    float air_pressure_hpa;     /**< Ambient barometric pressure (hPa) */
    float propellant_temp_c;    /**< Ammo propellant temperature (C, nominal 21C) */
    float trunnion_cant_rad;    /**< Turret lateral tilt (cant) angle (rad) */
    uint16_t barrel_efc_rounds; /**< Equivalent Full Charges (barrel wear) */
} altay_ballistic_input_t;

typedef struct {
    float superelevation_rad;   /**< Elevation offset above target LOS */
    float azimuth_offset_rad;   /**< Total azimuth lead + wind + cant offset */
    float lead_az_rad;          /**< Moving target lead component */
    float wind_drift_rad;       /**< Crosswind drift compensation */
    float cant_az_rad;          /**< Trunnion cant azimuth coupling */
    float muzzle_vel_mps;       /**< Effective muzzle velocity after temp & wear */
    float time_of_flight_s;     /**< RK4 integrated flight time to target */
    float impact_vel_mps;       /**< Terminal velocity at target range */
    bool solution_valid;
} altay_ballistic_solution_t;

/**
 * @brief Solve 120mm external ballistic firing solution deterministically via RK4.
 */
altay_status_t altay_ballistics_solve(
    const altay_ballistic_input_t *in,
    altay_ballistic_solution_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_BALLISTICS_H */
