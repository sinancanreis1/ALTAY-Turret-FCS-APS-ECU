#include "altay/ballistics.h"

#include <math.h>
#include <string.h>

typedef struct {
    float v0_nominal;
    float mass_kg;
    float area_m2;
    float cd_base;
    float prop_temp_coeff;  /* m/s per degC */
    float efc_wear_coeff;   /* m/s loss per 100 EFC */
} ammo_profile_t;

static const ammo_profile_t kAmmoTable[3] = {
    /* APFSDS-T: slender tungsten rod, very flat trajectory */
    {1720.0f, 4.6f, 0.000531f, 0.19f, 0.85f, 3.2f},
    /* HEAT-MP: full-caliber fin-stabilized */
    {1140.0f, 11.5f, 0.011310f, 0.31f, 0.65f, 2.0f},
    /* HE-FRAG: heavy multipurpose */
    {950.0f, 14.0f, 0.011310f, 0.34f, 0.55f, 1.6f}
};

typedef struct {
    float x;
    float y;
    float vx;
    float vy;
} rk4_state_t;

static rk4_state_t rk4_deriv(const rk4_state_t *s, float drag_k, float headwind_mps) {
    const float vrx = s->vx + headwind_mps;
    const float vry = s->vy;
    const float speed = sqrtf((vrx * vrx) + (vry * vry));
    rk4_state_t d;
    d.x = s->vx;
    d.y = s->vy;
    d.vx = -drag_k * speed * vrx;
    d.vy = -9.80665f - (drag_k * speed * vry);
    return d;
}

static void simulate_trajectory(
    float v0,
    float launch_el_rad,
    float drag_k,
    float headwind_mps,
    float target_horiz_x,
    float *out_y_at_x,
    float *out_tof,
    float *out_v_impact) {
    rk4_state_t s;
    s.x = 0.0f;
    s.y = 0.0f;
    s.vx = v0 * cosf(launch_el_rad);
    s.vy = v0 * sinf(launch_el_rad);

    const float dt = 0.01f; /* 10 ms RK4 integration step */
    float t = 0.0f;
    const uint32_t max_steps = 800u; /* Up to 8 s TOF */

    for (uint32_t step = 0u; step < max_steps; ++step) {
        const rk4_state_t prev = s;

        const rk4_state_t k1 = rk4_deriv(&s, drag_k, headwind_mps);

        rk4_state_t s2 = {
            s.x + (0.5f * dt * k1.x),
            s.y + (0.5f * dt * k1.y),
            s.vx + (0.5f * dt * k1.vx),
            s.vy + (0.5f * dt * k1.vy)
        };
        const rk4_state_t k2 = rk4_deriv(&s2, drag_k, headwind_mps);

        rk4_state_t s3 = {
            s.x + (0.5f * dt * k2.x),
            s.y + (0.5f * dt * k2.y),
            s.vx + (0.5f * dt * k2.vx),
            s.vy + (0.5f * dt * k2.vy)
        };
        const rk4_state_t k3 = rk4_deriv(&s3, drag_k, headwind_mps);

        rk4_state_t s4 = {
            s.x + (dt * k3.x),
            s.y + (dt * k3.y),
            s.vx + (dt * k3.vx),
            s.vy + (dt * k3.vy)
        };
        const rk4_state_t k4 = rk4_deriv(&s4, drag_k, headwind_mps);

        s.x  += (dt / 6.0f) * (k1.x  + (2.0f * k2.x)  + (2.0f * k3.x)  + k4.x);
        s.y  += (dt / 6.0f) * (k1.y  + (2.0f * k2.y)  + (2.0f * k3.y)  + k4.y);
        s.vx += (dt / 6.0f) * (k1.vx + (2.0f * k2.vx) + (2.0f * k3.vx) + k4.vx);
        s.vy += (dt / 6.0f) * (k1.vy + (2.0f * k2.vy) + (2.0f * k3.vy) + k4.vy);
        t += dt;

        if (s.x >= target_horiz_x) {
            const float dx = s.x - prev.x;
            const float alpha = (dx > 1e-4f) ? ((target_horiz_x - prev.x) / dx) : 0.0f;
            *out_y_at_x = prev.y + (alpha * (s.y - prev.y));
            *out_tof = (t - dt) + (alpha * dt);
            const float vx_i = prev.vx + (alpha * (s.vx - prev.vx));
            const float vy_i = prev.vy + (alpha * (s.vy - prev.vy));
            *out_v_impact = sqrtf((vx_i * vx_i) + (vy_i * vy_i));
            return;
        }
        if (s.vx < 30.0f) {
            break;
        }
    }

    *out_y_at_x = s.y;
    *out_tof = t;
    *out_v_impact = sqrtf((s.vx * s.vx) + (s.vy * s.vy));
}

altay_status_t altay_ballistics_solve(
    const altay_ballistic_input_t *in,
    altay_ballistic_solution_t *out) {
    if ((in == NULL) || (out == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(out, 0, sizeof(*out));

    if ((!altay_isfinite_f(in->target_range_m)) ||
        (!altay_isfinite_f(in->target_el_rad)) ||
        (!altay_isfinite_f(in->target_cross_vel_mps)) ||
        (!altay_isfinite_f(in->target_radial_vel_mps)) ||
        (!altay_isfinite_f(in->crosswind_mps)) ||
        (!altay_isfinite_f(in->headwind_mps)) ||
        (!altay_isfinite_f(in->air_temp_c)) ||
        (!altay_isfinite_f(in->air_pressure_hpa)) ||
        (!altay_isfinite_f(in->propellant_temp_c)) ||
        (!altay_isfinite_f(in->trunnion_cant_rad)) ||
        (in->target_range_m < 100.0f) || (in->target_range_m > 5000.0f) ||
        ((uint8_t)in->ammo_type > (uint8_t)ALTAY_AMMO_HE_FRAG)) {
        return ALTAY_ERR_INVALID_ARG;
    }

    const ammo_profile_t *prof = &kAmmoTable[(uint8_t)in->ammo_type];

    /* Effective muzzle velocity with propellant temperature & barrel EFC wear */
    float v0 = prof->v0_nominal
        + (prof->prop_temp_coeff * (in->propellant_temp_c - 21.0f))
        - (prof->efc_wear_coeff * ((float)in->barrel_efc_rounds / 100.0f));
    v0 = altay_clamp_f(v0, 400.0f, 1900.0f);

    /* Air density via ideal gas law: rho = P / (R * T_K) */
    const float temp_k = altay_clamp_f(in->air_temp_c + 273.15f, 220.0f, 340.0f);
    const float pressure_pa = altay_clamp_f(in->air_pressure_hpa, 600.0f, 1100.0f) * 100.0f;
    const float air_rho = pressure_pa / (287.058f * temp_k);
    const float drag_k = (0.5f * air_rho * prof->cd_base * prof->area_m2) / prof->mass_kg;

    /* Initial TOF estimate for radial velocity prediction */
    float tof = in->target_range_m / v0;
    float eff_range = altay_clamp_f(in->target_range_m + (in->target_radial_vel_mps * tof), 100.0f, 5200.0f);

    const float target_x = eff_range * cosf(in->target_el_rad);
    const float target_y = eff_range * sinf(in->target_el_rad);

    /* Bounded secant/Newton refinement of superelevation via RK4 (6 iterations) */
    float super_el = (0.5f * 9.80665f * tof * tof) / eff_range;
    float y_at_x = 0.0f;
    float v_imp = v0;

    for (uint8_t iter = 0u; iter < 6u; ++iter) {
        const float launch_el = in->target_el_rad + super_el;
        simulate_trajectory(v0, launch_el, drag_k, in->headwind_mps, target_x, &y_at_x, &tof, &v_imp);
        const float y_err = target_y - y_at_x;
        if (altay_abs_f(y_err) < 0.02f) {
            break;
        }
        /* Angle correction = y_err / target_x */
        super_el = altay_clamp_f(super_el + (y_err / target_x), -0.05f, 0.35f);
    }

    /* Update effective range with converged TOF */
    eff_range = altay_clamp_f(in->target_range_m + (in->target_radial_vel_mps * tof), 100.0f, 5200.0f);

    /* Crosswind drift (Didion lag formula: drift = W_cross * (TOF - R / v0)) */
    const float lag_time = altay_clamp_f(tof - (eff_range / v0), 0.0f, tof);
    const float wind_drift_m = in->crosswind_mps * lag_time;
    const float wind_drift_rad = -wind_drift_m / eff_range;

    /* Moving target azimuth lead angle */
    const float lead_az_rad = atan2f(in->target_cross_vel_mps * tof, eff_range);

    /* Trunnion cant rotates superelevation plane */
    const float cant_cos = cosf(in->trunnion_cant_rad);
    const float cant_sin = sinf(in->trunnion_cant_rad);
    const float el_cant_comp = super_el * cant_cos;
    const float az_cant_comp = -super_el * cant_sin;

    out->superelevation_rad = el_cant_comp;
    out->lead_az_rad = lead_az_rad;
    out->wind_drift_rad = wind_drift_rad;
    out->cant_az_rad = az_cant_comp;
    out->azimuth_offset_rad = lead_az_rad + wind_drift_rad + az_cant_comp;
    out->muzzle_vel_mps = v0;
    out->time_of_flight_s = tof;
    out->impact_vel_mps = v_imp;
    out->solution_valid = (altay_abs_f(target_y - y_at_x) < 0.5f) && (tof > 0.01f);
    return ALTAY_OK;
}
