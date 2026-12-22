#include "altay/ballistics.h"
#include "altay/kalman_tracker.h"
#include "altay/stabilizer.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[FAIL] %s (line %d)\n", (msg), __LINE__); \
        std::exit(1); \
    } \
} while (0)

static void test_rk4_ballistics() {
    altay_ballistic_input_t in{};
    in.ammo_type = ALTAY_AMMO_APFSDS_T;
    in.target_range_m = 2000.0f;
    in.target_el_rad = 0.0f;
    in.target_cross_vel_mps = 12.0f;
    in.target_radial_vel_mps = 0.0f;
    in.crosswind_mps = 10.0f;
    in.headwind_mps = 0.0f;
    in.air_temp_c = 15.0f;
    in.air_pressure_hpa = 1013.25f;
    in.propellant_temp_c = 21.0f;
    in.trunnion_cant_rad = 0.0f;
    in.barrel_efc_rounds = 0u;

    altay_ballistic_solution_t sol_ap{};
    CHECK(altay_ballistics_solve(&in, &sol_ap) == ALTAY_OK && sol_ap.solution_valid, "APFSDS-T 2000m valid");
    /* 1720 m/s penetrator at 2000m: TOF ~1.20-1.35s, superelev ~3.5-4.8 mrad, lead ~7-8 mrad */
    CHECK(sol_ap.time_of_flight_s > 1.15f && sol_ap.time_of_flight_s < 1.40f, "APFSDS TOF physically accurate");
    CHECK(sol_ap.superelevation_rad * 1000.0f > 3.0f && sol_ap.superelevation_rad * 1000.0f < 5.5f, "APFSDS superelevation realistic");
    CHECK(sol_ap.lead_az_rad * 1000.0f > 6.5f && sol_ap.lead_az_rad * 1000.0f < 8.8f, "Moving target lead realistic");

    /* HEAT-MP is slower & higher drag -> must require significantly higher superelevation & longer TOF */
    in.ammo_type = ALTAY_AMMO_HEAT_MP;
    altay_ballistic_solution_t sol_heat{};
    CHECK(altay_ballistics_solve(&in, &sol_heat) == ALTAY_OK && sol_heat.solution_valid, "HEAT-MP 2000m valid");
    CHECK(sol_heat.time_of_flight_s > sol_ap.time_of_flight_s * 1.4f, "HEAT-MP slower than APFSDS");
    CHECK(sol_heat.superelevation_rad > sol_ap.superelevation_rad * 2.0f, "HEAT-MP steeper arc than APFSDS");

    /* Trunnion cant must rotate superelevation into azimuth offset */
    in.trunnion_cant_rad = 8.0f * ALTAY_DEG_TO_RAD_F;
    altay_ballistic_solution_t sol_cant{};
    CHECK(altay_ballistics_solve(&in, &sol_cant) == ALTAY_OK, "Cant solve");
    CHECK(std::fabs(sol_cant.cant_az_rad) > 0.001f, "Trunnion cant produces azimuth compensation");

    std::printf("[PASS] VV_02a: RK4 120mm External Ballistics (APFSDS TOF=%.2fs, HEAT TOF=%.2fs)\n",
                sol_ap.time_of_flight_s, sol_heat.time_of_flight_s);
}

static void test_kalman_tracker_and_outlier_rejection() {
    altay_kalman_tracker_t kf{};
    CHECK(altay_kf_init(&kf) == ALTAY_OK, "Kalman init");

    /* Moving armored target at x=1500m, y=0->y+15*t (15 m/s crossing) */
    const float dt = 0.005f; /* 200 Hz */
    for (int k = 0; k < 400; ++k) {
        const float t = static_cast<float>(k) * dt;
        const float tx = 1500.0f;
        const float ty = 15.0f * t;
        const float tz = 10.0f;
        const float rng = std::sqrt(tx * tx + ty * ty + tz * tz);
        const float az = std::atan2(ty, tx);
        const float el = std::atan2(tz, std::sqrt(tx * tx + ty * ty));

        CHECK(altay_kf_predict(&kf, dt) == ALTAY_OK, "KF predict");
        bool acc = false;
        CHECK(altay_kf_update_spherical(&kf, rng, az, el, &acc) == ALTAY_OK, "KF update");
        CHECK(acc, "Clean target measurement accepted");
    }

    altay_track_estimate_t est{};
    CHECK(altay_kf_get_estimate(&kf, &est) == ALTAY_OK && est.track_valid, "KF track valid");
    CHECK(std::fabs(est.cross_vel_mps - 15.0f) < 0.8f, "KF converged on 15 m/s cross velocity");

    /* Inject spurious LRF clutter spike (bird/foliage at 400m) -> must be rejected by Mahalanobis gate */
    bool outlier_acc = true;
    CHECK(altay_kf_update_spherical(&kf, 400.0f, 0.02f, 0.01f, &outlier_acc) == ALTAY_OK, "Outlier call ok");
    CHECK(!outlier_acc && kf.rejected_outliers == 1u, "Mahalanobis gate rejected LRF clutter spike");

    std::printf("[PASS] VV_02b: 3D Kalman Tracker (est cross_vel=%.2f m/s, outlier rejected)\n", est.cross_vel_mps);
}

static void test_stabilizer_rear_deck_clearance() {
    /* Rear engine deck (+/-35 deg around 180 deg) must raise min elevation to +3 deg */
    const float min_front = altay_stab_min_elevation_rad(0.0f);
    const float min_rear  = altay_stab_min_elevation_rad(170.0f * ALTAY_DEG_TO_RAD_F);
    CHECK(min_front < -7.5f * ALTAY_DEG_TO_RAD_F, "Front arc allows -8 deg depression");
    CHECK(min_rear > 2.5f * ALTAY_DEG_TO_RAD_F, "Rear engine deck enforces +3 deg minimum elevation");

    altay_stabilizer_t stab{};
    CHECK(altay_stab_init(&stab) == ALTAY_OK, "Stab init");
    altay_stab_input_t in{};
    in.turret_rel_az_rad = 175.0f * ALTAY_DEG_TO_RAD_F;
    in.cmd_inertial_az_rad = 175.0f * ALTAY_DEG_TO_RAD_F;
    in.cmd_inertial_el_rad = -5.0f * ALTAY_DEG_TO_RAD_F; /* Tries to depress into rear deck */
    in.gun_rel_el_rad = 3.0f * ALTAY_DEG_TO_RAD_F;
    in.stab_enabled = true;

    altay_stab_output_t out{};
    CHECK(altay_stab_step(&stab, &in, 0.001f, &out) == ALTAY_OK, "Stab step");
    CHECK(out.deck_clearance_clamped, "Rear deck No-Fire / Clearance clamp triggered");
    CHECK(!out.coincidence_gate_ok, "Coincidence gate inhibited while clamped");

    std::printf("[PASS] VV_02c: 2-Axis Stabilizer & Rear Engine Deck Clearance Protection\n");
}

int main() {
    test_rk4_ballistics();
    test_kalman_tracker_and_outlier_rejection();
    test_stabilizer_rear_deck_clearance();
    return 0;
}
