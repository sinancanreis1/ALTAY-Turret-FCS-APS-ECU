#include "altay/akkor_aps.h"
#include "altay/ballistics.h"
#include "altay/kalman_tracker.h"
#include "altay/mil1553b.h"
#include "altay/stabilizer.h"
#include "altay/turret_ecu.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[FAIL] %s (line %d)\n", (msg), __LINE__); \
        std::exit(1); \
    } \
} while (0)

static void test_nan_inf_sensor_poisoning_guard() {
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float pinf = std::numeric_limits<float>::infinity();

    /* 1. Stabilizer must reject NaN IMU input without poisoning integrators */
    altay_stabilizer_t stab{};
    CHECK(altay_stab_init(&stab) == ALTAY_OK, "Stab init");

    altay_stab_input_t sinp{};
    sinp.stab_enabled = true;
    sinp.hull_pitch_rad = qnan;
    altay_stab_output_t sout{};
    CHECK(altay_stab_step(&stab, &sinp, 0.001f, &sout) == ALTAY_ERR_INVALID_ARG, "NaN IMU rejected");
    CHECK(sout.az_torque_nm == 0.0f && sout.el_torque_nm == 0.0f && !sout.coincidence_gate_ok,
          "Zero torque failsafe on NaN");
    CHECK(altay_isfinite_f(stab.int_vel_az) && altay_isfinite_f(stab.int_vel_el),
          "Integrators unpoisoned after NaN fault");

    /* 2. Ballistics must reject Inf crosswind/range */
    altay_ballistic_input_t binp{};
    binp.ammo_type = ALTAY_AMMO_APFSDS_T;
    binp.target_range_m = 1800.0f;
    binp.crosswind_mps = pinf;
    binp.air_temp_c = 15.0f;
    binp.air_pressure_hpa = 1013.25f;
    binp.propellant_temp_c = 21.0f;
    altay_ballistic_solution_t bsol{};
    CHECK(altay_ballistics_solve(&binp, &bsol) == ALTAY_ERR_INVALID_ARG && !bsol.solution_valid,
          "Inf ballistics input rejected");

    /* 3. Kalman tracker must reject NaN LRF input */
    altay_kalman_tracker_t kf{};
    CHECK(altay_kf_init(&kf) == ALTAY_OK, "KF init");
    bool acc = true;
    CHECK(altay_kf_update_spherical(&kf, qnan, 0.0f, 0.0f, &acc) == ALTAY_ERR_INVALID_ARG && !acc,
          "NaN LRF rejected by Kalman tracker");

    std::printf("[PASS] VV_04a: NaN/Inf Sensor Poisoning Guards (Zero Torque & Unpoisoned Integrators)\n");
}

static void test_akkor_anti_spoofing_m_of_n() {
    altay_akkor_aps_t aps{};
    CHECK(altay_aps_init(&aps) == ALTAY_OK, "APS init");

    altay_hal_interlocks_t hw{};
    hw.turret_hatches_closed = true;

    /* 1. Single-frame RF spoofing blip directly inside intercept envelope (20m) -> MUST NOT FIRE */
    altay_aps_radar_det_t spoof{};
    spoof.id = 1u;
    spoof.active = true;
    spoof.rel_pos_m = {20.0f, 0.0f, 2.0f};
    spoof.rel_vel_mps = {-280.0f, 0.0f, 0.0f};
    CHECK(altay_aps_step(&aps, 10u, &spoof, 1u, 0.0f, &hw, nullptr) == ALTAY_OK, "Single spoof tick");
    CHECK(aps.intercepts_fired == 0u && !aps.slew_cue_active, "1-frame RF spoof did not fire APS or slew turret");

    /* 2. Teleporting EW decoy (jumps 15m in 1 ms -> impossible physically) -> MUST REJECT */
    spoof.rel_pos_m = {5.0f, 12.0f, 2.0f};
    CHECK(altay_aps_step(&aps, 11u, &spoof, 1u, 0.0f, &hw, nullptr) == ALTAY_OK, "Teleport spoof tick");
    CHECK(aps.intercepts_fired == 0u && aps.spoof_rejections >= 1u, "Teleporting EW decoy rejected");
    CHECK(aps.ammo_left[0] == 2u && aps.ammo_left[1] == 2u, "Zero ammo wasted on EW spoofing");

    /* 3. Authentic kinematically consistent ATGM over 3 consecutive 1 ms scans -> MUST INTERCEPT */
    altay_aps_radar_det_t real_atgm{};
    real_atgm.id = 2u;
    real_atgm.active = true;
    real_atgm.rel_vel_mps = {-280.0f, 0.0f, 0.0f};
    for (uint32_t k = 0u; k < 3u; ++k) {
        real_atgm.rel_pos_m = {25.0f - (0.28f * static_cast<float>(k)), 0.0f, 2.0f};
        CHECK(altay_aps_step(&aps, 20u + k, &real_atgm, 1u, 0.0f, &hw, nullptr) == ALTAY_OK, "Real ATGM tick");
    }
    CHECK(aps.intercepts_fired == 1u && aps.slew_cue_active, "Confirmed real ATGM intercepted on 3rd tick");
    CHECK(aps.last_reaction_ms <= 3u, "Confirmed reaction latency <= 3 ms (< 5 ms spec)");

    std::printf("[PASS] VV_04b: AKKOR M-of-N Anti-Spoofing (spoof_rej=%u, real ATGM reaction=%u ms)\n",
                aps.spoof_rejections, aps.last_reaction_ms);
}

static void test_mil1553b_anti_replay_and_tamper_detection() {
    const uint16_t key = 0x7B3Du;
    uint16_t payload[3] = {1u, 1234u, 50u};
    uint16_t sealed[5] = {};

    uint16_t rx_last_seq = 0u;
    bool rx_init = false;

    /* 1. Authentic message seq=1 -> ACCEPTED */
    CHECK(mil1553_sec_seal(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, 1u, payload, 3u, key, sealed) == ALTAY_OK, "Seal #1");
    CHECK(mil1553_sec_verify(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, sealed, 5u, key, &rx_last_seq, &rx_init) == ALTAY_OK,
          "Authentic seq=1 verified");

    /* 2. Replay Attack: re-sending exact sealed packet seq=1 -> REJECTED */
    CHECK(mil1553_sec_verify(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, sealed, 5u, key, &rx_last_seq, &rx_init) == ALTAY_ERR_SAFETY_INHIBIT,
          "Replay attack (duplicate seq=1) rejected");

    /* 3. Tampering Attack: flip 1 bit in azimuth payload on fresh seq=2 -> REJECTED */
    CHECK(mil1553_sec_seal(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, 2u, payload, 3u, key, sealed) == ALTAY_OK, "Seal #2");
    sealed[1] ^= 0x0001u;
    CHECK(mil1553_sec_verify(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, sealed, 5u, key, &rx_last_seq, &rx_init) == ALTAY_ERR_SAFETY_INHIBIT,
          "Tampered 1553B payload rejected");

    /* 4. Wrong key forgery -> REJECTED */
    CHECK(mil1553_sec_seal(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, 3u, payload, 3u, 0x1111u, sealed) == ALTAY_OK, "Seal forged");
    CHECK(mil1553_sec_verify(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, sealed, 5u, key, &rx_last_seq, &rx_init) == ALTAY_ERR_SAFETY_INHIBIT,
          "Wrong-key forgery rejected");

    /* 5. Next valid authentic message seq=3 -> ACCEPTED */
    CHECK(mil1553_sec_seal(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, 3u, payload, 3u, key, sealed) == ALTAY_OK, "Seal #3");
    CHECK(mil1553_sec_verify(ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, sealed, 5u, key, &rx_last_seq, &rx_init) == ALTAY_OK,
          "Authentic seq=3 verified cleanly");

    std::printf("[PASS] VV_04c: MIL-STD-1553B Keyed Integrity MAC & Anti-Replay Protection\n");
}

int main() {
    test_nan_inf_sensor_poisoning_guard();
    test_akkor_anti_spoofing_m_of_n();
    test_mil1553b_anti_replay_and_tamper_detection();
    return 0;
}
