#include "hil/tank_plant.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[FAIL] %s (line %d)\n", (msg), __LINE__); \
        std::exit(1); \
    } \
} while (0)

static void test_hil_stabilization_and_moving_target_hit() {
    altay::hil::AltayTankHilPlant plant;
    plant.command().tank_speed_kph = 40.0f;
    plant.command().terrain_roughness = 0.80f;
    plant.command().master_arm = true;
    plant.command().auto_track = true;

    /* Run 2.5 seconds on rough cross-country terrain to settle 1kHz stabilizer & Kalman tracker */
    for (int i = 0; i < 2500; ++i) {
        plant.step_1ms();
    }

    const float rms = plant.ecu().stab_out.rms_err_mrad;
    CHECK(rms < 0.35f, "Rough-terrain 1kHz stabilization RMS error < 0.35 mrad");
    CHECK(plant.ecu().ballistics.solution_valid, "RK4 ballistic solution valid");
    CHECK(plant.ecu().safety.fire_state == ALTAY_FIRE_STATE_READY, "Safety state READY");

    /* Pull trigger -> 120mm main gun fires and hits moving target */
    plant.trigger_single_shot();
    for (int i = 0; i < 200; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.total_shots() == 1u && plant.last_shot_hit(), "120mm shot fired and hit moving target");
    CHECK(plant.ecu().safety.fire_state == ALTAY_FIRE_STATE_RECOIL_LOCK, "Recoil lock engaged after shot");

    std::printf("[PASS] VV_03a: Rough-Terrain 1kHz Stabilization (RMS=%.3f mrad) & 120mm Moving-Target Hit\n", rms);
}

static void test_akkor_aps_intercept_nonlethal_and_autoslew() {
    altay::hil::AltayTankHilPlant plant;
    plant.command().tank_speed_kph = 20.0f;
    plant.command().terrain_roughness = 0.3f;
    plant.command().auto_track = false;
    plant.command().gunner_cmd_az_deg = 0.0f;

    /* 1. Spawn a non-lethal RPG passing 12 m wide -> AKKOR must NOT waste countermeasure */
    plant.spawn_threat("RPG-NearMiss", 25.0f, 120.0f, 220.0f, 12.0f);
    for (int i = 0; i < 1000; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.total_intercepts() == 0u && plant.total_tank_hits() == 0u,
          "AKKOR conserved ammo on non-lethal passing missile");
    CHECK(plant.ecu().aps.ammo_left[0] == 2u && plant.ecu().aps.ammo_left[1] == 2u, "APS ammo still 4/4");

    /* 2. Spawn lethal ATGM-Kornet from +70 deg bearing -> must intercept AND auto-slew turret toward +70 deg */
    plant.spawn_threat("ATGM-Kornet", 70.0f, 180.0f, 280.0f, 0.3f);
    for (int i = 0; i < 2500; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.total_intercepts() == 1u && plant.total_tank_hits() == 0u, "AKKOR hard-kill intercepted ATGM");
    CHECK(plant.ecu().safety.hk_mode == ALTAY_HK_APS_COUNTERFIRE_SLEW, "VOLKAN-II entered APS Counter-Fire Slew via 1553B");
    CHECK(std::fabs(plant.turret_inertial_az_deg() - 70.0f) < 6.0f, "Turret auto-slewed onto ATGM launch origin");

    /* 3. Friendly infantry near -> Hard-Kill inhibited, Soft-Kill smoke deployed instead */
    plant.command().friendly_infantry_near = true;
    plant.spawn_threat("RPG-Close", -60.0f, 80.0f, 200.0f, 0.2f);
    for (int i = 0; i < 600; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.total_intercepts() == 1u, "Hard-Kill inhibited with friendly infantry nearby");
    CHECK(plant.ecu().aps.soft_kill_smokes >= 1u, "Soft-Kill smoke fallback triggered");

    std::printf("[PASS] VV_03b: AKKOR APS CPA Discrimination, Hard-Kill Intercept, Blast Safety & Auto-Slew (az=%.1f deg)\n",
                plant.turret_inertial_az_deg());
}

static void test_dual_channel_lockstep_fault_and_recovery() {
    altay::hil::AltayTankHilPlant plant;
    plant.command().master_arm = true;

    for (int i = 0; i < 500; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.ecu().safety.lockstep_healthy, "Lockstep healthy initially");

    /* Inject Channel B disagreement -> must immediately latch FAULT_LOCKSTEP and block firing */
    plant.command().inject_lockstep_fault = true;
    plant.trigger_single_shot();
    for (int i = 0; i < 100; ++i) {
        plant.step_1ms();
    }
    CHECK(!plant.ecu().safety.lockstep_healthy, "Lockstep mismatch detected");
    CHECK(plant.ecu().safety.fire_state == ALTAY_FIRE_STATE_FAULT_LOCKSTEP, "Entered FAULT_LOCKSTEP");
    CHECK(plant.total_shots() == 0u, "Firing solenoid blocked during lockstep fault");

    /* Cannot clear fault while Master ARM is still ON */
    altay_safety_ctrl_t tmp = plant.ecu().safety;
    CHECK(altay_safety_clear_fault(&tmp, true) == ALTAY_ERR_SAFETY_INHIBIT, "Cannot clear fault in ARM");

    /* Return to SAFE and clear fault */
    plant.clear_lockstep_fault();
    for (int i = 0; i < 100; ++i) {
        plant.step_1ms();
    }
    CHECK(plant.ecu().safety.lockstep_healthy && plant.ecu().safety.fire_state == ALTAY_FIRE_STATE_SAFE,
          "Recovered cleanly to SAFE after fault clear");

    std::printf("[PASS] VV_03c: Dual-Channel Lockstep Voting Fault Latch & Safe Recovery\n");
}

int main() {
    test_hil_stabilization_and_moving_target_hit();
    test_akkor_aps_intercept_nonlethal_and_autoslew();
    test_dual_channel_lockstep_fault_and_recovery();
    return 0;
}
