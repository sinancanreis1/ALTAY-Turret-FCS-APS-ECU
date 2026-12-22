#pragma once

#include "altay/turret_ecu.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace altay::hil {

struct IncomingThreat {
    uint8_t id = 0;
    bool active = false;
    bool intercepted = false;
    bool hit_tank = false;
    bool passed_safe = false;
    std::string label;
    altay_vec3_t pos_m{};
    altay_vec3_t vel_mps{};
    float intercept_range_m = 0.0f;
};

struct EnemyTarget {
    bool active = true;
    altay_vec3_t pos_m{1800.0f, 120.0f, 12.0f};
    altay_vec3_t vel_mps{-3.0f, 11.5f, 0.0f};
    bool occluded_by_smoke = false;
};

struct EventLogEntry {
    double time_s = 0.0;
    std::string severity; /* INFO, WARN, CRIT */
    std::string message;
};

struct OperatorCommand {
    float tank_speed_kph = 35.0f;
    float terrain_roughness = 0.75f; /* 0.0 flat .. 1.5 severe off-road */
    float gunner_cmd_az_deg = 4.0f;
    float gunner_cmd_el_deg = 0.5f;
    bool stab_enabled = true;
    bool auto_track = true;
    bool master_arm = false;
    bool palm_switch = true;
    bool breech_closed = true;
    bool hatches_closed = true;
    bool friendly_infantry_near = false;
    bool e_stop = false;
    bool trigger_pulled = false;
    bool commander_handover = false;
    bool commander_override = false;
    float commander_citv_az_deg = -45.0f;
    float commander_citv_el_deg = 2.0f;
    altay_ammo_type_t ammo_type = ALTAY_AMMO_APFSDS_T;
    float crosswind_mps = 6.0f;
    altay_aps_mode_t aps_mode = ALTAY_APS_MODE_ACTIVE;
    bool aps_auto_slew = true;
    bool bus_a_fault = false;
    bool inject_lockstep_fault = false;
};

class AltayTankHilPlant {
public:
    AltayTankHilPlant();

    void reset();
    void set_command(const OperatorCommand& cmd) { cmd_ = cmd; }
    OperatorCommand& command() { return cmd_; }
    const OperatorCommand& command() const { return cmd_; }

    /**
     * @brief Spawn an incoming ATGM / RPG / Non-lethal passing missile threat.
     */
    void spawn_threat(const std::string& type, float bearing_deg, float start_range_m, float speed_mps, float miss_offset_m = 0.0f);

    void reload_aps();
    void clear_lockstep_fault();
    void trigger_single_shot();

    /**
     * @brief Advance coupled 6-DOF tank physics + C11 ECU firmware by 1 ms (1000 Hz).
     */
    void step_1ms();

    /**
     * @brief Serialize full telemetry snapshot as compact JSON for Qt 6 QML HMI.
     */
    std::string to_json() const;

    const altay_turret_ecu_t& ecu() const { return ecu_; }
    double sim_time_s() const { return sim_time_s_; }
    float hull_pitch_deg() const { return hull_pitch_rad_ * ALTAY_RAD_TO_DEG_F; }
    float hull_roll_deg() const { return hull_roll_rad_ * ALTAY_RAD_TO_DEG_F; }
    float hull_yaw_deg() const { return hull_yaw_rad_ * ALTAY_RAD_TO_DEG_F; }
    float turret_rel_az_deg() const { return turret_rel_az_rad_ * ALTAY_RAD_TO_DEG_F; }
    float gun_rel_el_deg() const { return gun_rel_el_rad_ * ALTAY_RAD_TO_DEG_F; }
    float turret_inertial_az_deg() const { return altay_wrap_pi_f(hull_yaw_rad_ + turret_rel_az_rad_) * ALTAY_RAD_TO_DEG_F; }
    float gun_inertial_el_deg() const { return gun_inertial_el_rad_ * ALTAY_RAD_TO_DEG_F; }
    const EnemyTarget& enemy_target() const { return target_; }
    const std::vector<IncomingThreat>& threats() const { return threats_; }
    uint32_t total_intercepts() const { return total_intercepts_; }
    uint32_t total_tank_hits() const { return total_tank_hits_; }
    uint32_t total_shots() const { return total_shots_; }
    bool last_shot_hit() const { return last_shot_hit_; }

private:
    static uint64_t hal_time_us_cb(void* ctx);
    static void hal_watchdog_cb(void* ctx);
    static void hal_fire_gun_cb(void* ctx, bool energize);
    static void hal_fire_aps_cb(void* ctx, uint8_t launcher_id, uint8_t slot_id, float az_rad, float el_rad);
    static void hal_smoke_cb(void* ctx, float az_rad);

    void push_event(const std::string& sev, const std::string& msg);
    float pseudo_noise(float amp);

    altay_turret_ecu_t ecu_{};
    altay_hal_ops_t hal_ops_{};
    OperatorCommand cmd_{};
    EnemyTarget target_{};
    std::vector<IncomingThreat> threats_;
    std::vector<EventLogEntry> events_;

    double sim_time_s_ = 0.0;
    uint64_t step_count_ = 0;
    uint32_t rng_state_ = 0x12345678u;
    uint8_t next_threat_id_ = 1u;

    /* 6-DOF Hull state */
    float hull_yaw_rad_ = 0.0f;
    float hull_pitch_rad_ = 0.0f;
    float hull_roll_rad_ = 0.0f;
    float hull_yaw_rate_ = 0.0f;
    float hull_pitch_rate_ = 0.0f;
    float hull_roll_rate_ = 0.0f;

    /* Turret & 120mm Gun dynamic plant state */
    float turret_rel_az_rad_ = 0.0f;
    float gun_rel_el_rad_ = 0.0f;
    float turret_rel_az_rate_ = 0.0f;
    float gun_rel_el_rate_ = 0.0f;
    float gun_inertial_el_rad_ = 0.0f;
    float recoil_disturb_nm_ = 0.0f;

    bool prev_solenoid_ = false;
    int pending_trigger_ms_ = 0;
    uint32_t total_intercepts_ = 0;
    uint32_t total_tank_hits_ = 0;
    uint32_t total_shots_ = 0;
    bool last_shot_hit_ = false;
    float last_shot_flash_s_ = 0.0f;
    float last_aps_flash_s_ = 0.0f;
    float last_aps_az_deg_ = 0.0f;
};

} // namespace altay::hil
