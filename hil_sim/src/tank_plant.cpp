#include "hil/tank_plant.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace altay::hil {

namespace {
constexpr float kTurretInertiaAz = 4200.0f; /* kg*m^2 */
constexpr float kGunInertiaEl    = 650.0f;  /* kg*m^2 */
constexpr float kTurretDampAz    = 280.0f;
constexpr float kGunDampEl       = 75.0f;
} // namespace

uint64_t AltayTankHilPlant::hal_time_us_cb(void* ctx) {
    (void)ctx;
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

void AltayTankHilPlant::hal_watchdog_cb(void* ctx) {
    (void)ctx;
}

void AltayTankHilPlant::hal_fire_gun_cb(void* ctx, bool energize) {
    auto* self = static_cast<AltayTankHilPlant*>(ctx);
    if (energize && !self->prev_solenoid_) {
        self->total_shots_++;
        self->recoil_disturb_nm_ = 1650.0f; /* 120mm L/55 recoil kick */
        self->last_shot_flash_s_ = 0.35f;
        self->last_shot_hit_ = (self->ecu_.stab_out.err_total_mrad <= 0.50f) && self->ecu_.ballistics.solution_valid;
        std::ostringstream oss;
        oss << "120mm L/55 FIRED (Shot #" << self->total_shots_
            << ", err=" << std::fixed << std::setprecision(2) << self->ecu_.stab_out.err_total_mrad
            << " mrad, TOF=" << self->ecu_.ballistics.time_of_flight_s << " s -> "
            << (self->last_shot_hit_ ? "TARGET HIT" : "MISS") << ")";
        self->push_event("CRIT", oss.str());
    }
    self->prev_solenoid_ = energize;
}

void AltayTankHilPlant::hal_fire_aps_cb(void* ctx, uint8_t launcher_id, uint8_t slot_id, float az_rad, float el_rad) {
    (void)el_rad;
    auto* self = static_cast<AltayTankHilPlant*>(ctx);
    self->last_aps_flash_s_ = 0.55f;
    self->last_aps_az_deg_ = az_rad * ALTAY_RAD_TO_DEG_F;

    /* Destroy matching incoming threat within intercept sector */
    for (auto& t : self->threats_) {
        if (!t.active || t.intercepted) {
            continue;
        }
        const float t_az = std::atan2(t.pos_m.y, t.pos_m.x);
        const float rng = std::sqrt((t.pos_m.x * t.pos_m.x) + (t.pos_m.y * t.pos_m.y) + (t.pos_m.z * t.pos_m.z));
        if ((std::fabs(altay_wrap_pi_f(t_az - az_rad)) < 0.25f) && (rng <= 40.0f)) {
            t.intercepted = true;
            t.active = false;
            t.intercept_range_m = rng;
            self->total_intercepts_++;
            std::ostringstream oss;
            oss << "AKKOR HARD-KILL INTERCEPT [" << t.label << "] L" << static_cast<int>(launcher_id)
                << "/S" << static_cast<int>(slot_id) << " @ " << std::fixed << std::setprecision(1)
                << rng << " m (az=" << self->last_aps_az_deg_ << " deg)";
            self->push_event("CRIT", oss.str());
            break;
        }
    }
}

void AltayTankHilPlant::hal_smoke_cb(void* ctx, float az_rad) {
    auto* self = static_cast<AltayTankHilPlant*>(ctx);
    std::ostringstream oss;
    oss << "AKKOR BLAST-SAFE INHIBIT -> Soft-Kill Smoke Deployed @ "
        << std::fixed << std::setprecision(1) << (az_rad * ALTAY_RAD_TO_DEG_F) << " deg";
    self->push_event("WARN", oss.str());
}

AltayTankHilPlant::AltayTankHilPlant() {
    hal_ops_.get_time_us = &AltayTankHilPlant::hal_time_us_cb;
    hal_ops_.watchdog_kick = &AltayTankHilPlant::hal_watchdog_cb;
    hal_ops_.fire_main_gun_solenoid = &AltayTankHilPlant::hal_fire_gun_cb;
    hal_ops_.fire_aps_launcher = &AltayTankHilPlant::hal_fire_aps_cb;
    hal_ops_.deploy_soft_kill_smoke = &AltayTankHilPlant::hal_smoke_cb;
    hal_ops_.ctx = this;
    reset();
}

void AltayTankHilPlant::reset() {
    sim_time_s_ = 0.0;
    step_count_ = 0;
    rng_state_ = 0x12345678u;
    next_threat_id_ = 1u;

    hull_yaw_rad_ = 0.0f;
    hull_pitch_rad_ = 0.0f;
    hull_roll_rad_ = 0.0f;
    hull_yaw_rate_ = 0.0f;
    hull_pitch_rate_ = 0.0f;
    hull_roll_rate_ = 0.0f;

    turret_rel_az_rad_ = 0.05f;
    gun_rel_el_rad_ = 0.01f;
    turret_rel_az_rate_ = 0.0f;
    gun_rel_el_rate_ = 0.0f;
    gun_inertial_el_rad_ = 0.01f;
    recoil_disturb_nm_ = 0.0f;

    prev_solenoid_ = false;
    pending_trigger_ms_ = 0;
    total_intercepts_ = 0;
    total_tank_hits_ = 0;
    total_shots_ = 0;
    last_shot_hit_ = false;
    last_shot_flash_s_ = 0.0f;
    last_aps_flash_s_ = 0.0f;
    threats_.clear();
    events_.clear();

    target_ = EnemyTarget{};
    cmd_ = OperatorCommand{};

    (void)altay_ecu_init(&ecu_, &hal_ops_);
    push_event("INFO", "ALTAY Turret Mission ECU online (VOLKAN-II 1kHz + AKKOR APS + MIL-STD-1553B)");
}

void AltayTankHilPlant::push_event(const std::string& sev, const std::string& msg) {
    events_.push_back({sim_time_s_, sev, msg});
    if (events_.size() > 18u) {
        events_.erase(events_.begin());
    }
}

float AltayTankHilPlant::pseudo_noise(float amp) {
    rng_state_ = (rng_state_ * 1664525u) + 1013904223u;
    const float u = (static_cast<float>((rng_state_ >> 8u) & 0xFFFFu) / 32768.0f) - 1.0f;
    return u * amp;
}

void AltayTankHilPlant::spawn_threat(
    const std::string& type,
    float bearing_deg,
    float start_range_m,
    float speed_mps,
    float miss_offset_m) {
    const float az = bearing_deg * ALTAY_DEG_TO_RAD_F;
    const float ux = std::cos(az);
    const float uy = std::sin(az);
    const float px = -uy;
    const float py = ux;

    IncomingThreat t;
    t.id = next_threat_id_++;
    if (next_threat_id_ == 0u) {
        next_threat_id_ = 1u;
    }
    t.active = true;
    t.label = type;
    t.pos_m = {(ux * start_range_m) + (px * miss_offset_m), (uy * start_range_m) + (py * miss_offset_m), 2.1f};
    t.vel_mps = {-ux * speed_mps, -uy * speed_mps, -0.3f};
    threats_.push_back(t);

    std::ostringstream oss;
    oss << "THREAT LAUNCHED: " << type << " @ bearing " << std::fixed << std::setprecision(0)
        << bearing_deg << " deg, range " << start_range_m << " m, V=" << speed_mps << " m/s";
    push_event("WARN", oss.str());
}

void AltayTankHilPlant::reload_aps() {
    altay_aps_reload(&ecu_.aps);
    push_event("INFO", "AKKOR APS Dual Launchers Reloaded (4/4 interceptors ready)");
}

void AltayTankHilPlant::clear_lockstep_fault() {
    cmd_.inject_lockstep_fault = false;
    cmd_.master_arm = false;
    (void)altay_safety_clear_fault(&ecu_.safety, false);
    push_event("INFO", "Dual-Channel Lockstep Fault Cleared (Master SAFE verified)");
}

void AltayTankHilPlant::trigger_single_shot() {
    pending_trigger_ms_ = 60; /* Hold trigger across at least two 50 Hz safety ticks */
}

void AltayTankHilPlant::step_1ms() {
    constexpr float dt = 0.001f;
    sim_time_s_ += static_cast<double>(dt);
    step_count_++;

    if (last_shot_flash_s_ > 0.0f) {
        last_shot_flash_s_ = std::max(0.0f, last_shot_flash_s_ - dt);
    }
    if (last_aps_flash_s_ > 0.0f) {
        last_aps_flash_s_ = std::max(0.0f, last_aps_flash_s_ - dt);
    }

    /* 1. 6-DOF Rough Cross-Country Terrain Disturbance Model */
    const float speed_factor = altay_clamp_f(cmd_.tank_speed_kph / 40.0f, 0.0f, 1.8f);
    const float rough = cmd_.terrain_roughness * speed_factor;
    const float t = static_cast<float>(sim_time_s_);

    const float target_pitch = rough * ((0.045f * std::sin(2.1f * t)) + (0.022f * std::sin(5.7f * t)));
    const float target_roll  = rough * ((0.038f * std::cos(1.7f * t)) + (0.016f * std::sin(4.9f * t)));
    const float target_yaw_rate = speed_factor * 0.085f * std::sin(0.55f * t);

    hull_pitch_rate_ = (target_pitch - hull_pitch_rad_) * 18.0f;
    hull_roll_rate_  = (target_roll - hull_roll_rad_) * 18.0f;
    hull_yaw_rate_   = target_yaw_rate;

    hull_pitch_rad_ += hull_pitch_rate_ * dt;
    hull_roll_rad_  += hull_roll_rate_ * dt;
    hull_yaw_rad_    = altay_wrap_pi_f(hull_yaw_rad_ + (hull_yaw_rate_ * dt));

    /* 2. Moving Armored Enemy Target Kinematics */
    if (target_.active) {
        target_.pos_m.x += target_.vel_mps.x * dt;
        target_.pos_m.y += target_.vel_mps.y * dt;
        /* Keep target patrolling within tactical engagement box (800..2600 m) */
        if (target_.pos_m.y > 420.0f)  { target_.vel_mps.y = -std::fabs(target_.vel_mps.y); }
        if (target_.pos_m.y < -420.0f) { target_.vel_mps.y =  std::fabs(target_.vel_mps.y); }
        if (target_.pos_m.x < 950.0f)  { target_.vel_mps.x =  std::fabs(target_.vel_mps.x); }
        if (target_.pos_m.x > 2400.0f) { target_.vel_mps.x = -std::fabs(target_.vel_mps.x); }
    }

    /* 3. Advance Incoming ATGM/RPG Threats */
    altay_ecu_sensor_frame_t frame{};
    for (auto& th : threats_) {
        if (!th.active) {
            continue;
        }
        th.pos_m.x += th.vel_mps.x * dt;
        th.pos_m.y += th.vel_mps.y * dt;
        th.pos_m.z = std::max(0.5f, th.pos_m.z + (th.vel_mps.z * dt));

        const float rng = std::sqrt((th.pos_m.x * th.pos_m.x) + (th.pos_m.y * th.pos_m.y) + (th.pos_m.z * th.pos_m.z));
        const float p_dot_v = (th.pos_m.x * th.vel_mps.x) + (th.pos_m.y * th.vel_mps.y) + (th.pos_m.z * th.vel_mps.z);

        if (rng < 3.2f) {
            th.active = false;
            th.hit_tank = true;
            total_tank_hits_++;
            push_event("CRIT", "IMPACT ALERT: " + th.label + " struck tank hull armor!");
            continue;
        }
        if ((p_dot_v > 0.0f) && (rng > 40.0f)) {
            th.active = false;
            th.passed_safe = true;
            continue;
        }

        if (frame.radar_det_count < ALTAY_APS_MAX_TRACKS) {
            auto& det = frame.radar_dets[frame.radar_det_count++];
            det.id = th.id;
            det.active = true;
            det.rel_pos_m = th.pos_m;
            det.rel_vel_mps = th.vel_mps;
        }
    }

    /* 4. Apply MIL-STD-1553B Bus Fault & APS Config from Operator */
    (void)mil1553_set_bus_fault(&ecu_.bus, MIL1553_BUS_A, cmd_.bus_a_fault);
    ecu_.aps.mode = cmd_.aps_mode;
    ecu_.aps.auto_slew_enabled = cmd_.aps_auto_slew;

    /* 5. Populate Sensor Frame (with realistic LRF/optics noise) */
    const float cos_az = std::cos(turret_rel_az_rad_);
    const float sin_az = std::sin(turret_rel_az_rad_);
    const float hull_el_rate = (hull_pitch_rate_ * cos_az) - (hull_roll_rate_ * sin_az);
    const float hull_el_proj = (hull_pitch_rad_ * cos_az) - (hull_roll_rad_ * sin_az);
    gun_inertial_el_rad_ = hull_el_proj + gun_rel_el_rad_;

    frame.hull_yaw_rad = hull_yaw_rad_;
    frame.hull_pitch_rad = hull_pitch_rad_;
    frame.hull_roll_rad = hull_roll_rad_;
    frame.hull_yaw_rate_rps = hull_yaw_rate_;
    frame.hull_pitch_rate_rps = hull_pitch_rate_;
    frame.hull_roll_rate_rps = hull_roll_rate_;
    frame.turret_rel_az_rad = turret_rel_az_rad_;
    frame.gun_rel_el_rad = gun_rel_el_rad_;
    frame.turret_inertial_az_rate_rps = hull_yaw_rate_ + turret_rel_az_rate_;
    frame.gun_inertial_el_rate_rps = hull_el_rate + gun_rel_el_rate_;

    const float tgt_horiz = std::sqrt((target_.pos_m.x * target_.pos_m.x) + (target_.pos_m.y * target_.pos_m.y));
    const float tgt_rng = std::sqrt((tgt_horiz * tgt_horiz) + (target_.pos_m.z * target_.pos_m.z));
    frame.lrf_measurement_valid = target_.active && (!target_.occluded_by_smoke);
    frame.lrf_range_m = tgt_rng + pseudo_noise(1.2f);
    frame.target_los_az_rad = std::atan2(target_.pos_m.y, target_.pos_m.x) + pseudo_noise(0.00015f);
    frame.target_los_el_rad = std::atan2(target_.pos_m.z, std::max(tgt_horiz, 1.0f)) + pseudo_noise(0.00015f);

    frame.gunner_cmd_az_rad = cmd_.gunner_cmd_az_deg * ALTAY_DEG_TO_RAD_F;
    frame.gunner_cmd_el_rad = cmd_.gunner_cmd_el_deg * ALTAY_DEG_TO_RAD_F;
    frame.stab_enabled = cmd_.stab_enabled;
    frame.gunner_track_active = cmd_.auto_track;

    if (pending_trigger_ms_ > 0) {
        pending_trigger_ms_--;
        frame.trigger_pulled = true;
    } else {
        frame.trigger_pulled = cmd_.trigger_pulled;
    }

    frame.commander_handover_req = cmd_.commander_handover;
    frame.commander_citv_az_rad = cmd_.commander_citv_az_deg * ALTAY_DEG_TO_RAD_F;
    frame.commander_citv_el_rad = cmd_.commander_citv_el_deg * ALTAY_DEG_TO_RAD_F;

    frame.ammo_type = cmd_.ammo_type;
    frame.crosswind_mps = cmd_.crosswind_mps;
    frame.headwind_mps = 2.0f;
    frame.air_temp_c = 18.0f;
    frame.air_pressure_hpa = 1008.0f;
    frame.propellant_temp_c = 22.0f;
    frame.barrel_efc_rounds = 145u;

    frame.interlocks.master_arm_switch = cmd_.master_arm;
    frame.interlocks.gunner_palm_switch = cmd_.palm_switch;
    frame.interlocks.commander_override_btn = cmd_.commander_override;
    frame.interlocks.breech_closed_locked = cmd_.breech_closed;
    frame.interlocks.turret_hatches_closed = cmd_.hatches_closed;
    frame.interlocks.friendly_infantry_near = cmd_.friendly_infantry_near;
    frame.interlocks.e_stop_active = cmd_.e_stop;
    frame.inject_lockstep_fault = cmd_.inject_lockstep_fault;

    /* 6. Execute C11 ALTAY Turret Mission ECU 1 kHz Real-Time Tick */
    (void)altay_ecu_step_1ms(&ecu_, &frame);

    /* 7. Integrate Turret & 120mm Gun Mechanical Plant Dynamics */
    const float az_torque = ecu_.stab_out.az_torque_nm - (kTurretDampAz * turret_rel_az_rate_);
    const float el_torque = ecu_.stab_out.el_torque_nm - (kGunDampEl * gun_rel_el_rate_) + recoil_disturb_nm_;
    recoil_disturb_nm_ *= 0.92f;

    const float az_accel = az_torque / kTurretInertiaAz;
    const float el_accel = el_torque / kGunInertiaEl;

    turret_rel_az_rate_ = altay_clamp_f(turret_rel_az_rate_ + (az_accel * dt), -ALTAY_AZ_MAX_SLEW_RPS, ALTAY_AZ_MAX_SLEW_RPS);
    gun_rel_el_rate_ = altay_clamp_f(gun_rel_el_rate_ + (el_accel * dt), -ALTAY_EL_MAX_SLEW_RPS, ALTAY_EL_MAX_SLEW_RPS);

    turret_rel_az_rad_ = altay_wrap_pi_f(turret_rel_az_rad_ + (turret_rel_az_rate_ * dt));
    gun_rel_el_rad_ += gun_rel_el_rate_ * dt;

    /* Mechanical stops including rear engine deck clearance */
    const float min_el = altay_stab_min_elevation_rad(turret_rel_az_rad_);
    if (gun_rel_el_rad_ < min_el) {
        gun_rel_el_rad_ = min_el;
        if (gun_rel_el_rate_ < 0.0f) { gun_rel_el_rate_ = 0.0f; }
    } else if (gun_rel_el_rad_ > ALTAY_EL_MAX_RAD) {
        gun_rel_el_rad_ = ALTAY_EL_MAX_RAD;
        if (gun_rel_el_rate_ > 0.0f) { gun_rel_el_rate_ = 0.0f; }
    }
}

std::string AltayTankHilPlant::to_json() const {
    auto esc = [](const std::string& s) {
        std::string out;
        out.reserve(s.size() + 8u);
        for (char c : s) {
            if (c == '"') { out += "\\\""; }
            else if (c == '\\') { out += "\\\\"; }
            else { out += c; }
        }
        return out;
    };

    const float tgt_az_deg = std::atan2(target_.pos_m.y, target_.pos_m.x) * ALTAY_RAD_TO_DEG_F;
    const float tgt_horiz = std::sqrt((target_.pos_m.x * target_.pos_m.x) + (target_.pos_m.y * target_.pos_m.y));
    const float tgt_el_deg = std::atan2(target_.pos_m.z, std::max(tgt_horiz, 1.0f)) * ALTAY_RAD_TO_DEG_F;

    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{";
    os << "\"sim_time_s\":" << sim_time_s_ << ",";
    os << "\"hull\":{"
       << "\"speed_kph\":" << cmd_.tank_speed_kph << ","
       << "\"roughness\":" << cmd_.terrain_roughness << ","
       << "\"yaw_deg\":" << hull_yaw_deg() << ","
       << "\"pitch_deg\":" << hull_pitch_deg() << ","
       << "\"roll_deg\":" << hull_roll_deg() << "},";

    os << "\"turret\":{"
       << "\"rel_az_deg\":" << turret_rel_az_deg() << ","
       << "\"rel_el_deg\":" << gun_rel_el_deg() << ","
       << "\"inertial_az_deg\":" << turret_inertial_az_deg() << ","
       << "\"inertial_el_deg\":" << gun_inertial_el_deg() << ","
       << "\"cmd_az_deg\":" << (ecu_.commanded_inertial_az_rad * ALTAY_RAD_TO_DEG_F) << ","
       << "\"cmd_el_deg\":" << (ecu_.commanded_inertial_el_rad * ALTAY_RAD_TO_DEG_F) << ","
       << "\"err_az_mrad\":" << ecu_.stab_out.err_az_mrad << ","
       << "\"err_el_mrad\":" << ecu_.stab_out.err_el_mrad << ","
       << "\"err_total_mrad\":" << ecu_.stab_out.err_total_mrad << ","
       << "\"rms_err_mrad\":" << ecu_.stab_out.rms_err_mrad << ","
       << "\"coincidence_ok\":" << (ecu_.stab_out.coincidence_gate_ok ? "true" : "false") << ","
       << "\"deck_clamped\":" << (ecu_.stab_out.deck_clearance_clamped ? "true" : "false") << ","
       << "\"stab_enabled\":" << (cmd_.stab_enabled ? "true" : "false") << "},";

    os << "\"target\":{"
       << "\"range_m\":" << ecu_.track_est.range_m << ","
       << "\"az_deg\":" << tgt_az_deg << ","
       << "\"el_deg\":" << tgt_el_deg << ","
       << "\"cross_vel_mps\":" << ecu_.track_est.cross_vel_mps << ","
       << "\"radial_vel_mps\":" << ecu_.track_est.radial_vel_mps << ","
       << "\"valid\":" << (ecu_.track_est.track_valid ? "true" : "false") << ","
       << "\"coasting\":" << (ecu_.track_est.coasting ? "true" : "false") << "},";

    os << "\"ballistics\":{"
       << "\"ammo_type\":" << static_cast<int>(cmd_.ammo_type) << ","
       << "\"valid\":" << (ecu_.ballistics.solution_valid ? "true" : "false") << ","
       << "\"superelev_mrad\":" << (ecu_.ballistics.superelevation_rad * 1000.0f) << ","
       << "\"lead_az_mrad\":" << (ecu_.ballistics.lead_az_rad * 1000.0f) << ","
       << "\"wind_az_mrad\":" << (ecu_.ballistics.wind_drift_rad * 1000.0f) << ","
       << "\"total_az_mrad\":" << (ecu_.ballistics.azimuth_offset_rad * 1000.0f) << ","
       << "\"muzzle_vel_mps\":" << ecu_.ballistics.muzzle_vel_mps << ","
       << "\"tof_s\":" << ecu_.ballistics.time_of_flight_s << ","
       << "\"impact_vel_mps\":" << ecu_.ballistics.impact_vel_mps << "},";

    os << "\"safety\":{"
       << "\"fire_state\":" << static_cast<int>(ecu_.safety.fire_state) << ","
       << "\"hk_mode\":" << static_cast<int>(ecu_.safety.hk_mode) << ","
       << "\"inhibit_mask\":" << ecu_.safety.inhibit_mask << ","
       << "\"lockstep_ok\":" << (ecu_.safety.lockstep_healthy ? "true" : "false") << ","
       << "\"ch_a\":" << (ecu_.safety.channel_a_permit ? "true" : "false") << ","
       << "\"ch_b\":" << (ecu_.safety.channel_b_permit ? "true" : "false") << ","
       << "\"shots_fired\":" << total_shots_ << ","
       << "\"shot_flash\":" << last_shot_flash_s_ << ","
       << "\"master_arm\":" << (cmd_.master_arm ? "true" : "false") << ","
       << "\"hatches_closed\":" << (cmd_.hatches_closed ? "true" : "false") << ","
       << "\"infantry_near\":" << (cmd_.friendly_infantry_near ? "true" : "false") << ","
       << "\"e_stop\":" << (cmd_.e_stop ? "true" : "false") << "},";

    os << "\"aps\":{"
       << "\"mode\":" << static_cast<int>(ecu_.aps.mode) << ","
       << "\"ammo_left\":" << static_cast<int>(ecu_.aps.ammo_left[0]) << ","
       << "\"ammo_right\":" << static_cast<int>(ecu_.aps.ammo_left[1]) << ","
       << "\"auto_slew_active\":" << (ecu_.aps.slew_cue_active ? "true" : "false") << ","
       << "\"slew_az_deg\":" << (ecu_.aps.slew_cue_az_rad * ALTAY_RAD_TO_DEG_F) << ","
       << "\"blast_inhibit\":" << (ecu_.aps.blast_inhibit_active ? "true" : "false") << ","
       << "\"intercepts\":" << total_intercepts_ << ","
       << "\"smokes\":" << ecu_.aps.soft_kill_smokes << ","
       << "\"spoof_rejections\":" << ecu_.aps.spoof_rejections << ","
       << "\"tank_hits\":" << total_tank_hits_ << ","
       << "\"last_reaction_ms\":" << ecu_.aps.last_reaction_ms << ","
       << "\"flash\":" << last_aps_flash_s_ << ","
       << "\"flash_az_deg\":" << last_aps_az_deg_ << ",";

    os << "\"tracks\":[";
    bool first_trk = true;
    for (uint8_t i = 0u; i < ALTAY_APS_MAX_TRACKS; ++i) {
        const auto& trk = ecu_.aps.tracks[i];
        if (trk.state == ALTAY_APS_TRK_INACTIVE) {
            continue;
        }
        if (!first_trk) { os << ","; }
        first_trk = false;
        os << "{"
           << "\"id\":" << static_cast<int>(trk.id) << ","
           << "\"state\":" << static_cast<int>(trk.state) << ","
           << "\"cls\":" << static_cast<int>(trk.threat_class) << ","
           << "\"range_m\":" << trk.range_m << ","
           << "\"az_deg\":" << (trk.origin_az_rad * ALTAY_RAD_TO_DEG_F) << ","
           << "\"closing_mps\":" << trk.closing_speed_mps << ","
           << "\"miss_m\":" << trk.miss_distance_m << ","
           << "\"tti_s\":" << trk.tti_s << "}";
    }
    os << "]},";

    os << "\"bus1553\":{"
       << "\"active_bus\":\"" << ((ecu_.bus.active_bus == MIL1553_BUS_A) ? "A" : "B") << "\","
       << "\"bus_a_fault\":" << (ecu_.bus.bus_fault[0] ? "true" : "false") << ","
       << "\"bus_b_fault\":" << (ecu_.bus.bus_fault[1] ? "true" : "false") << ","
       << "\"tx_total\":" << ecu_.bus.total_transactions << ","
       << "\"failovers\":" << ecu_.bus.bus_failover_count << ","
       << "\"auth_failures\":" << ecu_.sec_bus_auth_failures << ","
       << "\"sensor_faults\":" << ecu_.sec_sensor_faults << ","
       << "\"errors\":" << ecu_.bus.error_count << "},";

    os << "\"rtos\":{"
       << "\"ticks\":" << ecu_.rtos.tick_count << ","
       << "\"frame_last_us\":" << ecu_.rtos.frame_last_us << ","
       << "\"frame_wcet_us\":" << ecu_.rtos.frame_wcet_us << ","
       << "\"overruns\":" << ecu_.rtos.frame_overrun_count << ","
       << "\"cpu_load_pct\":" << ecu_.rtos.cpu_load_pct << ","
       << "\"planned_util_pct\":" << (altay_rtos_planned_utilization(&ecu_.rtos) * 100.0f) << ","
       << "\"cbit_ok\":" << (ecu_.cbit_healthy ? "true" : "false") << "},";

    os << "\"events\":[";
    for (size_t i = 0u; i < events_.size(); ++i) {
        if (i > 0u) { os << ","; }
        os << "{\"t\":" << events_[i].time_s
           << ",\"sev\":\"" << events_[i].severity
           << "\",\"msg\":\"" << esc(events_[i].message) << "\"}";
    }
    os << "]}";
    return os.str();
}

} // namespace altay::hil
