#include "altay/turret_ecu.h"

#include <math.h>
#include <string.h>

/* Fixed-point MIL-STD-1553B scaling factors (ICD-02) */
static int16_t encode_rad_mrad10(float rad) {
    const float scaled = altay_clamp_f(rad * 10000.0f, -32767.0f, 32767.0f);
    return (int16_t)scaled;
}

static float decode_rad_mrad10(uint16_t raw) {
    return ((float)(int16_t)raw) / 10000.0f;
}

static int16_t encode_torque_nm(float nm) {
    const float scaled = altay_clamp_f(nm, -32767.0f, 32767.0f);
    return (int16_t)scaled;
}

/* ---------------- Task 1 (1000 Hz): Stabilization + AKKOR APS Radar ---------------- */
static void task_1000hz_stab_and_aps(uint32_t tick, void *arg) {
    altay_turret_ecu_t *ecu = (altay_turret_ecu_t *)arg;
    const altay_ecu_sensor_frame_t *s = &ecu->sensors;

    /* 1. Publish IMU/Gyro words to RT3 and fetch via MIL-STD-1553B RT3 -> BC */
    uint16_t imu_tx[6];
    imu_tx[0] = (uint16_t)encode_rad_mrad10(s->hull_yaw_rad);
    imu_tx[1] = (uint16_t)encode_rad_mrad10(s->hull_pitch_rad);
    imu_tx[2] = (uint16_t)encode_rad_mrad10(s->hull_roll_rad);
    imu_tx[3] = (uint16_t)encode_rad_mrad10(s->turret_rel_az_rad);
    imu_tx[4] = (uint16_t)encode_rad_mrad10(s->gun_rel_el_rad);
    imu_tx[5] = (uint16_t)encode_rad_mrad10(s->hull_yaw_rate_rps);
    (void)mil1553_rt_load_tx(&ecu->bus, ALTAY_RT_INS_IMU, ALTAY_SA_IMU_STATE, imu_tx, 6u);

    uint16_t imu_rx[6];
    (void)memset(imu_rx, 0, sizeof(imu_rx));
    const altay_status_t bus_rc = mil1553_rt_to_bc(&ecu->bus, ALTAY_RT_INS_IMU, ALTAY_SA_IMU_STATE, imu_rx, 6u, NULL);

    /* 2. Determine active inertial aim command (Hunter-Killer / APS Auto-Slew / Gunner + Ballistics) */
    float cmd_az = s->gunner_cmd_az_rad;
    float cmd_el = s->gunner_cmd_el_rad;

    if (ecu->safety.override_aim_cmd) {
        cmd_az = ecu->safety.active_cmd_az_rad;
        cmd_el = ecu->safety.active_cmd_el_rad;
    } else if (s->gunner_track_active && ecu->track_est.track_valid) {
        cmd_az = ecu->track_est.az_rad;
        cmd_el = ecu->track_est.el_rad;
        if (ecu->ballistics.solution_valid) {
            cmd_az = altay_wrap_pi_f(cmd_az + ecu->ballistics.azimuth_offset_rad);
            cmd_el += ecu->ballistics.superelevation_rad;
        }
    } else if (ecu->ballistics.solution_valid) {
        cmd_az = altay_wrap_pi_f(cmd_az + ecu->ballistics.azimuth_offset_rad);
        cmd_el += ecu->ballistics.superelevation_rad;
    }

    ecu->commanded_inertial_az_rad = cmd_az;
    ecu->commanded_inertial_el_rad = cmd_el;

    /* 3. Execute 2-Axis Cascade Stabilization (1 kHz) with Kalman target-rate feedforward */
    altay_stab_input_t sinp;
    (void)memset(&sinp, 0, sizeof(sinp));
    sinp.cmd_inertial_az_rad = cmd_az;
    sinp.cmd_inertial_el_rad = cmd_el;
    if ((!ecu->safety.override_aim_cmd) && s->gunner_track_active && ecu->track_est.track_valid && (ecu->track_est.range_m > 50.0f)) {
        sinp.cmd_az_rate_ff_rps = ecu->track_est.cross_vel_mps / ecu->track_est.range_m;
    }
    sinp.hull_yaw_rad = (bus_rc == ALTAY_OK) ? decode_rad_mrad10(imu_rx[0]) : s->hull_yaw_rad;
    sinp.hull_pitch_rad = (bus_rc == ALTAY_OK) ? decode_rad_mrad10(imu_rx[1]) : s->hull_pitch_rad;
    sinp.hull_roll_rad = (bus_rc == ALTAY_OK) ? decode_rad_mrad10(imu_rx[2]) : s->hull_roll_rad;
    sinp.hull_yaw_rate_rps = s->hull_yaw_rate_rps;
    sinp.hull_pitch_rate_rps = s->hull_pitch_rate_rps;
    sinp.hull_roll_rate_rps = s->hull_roll_rate_rps;
    sinp.turret_rel_az_rad = s->turret_rel_az_rad;
    sinp.gun_rel_el_rad = s->gun_rel_el_rad;
    sinp.turret_inertial_az_rate_rps = s->turret_inertial_az_rate_rps;
    sinp.gun_inertial_el_rate_rps = s->gun_inertial_el_rate_rps;
    sinp.stab_enabled = s->stab_enabled && (!s->interlocks.e_stop_active);
    sinp.recoil_active = (ecu->safety.fire_state == ALTAY_FIRE_STATE_FIRING) ||
                         (ecu->safety.recoil_lock_ticks_left > 60u);

    const altay_status_t stab_rc = altay_stab_step(&ecu->stab, &sinp, 0.001f, &ecu->stab_out);
    if (stab_rc != ALTAY_OK) {
        ecu->sec_sensor_faults++;
        ecu->stab_out.az_torque_nm = 0.0f;
        ecu->stab_out.el_torque_nm = 0.0f;
        ecu->stab_out.coincidence_gate_ok = false;
    }

    /* 4. Send Drive Torque Commands to RT5 over MIL-STD-1553B */
    uint16_t drv_cmd[2];
    drv_cmd[0] = (uint16_t)encode_torque_nm(ecu->stab_out.az_torque_nm);
    drv_cmd[1] = (uint16_t)encode_torque_nm(ecu->stab_out.el_torque_nm);
    (void)mil1553_bc_to_rt(&ecu->bus, ALTAY_RT_TURRET_DRIVE, ALTAY_SA_DRIVE_CMD, drv_cmd, 2u, NULL);

    /* 5. Step AKKOR APS 360-deg Radar & Hard-Kill Engine (<5 ms response) */
    const float cur_turret_az = altay_wrap_pi_f(s->hull_yaw_rad + s->turret_rel_az_rad);
    (void)altay_aps_step(
        &ecu->aps,
        tick,
        s->radar_dets,
        s->radar_det_count,
        cur_turret_az,
        &s->interlocks,
        ecu->hal);
}

/* ---------------- Task 2 (200 Hz): 3D Kalman Target Tracking ---------------- */
static void task_200hz_kalman_track(uint32_t tick, void *arg) {
    (void)tick;
    altay_turret_ecu_t *ecu = (altay_turret_ecu_t *)arg;
    const altay_ecu_sensor_frame_t *s = &ecu->sensors;

    /* Load LRF / Optics frame into RT4 and pull via MIL-STD-1553B */
    uint16_t opt_tx[4];
    opt_tx[0] = s->lrf_measurement_valid ? 1u : 0u;
    opt_tx[1] = (uint16_t)altay_clamp_f(s->lrf_range_m, 0.0f, 65000.0f);
    opt_tx[2] = (uint16_t)encode_rad_mrad10(s->target_los_az_rad);
    opt_tx[3] = (uint16_t)encode_rad_mrad10(s->target_los_el_rad);
    (void)mil1553_rt_load_tx(&ecu->bus, ALTAY_RT_OPTICS_LRF, ALTAY_SA_OPTICS_TRACK, opt_tx, 4u);

    uint16_t opt_rx[4];
    (void)memset(opt_rx, 0, sizeof(opt_rx));
    (void)mil1553_rt_to_bc(&ecu->bus, ALTAY_RT_OPTICS_LRF, ALTAY_SA_OPTICS_TRACK, opt_rx, 4u, NULL);

    (void)altay_kf_predict(&ecu->tracker, 0.005f);
    if ((opt_rx[0] != 0u) && (opt_rx[1] >= 50u)) {
        bool accepted = false;
        (void)altay_kf_update_spherical(
            &ecu->tracker,
            (float)opt_rx[1],
            decode_rad_mrad10(opt_rx[2]),
            decode_rad_mrad10(opt_rx[3]),
            &accepted);
    }
    (void)altay_kf_get_estimate(&ecu->tracker, &ecu->track_est);
}

/* ---------------- Task 3 (100 Hz): RK4 120mm External Ballistics ---------------- */
static void task_100hz_ballistics(uint32_t tick, void *arg) {
    (void)tick;
    altay_turret_ecu_t *ecu = (altay_turret_ecu_t *)arg;
    const altay_ecu_sensor_frame_t *s = &ecu->sensors;

    const float range_m = ecu->track_est.track_valid ? ecu->track_est.range_m : s->lrf_range_m;
    if ((range_m < 100.0f) || (range_m > 5000.0f)) {
        ecu->ballistics.solution_valid = false;
        return;
    }

    /* Project hull roll/pitch into turret trunnion cant angle */
    const float cos_az = cosf(s->turret_rel_az_rad);
    const float sin_az = sinf(s->turret_rel_az_rad);
    const float cant_rad = (s->hull_roll_rad * cos_az) + (s->hull_pitch_rad * sin_az);

    altay_ballistic_input_t binp;
    binp.ammo_type = s->ammo_type;
    binp.target_range_m = range_m;
    binp.target_el_rad = ecu->track_est.track_valid ? ecu->track_est.el_rad : s->target_los_el_rad;
    binp.target_cross_vel_mps = ecu->track_est.track_valid ? ecu->track_est.cross_vel_mps : 0.0f;
    binp.target_radial_vel_mps = ecu->track_est.track_valid ? ecu->track_est.radial_vel_mps : 0.0f;
    binp.crosswind_mps = s->crosswind_mps;
    binp.headwind_mps = s->headwind_mps;
    binp.air_temp_c = s->air_temp_c;
    binp.air_pressure_hpa = s->air_pressure_hpa;
    binp.propellant_temp_c = s->propellant_temp_c;
    binp.trunnion_cant_rad = cant_rad;
    binp.barrel_efc_rounds = s->barrel_efc_rounds;

    (void)altay_ballistics_solve(&binp, &ecu->ballistics);
}

/* Static mission session salt for MIL-STD-1553B RT2->RT1 SA4 authentication */
#define ALTAY_1553_SEC_KEY_SALT   0x7B3Du

/* ---------------- Task 4 (50 Hz): AKKOR->FCS Slew Link & Lockstep Safety ---------------- */
static void task_50hz_safety_and_hk(uint32_t tick, void *arg) {
    (void)tick;
    altay_turret_ecu_t *ecu = (altay_turret_ecu_t *)arg;
    const altay_ecu_sensor_frame_t *s = &ecu->sensors;

    /* Transfer AKKOR Counter-Fire Auto-Slew Cue via MIL-STD-1553B RT2 -> RT1
     * sealed with 16-bit monotonic rolling sequence counter + keyed CRC-16 MAC */
    uint16_t aps_payload[3];
    aps_payload[0] = ecu->aps.slew_cue_active ? 1u : 0u;
    aps_payload[1] = (uint16_t)encode_rad_mrad10(ecu->aps.slew_cue_az_rad);
    aps_payload[2] = (uint16_t)encode_rad_mrad10(ecu->aps.slew_cue_el_rad);

    uint16_t aps_sealed[5];
    ecu->aps_cue_tx_seq++;
    (void)mil1553_sec_seal(
        ALTAY_RT_AKKOR_APS,
        ALTAY_SA_APS_THREAT,
        ecu->aps_cue_tx_seq,
        aps_payload,
        3u,
        ALTAY_1553_SEC_KEY_SALT,
        aps_sealed);

    (void)mil1553_rt_load_tx(&ecu->bus, ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, aps_sealed, 5u);
    (void)mil1553_rt_to_rt(&ecu->bus, ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_APS_THREAT, 5u);

    uint16_t fcs_cue[5] = {0u, 0u, 0u, 0u, 0u};
    uint8_t fcs_cue_n = 0u;
    (void)mil1553_rt_read_rx(&ecu->bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_APS_THREAT, fcs_cue, 5u, &fcs_cue_n);

    bool aps_cue_authentic = false;
    if (fcs_cue_n == 5u) {
        if (mil1553_sec_verify(
                ALTAY_RT_AKKOR_APS,
                ALTAY_SA_APS_THREAT,
                fcs_cue,
                5u,
                ALTAY_1553_SEC_KEY_SALT,
                &ecu->aps_cue_rx_last_seq,
                &ecu->aps_cue_rx_seq_init) == ALTAY_OK) {
            aps_cue_authentic = true;
        } else {
            ecu->sec_bus_auth_failures++;
        }
    }

    altay_safety_input_t sinp;
    sinp.hw = s->interlocks;
    sinp.trigger_pulled = s->trigger_pulled;
    sinp.coincidence_gate_ok = ecu->stab_out.coincidence_gate_ok;
    sinp.ballistic_solution_valid = ecu->ballistics.solution_valid;
    sinp.deck_clearance_clamped = ecu->stab_out.deck_clearance_clamped;
    sinp.inject_lockstep_fault = s->inject_lockstep_fault;
    sinp.gunner_track_active = s->gunner_track_active;
    sinp.commander_handover_req = s->commander_handover_req;
    sinp.commander_citv_az_rad = s->commander_citv_az_rad;
    sinp.commander_citv_el_rad = s->commander_citv_el_rad;
    sinp.aps_slew_active = aps_cue_authentic && (fcs_cue[0] != 0u);
    sinp.aps_threat_origin_az_rad = decode_rad_mrad10(fcs_cue[1]);
    sinp.aps_threat_origin_el_rad = decode_rad_mrad10(fcs_cue[2]);

    (void)altay_safety_step(&ecu->safety, &sinp, ecu->hal);
}

/* ---------------- Task 5 (10 Hz): CBIT Supervision & MIL-STD-1553B Telemetry ---------------- */
static void task_10hz_cbit(uint32_t tick, void *arg) {
    (void)tick;
    altay_turret_ecu_t *ecu = (altay_turret_ecu_t *)arg;

    ecu->cbit_runs++;
    const bool bus_alive = (!ecu->bus.bus_fault[0]) || (!ecu->bus.bus_fault[1]);
    ecu->cbit_healthy = ecu->safety.lockstep_healthy && bus_alive &&
                        (ecu->rtos.frame_overrun_count == 0u) &&
                        (ecu->sec_bus_auth_failures == 0u) &&
                        (ecu->sec_sensor_faults == 0u);

    uint16_t status_words[4];
    status_words[0] = (uint16_t)ecu->safety.fire_state;
    status_words[1] = (uint16_t)ecu->safety.hk_mode;
    status_words[2] = (uint16_t)(ecu->aps.ammo_left[0] | (ecu->aps.ammo_left[1] << 8u));
    status_words[3] = ecu->cbit_healthy ? 0xA55Au : 0xDEADu;
    (void)mil1553_bc_to_rt(&ecu->bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_FCS_STATUS, status_words, 4u, NULL);
}

altay_status_t altay_ecu_init(altay_turret_ecu_t *ecu, const altay_hal_ops_t *hal) {
    if (ecu == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(ecu, 0, sizeof(*ecu));
    ecu->hal = hal;

    (void)altay_rtos_init(&ecu->rtos, hal);
    (void)mil1553_init(&ecu->bus);
    (void)mil1553_register_rt(&ecu->bus, ALTAY_RT_FCS_PRIMARY);
    (void)mil1553_register_rt(&ecu->bus, ALTAY_RT_AKKOR_APS);
    (void)mil1553_register_rt(&ecu->bus, ALTAY_RT_INS_IMU);
    (void)mil1553_register_rt(&ecu->bus, ALTAY_RT_OPTICS_LRF);
    (void)mil1553_register_rt(&ecu->bus, ALTAY_RT_TURRET_DRIVE);

    (void)altay_stab_init(&ecu->stab);
    (void)altay_kf_init(&ecu->tracker);
    (void)altay_safety_init(&ecu->safety);
    (void)altay_aps_init(&ecu->aps);

    /* Register 5 Rate-Monotonic Real-Time Tasks (staggered phases prevent frame spikes) */
    (void)altay_rtos_register_task(&ecu->rtos, "STAB_APS_1KHZ",  task_1000hz_stab_and_aps, ecu, 1u,   0u, 250u, true);
    (void)altay_rtos_register_task(&ecu->rtos, "KALMAN_200HZ",   task_200hz_kalman_track,  ecu, 5u,   1u, 200u, true);
    (void)altay_rtos_register_task(&ecu->rtos, "BALLIST_100HZ",  task_100hz_ballistics,    ecu, 10u,  2u, 300u, false);
    (void)altay_rtos_register_task(&ecu->rtos, "SAFETY_HK_50HZ", task_50hz_safety_and_hk,  ecu, 20u,  3u, 150u, true);
    (void)altay_rtos_register_task(&ecu->rtos, "CBIT_1553_10HZ", task_10hz_cbit,           ecu, 100u, 4u, 100u, false);

    ecu->cbit_healthy = true;
    return ALTAY_OK;
}

altay_status_t altay_ecu_step_1ms(
    altay_turret_ecu_t *ecu,
    const altay_ecu_sensor_frame_t *sensors) {
    if ((ecu == NULL) || (sensors == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    ecu->sensors = *sensors;
    return altay_rtos_step_tick(&ecu->rtos);
}
