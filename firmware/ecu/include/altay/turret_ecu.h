/**
 * @file turret_ecu.h
 * @brief Unified ALTAY Main Battle Tank Turret Mission ECU combining:
 *        - 1 kHz Rate-Monotonic Static RTOS Scheduler
 *        - Dual-Redundant MIL-STD-1553B Bus (RT1..RT5)
 *        - VOLKAN-II 2-Axis Stabilizer + RK4 Ballistics + 3D Kalman Tracker
 *        - Dual-Channel Lockstep Firing Safety & Hunter-Killer Arbiter
 *        - AKKOR Hard-Kill APS + Counter-Fire Auto-Slew Integration
 */

#ifndef ALTAY_TURRET_ECU_H
#define ALTAY_TURRET_ECU_H

#include "altay/akkor_aps.h"
#include "altay/ballistics.h"
#include "altay/hal_platform.h"
#include "altay/kalman_tracker.h"
#include "altay/mil1553b.h"
#include "altay/rm_scheduler.h"
#include "altay/safety_interlock.h"
#include "altay/stabilizer.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief External sensor & operator frame fed into the ECU every 1 ms tick
 *        (from hardware peripherals on Cortex-M4 or 6-DOF plant in HIL).
 */
typedef struct {
    /* IMU / Encoders (mapped via MIL-STD-1553B RT3) */
    float hull_yaw_rad;
    float hull_pitch_rad;
    float hull_roll_rad;
    float hull_yaw_rate_rps;
    float hull_pitch_rate_rps;
    float hull_roll_rate_rps;
    float turret_rel_az_rad;
    float gun_rel_el_rad;
    float turret_inertial_az_rate_rps;
    float gun_inertial_el_rate_rps;

    /* Optics / LRF (mapped via MIL-STD-1553B RT4) */
    bool lrf_measurement_valid;
    float lrf_range_m;
    float target_los_az_rad;
    float target_los_el_rad;

    /* Crew Controls */
    float gunner_cmd_az_rad;
    float gunner_cmd_el_rad;
    bool stab_enabled;
    bool gunner_track_active;
    bool trigger_pulled;
    bool commander_handover_req;
    float commander_citv_az_rad;
    float commander_citv_el_rad;

    /* Environment & Ammunition */
    altay_ammo_type_t ammo_type;
    float crosswind_mps;
    float headwind_mps;
    float air_temp_c;
    float air_pressure_hpa;
    float propellant_temp_c;
    uint16_t barrel_efc_rounds;

    /* Discrete Hardware Interlocks */
    altay_hal_interlocks_t interlocks;
    bool inject_lockstep_fault;

    /* AKKOR 360-deg Radar Detections */
    altay_aps_radar_det_t radar_dets[ALTAY_APS_MAX_TRACKS];
    uint8_t radar_det_count;
} altay_ecu_sensor_frame_t;

typedef struct {
    altay_rtos_t rtos;
    mil1553_bus_t bus;
    altay_stabilizer_t stab;
    altay_kalman_tracker_t tracker;
    altay_safety_ctrl_t safety;
    altay_akkor_aps_t aps;

    const altay_hal_ops_t *hal;
    altay_ecu_sensor_frame_t sensors;

    /* Latest computed outputs */
    altay_stab_output_t stab_out;
    altay_track_estimate_t track_est;
    altay_ballistic_solution_t ballistics;

    float commanded_inertial_az_rad;
    float commanded_inertial_el_rad;
    bool cbit_healthy;
    uint32_t cbit_runs;

    /* Security Hardening Telemetry (Anti-Replay 1553B & Sensor NaN Guard) */
    uint16_t aps_cue_tx_seq;
    uint16_t aps_cue_rx_last_seq;
    bool aps_cue_rx_seq_init;
    uint32_t sec_bus_auth_failures;
    uint32_t sec_sensor_faults;
} altay_turret_ecu_t;

/**
 * @brief Initialize unified ALTAY Turret Mission ECU and register 5 RM-RTOS tasks.
 */
altay_status_t altay_ecu_init(altay_turret_ecu_t *ecu, const altay_hal_ops_t *hal);

/**
 * @brief Advance ECU by one 1 ms (1000 Hz) deterministic real-time tick.
 */
altay_status_t altay_ecu_step_1ms(
    altay_turret_ecu_t *ecu,
    const altay_ecu_sensor_frame_t *sensors);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_TURRET_ECU_H */
