/**
 * @file mil1553b.h
 * @brief Deterministic Dual-Redundant MIL-STD-1553B Avionics/Turret Data Bus
 *        (Bus Controller, Remote Terminals, Bus Monitor, Odd Parity & Bus A/B Failover).
 */

#ifndef ALTAY_MIL1553B_H
#define ALTAY_MIL1553B_H

#include "altay/altay_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIL1553_MAX_RT            32u
#define MIL1553_MAX_SA            32u
#define MIL1553_MAX_WORDS         32u
#define MIL1553_BM_LOG_DEPTH      64u
#define MIL1553_BROADCAST_RT      31u

/* ALTAY Turret Remote Terminal (RT) Assignments (ICD) */
#define ALTAY_RT_FCS_PRIMARY      1u  /**< VOLKAN-II Fire Control Computer */
#define ALTAY_RT_AKKOR_APS        2u  /**< AKKOR Hard-Kill Active Protection System */
#define ALTAY_RT_INS_IMU          3u  /**< Hull & Turret Dual-Gyro IMU / INS */
#define ALTAY_RT_OPTICS_LRF       4u  /**< Gunner Sight (GPS) / CITV / Laser Rangefinder */
#define ALTAY_RT_TURRET_DRIVE     5u  /**< Dual-Axis Electric Turret & Gun Servo Drive */

/* Standardized Subaddresses (SA) */
#define ALTAY_SA_IMU_STATE        1u  /**< Hull roll/pitch/yaw rates + turret angles */
#define ALTAY_SA_OPTICS_TRACK     2u  /**< LRF range, target LOS, CITV handover */
#define ALTAY_SA_DRIVE_CMD        3u  /**< Torque/rate commands to Az/El drives */
#define ALTAY_SA_APS_THREAT       4u  /**< AKKOR highest-priority threat & slew cue */
#define ALTAY_SA_APS_STATUS       5u  /**< AKKOR launcher ammo, mode, health */
#define ALTAY_SA_FCS_STATUS       6u  /**< VOLKAN-II FCS mode, safety & BIT summary */

typedef enum {
    MIL1553_SYNC_CMD_STATUS = 0u, /**< 3-bit Command/Status sync (+1.5/-1.5 us) */
    MIL1553_SYNC_DATA       = 1u  /**< 3-bit Data sync (-1.5/+1.5 us) */
} mil1553_sync_t;

typedef enum {
    MIL1553_BUS_A = 0u,
    MIL1553_BUS_B = 1u
} mil1553_bus_id_t;

typedef enum {
    MIL1553_DIR_RX = 0u, /**< BC -> RT (RT receives) */
    MIL1553_DIR_TX = 1u  /**< RT -> BC (RT transmits) */
} mil1553_tr_t;

typedef struct {
    uint16_t raw;          /**< 16-bit payload */
    uint8_t sync_type;     /**< mil1553_sync_t */
    uint8_t parity;        /**< Odd parity bit */
} mil1553_word_t;

typedef struct {
    uint8_t rt_addr;       /**< 0..30 (31 = broadcast) */
    uint8_t tr;            /**< 0 = Receive, 1 = Transmit */
    uint8_t subaddr;       /**< 1..30 (0 or 31 = Mode Code) */
    uint8_t word_count;    /**< 1..32 (encoded as 0 when 32) */
} mil1553_cmd_t;

typedef struct {
    uint8_t rt_addr;
    bool message_error;
    bool instrumentation;
    bool service_request;
    bool broadcast_cmd_rx;
    bool busy;
    bool subsystem_flag;
    bool dynamic_bus_ctrl;
    bool terminal_flag;
} mil1553_status_word_t;

typedef struct {
    bool online;
    bool busy;
    bool subsystem_fault;
    uint16_t sa_rx[MIL1553_MAX_SA][MIL1553_MAX_WORDS];
    uint16_t sa_tx[MIL1553_MAX_SA][MIL1553_MAX_WORDS];
    uint8_t sa_rx_len[MIL1553_MAX_SA];
    uint8_t sa_tx_len[MIL1553_MAX_SA];
    uint32_t rx_msg_count;
    uint32_t tx_msg_count;
    uint32_t parity_errors;
} mil1553_rt_t;

typedef struct {
    uint32_t seq;
    mil1553_bus_id_t bus;
    mil1553_word_t cmd_word;
    mil1553_word_t status_word;
    uint8_t word_count;
    uint16_t data_preview[4];
    altay_status_t result;
} mil1553_bm_entry_t;

typedef struct {
    mil1553_rt_t rts[MIL1553_MAX_RT];
    mil1553_bus_id_t active_bus;
    bool bus_fault[2]; /**< Fault injection / physical bus damage flags */
    bool inject_parity_error_once;

    /* Bus Monitor circular log */
    mil1553_bm_entry_t bm_log[MIL1553_BM_LOG_DEPTH];
    uint32_t bm_write_idx;
    uint32_t total_transactions;
    uint32_t bus_failover_count;
    uint32_t error_count;
} mil1553_bus_t;

/**
 * @brief Encode/decode 16-bit MIL-STD-1553B Command & Status words with odd parity.
 */
mil1553_word_t mil1553_encode_cmd(const mil1553_cmd_t *cmd);
altay_status_t mil1553_decode_cmd(mil1553_word_t word, mil1553_cmd_t *out_cmd);

mil1553_word_t mil1553_encode_status(const mil1553_status_word_t *st);
altay_status_t mil1553_decode_status(mil1553_word_t word, mil1553_status_word_t *out_st);

mil1553_word_t mil1553_encode_data(uint16_t payload);
bool mil1553_verify_word(mil1553_word_t word);

/**
 * @brief Bus initialization and Remote Terminal management.
 */
altay_status_t mil1553_init(mil1553_bus_t *bus);
altay_status_t mil1553_register_rt(mil1553_bus_t *bus, uint8_t rt_addr);
altay_status_t mil1553_set_bus_fault(mil1553_bus_t *bus, mil1553_bus_id_t bus_id, bool faulted);

/**
 * @brief Preload RT transmit subaddress buffer (simulates RT internal subsystem writing data).
 */
altay_status_t mil1553_rt_load_tx(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    const uint16_t *words,
    uint8_t count);

/**
 * @brief Read RT receive subaddress buffer (simulates RT subsystem reading BC command).
 */
altay_status_t mil1553_rt_read_rx(
    const mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    uint16_t *out_words,
    uint8_t max_words,
    uint8_t *out_count);

/**
 * @brief Bus Controller -> Remote Terminal transfer (with automatic Bus A -> B failover).
 */
altay_status_t mil1553_bc_to_rt(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    const uint16_t *words,
    uint8_t count,
    mil1553_status_word_t *out_status);

/**
 * @brief Remote Terminal -> Bus Controller transfer (with automatic Bus A -> B failover).
 */
altay_status_t mil1553_rt_to_bc(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    uint16_t *out_words,
    uint8_t count,
    mil1553_status_word_t *out_status);

/**
 * @brief Remote Terminal -> Remote Terminal transfer (e.g., AKKOR RT2 -> FCS RT1).
 */
altay_status_t mil1553_rt_to_rt(
    mil1553_bus_t *bus,
    uint8_t src_rt,
    uint8_t src_sa,
    uint8_t dst_rt,
    uint8_t dst_sa,
    uint8_t count);

/**
 * @brief Application-layer MIL-STD-1553B Security: Seal payload with a 16-bit
 *        rolling sequence counter and keyed CRC-16/CCITT authentication tag
 *        (appends 2 words: [seq, tag] to out_frame).
 */
altay_status_t mil1553_sec_seal(
    uint8_t src_rt,
    uint8_t subaddr,
    uint16_t seq,
    const uint16_t *payload,
    uint8_t payload_words,
    uint16_t key_salt,
    uint16_t *out_frame);

/**
 * @brief Verify MIL-STD-1553B keyed authentication tag and strict monotonic
 *        anti-replay rolling sequence counter.
 */
altay_status_t mil1553_sec_verify(
    uint8_t src_rt,
    uint8_t subaddr,
    const uint16_t *frame,
    uint8_t total_words,
    uint16_t key_salt,
    uint16_t *io_last_seq,
    bool *io_seq_initialized);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_MIL1553B_H */
