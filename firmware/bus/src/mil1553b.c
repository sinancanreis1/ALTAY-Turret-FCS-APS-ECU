#include "altay/mil1553b.h"

#include <string.h>

static void bm_record(
    mil1553_bus_t *bus,
    mil1553_bus_id_t bus_id,
    mil1553_word_t cmd_w,
    mil1553_word_t status_w,
    const uint16_t *data,
    uint8_t count,
    altay_status_t result) {
    mil1553_bm_entry_t *e = &bus->bm_log[bus->bm_write_idx % MIL1553_BM_LOG_DEPTH];
    (void)memset(e, 0, sizeof(*e));
    e->seq = bus->total_transactions;
    e->bus = bus_id;
    e->cmd_word = cmd_w;
    e->status_word = status_w;
    e->word_count = count;
    e->result = result;
    if (data != NULL) {
        const uint8_t preview = (count < 4u) ? count : 4u;
        for (uint8_t i = 0u; i < preview; ++i) {
            e->data_preview[i] = data[i];
        }
    }
    bus->bm_write_idx++;
}

mil1553_word_t mil1553_encode_cmd(const mil1553_cmd_t *cmd) {
    mil1553_word_t w = {0u, MIL1553_SYNC_CMD_STATUS, 1u};
    if (cmd == NULL) {
        return w;
    }
    const uint16_t wc_field = (cmd->word_count >= 32u) ? 0u : (uint16_t)(cmd->word_count & 0x1Fu);
    const uint16_t raw = (uint16_t)(
        (((uint16_t)(cmd->rt_addr & 0x1Fu)) << 11u) |
        (((uint16_t)(cmd->tr & 0x01u)) << 10u) |
        (((uint16_t)(cmd->subaddr & 0x1Fu)) << 5u) |
        wc_field);
    w.raw = raw;
    w.sync_type = MIL1553_SYNC_CMD_STATUS;
    w.parity = altay_odd_parity16(raw);
    return w;
}

altay_status_t mil1553_decode_cmd(mil1553_word_t word, mil1553_cmd_t *out_cmd) {
    if (out_cmd == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if (!mil1553_verify_word(word) || (word.sync_type != MIL1553_SYNC_CMD_STATUS)) {
        return ALTAY_ERR_PARITY;
    }
    out_cmd->rt_addr = (uint8_t)((word.raw >> 11u) & 0x1Fu);
    out_cmd->tr = (uint8_t)((word.raw >> 10u) & 0x01u);
    out_cmd->subaddr = (uint8_t)((word.raw >> 5u) & 0x1Fu);
    const uint8_t wc = (uint8_t)(word.raw & 0x1Fu);
    out_cmd->word_count = (wc == 0u) ? 32u : wc;
    return ALTAY_OK;
}

mil1553_word_t mil1553_encode_status(const mil1553_status_word_t *st) {
    mil1553_word_t w = {0u, MIL1553_SYNC_CMD_STATUS, 1u};
    if (st == NULL) {
        return w;
    }
    uint16_t raw = (uint16_t)(((uint16_t)(st->rt_addr & 0x1Fu)) << 11u);
    if (st->message_error)    { raw |= (uint16_t)(1u << 10u); }
    if (st->instrumentation)  { raw |= (uint16_t)(1u << 9u); }
    if (st->service_request)  { raw |= (uint16_t)(1u << 8u); }
    if (st->broadcast_cmd_rx) { raw |= (uint16_t)(1u << 4u); }
    if (st->busy)             { raw |= (uint16_t)(1u << 3u); }
    if (st->subsystem_flag)   { raw |= (uint16_t)(1u << 2u); }
    if (st->dynamic_bus_ctrl) { raw |= (uint16_t)(1u << 1u); }
    if (st->terminal_flag)    { raw |= (uint16_t)(1u << 0u); }

    w.raw = raw;
    w.sync_type = MIL1553_SYNC_CMD_STATUS;
    w.parity = altay_odd_parity16(raw);
    return w;
}

altay_status_t mil1553_decode_status(mil1553_word_t word, mil1553_status_word_t *out_st) {
    if (out_st == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if (!mil1553_verify_word(word) || (word.sync_type != MIL1553_SYNC_CMD_STATUS)) {
        return ALTAY_ERR_PARITY;
    }
    out_st->rt_addr          = (uint8_t)((word.raw >> 11u) & 0x1Fu);
    out_st->message_error    = ((word.raw & (1u << 10u)) != 0u);
    out_st->instrumentation  = ((word.raw & (1u << 9u)) != 0u);
    out_st->service_request  = ((word.raw & (1u << 8u)) != 0u);
    out_st->broadcast_cmd_rx = ((word.raw & (1u << 4u)) != 0u);
    out_st->busy             = ((word.raw & (1u << 3u)) != 0u);
    out_st->subsystem_flag   = ((word.raw & (1u << 2u)) != 0u);
    out_st->dynamic_bus_ctrl = ((word.raw & (1u << 1u)) != 0u);
    out_st->terminal_flag    = ((word.raw & (1u << 0u)) != 0u);
    return ALTAY_OK;
}

mil1553_word_t mil1553_encode_data(uint16_t payload) {
    mil1553_word_t w;
    w.raw = payload;
    w.sync_type = MIL1553_SYNC_DATA;
    w.parity = altay_odd_parity16(payload);
    return w;
}

bool mil1553_verify_word(mil1553_word_t word) {
    return (word.parity == altay_odd_parity16(word.raw));
}

altay_status_t mil1553_init(mil1553_bus_t *bus) {
    if (bus == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(bus, 0, sizeof(*bus));
    bus->active_bus = MIL1553_BUS_A;
    return ALTAY_OK;
}

altay_status_t mil1553_register_rt(mil1553_bus_t *bus, uint8_t rt_addr) {
    if (bus == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if (rt_addr >= MIL1553_BROADCAST_RT) {
        return ALTAY_ERR_INVALID_ARG;
    }
    bus->rts[rt_addr].online = true;
    return ALTAY_OK;
}

altay_status_t mil1553_set_bus_fault(mil1553_bus_t *bus, mil1553_bus_id_t bus_id, bool faulted) {
    if (bus == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    bus->bus_fault[(uint8_t)bus_id & 1u] = faulted;
    return ALTAY_OK;
}

static altay_status_t select_healthy_bus(mil1553_bus_t *bus, mil1553_bus_id_t *out_bus) {
    const mil1553_bus_id_t primary = bus->active_bus;
    const mil1553_bus_id_t backup = (primary == MIL1553_BUS_A) ? MIL1553_BUS_B : MIL1553_BUS_A;

    if (!bus->bus_fault[(uint8_t)primary]) {
        *out_bus = primary;
        return ALTAY_OK;
    }
    if (!bus->bus_fault[(uint8_t)backup]) {
        bus->active_bus = backup;
        bus->bus_failover_count++;
        *out_bus = backup;
        return ALTAY_OK;
    }
    return ALTAY_ERR_BUS_FAULT;
}

altay_status_t mil1553_rt_load_tx(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    const uint16_t *words,
    uint8_t count) {
    if ((bus == NULL) || (words == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((rt_addr >= MIL1553_BROADCAST_RT) || (subaddr == 0u) || (subaddr >= 31u) ||
        (count == 0u) || (count > MIL1553_MAX_WORDS)) {
        return ALTAY_ERR_INVALID_ARG;
    }
    (void)memcpy(bus->rts[rt_addr].sa_tx[subaddr], words, (size_t)count * sizeof(uint16_t));
    bus->rts[rt_addr].sa_tx_len[subaddr] = count;
    return ALTAY_OK;
}

altay_status_t mil1553_rt_read_rx(
    const mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    uint16_t *out_words,
    uint8_t max_words,
    uint8_t *out_count) {
    if ((bus == NULL) || (out_words == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((rt_addr >= MIL1553_BROADCAST_RT) || (subaddr == 0u) || (subaddr >= 31u)) {
        return ALTAY_ERR_INVALID_ARG;
    }
    const uint8_t avail = bus->rts[rt_addr].sa_rx_len[subaddr];
    const uint8_t copy_n = (avail < max_words) ? avail : max_words;
    if (copy_n > 0u) {
        (void)memcpy(out_words, bus->rts[rt_addr].sa_rx[subaddr], (size_t)copy_n * sizeof(uint16_t));
    }
    if (out_count != NULL) {
        *out_count = copy_n;
    }
    return ALTAY_OK;
}

altay_status_t mil1553_bc_to_rt(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    const uint16_t *words,
    uint8_t count,
    mil1553_status_word_t *out_status) {
    if ((bus == NULL) || (words == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((rt_addr >= MIL1553_BROADCAST_RT) || (subaddr == 0u) || (subaddr >= 31u) ||
        (count == 0u) || (count > MIL1553_MAX_WORDS)) {
        return ALTAY_ERR_INVALID_ARG;
    }

    mil1553_cmd_t cmd = {rt_addr, MIL1553_DIR_RX, subaddr, count};
    mil1553_word_t cmd_w = mil1553_encode_cmd(&cmd);
    mil1553_word_t status_w = {0u, MIL1553_SYNC_CMD_STATUS, 1u};

    bus->total_transactions++;

    mil1553_bus_id_t used_bus = bus->active_bus;
    if (select_healthy_bus(bus, &used_bus) != ALTAY_OK) {
        bus->error_count++;
        bm_record(bus, used_bus, cmd_w, status_w, words, count, ALTAY_ERR_BUS_FAULT);
        return ALTAY_ERR_BUS_FAULT;
    }

    mil1553_rt_t *rt = &bus->rts[rt_addr];
    if (!rt->online) {
        bus->error_count++;
        bm_record(bus, used_bus, cmd_w, status_w, words, count, ALTAY_ERR_TIMEOUT);
        return ALTAY_ERR_TIMEOUT;
    }

    /* Validate encoded data words (and optional single-bit parity fault injection) */
    bool parity_ok = mil1553_verify_word(cmd_w);
    for (uint8_t i = 0u; i < count; ++i) {
        mil1553_word_t dw = mil1553_encode_data(words[i]);
        if ((i == 0u) && bus->inject_parity_error_once) {
            dw.parity ^= 1u;
            bus->inject_parity_error_once = false;
        }
        if (!mil1553_verify_word(dw)) {
            parity_ok = false;
            rt->parity_errors++;
            break;
        }
    }

    mil1553_status_word_t st;
    (void)memset(&st, 0, sizeof(st));
    st.rt_addr = rt_addr;
    st.message_error = !parity_ok;
    st.busy = rt->busy;
    st.subsystem_flag = rt->subsystem_fault;
    status_w = mil1553_encode_status(&st);

    if (out_status != NULL) {
        *out_status = st;
    }

    if (!parity_ok) {
        bus->error_count++;
        bm_record(bus, used_bus, cmd_w, status_w, words, count, ALTAY_ERR_PARITY);
        return ALTAY_ERR_PARITY;
    }

    (void)memcpy(rt->sa_rx[subaddr], words, (size_t)count * sizeof(uint16_t));
    rt->sa_rx_len[subaddr] = count;
    rt->rx_msg_count++;
    bm_record(bus, used_bus, cmd_w, status_w, words, count, ALTAY_OK);
    return ALTAY_OK;
}

altay_status_t mil1553_rt_to_bc(
    mil1553_bus_t *bus,
    uint8_t rt_addr,
    uint8_t subaddr,
    uint16_t *out_words,
    uint8_t count,
    mil1553_status_word_t *out_status) {
    if ((bus == NULL) || (out_words == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((rt_addr >= MIL1553_BROADCAST_RT) || (subaddr == 0u) || (subaddr >= 31u) ||
        (count == 0u) || (count > MIL1553_MAX_WORDS)) {
        return ALTAY_ERR_INVALID_ARG;
    }

    mil1553_cmd_t cmd = {rt_addr, MIL1553_DIR_TX, subaddr, count};
    mil1553_word_t cmd_w = mil1553_encode_cmd(&cmd);
    mil1553_word_t status_w = {0u, MIL1553_SYNC_CMD_STATUS, 1u};
    bus->total_transactions++;

    mil1553_bus_id_t used_bus = bus->active_bus;
    if (select_healthy_bus(bus, &used_bus) != ALTAY_OK) {
        bus->error_count++;
        bm_record(bus, used_bus, cmd_w, status_w, NULL, count, ALTAY_ERR_BUS_FAULT);
        return ALTAY_ERR_BUS_FAULT;
    }

    mil1553_rt_t *rt = &bus->rts[rt_addr];
    if (!rt->online) {
        bus->error_count++;
        bm_record(bus, used_bus, cmd_w, status_w, NULL, count, ALTAY_ERR_TIMEOUT);
        return ALTAY_ERR_TIMEOUT;
    }

    mil1553_status_word_t st;
    (void)memset(&st, 0, sizeof(st));
    st.rt_addr = rt_addr;
    st.busy = rt->busy;
    st.subsystem_flag = rt->subsystem_fault;
    status_w = mil1553_encode_status(&st);

    if (out_status != NULL) {
        *out_status = st;
    }

    for (uint8_t i = 0u; i < count; ++i) {
        const uint16_t val = (i < rt->sa_tx_len[subaddr]) ? rt->sa_tx[subaddr][i] : 0u;
        mil1553_word_t dw = mil1553_encode_data(val);
        if (!mil1553_verify_word(dw)) {
            bus->error_count++;
            bm_record(bus, used_bus, cmd_w, status_w, out_words, count, ALTAY_ERR_PARITY);
            return ALTAY_ERR_PARITY;
        }
        out_words[i] = dw.raw;
    }
    rt->tx_msg_count++;
    bm_record(bus, used_bus, cmd_w, status_w, out_words, count, ALTAY_OK);
    return ALTAY_OK;
}

altay_status_t mil1553_rt_to_rt(
    mil1553_bus_t *bus,
    uint8_t src_rt,
    uint8_t src_sa,
    uint8_t dst_rt,
    uint8_t dst_sa,
    uint8_t count) {
    if (bus == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    uint16_t buf[MIL1553_MAX_WORDS];
    if ((count == 0u) || (count > MIL1553_MAX_WORDS)) {
        return ALTAY_ERR_INVALID_ARG;
    }
    altay_status_t rc = mil1553_rt_to_bc(bus, src_rt, src_sa, buf, count, NULL);
    if (rc != ALTAY_OK) {
        return rc;
    }
    return mil1553_bc_to_rt(bus, dst_rt, dst_sa, buf, count, NULL);
}

static uint16_t compute_sec_tag(
    uint8_t src_rt,
    uint8_t subaddr,
    uint16_t seq,
    const uint16_t *payload,
    uint8_t payload_words,
    uint16_t key_salt) {
    /* Bounded static stack buffer: header(6 bytes) + max 30 payload words (60 bytes) */
    uint8_t buf[6u + ((MIL1553_MAX_WORDS - 2u) * 2u)];
    buf[0] = (uint8_t)((key_salt >> 8u) & 0xFFu);
    buf[1] = (uint8_t)(key_salt & 0xFFu);
    buf[2] = src_rt;
    buf[3] = subaddr;
    buf[4] = (uint8_t)((seq >> 8u) & 0xFFu);
    buf[5] = (uint8_t)(seq & 0xFFu);

    size_t pos = 6u;
    for (uint8_t i = 0u; i < payload_words; ++i) {
        buf[pos++] = (uint8_t)((payload[i] >> 8u) & 0xFFu);
        buf[pos++] = (uint8_t)(payload[i] & 0xFFu);
    }
    /* Double-pass keyed CRC-16/CCITT with secret salt XOR mixing */
    const uint16_t pass1 = altay_crc16_ccitt(buf, pos);
    const uint8_t mix[4] = {
        (uint8_t)(((pass1 ^ key_salt) >> 8u) & 0xFFu),
        (uint8_t)((pass1 ^ key_salt) & 0xFFu),
        (uint8_t)((key_salt & 0xFFu) ^ 0xA5u),
        (uint8_t)(((key_salt >> 8u) & 0xFFu) ^ 0x5Au)
    };
    return altay_crc16_ccitt(mix, sizeof(mix));
}

altay_status_t mil1553_sec_seal(
    uint8_t src_rt,
    uint8_t subaddr,
    uint16_t seq,
    const uint16_t *payload,
    uint8_t payload_words,
    uint16_t key_salt,
    uint16_t *out_frame) {
    if ((payload == NULL) || (out_frame == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((payload_words == 0u) || (payload_words > (MIL1553_MAX_WORDS - 2u))) {
        return ALTAY_ERR_INVALID_ARG;
    }
    (void)memcpy(out_frame, payload, (size_t)payload_words * sizeof(uint16_t));
    out_frame[payload_words] = seq;
    out_frame[payload_words + 1u] = compute_sec_tag(src_rt, subaddr, seq, payload, payload_words, key_salt);
    return ALTAY_OK;
}

altay_status_t mil1553_sec_verify(
    uint8_t src_rt,
    uint8_t subaddr,
    const uint16_t *frame,
    uint8_t total_words,
    uint16_t key_salt,
    uint16_t *io_last_seq,
    bool *io_seq_initialized) {
    if ((frame == NULL) || (io_last_seq == NULL) || (io_seq_initialized == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((total_words < 3u) || (total_words > MIL1553_MAX_WORDS)) {
        return ALTAY_ERR_INVALID_ARG;
    }

    const uint8_t payload_words = (uint8_t)(total_words - 2u);
    const uint16_t rx_seq = frame[payload_words];
    const uint16_t rx_tag = frame[payload_words + 1u];
    const uint16_t expected_tag = compute_sec_tag(src_rt, subaddr, rx_seq, frame, payload_words, key_salt);

    if (rx_tag != expected_tag) {
        return ALTAY_ERR_SAFETY_INHIBIT;
    }

    /* Strict forward-only monotonic rolling counter check (rejects replay attacks) */
    if (*io_seq_initialized) {
        const uint16_t delta = (uint16_t)(rx_seq - *io_last_seq);
        if ((delta == 0u) || (delta >= 0x8000u)) {
            return ALTAY_ERR_SAFETY_INHIBIT;
        }
    }

    *io_last_seq = rx_seq;
    *io_seq_initialized = true;
    return ALTAY_OK;
}
