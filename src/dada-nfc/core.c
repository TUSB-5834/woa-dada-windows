/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Xiaomi 15 (dada) ST54L raw NCI I2C protocol & RF-mode state machine.
 * Hardware behavior derived from dada_linux drivers/nfc/st54l_i2c.c and
 * sm8750-xiaomi-dada-mainline.dts (QUP1 SE0 0x00A80000, addr 0x08,
 * GPIO34 reset, GPIO35/PDC68 clkreq, GPIO75 irq).
 */
#include "core.h"
#include <string.h>

static uint32_t pack_hdr4(const uint8_t *buf, size_t len) {
    uint32_t v = 0u;
    for (size_t i = 0; i < 4u && i < len; i++)
        v |= (uint32_t)buf[i] << (i * 8u);
    return v;
}

static uint32_t pack_hdr4_be(const uint8_t *buf, size_t len) {
    uint32_t v = 0u;
    for (size_t i = 0; i < 4u; i++)
        v = (v << 8u) | (i < len ? (uint32_t)buf[i] : 0u);
    return v;
}

static void ce_reset_session(DN_CORE *c) {
    c->ce_active = 0u;
    c->ce_listen_sleep = 0u;
    c->ce_app_selected = 0u;
    c->ce_file_selected = 0u;
}

static void mifare_clear_all(DN_CORE *c) {
    memset(c->mifare_targets, 0, sizeof(c->mifare_targets));
}

static void mifare_set(DN_CORE *c, uint8_t id) {
    c->mifare_targets[id >> 5] |= (1u << (id & 31u));
}

static int mifare_test(const DN_CORE *c, uint8_t id) {
    return (c->mifare_targets[id >> 5] & (1u << (id & 31u))) != 0u;
}

static void classic_reset_write_state(DN_CORE *c) {
    c->classic_last_req = 0u;
    c->classic_write_pending = 0u;
    c->classic_write_step2 = 0u;
    c->classic_write_block = 0u;
    c->synth_rx_head = 0u;
    c->synth_rx_count = 0u;
}

static void synth_rx_push(DN_CORE *c, const uint8_t *frame, uint8_t len) {
    if (c->synth_rx_count >= DN_SYNTH_RX_CAP || len > DN_SYNTH_RX_MAX_BYTES)
        return;
    uint8_t slot = (uint8_t)((c->synth_rx_head + c->synth_rx_count) % DN_SYNTH_RX_CAP);
    c->synth_rx_lens[slot] = len;
    memcpy(c->synth_rx_bufs[slot], frame, len);
    c->synth_rx_count++;
}

int dn_has_pending_rx(const DN_CORE *c) {
    return c && c->running && c->synth_rx_count > 0u;
}

static int io_valid(const DN_IO *io) {
    return io && io->i2c_write && io->i2c_read &&
           io->set_reset && io->get_irq && io->sleep_ms && io->now_ms;
}

void dn_core_init(DN_CORE *c, const DN_IO *io) {
    if (!c)
        return;
    memset(c, 0, sizeof(*c));
    if (io)
        c->io = *io;
    c->nci_version = 0x20u;
    c->trace.size = sizeof(c->trace);
}

static void trace_reset(DN_CORE *c) {
    memset(&c->trace, 0, sizeof(c->trace));
    c->trace.size = sizeof(c->trace);
}

static void trace_frame(DN_CORE *c, uint8_t dir, const uint8_t *data, size_t len) {
    DADA_NFC_TRACE *t = &c->trace;
    DADA_NFC_TRACE_ENTRY *e;
    if (t->head_count < DADA_NFC_TRACE_HEAD) {
        e = &t->head[t->head_count++];
    } else {
        e = &t->tail[t->tail_next];
        t->tail_next = (t->tail_next + 1u) % DADA_NFC_TRACE_TAIL;
    }
    memset(e, 0, sizeof(*e));
    e->seq = t->total++;
    e->dir = dir;
    e->len = (uint8_t)(len > 255u ? 255u : len);
    memcpy(e->data, data, len < DADA_NFC_TRACE_BYTES ? len : DADA_NFC_TRACE_BYTES);
}

void dn_get_trace(const DN_CORE *c, DADA_NFC_TRACE *out) {
    if (!c || !out)
        return;
    memcpy(out, &c->trace, sizeof(*out));
    out->size = sizeof(*out);
}

static int unsup_index(const DN_CORE *c, uint8_t id) {
    for (unsigned i = 0; i < c->unsup_count; i++)
        if (c->unsup_ids[i] == id)
            return (int)i;
    return -1;
}

static void unsup_learn(DN_CORE *c, uint8_t id) {
    if (unsup_index(c, id) >= 0 || c->unsup_count >= DN_MAX_UNSUP_PARAMS)
        return;
    c->unsup_ids[c->unsup_count] = id;
    c->unsup_vals[c->unsup_count] = 0u;
    c->unsup_count++;
}

/*
 * Strips learned-unsupported parameter IDs from CORE_SET_CONFIG (20 02) and
 * CORE_GET_CONFIG (20 03). buf/len are updated in place; stripped IDs are kept
 * in pending_ids so the matching response can be completed locally.
 */
static void filter_config_cmd(DN_CORE *c, uint8_t *buf, size_t *len) {
    c->pending_kind = 0u;
    c->pending_count = 0u;
    if (*len < 4u || buf[0] != 0x20u || (buf[1] != 0x02u && buf[1] != 0x03u))
        return;
    int is_set = buf[1] == 0x02u;
    c->pending_kind = is_set ? 2u : 3u;
    if (c->unsup_count == 0u)
        return;

    uint8_t out[DN_ST54L_RAW_MAX];
    size_t in = 4u, o = 4u;
    uint8_t kept = 0u;
    for (uint8_t n = 0; n < buf[3]; n++) {
        if (in >= *len)
            return; /* malformed: leave untouched */
        uint8_t id = buf[in];
        size_t entry = 1u;
        if (is_set) {
            if (in + 1u >= *len || in + 2u + buf[in + 1u] > *len)
                return;
            entry = 2u + buf[in + 1u];
        }
        int u = unsup_index(c, id);
        if (u >= 0) {
            if (is_set && buf[in + 1u] >= 1u)
                c->unsup_vals[u] = buf[in + 2u];
            if (c->pending_count < DN_MAX_UNSUP_PARAMS)
                c->pending_ids[c->pending_count++] = id;
            c->config_params_filtered++;
        } else {
            memcpy(out + o, buf + in, entry);
            o += entry;
            kept++;
        }
        in += entry;
    }
    if (c->pending_count == 0u)
        return;
    out[0] = buf[0];
    out[1] = buf[1];
    out[2] = (uint8_t)(o - 3u);
    out[3] = kept;
    memcpy(buf, out, o);
    *len = o;
}

/* Learns rejected IDs and completes GET_CONFIG responses for stripped IDs. */
static void fixup_config_rsp(DN_CORE *c, uint8_t *frame, size_t *len) {
    if (*len < 4u || frame[0] != 0x40u || (frame[1] != 0x02u && frame[1] != 0x03u))
        return;
    uint8_t kind = frame[1];
    if (frame[3] == DN_NCI_STATUS_INVALID_PARAM && *len >= 5u) {
        /* NCI 2.0: SET_CONFIG_RSP (40 02) lists 1-byte IDs; GET_CONFIG_RSP (40 03) lists (ID, len=0) pairs */
        size_t p = 5u;
        for (uint8_t n = 0; n < frame[4] && p < *len; n++) {
            unsup_learn(c, frame[p]);
            if (kind == 0x02u) {
                p += 1u;
            } else {
                size_t vlen = (p + 1u < *len) ? frame[p + 1u] : 0u;
                p += 2u + vlen;
            }
        }
        c->pending_kind = 0u;
        c->pending_count = 0u;
        return;
    }
    if (frame[3] != 0x00u || c->pending_kind != kind || c->pending_count == 0u) {
        c->pending_kind = 0u;
        c->pending_count = 0u;
        return;
    }
    if (kind == 0x03u && *len >= 5u) {
        for (unsigned i = 0; i < c->pending_count; i++) {
            if (*len + 3u > DADA_NFC_MAX_FRAME_BYTES || frame[2] > 252u)
                break;
            int u = unsup_index(c, c->pending_ids[i]);
            frame[*len] = c->pending_ids[i];
            frame[*len + 1u] = 1u;
            frame[*len + 2u] = u >= 0 ? c->unsup_vals[u] : 0u;
            *len += 3u;
            frame[2] = (uint8_t)(frame[2] + 3u);
            frame[4]++;
        }
    }
    c->pending_kind = 0u;
    c->pending_count = 0u;
}

static int st54l_i2c_read_retry(DN_CORE *c, uint8_t *data, size_t len) {
    for (unsigned attempt = 0; attempt < 5u; attempt++) {
        int rc = c->io.i2c_read(c->io.cookie, data, len);
        if (rc == DN_OK)
            return DN_OK;
        /* Only retry pure address NACK (no bytes consumed); never retry a short/corrupt read */
        if (rc != DN_ERR_NACK) {
            c->error_count++;
            c->last_error = DN_ERR_IO;
            return DN_ERR_IO;
        }
        c->i2c_nack_retries++;
        if (attempt != 4u)
            c->io.sleep_ms(c->io.cookie, 10u);
    }
    c->error_count++;
    c->last_error = DN_ERR_NACK;
    return DN_ERR_NACK;
}

static int st54l_i2c_write_retry(DN_CORE *c, const uint8_t *data, size_t len) {
    for (unsigned attempt = 0; attempt < 5u; attempt++) {
        int rc = c->io.i2c_write(c->io.cookie, data, len);
        if (rc == DN_OK) {
            trace_frame(c, 1u, data, len);
            return DN_OK;
        }
        if (rc != DN_ERR_NACK) {
            c->error_count++;
            c->last_error = DN_ERR_IO;
            return DN_ERR_IO;
        }
        c->i2c_nack_retries++;
        if (attempt != 4u)
            c->io.sleep_ms(c->io.cookie, 20u);
    }
    c->error_count++;
    c->last_error = DN_ERR_NACK;
    return DN_ERR_NACK;
}

/* Reads one raw NCI frame when IRQ is high, stripping ST54L leading 0x7e sync bytes. */
static int st54l_read_raw_frame(DN_CORE *c, uint8_t frame[DADA_NFC_MAX_FRAME_BYTES], size_t *out_len) {
    *out_len = 0u;
    int rc = st54l_i2c_read_retry(c, frame, DN_NCI_HDR_BYTES);
    if (rc != DN_OK)
        return rc;

    unsigned idle = 0u;
    while (frame[0] == DN_ST54L_SYNC_BYTE) {
        c->sync_7e_stripped++;
        if (++idle > DN_ST54L_MAX_IDLE_SYNC) {
            c->error_count++;
            c->last_error = DN_ERR_PROTO;
            return DN_ERR_PROTO;
        }
        frame[0] = frame[1];
        frame[1] = frame[2];
        rc = st54l_i2c_read_retry(c, frame + 2u, 1u);
        if (rc != DN_OK)
            return rc;
    }

    uint8_t mt = (uint8_t)(frame[0] >> 5);
    if (mt > DN_NCI_MT_NTF || (frame[1] & 0xc0u) != 0u) {
        c->error_count++;
        c->last_error = DN_ERR_PROTO;
        return DN_ERR_PROTO;
    }

    size_t payload_len = frame[2];
    if (payload_len > 0u) {
        rc = st54l_i2c_read_retry(c, frame + DN_NCI_HDR_BYTES, payload_len);
        if (rc != DN_OK)
            return rc;
    }

    *out_len = DN_NCI_HDR_BYTES + payload_len;
    c->last_rx_hdr = pack_hdr4(frame, *out_len);
    trace_frame(c, 2u, frame, *out_len);
    return DN_OK;
}

static void inspect_boot_reset_ntf(DN_CORE *c, const uint8_t *frame, size_t len) {
    /*
     * ST54L NCI 2.0 CORE_RESET_NTF:
     *   60 00 <len> <trigger> <cfg_status> 20 <mfr_id=02> <mfr_spec_len>=6+ 06 <hw_rev> <fw0..fw3>
     */
    if (len >= 6u && frame[0] == 0x60u && frame[1] == 0x00u)
        c->nci_version = frame[5];
    if (len >= 14u && frame[0] == 0x60u && frame[1] == 0x00u &&
        frame[5] == 0x20u && frame[6] == 0x02u && frame[7] >= 6u &&
        (size_t)frame[7] + 8u <= len && frame[8] == 0x06u) {
        c->identified = 1u;
        c->hw_rev = frame[9];
        c->fw_version = ((uint32_t)frame[10] << 24) |
                        ((uint32_t)frame[11] << 16) |
                        ((uint32_t)frame[12] << 8) |
                        (uint32_t)frame[13];
    }
}

static int wait_irq_frame(DN_CORE *c, uint64_t deadline_ms, uint8_t frame[DADA_NFC_MAX_FRAME_BYTES], size_t *out_len) {
    for (;;) {
        int level = c->io.get_irq(c->io.cookie);
        if (level < 0) {
            c->error_count++;
            c->last_error = DN_ERR_IO;
            return DN_ERR_IO;
        }
        if (level > 0)
            return st54l_read_raw_frame(c, frame, out_len);
        if (c->io.now_ms(c->io.cookie) >= deadline_ms)
            return DN_ERR_TIMEOUT;
        c->io.sleep_ms(c->io.cookie, 2u);
    }
}

int dn_open(DN_CORE *c) {
    if (!c || !io_valid(&c->io))
        return DN_ERR_INVALID;

    c->running = 0u;
    c->identified = 0u;
    c->rf_mode_armed = 0u;
    c->classic_active = 0u;
    c->disc_active = 0u;
    c->last_disc_cmd_len = 0u;
    ce_reset_session(c);
    classic_reset_write_state(c);
    memset(c->classic_uid, 0, sizeof(c->classic_uid));
    c->last_error = DN_OK;
    mifare_clear_all(c);
    trace_reset(c);
    c->pending_kind = 0u;
    c->pending_count = 0u;

    /* Prime lazy I2C controller; result intentionally ignored prior to hard reset */
    uint8_t dummy = 0u;
    (void)c->io.i2c_read(c->io.cookie, &dummy, 1u);

    /* Exact Xiaomi 15 ST54L reset pulse sequence from dada_linux st54l_open() */
    c->io.set_reset(c->io.cookie, 0);
    c->io.sleep_ms(c->io.cookie, 20u);
    c->io.set_reset(c->io.cookie, 1);
    c->io.sleep_ms(c->io.cookie, 10u);
    c->io.set_reset(c->io.cookie, 0);
    c->io.sleep_ms(c->io.cookie, 20u);
    c->io.set_reset(c->io.cookie, 1);
    c->io.sleep_ms(c->io.cookie, 80u);

    uint64_t start_ms = c->io.now_ms(c->io.cookie);
    uint64_t deadline_ms = start_ms + 1500ULL;
    uint64_t quiet_ms = start_ms + 300ULL;
    uint8_t frame[DADA_NFC_MAX_FRAME_BYTES];
    unsigned count = 0u;

    while (c->io.now_ms(c->io.cookie) < quiet_ms && c->io.now_ms(c->io.cookie) < deadline_ms) {
        int level = c->io.get_irq(c->io.cookie);
        if (level < 0) {
            c->error_count++;
            c->last_error = DN_ERR_IO;
            return DN_ERR_IO;
        }
        if (level == 0) {
            c->io.sleep_ms(c->io.cookie, 2u);
            continue;
        }
        size_t len = 0u;
        int rc = st54l_read_raw_frame(c, frame, &len);
        if (rc != DN_OK)
            return rc;
        c->boot_frames++;
        inspect_boot_reset_ntf(c, frame, len);
        if (++count >= 128u) {
            c->error_count++;
            c->last_error = DN_ERR_PROTO;
            return DN_ERR_PROTO;
        }
        quiet_ms = c->io.now_ms(c->io.cookie) + 300ULL;
    }

    if (!c->identified) {
        c->error_count++;
        c->last_error = DN_ERR_NODEV;
        return DN_ERR_NODEV;
    }

    c->running = 1u;
    c->open_count++;
    return DN_OK;
}

void dn_close(DN_CORE *c) {
    if (!c)
        return;
    if (c->running)
        c->close_count++;
    c->running = 0u;
    c->classic_active = 0u;
    c->disc_active = 0u;
    ce_reset_session(c);
    classic_reset_write_state(c);
    /* Keep GPIO34 RESET high: ST54L shares its package with the embedded Secure Element. */
    if (c->io.set_reset)
        c->io.set_reset(c->io.cookie, 1);
}

/*
 * Performs ST54L's mandatory RF-mode enable handshake (st54l_setup in dada_linux):
 *   1. Pre-CORE_INIT (20 01 02 00 00) -> 40 01 ...
 *   2. Proprietary RF mode enable (2F 02 02 02 01) -> 4F 02 ... + 60 00 ... A0 ...
 * If ST54L was already in RF mode and did not emit 60 00 ... A0, issues a Keep-Config
 * CORE_RESET (20 00 01 00 -> 40 00 + 60 00) so the chip always ends in NCIST_CORE_RESET
 * ready to execute the caller's CORE_INIT_CMD.
 */
static int arm_st54l_rf_mode(DN_CORE *c) {
    static const uint8_t kCoreInitV2[] = { 0x20u, 0x01u, 0x02u, 0x00u, 0x00u };
    static const uint8_t kPropRfMode[] = { 0x2fu, DN_ST54L_PROP_OID, 0x02u, 0x02u, 0x01u };
    static const uint8_t kKeepReset[]  = { 0x20u, 0x00u, 0x01u, 0x00u };
    uint8_t rx[DADA_NFC_MAX_FRAME_BYTES];
    size_t rx_len = 0u;

    int rc = st54l_i2c_write_retry(c, kCoreInitV2, sizeof(kCoreInitV2));
    if (rc != DN_OK)
        return rc;

    uint64_t deadline = c->io.now_ms(c->io.cookie) + 1000ULL;
    int got_init_rsp = 0;
    while (!got_init_rsp) {
        rc = wait_irq_frame(c, deadline, rx, &rx_len);
        if (rc != DN_OK) {
            c->error_count++;
            c->last_error = rc;
            return rc;
        }
        if (rx_len >= 4u && rx[0] == 0x40u && rx[1] == 0x01u) {
            if (rx[3] != 0x00u) {
                c->error_count++;
                c->last_error = DN_ERR_PROTO;
                return DN_ERR_PROTO;
            }
            got_init_rsp = 1;
        }
    }

    rc = st54l_i2c_write_retry(c, kPropRfMode, sizeof(kPropRfMode));
    if (rc != DN_OK)
        return rc;

    deadline = c->io.now_ms(c->io.cookie) + 2000ULL;
    int got_prop_rsp = 0;
    int got_mode_reset = 0;
    uint64_t post_rsp_deadline = deadline;

    while (!got_mode_reset) {
        uint64_t wait_until = got_prop_rsp ? post_rsp_deadline : deadline;
        rc = wait_irq_frame(c, wait_until, rx, &rx_len);
        if (rc == DN_ERR_TIMEOUT) {
            if (got_prop_rsp)
                break; /* Already in RF mode (no internal reset triggered) */
            c->error_count++;
            c->last_error = DN_ERR_TIMEOUT;
            return DN_ERR_TIMEOUT;
        }
        if (rc != DN_OK)
            return rc;

        if (rx_len >= 4u && rx[0] == 0x4fu && rx[1] == DN_ST54L_PROP_OID) {
            if (rx[3] != 0x00u) {
                c->error_count++;
                c->last_error = DN_ERR_PROTO;
                return DN_ERR_PROTO;
            }
            got_prop_rsp = 1;
            /* Allow up to 600 ms after 4F 02 for ST54L's internal 0xA0 mode reset NTF */
            uint64_t cand = c->io.now_ms(c->io.cookie) + 600ULL;
            post_rsp_deadline = cand < deadline ? cand : deadline;
            continue;
        }
        if (rx_len >= 8u && rx[0] == 0x60u && rx[1] == 0x00u && rx[3] == 0xa0u) {
            inspect_boot_reset_ntf(c, rx, rx_len);
            got_mode_reset = 1;
            continue;
        }
        if (rx_len >= 3u && rx[0] == 0x6fu && rx[1] == DN_ST54L_PROP_OID) {
            c->prop_ntf_dropped++;
            continue;
        }
    }

    /* If ST54L stayed in RFST_IDLE without resetting, issue Keep-Config CORE_RESET so next CORE_INIT succeeds */
    if (!got_mode_reset) {
        rc = st54l_i2c_write_retry(c, kKeepReset, sizeof(kKeepReset));
        if (rc != DN_OK)
            return rc;
        deadline = c->io.now_ms(c->io.cookie) + 1000ULL;
        int got_rst_rsp = 0, got_rst_ntf = 0;
        while (!got_rst_rsp || !got_rst_ntf) {
            rc = wait_irq_frame(c, deadline, rx, &rx_len);
            if (rc != DN_OK) {
                c->error_count++;
                c->last_error = rc;
                return rc;
            }
            if (rx_len >= 4u && rx[0] == 0x40u && rx[1] == 0x00u) {
                got_rst_rsp = 1;
                /* NCI 1.x returns version in RSP without NTF; NCI 2.0 emits 60 00 NTF */
                if (rx_len > 4u)
                    got_rst_ntf = 1;
            } else if (rx_len >= 6u && rx[0] == 0x60u && rx[1] == 0x00u) {
                inspect_boot_reset_ntf(c, rx, rx_len);
                got_rst_ntf = 1;
            }
        }
    }

    c->rf_mode_armed = 1u;
    return DN_OK;
}

int dn_arm_rf_mode(DN_CORE *c) {
    if (!c || !c->running)
        return DN_ERR_STATE;
    if (c->rf_mode_armed)
        return DN_OK;
    return arm_st54l_rf_mode(c);
}

static void apply_ce_set_config(const DN_CORE *c, uint8_t *buf, size_t len) {
    if (!c->ce_cfg.enabled || len < 4u || buf[0] != 0x20u || buf[1] != 0x02u)
        return;
    size_t p = 4u;
    for (uint8_t i = 0u; i < buf[3] && p + 2u <= len; i++) {
        uint8_t id = buf[p];
        uint8_t vlen = buf[p + 1u];
        if (p + 2u + vlen > len)
            return;
        if (id == 0x32u && vlen == 1u) {
            /* LA_SEL_INFO: 0x20 = ISO-DEP Type-4A Tag, 0x60 = ISO-DEP + NFC-DEP */
            buf[p + 2u] = c->ce_cfg.prefer_isodep ? 0x20u : (uint8_t)(buf[p + 2u] | 0x20u);
        }
        p += 2u + vlen;
    }
}

static void apply_ce_routing_cmd(const DN_CORE *c, uint8_t *buf, size_t *len) {
    if (!c->ce_cfg.enabled || *len < 5u || buf[0] != 0x21u || buf[1] != 0x01u)
        return;
    size_t p = 5u;
    for (uint8_t i = 0u; i < buf[4] && p + 2u <= *len; i++) {
        uint8_t t = buf[p];
        uint8_t elen = buf[p + 1u];
        if (p + 2u + elen > *len)
            return;
        if (t == 0x01u && elen >= 3u && buf[p + 4u] == DN_NCI_RF_PROTO_ISODEP)
            return; /* ISO-DEP protocol route already present */
        p += 2u + elen;
    }
    if (*len + 5u <= DN_ST54L_RAW_MAX && buf[2] <= 250u) {
        buf[*len + 0u] = 0x01u; /* Protocol-based routing */
        buf[*len + 1u] = 0x03u;
        buf[*len + 2u] = 0x00u; /* DH-NFCEE */
        buf[*len + 3u] = 0x01u; /* Switched On */
        buf[*len + 4u] = DN_NCI_RF_PROTO_ISODEP;
        *len += 5u;
        buf[2] = (uint8_t)(buf[2] + 5u);
        buf[4]++;
    }
}

static void apply_ce_discover_cmd(const DN_CORE *c, uint8_t *buf, size_t *len) {
    if (!c->ce_cfg.enabled || *len < 4u || buf[0] != 0x21u || buf[1] != 0x03u)
        return;
    uint8_t out[DN_ST54L_RAW_MAX];
    out[0] = 0x21u;
    out[1] = 0x03u;
    size_t o = 4u;
    uint8_t count = 0u;
    int has_listen_a = 0;
    size_t p = 4u;
    for (uint8_t i = 0u; i < buf[3] && p + 2u <= *len; i++, p += 2u) {
        uint8_t mode = buf[p];
        uint8_t freq = buf[p + 1u];
        if (c->ce_cfg.prefer_isodep && (mode == 0x82u || mode == 0x83u || mode == 0x85u))
            continue; /* Omit NFC-F / Active P2P listen so phones activate NFC-A ISO-DEP T4T */
        if (mode == 0x80u)
            has_listen_a = 1;
        if (o + 2u <= DN_ST54L_RAW_MAX) {
            out[o++] = mode;
            out[o++] = freq;
            count++;
        }
    }
    if (!has_listen_a && o + 2u <= DN_ST54L_RAW_MAX) {
        out[o++] = 0x80u; /* NFC_A_PASSIVE_LISTEN_MODE */
        out[o++] = 0x01u;
        count++;
    }
    out[2] = (uint8_t)(o - 3u);
    out[3] = count;
    memcpy(buf, out, o);
    *len = o;
}

static int handle_ce_t4t_apdu(DN_CORE *c, const uint8_t *apdu, size_t apdu_len) {
    static const uint8_t kNdefAidPrefix[6] = { 0xd2u, 0x76u, 0x00u, 0x00u, 0x85u, 0x01u };
    static const uint8_t kCcFile[15] = {
        0x00u, 0x0fu, /* CCLEN = 15 bytes */
        0x20u,        /* Mapping Version 2.0 */
        0x00u, 0xf0u, /* MLe = 240 bytes */
        0x00u, 0xf0u, /* MLc = 240 bytes */
        0x04u, 0x06u, /* NDEF File Control TLV */
        0xe1u, 0x04u, /* NDEF File ID = E104 */
        0x01u, 0x00u, /* Max NDEF file size = 256 bytes */
        0x00u,        /* Read access: unrestricted */
        0xffu         /* Write access: read-only */
    };

    uint8_t tx[DN_ST54L_RAW_MAX];
    size_t rlen = 0u;
    uint16_t sw = 0x6f00u;

    c->ce_apdu_count++;
    c->ce_last_apdu_hdr = pack_hdr4_be(apdu, apdu_len);

    if (apdu_len < 4u) {
        sw = 0x6700u;
        goto send_rapdu;
    }

    uint8_t cla = apdu[0];
    uint8_t ins = apdu[1];
    uint8_t p1  = apdu[2];
    uint8_t p2  = apdu[3];

    if (cla != 0x00u) {
        sw = 0x6e00u;
        goto send_rapdu;
    }

    if (ins == 0xa4u) {
        uint8_t lc = (apdu_len >= 5u) ? apdu[4] : 0u;
        if (5u + (size_t)lc > apdu_len) {
            sw = 0x6700u;
            goto send_rapdu;
        }
        if (p1 == 0x04u) {
            if (lc == 7u && memcmp(&apdu[5], kNdefAidPrefix, 6u) == 0 &&
                (apdu[11] == 0x01u || apdu[11] == 0x00u)) {
                c->ce_app_selected = 1u;
                c->ce_file_selected = 0u;
                c->ce_select_aid_count++;
                sw = 0x9000u;
            } else {
                /* Unknown AID (e.g. Android probing 2PAY.SYS.DDF01 first) -> File Not Found */
                sw = 0x6a82u;
            }
        } else if (p1 == 0x00u || p1 == 0x02u) {
            if (!c->ce_app_selected || lc != 2u) {
                sw = 0x6a82u;
            } else {
                uint16_t fid = ((uint16_t)apdu[5] << 8u) | apdu[6];
                if (fid == 0xe103u) {
                    c->ce_file_selected = 1u;
                    sw = 0x9000u;
                } else if (fid == 0xe104u) {
                    c->ce_file_selected = 2u;
                    sw = 0x9000u;
                } else {
                    sw = 0x6a82u;
                }
            }
        } else {
            sw = 0x6a86u;
        }
        goto send_rapdu;
    }

    if (ins == 0xb0u) {
        if ((p1 & 0x80u) != 0u) {
            sw = 0x6a86u;
            goto send_rapdu;
        }
        size_t offset = ((size_t)p1 << 8u) | p2;
        size_t le = (apdu_len >= 5u) ? (apdu[4] == 0u ? 240u : (size_t)apdu[4]) : 240u;
        if (le > 240u)
            le = 240u;

        if (c->ce_file_selected == 1u) {
            if (offset >= sizeof(kCcFile)) {
                sw = 0x6b00u;
            } else {
                size_t avail = sizeof(kCcFile) - offset;
                rlen = le < avail ? le : avail;
                memcpy(&tx[3], &kCcFile[offset], rlen);
                sw = 0x9000u;
            }
        } else if (c->ce_file_selected == 2u) {
            size_t nlen = c->ce_cfg.ndef_len;
            size_t total_len = 2u + nlen;
            if (nlen == 0u || nlen > DADA_NFC_CE_MAX_NDEF_BYTES || offset >= total_len) {
                sw = 0x6b00u;
            } else {
                size_t avail = total_len - offset;
                rlen = le < avail ? le : avail;
                for (size_t i = 0u; i < rlen; i++) {
                    size_t pos = offset + i;
                    if (pos == 0u)
                        tx[3u + i] = (uint8_t)(nlen >> 8u);
                    else if (pos == 1u)
                        tx[3u + i] = (uint8_t)(nlen & 0xffu);
                    else
                        tx[3u + i] = c->ce_cfg.ndef[pos - 2u];
                }
                if (offset + rlen > 2u)
                    c->ce_ndef_reads++;
                sw = 0x9000u;
            }
        } else {
            sw = 0x6986u;
        }
        goto send_rapdu;
    }

    if (ins == 0xd6u) {
        sw = 0x6982u; /* Read-only tag */
        goto send_rapdu;
    }

    sw = 0x6d00u;

send_rapdu:
    tx[0] = 0x00u;
    tx[1] = 0x00u;
    tx[2] = (uint8_t)(rlen + 2u);
    tx[3u + rlen] = (uint8_t)(sw >> 8u);
    tx[4u + rlen] = (uint8_t)(sw & 0xffu);
    c->last_tx_hdr = pack_hdr4(tx, 5u + rlen);
    int rc = st54l_i2c_write_retry(c, tx, 5u + rlen);
    if (rc == DN_OK)
        c->tx_frames++;
    return rc;
}

int dn_send_nci(DN_CORE *c, const uint8_t *frame, size_t len) {
    if (!c || !io_valid(&c->io) || !frame)
        return DN_ERR_INVALID;
    if (!c->running)
        return DN_ERR_STATE;
    if (len < DN_NCI_HDR_BYTES || len > DN_ST54L_RAW_MAX || len != DN_NCI_HDR_BYTES + (size_t)frame[2])
        return DN_ERR_INVALID;

    /* Reset Configuration (20 00 01 01) clears volatile RF-mode state, re-arm on next CORE_INIT */
    if (len >= 4u && frame[0] == 0x20u && frame[1] == 0x00u && frame[3] == 0x01u)
        c->rf_mode_armed = 0u;

    /* Transparently arm ST54L RF mode right before the host's first CORE_INIT_CMD (20 01 ...) */
    if (frame[0] == 0x20u && frame[1] == 0x01u && !c->rf_mode_armed) {
        int rc = arm_st54l_rf_mode(c);
        if (rc != DN_OK)
            return rc;
    }

    uint8_t tx_buf[DN_ST54L_RAW_MAX];
    memcpy(tx_buf, frame, len);

    /* RF_DISCOVER_MAP_CMD (21 00): map Windows NXP TAG_CMD (0x80/0x80) to ST54L 0x90/0x90 */
    if (len >= 4u && tx_buf[0] == 0x21u && tx_buf[1] == 0x00u) {
        size_t pos = 4u;
        for (uint8_t i = 0u; i < tx_buf[3] && pos + 3u <= len; i++, pos += 3u) {
            if (tx_buf[pos] == DN_NCI_RF_PROTO_MIFARE || tx_buf[pos + 2u] == DN_NCI_RF_INTF_MIFARE) {
                tx_buf[pos] = DN_ST54L_MIFARE_PROTO;
                tx_buf[pos + 2u] = DN_ST54L_MIFARE_PROTO;
            }
        }
    }

    /* RF_DISCOVER_CMD (21 03) / RF_DEACTIVATE_CMD (21 06): clear MIFARE Classic session state */
    if (tx_buf[0] == 0x21u && tx_buf[1] == 0x03u) {
        mifare_clear_all(c);
        c->classic_active = 0u;
        c->disc_active = 1u;
        ce_reset_session(c);
        classic_reset_write_state(c);
        if (len <= sizeof(c->last_disc_cmd)) {
            memcpy(c->last_disc_cmd, tx_buf, len);
            c->last_disc_cmd_len = (uint8_t)len;
        }
        apply_ce_discover_cmd(c, tx_buf, &len);
    } else if (tx_buf[0] == 0x21u && tx_buf[1] == 0x06u) {
        if (len >= 4u && tx_buf[3] == 0x00u)
            c->disc_active = 0u;
        ce_reset_session(c);
        classic_reset_write_state(c);
    }

    apply_ce_set_config(c, tx_buf, len);
    apply_ce_routing_cmd(c, tx_buf, &len);

    /* RF_SELECT_CMD (21 04): restore ST54L's 0x90 MIFARE Classic protocol & interface if matched */
    if (len == 6u && tx_buf[0] == 0x21u && tx_buf[1] == 0x04u &&
        (tx_buf[4] == DN_NCI_RF_PROTO_MIFARE || tx_buf[5] == DN_NCI_RF_INTF_MIFARE ||
         mifare_test(c, tx_buf[3]))) {
        tx_buf[4] = DN_ST54L_MIFARE_PROTO;
        tx_buf[5] = DN_ST54L_MIFARE_PROTO;
    }

    /*
     * Active MIFARE Classic data-plane translation: Windows NfcCx uses NXP TAG_CMD
     * (Interface 0x80 / Protocol 0x80) envelopes on Static RF Connection (00 00 <plen> <req> ...),
     * whereas ST54L 0x90 expects raw MIFARE frames, a 12-byte Crypto1 auth command, and an
     * atomic 18-byte MIFARE Classic WRITE (A0 <block> <16B>) instead of 2-step split packets.
     */
    if (c->classic_active && len >= 4u && tx_buf[0] == 0x00u && tx_buf[1] == 0x00u) {
        uint8_t req = tx_buf[3];
        if (c->classic_write_pending) {
            uint8_t blk = c->classic_write_block;
            c->classic_write_pending = 0u;
            if ((req == DN_MFC_REQ_XCHG_DATA && len == 20u) ||
                (req == DN_MFC_REQ_RAW_XCHG && len == 21u)) {
                uint8_t wdata[16];
                memcpy(wdata, (req == DN_MFC_REQ_XCHG_DATA) ? &tx_buf[4] : &tx_buf[5], 16u);
                tx_buf[0] = 0x00u;
                tx_buf[1] = 0x00u;
                tx_buf[2] = 18u;
                tx_buf[3] = 0xa0u;
                tx_buf[4] = blk;
                memcpy(&tx_buf[5], wdata, 16u);
                len = 21u;
                c->classic_last_req = req;
                c->classic_write_step2 = 1u;
                goto send_wire;
            }
        }
        if (req == DN_MFC_REQ_XCHG_DATA && len == 6u && tx_buf[4] == 0xa0u) {
            /*
             * NfcCx splits PC/SC MIFARE Classic WRITE (FF D6) into Step 1 (10 A0 <block>) +
             * Step 2 (10 <16B> or 31 <param> <16B>). Hold <block>, grant Conn0 credit + 4-bit
             * ACK (0x0A) locally, and emit ST54L's atomic 18-byte A0 <block> <16B> on Step 2.
             */
            static const uint8_t kConn0Credit[] = { 0x60u, 0x06u, 0x03u, 0x01u, 0x00u, 0x01u };
            static const uint8_t kStep1Ack[]    = { 0x00u, 0x00u, 0x03u, 0x10u, 0x0au, 0x00u };
            c->classic_write_pending = 1u;
            c->classic_write_step2 = 0u;
            c->classic_write_block = tx_buf[5];
            c->last_tx_hdr = pack_hdr4(tx_buf, len);
            trace_frame(c, 3u, tx_buf, len);
            synth_rx_push(c, kConn0Credit, sizeof(kConn0Credit));
            synth_rx_push(c, kStep1Ack, sizeof(kStep1Ack));
            c->tx_frames++;
            return DN_OK;
        }
        if (req == DN_MFC_REQ_AUTH && len >= 6u) {
            static const uint8_t kKeyDefault[6] = { 0xffu, 0xffu, 0xffu, 0xffu, 0xffu, 0xffu };
            static const uint8_t kKeyMad[6]     = { 0xa0u, 0xa1u, 0xa2u, 0xa3u, 0xa4u, 0xa5u };
            static const uint8_t kKeyNdef[6]    = { 0xd3u, 0xf7u, 0xd3u, 0xf7u, 0xd3u, 0xf7u };
            uint8_t sector = tx_buf[4];
            uint8_t key_sel = tx_buf[5];
            uint8_t block = (sector < 32u)
                                ? (uint8_t)(sector * 4u)
                                : (uint8_t)(128u + (uint8_t)((sector - 32u) * 16u));
            uint8_t auth_cmd = (key_sel & 0x80u) ? 0x61u : 0x60u;
            const uint8_t *key_src = kKeyDefault;
            if ((key_sel & 0x10u) != 0u && len >= 12u) {
                key_src = &tx_buf[6];
            } else if ((key_sel & 0x0fu) == 1u) {
                key_src = kKeyMad;
            } else if ((key_sel & 0x0fu) == 2u) {
                key_src = kKeyNdef;
            }
            uint8_t key_buf[6];
            memcpy(key_buf, key_src, 6u);
            tx_buf[0] = 0x00u;
            tx_buf[1] = 0x00u;
            tx_buf[2] = 12u;
            tx_buf[3] = auth_cmd;
            tx_buf[4] = block;
            memcpy(&tx_buf[5], c->classic_uid, 4u);
            memcpy(&tx_buf[9], key_buf, 6u);
            len = 15u;
            c->classic_last_req = DN_MFC_REQ_AUTH;
            c->classic_write_step2 = 0u;
        } else if (req == DN_MFC_REQ_RAW_XCHG && len == 21u) {
            /* Direct NXP WRITE_16 (31 <block> <16B>) -> ST54L A0 <block> <16B> */
            uint8_t blk = tx_buf[4];
            uint8_t wdata[16];
            memcpy(wdata, &tx_buf[5], 16u);
            tx_buf[2] = 18u;
            tx_buf[3] = 0xa0u;
            tx_buf[4] = blk;
            memcpy(&tx_buf[5], wdata, 16u);
            len = 21u;
            c->classic_last_req = DN_MFC_REQ_RAW_XCHG;
            c->classic_write_step2 = 1u;
        } else if ((req == DN_MFC_REQ_XCHG_DATA || req == DN_MFC_REQ_RAW_XCHG ||
                    req == DN_MFC_REQ_INC_DEC || req == DN_MFC_REQ_TRANSFER) && len >= 5u) {
            c->classic_last_req = req;
            c->classic_write_step2 = 0u;
            memmove(&tx_buf[3], &tx_buf[4], len - 4u);
            tx_buf[2] = (uint8_t)(len - 4u);
            len--;
        }
    }

send_wire:

    /* Strip config parameters the ST54L has rejected before (NCI 1.x leftovers) */
    filter_config_cmd(c, tx_buf, &len);

    c->last_tx_hdr = pack_hdr4(tx_buf, len);
    int rc = st54l_i2c_write_retry(c, tx_buf, len);
    if (rc == DN_OK)
        c->tx_frames++;
    return rc;
}

int dn_receive_nci(DN_CORE *c, uint8_t out_frame[DADA_NFC_MAX_FRAME_BYTES], size_t *out_len) {
    if (!c || !io_valid(&c->io) || !out_frame || !out_len)
        return DN_ERR_INVALID;
    *out_len = 0u;
    if (!c->running)
        return DN_ERR_STATE;

    if (c->synth_rx_count > 0u) {
        uint8_t slot = c->synth_rx_head;
        uint8_t slen = c->synth_rx_lens[slot];
        c->synth_rx_head = (uint8_t)((c->synth_rx_head + 1u) % DN_SYNTH_RX_CAP);
        c->synth_rx_count--;
        memcpy(out_frame, c->synth_rx_bufs[slot], slen);
        *out_len = slen;
        c->last_rx_hdr = pack_hdr4(out_frame, slen);
        trace_frame(c, 4u, out_frame, slen);
        c->rx_frames++;
        return DN_OK;
    }

    size_t len = 0u;
    int rc = st54l_read_raw_frame(c, out_frame, &len);
    if (rc != DN_OK)
        return rc;

    /* Drop ST proprietary diagnostic notifications on GID=0x0F, OID=0x02 (st54l_i2c.c:231-235) */
    if (len >= 3u && out_frame[0] == 0x6fu && out_frame[1] == DN_ST54L_PROP_OID) {
        c->prop_ntf_dropped++;
        return DN_ERR_SKIP;
    }

    /* Record CORE_RESET_NTF identity if emitted during normal NCI reset */
    if (len >= 6u && out_frame[0] == 0x60u && out_frame[1] == 0x00u)
        inspect_boot_reset_ntf(c, out_frame, len);

    /* Learn rejected config IDs / complete GET_CONFIG for locally answered IDs */
    fixup_config_rsp(c, out_frame, &len);

    /* CORE_INIT_RSP (40 01): advertise ST54L RF Interface 0x90 as NXP TAG_CMD (0x80) for NfcCx */
    if (len >= 17u && out_frame[0] == 0x40u && out_frame[1] == 0x01u && out_frame[3] == 0x00u &&
        c->nci_version >= 0x20u) {
        size_t pos = 17u;
        for (uint8_t i = 0u; i < out_frame[16] && pos + 2u <= len; i++) {
            if (out_frame[pos] == DN_ST54L_MIFARE_PROTO)
                out_frame[pos] = DN_NCI_RF_INTF_MIFARE;
            pos += 2u + (size_t)out_frame[pos + 1u];
        }
    }

    /* Detect ST54L RF PLL clock failure (60 07 01 E6 -> check CLKREQ PDC forwarding!) */
    if (len == 4u && out_frame[0] == 0x60u && out_frame[1] == 0x07u && out_frame[3] == DN_ST54L_PLL_ERROR)
        c->pll_error_count++;

    /* Track external RF field sense notifications (61 07) */
    if (len >= 4u && out_frame[0] == 0x61u && out_frame[1] == 0x07u) {
        if (out_frame[3] != 0u)
            c->ce_rf_field_ntfs++;
        if (c->ce_active || c->ce_listen_sleep)
            return DN_ERR_SKIP;
    }

    /* Consume Conn0 credit notifications generated by internal Type-4A HCE R-APDUs */
    if (c->ce_active && len >= 6u && out_frame[0] == 0x60u && out_frame[1] == 0x06u && out_frame[4] == 0x00u)
        return DN_ERR_SKIP;

    /* RF_DISCOVER_NTF (61 03): translate ST MIFARE Classic 0x90 -> NfcCx MIFARE (0x80) */
    if (len >= 8u && out_frame[0] == 0x61u && out_frame[1] == 0x03u) {
        c->rf_discover_ntfs++;
        if (out_frame[4] == DN_ST54L_MIFARE_PROTO) {
            mifare_set(c, out_frame[3]);
            out_frame[4] = DN_NCI_RF_PROTO_MIFARE;
            c->mifare_classic_tags++;
        }
    }

    /* RF_INTF_ACTIVATED_NTF (61 05): handle Type-4A Listen HCE or ST MIFARE Classic 0x90/0x90 */
    if (len >= 10u && out_frame[0] == 0x61u && out_frame[1] == 0x05u) {
        c->rf_activated_ntfs++;
        c->classic_active = 0u;
        ce_reset_session(c);
        classic_reset_write_state(c);
        if (c->ce_cfg.enabled && out_frame[4] == DN_NCI_RF_INTF_ISODEP &&
            out_frame[5] == DN_NCI_RF_PROTO_ISODEP && (out_frame[6] & 0x80u) != 0u) {
            c->ce_active = 1u;
            c->ce_listen_activations++;
            return DN_ERR_SKIP;
        }
        if (out_frame[4] == DN_ST54L_MIFARE_PROTO && out_frame[5] == DN_ST54L_MIFARE_PROTO) {
            c->classic_active = 1u;
            memset(c->classic_uid, 0, sizeof(c->classic_uid));
            if (len >= 13u && (out_frame[6] == 0x00u || out_frame[6] == 0x80u)) {
                uint8_t uid_len = out_frame[12];
                if (uid_len >= 4u && 13u + (size_t)uid_len <= len)
                    memcpy(c->classic_uid, &out_frame[13u + (size_t)uid_len - 4u], 4u);
            }
            mifare_set(c, out_frame[3]);
            out_frame[4] = DN_NCI_RF_INTF_MIFARE;
            out_frame[5] = DN_NCI_RF_PROTO_MIFARE;
            c->mifare_classic_tags++;
        }
    }

    /* RF_DEACTIVATE_NTF (61 06) */
    if (len >= 4u && out_frame[0] == 0x61u && out_frame[1] == 0x06u) {
        c->classic_active = 0u;
        classic_reset_write_state(c);
        if (c->ce_active || c->ce_listen_sleep) {
            if (out_frame[3] == 0x01u) { /* RFST_LISTEN_SLEEP */
                c->ce_active = 0u;
                c->ce_listen_sleep = 1u;
                return DN_ERR_SKIP;
            }
            if (out_frame[3] == 0x02u) { /* Returned to RFST_DISCOVERY */
                ce_reset_session(c);
                return DN_ERR_SKIP;
            }
            ce_reset_session(c);
            c->disc_active = 0u;
        }
    }

    /* Answer incoming ISO-DEP C-APDUs directly when Type-4A HCE Listen session is active */
    if (c->ce_active && len >= 3u && out_frame[0] == 0x00u && out_frame[1] == 0x00u) {
        int apdu_rc = handle_ce_t4t_apdu(c, &out_frame[3], len - 3u);
        return (apdu_rc == DN_OK) ? DN_ERR_SKIP : apdu_rc;
    }

    /* Wrap ST54L MIFARE Classic responses in NXP TAG_CMD (0x80) response envelopes for NfcCx */
    if (c->classic_active && len >= 4u && out_frame[0] == 0x00u && out_frame[1] == 0x00u) {
        uint8_t req = c->classic_last_req;
        uint8_t wstep2 = c->classic_write_step2;
        c->classic_last_req = 0u;
        c->classic_write_step2 = 0u;
        if (req == DN_MFC_REQ_AUTH) {
            uint8_t status = out_frame[len - 1u];
            out_frame[2] = 2u;
            out_frame[3] = DN_MFC_REQ_AUTH;
            out_frame[4] = status;
            len = 5u;
        } else if (req == DN_MFC_REQ_INC_DEC || req == DN_MFC_REQ_TRANSFER ||
                   (wstep2 && req == DN_MFC_REQ_RAW_XCHG)) {
            uint8_t status = out_frame[len - 1u];
            if (status == 0xb3u)
                status = 0xb2u;
            out_frame[2] = 2u;
            out_frame[3] = req;
            out_frame[4] = status;
            len = 5u;
        } else if (wstep2) {
            /* Step 2 of 2-step MIFARE Classic WRITE (10 <16B>) -> 10 0A 00 on OK, 10 <st> on error */
            uint8_t status = out_frame[len - 1u];
            if (status == 0x00u) {
                out_frame[2] = 3u;
                out_frame[3] = DN_MFC_REQ_XCHG_DATA;
                out_frame[4] = 0x0au;
                out_frame[5] = 0x00u;
                len = 6u;
            } else {
                if (status == 0xb3u)
                    status = 0xb2u;
                out_frame[2] = 2u;
                out_frame[3] = DN_MFC_REQ_XCHG_DATA;
                out_frame[4] = status;
                len = 5u;
            }
        } else {
            uint8_t tag = (req == DN_MFC_REQ_RAW_XCHG) ? DN_MFC_REQ_RAW_XCHG : DN_MFC_REQ_XCHG_DATA;
            if (len == 19u && out_frame[2] == 16u) {
                /* Bare 16-byte MIFARE READ payload (st54l_i2c.c:347-351) -> 10 <16B> 00 */
                memmove(&out_frame[4], &out_frame[3], 16u);
                out_frame[3] = tag;
                out_frame[20] = 0x00u;
                out_frame[2] = 18u;
                len = 21u;
            } else if (len + 1u <= DADA_NFC_MAX_FRAME_BYTES) {
                if (len == 4u && out_frame[3] == 0xb3u)
                    out_frame[3] = 0xb2u; /* ST54L RF timeout (0xB3) -> NXP RF timeout (0xB2) */
                memmove(&out_frame[4], &out_frame[3], len - 3u);
                out_frame[3] = tag;
                out_frame[2]++;
                len++;
            }
        }
    }

    *out_len = len;
    c->rx_frames++;
    return DN_OK;
}

int dn_selftest(DN_CORE *c, DADA_NFC_SELFTEST_RESULT *out) {
    if (!c || !io_valid(&c->io) || !out)
        return DN_ERR_INVALID;
    memset(out, 0, sizeof(*out));
    out->size = sizeof(*out);
    c->selftest_count++;

    int rc = dn_open(c);
    if (rc != DN_OK) {
        out->status = (uint32_t)rc;
        return rc;
    }

    static const uint8_t kResetCmd[] = { 0x20u, 0x00u, 0x01u, 0x01u };
    static const uint8_t kInitCmd[]  = { 0x20u, 0x01u, 0x02u, 0x00u, 0x00u };
    uint8_t rx[DADA_NFC_MAX_FRAME_BYTES];
    size_t rx_len = 0u;

    rc = dn_send_nci(c, kResetCmd, sizeof(kResetCmd));
    if (rc != DN_OK)
        goto fail;

    uint64_t deadline = c->io.now_ms(c->io.cookie) + 1000ULL;
    int got_rst_rsp = 0, got_rst_ntf = 0;
    while (!got_rst_rsp || !got_rst_ntf) {
        if (c->io.now_ms(c->io.cookie) >= deadline) {
            rc = DN_ERR_TIMEOUT;
            goto fail;
        }
        if (c->io.get_irq(c->io.cookie) <= 0) {
            c->io.sleep_ms(c->io.cookie, 2u);
            continue;
        }
        rc = dn_receive_nci(c, rx, &rx_len);
        if (rc == DN_ERR_SKIP)
            continue;
        if (rc != DN_OK)
            goto fail;
        if (rx_len >= 4u && rx[0] == 0x40u && rx[1] == 0x00u) {
            if (rx[3] != 0x00u) {
                rc = DN_ERR_PROTO;
                goto fail;
            }
            got_rst_rsp = 1;
        } else if (rx_len >= 6u && rx[0] == 0x60u && rx[1] == 0x00u) {
            got_rst_ntf = 1;
        }
    }

    /* Sending CORE_INIT_CMD also exercises arm_st54l_rf_mode() (2F 02 02 02 01)! */
    rc = dn_send_nci(c, kInitCmd, sizeof(kInitCmd));
    if (rc != DN_OK)
        goto fail;

    deadline = c->io.now_ms(c->io.cookie) + 1000ULL;
    for (;;) {
        if (c->io.now_ms(c->io.cookie) >= deadline) {
            rc = DN_ERR_TIMEOUT;
            goto fail;
        }
        if (c->io.get_irq(c->io.cookie) <= 0) {
            c->io.sleep_ms(c->io.cookie, 2u);
            continue;
        }
        rc = dn_receive_nci(c, rx, &rx_len);
        if (rc == DN_ERR_SKIP)
            continue;
        if (rc != DN_OK)
            goto fail;
        if (rx_len >= 4u && rx[0] == 0x40u && rx[1] == 0x01u) {
            if (rx[3] != 0x00u) {
                rc = DN_ERR_PROTO;
                goto fail;
            }
            out->init_rsp_len = (uint32_t)rx_len;
            size_t copy_len = rx_len < sizeof(out->init_rsp) ? rx_len : sizeof(out->init_rsp);
            memcpy(out->init_rsp, rx, copy_len);
            break;
        }
    }

    dn_close(c);
    out->status = 0u;
    out->identified = c->identified;
    out->rf_mode_armed = c->rf_mode_armed;
    out->nci_version = c->nci_version;
    out->hw_rev = c->hw_rev;
    out->fw_version = c->fw_version;
    out->boot_frames = c->boot_frames;
    out->pll_error_count = c->pll_error_count;
    return DN_OK;

fail:
    dn_close(c);
    out->status = (uint32_t)rc;
    out->identified = c->identified;
    out->rf_mode_armed = c->rf_mode_armed;
    out->nci_version = c->nci_version;
    out->hw_rev = c->hw_rev;
    out->fw_version = c->fw_version;
    out->boot_frames = c->boot_frames;
    out->pll_error_count = c->pll_error_count;
    return rc;
}

void dn_fill_snapshot(const DN_CORE *c, DADA_NFC_SNAPSHOT *out) {
    memset(out, 0, sizeof(*out));
    out->size = sizeof(*out);
    out->version = DADA_NFC_SNAPSHOT_VERSION;
    if (!c)
        return;
    out->status = (uint32_t)c->last_error;
    out->session_open = c->running;
    out->identified = c->identified;
    out->rf_mode_armed = c->rf_mode_armed;
    out->nci_version = c->nci_version;
    out->st54l_hw_rev = c->hw_rev;
    out->st54l_fw_version = c->fw_version;
    out->tx_frames = c->tx_frames;
    out->rx_frames = c->rx_frames;
    out->boot_frames = c->boot_frames;
    out->prop_ntf_dropped = c->prop_ntf_dropped;
    out->sync_7e_stripped = c->sync_7e_stripped;
    out->rf_discover_ntfs = c->rf_discover_ntfs;
    out->rf_activated_ntfs = c->rf_activated_ntfs;
    out->mifare_classic_tags = c->mifare_classic_tags;
    out->i2c_nack_retries = c->i2c_nack_retries;
    out->pll_error_count = c->pll_error_count;
    out->error_count = c->error_count;
    out->last_tx_hdr = c->last_tx_hdr;
    out->last_rx_hdr = c->last_rx_hdr;
    out->open_count = c->open_count;
    out->close_count = c->close_count;
    out->selftest_count = c->selftest_count;
}

static int send_sync_ctrl(DN_CORE *c, const uint8_t *cmd, size_t cmd_len,
                          uint8_t exp0, uint8_t exp1,
                          uint8_t rsp[DADA_NFC_MAX_FRAME_BYTES], size_t *rsp_len) {
    c->last_tx_hdr = pack_hdr4(cmd, cmd_len);
    int rc = st54l_i2c_write_retry(c, cmd, cmd_len);
    if (rc != DN_OK)
        return rc;
    c->tx_frames++;

    uint64_t deadline = c->io.now_ms(c->io.cookie) + 600ULL;
    for (;;) {
        rc = wait_irq_frame(c, deadline, rsp, rsp_len);
        if (rc != DN_OK)
            return rc;
        if (*rsp_len >= 3u && rsp[0] == 0x6fu && rsp[1] == DN_ST54L_PROP_OID) {
            c->prop_ntf_dropped++;
            continue;
        }
        if (*rsp_len >= 4u && rsp[0] == 0x61u && rsp[1] == 0x07u) {
            if (rsp[3] != 0u)
                c->ce_rf_field_ntfs++;
            continue;
        }
        if (*rsp_len >= 4u && rsp[0] == exp0 && rsp[1] == exp1)
            return DN_OK;
    }
}

static int sync_ce_rf_state(DN_CORE *c) {
    uint8_t rsp[DADA_NFC_MAX_FRAME_BYTES];
    size_t rsp_len = 0u;

    /* 1. Transition ST54L to RFST_IDLE so routing and Listen-A parameters can be updated */
    static const uint8_t kDeactIdle[] = { 0x21u, 0x06u, 0x01u, 0x00u };
    int rc = send_sync_ctrl(c, kDeactIdle, sizeof(kDeactIdle), 0x41u, 0x06u, rsp, &rsp_len);
    if (rc != DN_OK)
        return rc;
    /* Drain optional trailing 61 06 if a target was active right as Idle was requested */
    uint64_t drain_until = c->io.now_ms(c->io.cookie) + 10ULL;
    while (c->io.now_ms(c->io.cookie) < drain_until) {
        if (c->io.get_irq(c->io.cookie) <= 0)
            break;
        if (st54l_read_raw_frame(c, rsp, &rsp_len) != DN_OK)
            break;
    }
    ce_reset_session(c);
    c->disc_active = 0u;

    /* 2. Configure Listen-mode routing to DH (ISO-DEP + NFC-DEP when enabled, NFC-DEP when disabled) */
    static const uint8_t kRouteCe[] = {
        0x21u, 0x01u, 0x0cu, 0x00u, 0x02u,
        0x01u, 0x03u, 0x00u, 0x01u, DN_NCI_RF_PROTO_ISODEP,
        0x01u, 0x03u, 0x00u, 0x01u, DN_NCI_RF_PROTO_NFCDEP
    };
    static const uint8_t kRouteDefault[] = {
        0x21u, 0x01u, 0x07u, 0x00u, 0x01u,
        0x01u, 0x03u, 0x00u, 0x01u, DN_NCI_RF_PROTO_NFCDEP
    };
    const uint8_t *route = c->ce_cfg.enabled ? kRouteCe : kRouteDefault;
    size_t route_len = c->ce_cfg.enabled ? sizeof(kRouteCe) : sizeof(kRouteDefault);
    rc = send_sync_ctrl(c, route, route_len, 0x41u, 0x01u, rsp, &rsp_len);
    if (rc != DN_OK)
        return rc;

    /* 3. Configure LA_SEL_INFO (0x32): 0x20 for pure ISO-DEP T4T emulation, 0x60 for ISO-DEP + P2P */
    uint8_t sel_info = (c->ce_cfg.enabled && c->ce_cfg.prefer_isodep) ? 0x20u : 0x60u;
    uint8_t set_sel[] = { 0x20u, 0x02u, 0x04u, 0x01u, 0x32u, 0x01u, sel_info };
    rc = send_sync_ctrl(c, set_sel, sizeof(set_sel), 0x40u, 0x02u, rsp, &rsp_len);
    if (rc != DN_OK)
        return rc;

    /* 4. Best-effort LA_NFCID1 (0x33) if caller requested a 4-byte or 7-byte UID */
    if (c->ce_cfg.enabled && (c->ce_cfg.uid_len == 4u || c->ce_cfg.uid_len == 7u)) {
        uint8_t ulen = (uint8_t)c->ce_cfg.uid_len;
        uint8_t set_uid[16] = { 0x20u, 0x02u, (uint8_t)(3u + ulen), 0x01u, 0x33u, ulen };
        memcpy(&set_uid[6], c->ce_cfg.uid, ulen);
        if (send_sync_ctrl(c, set_uid, 6u + ulen, 0x40u, 0x02u, rsp, &rsp_len) == DN_OK &&
            rsp_len >= 4u && rsp[3] == 0x00u) {
            c->ce_uid_applied = 1u;
        }
    } else if (!c->ce_cfg.enabled) {
        /* Restore controller-generated random 4B NFCID1 if previously customized */
        static const uint8_t kClearUid[] = { 0x20u, 0x02u, 0x03u, 0x01u, 0x33u, 0x00u };
        (void)send_sync_ctrl(c, kClearUid, sizeof(kClearUid), 0x40u, 0x02u, rsp, &rsp_len);
    }

    /* 5. Restart RF discovery with Poll + Listen-A active */
    static const uint8_t kDefaultDisc[] = {
        0x21u, 0x03u, 0x0bu, 0x05u,
        0x00u, 0x01u, 0x01u, 0x01u, 0x02u, 0x01u, 0x06u, 0x01u, 0x80u, 0x01u
    };
    uint8_t disc[DN_ST54L_RAW_MAX];
    size_t disc_len = 0u;
    if (c->last_disc_cmd_len >= 4u) {
        disc_len = c->last_disc_cmd_len;
        memcpy(disc, c->last_disc_cmd, disc_len);
    } else {
        disc_len = sizeof(kDefaultDisc);
        memcpy(disc, kDefaultDisc, disc_len);
    }
    if (c->ce_cfg.enabled)
        apply_ce_discover_cmd(c, disc, &disc_len);
    rc = send_sync_ctrl(c, disc, disc_len, 0x41u, 0x03u, rsp, &rsp_len);
    if (rc != DN_OK)
        return rc;
    if (rsp_len >= 4u && rsp[3] != 0x00u)
        return DN_ERR_PROTO;
    c->disc_active = 1u;
    return DN_OK;
}

int dn_set_ce_config(DN_CORE *c, const DADA_NFC_CE_CONFIG *cfg) {
    if (!c || !cfg || cfg->size != sizeof(*cfg))
        return DN_ERR_INVALID;
    if (cfg->enabled) {
        if (cfg->ndef_len == 0u || cfg->ndef_len > DADA_NFC_CE_MAX_NDEF_BYTES)
            return DN_ERR_INVALID;
        if (cfg->uid_len != 0u && cfg->uid_len != 4u && cfg->uid_len != 7u)
            return DN_ERR_INVALID;
    }

    c->ce_cfg = *cfg;
    c->ce_uid_applied = 0u;
    ce_reset_session(c);
    if (cfg->enabled) {
        c->ce_rf_field_ntfs = 0u;
        c->ce_listen_activations = 0u;
        c->ce_apdu_count = 0u;
        c->ce_select_aid_count = 0u;
        c->ce_ndef_reads = 0u;
        c->ce_last_apdu_hdr = 0u;
    }

    if (c->running && c->rf_mode_armed && !c->classic_active)
        return sync_ce_rf_state(c);
    return DN_OK;
}

void dn_get_ce_status(const DN_CORE *c, DADA_NFC_CE_STATUS *out) {
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    out->size = sizeof(*out);
    if (!c)
        return;
    out->enabled = c->ce_cfg.enabled ? 1u : 0u;
    out->prefer_isodep = c->ce_cfg.prefer_isodep ? 1u : 0u;
    out->uid_applied = c->ce_uid_applied;
    out->listen_active = c->ce_active;
    out->rf_field_ntfs = c->ce_rf_field_ntfs;
    out->listen_activations = c->ce_listen_activations;
    out->apdu_count = c->ce_apdu_count;
    out->select_aid_count = c->ce_select_aid_count;
    out->ndef_reads = c->ce_ndef_reads;
    out->last_apdu_hdr = c->ce_last_apdu_hdr;
    out->ndef_len = c->ce_cfg.ndef_len;
}
